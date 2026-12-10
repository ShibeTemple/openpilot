"""SQLite, in WAL mode so the web app and the worker process share it. One connection per thread."""
# ruff: noqa: TID251  (the server stores wall-clock times)
import json
import sqlite3
import threading
import time

SCHEMA = """
CREATE TABLE IF NOT EXISTS meta (key TEXT PRIMARY KEY, value TEXT);
CREATE TABLE IF NOT EXISTS devices (
  id TEXT PRIMARY KEY, name TEXT, serial TEXT, dongle_id TEXT, device_type TEXT, token_hash TEXT UNIQUE,
  created REAL, last_seen REAL, last_ip TEXT, version TEXT, branch TEXT, git_commit TEXT,
  hello TEXT, sync TEXT, removed INTEGER DEFAULT 0);
CREATE TABLE IF NOT EXISTS pair_codes (code TEXT PRIMARY KEY, created REAL, expires REAL, device_id TEXT);
CREATE TABLE IF NOT EXISTS routes (
  id INTEGER PRIMARY KEY, device_id TEXT NOT NULL, name TEXT NOT NULL, created REAL, updated REAL,
  start_wall REAL, duration REAL DEFAULT 0, distance REAL DEFAULT 0, moving_s REAL DEFAULT 0,
  engaged_s REAL DEFAULT 0, lat_s REAL DEFAULT 0, speed_max REAL DEFAULT 0, overrides INTEGER DEFAULT 0,
  segments INTEGER DEFAULT 0, profile TEXT, settings TEXT, version TEXT, branch TEXT, git_commit TEXT, fingerprint TEXT,
  steer TEXT, learned TEXT, poster INTEGER, video REAL, hd REAL, sprite INTEGER DEFAULT 0,
  want_hd INTEGER DEFAULT 0, want_rlog INTEGER DEFAULT 0, starred INTEGER DEFAULT 0, title TEXT,
  bytes INTEGER DEFAULT 0, bookmarks INTEGER DEFAULT 0, hidden INTEGER DEFAULT 0, UNIQUE(device_id, name));
CREATE INDEX IF NOT EXISTS routes_start ON routes(start_wall);
CREATE TABLE IF NOT EXISTS segments (
  route_id INTEGER NOT NULL, idx INTEGER NOT NULL, on_device TEXT, have TEXT, parsed REAL,
  wall REAL, t0 INTEGER, duration REAL, gone REAL, PRIMARY KEY(route_id, idx));
CREATE TABLE IF NOT EXISTS jobs (
  id INTEGER PRIMARY KEY, kind TEXT NOT NULL, key TEXT NOT NULL, run_after REAL, created REAL,
  state TEXT DEFAULT 'queued', error TEXT, tries INTEGER DEFAULT 0);
CREATE INDEX IF NOT EXISTS jobs_queue ON jobs(state, run_after);
CREATE TABLE IF NOT EXISTS tokens (
  id INTEGER PRIMARY KEY, name TEXT, prefix TEXT, token_hash TEXT UNIQUE, created REAL, last_used REAL);
CREATE TABLE IF NOT EXISTS learned (
  id INTEGER PRIMARY KEY, device_id TEXT, t REAL, profile TEXT, data TEXT);
CREATE INDEX IF NOT EXISTS learned_profile ON learned(profile, t);
"""

_local = threading.local()
_path = {"value": ""}


def configure(path: str) -> None:
  _path["value"] = path
  _local.__dict__.clear()
  with connect() as c:
    c.executescript(SCHEMA)
    for table, column, kind in MIGRATIONS:  # CREATE TABLE IF NOT EXISTS never adds a column to an existing table
      if column not in {row["name"] for row in c.execute(f"PRAGMA table_info({table})")}:
        c.execute(f"ALTER TABLE {table} ADD COLUMN {column} {kind}")


# Columns added after a release, for databases made before them.
#   segments.gone: when the device's inventory stopped listing the segment (deleted on the comma). on_device keeps the
#   last listing, so the files that never arrived can still be named ("missed sync").
MIGRATIONS = (("segments", "gone", "REAL"),)


def connect() -> sqlite3.Connection:
  conn = getattr(_local, "conn", None)
  if conn is not None and getattr(_local, "path", None) == _path["value"]:
    return conn
  conn = sqlite3.connect(_path["value"], timeout=30, isolation_level=None, check_same_thread=False)
  conn.row_factory = sqlite3.Row
  conn.execute("PRAGMA journal_mode=WAL")
  conn.execute("PRAGMA synchronous=NORMAL")
  conn.execute("PRAGMA busy_timeout=30000")
  conn.execute("PRAGMA cache_size=-8000")  # 8 MB
  _local.conn, _local.path = conn, _path["value"]
  return conn


def q(sql: str, *args) -> list[sqlite3.Row]:
  return connect().execute(sql, args).fetchall()


def one(sql: str, *args) -> sqlite3.Row | None:
  return connect().execute(sql, args).fetchone()


def run(sql: str, *args) -> sqlite3.Cursor:
  return connect().execute(sql, args)


class transaction:
  def __enter__(self):
    connect().execute("BEGIN IMMEDIATE")
    return connect()

  def __exit__(self, kind, value, tb):
    connect().execute("COMMIT" if kind is None else "ROLLBACK")
    return False


def loads(text, default=None):
  if not text:
    return default
  try:
    return json.loads(text)
  except (TypeError, ValueError):
    return default


def dumps(value) -> str:
  return json.dumps(value, separators=(",", ":"), default=str)


def get_meta(key: str, default=None):
  row = one("SELECT value FROM meta WHERE key=?", key)
  return loads(row["value"], default) if row else default


def set_meta(key: str, value) -> None:
  run("INSERT INTO meta(key, value) VALUES(?, ?) ON CONFLICT(key) DO UPDATE SET value=excluded.value", key, dumps(value))


# ---- jobs -----------------------------------------------------------------------------------------------------------
def enqueue(kind: str, key: str, delay: float = 0.0, max_wait: float = 300.0) -> None:
  """Queue a job once: a queued job with the same kind and key moves later by `delay` (so a burst of uploads builds a
  drive's video once), but never more than `max_wait` after it was first queued."""
  now = time.time()
  with transaction():
    row = one("SELECT id, created FROM jobs WHERE kind=? AND key=? AND state='queued'", kind, key)
    if row is None:
      run("INSERT INTO jobs(kind, key, run_after, created) VALUES(?, ?, ?, ?)", kind, key, now + delay, now)
    elif delay > 0:
      run("UPDATE jobs SET run_after=? WHERE id=?", min(now + delay, row["created"] + max_wait), row["id"])


def claim() -> sqlite3.Row | None:
  now = time.time()
  with transaction():
    row = one("SELECT * FROM jobs WHERE state='queued' AND run_after<=? ORDER BY run_after, id LIMIT 1", now)
    if row is not None:
      run("UPDATE jobs SET state='running', tries=tries+1 WHERE id=?", row["id"])
  return row


def finish(job_id: int, error: str | None = None) -> None:
  if error is None:
    run("DELETE FROM jobs WHERE id=?", job_id)
  else:
    run("UPDATE jobs SET state='error', error=? WHERE id=?", error[:2000], job_id)


def requeue_running() -> None:
  """After a restart: jobs that were running when the worker stopped run again."""
  run("UPDATE jobs SET state='queued' WHERE state='running'")
