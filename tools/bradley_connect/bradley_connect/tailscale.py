"""Optional embedded Tailscale (BC_TAILSCALE=1), so the web app exists only on your tailnet.

tailscaled runs in userspace mode (no /dev/net/tun, no extra container privileges), with its state in
<data>/tailscale so the node keeps its name and keys across restarts. The first start signs in with an auth key from
TS_AUTHKEY_FILE (a Docker secret) or TS_AUTHKEY; later starts need none. Then `tailscale serve` publishes the web app at
https://<TS_HOSTNAME>.<tailnet>.ts.net with a real certificate. Inbound tailnet connections also reach the device port
(8640) on the node's 100.x address.

With BC_HOSTNAME (HTTPS at a name like bradley-connect.comma.internal, pointed at this node's tailnet address) the node
instead passes port 443 straight through to the server's own HTTPS listener (and 80 to its redirect), so whoever
connects gets the server's certificate, the one the comma pins, and the web app's password applies.
"""
# ruff: noqa: TID251  (the server stores wall-clock times)
import json
import os
import shutil
import subprocess
import threading
import time

from bradley_connect import db

TAILSCALED = shutil.which("tailscaled") or "/usr/local/bin/tailscaled"
TAILSCALE = shutil.which("tailscale") or "/usr/local/bin/tailscale"


class Node:
  def __init__(self, data_dir: str, hostname: str, ui_port: int, authkey_file: str = "", ui_host: str = "127.0.0.2",
               https_port: int = 0, http_port: int = 0):
    self.https_port, self.http_port = https_port, http_port
    self.dir = os.path.join(data_dir, "tailscale")
    self.socket = os.path.join(self.dir, "tailscaled.sock")
    self.hostname = hostname
    self.ui_port = ui_port
    self.ui_host = ui_host
    self.authkey_file = authkey_file
    self.proc: subprocess.Popen | None = None
    self._stop = threading.Event()

  def _cli(self, *args, timeout: float = 30.0) -> subprocess.CompletedProcess:
    return subprocess.run([TAILSCALE, f"--socket={self.socket}", *args], capture_output=True, text=True, timeout=timeout,
                          check=False)

  def _authkey(self) -> str:
    if self.authkey_file:
      try:
        with open(self.authkey_file) as f:
          return f.read().strip()
      except OSError:
        pass
    return os.environ.get("TS_AUTHKEY", "").strip()

  def _start_daemon(self) -> None:
    os.makedirs(self.dir, mode=0o700, exist_ok=True)
    self.proc = subprocess.Popen([TAILSCALED, "--tun=userspace-networking", f"--statedir={self.dir}",
                                  f"--socket={self.socket}", "--port=41641"],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, start_new_session=True)

  def _target_host(self) -> str:
    return "127.0.0.1" if self.ui_host in ("0.0.0.0", "", "::") else self.ui_host

  def status(self) -> dict:
    try:
      data = json.loads(self._cli("status", "--json", timeout=10).stdout or "{}")
    except (OSError, ValueError, subprocess.TimeoutExpired):
      return {"state": "starting"}
    me = data.get("Self") or {}
    return {"state": data.get("BackendState", ""), "name": (me.get("DNSName") or "").rstrip("."),
            "ips": me.get("TailscaleIPs") or [], "auth_url": data.get("AuthURL") or ""}

  def _up(self) -> None:
    status = self.status()
    if status.get("state") != "Running":
      args = ["up", f"--hostname={self.hostname}", "--accept-dns=false", "--timeout=120s"]
      key = self._authkey()
      if key:
        args.append(f"--auth-key={key}")
      result = self._cli(*args, timeout=150)
      if result.returncode != 0:
        print(f"tailscale up: {result.stderr.strip()[-400:]}", flush=True)
    for command in self.serve_commands():
      result = self._cli(*command)
      if result.returncode != 0:
        hint = "" if self.https_port else " (enable HTTPS certificates in the Tailscale admin console, DNS page)"
        print(f"tailscale {' '.join(command[:3])}: {result.stderr.strip()[-400:]}{hint}", flush=True)

  def serve_commands(self) -> list[list[str]]:
    commands = [["serve", "reset"]]  # this node's serve config is ours: start from nothing each time
    if self.https_port:
      commands.append(["serve", "--bg", "--tcp=443", f"tcp://127.0.0.1:{self.https_port}"])
      if self.http_port:
        commands.append(["serve", "--bg", "--tcp=80", f"tcp://127.0.0.1:{self.http_port}"])
    else:
      commands.append(["serve", "--bg", "--https=443", f"http://{self._target_host()}:{self.ui_port}"])
    return commands

  def _record(self) -> None:
    status = self.status()
    db.set_meta("tailscale_status", {**status, "t": time.time()})
    if status.get("name"):
      db.set_meta("tailscale_name", status["name"])

  def run(self) -> None:
    """Keep tailscaled running; a thread for the server's lifetime."""
    backoff = 2.0
    while not self._stop.is_set():
      if self.proc is None or self.proc.poll() is not None:
        self._start_daemon()
        for _ in range(50):
          if os.path.exists(self.socket):
            break
          time.sleep(0.2)
        try:
          self._up()
          backoff = 2.0
        except (OSError, subprocess.TimeoutExpired) as e:
          print(f"tailscale: {e}", flush=True)
          backoff = min(backoff * 2, 120.0)
      try:
        self._record()
      except Exception as e:
        print(f"tailscale status: {e}", flush=True)
      self._stop.wait(30.0 if backoff <= 2.0 else backoff)

  def stop(self) -> None:
    self._stop.set()
    if self.proc is not None and self.proc.poll() is None:
      self.proc.terminate()
      try:
        self.proc.wait(timeout=10)
      except subprocess.TimeoutExpired:
        self.proc.kill()
