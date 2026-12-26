# Bradley Connect

A self-hosted stand-in for comma connect, built for this branch. The comma sends its drives here, never to comma.ai.
You browse them, watch the road video and see how each steering tune drove. Claude, or any script, can pull logs through
a token.

- **Drives**:
  - a grid of drives grouped by day, each with its thumbnail and duration, and a hover scrub through the drive;
  - the share of time openpilot was engaged, and the steering tune used;
  - star, select and download.
- **Drive page**:
  - the road video, with speed, engagement and the latest steering event over it;
  - a timeline of steering, takeovers, bookmarks and alerts; drag it to seek;
  - signal charts for speed, lateral acceleration (requested vs actual) and steering torque (requested vs sent), with
    the rate-limited gap shaded. View the whole drive or zoom to 5 or 1 minute; the zoomed view follows the video.
  - side panels:
    - the steering watch counts (late, overshoot, sharp, takeover), per 10 minutes;
    - the tune's settings, and its learned values against its baseline;
    - a filterable event list;
    - a GPS trace (drawn locally, no map service);
    - per-segment upload state and the software version.
  - Get HD fetches the full-resolution road camera; Get full logs fetches the rlogs.
- **Tune**:
  - every tune side by side: corrections per 10 minutes of openpilot steering, clean curves, rate-limit hold-back and
    engagement;
  - drive-by-drive charts for each correction kind;
  - the history of each learned value (steer delay, friction, lat accel factor, steer ratio) against the tune's
    baseline;
  - the steer delay by speed.
- **Devices**: pairing with a 6-character code, and each comma's status: Ghost mode, tune, version, last sync, storage.
- **Settings**:
  - which drives send full 100 Hz logs;
  - units;
  - agent tokens;
  - storage;
  - the server's addresses.

The comma side is in `openpilot/starpilot/bradley/connect/`. It syncs on its own when the car is off (or on with openpilot neither engaged nor steering, and the comma not hot or low on memory) and the comma is on unmetered
Wi-Fi that reaches the server, directly or through Tailscale on the comma. Ghost mode, which is on by default, keeps it
off every comma.ai server.

The server serves HTTPS at a name on your tailnet (`BC_HOSTNAME`, for example `bradley-connect.comma.internal`):

- **Certificate:** the one your infra admin issues. Until it exists, a self-signed one the server makes.
- **Who gets in:** the web app asks for a password. Agent tokens need none.
- **The comma:** it connects even over a certificate it can't verify. It pins the certificate it paired over. When
  the certificate changes, it pins the new one only after the server proves it holds the comma's token. DEVOPS.md has
  the details. It reaches the tailnet through its own Tailscale, and looks up `comma.internal` names with Tailscale's
  resolver.

The server joins the tailnet either through the Docker host or as its own node (`BC_TAILSCALE=1`).

## Running it

Deployment, Tailscale and pairing are in [DEVOPS.md](DEVOPS.md). To run it from a checkout:

```sh
cd tools/bradley_connect
pip install -r requirements.txt          # and ffmpeg on the PATH
BC_DATA=./data BC_UI_HOST=0.0.0.0 python -m bradley_connect
# web app on :8641 (no password: keep it local), devices on :8640
BC_DATA=./data BC_HOSTNAME=bradley-connect.comma.internal BC_TLS_CERT=./certs/tls.crt BC_TLS_KEY=./certs/tls.key python -m bradley_connect
# also HTTPS on :8443 (self-signed until ./certs has a pair; password in ./data/web_password), redirect on :8080
```

Tests: `PYTHONPATH=tools/bradley_connect python -m pytest tools/bradley_connect/tests`.
After changing the log schema, `tools/bradley/extract_lateral.py` or `steerwatch.py`, run `python tools/bradley_connect/sync_vendor.py`. The image carries copies of these files, and `tests/test_vendor.py` fails while a copy is out of date.

## Memory

The whole container stays under 512 MB, measured with `mem_limit: 512m`:

- **Web process.** Starlette with no ORM. Files and zips stream in 1 MB pieces, so nothing is built in memory.
- **Worker process.** A separate process does the heavy work: parsing logs, thumbnails and charts. It restarts itself
  once its RSS passes `BC_WORKER_RSS_MB` (300 by default), which returns the memory that Python and capnp hold on to.
- **Video.** ffmpeg only copies streams and never re-encodes. That costs CPU rather than RAM.
- **Database.** SQLite in WAL mode.

## Agent API

Create a token in **Settings › Agent access**. A token reads everything the web app shows, but it cannot change
anything on a comma. Send it as `Authorization: Bearer bca_…`:

| Call | What it returns |
| --- | --- |
| `GET /api/v1/drives?limit=20&profile=claude&starred=1&before=<t>` | Drive cards, newest first. Pass `next_before` back as `before` for the next page. |
| `GET /api/v1/drives/<id or route name>` | One drive: totals, tune, settings, learned values, steering-watch events, segments and files. |
| `GET /api/v1/drives/<id>/timeline` | The drive's chart series (speed, lateral, torque, engagement), about 10 Hz. |
| `GET /api/v1/download?kind=claude&recent=7d` | A zip, streamed. Select drives with `recent=24h\|7d\|2w`, `routes=<id>,<id>` or `all=1`. |
| `GET /api/v1/download/estimate?...` | The zip's size before you download it. |
| `GET /api/v1/learned?profile=claude` | Every learned-value reading for each tune, oldest first. |
| `GET /api/v1/trends` | Per-drive steering-watch rates for each tune. |
| `GET /api/v1/devices`, `GET /api/v1/status` | Devices and server status. |

Download kinds:

- **`claude`**: what a tuning session needs. Per segment, the `extract_lateral` arrays (`.npz`) and metadata
  (`.json`), taken from the rlog (or from the qlog until the rlog arrives). Plus each drive's totals, tune, learned
  values and steering-watch events, the learned-value history and a README. No GPS, no video.
  `light=1` keeps every 10th sample of the 100 Hz arrays, about 10 times smaller, for chat uploads.
- **`logs`**: the raw qlogs and rlogs, plus the steering-watch files. These are what
  `tools/bradley/extract_lateral.py` reads.
- **`full`**: `logs` plus each segment's small road video.

```sh
curl --cacert comma-internal-ca.pem -H "Authorization: Bearer $BC_TOKEN" -o week.zip \
  "https://bradley-connect.comma.internal/api/v1/download?kind=claude&recent=7d"   # -k while the certificate is self-signed
```

## Prior art

Read while designing this:

- [RetroPilot server](https://github.com/RetroPilot/retropilot-server): a self-hosted comma backend that emulates
  comma's API.
- [Tailscale userspace networking](https://tailscale.com/docs/concepts/userspace-networking).

Bradley Connect speaks its own small protocol instead of emulating comma's, so stock athena and uploader code never runs.
