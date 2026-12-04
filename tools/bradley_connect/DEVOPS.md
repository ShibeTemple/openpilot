# Deploying Bradley Connect

This guide is for the operator (person or agent) who deploys Bradley Connect on the Docker host behind Portainer.
Read [README.md](README.md) for what the app does.

The result:

- **One container**, capped at 512 MB of RAM. It holds the web app, a worker process and its own Tailscale node.
- **The web app is on the tailnet only**, at `https://bradley-connect.<tailnet>.ts.net`, with a real certificate from
  `tailscale serve`. No port is published for it.
- **One LAN port, 8640**, for the comma when it joins the datacenter Wi-Fi without Tailscale. It accepts only pairing
  (which needs a code shown in the web app) and uploads from paired devices (which need a device token).
- **One volume, `/data`**, holding the drives, the SQLite database and the Tailscale node's identity.

## 1. Prerequisites

- A Docker host managed by Portainer (standalone Docker is fine), on x86-64 or arm64.
- **Disk:** plan on about 25 GB per 10 hours of driving with full logs on (the default), or about 4 GB without them.
- **CPU:** the worker uses one core in bursts after each sync.
- **Tailscale admin access, to set up three things:**
  - **MagicDNS and HTTPS certificates:** admin console › DNS. Both must be on for `tailscale serve` to get a certificate.
  - **An auth key:** admin console › Settings › Keys › Generate auth key. Make it one-off (not reusable) and
    not ephemeral. Pre-approve it if device approval is on. Optionally tag it `tag:bradley-connect`, which needs that tag
    in `tagOwners`. The key is used once, on first start. After that the node's identity lives in `/data/tailscale`.
  - **ACLs:** only needed if the tailnet's policy restricts traffic. Let the owner's devices reach
    `bradley-connect:443`, and the comma reach `bradley-connect:443` and `bradley-connect:8640`.
    Nothing else needs to reach the node. A grants example, assuming the tag:
    ```json
    {"src": ["autogroup:member"], "dst": ["tag:bradley-connect"], "ip": ["tcp:443", "tcp:8640"]}
    ```
- **Never commit the auth key** or paste it into a compose file that lives in git.

## 2. Build the image

Portainer can build from the stack's Git repository, but the repository is private. Building on the host is simpler:

```sh
git clone --depth 1 --branch mazda-starpilot --filter=blob:none --sparse https://github.com/ShibeTemple/openpilot.git bc-src
cd bc-src && git sparse-checkout set tools/bradley_connect
docker build -t bradley-connect:1.0.0 tools/bradley_connect
```

- **Branch:** use whichever branch the owner names. The server is on `claude/bradley-toggles-tuning-bug-ujfjdt` until it
  is merged into `mazda-starpilot`.
- **Credentials:** cloning needs a GitHub credential with read access to the repository.
- **What the build pulls:** `python:3.12-slim`, `tailscale/tailscale:v1.104.7` (only its two binaries are copied), Debian
  packages (`ffmpeg`) and PyPI wheels.

## 3. Put the auth key on the host

```sh
sudo install -d -m 700 /opt/bradley-connect
sudo sh -c 'umask 077; cat > /opt/bradley-connect/ts_authkey'   # paste the key, Enter, Ctrl-D
sudo chown 10001 /opt/bradley-connect/ts_authkey               # the container runs as uid 10001
```

## 4. Deploy the stack in Portainer

Go to **Stacks › Add stack › Web editor**, name the stack `bradley-connect` and paste this. Change the two `BC_ADDRESSES`
values; the comments explain them.

```yaml
services:
  bradley-connect:
    image: bradley-connect:1.0.0
    container_name: bradley-connect
    restart: unless-stopped
    mem_limit: 512m
    environment:
      BC_TAILSCALE: "1"
      TS_HOSTNAME: bradley-connect
      TS_AUTHKEY_FILE: /run/secrets/ts_authkey
      # Shown on the pairing screen. First the tailnet name (fill in after step 5), then this host's LAN address.
      BC_ADDRESSES: "bradley-connect.<tailnet>.ts.net,http://<host LAN IP>:8640"
      # BC_ALLOWED_USERS: "owner@example.com"
    ports:
      - "8640:8640"
    volumes:
      - bradley-connect-data:/data
    secrets:
      - ts_authkey
volumes:
  bradley-connect-data:
secrets:
  ts_authkey:
    file: /opt/bradley-connect/ts_authkey
```

- **Restricting the LAN port:** if the host firewall can limit who reaches 8640, allow only the Wi-Fi subnet the comma
  joins. The port is not useful to anything else.
- **Two Tailscale notes:**
  - The node signs in once. Afterwards you can delete `/opt/bradley-connect/ts_authkey` and the secret.
  - Turn off key expiry for the node in the admin console (Machines › bradley-connect › Disable key expiry), or it
    drops off the tailnet after 180 days.

## 5. Check it

```sh
docker logs bradley-connect                     # "Bradley Connect: web app on 127.0.0.2:8641, devices on 0.0.0.0:8640 ..."
docker exec bradley-connect tailscale --socket=/data/tailscale/tailscaled.sock status
docker exec bradley-connect tailscale --socket=/data/tailscale/tailscaled.sock serve status
curl -fsS http://<host LAN IP>:8640/healthz     # ok
```

Then, from a device on the tailnet:

1. Open `https://bradley-connect.<tailnet>.ts.net`. The web app loads. **Settings › Server** shows Tailscale `Running`
   and the node's name.
2. Put that name into `BC_ADDRESSES` and redeploy the stack.

What to check when something fails:

- **`tailscale serve` complains about certificates:** HTTPS certificates are off in the admin console (DNS page). The
  container retries on its own every 30 s.
- **Settings › Server shows a sign-in link:** the auth key was missing or already used. Open the link and approve the
  node, or put a fresh key in place and restart.
- **The web app answers 403:** `BC_ALLOWED_USERS` doesn't include that Tailscale login. Tagged devices send no login,
  so they are refused whenever the list is set.

## 6. Pair the comma

The owner does this from the car.

1. In the web app, open **Devices › Add device**. It shows a 6-character code, valid for ten minutes.
2. On the comma, open **Settings › Network › Advanced** and tap **SET UP** next to Bradley Connect.
3. Enter the server address:
   - **Tailscale on the comma** (the Tailscale row on the same screen, signed in with its QR code): enter the tailnet
     name. A bare `*.ts.net` name means HTTPS.
   - **Home Wi-Fi only:** enter `http://<host LAN IP>:8640`.
4. Type the code. The web app notices the pairing by itself.

From then on the comma syncs whenever the car is off and the server is reachable. **SYNC** on the same screen syncs
right away. **Ghost mode** (same screen, on by default) keeps the comma away from every comma.ai server.

## 7. Agent access (Claude)

The owner creates a token in **Settings › Agent access** and hands it over out of band. The token is shown once and
starts with `bca_`.

- **Calls:** `Authorization: Bearer <token>`; the README lists them. The most useful one is
  `GET /api/v1/download?kind=claude&recent=7d`.
- **Who can use it:** only something on the tailnet. A Claude Code session on a tailnet machine can call the API
  directly. A cloud session cannot; the owner downloads the zip from the web app and uploads it to the chat instead.
- **Storage:** keep the token in a secret store, never in git.

## Configuration

Everything is an environment variable:

| Variable | Default | Meaning |
| --- | --- | --- |
| `BC_DATA` | `/data` | Data directory: drives, database, Tailscale state. |
| `BC_TAILSCALE` | `0` | Run the embedded Tailscale node and publish the web app with `tailscale serve`. |
| `TS_HOSTNAME` | `bradley-connect` | The node's tailnet name. |
| `TS_AUTHKEY_FILE` / `TS_AUTHKEY` | | Auth key for the first sign-in. Prefer the file. |
| `BC_ADDRESSES` | | Comma-separated addresses shown on the pairing screen. |
| `BC_ALLOWED_USERS` | | Comma-separated Tailscale logins allowed in the web app. Empty: anyone on the tailnet. Agent tokens are not affected. |
| `BC_UI_HOST` / `BC_UI_PORT` | `127.0.0.2` with Tailscale, else `127.0.0.1` / `8641` | The web app's listener. Without Tailscale, set `0.0.0.0` and publish the port yourself, behind your own TLS and authentication. |
| `BC_DEVICE_HOST` / `BC_DEVICE_PORT` | `0.0.0.0` / `8640` | The device listener (pairing and uploads only). |
| `BC_LAN_UI` | `0` | Also serve the web app on the device port. Leave it off: that would put the web app on the LAN with no login. |
| `BC_RLOGS` | `all` | Starting value for Settings › Full logs: `all`, `requested` or `none`. |
| `BC_MAX_UPLOAD_MB` | `4096` | Largest single file a device may upload. |
| `BC_WORKER_RSS_MB` | `300` | The worker restarts itself above this RSS, to hand memory back. |
| `BC_NAME` | `Bradley Connect` | Name shown in the app and in downloads. |

Why the web app defaults to `127.0.0.2` with Tailscale:

- Userspace `tailscaled` forwards connections from other tailnet machines to `127.0.0.1:<port>`.
- A web app on `127.0.0.1` could therefore be reached directly, skipping `tailscale serve` and its
  `Tailscale-User-Login` header, which `BC_ALLOWED_USERS` depends on.
- `tailscale serve` is pointed at `127.0.0.2`, which tailnet peers can't reach.

## Memory

Measured with `mem_limit: 512m`, with 8 drives syncing (72 files plus HD video), every job running, and four
whole-library zips downloading at once:

- **Peak:** the cgroup peaked at about 200 MB, page cache included.
- **Logs:** decompressed into a temporary file on the volume and memory-mapped. A 145 MB rlog costs the worker about
  24 MB of its own memory; the rest is page cache, which the kernel reclaims.
- **The worker:** a separate process that restarts above `BC_WORKER_RSS_MB`.

## Backups and updates

- **Backup:** stop the container and copy the volume.
- **Database only, while running:**
  `docker exec bradley-connect python -c "import sqlite3; sqlite3.connect('/data/bradley_connect.db').backup(sqlite3.connect('/data/backup.db'))"`
- **What to back up:**
  - The drives (`/data/store`) are the bulk.
  - The database and `/data/tailscale` matter most. Losing `/data/tailscale` means signing the node in again.
- **Updating:** pull the branch, rebuild the image with a new tag, change the tag in the stack and redeploy. Data and
  pairing carry over.
