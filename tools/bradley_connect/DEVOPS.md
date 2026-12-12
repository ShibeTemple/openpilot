# Deploying Bradley Connect

This guide is for the operator (person or agent) who deploys Bradley Connect on the Docker host behind Portainer.
Read [README.md](README.md) for what the app does.

The result:

- **One container**, capped at 512 MB of RAM. It holds the web app and a worker process.
- **HTTPS at a name on the tailnet**, `https://bradley-connect.comma.internal` in this guide. `comma.internal` exists
  only on the tailnet, so everything that uses Bradley Connect (browsers, the comma, agents) reaches it over Tailscale.
  Any name works, including `comma.internal` itself; set it in `BC_HOSTNAME`.
  - The web app and the comma both use it.
  - The web app asks for a password.
  - The certificate comes from the infra admin. Until it exists, or if it can't be used, the container serves a
    self-signed certificate it makes itself. Browsers then show a warning you can click through. The comma connects
    anyway, as described in [How the comma trusts the certificate](#how-the-comma-trusts-the-certificate).
- **One volume, `/data`**, holding the drives, the SQLite database, the web app's password and the self-signed
  certificate.

There are two ways to put it on the tailnet; step 4 shows both:

- **A. The Docker host is on the tailnet:** publish the container's ports on the host.
- **B. The container is its own tailnet node** (`BC_TAILSCALE=1`): the host needs no Tailscale.

## 1. What the host needs

**Installed on the host.** Nothing for the app itself, because Python, ffmpeg and the libraries are all inside the
image. The operator needs:

| What | Why |
| --- | --- |
| Docker Engine with Compose v2, managed by Portainer (standalone Docker is fine), x86-64 or arm64 | Runs the container. |
| `git` | Clones the source to build the image. |
| A GitHub credential with read access to `ShibeTemple/openpilot` | The repository is private. |
| `curl` and `openssl` | Only for the checks in step 6. |

**Outbound access, at build time only:**

| Host | What comes from it |
| --- | --- |
| `github.com` | The source. |
| Docker Hub (`registry-1.docker.io`, `auth.docker.io`, `production.cloudflare.docker.com`) | The `python:3.12-slim` and `tailscale/tailscale:v1.104.7` images. The Tailscale image is only copied from. |
| `deb.debian.org` | `ffmpeg` and `ca-certificates`. |
| `pypi.org`, `files.pythonhosted.org` | The Python wheels in `requirements.txt`. |

At run time the container needs no internet access.

**Capacity:**

- **Disk:** plan on about 25 GB per 10 hours of driving with full logs on (the default), or about 4 GB without them.
- **CPU:** the worker uses one core in bursts after each sync.

**On the tailnet** (Tailscale admin console):

- **A DNS record:** `bradley-connect.comma.internal`, pointing at the server's tailnet address:
  - **Shape A:** the host's `100.x` address.
  - **Shape B:** the container node's `100.x` address:
    `docker exec bradley-connect tailscale --socket=/data/tailscale/tailscaled.sock ip -4`.
  - **Or:** a subnet address, if the host sits behind a subnet router.

  The record lives in the DNS server that answers for `comma.internal`, set as a split-DNS nameserver for
  `comma.internal` on the DNS page.
- **Access controls:** if the policy restricts traffic, let the owner's devices and the comma reach the server on TCP
  443 (and 80 for the redirect). The comma also needs the `comma.internal` nameserver on port 53.
- **A subnet router, if used:** its routes must be approved.
- **No TLS-terminating proxy in front of 443.** The container must terminate TLS itself, because the comma checks the
  certificate the server itself serves. If something else already holds 443:
  - pass this name through at the TCP level (SNI passthrough); or
  - publish the container on another port (e.g. `100.x.y.z:8444:8443`). Then:
    - pair the comma with `<name>:<port>` (it tries HTTPS first on that port, then plain HTTP);
    - set `BC_ADDRESSES=<name>:<port>` so the pairing screen shows the port;
    - set `BC_PUBLIC_HTTPS_PORT=<port>` so the plain-HTTP redirect keeps the port (or turn it off with `BC_HTTP_PORT=0`);
    - never put the port in `BC_HOSTNAME`: that is checked against the certificate's names.

## 2. Build the image

```sh
git clone --depth 1 --branch mazda-starpilot --filter=blob:none --sparse https://github.com/ShibeTemple/openpilot.git bc-src
cd bc-src && git sparse-checkout set tools/bradley_connect
docker build -t bradley-connect:1.2.3 tools/bradley_connect
```

## 3. The certificate

**What the infra admin hands over**, as two PEM files:

| File | Contents |
| --- | --- |
| `tls.crt` | The certificate for `bradley-connect.comma.internal` (in its subject alternative names; a wildcard `*.comma.internal` is fine), followed by any intermediate certificates. |
| `tls.key` | Its private key, unencrypted. |

**Where they go:** in `/opt/bradley-connect/certs`, owned by uid 10001, the container's user:

```sh
sudo install -d -m 700 -o 10001 /opt/bradley-connect/certs
sudo install -m 600 -o 10001 tls.crt tls.key /opt/bradley-connect/certs/
```

**Without the files:** deploy anyway. The container serves its own self-signed certificate until the files appear.

**Renewing:** replace both files. The container checks them every 30 seconds and loads a new, usable pair without a
restart.

- **A pair it can't use** (unreadable, or a key that doesn't match) is refused, and the previous certificate stays
  in use.
- **Problems that don't stop it** (expired, expiring within 14 days, not issued for the name) are served anyway and
  shown in **Settings › Server** and the log.

## 4. Deploy the stack in Portainer

Go to **Stacks › Add stack › Web editor**, name the stack `bradley-connect` and paste one of these.

**Shape A: the Docker host is on the tailnet.** Bind the ports to the host's tailnet address (`100.x.y.z` below) so
they aren't on the LAN too:

```yaml
services:
  bradley-connect:
    image: bradley-connect:1.2.3
    container_name: bradley-connect
    restart: unless-stopped
    mem_limit: 512m
    environment:
      BC_HOSTNAME: bradley-connect.comma.internal
      BC_TLS_CERT: /certs/tls.crt
      BC_TLS_KEY: /certs/tls.key
    ports:
      - "100.x.y.z:443:8443"
      - "100.x.y.z:80:8080"
    volumes:
      - bradley-connect-data:/data
      - /opt/bradley-connect/certs:/certs:ro
volumes:
  bradley-connect-data:
```

Binding to the tailnet address needs Tailscale up on the host before Docker starts the stack, which is the usual
order at boot. `restart: unless-stopped` retries otherwise.

**Shape B: the container is its own tailnet node.** No ports are published. The node passes 443 and 80 straight
through to the server, so the comma and browsers get the server's own certificate.

Before deploying, in the Tailscale admin console:

- **Auth key:** generate a one-off, pre-approved auth key (Settings › Keys). Put it in
  `/opt/bradley-connect/ts_authkey`, mode 600, owned by uid 10001. Delete it after the first start: the node's
  identity then lives in `/data/tailscale`.
- **Key expiry:** after the first start, turn it off for the node (Machines › bradley-connect).

```yaml
services:
  bradley-connect:
    image: bradley-connect:1.2.3
    container_name: bradley-connect
    restart: unless-stopped
    mem_limit: 512m
    environment:
      BC_HOSTNAME: bradley-connect.comma.internal
      BC_TLS_CERT: /certs/tls.crt
      BC_TLS_KEY: /certs/tls.key
      BC_TAILSCALE: "1"
      TS_HOSTNAME: bradley-connect
      TS_AUTHKEY_FILE: /run/secrets/ts_authkey
    volumes:
      - bradley-connect-data:/data
      - /opt/bradley-connect/certs:/certs:ro
    secrets:
      - ts_authkey
volumes:
  bradley-connect-data:
secrets:
  ts_authkey:
    file: /opt/bradley-connect/ts_authkey
```

- **Ports:**
  - **8443 (HTTPS):** carries the web app and the comma.
  - **8080:** only redirects to `https://<BC_HOSTNAME>`.
  - **8640:** a plain-HTTP device port. Not needed: the comma uses 443.
- **The web app's password:**
  - **By default:** the container makes one on first start and keeps it in `/data/web_password`.
  - **To choose it:** put it in a file, mount the file, and set `BC_PASSWORD_FILE` to its path inside the container.
  - **Changing it:** signs every browser out.

## 5. Hand over the password

```sh
docker exec bradley-connect cat /data/web_password
```

Give it to the owner out of band. Never put it in git, a ticket or chat logs.

## 6. Check it

```sh
docker logs bradley-connect
#   Bradley Connect TLS: serving the certificate from /certs/tls.crt; SHA-256 ...
#   (or: serving a self-signed certificate for bradley-connect.comma.internal (no certificate at /certs/tls.crt); SHA-256 ...)
#   Bradley Connect: https://bradley-connect.comma.internal on port 8443, redirect from port 8080
curl -fsS --cacert <internal CA>.pem https://bradley-connect.comma.internal/healthz   # ok   (-k while self-signed)
curl -sI http://bradley-connect.comma.internal/ | grep -i location                     # https://bradley-connect.comma.internal/
echo | openssl s_client -connect bradley-connect.comma.internal:443 -servername bradley-connect.comma.internal 2>/dev/null \
  | openssl x509 -noout -subject -ext subjectAltName -enddate -fingerprint -sha256
```

The SHA-256 fingerprint should match the one in the log and in **Settings › Server**.

Then open `https://bradley-connect.comma.internal` in a browser and sign in with the password. **Settings › Server**
shows:

- whether the certificate is the issued one or self-signed;
- its expiry date and fingerprint;
- any problems.

What to check when something fails:

| Symptom | Cause |
| --- | --- |
| The browser warns about the certificate | It is self-signed (look in Settings › Server for why), or the browser doesn't trust the internal CA. |
| **Settings › Server** says "new file not loaded" | The replacement pair can't be used. The message says why. |
| The name doesn't resolve | Check the record and the split-DNS nameserver for `comma.internal`, and that the client is on the tailnet and uses Tailscale's DNS. |
| The comma says "could not prove it is your server" | A different server or a proxy answers at that address, or the data volume was replaced. Pair again. |

## 7. Pair the comma

The owner does this from the car.

1. On the comma, open **Settings › Network › Advanced**. Install and turn on **Tailscale**, then sign the comma in
   with the QR code. The server is only on the tailnet, so this comes first.
2. In the web app, open **Devices › Add device**. It shows a 6-character code, valid for ten minutes.
3. On the comma, tap **SET UP** next to Bradley Connect and enter `bradley-connect.comma.internal`.
4. Type the code. The web app notices the pairing by itself.

How the comma reaches a tailnet-only name:

- **Its Tailscale runs in userspace mode,** and only Bradley Connect uses it. It accepts the tailnet's DNS settings
  and subnet routes, which changes nothing else on the comma.
- **Name lookup:** the comma looks up `comma.internal` names through Tailscale's resolver (`100.100.100.100`), then
  connects to that address through Tailscale.
- **Fallback:** if the lookup fails, pair with `https://<server's 100.x address>` instead.

From then on the comma syncs whenever the car is off and the server is reachable. **SYNC** on the same screen syncs
right away. **Ghost mode** (same screen, on by default) keeps the comma away from every comma.ai server.

### How the comma trusts the certificate

The comma usually can't verify the certificate: a self-signed one can't be verified at all, and the comma doesn't
have the internal CA. So it works like this:

1. **Pairing:** if the certificate can't be verified, the comma pairs anyway (trust on first use) and pins the
   certificate's SHA-256, which the server reports in its pairing reply. Verification is skipped, but the pairing code
   still has to match.
2. **Every sync after that:** only the pinned certificate is accepted, whatever its name or issuer. A certificate the
   comma can verify normally (for example one from a public CA, or behind `tailscale serve`) is also accepted.
3. **When the certificate changes** (the admin's certificate replaces the self-signed one, or a renewal):
   - The comma asks the server to prove itself before sending its token.
   - The server answers with an HMAC, keyed with the hash of this comma's token, over a fresh nonce and the
     fingerprint of the certificate it serves.
   - Only the real server holds that hash. If the proof checks out, the comma pins the new certificate and carries on.
     Otherwise it stops with "could not prove it is your server" and sends nothing.

The same goes for a server reached by IP address: names aren't checked once a certificate is pinned.

## 8. Agent access (Claude)

The owner creates a token in **Settings › Agent access** and hands it over out of band. The token is shown once and
starts with `bca_`.

- **Calls:**
  - Send `Authorization: Bearer <token>` to `https://bradley-connect.comma.internal`. A token needs no password.
  - The README lists the calls. The most useful one is `GET /api/v1/download?kind=claude&recent=7d`.
- **Certificates:** pass `--cacert` with the internal CA (or `-k` while the certificate is self-signed).
- **Who can use it:** only something on the tailnet. A cloud Claude Code session cannot reach it. The owner downloads
  the zip from the web app and uploads it to the chat instead.
- **Storage:** keep the token in a secret store, never in git.

## Configuration

Everything is an environment variable:

| Variable | Default | Meaning |
| --- | --- | --- |
| `BC_DATA` | `/data` | Data directory: drives, database, password, self-signed certificate, Tailscale state. |
| `BC_HOSTNAME` | | The name to serve HTTPS at, for example `bradley-connect.comma.internal`. Empty: no HTTPS listener. |
| `BC_TLS_CERT` / `BC_TLS_KEY` | `/certs/tls.crt` / `/certs/tls.key` | The admin's certificate (with its chain) and key, PEM. Checked every 30 s. |
| `BC_HTTPS_PORT` | `8443` | The HTTPS listener inside the container. Publish it as 443. |
| `BC_HTTP_PORT` | `8080` | Redirects to `https://<BC_HOSTNAME>`. `0` turns it off. |
| `BC_PUBLIC_HTTPS_PORT` | `443` | The port clients use for HTTPS (the host side of the mapping). The redirect adds it when it isn't 443. |
| `BC_PASSWORD_FILE` | | The web app's password, in a file. Empty: one is made and kept in `<BC_DATA>/web_password`. |
| `BC_ADDRESSES` | | Extra comma-separated addresses shown on the pairing screen (`BC_HOSTNAME` is always first). |
| `BC_TAILSCALE` | `0` | Run the container as its own tailnet node (shape B). With `BC_HOSTNAME` it passes 443 and 80 through to the server; without, it publishes the web app at its ts.net name with `tailscale serve`. |
| `TS_HOSTNAME` | `bradley-connect` | The node's tailnet name. |
| `TS_AUTHKEY_FILE` / `TS_AUTHKEY` | | Auth key for the first sign-in. Prefer the file. |
| `BC_ALLOWED_USERS` | | Tailscale logins allowed in the web app on the tailnet. Empty: anyone on the tailnet. Not used on the HTTPS listener, which uses the password. |
| `BC_UI_HOST` / `BC_UI_PORT` | `127.0.0.2` with Tailscale, else `127.0.0.1` / `8641` | The web app's loopback listener, with no password. Leave it on loopback. |
| `BC_DEVICE_HOST` / `BC_DEVICE_PORT` | `0.0.0.0` / `8640` | The plain-HTTP device listener (pairing and uploads only). |
| `BC_LAN_UI` | `0` | Also serve the web app on the device port, with no password. Leave it off. |
| `BC_RLOGS` | `all` | Starting value for Settings › Full logs: `all`, `requested` or `none`. |
| `BC_MAX_UPLOAD_MB` | `4096` | Largest single file a device may upload. |
| `BC_WORKER_RSS_MB` | `300` | The worker restarts itself above this RSS, to hand memory back. |
| `BC_NAME` | `Bradley Connect` | Name shown in the app and in downloads. |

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
- **What matters most:** the database, `/data/web_password` and `/data/tls`. The drives (`/data/store`) are the bulk.
  - Losing `/data/tls` while still on the self-signed certificate means a new certificate the comma can't trust.
  - Losing the database means pairing the comma again.
- **Updating:** pull the branch, rebuild the image with a new tag, change the tag in the stack and redeploy. Data,
  pairing and the comma's pinned certificate carry over.
  - **Rollback:** point the stack back at the previous tag. Database columns a newer version added stay and are
    ignored by the older one.

### 1.2.3

- **Segments deleted before their first sync:** when the comma lists a drive, any segment below the highest one it lists
  that it doesn't list and the server never heard of is recorded as gone (a `segments` row with `gone` set and no
  `on_device`), so the drive reads "Missed sync N" instead of "Uploading" forever. On first start the worker records
  these holes once for drives already on the server (meta `holes_version = 1`; log line
  `worker: recorded N segments deleted on the comma before they synced`). No new columns, no files rewritten.
- **The timeline shows where there is no video:** stretches with no video (a missing start or end, or a hole) are
  hatched, the hover card says "no video", and a click there says where the video picks up.

### 1.2.2

- **Timeline clicks land at the end of the video (fixed):** each segment's start time (`segments.t0`) was taken from the
  drive's initData, which loggerd stamps once and writes at the head of every segment, so every segment had the drive's
  start and the video map's drive offsets were all the same. The parser now starts a segment at its first other
  message.
- **Backfill, automatic, once:** a minute after start the worker queues one `reparse` job per segment with a log (meta
  marker `parse_version = 2`; log line `worker: parse_version 2: queued N segments to reparse`). Each parses the qlog
  (the rlog where there is no qlog: slower), rewrites `seg/<n>.json` and the segment's row, then the drive is rebuilt,
  which also rewrites the drive-offset column of `video.json` / `hd.json`. The videos are not rebuilt and keep their
  URLs. Until a drive is done, a map whose offsets are all equal falls back to a minute per segment.
  Progress: `SELECT state, count(*) FROM jobs WHERE kind IN ('reparse', 'route') GROUP BY kind, state`.

### 1.2.1

- **Video seeking:** each build of a drive's video gets its own URL (`?v=<build>`); an old build's URL redirects to the
  current one. Fixes a timeline click landing at the end of an earlier, shorter build. No database change, no backfill.

### 1.2.0

- **Missed sync:** segments deleted on the comma before their files arrived are kept with what did arrive and shown as
  "Missed sync" instead of "Uploading". The database gains a `segments.gone` column on first start (added in place;
  nothing to run by hand).
- **Synced first:** the server tells the comma which segments it has in full; the comma deletes those before
  unsynced ones when it runs low on space. Needs the matching comma software.
- **Speed-control data in the Claude bundle, with a backfill.** On first start the worker queues one `reanalyze` job
  per segment that has a log on the server, a minute later, one at a time. A meta marker (`analysis_version`) makes it
  run once per analysis version, so a restart or a rollback and redeploy doesn't queue it again. It only rewrites
  `/data/derived/.../seg/<n>.rlog.npz|.qlog.npz` and `.json`, each through a temporary file. About 0.8 s and 115 MB
  peak per segment: a few minutes for a few hundred segments. Progress: `SELECT state, count(*) FROM jobs WHERE
  kind='reanalyze' GROUP BY state`.

## Without a name: the ts.net address

With `BC_TAILSCALE=1` and no `BC_HOSTNAME`, the container node publishes the web app at
`https://bradley-connect.<tailnet>.ts.net` with `tailscale serve` and a certificate from Tailscale:

- **Turn on first:** MagicDNS and HTTPS certificates (admin console, DNS page).
- **Who gets in:** Tailscale logins (`BC_ALLOWED_USERS`) control access instead of the password.
- **Pairing:** a comma with Tailscale pairs with `bradley-connect.<tailnet>.ts.net`.
