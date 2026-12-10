"""Bradley Connect: a self-hosted stand-in for comma connect, for one household's comma devices.

The device side is openpilot/starpilot/bradley/connect (it syncs here with the car off, on unmetered Wi-Fi).
Layout of this package:
  settings.py    environment variables
  db.py          SQLite: devices, drives, segments, jobs, agent tokens, learned-value history
  store.py       where files live under the data volume, and name validation
  device_api.py  the device protocol (pairing, hello, inventory, uploads)
  web_api.py     the JSON API behind the web app, also used by agents with a token
  bundles.py     streamed zip downloads: raw logs, and the analysis-ready "Claude bundle"
  logs.py        reads qlogs and rlogs (vendored cereal schema)
  media.py       ffmpeg: thumbnails, scrub sprites, drive videos
  worker.py      background jobs: parse each upload, build thumbnails and videos
  tls.py         HTTPS at a name on your own network: the admin's certificate, or a self-signed one until it exists
  tailscale.py   optional embedded Tailscale, so the server lives only on your tailnet
  app.py         the listeners: the web app (loopback / tailnet), HTTPS at BC_HOSTNAME, and the device port (LAN)
"""
VERSION = "1.2.2"
