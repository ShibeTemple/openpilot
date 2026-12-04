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
  tailscale.py   optional embedded Tailscale, so the server lives only on your tailnet
  app.py         the two listeners: the web app (tailnet) and the device port (LAN)
"""
VERSION = "1.0.0"
