"""Bradley Connect, device side: your own server in place of comma connect.

  config.py     the server address and this device's token (<data>/bradley_connect.json, 0600), pairing
  daemon.py     bradley_connectd: with the car off or openpilot not engaged, and on unmetered Wi-Fi, sends the server what this device holds and
                uploads what it asks for (qlog and qcamera first, then rlog; full-resolution video only on request),
                plus each drive's steering-watch file and the learned values per tune
  tailscale.py  optional Tailscale in userspace mode (binaries in /data/tailscale, nothing outside /data is touched), so
                the device reaches a server that is only on your tailnet from any Wi-Fi

The server is tools/bradley_connect (see tools/bradley_connect/DEVOPS.md). Protocol (JSON over HTTP, bearer token):
  POST /api/device/pair                  {code, serial, ...}          -> {device_id, token, server_name}
  POST /api/device/hello                 device status, learned values -> {ok, server_time}
  POST /api/device/inventory             {segments, sidecars}         -> {upload: [[segment, file]...], sidecars: [...]}
  PUT  /api/device/upload/<seg>/<file>   the file, streamed
  PUT  /api/device/sidecar/<route>       the drive's steering-watch JSON
Nothing here talks to comma; Ghost Mode does not block it.
"""
