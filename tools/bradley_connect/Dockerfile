# Bradley Connect: a self-hosted drive server for the comma. See DEVOPS.md.
#   docker build -t bradley-connect tools/bradley_connect
FROM tailscale/tailscale:v1.104.7 AS tailscale

FROM python:3.12-slim
ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    MALLOC_ARENA_MAX=2 \
    BC_DATA=/data
# ffmpeg joins and thumbnails the road video (stream copy, no re-encoding); ca-certificates for Tailscale
RUN apt-get update \
 && apt-get install -y --no-install-recommends ffmpeg ca-certificates \
 && rm -rf /var/lib/apt/lists/*
COPY --from=tailscale /usr/local/bin/tailscaled /usr/local/bin/tailscale /usr/local/bin/
COPY requirements.txt /app/requirements.txt
RUN pip install --no-cache-dir -r /app/requirements.txt
COPY bradley_connect /app/bradley_connect
WORKDIR /app
RUN useradd --system --uid 10001 --home-dir /data bradley \
 && mkdir -p /data && chown bradley /data \
 && python -c "import bradley_connect.logs, bradley_connect.app"
USER bradley
VOLUME /data
# 8443: HTTPS at BC_HOSTNAME (publish as 443): the web app, behind a password, and devices.
# 8080: redirects to https://BC_HOSTNAME (publish as 80).
# 8640: plain-HTTP device port (pairing and uploads only), for a comma that can't use either of the above.
# With Tailscale instead (BC_TAILSCALE=1) the web app is published on the tailnet by `tailscale serve`.
EXPOSE 8443 8080 8640
HEALTHCHECK --interval=60s --timeout=5s --start-period=30s --retries=3 \
  CMD python -c "import urllib.request,sys; urllib.request.urlopen('http://127.0.0.1:8640/healthz', timeout=4)" || exit 1
CMD ["python", "-m", "bradley_connect"]
