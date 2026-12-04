"""python -m bradley_connect: the web app, the device port, the worker process, and (optionally) HTTPS at BC_HOSTNAME
and Tailscale."""
import asyncio
import contextlib
import multiprocessing
import os
import signal
import threading
import time

import uvicorn

from bradley_connect import app as app_module


def _worker_loop(data_dir: str, stop: threading.Event) -> None:
  """Keep one worker process running (it restarts itself to hand memory back)."""
  ctx = multiprocessing.get_context("spawn")
  from bradley_connect import worker
  while not stop.is_set():
    proc = ctx.Process(target=worker.main, args=(data_dir,), name="bradley-worker", daemon=True)
    proc.start()
    while proc.is_alive() and not stop.is_set():
      proc.join(1.0)
    if stop.is_set():
      proc.terminate()
      proc.join(10)
      break
    if proc.exitcode not in (0, None):
      print(f"worker exited with {proc.exitcode}; restarting in 5 s", flush=True)
      time.sleep(5)


class _Server(uvicorn.Server):
  """Two servers share one loop, so signals are handled once, below, for both."""

  @contextlib.contextmanager
  def capture_signals(self):
    yield

  def install_signal_handlers(self) -> None:
    pass


class _TLSConfig(uvicorn.Config):
  """Serves tls.Certificates' context, which is reloaded in place when the admin's certificate changes."""

  def __init__(self, *args, ssl_context, **kwargs):
    super().__init__(*args, **kwargs)
    self._context = ssl_context

  def load(self) -> None:
    super().load()
    self.ssl = self._context


def _watch_certificates(certs, stop: threading.Event) -> None:
  while not stop.wait(30.0):
    try:
      certs.refresh()
    except Exception as e:  # never take the server down over a bad file
      print(f"Bradley Connect TLS: checking the certificate failed: {e}", flush=True)


async def _serve(settings, certs=None) -> None:
  servers = [
    _Server(uvicorn.Config(app_module.web_app(), host=settings.ui_host, port=settings.ui_port, log_level="warning",
                           proxy_headers=True, forwarded_allow_ips="127.0.0.1,127.0.0.2", timeout_keep_alive=30, lifespan="off")),
    _Server(uvicorn.Config(app_module.device_app(), host=settings.device_host, port=settings.device_port,
                           log_level="warning", timeout_keep_alive=30, lifespan="off")),
  ]
  if certs is not None:
    servers.append(_Server(_TLSConfig(app_module.https_app(), host="0.0.0.0", port=settings.https_port, log_level="warning",
                                      timeout_keep_alive=30, lifespan="off", ssl_context=certs.context)))
    if settings.http_port:
      servers.append(_Server(uvicorn.Config(app_module.redirect_to_https, host="0.0.0.0", port=settings.http_port,
                                            log_level="warning", lifespan="off")))
  loop = asyncio.get_running_loop()
  for sig in (signal.SIGINT, signal.SIGTERM):
    loop.add_signal_handler(sig, lambda: [setattr(s, "should_exit", True) for s in servers])
  await asyncio.gather(*(s.serve() for s in servers))


def main() -> None:
  settings = app_module.settings()
  app_module.configure(settings)
  print(f"Bradley Connect: web app on {settings.ui_host}:{settings.ui_port}, devices on {settings.device_host}:" +
        f"{settings.device_port}, data in {settings.data_dir}", flush=True)
  stop = threading.Event()
  threads = []
  certs = None
  if settings.hostname:
    from bradley_connect import tls
    certs = tls.Certificates(settings.data_dir, settings.hostname, settings.tls_cert, settings.tls_key)
    tls.install(certs)
    app_module.web_password()  # made now, so the operator can read it before anyone opens the page
    print(f"Bradley Connect: https://{settings.hostname} on port {settings.https_port}" +
          (f", redirect from port {settings.http_port}" if settings.http_port else ""), flush=True)
    threads.append(threading.Thread(target=_watch_certificates, args=(certs, stop), daemon=True))
  if settings.worker:
    threads.append(threading.Thread(target=_worker_loop, args=(settings.data_dir, stop), daemon=True))
  node = None
  if settings.tailscale:
    from bradley_connect.tailscale import Node
    node = Node(settings.data_dir, settings.ts_hostname, settings.ui_port, settings.ts_authkey_file, settings.ui_host,
                https_port=settings.https_port if settings.hostname else 0,
                http_port=settings.http_port if settings.hostname else 0)
    threads.append(threading.Thread(target=node.run, daemon=True))
  for t in threads:
    t.start()
  try:
    asyncio.run(_serve(settings, certs))
  finally:
    stop.set()
    if node is not None:
      node.stop()
    for t in threads:
      t.join(timeout=15)


if __name__ == "__main__":
  os.environ.setdefault("MALLOC_ARENA_MAX", "2")
  main()
