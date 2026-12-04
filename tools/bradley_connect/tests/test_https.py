"""HTTPS at a name on your own network (BC_HOSTNAME): the admin's certificate or a self-signed one, the web app's
password, and the comma pairing and syncing over a certificate it can't verify (pinned, then proved when it changes)."""
import datetime
import hashlib
import os
import socket
import ssl
import threading
import time
import types

import pytest
import requests
import uvicorn
from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import NameOID

from bradley_connect import app as app_module, db, device_api, settings as settings_module, tls
from bradley_connect.__main__ import _TLSConfig

HOST = "bradley-connect.comma.internal"


def free_port() -> int:
  with socket.socket() as s:
    s.bind(("127.0.0.1", 0))
    return s.getsockname()[1]


def served_fingerprint(port: int) -> str:
  ctx = ssl.create_default_context()
  ctx.check_hostname, ctx.verify_mode = False, ssl.CERT_NONE
  with socket.create_connection(("127.0.0.1", port)) as raw, ctx.wrap_socket(raw, server_hostname=HOST) as s:
    return hashlib.sha256(s.getpeercert(binary_form=True)).hexdigest()


def issue(directory, hostname=HOST, days=90, key=None):
  """An 'internal CA' and a leaf it signed, as an admin would hand over: tls.crt (leaf + CA) and tls.key."""
  now = datetime.datetime.now(datetime.UTC)
  ca_key = ec.generate_private_key(ec.SECP256R1())
  ca_name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "comma.internal CA")])
  ca = (x509.CertificateBuilder().subject_name(ca_name).issuer_name(ca_name).public_key(ca_key.public_key())
        .serial_number(x509.random_serial_number()).not_valid_before(now - datetime.timedelta(days=1))
        .not_valid_after(now + datetime.timedelta(days=3650)).add_extension(x509.BasicConstraints(ca=True, path_length=0), True)
        .sign(ca_key, hashes.SHA256()))
  key = key or ec.generate_private_key(ec.SECP256R1())
  leaf = (x509.CertificateBuilder().subject_name(x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, hostname)]))
          .issuer_name(ca_name).public_key(key.public_key()).serial_number(x509.random_serial_number())
          .not_valid_before(now - datetime.timedelta(days=1)).not_valid_after(now + datetime.timedelta(days=days))
          .add_extension(x509.SubjectAlternativeName([x509.DNSName(hostname)]), False).sign(ca_key, hashes.SHA256()))
  os.makedirs(directory, exist_ok=True)
  with open(os.path.join(directory, "tls.crt"), "wb") as f:
    f.write(leaf.public_bytes(serialization.Encoding.PEM) + ca.public_bytes(serialization.Encoding.PEM))
  with open(os.path.join(directory, "tls.key"), "wb") as f:
    f.write(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
  return hashlib.sha256(leaf.public_bytes(serialization.Encoding.DER)).hexdigest()


@pytest.fixture
def https(tmp_path):
  data, certdir = tmp_path / "data", tmp_path / "certs"
  value = settings_module.Settings(data_dir=str(data), ui_host="127.0.0.1", ui_port=free_port(), device_host="127.0.0.1",
                                   device_port=free_port(), worker=False, hostname=HOST, https_port=free_port(),
                                   http_port=free_port(), tls_cert=str(certdir / "tls.crt"), tls_key=str(certdir / "tls.key"))
  app_module.configure(value)
  certs = tls.Certificates(value.data_dir, HOST, value.tls_cert, value.tls_key)
  tls.install(certs)
  servers = [uvicorn.Server(_TLSConfig(app_module.https_app(), host="127.0.0.1", port=value.https_port, log_level="warning",
                                       ssl_context=certs.context)),
             uvicorn.Server(uvicorn.Config(app_module.redirect_to_https, host="127.0.0.1", port=value.http_port,
                                           log_level="warning"))]
  threads = [threading.Thread(target=s.run, daemon=True) for s in servers]
  for t in threads:
    t.start()
  for _ in range(200):
    if all(s.started for s in servers):
      break
    time.sleep(0.02)
  yield types.SimpleNamespace(settings=value, certs=certs, base=f"https://127.0.0.1:{value.https_port}", certdir=certdir)
  tls.install(None)
  for s in servers:
    s.should_exit = True
  for t in threads:
    t.join(timeout=10)


@pytest.fixture
def comma(tmp_path, monkeypatch):
  monkeypatch.setenv("PARAMS_ROOT", str(tmp_path / "comma" / "params"))
  from openpilot.starpilot.bradley.connect import config, daemon
  monkeypatch.setattr(daemon, "device_info", lambda: {"serial": "c0ffee", "device_type": "mici"})
  return types.SimpleNamespace(config=config, daemon=daemon)


def pair_code(https) -> str:
  return device_api.create_pair_code()["code"]


def test_self_signed_until_the_admin_certificate_arrives(https):
  status = https.certs.status
  assert status["source"] == "self-signed" and "no certificate" in status["reason"]
  assert served_fingerprint(https.settings.https_port) == https.certs.fingerprint
  # kept in the data volume: the same certificate after a restart, so the comma's pin still holds
  again = tls.Certificates(https.settings.data_dir, HOST, https.settings.tls_cert, https.settings.tls_key)
  assert again.fingerprint == https.certs.fingerprint
  assert oct(os.stat(os.path.join(https.settings.data_dir, "tls", "self-signed.key")).st_mode & 0o777) == "0o600"

  # the admin drops the files in: loaded into the running server, no restart
  fp = issue(https.certdir)
  assert https.certs.refresh() is True
  assert https.certs.status["source"] == "issued" and https.certs.status["problems"] == []
  assert served_fingerprint(https.settings.https_port) == fp

  # a broken replacement (key from another pair) is refused and the good one stays
  good_key = (https.certdir / "tls.key").read_bytes()
  issue(https.certdir / "other")
  (https.certdir / "tls.key").write_bytes((https.certdir / "other" / "tls.key").read_bytes())
  assert https.certs.refresh() is False
  assert served_fingerprint(https.settings.https_port) == fp and https.certs.status.get("pending_error")
  (https.certdir / "tls.key").write_bytes(good_key)


def test_problems_with_an_issued_certificate_are_reported_not_fatal(https):
  fp = issue(https.certdir, hostname="something-else.comma.internal", days=5)
  assert https.certs.refresh() is True
  assert served_fingerprint(https.settings.https_port) == fp
  problems = " ".join(https.certs.status["problems"])
  assert "not issued for " + HOST in problems and "expires on" in problems


def test_wildcard_certificate_covers_the_name(tmp_path):
  issue(tmp_path, hostname="*.comma.internal")
  certs = tls.Certificates(str(tmp_path / "data"), HOST, str(tmp_path / "tls.crt"), str(tmp_path / "tls.key"))
  assert certs.status["source"] == "issued" and certs.status["problems"] == []


def test_web_app_needs_the_password(https):
  web = requests.Session()
  web.verify, web.trust_env = False, False  # the CA bundle in the environment would win over verify=False
  page = web.get(https.base + "/drives")
  assert page.status_code == 200 and 'type="password"' in page.text and 'value="/drives"' in page.text
  assert web.get(https.base + "/api/v1/drives").status_code == 401
  # Tailscale headers mean nothing here
  assert web.get(https.base + "/api/v1/drives", headers={"Tailscale-User-Login": "x@example.com"}).status_code == 401
  wrong = web.post(https.base + "/login", data={"password": "nope", "next": "/drives"}, allow_redirects=False)
  assert wrong.status_code == 401 and "wrong" in wrong.text
  password = open(os.path.join(https.settings.data_dir, "web_password")).read().strip()
  assert oct(os.stat(os.path.join(https.settings.data_dir, "web_password")).st_mode & 0o777) == "0o600"
  ok = web.post(https.base + "/login", data={"password": password, "next": "//evil.example/"}, allow_redirects=False)
  assert ok.status_code == 303 and ok.headers["location"] == "/"
  assert "secure" in ok.headers["set-cookie"].lower() and "httponly" in ok.headers["set-cookie"].lower()
  assert web.get(https.base + "/api/v1/drives").ok
  settings = web.get(https.base + "/api/v1/settings").json()
  assert settings["signed_in"] is True and settings["https"]["source"] == "self-signed"
  assert settings["addresses"][0] == HOST
  web.post(https.base + "/logout", headers={"X-Requested-With": "bradley-connect"})
  assert web.get(https.base + "/api/v1/drives").status_code == 401


def test_plain_http_redirects(https):
  r = requests.get(f"http://127.0.0.1:{https.settings.http_port}/drive/abc?x=1", allow_redirects=False)
  assert r.status_code == 308 and r.headers["location"] == f"https://{HOST}/drive/abc?x=1"


def test_redirect_keeps_a_nonstandard_https_port(https):
  # HTTPS published on 8444 because a reverse proxy owns 443 on the host: the redirect must not land on that proxy
  import dataclasses
  app_module.configure(dataclasses.replace(https.settings, public_https_port=8444))
  try:
    r = requests.get(f"http://127.0.0.1:{https.settings.http_port}/drives", allow_redirects=False)
    assert r.status_code == 308 and r.headers["location"] == f"https://{HOST}:8444/drives"
  finally:
    app_module.configure(https.settings)


def test_comma_pairs_and_syncs_over_an_unverifiable_certificate(https, comma):
  cfg = comma.daemon.pair(https.base, pair_code(https))
  assert cfg["pin"] == https.certs.fingerprint
  client = comma.daemon.Client(comma.config.load())
  assert client.json("POST", "/api/device/hello", {"time": 0}).get("ok")

  # the admin's certificate arrives: the server proves itself and the comma pins the new one
  fp = issue(https.certdir)
  assert https.certs.refresh()
  client = comma.daemon.Client(comma.config.load())
  assert client.json("POST", "/api/device/hello", {"time": 0}).get("ok")
  assert comma.config.load()["pin"] == fp


def test_comma_never_sends_its_token_to_a_server_that_cannot_prove_itself(https, comma, monkeypatch):
  comma.daemon.pair(https.base, pair_code(https))
  issue(https.certdir)
  https.certs.refresh()  # the certificate changes ...
  monkeypatch.setattr(device_api, "tls_proof_value", lambda *a: "0" * 64)  # ... and the server can't prove itself
  seen = []
  real = device_api.device_for
  monkeypatch.setattr(device_api, "device_for", lambda request: seen.append(request.headers.get("authorization")) or real(request))
  client = comma.daemon.Client(comma.config.load())
  with pytest.raises(comma.daemon.ServerIdentityError):
    client.json("POST", "/api/device/hello", {"time": 0})
  assert seen == []
  assert comma.config.load()["pin"] != https.certs.fingerprint


def test_proof_is_only_given_over_the_servers_own_certificate(https):
  db.run("INSERT INTO devices(id, name, token_hash, created) VALUES('00000000000000bb', 't', ?, 0)", hashlib.sha256(b"bcd_t").hexdigest())
  reply = requests.post(https.base + "/api/device/tls", json={"device_id": "00000000000000bb", "nonce": "a" * 32}, verify=False)
  assert reply.ok and reply.json()["fingerprint"] == https.certs.fingerprint
  assert requests.post(https.base + "/api/device/tls", json={"device_id": "nope", "nonce": "a" * 32}, verify=False).status_code == 403
  # the loopback web-app listener (behind tailscale serve) has no certificate of its own to vouch for
  plain = app_module.web_app()
  from starlette.testclient import TestClient
  assert TestClient(plain).post("/api/device/tls", json={"device_id": "00000000000000bb", "nonce": "a" * 32}).status_code == 404


def test_bare_name_tries_https_then_the_device_port(comma, monkeypatch):
  tried = []

  class Refusing:
    def __init__(self, cfg, insecure=False):
      tried.append(cfg["server"])

    def json(self, *a, **k):
      raise requests.ConnectionError("refused")

  monkeypatch.setattr(comma.daemon, "Client", Refusing)
  with pytest.raises(RuntimeError, match="Can't reach"):
    comma.daemon.pair(HOST, "ABC123")
  assert tried == [f"https://{HOST}", f"http://{HOST}:8640"]


def test_embedded_tailscale_passes_https_through_when_a_name_is_set(tmp_path):
  from bradley_connect.tailscale import Node
  plain = Node(str(tmp_path), "bradley-connect", 8641, ui_host="127.0.0.2")
  assert plain.serve_commands()[-1] == ["serve", "--bg", "--https=443", "http://127.0.0.2:8641"]
  named = Node(str(tmp_path), "bradley-connect", 8641, ui_host="127.0.0.2", https_port=8443, http_port=8080)
  assert named.serve_commands() == [["serve", "reset"], ["serve", "--bg", "--tcp=443", "tcp://127.0.0.1:8443"],
                                    ["serve", "--bg", "--tcp=80", "tcp://127.0.0.1:8080"]]
