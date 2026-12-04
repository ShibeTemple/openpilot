"""HTTPS at a name on your own network (BC_HOSTNAME, e.g. bradley-connect.comma.internal).

The certificate comes from your infrastructure admin as two PEM files, BC_TLS_CERT and BC_TLS_KEY (the full chain,
then the private key). Until they exist, or when they can't be used (unreadable, or a key that doesn't match), the
server serves a self-signed certificate it makes for BC_HOSTNAME and keeps in /data/tls, so its fingerprint stays the
same across restarts. Browsers warn about that one; the comma connects anyway (it remembers the certificate, see
openpilot/starpilot/bradley/connect/daemon.py).

A usable certificate is served even when it has problems (expired, or not issued for BC_HOSTNAME): those are reported in
Settings > Server and the log, but swapping it for a self-signed one would not help anybody.

The files are checked every 30 seconds. A changed, usable pair is loaded into the running server: new connections get
it, no restart needed.
"""
# ruff: noqa: TID251  (certificates carry wall-clock times)
import datetime
import hashlib
import ipaddress
import os
import ssl
import tempfile
import threading

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import NameOID

SELF_SIGNED_DAYS = 3650  # browsers warn about a self-signed certificate whatever its dates; a stable one keeps pins


def fingerprint(der: bytes) -> str:
  """What the comma pins: SHA-256 of the leaf certificate, lowercase hex."""
  return hashlib.sha256(der).hexdigest()


def _covers(cert: x509.Certificate, hostname: str) -> bool:
  try:
    names = cert.extensions.get_extension_for_class(x509.SubjectAlternativeName).value
  except x509.ExtensionNotFound:
    return False
  try:
    ip = ipaddress.ip_address(hostname)
    return ip in names.get_values_for_type(x509.IPAddress)
  except ValueError:
    pass
  host = hostname.lower().rstrip(".")
  for name in names.get_values_for_type(x509.DNSName):
    name = name.lower().rstrip(".")
    if name == host or (name.startswith("*.") and host.count(".") == name.count(".") and host.endswith(name[1:])):
      return True
  return False


def describe(cert: x509.Certificate, hostname: str) -> tuple[dict, list[str]]:
  now = datetime.datetime.now(datetime.UTC)
  info = {
    "subject": cert.subject.rfc4514_string(),
    "issuer": cert.issuer.rfc4514_string(),
    "not_before": cert.not_valid_before_utc.timestamp(),
    "not_after": cert.not_valid_after_utc.timestamp(),
    "fingerprint": fingerprint(cert.public_bytes(serialization.Encoding.DER)),
  }
  problems = []
  if cert.not_valid_after_utc < now:
    problems.append(f"expired on {cert.not_valid_after_utc:%Y-%m-%d}")
  elif cert.not_valid_before_utc > now:
    problems.append(f"not valid until {cert.not_valid_before_utc:%Y-%m-%d}")
  elif (cert.not_valid_after_utc - now).days < 14:
    problems.append(f"expires on {cert.not_valid_after_utc:%Y-%m-%d}")
  if hostname and not _covers(cert, hostname):
    problems.append(f"not issued for {hostname}")
  return info, problems


def _first_cert(path: str) -> x509.Certificate:
  with open(path, "rb") as f:
    return x509.load_pem_x509_certificates(f.read())[0]


def _write_private(path: str, data: bytes) -> None:
  fd, tmp = tempfile.mkstemp(dir=os.path.dirname(path))
  try:
    os.fchmod(fd, 0o600)
    with os.fdopen(fd, "wb") as f:
      f.write(data)
    os.replace(tmp, path)
  except BaseException:
    if os.path.exists(tmp):
      os.unlink(tmp)
    raise


def self_signed(directory: str, hostname: str) -> tuple[str, str]:
  """The self-signed pair for hostname, made once and kept (made again only if the hostname changes)."""
  os.makedirs(directory, mode=0o700, exist_ok=True)
  cert_path, key_path = os.path.join(directory, "self-signed.crt"), os.path.join(directory, "self-signed.key")
  try:
    cert = _first_cert(cert_path)
    probe = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    probe.load_cert_chain(cert_path, key_path)
    if _covers(cert, hostname):
      return cert_path, key_path
  except (OSError, ValueError, ssl.SSLError):
    pass
  key = ec.generate_private_key(ec.SECP256R1())
  now = datetime.datetime.now(datetime.UTC)
  try:
    alt: x509.GeneralName = x509.IPAddress(ipaddress.ip_address(hostname))
  except ValueError:
    alt = x509.DNSName(hostname)
  name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, hostname[:64])])
  cert = (x509.CertificateBuilder().subject_name(name).issuer_name(name).public_key(key.public_key())
          .serial_number(x509.random_serial_number())
          .not_valid_before(now - datetime.timedelta(days=1)).not_valid_after(now + datetime.timedelta(days=SELF_SIGNED_DAYS))
          .add_extension(x509.SubjectAlternativeName([alt]), critical=False)
          .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
          .add_extension(x509.ExtendedKeyUsage([x509.oid.ExtendedKeyUsageOID.SERVER_AUTH]), critical=False)
          .sign(key, hashes.SHA256()))
  _write_private(key_path, key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                             serialization.NoEncryption()))
  _write_private(cert_path, cert.public_bytes(serialization.Encoding.PEM))
  return cert_path, key_path


class Certificates:
  """The certificate the HTTPS listener serves, and what the web app and the comma are told about it."""

  def __init__(self, data_dir: str, hostname: str, cert_path: str, key_path: str):
    self.hostname = hostname
    self.cert_path, self.key_path = cert_path, key_path
    self.self_signed_dir = os.path.join(data_dir, "tls")
    self.context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    self.context.minimum_version = ssl.TLSVersion.TLSv1_2
    self.context.set_alpn_protocols(["http/1.1"])
    self._lock = threading.Lock()
    self._seen: tuple | None = None
    self.status: dict = {}
    self.refresh(force=True)

  @property
  def fingerprint(self) -> str:
    return self.status.get("fingerprint", "")

  def _stamp(self):
    try:
      return tuple((os.stat(p).st_mtime_ns, os.stat(p).st_size) for p in (self.cert_path, self.key_path))
    except OSError:
      return None

  def refresh(self, force: bool = False) -> bool:
    """Load the admin's pair if it changed and can be used. Returns True when the served certificate changed."""
    stamp = self._stamp()
    if not force and stamp == self._seen:
      return False
    self._seen = stamp
    with self._lock:
      issued_error = self._try_issued() if stamp is not None else f"no certificate at {self.cert_path}"
      if issued_error is None:
        return True
      if not force and self.status.get("source") == "issued":
        # keep serving the last good one rather than falling back while the admin swaps files
        self.status = {**self.status, "pending_error": issued_error}
        print(f"Bradley Connect TLS: the new certificate can't be used ({issued_error}); still serving the previous one",
              flush=True)
        return False
      if self.status.get("source") == "self-signed":
        self.status = {**self.status, "reason": issued_error}
        return False
      cert_path, key_path = self_signed(self.self_signed_dir, self.hostname)
      self.context.load_cert_chain(cert_path, key_path)
      info, _ = describe(_first_cert(cert_path), self.hostname)
      self.status = {"source": "self-signed", "reason": issued_error, "problems": [], **info}
      print(f"Bradley Connect TLS: serving a self-signed certificate for {self.hostname} ({issued_error}); "
            f"SHA-256 {info['fingerprint']}", flush=True)
      return True

  def _try_issued(self) -> str | None:
    try:
      probe = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
      probe.load_cert_chain(self.cert_path, self.key_path)  # catches unreadable files and a key that doesn't match
      cert = _first_cert(self.cert_path)
    except (OSError, ValueError, ssl.SSLError) as e:
      return f"the certificate at {self.cert_path} can't be used: {getattr(e, 'strerror', None) or e}"
    self.context.load_cert_chain(self.cert_path, self.key_path)
    info, problems = describe(cert, self.hostname)
    self.status = {"source": "issued", "problems": problems, **info}
    print(f"Bradley Connect TLS: serving the certificate from {self.cert_path}" +
          (f" ({'; '.join(problems)})" if problems else "") + f"; SHA-256 {info['fingerprint']}", flush=True)
    return None

  def public_status(self) -> dict:
    return {"hostname": self.hostname, "cert_path": self.cert_path, **{k: v for k, v in self.status.items()}}


_current: dict = {"value": None}


def current() -> Certificates | None:
  return _current["value"]


def install(value: Certificates | None) -> None:
  _current["value"] = value
