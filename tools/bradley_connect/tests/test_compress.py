from bradley_connect.app import _skip_gzip


def scope(path, *headers):
  return {"type": "http", "path": path, "headers": [(k.encode(), v.encode()) for k, v in headers]}


def test_media_downloads_and_ranges_are_never_gzipped():
  # Starlette's GZip (0.47, as pinned) compresses a 206 reply and drops its Content-Length: video seeks then fail
  assert _skip_gzip(scope("/api/v1/drives/3/video.mp4"))
  assert _skip_gzip(scope("/api/v1/drives/3/hd.mp4"))
  assert _skip_gzip(scope("/api/v1/drives/3/thumbs/4.jpg"))
  assert _skip_gzip(scope("/api/v1/drives/3/raw/2/qcamera.ts"))
  assert _skip_gzip(scope("/api/v1/download", ("accept-encoding", "gzip")))
  assert _skip_gzip(scope("/anything", ("Range", "bytes=10-")))


def test_pages_and_json_still_gzip():
  assert not _skip_gzip(scope("/api/v1/drives"))
  assert not _skip_gzip(scope("/api/v1/drives/3/timeline"))
  assert not _skip_gzip(scope("/static/drive.js"))
