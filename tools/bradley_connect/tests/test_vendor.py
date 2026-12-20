"""The server's copies of the log schema, extract_lateral.py and steerwatch.py match the repo (run sync_vendor.py)."""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def test_vendored_files_are_current():
  result = subprocess.run([sys.executable, os.path.join(HERE, "..", "sync_vendor.py"), "--check"], capture_output=True,
                          text=True, check=False)
  assert result.returncode == 0, result.stdout + "\nrun: python3 tools/bradley_connect/sync_vendor.py"
