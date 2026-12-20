import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SERVER = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(SERVER))
for path in (SERVER, REPO, os.path.join(REPO, "opendbc_repo")):
  if path not in sys.path:
    sys.path.insert(0, path)
