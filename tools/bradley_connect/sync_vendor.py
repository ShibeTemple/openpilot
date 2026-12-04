#!/usr/bin/env python3
"""Copy the few files the server shares with the rest of this repo into bradley_connect/vendor/.

The Docker image builds from tools/bradley_connect alone, so it carries its own copies of:
  - the log schema (openpilot/cereal/*.capnp, opendbc's car.capnp) to read qlogs and rlogs
  - tools/bradley/extract_lateral.py, which makes the analysis files in the Claude bundle
  - openpilot/starpilot/bradley/steerwatch.py, the steering-correction counter the device runs
Run it after changing any of those; tests/test_vendor.py fails while the copies are out of date.

  python3 tools/bradley_connect/sync_vendor.py          # copy
  python3 tools/bradley_connect/sync_vendor.py --check  # exit 1 if a copy differs
"""
import argparse
import filecmp
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
VENDOR = HERE / "bradley_connect" / "vendor"
FILES = {
  "schema/log.capnp": "openpilot/cereal/log.capnp",
  "schema/custom.capnp": "openpilot/cereal/custom.capnp",
  "schema/deprecated.capnp": "openpilot/cereal/deprecated.capnp",
  "schema/car.capnp": "opendbc_repo/opendbc/car/car.capnp",
  "schema/include/c++.capnp": "openpilot/cereal/include/c++.capnp",
  "extract_lateral.py": "tools/bradley/extract_lateral.py",
  "steerwatch.py": "openpilot/starpilot/bradley/steerwatch.py",
}


def stale() -> list[str]:
  return [dst for dst, src in FILES.items()
          if not (VENDOR / dst).is_file() or not filecmp.cmp(REPO / src, VENDOR / dst, shallow=False)]


def main() -> int:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--check", action="store_true")
  args = parser.parse_args()
  if args.check:
    out = stale()
    for name in out:
      print(f"out of date: bradley_connect/vendor/{name} (from {FILES[name]})")
    return 1 if out else 0
  for dst, src in FILES.items():
    target = VENDOR / dst
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(REPO / src, target)
    print(f"{src} -> bradley_connect/vendor/{dst}")
  return 0


if __name__ == "__main__":
  sys.exit(main())
