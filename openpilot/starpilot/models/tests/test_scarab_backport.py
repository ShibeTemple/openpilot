import hashlib
import json
import os

import numpy as np

from openpilot.cereal import log
from openpilot.starpilot.models import manager
from openpilot.starpilot.models.catalog import (
  ARTIFACT_ABI, COMPILER_REVISION, DEFAULT_SMALL, DEFAULT_SMALL_SHA256,
  SCARAB_MODEL_ID, SCARAB_ONNX_NAME, SCARAB_ONNX_SHA256, SCARAB_VERSION,
)
from openpilot.starpilot.models.parser import Parser
from openpilot.starpilot.models.runner import action_from_outputs


def _write_compiled_scarab(shipped_dir, pkl_bytes=b"compiled scarab fixture", onnx_sha=SCARAB_ONNX_SHA256):
  shipped_dir.mkdir(parents=True, exist_ok=True)
  onnx = shipped_dir / SCARAB_ONNX_NAME
  onnx.write_bytes(b"scarab onnx")
  pkl = shipped_dir / f"{SCARAB_MODEL_ID}_driving_tinygrad.pkl"
  pkl.write_bytes(pkl_bytes)
  receipt = {
    "model_id": SCARAB_MODEL_ID,
    "behavior_version": SCARAB_VERSION,
    "compiler_revision": COMPILER_REVISION,
    "artifact_abi": ARTIFACT_ABI,
    "source_sha256": {SCARAB_ONNX_NAME: onnx_sha},
    "artifact_sha256": hashlib.sha256(pkl_bytes).hexdigest(),
    "artifact_size": len(pkl_bytes),
  }
  (shipped_dir / f"{SCARAB_MODEL_ID}_driving_tinygrad.build.json").write_text(json.dumps(receipt))
  return pkl, receipt["artifact_sha256"]


def test_compiled_scarab_becomes_default_and_migrates_once(tmp_path, monkeypatch):
  shipped = tmp_path / "shipped"
  pkl, sha = _write_compiled_scarab(shipped)
  root = tmp_path / "models"
  manager.atomic_json(root / "preferences.json", {"small": DEFAULT_SMALL})
  monkeypatch.setattr(manager, "SHIPPED_MODELS", shipped)
  monkeypatch.setattr(manager, "SCARAB_ONNX_SHA256", hashlib.sha256((shipped / SCARAB_ONNX_NAME).read_bytes()).hexdigest())
  monkeypatch.setattr(manager, "shipped_default", lambda: tmp_path / "cheddar.pkl")

  # Rebuild receipt with the fixture ONNX hash
  receipt_path = shipped / f"{SCARAB_MODEL_ID}_driving_tinygrad.build.json"
  receipt = json.loads(receipt_path.read_text())
  receipt["source_sha256"] = {SCARAB_ONNX_NAME: manager.SCARAB_ONNX_SHA256}
  receipt_path.write_text(json.dumps(receipt))

  selected = manager.resolve_runtime(False, root=root)
  assert selected.small_id == SCARAB_MODEL_ID
  assert selected.small_version == SCARAB_VERSION
  assert selected.small_path == pkl
  assert selected.small_sha256 == sha
  assert manager.preferences(root)["small"] == SCARAB_MODEL_ID

  # Manual override afterwards is preserved
  manager.atomic_json(root / "preferences.json", {"small": DEFAULT_SMALL, "scarabDefaultApplied": True})
  fallback = manager.resolve_runtime(False, root=root)
  assert fallback.small_id == DEFAULT_SMALL
  assert fallback.small_sha256 == DEFAULT_SMALL_SHA256


def test_scarab_corruption_falls_back_to_cheddar(tmp_path, monkeypatch):
  shipped = tmp_path / "shipped"
  pkl, _ = _write_compiled_scarab(shipped)
  pkl.write_bytes(b"corrupted bytes")
  cheddar = tmp_path / "cheddar.pkl"
  cheddar.write_bytes(b"cheddar")
  monkeypatch.setattr(manager, "SHIPPED_MODELS", shipped)
  monkeypatch.setattr(manager, "shipped_default", lambda: cheddar)

  selected = manager.resolve_runtime(False, root=tmp_path / "models")
  assert selected.small_id == DEFAULT_SMALL
  assert selected.small_path == cheddar


def test_scarab_four_element_action_slice_parses_cleanly():
  outs = {"action": np.array([[20.0, -0.8, 0.0, 0.0]], dtype=np.float32)}
  Parser().parse_mdn("action", outs, in_N=0, out_N=0, out_shape=(2,))
  action = action_from_outputs(outs, "v16", log.ModelDataV2.Action(), 0.4, 0.4, 10.0,
                               lat_smooth_seconds=0.0, long_smooth_seconds=0.0)
  assert action.desiredCurvature == np.float32(20.0) / 100.0
  assert abs(action.desiredAcceleration - (-0.8)) < 1e-5


def test_scarab_is_hashed_only_when_its_files_change(tmp_path, monkeypatch):
  shipped = tmp_path / "shipped"
  pkl, _ = _write_compiled_scarab(shipped, onnx_sha=hashlib.sha256(b"scarab onnx").hexdigest())
  monkeypatch.setattr(manager, "SHIPPED_MODELS", shipped)
  monkeypatch.setattr(manager, "SCARAB_ONNX_SHA256", hashlib.sha256(b"scarab onnx").hexdigest())
  manager._digest_of.cache_clear()

  assert manager.compiled_scarab() is not None
  assert manager.compiled_scarab() is not None
  assert manager._digest_of.cache_info().misses == 2  # the ONNX and the compiled model, once each

  pkl.write_bytes(b"c" * pkl.stat().st_size)  # same size, different bytes
  os.utime(pkl, ns=(0, 0))
  assert manager.compiled_scarab() is None
