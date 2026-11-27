"""The verification registry must be internally consistent: no VERIFIED claim without evidence,
no BLOCKED entry without a stated blocker, and unique ids."""

from __future__ import annotations

import json
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
REGISTRY = REPO / "docs" / "development" / "verification_registry.json"


def _load():
    return json.loads(REGISTRY.read_text(encoding="utf-8"))


def test_registry_schema():
    data = _load()
    assert data["schema_version"] == 1
    allowed = set(data["statuses"])
    ids = [f["id"] for f in data["features"]]
    assert len(ids) == len(set(ids)), "feature ids must be unique"
    for f in data["features"]:
        assert f["status"] in allowed, f
        assert f["priority"] in {"P0", "P1", "P2"}, f
        if f["status"] == "VERIFIED":
            ev = f.get("evidence", {})
            assert ev.get("command") and ev.get("result"), f"{f['id']}: VERIFIED needs evidence"
        if f["status"] == "BLOCKED":
            assert f.get("blocker"), f"{f['id']}: BLOCKED needs a blocker"


def test_physical_hardware_is_never_verified_without_evidence_of_hardware():
    data = _load()
    hw = [f for f in data["features"] if f["id"].startswith("hardware.")]
    for f in hw:
        if f["status"] == "VERIFIED":
            assert "hardware" in f["evidence"].get("environment", "").lower()
