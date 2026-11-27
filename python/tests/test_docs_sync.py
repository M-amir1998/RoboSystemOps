"""Generated documentation fragments must match the artifacts they describe."""

from __future__ import annotations

import re
from pathlib import Path

import pytest

from robosystemops import robot_model as rm

REPO = Path(__file__).resolve().parents[2]

pytest.importorskip("xacro", reason="xacro (dev extra) required for URDF expansion")


def _generated_block(doc: Path, name: str) -> str:
    text = doc.read_text(encoding="utf-8")
    m = re.search(
        rf"<!-- BEGIN GENERATED {name} -->\n```text\n(.*?)```\n<!-- END GENERATED {name} -->",
        text,
        re.S,
    )
    assert m, f"{doc}: generated block {name} not found"
    return m.group(1)


def test_frames_doc_tf_tree_matches_urdf():
    links, joints = rm.parse_urdf(rm.expand_urdf(REPO))
    expected = "\n".join(rm.tf_tree_lines(links, joints)) + "\n"
    actual = _generated_block(REPO / "docs" / "architecture" / "frames_and_units.md", "TF TREE")
    assert actual == expected, "regenerate with `robosystemops model check` and update the doc"
