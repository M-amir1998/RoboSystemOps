"""Python reference implementation of the wire protocol: anchors, golden vectors, invalid frames,
randomized round trips. The C implementation is checked against the same vectors in
protocol/tests/test_messages.cpp."""

from __future__ import annotations

import json
import random
import struct
from pathlib import Path

import pytest

from robosystemops import golden
from robosystemops import protocol as P

REPO = Path(__file__).resolve().parents[2]
VECTORS = REPO / "protocol" / "vectors" / "golden_vectors.json"


def test_crc32c_published_check_value():
    assert P.crc32c(b"123456789") == 0xE3069283
    assert P.crc32c(b"") == 0


@pytest.mark.parametrize(("decoded", "encoded"), golden.COBS_CASES)
def test_cobs_anchor_examples(decoded, encoded):
    assert P.cobs_encode(decoded) == encoded
    assert P.cobs_decode(encoded) == decoded


def test_cobs_decoder_accepts_short_full_block_form():
    assert P.cobs_decode(b"\xff" + bytes(range(1, 255))) == bytes(range(1, 255))


@pytest.mark.parametrize("bad", [b"\x00\x11", b"\x05\x11\x22", b"\x03\x11\x00"])
def test_cobs_rejects_malformed(bad):
    with pytest.raises(P.ProtocolError):
        P.cobs_decode(bad)


def test_committed_vectors_match_reference_implementation():
    assert json.loads(VECTORS.read_text(encoding="utf-8")) == golden.vectors()


def test_every_message_type_round_trips_with_golden_fields():
    data = golden.vectors()
    seen = set()
    for m in data["messages"]:
        name, seq, fields = P.decode_message(bytes.fromhex(m["frame"]))
        assert (name, seq, fields) == (m["name"], m["seq"], m["fields"])
        seen.add(m["type"])
    assert seen == set(P.MESSAGES), "every message type needs a golden vector"


@pytest.mark.parametrize(("case", "expect", "frame"), golden.invalid_cases())
def test_invalid_frames_are_rejected(case, expect, frame):
    with pytest.raises(P.ProtocolError):
        P.decode_frame(frame)


def test_frames_are_bounded():
    longest = max(len(bytes.fromhex(m["frame"])) for m in golden.vectors()["messages"])
    assert longest <= P.MAX_ENCODED + 1
    assert P.MAX_PACKET == 57 and P.MAX_ENCODED == 58


def test_payload_sizes_fit_and_have_no_padding():
    for _t, (_name, fmt, names) in P.MESSAGES.items():
        assert fmt.startswith("<"), "explicit little-endian, no native alignment"
        assert struct.calcsize(fmt) <= P.MAX_PAYLOAD
        assert len(names) == len(fmt) - 1


def test_random_payload_round_trips():
    rng = random.Random(2026)
    for _ in range(2000):
        payload = bytes(rng.choice([0, rng.randrange(256)]) for _ in range(rng.randrange(49)))
        pkt = P.Packet(rng.randrange(256), rng.randrange(65536), payload)
        frame = P.encode_packet(pkt)
        assert frame.count(0) == 1 and frame.endswith(b"\x00")
        assert P.decode_frame(frame) == pkt


def test_single_bit_corruption_always_detected():
    frame = P.encode_message(
        "WHEEL_CMD", 7, session_id=1, left_mrad_s=5000, right_mrad_s=-5000, ttl_ms=150
    )
    for i in range(len(frame) - 1):
        for bit in range(8):
            bad = bytearray(frame)
            bad[i] ^= 1 << bit
            parts = bytes(bad[:-1]).split(b"\x00")
            for part in parts:
                if part:
                    with pytest.raises(P.ProtocolError):
                        P.decode_frame(part)


def test_sequence_serial_arithmetic():
    assert P.seq_newer(0, 0xFFFF)
    assert not P.seq_newer(5, 5)
    assert not P.seq_newer(0x8000, 0)
    assert P.seq_newer(0x7FFF, 0)


def test_encode_message_requires_exact_fields():
    with pytest.raises(P.ProtocolError):
        P.encode_message("ARM", 1)
    with pytest.raises(P.ProtocolError):
        P.encode_message("ARM", 1, session_id=1, extra=2)
