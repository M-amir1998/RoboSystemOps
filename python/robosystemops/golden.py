"""Golden protocol vectors, produced by the Python reference implementation and consumed by both
the Python tests (JSON) and the C tests (generated C++ include). Independent anchors: the
published CRC-32C check value and COBS examples from Cheshire & Baker / common references."""

from __future__ import annotations

import json
import struct

from robosystemops import protocol as P

CRC_CHECK = {"input_ascii": "123456789", "crc": 0xE3069283}

COBS_CASES: list[tuple[bytes, bytes]] = [
    (b"", b"\x01"),
    (b"\x00", b"\x01\x01"),
    (b"\x00\x00", b"\x01\x01\x01"),
    (b"\x00\x11\x00", b"\x01\x02\x11\x01"),
    (b"\x11\x22\x00\x33", b"\x03\x11\x22\x02\x33"),
    (b"\x11\x22\x33\x44", b"\x05\x11\x22\x33\x44"),
    (b"\x11\x00\x00\x00", b"\x02\x11\x01\x01\x01"),
    # Full 254-byte block: paper algorithm emits a trailing code byte (decoders accept both).
    (bytes(range(1, 255)), b"\xff" + bytes(range(1, 255)) + b"\x01"),
    (b"\x00" + bytes(range(1, 255)), b"\x01\xff" + bytes(range(1, 255)) + b"\x01"),
]

MESSAGE_CASES: list[tuple[str, int, dict[str, int]]] = [
    ("HELLO", 1, {"host_nonce": 0x12345678, "version": 1}),
    ("ARM", 2, {"session_id": 0xDEADBEEF}),
    ("DISARM", 3, {"session_id": 0}),
    ("CLEAR_FAULTS", 4, {"session_id": 0x01020304}),
    ("ESTOP", 5, {"reason": 2}),
    (
        "WHEEL_CMD",
        0xFFFF,
        {"session_id": 0xDEADBEEF, "left_mrad_s": 12000, "right_mrad_s": -12000, "ttl_ms": 150},
    ),
    ("WHEEL_CMD", 0, {"session_id": 0, "left_mrad_s": 0, "right_mrad_s": 0, "ttl_ms": 0}),
    ("HEARTBEAT", 0x8000, {"session_id": 0xDEADBEEF, "host_time_ms": 0xFFFFFFFF}),
    ("CONFIG_SET", 100, {"session_id": 7, "command_timeout_ms": 250, "max_wheel_mrad_s": 10000}),
    (
        "HELLO_ACK",
        1,
        {
            "session_id": 0xCAFEF00D,
            "host_nonce": 0x12345678,
            "proto_version": 1,
            "fw_major": 0,
            "fw_minor": 1,
            "fw_patch": 0,
            "command_timeout_ms": 250,
            "max_wheel_mrad_s": 12000,
            "control_period_us": 5000,
        },
    ),
    ("ACK", 2, {"acked_type": 2, "acked_seq": 2, "result": 0}),
    (
        "TELEMETRY",
        40000,
        {
            "fw_time_ms": 123456,
            "state": 3,
            "last_stop_reason": 0,
            "fault_flags": 5,
            "left_pos_ticks": -2147483648,
            "right_pos_ticks": 2147483647,
            "left_vel_mrad_s": -1,
            "right_vel_mrad_s": 8000,
            "left_duty_permille": -950,
            "right_duty_permille": 950,
            "last_cmd_seq": 65535,
            "cmd_age_ms": 20,
        },
    ),
    (
        "DIAG",
        7,
        {
            "rx_packets": 1000,
            "rx_crc_errors": 3,
            "rx_framing_errors": 2,
            "rx_rejected": 1,
            "watchdog_trips": 1,
            "loop_overruns": 0,
            "max_loop_us": 812,
            "tx_dropped": 0,
        },
    ),
    ("FAULT_EVENT", 9, {"fw_time_ms": 77, "state": 6, "fault_flags": 0x80000001, "fault_code": 31}),
]


def _raw_frame(
    version: int,
    mtype: int,
    seq: int,
    payload: bytes,
    length: int | None = None,
    corrupt_crc: bool = False,
) -> bytes:
    body = struct.pack("<BBHB", version, mtype, seq, len(payload) if length is None else length)
    body += payload
    crc = P.crc32c(body) ^ (1 if corrupt_crc else 0)
    return P.cobs_encode(body + struct.pack("<I", crc)) + b"\x00"


def invalid_cases() -> list[tuple[str, str, bytes]]:
    good_payload = struct.pack("<IiiH", 1, 100, -100, 150)
    return [
        ("crc_mismatch", "RSO_DEC_ERR_CRC", _raw_frame(1, 0x10, 1, good_payload, corrupt_crc=True)),
        ("short_packet", "RSO_DEC_ERR_SHORT", P.cobs_encode(b"\x01\x10\x01\x00\x00") + b"\x00"),
        ("bad_version", "RSO_DEC_ERR_VERSION", _raw_frame(2, 0x10, 1, good_payload)),
        (
            "length_field_mismatch",
            "RSO_DEC_ERR_LENGTH",
            _raw_frame(1, 0x10, 1, good_payload, length=10),
        ),
        ("oversize_payload", "RSO_DEC_ERR_OVERSIZE", _raw_frame(1, 0x10, 1, bytes(range(1, 50)))),
        ("cobs_overrun", "RSO_DEC_ERR_COBS", b"\x05\x11\x22\x00"),
    ]


def vectors() -> dict:
    return {
        "schema_version": 1,
        "protocol_version": P.PROTO_VERSION,
        "crc32c_check": CRC_CHECK,
        "cobs": [{"decoded": d.hex(), "encoded": e.hex()} for d, e in COBS_CASES],
        "messages": [
            {
                "name": name,
                "type": P.TYPE_BY_NAME[name],
                "seq": seq,
                "fields": fields,
                "frame": P.encode_message(name, seq, **fields).hex(),
            }
            for name, seq, fields in MESSAGE_CASES
        ],
        "invalid_frames": [
            {"case": c, "expect": e, "frame": f.hex()} for c, e, f in invalid_cases()
        ],
    }


def vectors_json(_params: dict | None = None) -> str:
    return json.dumps(vectors(), indent=2) + "\n"


def _bytes_init(b: bytes) -> str:
    return "{" + ", ".join(f"0x{x:02x}" for x in b) + "}"


def vectors_cpp(_params: dict | None = None) -> str:
    v = vectors()
    lines = [
        "// GENERATED by `robosystemops gen` from python/robosystemops/golden.py. Do not edit.",
        "#pragma once",
        "#include <cstdint>",
        "#include <vector>",
        '#include "rso_proto/wire.h"',
        "",
        "namespace golden {",
        "struct Cobs { std::vector<std::uint8_t> decoded, encoded; };",
        "struct Msg { const char* name; std::uint8_t type; std::uint16_t seq;",
        "             std::vector<std::int64_t> fields; std::vector<std::uint8_t> frame; };",
        "struct Invalid { const char* name; rso_dec_result_t expect;",
        "                 std::vector<std::uint8_t> frame; };",
        f"inline constexpr std::uint32_t kCrcCheck = 0x{CRC_CHECK['crc']:08X}u;",
        "inline const std::vector<Cobs> kCobs = {",
    ]
    for c in v["cobs"]:
        lines.append(
            f"    {{{_bytes_init(bytes.fromhex(c['decoded']))}, "
            f"{_bytes_init(bytes.fromhex(c['encoded']))}}},"
        )
    lines += ["};", "inline const std::vector<Msg> kMessages = {"]
    for m in v["messages"]:
        names = P.MESSAGES[m["type"]][2]
        fields = ", ".join(f"{m['fields'][n]}LL" for n in names)
        lines.append(
            f"    {{\"{m['name']}\", 0x{m['type']:02x}, {m['seq']}, {{{fields}}}, "
            f"{_bytes_init(bytes.fromhex(m['frame']))}}},"
        )
    lines += ["};", "inline const std::vector<Invalid> kInvalid = {"]
    for i in v["invalid_frames"]:
        lines.append(
            f"    {{\"{i['case']}\", {i['expect']}, " f"{_bytes_init(bytes.fromhex(i['frame']))}}},"
        )
    lines += ["};", "}  // namespace golden", ""]
    return "\n".join(lines)
