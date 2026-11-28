"""Reference implementation of the RoboSystemOps wire protocol v1 (see
docs/interfaces/wire_protocol.md). Written independently of the C implementation (bitwise CRC,
`struct` field layouts) so that golden vectors cross-check two implementations.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

PROTO_VERSION = 1
MAX_PAYLOAD = 48
HEADER_SIZE = 5
CRC_SIZE = 4
MAX_PACKET = HEADER_SIZE + MAX_PAYLOAD + CRC_SIZE
MAX_ENCODED = MAX_PACKET + MAX_PACKET // 254 + 1

# type: (name, struct format, field names). Formats are little-endian with no padding.
MESSAGES: dict[int, tuple[str, str, tuple[str, ...]]] = {
    0x01: ("HELLO", "<IB", ("host_nonce", "version")),
    0x02: ("ARM", "<I", ("session_id",)),
    0x03: ("DISARM", "<I", ("session_id",)),
    0x04: ("CLEAR_FAULTS", "<I", ("session_id",)),
    0x05: ("ESTOP", "<B", ("reason",)),
    0x10: ("WHEEL_CMD", "<IiiH", ("session_id", "left_mrad_s", "right_mrad_s", "ttl_ms")),
    0x11: ("HEARTBEAT", "<II", ("session_id", "host_time_ms")),
    0x20: ("CONFIG_SET", "<IHi", ("session_id", "command_timeout_ms", "max_wheel_mrad_s")),
    0x81: (
        "HELLO_ACK",
        "<IIBBBBHiH",
        (
            "session_id",
            "host_nonce",
            "proto_version",
            "fw_major",
            "fw_minor",
            "fw_patch",
            "command_timeout_ms",
            "max_wheel_mrad_s",
            "control_period_us",
        ),
    ),
    0x82: ("ACK", "<BHB", ("acked_type", "acked_seq", "result")),
    0x90: (
        "TELEMETRY",
        "<IBBIiiiihhHH",
        (
            "fw_time_ms",
            "state",
            "last_stop_reason",
            "fault_flags",
            "left_pos_ticks",
            "right_pos_ticks",
            "left_vel_mrad_s",
            "right_vel_mrad_s",
            "left_duty_permille",
            "right_duty_permille",
            "last_cmd_seq",
            "cmd_age_ms",
        ),
    ),
    0x91: (
        "DIAG",
        "<IIIIHHHH",
        (
            "rx_packets",
            "rx_crc_errors",
            "rx_framing_errors",
            "rx_rejected",
            "watchdog_trips",
            "loop_overruns",
            "max_loop_us",
            "tx_dropped",
        ),
    ),
    0x92: ("FAULT_EVENT", "<IBIB", ("fw_time_ms", "state", "fault_flags", "fault_code")),
}
TYPE_BY_NAME = {name: t for t, (name, _, _) in MESSAGES.items()}


class ProtocolError(ValueError):
    pass


def crc32c(data: bytes) -> int:
    """Bitwise CRC-32C (reflected poly 0x82F63B78). crc32c(b"123456789") == 0xE3069283."""
    crc = 0xFFFFFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x82F63B78 if crc & 1 else 0)
    return crc ^ 0xFFFFFFFF


def cobs_encode(data: bytes) -> bytes:
    """Cheshire & Baker COBS (paper algorithm: a full 254-byte block is followed by a code)."""
    out = bytearray([0])
    code_idx, code = 0, 1
    for byte in data:
        if byte == 0:
            out[code_idx] = code
            code_idx, code = len(out), 1
            out.append(0)
            continue
        out.append(byte)
        code += 1
        if code == 0xFF:
            out[code_idx] = code
            code_idx, code = len(out), 1
            out.append(0)
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        i += 1
        if code == 0 or i + code - 1 > len(data):
            raise ProtocolError("malformed COBS")
        block = data[i : i + code - 1]
        if 0 in block:
            raise ProtocolError("zero byte inside COBS block")
        out += block
        i += code - 1
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


@dataclass(frozen=True)
class Packet:
    type: int
    seq: int
    payload: bytes
    version: int = PROTO_VERSION


def encode_packet(pkt: Packet) -> bytes:
    if len(pkt.payload) > MAX_PAYLOAD:
        raise ProtocolError("payload too long")
    body = struct.pack("<BBHB", pkt.version, pkt.type, pkt.seq & 0xFFFF, len(pkt.payload))
    body += pkt.payload
    return cobs_encode(body + struct.pack("<I", crc32c(body))) + b"\x00"


def decode_frame(frame: bytes) -> Packet:
    """Decode one frame (with or without the trailing 0x00)."""
    if frame.endswith(b"\x00"):
        frame = frame[:-1]
    if len(frame) > MAX_ENCODED:
        raise ProtocolError("oversize frame")
    raw = cobs_decode(frame)
    if len(raw) < HEADER_SIZE + CRC_SIZE:
        raise ProtocolError("short frame")
    (crc_rx,) = struct.unpack("<I", raw[-4:])
    if crc32c(raw[:-4]) != crc_rx:
        raise ProtocolError("crc mismatch")
    version, mtype, seq, length = struct.unpack("<BBHB", raw[:5])
    if length > MAX_PAYLOAD or length != len(raw) - HEADER_SIZE - CRC_SIZE:
        raise ProtocolError("length mismatch")
    if version != PROTO_VERSION:
        raise ProtocolError("unsupported version")
    return Packet(mtype, seq, bytes(raw[5:-4]), version)


def encode_message(name: str, seq: int, **fields: int) -> bytes:
    mtype = TYPE_BY_NAME[name]
    _, fmt, names = MESSAGES[mtype]
    if set(fields) != set(names):
        raise ProtocolError(f"{name}: expected fields {names}, got {sorted(fields)}")
    payload = struct.pack(fmt, *(fields[n] for n in names))
    return encode_packet(Packet(mtype, seq, payload))


def decode_message(frame: bytes) -> tuple[str, int, dict[str, int]]:
    pkt = decode_frame(frame)
    if pkt.type not in MESSAGES:
        raise ProtocolError(f"unknown message type 0x{pkt.type:02x}")
    name, fmt, names = MESSAGES[pkt.type]
    if len(pkt.payload) != struct.calcsize(fmt):
        raise ProtocolError(f"{name}: payload size {len(pkt.payload)}")
    return name, pkt.seq, dict(zip(names, struct.unpack(fmt, pkt.payload), strict=True))


def seq_newer(a: int, b: int) -> bool:
    d = (a - b) & 0xFFFF
    return 0 < d < 0x8000
