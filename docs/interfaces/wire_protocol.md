# Wire protocol v1 (host ↔ MCU)

Implementations: C11 `protocol/` (firmware and host, no OS, no allocation) and the Python
reference `python/robosystemops/protocol.py`. The two are written independently and are
cross-checked against generated golden vectors (`protocol/vectors/golden_vectors.json`).

## Framing

```
wire:    COBS(packet) 0x00
packet:  version:u8 | type:u8 | seq:u16 | len:u8 | payload[len] | crc32c:u32
         \_______________ CRC-32C covers these bytes ___________/
```

| Item | Rule |
|---|---|
| Byte order | little-endian for every multi-byte field. Fields are serialized one by one; C structs are never sent raw |
| Version | `1`. A CRC-valid packet with another version is rejected and counted (`RSO_DEC_ERR_VERSION`) |
| Payload | 0–48 bytes. Every message type has one fixed size, and any other length is rejected |
| Packet size | 9–57 bytes. Encoded frame ≤ 58 bytes plus the delimiter (59) |
| CRC | CRC-32C (Castagnoli): reflected poly `0x82F63B78`, init and xorout `0xFFFFFFFF`, check value `crc32c("123456789") = 0xE3069283` |
| Stuffing | COBS (Cheshire & Baker). The encoder emits a code byte after a final full 254-byte block, as the paper's algorithm does. Decoders accept both forms |
| Delimiter | `0x00`. A sender may send a leading `0x00` to flush a partial frame at the receiver |

### Receiver behaviour (bounded)

The decoder takes one byte at a time with a fixed 58-byte buffer and constant work per byte.

| Condition | Result | Recovery |
|---|---|---|
| more than 58 bytes without a delimiter | `ERR_OVERSIZE`, reported once | discard until the next `0x00` |
| malformed stuffing | `ERR_COBS` | next frame |
| fewer than 9 bytes | `ERR_SHORT` | next frame |
| checksum mismatch | `ERR_CRC` | next frame |
| `len` ≠ frame size, or `len` > 48 | `ERR_LENGTH` | next frame |
| unsupported version | `ERR_VERSION` | next frame |
| empty frame (`0x00 0x00`) | ignored, counted | — |

Every error is counted in the decoder statistics, and the firmware reports the counts in `DIAG`.
**A frame that fails any check never changes actuator state.**

## Sequence numbers

- Each direction has its own `u16` counter. The sender increments it per frame and it wraps
  modulo 2¹⁶.
- "Newer" uses serial-number arithmetic (RFC 1982):
  `newer(a, b) ⇔ 0 < (a − b) mod 2¹⁶ < 2¹⁵`. Equal values are duplicates. A difference of
  exactly 2¹⁵ counts as old.
- The firmware accepts a `WHEEL_CMD` only if its `seq` is newer than the last accepted command of
  the current session, so duplicates and reordered frames are rejected. `HELLO` resets this state.
- Sequence numbers detect duplication and reordering **on an honest link**. They do not protect
  against replay by an attacker (see Security).

## Messages

All values are fixed-point integers, so NaN and Inf cannot be expressed. Units are in the field
names.

### Host → firmware

| Type | Name | Payload | Size | Receiver rules |
|---|---|---|---|---|
| `0x01` | HELLO | `host_nonce:u32, version:u8` | 5 | starts a new session: new `session_id`, sequence state cleared, pending command discarded, **drive disarmed**, nonce echoed in HELLO_ACK |
| `0x02` | ARM | `session_id:u32` | 4 | only from DISARMED, current session, no latched fault, fresh heartbeat. The host sends it only on explicit operator authorization |
| `0x03` | DISARM | `session_id:u32` | 4 | **accepted whatever the session** (stop requests are always honoured) |
| `0x04` | CLEAR_FAULTS | `session_id:u32` | 4 | FAULT_LATCHED → DISARMED, only if the fault cause is no longer present. Never re-arms |
| `0x05` | ESTOP | `reason:u8` | 1 | **accepted always**; latches E_STOP (software stop; not a certified E-stop) |
| `0x10` | WHEEL_CMD | `session_id:u32, left_mrad_s:i32, right_mrad_s:i32, ttl_ms:u16` | 14 | only while ACTIVE in the current session with a newer `seq`, `|ω| ≤ max_wheel_mrad_s` (out of range is **rejected, not clamped**), `1 ≤ ttl_ms`. Valid until receipt + min(`ttl_ms`, `command_timeout_ms`) |
| `0x11` | HEARTBEAT | `session_id:u32, host_time_ms:u32` | 8 | refreshes host liveness. `host_time_ms` is for diagnostics and is never compared with firmware time |
| `0x20` | CONFIG_SET | `session_id:u32, command_timeout_ms:u16, max_wheel_mrad_s:i32` | 10 | only while DISARMED. Can only **lower** limits below the compiled maxima |

### Firmware → host

| Type | Name | Payload | Size |
|---|---|---|---|
| `0x81` | HELLO_ACK | `session_id:u32, host_nonce:u32, proto_version:u8, fw_major:u8, fw_minor:u8, fw_patch:u8, command_timeout_ms:u16, max_wheel_mrad_s:i32, control_period_us:u16` | 20 |
| `0x82` | ACK | `acked_type:u8, acked_seq:u16, result:u8` (0 OK, 1 bad session, 2 bad state, 3 fault active, 4 out of range, 5 stale seq, 6 no heartbeat, 7 unsupported) | 4 |
| `0x90` | TELEMETRY | `fw_time_ms:u32, state:u8, last_stop_reason:u8, fault_flags:u32, left_pos_ticks:i32, right_pos_ticks:i32, left_vel_mrad_s:i32, right_vel_mrad_s:i32, left_duty_permille:i16, right_duty_permille:i16, last_cmd_seq:u16, cmd_age_ms:u16` | 34 |
| `0x91` | DIAG | `rx_packets:u32, rx_crc_errors:u32, rx_framing_errors:u32, rx_rejected:u32, watchdog_trips:u16, loop_overruns:u16, max_loop_us:u16, tx_dropped:u16` | 24 |
| `0x92` | FAULT_EVENT | `fw_time_ms:u32, state:u8, fault_flags:u32, fault_code:u8` | 10 |

Encoder positions wrap modulo 2³². The host differences consecutive samples with wrap-safe
arithmetic and never uses absolute values. `fw_time_ms` is a free-running millisecond counter
since boot that wraps at 2³² ms, and it is for diagnostics only. `cmd_age_ms` is `0xFFFF` until
the first accepted command of the session, then saturates (stickily) at `0xFFFE`.

## Timing contract

| Quantity | Default (single source `robot.yaml`) | Owner |
|---|---|---|
| host command rate | 50 Hz | host |
| command TTL (`ttl_ms`) | 150 ms (≥ 2 host periods) | host sets it, firmware caps it |
| firmware command timeout | 250 ms with no valid command while ACTIVE → stop, then latch `CMD_TIMEOUT` | firmware, monotonic clock |
| heartbeat | 10 Hz | host |
| telemetry | 50 Hz | firmware |
| host telemetry timeout | 200 ms → host supervisor fault | host, steady clock |

The firmware enforces expiry with its own monotonic clock and never trusts host time. If the host
freezes, the firmware stops the wheels by itself.

## Versioning policy

- `version` changes for any incompatible change to framing, CRC, field layout or semantics.
  Adding a new message type within v1 is compatible, because unknown types are rejected and
  counted.
- HELLO carries the host's version, and HELLO_ACK the firmware's. A mismatch ends the handshake,
  and the host stays disconnected.
- The golden vectors and the PRNG reference sequence are part of the contract. Changing them
  requires a version bump.

## Security limitations

- **CRC is not authentication.** CRC-32C detects accidental corruption. Anyone who can write to
  the link can forge valid frames. There is no cryptographic command authentication in v1.
- Sessions and sequence numbers reject stale, duplicated and out-of-order frames from an honest
  peer. They do not stop a deliberate replay.
- Mitigations outside the protocol: a physically protected link, restricted device permissions on
  the host (`dialout` group only), no network bridging of the serial link, and an independent
  physical power cutoff.

## Verification evidence (host, 2026-11-28)

| Check | Result |
|---|---|
| C tests (`protocol/tests`): CRC anchor, single-bit (all 424) and 32-bit burst detection, COBS anchors, round trips, resynchronization, oversize discard, random-chunk partial reads, every single-bit frame corruption rejected, golden invalid frames | 28/28 pass (MSVC 19.50 and Clang 20.1.8, strict warnings) |
| Cross-implementation | C decodes all 14 Python-generated golden frames to identical fields and re-encodes them byte for byte. This check found and fixed a real size-table bug in HELLO_ACK (18 vs 20 bytes) |
| Python tests (`python/tests/test_protocol.py`) | pass, including committed-vector drift check |
| Deterministic mutation fuzz (every build) | 30 000 mutated frames + 1 M noise bytes: invariants hold, resync always succeeds, noise yields 0 packets |
| libFuzzer (Clang 20.1.8, ASan + coverage on the decoder) | 6.0 M executions in 121 s, coverage 51 edges / 332 features, corpus 14 → 131, **no crash, no leak** |
