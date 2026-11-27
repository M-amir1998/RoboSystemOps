# Security policy

## Reporting a vulnerability

Please use GitHub's **private vulnerability reporting** for this repository
(Security → Report a vulnerability). Do not open a public issue for security problems.

## Threat model summary

- The robot network is a trust boundary. A ROS domain ID or namespace is **not** authentication.
- The wire protocol's CRC detects accidental corruption only; it is **not** a cryptographic integrity or
  authentication mechanism. The protocol has no command authentication; anyone with access to the
  serial link can command the firmware. This is documented as a known limitation.
- The firmware rejects malformed, oversized, stale, out-of-session and replayed (old sequence) frames
  under the documented session model. That gives robustness, not security against an active attacker.
- Debug/flash interfaces of a real MCU must be physically protected; the project provides no secure-boot
  or flash-encryption configuration.
- Optional SROS2/DDS-Security demos (if added) generate local demo credentials that must never be
  committed.

## Scope of claims

This project makes no claim of cyber-security or functional-safety certification.
