# Firmware link and state as seen by the host transport client (published by the hardware
# interface every control cycle). Freshness is judged by the receiver on its own steady clock.
uint8 LINK_DISCONNECTED=0
uint8 LINK_HANDSHAKING=1
uint8 LINK_CONNECTED=2
uint8 LINK_VERSION_MISMATCH=3

builtin_interfaces/Time stamp
uint8 link_state
bool telemetry_fresh
uint8 fw_state          # rso_fw_state_t; 255 = no telemetry received yet
uint32 fw_faults        # firmware fault bit mask (docs/safety/firmware_state_machine.md)
uint32 session_id
uint64 link_losses
