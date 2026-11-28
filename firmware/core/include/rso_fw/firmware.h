/* Firmware application core: protocol session handling, safety state machine, command watchdog,
 * wheel control and telemetry. Portable C11 with no OS, no heap and fixed memory.
 *
 * Threading contract: rso_fw_rx() and rso_fw_step() must not run concurrently. On the ESP32 target
 * the RX task hands bytes to the control task through a bounded queue (firmware/esp32). The host
 * SIL calls both from one thread.
 *
 * Safety-oriented, NOT certified. A software stop is not a physical emergency stop. */
#ifndef RSO_FW_FIRMWARE_H
#define RSO_FW_FIRMWARE_H

#include "rso_fw/robot_params.h"
#include "rso_fw/rso_time.h"
#include "rso_fw/txq.h"
#include "rso_fw/wheel.h"
#include "rso_hal/hal.h"
#include "rso_proto/messages.h"
#include "rso_proto/wire.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RSO_FW_VERSION_MAJOR 0u
#define RSO_FW_VERSION_MINOR 1u
#define RSO_FW_VERSION_PATCH 0u

/* Compiled upper bound (single source: robot.yaml timing.firmware_command_timeout_ms);
 * CONFIG_SET may only lower the active value, down to the minimum. */
#define RSO_FW_MAX_CMD_TIMEOUT_MS RSO_P_COMMAND_TIMEOUT_MS
#define RSO_FW_MIN_CMD_TIMEOUT_MS 50u
/* A controlled stop longer than this is never configurable (bounded stop attempt). */
#define RSO_FW_MAX_STOP_TIMEOUT_US 5000000u
/* STOPPING completes only after the plausibility condition held this long. */
#define RSO_FW_STOP_SETTLE_US 50000u
/* Consecutive steps without clock progress before CLOCK_STUCK latches. */
#define RSO_FW_STUCK_CLOCK_STEPS 3u

typedef enum {
    RSO_FW_BOOT = 0,
    RSO_FW_DISARMED = 1,
    RSO_FW_ACTIVE = 2,
    RSO_FW_STOPPING = 3,
    RSO_FW_FAULT_LATCHED = 4,
    RSO_FW_ESTOP = 5
} rso_fw_state_t;

/* Fault flag bits (TELEMETRY.fault_flags, FAULT_EVENT.fault_code = bit index). Stable codes. */
enum {
    RSO_FAULT_CMD_TIMEOUT = 0,
    RSO_FAULT_STALL_LEFT = 2,
    RSO_FAULT_STALL_RIGHT = 3,
    RSO_FAULT_TRACKING_LEFT = 4,
    RSO_FAULT_TRACKING_RIGHT = 5,
    RSO_FAULT_ESTOP_MSG = 6,
    RSO_FAULT_ESTOP_INPUT = 7,
    RSO_FAULT_TIMING_OVERRUN = 8,
    RSO_FAULT_BATTERY_LOW = 9,
    RSO_FAULT_CONFIG_INVALID = 10,
    RSO_FAULT_BATTERY_UNAVAILABLE = 11, /* monitoring configured but the reading failed */
    RSO_FAULT_STOP_TIMEOUT = 12,
    RSO_FAULT_CLOCK_STUCK = 13 /* monotonic clock did not advance for several steps */
};
#define RSO_FAULT_BIT(b) (1u << (b))

typedef enum {
    RSO_STOP_NONE = 0,
    RSO_STOP_DISARM_REQUEST = 1,
    RSO_STOP_RECONNECT = 2,
    RSO_STOP_CMD_TIMEOUT = 3,
    RSO_STOP_FAULT = 5,
    RSO_STOP_ESTOP = 6,
    RSO_STOP_BATTERY = 7
} rso_stop_reason_t;

typedef struct {
    uint32_t boot_id;              /* seeds session ids (random on target, fixed in SIL) */
    uint16_t command_timeout_ms;   /* no valid command for this long while ACTIVE -> stop+latch */
    uint16_t heartbeat_timeout_ms; /* ARM requires host traffic within this window */
    int32_t max_wheel_mrad_s;      /* commands above this are rejected (not clamped) */
    uint16_t telemetry_period_ms;
    uint16_t diag_period_ms;
    uint32_t stop_timeout_us;  /* STOPPING longer than this disables the drive anyway */
    float stop_speed_rad_s;    /* both wheels below this = stopped */
    uint32_t overrun_limit_us; /* control gap above this while driving latches a fault */
    uint16_t battery_min_mv;   /* 0 disables the check */
    rso_wheel_config_t wheel[RSO_WHEEL_COUNT];
} rso_fw_config_t;

typedef struct {
    uint32_t rx_packets;
    uint32_t rx_rejected;
    uint32_t rx_unknown_type;
    uint16_t watchdog_trips;
    uint16_t loop_overruns;
    uint16_t max_loop_us;
} rso_fw_counters_t;

typedef struct {
    rso_hal_t hal;
    rso_fw_config_t cfg;
    rso_fw_config_t compiled; /* limits CONFIG_SET may not exceed */
    rso_fw_state_t state;
    uint32_t fault_flags;
    rso_stop_reason_t last_stop_reason;
    rso_fw_state_t stop_target; /* state entered when STOPPING completes */
    rso_time_us_t stopping_since_us;
    bool stop_settled;
    rso_time_us_t stop_settled_since_us;
    /* session */
    uint32_t session_id; /* 0 = no session */
    uint32_t session_counter;
    bool have_cmd_seq;
    uint16_t last_cmd_seq;
    rso_time_us_t last_host_rx_us;
    bool host_seen;
    /* command */
    float cmd_rad_s[RSO_WHEEL_COUNT];
    rso_time_us_t cmd_received_us;
    rso_time_us_t cmd_expires_us;
    bool cmd_valid;
    bool cmd_age_saturated; /* sticky: age >= 0xFFFE ms (prevents 2^32 us aliasing) */
    rso_time_us_t last_valid_cmd_us;
    /* control */
    rso_wheel_t wheel[RSO_WHEEL_COUNT];
    rso_time_us_t last_step_us;
    bool stepped;
    uint8_t stuck_clock_steps;
    uint32_t time_ms;     /* free-running ms since boot for the wire (wraps at 2^32 ms) */
    uint32_t time_rem_us; /* sub-millisecond carry */
    rso_time_us_t next_telemetry_us;
    rso_time_us_t next_diag_us;
    /* transport */
    rso_decoder_t rx;
    rso_txq_t tx;
    uint16_t tx_seq;
    rso_fw_counters_t counters;
    bool valid;
} rso_fw_t;

void rso_fw_default_config(rso_fw_config_t *c);
bool rso_fw_config_valid(const rso_fw_config_t *c);
/* Returns false (and latches CONFIG_INVALID with the drive disabled) on invalid input. */
bool rso_fw_init(rso_fw_t *fw, const rso_hal_t *hal, const rso_fw_config_t *cfg);
/* Feed received bytes; complete frames are processed immediately (O(1) per byte). */
void rso_fw_rx(rso_fw_t *fw, const uint8_t *data, size_t len);
/* One control period: faults, state machine, wheel loops, outputs, telemetry, TX drain. */
void rso_fw_step(rso_fw_t *fw);

const char *rso_fw_state_name(rso_fw_state_t s);

#ifdef __cplusplus
}
#endif

#endif /* RSO_FW_FIRMWARE_H */
