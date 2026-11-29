# Host safety supervisor and command arbiter state (rso_safety_node).
uint8 INHIBIT_NONE=0
uint8 INHIBIT_ESTOP=1
uint8 INHIBIT_FAULT=2
uint8 INHIBIT_NOT_ACTIVE=3
uint8 INHIBIT_NO_SOURCE=4

builtin_interfaces/Time stamp
string state             # BOOT, DISARMED, ARMING, ACTIVE, DEGRADED, STOPPING, FAULT_LATCHED, E_STOP_REQUESTED
uint32 fault_mask        # host fault bits (rso::host::HostFault)
string[] faults          # names of the latched host faults
bool motion_authority
float64 velocity_scale   # supervisor scale x protective field scale, [0, 1]
float64 protective_scale
float64 min_clearance_m
uint8 inhibit
string selected_source   # "", "teleop" or "mission"
bool teleop_authorized
string last_refusal
