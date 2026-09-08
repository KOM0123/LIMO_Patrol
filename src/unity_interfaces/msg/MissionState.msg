# State names follow docs/04_SD.md; this message does not drive transitions.
string BOOT=BOOT
string SELF_CHECK=SELF_CHECK
string READY=READY
string PATROLLING=PATROLLING
string INSPECTING=INSPECTING
string PAUSED=PAUSED
string RETURNING=RETURNING
string SAFETY_STOP=SAFETY_STOP
string FAULT=FAULT
string SHUTDOWN=SHUTDOWN
string BLOCKED=BLOCKED
string FAULT_LOCALIZATION=FAULT_LOCALIZATION
string FAULT_NAVIGATION=FAULT_NAVIGATION

builtin_interfaces/Time stamp
string state "BOOT"
string trajectory_id
# Zero-based index; -1 means no selected waypoint.
int32 waypoint_index -1
string waypoint_id
# Number of fully completed patrol loops, not the current loop number.
uint32 completed_loops
string error_code
string message
