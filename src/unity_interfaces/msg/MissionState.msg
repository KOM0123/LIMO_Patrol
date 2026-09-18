# 상태 보고이며 그 자체로 상태 전이를 명령하지 않는다. 웨이포인트 인덱스 -1은 미선택이다.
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
int32 waypoint_index -1
string waypoint_id
uint32 completed_loops
string error_code
string message
