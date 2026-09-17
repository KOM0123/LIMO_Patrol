# UNKNOWN이나 만료 상태로는 주행할 수 없다. 제한값은 선속도 m/s, 각속도 rad/s이며 0은 정지이다.
string UNKNOWN=UNKNOWN
string NORMAL=NORMAL
string SLOW=SLOW
string STOPPED=STOPPED
string ESTOP_LATCHED=ESTOP_LATCHED
string FAULT_LATCHED=FAULT_LATCHED
string RETURN_REQUIRED=RETURN_REQUIRED

builtin_interfaces/Time stamp
string state "UNKNOWN"
bool latched false
string reason_code
string message
float64 linear_speed_limit 0.0
float64 angular_speed_limit 0.0
