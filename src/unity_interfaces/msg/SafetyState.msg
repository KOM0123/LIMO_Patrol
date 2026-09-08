string UNKNOWN=UNKNOWN
string NORMAL=NORMAL
string SLOW=SLOW
string STOPPED=STOPPED
string ESTOP_LATCHED=ESTOP_LATCHED
string FAULT_LATCHED=FAULT_LATCHED
string RETURN_REQUIRED=RETURN_REQUIRED

builtin_interfaces/Time stamp
# UNKNOWN or stale state must not authorize motion.
string state "UNKNOWN"
bool latched false
string reason_code
string message
# Nonnegative absolute limits: linear.x in m/s, angular.z in rad/s.
# Zero is a stop limit, never an unlimited-speed sentinel.
float64 linear_speed_limit 0.0
float64 angular_speed_limit 0.0
