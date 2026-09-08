# /unity/velocity/source payload. Formalizes IF-115 (was custom/string
# status). Diagnostic/UI only; never the authority for what /cmd_vel is.
builtin_interfaces/Time stamp
# One of safety_core.VelocityModel.SOURCES, or NONE when nothing valid was
# selected.
string source
# Seconds since the selected source's command was received; 0 if source is
# NONE.
float32 age_sec
float32 linear_limit
float32 angular_limit
# NO_VALID_INPUT, an echoed SafetyState.state (e.g. ESTOP_LATCHED), or
# SELECTED when a source was chosen.
string reason
