# /unity/network/state payload. Formalizes IF-116 (was custom/string status).
# Published by unity_ui_bridge from Admin heartbeat freshness, not from raw
# DDS discovery; LIMO-local nodes keep working even when this is DISCONNECTED.
string CONNECTED=CONNECTED
string DEGRADED=DEGRADED
string DISCONNECTED=DISCONNECTED

builtin_interfaces/Time stamp
string state "DISCONNECTED"
# Zero/epoch until the first heartbeat is received.
builtin_interfaces/Time last_admin_heartbeat
float32 heartbeat_age_sec
uint32 pending_sync_count
