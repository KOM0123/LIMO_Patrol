# Snapshot published by the Unity adapter; vendor source is unmodified.
# Distinct name avoids nested vendor type shadowing in Humble Python codegen.
builtin_interfaces/Time stamp
limo_msgs/LimoStatus raw
# Callback-entry ROS time, not raw.header.stamp.
builtin_interfaces/Time received_at
# Evaluation-time age relative to received_at. Consumers recheck freshness.
builtin_interfaces/Duration age
# No sample must not appear healthy just because age defaults to zero.
bool has_received false
bool stale true
# Diagnostic only: raw.header.stamp must never replace received_at.
bool source_stamp_valid false
