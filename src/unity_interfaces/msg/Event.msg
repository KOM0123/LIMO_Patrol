string ACTIVE=ACTIVE
string ACKNOWLEDGED=ACKNOWLEDGED
string IN_PROGRESS=IN_PROGRESS
string CLEARED=CLEARED
string FALSE_POSITIVE=FALSE_POSITIVE
string LOCATION_UNAVAILABLE=UNAVAILABLE

# Stamp is the event update time; spatial data below is in frame_id=map.
std_msgs/Header header
string event_id
# Team class-map key; no person-only event category is introduced.
string event_type
float32 confidence
string status
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen
# Zero until cleared; status is authoritative.
builtin_interfaces/Time cleared_at
# Event position validity is independent of robot pose validity.
geometry_msgs/Point map_position
bool location_valid false
string location_quality "UNAVAILABLE"
geometry_msgs/Pose robot_pose
bool robot_pose_valid false
# References on LIMO, not inline image bytes or guaranteed PC-local paths.
string original_image_path
string annotated_image_path

# Source observations joined to this event; do not treat these as tracking IDs.
unity_interfaces/DetectionReference[] observations
# Visual scenario 1..6, or 0 when not assigned; not a detector class number.
uint8 scenario_id
# Empty until associated with an actual mission; never invent a waypoint.
string trajectory_id
string waypoint_id
