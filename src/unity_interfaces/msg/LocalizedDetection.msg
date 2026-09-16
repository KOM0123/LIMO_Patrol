# Acquisition stamp retained, frame_id=map even if location is unavailable.
std_msgs/Header header
unity_interfaces/DetectionReference detection
string class_id
float32 confidence
geometry_msgs/Point map_position
bool location_valid false
string location_quality "UNAVAILABLE"
# E.g. depth unavailable or TF failure; do not drop the detection.
string reason_code
# Estimated ground-plane radius of the detection box (half of its larger
# real-world dimension), in meters. 0.0 means unavailable/not computed -
# consumers must fall back to their own default radius, not treat 0.0 as
# "a zero-size zone". Only meaningful when location_valid is true.
float32 extent_radius_m 0.0
