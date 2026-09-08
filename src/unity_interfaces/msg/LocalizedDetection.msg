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
