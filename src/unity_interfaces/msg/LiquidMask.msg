unity_interfaces/DetectionReference detection
# Full source-image dimensions, mono8 encoding, 0 background / 255 foreground.
# Invalid mask is not evidence of no liquid.
bool valid false
sensor_msgs/Image mask
uint64 area_px
float32 confidence
string reason_code
