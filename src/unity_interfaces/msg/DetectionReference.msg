# Identifies one result in /unity/detections for a source image.
# Header preserves camera acquisition stamp and optical frame.
std_msgs/Header source_header
# Zero-based index in the original Detection2DArray; never reorder on join.
uint32 detection_index
