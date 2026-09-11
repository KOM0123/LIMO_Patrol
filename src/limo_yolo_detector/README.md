# LIMO YOLO11n ROS2 detector

The node subscribes to `/camera/color/image_raw`, runs the TensorRT engine at
`/home/wego/yolo_object_detection/models/best.engine`, and publishes:

- `/yolo/detections` (`std_msgs/msg/String` JSON)
- `/yolo/annotated_image` (`sensor_msgs/msg/Image`)

By default, the node enables class IDs `0, 1, 2, 3` (`bolt`, `box`, `nut`,
`pallet`). `pipe` (class ID `4`) is retained in the TensorRT model but excluded
from detection output and annotated images.

## TensorRT engine

On the LIMO Jetson, use the Conda `dl_env` environment to create the FP16
TensorRT engine once. The generated `best.engine` is hardware-specific, so it
is not stored in Git; regenerate it on the target Jetson whenever the model or
TensorRT version changes.

```bash
conda activate dl_env
yolo export \
  model=/home/wego/yolo_object_detection/models/best.pt \
  format=engine \
  imgsz=640 \
  half=True \
  batch=1 \
  device=0
```

This creates `/home/wego/yolo_object_detection/models/best.engine`, which is
the default `model_path` used by the node.

Build on the LIMO Jetson:

```bash
cd /home/wego/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select limo_yolo_detector --symlink-install
source install/setup.bash
ros2 run limo_yolo_detector yolo_detector
```

The launcher activates Conda `dl_env` after sourcing ROS2 so `rclpy`,
`cv_bridge`, Ultralytics, and TensorRT are available in one process.
