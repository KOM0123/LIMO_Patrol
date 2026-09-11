# LIMO YOLO11n ROS2 객체 인식 노드

이 노드는 Orbbec 카메라 토픽 `/camera/color/image_raw`를 구독하고,
TensorRT 엔진으로 객체를 인식합니다.

- 탐지 결과(JSON): `/yolo/detections` (`std_msgs/msg/String`)
- 바운딩 박스 영상: `/yolo/annotated_image` (`sensor_msgs/msg/Image`)

기본적으로 `bolt`, `box`, `nut`, `pallet`에 해당하는 클래스 ID `0, 1, 2, 3`만
탐지합니다. `pipe`(클래스 ID `4`)는 모델 안에는 남아 있지만, 오탐 방지를 위해
탐지 결과와 바운딩 박스 영상에서 제외합니다.

## 주행 중 오탐 억제

한 프레임에서만 순간적으로 나온 결과는 바로 발행하지 않습니다. 같은 클래스가
비슷한 위치에서 연속 3프레임 탐지될 때부터 `/yolo/detections`와
`/yolo/annotated_image`에 표시합니다.

- `confirmation_frames`: 탐지 확정에 필요한 연속 프레임 수(기본값 `3`)
- `confirmation_iou`: 같은 위치로 판단할 바운딩 박스 IoU(기본값 `0.1`)
- `class_ids`: 활성 클래스 ID(기본값 `[0, 1, 2, 3]`, `pipe` 제외)

로봇의 이동 속도나 탐지 지연에 맞춰 실행 시 값을 변경할 수 있습니다.

```bash
ros2 run limo_yolo_detector yolo_detector --ros-args \
  -p confirmation_frames:=3 \
  -p confirmation_iou:=0.1
```

실제 물체가 늦게 표시되면 `confirmation_frames`를 `2`로 낮추고, 순간 오탐이
남으면 `4`로 높여 테스트하세요.

## TensorRT 엔진 생성

LIMO Jetson의 Conda `dl_env` 환경에서 FP16 TensorRT 엔진을 한 번 생성합니다.
생성된 `best.engine`은 Jetson과 TensorRT 버전에 따라 달라질 수 있으므로 Git에
올리지 않습니다. 모델(`best.pt`)이나 TensorRT 버전이 바뀌면 대상 Jetson에서
다시 생성하세요.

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

완료되면 `/home/wego/yolo_object_detection/models/best.engine` 파일이 생성됩니다.
이 경로는 노드의 기본 `model_path`입니다.

## 빌드 및 실행

아래 명령어는 **LIMO 로봇 터미널**에서 실행합니다.

```bash
cd /home/wego/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select limo_yolo_detector --symlink-install
source install/setup.bash
ros2 run limo_yolo_detector yolo_detector
```

실행 스크립트는 ROS2 환경을 불러온 뒤 Conda `dl_env`를 활성화합니다. 따라서
`rclpy`, Ultralytics, TensorRT를 하나의 노드 프로세스에서 사용할 수 있습니다.

## 카메라와 결과 확인

각 명령어는 별도의 **LIMO 로봇 터미널**에서 실행합니다.

```bash
ros2 launch orbbec_camera dabai.launch.py
```

```bash
ros2 run limo_yolo_detector yolo_detector
```

원격 SSH 환경에서는 `rqt_image_view` 화면을 직접 띄울 수 없으므로, 개발 PC에서
ROS 네트워크를 연결한 뒤 `/yolo/annotated_image` 토픽을 구독해 확인합니다.
