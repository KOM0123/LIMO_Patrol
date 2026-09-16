# LIMO YOLOv8n ROS2 객체 인식 노드

Orbbec 카메라 토픽 `/camera/color/image_raw`를 구독하여 TensorRT 엔진으로 객체를 인식합니다.

## 토픽

- 탐지 결과(JSON): `/yolo/detections` (`std_msgs/msg/String`)
- 바운딩 박스 영상: `/yolo/annotated_image` (`sensor_msgs/msg/Image`)

## 인식 클래스

`bolt`, `box`, `nut`, `pallet` (ID `0, 1, 2, 3`)

## 파라미터

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `confidence` | `0.60` | 탐지 신뢰도 임계값 |
| `confirmation_frames` | `3` | 순간 오탐 억제 — 동일 객체가 연속으로 확인되어야 하는 프레임 수 |

한 프레임에서만 순간적으로 나온 결과는 바로 발행하지 않고, 같은 객체가 연속 `confirmation_frames` 프레임 동안 확인될 때만 `/yolo/detections`와 `/yolo/annotated_image`에 표시합니다.

## 모델

4개 클래스 데이터셋으로 학습한 YOLOv8n 가중치(`best.pt`)를 사용합니다.

> `best.pt`와 `best.engine`은 용량 및 Jetson/TensorRT 환경 의존성 때문에 Git에 포함하지 않습니다. 각 대상 LIMO에서 모델을 배치하고 엔진을 생성해야 합니다.

## 실행

LIMO 로봇 터미널에서 다음 순서로 실행합니다. 터미널 3개가 필요합니다.

**1) 카메라 실행**

```bash
source /opt/ros/humble/setup.bash
ros2 launch orbbec_camera dabai.launch.py
```

**2) YOLO 탐지 노드 실행**

```bash
source /home/wego/miniconda3/etc/profile.d/conda.sh
conda activate dl_env
source /opt/ros/humble/setup.bash
source /home/wego/ros2_ws/install/setup.bash
ros2 run limo_yolo_detector yolo_detector
```

**3) 결과 영상 확인 (`/yolo/annotated_image` 토픽 선택)**

```bash
source /opt/ros/humble/setup.bash
ros2 run rqt_image_view rqt_image_view
```

실행 중에 신뢰도를 임시 변경하려면 다음을 사용합니다.

```bash
ros2 param set /limo_yolo_detector confidence 0.60
```

## TensorRT 엔진 생성

모델이 바뀌면 LIMO Jetson에서 엔진을 다시 생성합니다.

```bash
source /home/wego/miniconda3/etc/profile.d/conda.sh
conda activate dl_env
yolo export \
  model=/home/wego/yolo_object_detection/models/best.pt \
  format=engine \
  imgsz=640 \
  half=True \
  batch=1 \
  device=0
```
