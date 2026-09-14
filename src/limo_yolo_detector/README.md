# LIMO YOLOv8n ROS2 객체 인식 노드

Orbbec 카메라 토픽 `/camera/color/image_raw`를 구독하여 TensorRT 엔진으로 객체를 인식합니다.

- 탐지 결과(JSON): `/yolo/detections` (`std_msgs/msg/String`)
- 바운딩 박스 영상: `/yolo/annotated_image` (`sensor_msgs/msg/Image`)
- 인식 클래스: `bolt`, `box`, `nut`, `pallet` (ID `0, 1, 2, 3`)

## 2026-09-14 작업 내역

### 로봇에 적용한 변경

- 4개 클래스 데이터셋으로 학습한 YOLOv8n 가중치(`best.pt`)를 LIMO에 배치했습니다.
- Jetson의 `dl_env` 환경에서 FP16 TensorRT 엔진(`best.engine`)을 생성했습니다.
- 카메라 토픽과 YOLO 노드를 실행해 `/yolo/detections`, `/yolo/annotated_image` 발행을 확인했습니다.
- 순간 오탐을 줄이기 위해 동일 객체가 연속 3프레임 확인될 때만 결과를 발행하도록 설정했습니다.
- rqt 바운딩 박스 표시 기준을 신뢰도 `0.60` 이상으로 변경했고, 노드 기본값도 `0.60`으로 적용했습니다.

### Git 브랜치에 반영한 내용

- 브랜치: `feature/limo-yolo-v3`
- YOLO 탐지 노드의 기본 신뢰도: `0.25` → `0.60`
- 현재 적용 모델 기준으로 YOLOv8n 및 4개 클래스 정보를 문서화했습니다.
- `main` 브랜치는 수정하지 않았습니다.

> `best.pt`와 `best.engine`은 용량 및 Jetson/TensorRT 환경 의존성 때문에 Git에 포함하지 않습니다. 각 대상 LIMO에서 모델을 배치하고 엔진을 생성해야 합니다.

## 실행

LIMO 로봇 터미널에서 다음 순서로 실행합니다.

```bash
source /home/wego/miniconda3/etc/profile.d/conda.sh
conda activate dl_env
source /opt/ros/humble/setup.bash
source /home/wego/ros2_ws/install/setup.bash
ros2 run limo_yolo_detector yolo_detector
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
