# unity_vision — 탐지·위치·프레임 확정

최신 반영: 2026-09-17.

- `object_detector.py`는 TensorRT 액체 탐지를 `/unity/liquid_detections`로 발행한다.
- `detection_merger.py`가 YOLO의 `/unity/yolo_detections`와 프레임 단위로 합쳐 `/unity/detections`와 `/unity/detection_image`를 발행한다.
- 병합 배열의 인덱스와 그 배열로 그린 주석 이미지가 대응한다. 다른 생산자의 동일 인덱스로 결과가 뒤섞이지 않는다.
- 병합은 다른 생산자를 최대 0.5초 기다리고 원본 프레임 부재에는 제한된 대기 후 폐기한다. 최근 완료 프레임도 제한된 수로만 기억한다.
- 위치 계산은 촬영 시점의 깊이·CameraInfo·TF를 사용한다. 실패한 위치를 map 원점으로 대체하지 않는다.
- 병합 지연을 수용하도록 기준 설정의 깊이/보정 캐시를 90개, 3초로 조정했다. 헤더 시각의 동기 허용 오차는 유지했다.
- 같은 프레임의 중복 박스는 확정 횟수를 늘리지 않는다. 서로 다른 프레임의 관측이 필요하다.
- FrameCache는 삽입 순서를 이용해 만료된 앞부분만 제거한다. 큐와 캐시는 용량이 제한된다.
- `mapper_3d.py`는 복셀 누적과 PLY 저장을 담당한다. liquid_segmenter는 계획 모듈이다.
- models 하위 README는 과거 학습 기록이다. 이 작업에서 모델을 재학습하거나 GPU 정확도를 재평가하지 않았다.
- **(2026-09-17) `unity_3d_mapper`(`mapper_3d.py`)는 기본 통합 런치(`unity_system.launch.py`)의
  NODES 목록에서 제거됐다.** 코드/테스트는 그대로 유지되지만, 점당 순수 Python 좌표변환 루프가
  Jetson에서 CPU 46%를 잡아먹는 게 실측 확인됐고, `unity_ui`(제거된 관리자 대시보드)의 3D 지도
  위젯 외에는 소비하는 곳이 없어서 뺐다. 다시 켜려면 `unity_bringup/launch/unity_system.launch.py`의
  `NODES` 튜플에 `("unity_vision", "unity_3d_mapper")`를 되돌리면 된다.

공통 빌드·배포 설정·실행 순서·검증 범위는 [프로젝트 README](../../README.md)를 따른다.

이번 오프라인 회귀 검증은 전체 자체 패키지 기준 623개 테스트 통과이며, 실제 로봇 주행이나 GPU/오디오 장치 검증은 포함하지 않는다.

