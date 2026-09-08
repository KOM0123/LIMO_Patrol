# unity_vision

`liquid_segmenter.py`만 아직 코드 자리뿐이다(main()이 NotImplementedError로
실행을 거부). 나머지는 구현돼 있다 — 실행 가능 여부는 아래 표와
`system_skeleton.yaml`의 `implementation` 필드를 확인할 것.

| 구현 파일 (unity_vision/ 내부) | 실행 위치 | 책임 |
|---|---|---|
| object_detector.py | limo | rev02 액체 박스 탐지와 주석 영상 생성. **2026-09-08부터 TensorRT**(TensorFlow 아님)로 추론 — 실제 LIMO에서 엔진 로드/추론/발행까지 확인함. `capture_dir` 설정 시 감지 프레임을 파일로도 저장(`docs/31`) |
| detection_confirmer.py | limo | 같은 위치의 탐지가 시간 창 안에서 일정 횟수 반복돼야만 확정 처리(2026-09-08 추가) — `unity_event_manager`의 확정 탐지 생산자 |
| liquid_segmenter.py | limo | 액체 후보 ROI에서 마스크와 면적 산출 (미구현, planned) |
| detection_localizer.py | limo | Depth와 TF로 탐지 위치를 map 좌표에 배치 |
| mapper_3d.py | limo | PointCloud 필터, map 변환, 3D 지도 누적과 저장 |

입출력은 unity_bringup/config/system_skeleton.yaml을 따른다.
config/development_plan.yaml은 구현 체크리스트이며 ROS 파라미터 파일이 아니다.
지도 좌표, 모델 경로, 임계값과 인증 정보는 임의로 채우지 않는다.
test/는 검증 전용이며 실제 로직은 위 모듈에 구현한다.
공통 메시지와 서비스는 unity_interfaces를 사용한다.

2026-09-07 학습한 단일 클래스 액체 박스 모델은
`models/liquid_rev02_20260907/`에 보존했다. `liquid_detector_core.py`는 모델의
7x7x5 출력을 검증하고 NMS 및 원본 영상 좌표로 변환한다. `object_detector.py`는
실제 `/camera/color/image_raw` header를 유지해 `/unity/detections`와
`/unity/detection_image`를 발행하도록 구현했다.

**2026-09-08 갱신**: LIMO에는 TensorFlow가 없어 노드를 실행하지 못했던 문제를
TensorRT로 해결했다. `.keras` → ONNX(`external_datasets/liquid_spills/
convert_to_onnx.py`) → LIMO에서 직접 `trtexec`로 FP32 엔진 빌드(엔진은
GPU/TensorRT 버전 전용이라 저장소에 커밋하지 않음, `models/
liquid_rev02_20260907/README.md`에 재현 명령 있음) 순서다. `object_detector.py`는
이제 `tensorrt` + `cuda-python`으로 추론한다. 실제 LIMO에서 엔진 로드부터
실제 이미지 추론, 탐지 발행까지 확인했다(`docs/30_TENSORRT_DEPLOYMENT.md`).
`unity_detection_confirmer`(신규)가 확정 안 된 탐지가 사건으로 넘어가지 않게
막아준다 — `unity_event_manager`의 `confirmed_input_topic`을 이 노드의 출력
(`/unity/confirmed_detections`)으로 설정해야 한다(`docs/28`).

`unity_event_manager`의 정식 evidence 저장은 depth(`unity_detection_localizer`
필수 입력)와 지도가 갖춰져야 열리는데 둘 다 아직 없어서, `object_detector.py`에
`capture_dir`/`capture_min_interval_sec` 파라미터를 추가해 감지된 프레임을
바로 파일로 저장하는 보조 기능을 넣었다(`docs/31`, evidence 파이프라인과는
별개, `capture_dir`을 비워두면 비활성).

이 모델은 액체 박스만 출력한다. 기존 `liquid_segmenter.py`의 원본 크기 마스크
계약을 대신하지 않으며, 일반 물체용 다중 클래스 YOLO 연결도 별도 작업이다.

전체 기준과 구현 순서는 docs/12_SYSTEM_SKELETON.md를 참고한다.

DetectionReference, LiquidMaskArray와 LocalizedDetectionArray는 unity_interfaces에
정의했다. 입력 영상 시각, 원본 인덱스와 map 좌표 연결은
docs/13_PERCEPTION_EVENT_FLOW.md를 따른다. 실제 모델, 마스크 생성과 TF 변환은 미구현이다.

models/model_catalog.template.yaml에는 detector와 liquid_segmenter의 파일 및 전처리
메타데이터 자리만 마련했다. 실제 모델이나 클래스 매핑은 없다.
