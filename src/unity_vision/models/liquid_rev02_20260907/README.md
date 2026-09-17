> 2026-09-16 상태 갱신: 아래 내용은 해당 리비전의 과거 학습·배포 기록이다. 이번 코드 점검에서는 재학습, GPU 추론 및 평가 수치 재현을 수행하지 않았다. 현재 폴더의 모델 파일: 없음. 실제 실행 엔진 경로는 [루트 README](../../../../README.md)의 설정 생성기로 지정한다.

# 2026-09-07 액체 검출 모델

원본: `/home/lyn/ai_docker/dataset/dl_images/liquid_spills/`.
`liquid_detector_rev02_finetuned.keras`와 `grid_targets.py`를 복사함.
모델 SHA-256: `325ce650a588400847e8fb6313633a72ee3aadb4f43f8469cfd40f0a50c071c1`.

입력은 RGB float32 0~1, TensorFlow bilinear resize 224x224이며
출력은 7x7x5 그리드(첫 채널 objectness logit, 나머지 박스 파라미터)다.
학습과 동일하게 추가 MobileNet 전처리를 적용하지 않는다.
추론 시 `compile=False`로 로드하고 동봉한 디코더를 사용한다.
액체 단일 클래스 박스 검출이며 분할 마스크나 물/기름 종류를 출력하지 않는다.

공개 검증셋 기록: precision 0.898, recall 0.891, mean IoU 0.760.
이미지 단위 분할 결과이며 LIMO 실측 결과가 아니다.
출처별 이용 조건은 ai_docker의 README와 sources/를 참고한다.

## TensorRT 변환 (2026-09-08)

`liquid_detector_rev02_finetuned.onnx`는 이 폴더의 `.keras`를
`external_datasets/liquid_spills/convert_to_onnx.py`(tf2onnx, opset 13,
입력 고정 batch=1)로 변환한 것이다. `verify_onnx_parity.py`로 실제
이미지 5장 기준 Keras 대비 정확도 확인함(objectness 확률 오차 0.3%,
박스 좌표 오차 0.75% 이내).

**`.engine` 파일은 이 저장소에 없다** — TensorRT 엔진은 빌드한 정확히
그 GPU/TensorRT 버전에서만 동작해서 실제 LIMO(Jetson Orin NX, TensorRT
10.3.0)에서 직접 빌드해야 한다:

```bash
# LIMO에서:
/usr/src/tensorrt/bin/trtexec --onnx=liquid_detector_rev02_finetuned.onnx \
  --saveEngine=liquid_detector_rev02_finetuned.engine
```

FP16(`--fp16`)은 박스 좌표 오차가 1.7%까지 늘어나 FP32로 확정했다(속도는
어차피 이 작은 모델엔 넘치게 빠르다 — LIMO 실측 FP32 평균 2.24ms/프레임,
461 qps). `unity_object_detector`의 `model_path`가 이 `.engine` 파일을
가리켜야 한다.

**실제 LIMO에서 검증한 내용(2026-09-08)**: 위 명령으로 빌드한 엔진을
`unity_object_detector`(TensorRT로 재작성됨, `object_detector.py`)에서
직접 로드해 실제 이미지로 추론 → 탐지 3건(신뢰도 0.994~0.9998) 정상
출력 확인. `docs/30_TENSORRT_DEPLOYMENT.md` 참고.

