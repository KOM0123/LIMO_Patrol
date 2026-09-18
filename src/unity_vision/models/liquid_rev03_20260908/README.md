> 2026-09-16 상태 갱신: 아래 내용은 해당 리비전의 과거 학습·배포 기록이다. 이번 코드 점검에서는 재학습, GPU 추론 및 평가 수치 재현을 수행하지 않았다. 현재 폴더의 모델 파일: 없음. 실제 실행 엔진 경로는 [루트 README](../../../../README.md)의 설정 생성기로 지정한다.

# 2026-09-08 액체 검출 모델 rev03 (실제 LIMO 현장 데이터 반영)

원본: `/home/lyn/ai_docker/dataset/dl_images/liquid_spills/`.
`liquid_detector_rev03_finetuned.keras`와 `grid_targets.py`를 복사함.
모델 SHA-256: `4f9e58dcd3fcf4d70da24abb0dab3312a9c05a22faf0d22f01f63115de94d0b2`.

rev02와 입출력·전처리·구조는 동일하다(RGB float32 0~1, 224x224, 7x7x5
그리드, 단일 클래스 박스 검출) — 자세한 내용은
`../liquid_rev02_20260907/README.md` 참고. 바뀐 것은 학습 데이터뿐:
rev02를 실제 LIMO에 배포해 무선조종 실주행 테스트한 결과(`docs/31`)
드러난 두 문제(검은 바닥 재현율 저하, 바닥 유도선/케이블/신발 등 오탐)를
고치려고 실제 LIMO 카메라 캡처 88장(`external_datasets/liquid_spills/
limo_field_20260908/`, 양성 77/음성 11, 자동 라벨 후 사람이 `labelImg`로
2차 검토)을 `kaggle_trash_detection`+`oil_spillage`에 추가해 같은 방식
(증강 + 2단계 백본 fine-tuning)으로 재학습했다.

## 평가 결과 (2026-09-09)

rev02_finetuned와 같은 val 분할(kaggle+oil_spillage+limo_field_20260908,
seed=0)에서 나란히 평가(`evaluate_rev03_vs_rev02.py`):

- 전체 val(1,298장): recall 0.916→0.885, precision 0.930→0.916
  (원본 데이터 분포에 새 hard case를 섞은 트레이드오프로 소폭 하락)
- `limo_field_20260908` 슬라이스만(21장, 표본 작음): **recall
  0.450→0.700**, 음성 이미지 오탐(fp_on_empty) **2→0**, precision
  0.857→0.824, mean_IoU 0.692→0.610

실제 문제였던 사진 12장(검은 바닥 다중 얼룩 1장 + 오탐 원인 11장)에
두 모델을 나란히 돌린 정성 확인(`compare_rev02_rev03_on_problem_cases.py`,
결과 `limo_field_20260908/rev02_vs_rev03/`): 오탐 11개 중 rev02는
9개에서 박스쳤는데(신뢰도 0.50~0.90) **rev03는 전부 0개**. 검은 바닥
다중 얼룩 사진은 rev02가 1개, rev03가 2개(둘 다 실제 얼룩 위치) 잡았다.

**결론**: rev03이 원래 목표(검은 바닥 재현율, 선/사물 오탐)를 실제로
개선했음을 확인. 전체 지표 소폭 하락은 있지만 목표했던 문제 자체는
뚜렷하게 나아졌다. 자세한 내용은 `external_datasets/liquid_spills/
README.md`의 "rev03 학습 및 평가" 절.

## TensorRT 변환 (2026-09-09, 진행 중)

`liquid_detector_rev03_finetuned.onnx`는 이 폴더의 `.keras`를
`external_datasets/liquid_spills/convert_to_onnx_rev03.py`(rev02 때와
동일한 tf2onnx, opset 13, 입력 고정 batch=1)로 변환한 것이다.
`verify_onnx_parity_rev03.py`로 실제 이미지 5장 기준 Keras 대비 정확도
확인함(objectness 확률 오차 0.41%, 박스 좌표 오차 0.90% 이내 — rev02와
비슷한 수준).

**`.engine` 파일은 아직 없다** — 이 시점(2026-09-09)에 LIMO가 아직
도착하지 않아 엔진을 못 빌드했다. TensorRT 엔진은 빌드한 정확히 그
GPU/TensorRT 버전에서만 동작해서 실제 LIMO(Jetson Orin NX, TensorRT
10.3.0)에서 직접 빌드해야 한다:

```bash
# LIMO에서:
/usr/src/tensorrt/bin/trtexec --onnx=liquid_detector_rev03_finetuned.onnx \
  --saveEngine=liquid_detector_rev03_finetuned.engine
```

rev02와 같은 이유로 FP16이 아닌 **FP32로 빌드할 것**(박스 좌표 오차가
FP16에서 늘어남, 속도는 이 작은 모델엔 어차피 여유 있음). `unity_object_detector`의
`model_path`를 이 `.engine` 파일로 바꾸면 된다. LIMO 도착 후 엔진 빌드,
실제 이미지 추론 검증, 재배포, 실주행 재검증이 남았다.

