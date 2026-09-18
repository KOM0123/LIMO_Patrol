> 2026-09-16 상태 갱신: 아래 내용은 해당 리비전의 과거 학습·배포 기록이다. 이번 코드 점검에서는 재학습, GPU 추론 및 평가 수치 재현을 수행하지 않았다. 현재 폴더의 모델 파일: 없음. 실제 실행 엔진 경로는 [루트 README](../../../../README.md)의 설정 생성기로 지정한다.

# 2026-09-09 액체 검출 모델 rev04 (재배포 재검증에서 나온 새 오탐 반영)

원본: `/home/lyn/ai_docker/dataset/dl_images/liquid_spills/`.
`liquid_detector_rev04_finetuned.keras`와 `grid_targets.py`를 복사함.
모델 SHA-256: `f26746a9191d3517cb752fabaf7c973ff2684a5ee464aeeec4b43bd15ed2a12b`.

rev03와 입출력·전처리·구조는 동일하다 — 자세한 내용은
`../liquid_rev02_20260907/README.md` 참고. 바뀐 것은 학습 데이터뿐:
rev03을 실제 LIMO에 재배포해(`docs/32`) 새 공간에서 무선조종 재검증한
결과, rev03이 `limo_field_20260908` 방의 특정 사례(그 유도선, 검은
크록스)는 확실히 고쳤지만 일반화하지 못해 새 오탐이 나왔다: 노란
X자 바닥 표시, 파란/초록 바닥 테이프, 밝은색 운동화, 어두운 바닥 위
조명 반사광. 스테이징한 유출은 없어서 캡처된 58장 전부 강한 음성으로
`external_datasets/liquid_spills/limo_field_20260909/`에 등록해
`kaggle_trash_detection`+`oil_spillage`+`limo_field_20260908`에
추가하고 같은 방식(증강 + 2단계 백본 fine-tuning)으로 재학습했다.

## 평가 결과 (2026-09-09)

rev03_finetuned와 같은 val 분할(4개 소스, seed=0)에서 나란히 평가
(`evaluate_rev04_vs_rev03.py`): `limo_field_20260909` 슬라이스(오탐
12장)는 fp_on_empty **10→0**로 완전 개선. `limo_field_20260908` val
슬라이스(18장)에서는 recall 0.892→0.649로 처음엔 퇴보로 보였는데,
표본이 작아 생긴 노이즈였다 — **88장 전체로 재평가**(`evaluate_full_
limo_field_20260908.py`)하니 recall 0.854 vs 0.848, precision 0.871 vs
0.854로 거의 차이가 없었다.

정성 확인(`compare_rev03_rev04_on_problem_cases.py`, 결과
`external_datasets/liquid_spills/limo_field_20260909/rev03_vs_rev04/`):
새 오탐 5개(X자 표시, 새 방 유도선, 밝은 신발, 파란 테이프, 조명 반사)
전부 rev03은 박스쳤는데(신뢰도 0.51~0.97) rev04는 전부 0개. 어제
검은 바닥 다중 얼룩 사진은 rev04도 여전히 2개 잡았고 신뢰도가 오히려
올랐다(0.69/0.68→0.97/0.93).

**결론**: rev04는 rev03의 개선(검은 바닥 재현율)을 그대로 유지하면서
새 오탐을 완전히 고쳤다. 자세한 내용은
`external_datasets/liquid_spills/README.md`의 "rev04 학습 및 평가"
절과 `docs/32`.

## TensorRT 변환 (2026-09-09, 진행 중)

`liquid_detector_rev04_finetuned.onnx`는 이 폴더의 `.keras`를
`external_datasets/liquid_spills/convert_to_onnx_rev04.py`(rev02/rev03과
동일한 tf2onnx, opset 13, 입력 고정 batch=1)로 변환한 것이다.
`verify_onnx_parity_rev04.py`로 실제 이미지 5장 기준 Keras 대비 정확도
확인함(objectness 확률 오차 0.84%, 박스 좌표 오차 0.58% 이내 — rev02/
rev03과 비슷한 수준).

**`.engine` 파일은 아직 없다** — 이 시점(2026-09-09)에 리모가 충전
중이라 마지막 단계(ONNX→엔진, 리모에서 `trtexec`로 직접 빌드 필요)를
못 했다. 충전 끝난 후:

```bash
# LIMO에서:
/usr/src/tensorrt/bin/trtexec --onnx=liquid_detector_rev04_finetuned.onnx \
  --saveEngine=liquid_detector_rev04_finetuned.engine
```

(rev02/rev03과 같은 이유로 FP32로 빌드) 후 `unity_object_detector`의
`model_path`를 갱신하고, 실제 이미지 추론 검증, 재배포, 실주행
재검증이 남았다.

