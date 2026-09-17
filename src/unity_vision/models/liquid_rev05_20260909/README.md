> 2026-09-16 상태 갱신: 아래 내용은 해당 리비전의 과거 학습·배포 기록이다. 이번 코드 점검에서는 재학습, GPU 추론 및 평가 수치 재현을 수행하지 않았다. 현재 폴더의 모델 파일: 없음. 실제 실행 엔진 경로는 [루트 README](../../../../README.md)의 설정 생성기로 지정한다.

# 2026-09-09 액체 검출 모델 rev05 (백본 교체: MobileNetV2 → EfficientNetB0)

원본: `/home/lyn/ai_docker/dataset/dl_images/liquid_spills/`.
`liquid_detector_rev05_finetuned.keras`/`.onnx`와 `grid_targets.py`를
복사함.
모델 SHA-256: `395097b85bd5a8e7815c72b6b2b9bbaf175865139273510b83d277409d7f3cf7`.
ONNX SHA-256: `b4e79e25c823fc8408a64be8271732be17bf732ddfc6309bd2ae834c38b7c13a`.

rev04와 학습 데이터·입출력 shape는 완전히 동일하다(`(1,224,224,3)`→
`(1,7,7,5)`) — 바뀐 것은 백본뿐이다. rev02~rev04의 "재배포할 때마다
그 방의 새 오탐 발견 → hard negative 추가" 사이클이 반복되는 걸 보고
작은 MobileNetV2(약 226만 파라미터) 백본의 표현 용량 부족 가설을
세워 `detection_model.py`에 `backbone_name` 파라미터를 추가하고
EfficientNetB0(약 406만 파라미터)로 교체했다. 자세한 배경은
`docs/33_REV05_BACKBONE_EXPERIMENT.md`.

## 학습·평가 결과 (2026-09-09)

2단계 fine-tuning 최선 val_loss 0.534(epoch 92 조기 종료). 표준 검증
분할에서 precision 0.915/recall 0.854 — rev03·rev04와 대략 동률이라
이 지표만으로는 개선을 알 수 없었다. 이 실험이 실제로 겨냥한
`limo_field_20260909_rev04_holdout/`(rev04 재배포 후 실제 오탐 26장)
으로 재검증(`compare_rev04_rev05_on_holdout.py`): **오탐률
24/26(92%)→14/26(54%)**. 선/이음새·의자·신발·햇빛 반사·전경 사물
경계 유형은 거의 다 사라졌지만, **노란 바닥 표시(`yellow_floor_mark`)
유형은 전혀 안 고쳐졌고 일부는 신뢰도가 더 올랐다**(가설 절반만 맞음
— 상세 내용은 `docs/33`).

## TensorRT 변환 및 온디바이스 검증 (2026-09-09, 완료)

`convert_to_onnx_rev05.py`(rev04와 동일한 tf2onnx, opset 13, 고정
batch=1)로 변환, `verify_onnx_parity_rev05.py`로 Keras 대비 정확도
확인(objectness 확률 오차 0.004%, 박스 좌표 오차 0.007% — 전량 CPU로
비교해 rev02~04보다도 오차가 작음).

LIMO에서 `trtexec`로 엔진 빌드 완료(`&&&& PASSED`, 181 qps, 평균 GPU
연산 5.5ms — rev04(463qps/2.15ms)보다 느리지만 카메라 프레임레이트에
전혀 문제 없는 수준):

```bash
# LIMO에서:
/usr/src/tensorrt/bin/trtexec --onnx=liquid_detector_rev05_finetuned.onnx \
  --saveEngine=liquid_detector_rev05_finetuned.engine
```

실제 `ObjectDetector` 클래스를 `rclpy`로 직접 인스턴스화하고(같은
`parameter_overrides` 방식) 온디바이스 엔진으로 3장을 재검증:
어두운 바닥 다중 얼룩(1개 검출, 0.983 — 오프라인 평가와 일치), 신발
오탐(0개 검출, 참 음성 유지), 노란 바닥 표시(1개 검출, 0.9999 —
오프라인 holdout 결과와 정확히 일치, 여전히 오탐).

**검증 중 발견한 함정**: 세 이미지를 빠르게 연속으로 `_on_image()`에
넣었더니 노란 표시 이미지가 "0개 검출"로 나와 처음엔 "온디바이스에서는
고쳐졌나?" 오해할 뻔했다. 원인은 모델이 아니라 `ObjectDetector`
자체의 `max_inference_hz=30` 속도 제한 — 세 번째 호출이 직전 호출로부터
33ms 안에 들어와 조용히 무시된 것(예외도 없음). `node._infer()`+
`decode_grid()`를 직접 호출해 우회 확인하고 나서야 실제로는 정상적으로
1개 검출(0.9999)이 나온다는 걸 확인했다. 앞으로 같은 방식으로 여러
이미지를 검증할 때는 호출 사이에 지연을 두거나 노드를 이미지마다 새로
만들어야 한다. 진단 과정은
`external_datasets/liquid_spills/check_resize_diff_rev05.py`에 남김
(전처리 알고리즘 차이가 원인이 아님을 먼저 배제하는 데 씀).

**결론**: rev05 TensorRT 배포는 오프라인 평가와 정확히 일치하는
동작을 보인다 — 다수 오탐 유형은 개선됐고, 노란 바닥 표시는 알려진
대로 미해결 상태로 배포된다. 재배포·재검증(무선조종 재주행)은
사용자 담당.

