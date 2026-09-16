# 2026-09-10 액체 검출 모델 rev06 (kaggle_trash_detection 제외, 도메인 정제)

원본: `/home/lyn/ai_docker/dataset/dl_images/liquid_spills/`.
`liquid_detector_rev06_finetuned.keras`/`.onnx`와 `grid_targets.py`를
복사함.
모델 SHA-256: `ea9f94ece23ae5388de43b8d9648135dc9d35224b5d70d167495b15d6c483e96`.
ONNX SHA-256: `c8b02bb083f1786ea5d7ae0e15323254cc5fe82b56257b73d863ac4f4d17e9c2`.

백본은 rev04와 동일한 MobileNetV2(rev05의 EfficientNetB0 아님 — 변수
하나만 바꾸려고 고정). 데이터만 rev04에서 `kaggle_trash_detection`을
제외. 처음엔 그 소스의 라벨이 잘못됐다고 의심했으나(카펫 텍스처 위
박스), 확대해서 다시 보니 실제 얼룩이 맞았고, 진짜 이유는 **이
건물(강의실/휴게실)에 카펫이 전혀 없고 전부 데코타일**이라 그
표면 도메인 자체가 배포 환경과 무관하다는 것으로 정정됨. 자세한
경위는 `대화기록.md`의 2026-09-09/10 관련 절 참고.

## 평가 결과 (2026-09-10)

`compare_rev04_rev06.py`(신규)로 rev04와 rev06을 실제 오탐
holdout(`limo_field_20260909_rev04_holdout/` 26장,
`limo_field_20260909_rev05_deploy_test_images/` 32장 — 소화기 케이스
포함)과 실제 액체 보존 세트(`limo_field_20260908` 77장,
paired-reference `liquid_small`/`liquid_medium` 각 10장)에 나란히
돌렸다:

- **26장 홀드아웃 오탐률: rev04 92% → rev06 42%** (지금까지 나온
  결과 중 최고 — rev05의 54%보다도 나음)
- **32장 세트(소화기 포함): rev04 9% → rev06 6%** — 둘 다 소화기는
  정확히 0건(rev05만 유일하게 이 케이스에서 실패했었음)
- **실제 액체 보존**: `limo_field_20260908` 100%→97%(2/77 놓침),
  `liquid_small` 100%→100%(변화 없음), **`liquid_medium` 100%→60%**
  (동일 얼룩의 프레임별 신뢰도가 0.94/0.44/0.06으로 들쭉날쭉 —
  완전히 못 보는 건 아니고 일관성이 떨어진 상태)

바닥 영역만 보게 제한하는 방안도 검토했으나, 남은 오탐(노란 바닥
표시 등)의 박스 y좌표가 실제 액체 박스와 화면상 위치가 겹쳐(둘 다
바닥 평면 위에 납작하게 있음) 위치 기반 필터로는 구분이 안 된다는
것을 데이터로 확인하고 폐기했다(`check_floor_region.py`).

**종합 판단**: 지금까지 시도한 것 중(rev05 백본 교체, 2단계 cascade,
바닥 영역 제한) 유일하게 실제로 검증된 개선. 중간 크기 스필 인식
불안정이라는 대가가 있지만 전반적으로 rev04보다 나은 트레이드오프로
판단해 배포를 진행한다.

## TensorRT 변환 및 온디바이스 검증 (2026-09-10, 완료)

ONNX 변환·정확도 확인 완료(objectness 오차 0.0004%, 박스 오차
0.0004% — CPU 전량 비교, 지금까지 중 가장 정확). 리모가 일시적으로
`No route to host`였다가 재연결 후 `trtexec`로 엔진 빌드 완료
(`&&&& PASSED`, 400 qps, 평균 GPU 연산 2.46ms — rev04와 동일한
MobileNetV2라 속도도 rev04 수준으로 복귀).

실제 `ObjectDetector` 클래스를 `rclpy`로 직접 띄워(rev05 검증 때
발견한 `max_inference_hz` 속도 제한 함정을 피하려고 `node._infer()`+
`decode_grid()`를 직접 호출) 4장 재검증 — 전부 오프라인 평가와
일치:

| 케이스 | 결과 |
|---|---|
| 어두운 바닥 다중 얼룩 | 3개 검출, 신뢰도 1.0/1.0/0.998 (재현율 양호) |
| 흰 신발 오탐 | 0개 검출 (참 음성 유지) |
| 노란 바닥 표시 | 1개 검출, 0.9999 (알려진 대로 여전히 오탐) |
| 빨간 소화기 오탐(rev05 실패 사례) | 0개 검출 (정상 판정, rev04와 동일) |

**결론**: rev06 온디바이스 배포가 오프라인 평가와 완전히 일치하는
동작을 보인다. 재배포(`ros2 run unity_vision unity_object_detector`
실행, `model_path`를 새 `.engine`로)와 무선조종 실주행 재검증은
사용자 담당.
