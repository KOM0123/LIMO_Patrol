# unity_utils — 공통 상태·인증·배포 유틸리티

최신 반영: 2026-09-16.

- `unity_limo_status_adapter`: 외부 LimoStatus를 수신 시각 기준의 LimoStatusSnapshot으로 변환한다.
- `unity_startup_monitor`: 장비·센서·TF·자산·Nav2·저장소·안전·속도 소유권을 검사한다.
- Nav2 lifecycle 응답은 수신 시각을 기록하고 만료시킨다. 오래 기다리는 요청도 제한한다.
- 자산의 package:// 경로를 설치 share 경로로 해석한다. symlink-install 자산은 최종 읽기 가능한 파일인지 확인한다.
- `unity_prepare_runtime`: 기준 설정에 실제 모델/저장/토큰 경로를 넣고 신규 실행 세션 ID를 만든다.
- `authorization.py`: 권한 0600의 비공개 토큰 파일을 읽어 관리 서비스 요청을 확인한다.
- `web_auth.py`: 두 화면의 계정 저장소를 공유한다. 파일 잠금으로 동시 초기화 충돌을 막고 쿠키 이름으로 세션을 분리한다.
- `control_client.py`: ROS 안전/임무/이벤트 제어 서비스와 화면의 연결 계층이다. 서비스 거절과 시간 초과는 오류로 반환한다.
- UNITY_RUNTIME_DIR 기본값은 ~/.local/state/unity이다. 상세 설정/계정 이관 예시는 루트 README를 따른다.

공통 빌드·배포 설정·실행 순서·검증 범위는 [프로젝트 README](../../README.md)를 따른다.

이번 오프라인 회귀 검증은 전체 자체 패키지 기준 623개 테스트 통과이며, 실제 로봇 주행이나 GPU/오디오 장치 검증은 포함하지 않는다.


시작 검사는 인지의 5개 단계별 수신 시각과 동적 map→base_link TF의 신선도를 모두 확인한다.

## 통합 실행 사전 검사

`runtime_validation.py`는 모델 파일, 토큰 권한, 공통 저장소, 임무/화면 카탈로그 경로와 후면 출발 경로를 검사한다. `unity_full.launch.py`가 노드를 만들기 전에 호출한다. 실제 모델 추론 성공을 보증하는 검사는 아니다.
같은 home_waypoint 설정은 새 세션에서 기존 파일을 재사용한다. YOLO의 다른 사용자 파라미터는 모델 경로를 채울 때 보존한다.
