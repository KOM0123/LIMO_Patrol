# unity_interfaces — ROS 자료형 계약

최신 반영: 2026-09-16.

- msg/srv 필드의 안전 조건·단위·헤더 연결 설명을 한국어로 정리했다.
- ReleaseSafety, SetEventStatus, ReleaseManualKeepout 요청에 auth_token을 추가했다.
- RetryEventResponse는 event_id와 auth_token으로 실패한 우회 단계의 재시도를 요청한다.
- 서비스 필드가 바뀌었으므로 생산자/소비자 패키지를 함께 다시 빌드해야 한다. 기존 생성 타입과 혼용하지 않는다.
- DetectionReference는 병합된 /unity/detections의 원본 헤더와 0 기반 인덱스를 참조한다.
- SafetyState의 UNKNOWN/만료 값은 주행 허가가 아니다. 속도 제한 0은 정지이다.
- ExecuteEventStep.accepted는 완료가 아니다. 같은 command_id의 EventResponseState로 완료 증거를 확인한다.
- 기존 LIMO vendor 메시지는 변경하지 않았다. 정확한 자료형 목록은 msg/와 srv/를 따른다.

공통 빌드·배포 설정·실행 순서·검증 범위는 [프로젝트 README](../../README.md)를 따른다.

이번 오프라인 회귀 검증은 전체 자체 패키지 기준 623개 테스트 통과이며, 실제 로봇 주행이나 GPU/오디오 장치 검증은 포함하지 않는다.

