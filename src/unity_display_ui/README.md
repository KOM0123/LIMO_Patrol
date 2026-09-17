# unity_display_ui — 후면 화면

최신 반영: 2026-09-16.

- ament_python 패키지로 구성했다. `ros2 run unity_display_ui unity_display_ui`로 별도 실행한다.
- 기본 주소는 http://127.0.0.1:8090이다. 필요 시 REAR_DISPLAY_BIND_HOST를 명시한다.
- 로그인 전 상태/화면 접근을 제한하고 제어는 관리자만 허용한다. 다른 출처의 제어 요청도 차단한다.
- 정지/재개 버튼은 임무 서비스의 PAUSE/RESUME을 사용한다. `/cmd_vel`을 직접 발행하지 않는다.
- 비상 정지 중에도 해제 점검에 필요한 카메라를 켤 수 있다. 센서 켜기와 주행 재개는 별개다.
- 비상 정지는 SafetySupervisor 서비스를 사용한다. 카메라/LiDAR를 끄는 동작으로 대신하지 않는다.
- 해제는 사용자 확인과 관리자 토큰이 필요하다. 해제 성공은 주행 재개나 센서 복구 성공을 의미하지 않는다.
- 상태 화면은 ROS에서 받은 안전·임무 상태를 반영한다. 오래된 안전 상태는 정상으로 표시하지 않는다.
- UNITY_RUNTIME_DIR을 관리자 화면과 동일하게 설정한다. 계정은 공유하고 세션 쿠키는 limo_rear_session으로 분리한다.
- 기록은 UNITY_RUNTIME_DIR/rear_display에 저장한다. CPU/네트워크/센서 표시와 실측 주행 검증은 구분한다.

공통 빌드·배포 설정·실행 순서·검증 범위는 [프로젝트 README](../../README.md)를 따른다.

이번 오프라인 회귀 검증은 전체 자체 패키지 기준 623개 테스트 통과이며, 실제 로봇 주행이나 GPU/오디오 장치 검증은 포함하지 않는다.


후면의 START/RETURN은 `/api/mission` → `/unity/mission/command`로 전달한다.
START 기본 경로는 `REAR_DEFAULT_TRAJECTORY`로 지정하며 미설정·안전 상태 미확인 시 버튼을 비활성으로 표시한다.
관리자 호출은 통신 채널이 연결되지 않아 비활성이다. 성공한 것처럼 로그만 남기지 않는다.

## 통합 런치 연결

`unity_full.launch.py`가 공통 ROS 파라미터와 실행 저장소를 전달한다. `rear_display:=false`로 제외할 수 있다. `rear_trajectory:=전체순찰`처럼 유효한 경로를 지정하면 후면 START 요청에 사용한다.
