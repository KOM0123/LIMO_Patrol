# unity_navigation — 지도 자산·Nav2·접근 금지 구역

최신 반영: 2026-09-17. 실차 순찰 테스트로 AMCL 재초기화 관련 실측 내용을 추가했다.

- `launch/limo_navigation.launch.py`가 공통 진입점이다. 기존 UI standalone 실행도 이 구성을 사용한다.
- 로컬/글로벌 비용지도의 접근 금지 필터가 포함된 프로젝트 설정을 사용한다.
- `keepout_filter_adapter.py`는 마스크 발행만으로 성공 처리하지 않고 비용지도 적용 증거를 확인한다.
- 수동 구역 해제는 인증된 `ReleaseManualKeepout` 요청과 `manual-` 구역 식별자를 모두 확인한다.
- 실제 위험 구역은 이벤트 상태 절차로 처리한다. 기존 자동 해제 범위는 시나리오 1~4의 CLEARED이다.
- 시나리오 5의 별도 작업 구역 해제 절차는 운영 통합이 더 필요하다. 위험 구역을 수동 구역 해제 API로 지우지 않는다.
- 지도 파일명은 `mapping.yaml`, `mapping.pgm`, `mapping.pcd`, `mapping.ply`처럼 소문자로 통일했다.
- `waypoints/waypoints.filled.yaml`은 43개 지점과 null인 home_waypoint를 보존한다.
- 웨이포인트·경로 좌표는 이번 수정에서 바꾸지 않았다. `unity_prepare_runtime --home-waypoint`로 확인된 복귀 지점을 선택한다.
- `localization.launch.py`는 프로젝트 지도와 AMCL 설정을 사용한다. `wego_2d_nav`를 찾지 않는다.
- `navigation_only_launch.filled.py`의 기본 파라미터도 프로젝트 설정을 사용한다.
- RViz 설정은 `rviz/navigation.rviz`로 포함했다. 기존 WEGO 설정을 보존해 가져왔다.
- `bringup_drivers:=false`이면 WEGO 장비 패키지를 찾지 않는다. 기본 true는 기존 단독 실행 호환성을 위한 값이다.
- 통합 실행은 `unity_bringup/unity_full.launch.py`를 사용하며 장비 중복 방지를 위해 bringup_drivers 기본값을 false로 둔다.
- 옛 외부 Nav2 런치와 중복 실행하면 최종 /cmd_vel 중재를 우회할 수 있으므로 함께 실행하지 않는다.
- 보관된 Astra 설정은 publish_tf=false다. 실제 장비의 camera_link와 광학 프레임 TF 발행원을 확인해야 한다.
- Nav2와 실제 TF·초기 위치·정지 성능은 장비에서 확인해야 한다.

## 2026-09-17 실차 확인: AMCL 재초기화, Nav2 목표 ABORTED

- **`/initialpose` 토픽에 직접 발행해서 AMCL을 재위치시키는 방법이 이번 세션에서 여러 번 실패했다**
  (발행은 확인됐지만 `/amcl_pose`가 갱신되지 않음, 원인 미규명). 확실하게 되는 방법은
  `config/diff_navigation_params.filled.yaml`의 `amcl.initial_pose`(x/y/yaw)를 로봇의 실제 시작
  위치로 바꾸고(`set_initial_pose: true`), **전체 통합 런치를 재시작**하는 것이다 — RViz의
  "2D Pose Estimate"가 동작하는지는 이번에 확인하지 못했다.
- 실차 순찰 중 Nav2가 목표를 **`ABORTED`(status 6)로 실패시키는 사례가 반복 확인**됐다(안전 상태는
  `NORMAL`이었고 라이다/비전 정지와 무관). 경로 계산 실패인지 컨트롤러 복구 행동 소진인지는
  이번 세션에서 규명하지 못했다 — 다음 조사에서 Nav2 로그/costmap을 직접 확인할 것.
- `unity_bringup` README에도 적었듯, `bringup_drivers:=true`로 장비를 띄우려면 `wego_ws` 오버레이를
  Nav2/unity 오버레이보다 먼저 source해야 한다.

공통 빌드·배포 설정·실행 순서·검증 범위는 [프로젝트 README](../../README.md)를 따른다.

이번 오프라인 회귀 검증은 전체 자체 패키지 기준 623개 테스트 통과이며, 실제 로봇 주행이나 GPU/오디오 장치 검증은 포함하지 않는다.


장비 런치를 포함할 때 상위 `params_file`을 제거해 LiDAR가 운영 노드 YAML을 잘못 물려받지 않도록 한다. 스코프가 끝나면 원래 값은 복구된다.
