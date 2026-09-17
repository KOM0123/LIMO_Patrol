# 갱신 시각과 지도 좌표를 담는다. 위치 유효성과 로봇 자세 유효성은 서로 독립적이다.
string ACTIVE=ACTIVE
string ACKNOWLEDGED=ACKNOWLEDGED
string IN_PROGRESS=IN_PROGRESS
string CLEARED=CLEARED
string FALSE_POSITIVE=FALSE_POSITIVE
string LOCATION_UNAVAILABLE=UNAVAILABLE

std_msgs/Header header
string event_id
string event_type
float32 confidence
string status
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen
builtin_interfaces/Time cleared_at
geometry_msgs/Point map_position
bool location_valid false
string location_quality "UNAVAILABLE"
geometry_msgs/Pose robot_pose
bool robot_pose_valid false
# 실행 데이터 경로 기준의 이미지 참조이며 PC에 이미 내려받았다는 뜻은 아니다.
string original_image_path
string annotated_image_path

unity_interfaces/DetectionReference[] observations
# 시각 시나리오 번호 1~6이며 0은 미지정이다. 모델 클래스 번호가 아니다.
uint8 scenario_id
string trajectory_id
string waypoint_id
