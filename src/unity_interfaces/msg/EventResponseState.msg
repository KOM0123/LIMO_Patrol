# command_id로 단계 요청과 응답을 연결한다. 저장 완료는 이미지 확정과 JSONL fsync 이후에만 참이다.
string UNKNOWN=UNKNOWN
string PENDING=PENDING
string RUNNING=RUNNING
string SUCCEEDED=SUCCEEDED
string FAILED=FAILED
string BLOCKED=BLOCKED

builtin_interfaces/Time stamp
string response_id
string event_id
string command_id
uint8 scenario_id
string step
string state "UNKNOWN"
string component
string result_code
string message
bool evidence_committed false
string original_image_path
string annotated_image_path
string keepout_zone_id
