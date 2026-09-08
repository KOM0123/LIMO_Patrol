string UNKNOWN=UNKNOWN
string PENDING=PENDING
string RUNNING=RUNNING
string SUCCEEDED=SUCCEEDED
string FAILED=FAILED
string BLOCKED=BLOCKED

# ROS time of this step update, not image acquisition time.
builtin_interfaces/Time stamp
string response_id
string event_id
# Same step command ID used by ExecuteEventStep.
string command_id
uint8 scenario_id
string step
string state "UNKNOWN"
string component
string result_code
string message
# Only set after finalized local images and JSONL append, flush and fsync.
bool evidence_committed false
string original_image_path
string annotated_image_path
# Only set after the navigation layer has acknowledged zone application.
string keepout_zone_id
