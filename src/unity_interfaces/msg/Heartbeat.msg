# /unity/admin/heartbeat payload. Admin UI publishes this periodically while
# running; unity_ui_bridge tracks its freshness to classify NetworkState.
builtin_interfaces/Time stamp
# Producer id, e.g. unity_admin_ui.
string source
