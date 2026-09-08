# /unity/map3d/state payload. Status-only; the accumulated 3D map itself is
# written to files under maps_3d/ per docs/15_STORAGE_CONFIG.md, not published
# whole on a topic. Binds the ui_contract.yaml "map_3d" panel.
builtin_interfaces/Time stamp
string map_id
string map_version
# Empty until at least one save has completed.
builtin_interfaces/Time last_saved_stamp
# Path relative to runtime_root; empty until actual_paths_configured.
string path
bool save_in_progress false
string reason_code
