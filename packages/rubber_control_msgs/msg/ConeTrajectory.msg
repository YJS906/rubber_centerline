# One computation result: geometry and speed policy cannot cross between frames.
nav_msgs/Path path
float32 speed_scale
builtin_interfaces/Time valid_until
string state
string source_id
uint64 epoch
uint64 sequence

# Planner decision, carried atomically with path and speed policy.
string stop_reason
