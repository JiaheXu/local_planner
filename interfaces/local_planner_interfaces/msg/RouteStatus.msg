# Snapshot from the global planner. Saved waypoint numbers are one-based.
builtin_interfaces/Time stamp
# Action UUID in hex. Empty for the startup idle snapshot.
string goal_id
# idle, accepted, approaching_entry, tracking, aligning, canceling,
# succeeded, canceled, or aborted
string state
# Zero means unavailable. Direct pose goals have no waypoint numbers.
uint32 destination_waypoint
uint32 last_reached_waypoint
uint32 approaching_waypoint
# Side of the last reached waypoint: unknown, shelf (1-7), table (8+).
string side
