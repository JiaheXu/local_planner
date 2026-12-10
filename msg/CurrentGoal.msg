# One command from the global planner. Sequence starts at zero for each action.
string goal_id
uint32 sequence
geometry_msgs/PoseStamped pose
# Ordered interior bends in pose.header.frame_id, carried with this single target.
geometry_msgs/Pose[] via
bool follow_segment
bool cancel
