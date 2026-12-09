# Internal goal envelope. /goal_pose remains geometry_msgs/PoseStamped.
# Nonzero opaque task identity assigned by nav_core, not a ROS timestamp.
uint64 task_id
std_msgs/Header header
geometry_msgs/Pose pose
