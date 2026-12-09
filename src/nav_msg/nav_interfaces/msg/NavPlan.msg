# Common pipeline contract. path is geometry for visualization/reference input.
# PATH uses path poses (optional increasing timestamps); spline fields are empty.
# BSPLINE uses exact control points/knots for execution; path is visualization only.
# The frame and start time for both representations are path.header.
uint64 task_id
uint8 PATH=0
uint8 BSPLINE=1
uint8 representation
nav_msgs/Path path
uint32 degree
geometry_msgs/Point[] control_points
float64[] knots

# For PATH: poses specify planned body orientations, not just geometry.
# False retains tangent-based heading; BSPLINE currently uses tangent heading.
bool use_path_orientation

# A constant-position plan for recoverable stopping/replanning.
# The velocity controller stops; it must not return to the pre-braking pose.
# It does not override task cancellation, pause, or invalid localization.
bool hold_position
