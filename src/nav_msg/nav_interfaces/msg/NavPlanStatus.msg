# Execution feedback for one plan within one navigation task.
# A timestamp alone is not a task identity (for example while /clock is paused).
uint64 task_id
std_msgs/Header header
bool completed
