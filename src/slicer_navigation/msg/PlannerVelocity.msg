# Private output of the local planner. header.stamp is the control computation time.
std_msgs/Header header
# The exact fixed-map target stamp supplied by the move_base adapter.
time target_stamp
geometry_msgs/Twist twist
