Header header
geometry_msgs/Vector3 force
geometry_msgs/Quaternion orientation
# Body moments from the attitude and rate loops in so3_control, N·m.
geometry_msgs/Vector3 moment
float64[3] kR
float64[3] kOm
quadrotor_msgs/AuxCommand aux
