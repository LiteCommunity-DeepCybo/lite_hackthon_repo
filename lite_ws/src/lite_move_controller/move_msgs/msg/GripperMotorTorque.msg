# Same header as the source /joint_states sample. Check its age before use.
std_msgs/Header header
# Signed motor feedback, N·m, in the driver's joint direction convention.
# A missing or nonfinite effort in this sample is invalid and reported as NaN.
float64 left_nm
float64 right_nm
bool left_valid
bool right_valid
