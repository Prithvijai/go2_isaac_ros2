# Motor order: FR, FL, RR, RL; each leg: hip, thigh, calf
std_msgs/Header header

MotorState[12] motor_state
sensor_msgs/Imu imu
float32[4] foot_force   # [N] order: FR, FL, RR, RL
