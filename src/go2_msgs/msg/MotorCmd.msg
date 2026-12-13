float32 q # [rad] target joint angle
float32 dq # [rad/s] target joint velocity

float32 tau # [Nm] feedforward torque, added to the PD output

float32 kp # [Nm/rad] position gain
float32 kd # [Nm/rad/s] velocity gain