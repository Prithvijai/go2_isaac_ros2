# go2_description

URDF and meshes for the Unitree Go2, ported to ROS 2 (ament_cmake).

Source: `robots/go2_description` in https://github.com/unitreerobotics/unitree_ros
(BSD-3-Clause, see LICENSE). Taken from commit 382cc78.

Changes from upstream:
- Kept only the flat URDF (`urdf/go2.urdf`) and one copy of the meshes (`meshes/`).
- Mesh paths changed from `package://go2_description/dae/` to `package://go2_description/meshes/`.
- Dropped the ROS 1 files (catkin, `.launch`, ros_control config), the stale xacro files
  (they reference a `trunk.dae` that does not exist) and the duplicate `dae/` folder.

## Use

```bash
colcon build --packages-select go2_description
source install/setup.bash
ros2 launch go2_description display.launch.py
```

## Frames and joints

Root link: `base`. 12 actuated joints, `{FL,FR,RL,RR}_{hip,thigh,calf}_joint`.
Feet: `{FL,FR,RL,RR}_foot`. Sensor frames: `imu`, `radar`, `front_camera`.
