## Packages

| Package | Description |
|---------|-------------|
| `ur5e_d455_description` | UR5e + RealSense D455 URDF/mount, Gz Sim launch (`move_group_gz_ur5e.launch.py`), real-robot launch (`real_ur5e.launch.py`), and occlusion worlds |
| `abb_l515_moveit_config_ros2` | MoveIt 2 configuration (kinematics, planning, controllers) for the arm + L515 camera |
| `abb_control` | Arm-control node exposing the `move_arm_to_pose` service used by the planner |
| `abb_interfaces` | ROS 2 service interface definitions for arm control |

> The `abb_*` names are historical (the project began on an ABB IRB1200); the
> active robot is the UR5e configured in `ur5e_d455_description`.

---

## Requirements

- **Ubuntu 24.04** + **ROS 2 Jazzy**
- **Gazebo (Gz Sim)** via `ros-jazzy-ros-gz`, **MoveIt 2**, **UR** description/sim packages

```bash
sudo apt update
sudo apt install -y ros-jazzy-ur ros-jazzy-ur-simulation-gz \
  ros-jazzy-ur-moveit-config ros-jazzy-realsense2-description \
  ros-jazzy-ros-gz ros-jazzy-moveit
```

