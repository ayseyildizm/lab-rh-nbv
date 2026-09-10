<p align="center">
  <h1 align="center">RH-NBV: Receding-Horizon Next-Best-View Planning for Targeted Object Perception</h1>
  <p align="center">
    <strong>Ayşe Gül Yıldız</strong>
  </p>
</p>

<h2 align="center">
  M.Sc. thesis
</h2>

A next-best-view planner for a UR5e arm with a RealSense D455.
Includes three baselines (GradientNBV, PSO, random)
that share the same perception stack, workspace bounds and metrics.

## Installation

### Prerequisites

[Ubuntu 24.04](https://releases.ubuntu.com/24.04/)

[ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html)


### Clone the repository

```
git clone https://github.com/ays3gul/rh-nbv.git
```

### Fix the mesh paths

The Gazebo worlds point at the target meshes by absolute path, so run this
once after cloning:
```
cd rh-nbv
./setup_paths.sh
```

### ROS dependencies

```
sudo apt install ros-jazzy-ur ros-jazzy-ur-simulation-gz \
  ros-jazzy-ur-moveit-config ros-jazzy-realsense2-description \
  ros-jazzy-ros-gz ros-jazzy-moveit
```

### Robot packages

The robot description, MoveIt 2 config and the arm-control node are in
`ros2_ws/`. Copy them into a ROS 2 workspace and build:
```
mkdir -p ~/ros2_ws/src && cp -r rh-nbv/ros2_ws/* ~/ros2_ws/src/
cd ~/ros2_ws
colcon build
source install/setup.bash
```

### Python packages

```
cd rh-nbv
conda env create -f environment.yml
```

## Execute

Bring up the simulation environment with the robot (UR5e + RealSense D455):
```
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$HOME/ros2_ws/install/ur5e_d455_description/share
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
TARGET=bunny OCC=panels2 ros2 launch ur5e_d455_description move_group_gz_ur5e.launch.py
```

Start the receding-horizon planner in a new terminal:
```
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
cd rh-nbv
TARGET=bunny OCC=panels2 PLANNER=rh ./run_ros2_gz.sh
```

`PLANNER` selects the planner, `TARGET` the object and `OCC` the occlusion
scenario:
```
PLANNER=rh|gradient|pso|random
TARGET=bunny|mug|tomato
OCC=none|panels1..6|panels8
```

`panels1` to `panels6` add one panel wall at a time; `panels8` is the L-shape
scenario.
With `TARGET=tomato`,
`TOMATO_TARGET=blossom|fruit|all` selects which part of the plant is targeted.


## Citation

The GradientNBV baseline follow:
```bibtex
@inproceedings{burusa2024gradient,
  title={Gradient-based local next-best-view planning for improved perception of targeted plant nodes},
  author={Burusa, Akshay K and van Henten, Eldert J and Kootstra, Gert},
  booktitle={2024 IEEE International Conference on Robotics and Automation (ICRA)},
  pages={15854--15860},
  year={2024},
  organization={IEEE}
}
```

