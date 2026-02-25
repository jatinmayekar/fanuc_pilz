# fanuc_pilz

Simple MoveIt + Pilz motion demo for FANUC CRX robots. Uses the Pilz industrial motion planner to move between two defined poses with PTP (point-to-point) and LIN (linear) moves.

## Prerequisites

- ROS 2 Humble
- MoveIt 2
- FANUC ROS 2 Driver packages (`fanuc_hardware_interface`, `fanuc_moveit_config`, etc.)
  - Follow the [FANUC ROS 2 Driver Quick Start](https://fanuc-corporation.github.io/fanuc_driver_doc/main/docs/quick_start/quick_start.html) to set up your workspace

## Install

Clone this repo into your workspace `src/` directory (the same workspace where the FANUC driver packages are built):

```bash
cd ~/your_workspace/src
git clone <this-repo-url> fanuc_pilz
```

Build:

```bash
cd ~/your_workspace
colcon build --packages-select fanuc_pilz
source install/setup.bash
```

## Usage

Mock mode (no real robot):

```bash
ros2 launch fanuc_pilz fanuc_pilz.launch.py robot_model:=crx5ia use_mock:=true
```

Real robot:

```bash
ros2 launch fanuc_pilz fanuc_pilz.launch.py robot_model:=crx5ia robot_ip:=<your_robot_ip>
```

