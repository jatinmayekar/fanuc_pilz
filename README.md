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

## Setup

The Pilz industrial motion planner requires an apt package and two config files that aren't included in the stock `fanuc_driver`. Run the setup script to install them:

```bash
bash src/fanuc_pilz/scripts/setup.sh
```

This will:
- Install `ros-humble-pilz-industrial-motion-planner`
- Copy the required Pilz planner YAML configs into `fanuc_moveit_config/config/`

Then rebuild:

```bash
colcon build --packages-select fanuc_moveit_config fanuc_pilz
source install/setup.bash
```

> **Note:** Requires `fanuc_driver` v1.1.1 or later (the SRDFs must use `flange` as the tip link, not `tcp`).

## Usage

Mock mode (no real robot):

```bash
ros2 launch fanuc_pilz fanuc_pilz.launch.py robot_model:=crx5ia use_mock:=true
```

Real robot:

```bash
ros2 launch fanuc_pilz fanuc_pilz.launch.py robot_model:=crx5ia robot_ip:=<your_robot_ip>
```

