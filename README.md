# Kinova Gen3 Pick-and-Place - ROS 2 Jazzy · Gazebo Harmonic · MoveIt 2

A Kinova Gen3 7-DoF arm with a Robotiq 2F-85 gripper picks a box off a table and places it upright on a target, in Gazebo with MoveIt 2. The object is held by friction between the gripper pads only, with no simulated attachment. Built for ME 650 Robot Manipulators (Stevens Institute of Technology), HW9.

## Demo

https://github.com/user-attachments/assets/2e0ac24a-84f8-4a14-9ad8-568f2482eb3f

44 s, terminal + Gazebo + RViz. Download: [docs/videos/Kinova_pick_and_place_demo.mp4](docs/videos/Kinova_pick_and_place_demo.mp4)

| Pre-grasp | Grasp | Carry | Place |
|---|---|---|---|
| ![](docs/screenshots/10_pre_grasp.png) | ![](docs/screenshots/11_grasp.png) | ![](docs/screenshots/12_carry.png) | ![](docs/screenshots/13_place.png) |

## Stack
| Component | Version |
|---|---|
| OS | Ubuntu 24.04.5 LTS |
| ROS 2 | Jazzy (RMW: CycloneDDS, localhost only) |
| Simulator | Gazebo Harmonic (gz sim 8.15.0), bullet-featherstone physics |
| Motion planning | MoveIt 2 (2.12.4), `MoveGroupInterface` (C++), Pilz PTP + OMPL, Cartesian paths |
| Control | ros2_control + gz_ros2_control (`joint_trajectory_controller`, `parallel_gripper_action_controller`) |
| Robot | Kinova `ros2_kortex` (jazzy branch), Robotiq 2F-85 |

Full version list: [docs/environment.txt](docs/environment.txt).

## Setup
```bash
mkdir -p ~/hw9_ws/src && cd ~/hw9_ws/src
git clone https://github.com/aaronreycast/pick_and_place_kinova.git
vcs import < pick_and_place_kinova/dependencies.repos
cd ~/hw9_ws && rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```
Use only the four repos in `dependencies.repos`. Kinova's upstream `.repos` also pulls source copies of ros2_control, ros2_controllers, gz_ros2_control and ros_gz, which conflict with the apt binaries on Jazzy.

## Run
In every terminal, first source `setup_env.sh` from the repository (ROS, the workspace, and CycloneDDS restricted to localhost):
```bash
source ~/hw9_ws/src/pick_and_place_kinova/setup_env.sh
```
```bash
# Terminal 1: Gazebo world, controllers, MoveIt move_group + RViz, planning scene
ros2 launch kinova_pick_place pick_place_demo.launch.py
# Terminal 2: pick-and-place task (re-run it to move the box back to the other target)
ros2 launch kinova_pick_place run_pick_place.launch.py
```
`pick_place_demo.launch.py run_demo:=true` starts the task automatically once everything is up.

Before relaunching after a Ctrl+C, make sure no Gazebo server survived (otherwise a second robot spawns into the old world):
```bash
pgrep -af "gz sim" || echo clean     # if not clean: pkill -9 -f "gz sim"
```

## How it works
The task node (`src/pick_place_node.cpp`) runs 10 stages, each logged as a banner in the terminal:

1. Home + open gripper
2. Pre-grasp, top-down above the object (IK seeded from the current state, Pilz PTP)
3. Cartesian approach, straight down
4. Grasp: close the gripper past contact, so the pads stall on the box and keep squeezing; attach the object in MoveIt
5. Cartesian lift
6. Cartesian horizontal transfer to the target
7. Cartesian place
8. Release: open the gripper; detach the object in MoveIt
9. Cartesian retreat
10. Return home

Parameters are in `config/pick_place.yaml`. The scene (table, object) is mirrored into the MoveIt planning scene by `scripts/add_planning_scene.py`, which reads the object's actual pose from Gazebo.

Two simulation details:
- **Continuous joints.** `joint_3` sits at ±π in every top-down pose. MoveIt wraps angles to [−π, π] but the Gazebo controller does not, so the node unwinds every trajectory against the measured joint values. Without this, the forearm spins a full turn (dev_log #27).
- **Contact margin.** Bullet makes the gripper meshes touch about 1 cm early, so the box is drawn 64 mm wide along the closing axis while it collides as 50 mm. The pads then appear to touch it (dev_log #24, #28).

The Gazebo DetachableJoint attachment is kept as an optional fallback: `pick_place_demo.launch.py gazebo_attach:=true` plus `gazebo_attach: true` and `gripper_close: 0.30` in `config/pick_place.yaml`.

## Repository layout
```
launch/   pick_place_demo.launch.py (one-command bringup), run_pick_place.launch.py (task node only)
worlds/   pick_place.sdf: pedestal, table, box (model name pick_cylinder), place marker
urdf/     gen3_pick_place.urdf.xacro: stock Kinova description + optional Gazebo DetachableJoint
config/   pick_place.yaml (task), scene.yaml (MoveIt scene), cyclonedds_localhost.xml
scripts/  add_planning_scene.py: table + object as MoveIt collision objects
src/      pick_place_node.cpp: MoveGroupInterface task node
docs/     development process report, development log, environment, screenshots, demo video
```

## Documentation
- [Development process report](docs/development_process.docx) (HW9 submission)
- [Development log](docs/dev_log.md): 28 problems as symptom → cause → fix
- [Environment](docs/environment.txt): versions and commits
