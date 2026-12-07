# Kinova Gen3 Pick-and-Place — ROS 2 Jazzy · Gazebo Harmonic · MoveIt 2

Pick-and-place demo: a Kinova Gen3 7-DoF arm with a Robotiq 2F-85 gripper picks a cylinder off a table and places it at a second location. Built for ME 650 Robot Manipulators (Stevens Institute of Technology), HW9.

> Status: work in progress. Full pick-and-place sequence runs end to end in Gazebo + MoveIt; the visual grasp (gripper closing on the object) is still being improved (see docs/dev_log.md #17).

## Stack
| Component | Version |
|---|---|
| OS | Ubuntu 24.04.5 LTS |
| ROS 2 | Jazzy (RMW: CycloneDDS) |
| Simulator | Gazebo Harmonic (gz sim 8.15.0), bullet-featherstone physics |
| Motion planning | MoveIt 2 (2.12.4), `MoveGroupInterface` (C++) |
| Control | ros2_control + gz_ros2_control (`joint_trajectory_controller`, `GripperActionController`) |
| Robot | Kinova `ros2_kortex` (jazzy branch), Robotiq 2F-85 |

Full version list: [docs/environment.txt](docs/environment.txt).

## Setup
```bash
mkdir -p ~/hw9_ws/src && cd ~/hw9_ws/src
git clone https://github.com/aaronreycast/pick_and_place_kinova.git
vcs import < pick_and_place_kinova/dependencies.repos
cd ~/hw9_ws && rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```
Note: use only the four repos in `dependencies.repos`. Kinova's upstream `.repos` also pulls source copies of ros2_control / ros2_controllers / gz_ros2_control / ros_gz, which conflict with the apt binaries on Jazzy.

## Run
In every terminal, first run `source ~/Workspaces/pick_and_place_kinova/setup_env.sh`. It keeps CycloneDDS on localhost.
```bash
# Terminal 1 — Gazebo + ros2_control
ros2 launch kortex_bringup kortex_sim_control.launch.py gripper:=robotiq_2f_85 use_sim_time:=true launch_rviz:=false
# Terminal 2 — MoveIt move_group + RViz
ros2 launch kinova_gen3_7dof_robotiq_2f_85_moveit_config sim.launch.py use_sim_time:=true
```
Single-command launch (Gazebo world + controllers + MoveIt/RViz + planning scene):
```bash
source ~/Workspaces/pick_and_place_kinova/setup_env.sh
ros2 launch kinova_pick_place pick_place_demo.launch.py                 # scene only
ros2 launch kinova_pick_place pick_place_demo.launch.py run_demo:=true  # scene + pick-and-place
# re-run the task (moves the cylinder to the other target each time):
ros2 launch kinova_pick_place run_pick_place.launch.py
```

## Repository layout
```
launch/   pick_place_demo.launch.py (one-command bringup), run_pick_place.launch.py (task node only)
worlds/   pick_place.sdf: Gazebo world with pedestal, table, cylinder, place marker
urdf/     gen3_pick_place.urdf.xacro: stock Kinova description + Gazebo DetachableJoint
config/   scene.yaml (MoveIt scene), pick_place.yaml (task parameters), cyclonedds_localhost.xml
scripts/  add_planning_scene.py: table + object as MoveIt collision objects
src/      pick_place_node.cpp (MoveGroupInterface)
docs/     development log, environment, process document, screenshots
```

## Demo
Video: _TBD_

## Documentation
- [Development log](docs/dev_log.md): problems as symptom → cause → fix
- Development process: _TBD_
