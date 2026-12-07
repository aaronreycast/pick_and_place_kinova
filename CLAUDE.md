# CLAUDE.md — ME 650 HW9: Kinova Gen3 Pick-and-Place (ROS 2 Jazzy · Gazebo Harmonic · MoveIt 2)

Context handoff from a claude.ai planning session (Dec 6, 2026). Read this file fully before acting.

## 1. Who / what / deadline
- **Student:** Aaron Reyes, MEng Robotics, Stevens Institute of Technology. Prefers concise, professional, technically precise language. Linux user: `aaronreycast`.
- **Course:** ME 650 Robot Manipulators (Prof. L. Wang). **HW9, Question 1** (the only question).
- **Task:** Read ROS/Gazebo/MoveIt tutorials, then build a **pick-and-place demo**: robot arm picks an object and places it on a table. Free choice of arm, gripper, object. Suggested dev environment shown side by side: **terminal + Gazebo window + RViz MoveIt window** (the professor's reference figure uses a Kinova Gen3 + Robotiq-style gripper, cylinder on a wooden table).
- **Deliverables:**
  1. Documentation of the development process (submitted on Canvas).
  2. Demo for the instructor. Aaron's plan: **record a video**, push all code to GitHub, and arrange with Prof. Wang on Thursday how to share/show it. He will be asked to explain his development environment.
- **Deadline:** Thu **Dec 10, 2026, 6:30 pm** (Canvas). Same day as his group-project presentation.
- **Time budget: ~4 working hours total from the start of the VS Code session.** Favor the lowest-risk path at every decision.

## 2. Machine / environment (lab laptop)
- Ubuntu 24.04.5 LTS, **ROS 2 Jazzy**, **Gazebo Harmonic (gz sim 8.15.0)**, NVIDIA T1200 Laptop GPU (driver 595.99.02), sudo available.
- apt: `ros-jazzy-desktop`, `ros-jazzy-moveit`, `ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control` 1.2.20, `ros-jazzy-ros2-control` 4.48.1, `ros-jazzy-ros2-controllers` 4.42.1, `ros-jazzy-rmw-cyclonedds-cpp`, `gh` (installed; auth status not yet confirmed).
- `~/.bashrc` contains: `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` and `source ~/hw9_ws/install/setup.bash`.

## 3. Workspace `~/hw9_ws` (built, working)
- `src/` contains ONLY: `ros2_kortex` (branch **jazzy**, source-only for Jazzy), `ros2_robotiq_gripper`, `picknik_controllers`, `serial`.
- Kinova's `.repos` files also pulled source copies of control_msgs, ros2_control, ros2_control_cmake, generate_parameter_library, control_toolbox, ros2_controllers, gz_ros2_control, ros_gz. These conflicted with the apt binaries and broke the build → moved to `~/hw9_ws_unused/`. **Do not bring them back.**
- Build: `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 3` → 14 packages, 0 failed (stderr warnings from kortex_api/kortex_driver/picknik controllers are harmless).

## 4. How to launch (verified; original Kinova two-terminal setup — superseded by §5 one-command demo)
```bash
# Terminal 1 — Gazebo + ros2_control (gripper arg is REQUIRED; default is "")
ros2 launch kortex_bringup kortex_sim_control.launch.py gripper:=robotiq_2f_85 use_sim_time:=true launch_rviz:=false
# Terminal 2 — MoveIt move_group + RViz
ros2 launch kinova_gen3_7dof_robotiq_2f_85_moveit_config sim.launch.py use_sim_time:=true
```
Facts from `kortex_sim_control.launch.py` (jazzy):
- `sim_gazebo` defaults to `true`. World is hard-coded `empty.sdf` (gz world name `empty`), physics engine **gz-physics-bullet-featherstone-plugin**, args `-r -v 3`.
- Robot spawned via `ros_gz_sim create` as model `gen3` at **x=0, y=0, z=0.3** (base fixed to world, 0.3 m above ground). MoveIt assumes this pose; never move the robot in the Gazebo GUI.
- Controllers: `joint_state_broadcaster` (active), `joint_trajectory_controller` (active, arm), `robotiq_gripper_controller` (`parallel_gripper_action_controller/GripperActionController`, active, joint `robotiq_85_left_knuckle_joint`), `joint_group_velocity_controller` + `twist_controller` (inactive by design).
- Gripper action: `/robotiq_gripper_controller/gripper_cmd`, type **`control_msgs/action/ParallelGripperCommand`** (NOT GripperCommand — that type never matches; see dev_log #10). Position 0.0 = open, ~0.8 = closed.
  ```bash
  ros2 action send_goal /robotiq_gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {name: [robotiq_85_left_knuckle_joint], position: [0.7], effort: [50.0]}}"
  ```
- Kinova README warns: **Robotiq mimic joints do not work in Gazebo yet** → physics grasp may be unreliable (see fallback, §7).
- Bridges already created by the launch: `/clock`, wrist camera topics.
- RViz opens with planning group `gripper`; switch to the arm group (check SRDF: likely `manipulator`) to get the IK marker.
- Harmless warnings: RViz `SEVERE WARNING ... namespace collision ... InteractiveMarkerDisplay`; controller_manager `ResourceManager has already loaded a urdf ... Ignoring`.

## 5. Status (updated 2026-12-07 ~14:50, session 1 used ≈3 h 10 min of the 4 h budget)

### Done and verified
- Repo `~/Workspaces/pick_and_place_kinova` = ament_cmake package `kinova_pick_place`, symlinked as `~/hw9_ws/src/pick_and_place_kinova`. GitHub: `git@github.com:aaronreycast/pick_and_place_kinova.git` (private, SSH). **Aaron commits and pushes himself**; the agent only gives him the commands and messages.
- **Every terminal:** `source ~/Workspaces/pick_and_place_kinova/setup_env.sh` (CycloneDDS on localhost, dev_log #9). Use Tilix, not the VS Code terminal (a Python venv auto-activates there, dev_log #6). NVIDIA packages are on `apt-mark hold` until after grading (dev_log #8).
- **One-command demo:** `ros2 launch kinova_pick_place pick_place_demo.launch.py [run_demo:=true]`. It starts Gazebo with `worlds/pick_place.sdf` (pedestal, table top z=0.30, red cylinder `pick_cylinder` r=0.025 h=0.10 at (0.5,0), green place marker at (0.5,0.25)), the robot from `urdf/gen3_pick_place.urdf.xacro` (stock Kinova xacro + gz DetachableJoint `bracelet_link`↔`pick_cylinder`, topics `/pick_place/attach|detach|attach_state`), the controllers, the bridges, its own move_group (INFO logs in `~/.ros/log/move_group_*.log`, `allowed_start_tolerance` 0.02) + RViz, and `scripts/add_planning_scene.py` (table + cylinder from `config/scene.yaml`).
- **Task node:** `ros2 launch kinova_pick_place run_pick_place.launch.py` (params in `config/pick_place.yaml`, yaml is symlinked, so no rebuild needed for param changes). It runs 10 stages: Home+open → pre-grasp (seeded IK → Pilz PTP, OMPL fallback) → Cartesian approach → attach (gz + MoveIt) + close → Cartesian lift → **horizontal Cartesian transfer** → Cartesian place → open + detach → Cartesian retreat → Home. It reads the object pose from the planning scene, so re-runs alternate between the two targets. **Last run: all 10 stages complete, no retries.**
- Coordinates: MoveIt `world` = robot base; **z_gazebo = z_moveit + 0.30**. Flange (`end_effector_link`) → gripper palm ≈ 0.09 m, → pad centre ≈ 0.12 m. `grasp_ee_z: 0.20`.
- Gripper action type is **`control_msgs/action/ParallelGripperCommand`** (dev_log #10).

### OPEN PROBLEM (start here)
The gripper does not visibly close on the can. With the DetachableJoint holding it, the can looks like it **floats between the open fingers**. History: closing into the can (0.35 / 0.25) made the one moving finger push the can, which rotates inside the compliant fixed joint and tips over (dev_log #14, #16). `gripper_close: 0.12` avoids contact but looks unconvincing (dev_log #17).
Facts: the gz server log says gz_ros_control *does* register the 5 mimic joints (`Joint 'robotiq_85_right_knuckle_joint' is mimicking ... multiplier -1`). The SDF contains `<mimic>` tags, and both bullet-featherstone and dartsim implement `SetMimicConstraintFeature`. Yet in Gazebo the fingers did not close symmetrically (screenshot 02).
Candidate fixes, in order (timebox ≈30 min total, then accept and move on):
1. **Isolate the gripper:** launch the demo, then `ros2 action send_goal /robotiq_gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand "{command: {name: [robotiq_85_left_knuckle_joint], position: [0.6], effort: [50.0]}}"`, zoom on the fingers in Gazebo, and check `gz topic -e -t /world/pick_place/model/gen3/joint_state` (if published) or `ros2 topic echo /joint_states` for the right knuckle. Determine whether the right finger moves at all and whether it is slow or weak.
2. **Try DART:** `ros2 launch kinova_pick_place pick_place_demo.launch.py physics_engine:=gz-physics-dartsim-plugin` (the arg already exists). Re-test gripper symmetry and DetachableJoint.
3. **Static-finger grasp (no physics change):** offset the grasp pose ~15–17 mm toward the non-moving finger so the can rests against it, then close the moving finger to contact with low effort (~10–20). The can is then pinched between both pads, so the forces balance and it should not tip. Needs a small `grasp_offset` param along the gripper closing axis (ee x-axis; `grasp_yaw` = π/2 → world y) in `pick_place_node.cpp`.
4. If nothing works: keep `gripper_close: 0.12` and document it honestly as a simulation workaround (DetachableJoint, the Robotiq mimic-joint limitation in Gazebo).

### Remaining deliverables (after the gripper decision)
- [ ] Commit + push (Aaron) after each milestone.
- [ ] Record the final video: Tilix (launch log with stage banners) + Gazebo + RViz side by side. `ros2 launch kinova_pick_place pick_place_demo.launch.py run_demo:=true` (GNOME Ctrl+Shift+Alt+R or OBS). Keep the video out of git (docs/videos is ignored); link it from the README.
- [ ] Screenshots of pre-grasp, grasp, carry, place (`docs/screenshots/10_...`); 01–09 already exist.
- [ ] `docs/development_process.md` → PDF for Canvas (structure in §8), with the dev_log table as the problems section.
- [ ] README final (status, demo link), demo prep (1-minute environment/architecture explanation + likely Q&A).

## 6. Repo plan — `~/Workspaces/pick_and_place_kinova` (GitHub: `pick_and_place_kinova`, part of Aaron's personal portfolio)
- Make the repo itself an **ament_cmake ROS 2 package** named `kinova_pick_place`, symlinked into the workspace:
  `ln -s ~/Workspaces/pick_and_place_kinova ~/hw9_ws/src/pick_and_place_kinova`
- Suggested layout:
  ```
  CLAUDE.md  README.md  package.xml  CMakeLists.txt  dependencies.repos  .gitignore
  launch/pick_place_demo.launch.py   # includes both kortex launches + spawns world + runs node
  worlds/ or models/                 # table.sdf, pedestal.sdf, cylinder.sdf
  src/pick_place_node.cpp            # MoveGroupInterface (C++, lowest risk on Jazzy)
  config/                            # poses / params yaml
  docs/dev_log.md  docs/environment.txt  docs/development_process.md  docs/screenshots/  docs/videos/ (or link)
  ```
- `dependencies.repos`: `cd ~/hw9_ws/src && vcs export --exact ros2_kortex ros2_robotiq_gripper picknik_controllers serial`.
- `docs/environment.txt`: OS, ROS distro, RMW, `gz sim --versions`, key dpkg versions, ros2_kortex commit, GPU.
- Commit after every verified milestone with clear messages; push with `gh repo create pick_and_place_kinova --private --source=. --push` (Aaron decides public/private; public is fine for portfolio after grading).

## 7. Technical plan
**Scene** (spawn after Gazebo is up, with `ros2 run ros_gz_sim create -file <sdf> -name <name> -x -y -z`, from the demo launch):
- Pedestal 0.3 m tall under the robot base (cosmetic; base is at z=0.3).
- Table with top surface at ~0.30 m, centered ~0.55 m in front of the robot (+x).
- Object: cylinder r≈0.02 m, h≈0.08 m, mass ≈0.05–0.1 kg, friction mu/mu2 ≈ 1.0–2.0, at ~(0.5, 0.0) on the table; place target at ~(0.5, 0.25).
- Add the same table (and object) as **collision objects in the MoveIt planning scene** (PlanningSceneInterface) so plans avoid them.

**Pick-and-place node** (C++, `moveit::planning_interface::MoveGroupInterface`, `use_sim_time:=true`):
1. Home/ready pose → open gripper.
2. Pre-grasp: ~0.10 m above object, top-down orientation (gripper pointing down).
3. Approach: Cartesian path straight down to grasp height (`computeCartesianPath`).
4. Grasp: close gripper (GripperCommand action, position ~0.6–0.8, effort ~50–100); `attachObject` in MoveIt with gripper touch links.
5. Lift: Cartesian up ~0.10 m.
6. Move: to pre-place above target.
7. Place: Cartesian down, open gripper, `detachObject`.
8. Retreat: Cartesian up, return home.
Use velocity/acceleration scaling ~0.2–0.3; log each stage (for the video and the document).
Check end-effector link / TCP and arm group names in the moveit_config SRDF before coding.

**Grasp settings that usually fail:** finger/object friction too low, object too heavy, max_effort too low, commanding fully closed (0.8) vs. stopping on contact, fast motions jerking the object, MoveIt collision between fingers and object (fix with attachObject touch links / allowed collisions), mimic joint (one finger only) under bullet-featherstone.

**Decision point (≈ hour 2.25 of the 4-hour budget):** if the friction grasp is not reliable, switch to:
- **Fallback 1 — `gz::sim::systems::DetachableJoint`:** attach object to a gripper link on "grasp", detach on "release" via gz topics (bridge `std_msgs/msg/Empty` ↔ `gz.msgs.Empty` with ros_gz_bridge). Requires the plugin in a model SDF/URDF `<gazebo>` block (robot description via a custom xacro wrapper or a copied launch), or an equivalent approach. Document it honestly as a sim workaround for the mimic-joint limitation.
- **Fallback 2:** MoveIt with mock hardware + attached collision object in RViz only (last resort).

## 8. Documentation habit
- `docs/dev_log.md`: one line per problem — **symptom → cause → fix**. Entries already earned:
  - Build failed (ackermann_steering_controller, joint_trajectory_controller). Cause: Kinova jazzy .repos pull source copies of ros2_control/ros2_controllers/gz_ros2_control/ros_gz that conflict with apt binaries. Fix: removed them, kept ros2_kortex, ros2_robotiq_gripper, picknik_controllers, serial; rebuilt against apt.
  - Terminal startup printed `not found: .../ackermann_steering_controller/.../local_setup.bash`. Cause: ~/.bashrc sourced the broken install. Fix: rebuild.
  - `ros2 pkg prefix` accepts one package only (used a loop).
  - Gripper missing in Gazebo; robotiq_gripper_controller "Failed to activate". Cause: kortex_sim_control.launch.py defaults `gripper:=""` (MoveIt/RViz model includes the gripper, Gazebo model did not). Fix: `gripper:=robotiq_2f_85`.
  - RViz opened with group `gripper` (no IK marker) → switched to arm group.
- Capture: screenshots per milestone (`docs/screenshots/NN_name.png`), one screen recording of the full demo (GNOME: Ctrl+Shift+Alt+R, or OBS) with terminal + Gazebo + RViz visible.
- Final `docs/development_process.md` (→ PDF for Canvas): objective; environment & versions; architecture (nodes, topics, MoveIt planning pipeline, ros2_control/Gazebo controllers); step-by-step development; pick-and-place sequence; problems & fixes; results (screenshots, video link); how to reproduce. Concise, professional.
- Demo prep: one-minute explanation of environment/architecture + likely questions with short answers.

## 9. Working rules for the agent
- Launch files are long-running: ask Aaron to run them in his terminals (or run in background and read logs). Verify each step with a concrete check before moving on, and tell him what he should see.
- Do not modify `ros2_kortex` sources; put all custom work in this repo.
- Commit + push at each verified milestone.
