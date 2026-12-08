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
- Kinova README warns: **Robotiq mimic joints do not work in Gazebo yet**. Disproved for this setup (dev_log #18): both fingers close; the final demo uses a friction grasp.
- Bridges already created by the launch: `/clock`, wrist camera topics.
- RViz opens with planning group `gripper`; switch to the arm group (check SRDF: likely `manipulator`) to get the IK marker.
- Harmless warnings: RViz `SEVERE WARNING ... namespace collision ... InteractiveMarkerDisplay`; controller_manager `ResourceManager has already loaded a urdf ... Ignoring`.

## 5. Status: COMPLETE (updated 2026-12-07 ~21:00)

All deliverables done and pushed (public repo `github.com/aaronreycast/pick_and_place_kinova`):
- **Demo works with a physical friction grasp** (no Gazebo attach): Gen3 + 2F-85 picks a 50 × 50 × 70 mm box (Gazebo model name still `pick_cylinder`) at (0.50, 0.00), places it upright at (0.50, 0.25). 5/5 runs (4 automated + recorded) completed all 10 stages, no retries, ≤ 9 mm placement error, ≤ 9° tilt, ~50 s per cycle.
- **Video:** `docs/videos/Kinova_pick_and_place_demo.mp4` (tracked via a `.gitignore` exception) and embedded in the README through a GitHub user-attachments URL (`README#demo`).
- **Report:** `docs/development_process.docx` (HW4-report style cover, A4). Aaron converted it to PDF himself and submits the PDF on Canvas; the PDF is kept out of the repo. Generator script was a scratchpad file (not in the repo); edit the .docx directly if changes are needed.
- **Demo prep** (one-minute explanation + Q&A): `~/OneDrive/MEng in Robotics 2025_2026/2026-02 Fall Semester/ME 650 - Robot Manipulators/Homeworks/HW05_hw09_chosen_one/demo_prep_explanation_and_QA.md`.
- **Screenshots** 01–13 in `docs/screenshots/` (10–13 = pre-grasp, grasp, carry, place, cropped from the final video).
- **dev_log** #1–#28 (symptom → cause → fix).

### How to run (final)
Every terminal (Tilix, not VS Code): `source ~/Workspaces/pick_and_place_kinova/setup_env.sh`.
1. `pgrep -af "gz sim" || echo clean` (orphaned servers survive Ctrl+C; kill with `pkill -9 -f "gz sim"`, dev_log #24).
2. T1: `ros2 launch kinova_pick_place pick_place_demo.launch.py` → wait for `offset 0.0 mm`.
3. T2: `ros2 launch kinova_pick_place run_pick_place.launch.py` (re-run moves the box back). `Gripper result timeout (continuing)` at stage 4 is expected (fingers stall on the box).

### Key technical facts (final design)
- **joint_3 wrap-around (dev_log #27, the main bug):** continuous joints sit at ±π; MoveIt wraps to [−π, π], the Gazebo JTC does not → full forearm spin. `pick_place_node` `unwind()`s every trajectory against raw `/joint_states` and `setWrappedStartState()` clamps small overshoots past ±π for the planners.
- **Grasp (dev_log #18, #20, #22, #28):** both Robotiq fingers do close in Gazebo (mimic joints work; #11 was wrong). `gripper_close: 0.42` (contact ≈ 0.356), effort 50, controller keeps squeezing on stall. `grasp_ee_z: 0.20` (inner knuckles hit the object top if lower). Box instead of cylinder (cylinder pivoted about the pad axis).
- **Bullet contact margin (#23, #24, #26):** mesh contacts ≈1 cm early → box visual 64 mm along the closing axis (y), collision 50 mm. DART was tried and rejected (arm did not follow trajectories).
- **DetachableJoint fallback (#25):** plugin off by default; enable with `gazebo_attach:=true` on the demo launch + `gazebo_attach: true`, `gripper_close: 0.30` in `config/pick_place.yaml`.
- Coordinates: MoveIt `world` = robot base; z_gazebo = z_moveit + 0.30. Flange → palm ≈ 0.09 m.
- Build (C++ changes only; yaml/world/launch/urdf/scripts are symlinked): `cd ~/hw9_ws && export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v venv | paste -sd:) && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select kinova_pick_place --cmake-args -DCMAKE_BUILD_TYPE=Release`

### Remaining
- Live demo with Prof. Wang (Thu Dec 10). NVIDIA packages stay on `apt-mark hold` until after grading (dev_log #8).

## 6. Repo plan (done) — `~/Workspaces/pick_and_place_kinova` (GitHub: `pick_and_place_kinova`, part of Aaron's personal portfolio)
- Make the repo itself an **ament_cmake ROS 2 package** named `kinova_pick_place`, symlinked into the workspace:
  `ln -s ~/Workspaces/pick_and_place_kinova ~/hw9_ws/src/pick_and_place_kinova`
- Suggested layout:
  ```
  CLAUDE.md  README.md  package.xml  CMakeLists.txt  dependencies.repos  .gitignore
  launch/pick_place_demo.launch.py   # includes both kortex launches + spawns world + runs node
  worlds/ or models/                 # table.sdf, pedestal.sdf, cylinder.sdf
  src/pick_place_node.cpp            # MoveGroupInterface (C++, lowest risk on Jazzy)
  config/                            # poses / params yaml
  docs/dev_log.md  docs/environment.txt  docs/development_process.docx  docs/screenshots/  docs/videos/
  ```
- `dependencies.repos`: `cd ~/hw9_ws/src && vcs export --exact ros2_kortex ros2_robotiq_gripper picknik_controllers serial`.
- `docs/environment.txt`: OS, ROS distro, RMW, `gz sim --versions`, key dpkg versions, ros2_kortex commit, GPU.
- Commit after every verified milestone with clear messages (Aaron commits and pushes himself). The repo is public since 2026-12-07.

## 7. Technical plan (original plan from Dec 6, kept for history; final design in §5)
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
- Final `docs/development_process.docx` (→ PDF for Canvas, done): objective; environment & versions; architecture (nodes, topics, MoveIt planning pipeline, ros2_control/Gazebo controllers); step-by-step development; pick-and-place sequence; problems & fixes; results (screenshots, video link); how to reproduce. Concise, professional.
- Demo prep: one-minute explanation of environment/architecture + likely questions with short answers.

## 9. Working rules for the agent
- Launch files are long-running: ask Aaron to run them in his terminals (or run in background and read logs). Verify each step with a concrete check before moving on, and tell him what he should see.
- Do not modify `ros2_kortex` sources; put all custom work in this repo.
- Commit + push at each verified milestone.
