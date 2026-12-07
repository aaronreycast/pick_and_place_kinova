# Development log

Format: **symptom → cause → fix**.

| # | Symptom | Cause | Fix |
|---|---|---|---|
| 1 | `colcon build` failed in `ackermann_steering_controller` and `joint_trajectory_controller`. | Kinova's jazzy `.repos` files pull source copies of control_msgs, ros2_control, ros2_controllers, gz_ros2_control, ros_gz, etc., which conflict with the apt binaries. | Moved those repos out of the workspace (`~/hw9_ws_unused/`). Kept only `ros2_kortex`, `ros2_robotiq_gripper`, `picknik_controllers`, `serial`. Rebuilt against apt: 14 packages, 0 failed. |
| 2 | Each new terminal printed `not found: .../ackermann_steering_controller/.../local_setup.bash`. | `~/.bashrc` sources `~/hw9_ws/install/setup.bash`, which still listed packages from the broken build. | Clean rebuild of the workspace. |
| 3 | `ros2 pkg prefix` with several package names failed. | The command accepts only one package. | Called it once per package in a shell loop. |
| 4 | Gripper missing in Gazebo. `robotiq_gripper_controller` reported "Failed to activate". | `kortex_sim_control.launch.py` defaults to `gripper:=""`. The MoveIt/RViz model includes the gripper but the Gazebo model did not. | Launch with `gripper:=robotiq_2f_85`. |
| 5 | RViz MotionPlanning opened with planning group `gripper`, so there was no IK marker for the arm. | Default group in the MoveIt config's RViz layout. | Switched the planning group to `manipulator` (SRDF chain `base_link` → `end_effector_link`). |
| 6 | `colcon build` of `kinova_pick_place` failed: `ModuleNotFoundError: No module named 'catkin_pkg'` in `package_xml_2_cmake.py`. | A Python venv was active in the VS Code terminal (`~/.venvs/reinforcement-learning-python`), so CMake used the venv's `python3`, which does not have the ROS Python packages. | `deactivate`, removed `build/kinova_pick_place` (its CMake cache had stored the venv interpreter), rebuilt with the system Python. |
| 7 | First commit contained a symlink `pick_and_place_kinova` inside the repo, pointing at the repo itself. | The `ln -s ~/Workspaces/pick_and_place_kinova ~/hw9_ws/src/pick_and_place_kinova` command was run a second time. Because the destination already existed as a symlink to a directory, `ln` created the new link *inside* that directory, i.e. inside the repo. | `git rm` the stray link. Use `ln -sfn` (or check with `ls -l` first) so re-running is safe. |
