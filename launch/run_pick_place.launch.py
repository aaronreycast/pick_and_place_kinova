"""Run only the pick-and-place node (Gazebo + MoveIt must already be running).

Used by pick_place_demo.launch.py (run_demo:=true) and on its own for development:
    ros2 launch kinova_pick_place run_pick_place.launch.py
The node finds the object in the planning scene, so it can be re-run: each run moves the
cylinder to the other table target.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # Same MoveIt configuration as kinova_gen3_7dof_robotiq_2f_85_moveit_config/launch/sim.launch.py
    moveit_config = (
        MoveItConfigsBuilder('gen3', package_name='kinova_gen3_7dof_robotiq_2f_85_moveit_config')
        .robot_description(mappings={
            'robot_ip': 'xxx.yyy.zzz.www', 'use_fake_hardware': 'false',
            'gripper': 'robotiq_2f_85', 'dof': '7', 'sim_gazebo': 'true', 'vision': 'false'})
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'])
        .to_moveit_configs()
    )
    params = os.path.join(get_package_share_directory('kinova_pick_place'), 'config', 'pick_place.yaml')

    return LaunchDescription([
        Node(
            package='kinova_pick_place', executable='pick_place_node', name='pick_place_node',
            output='screen',
            parameters=[moveit_config.to_dict(), params, {'use_sim_time': True}],
        ),
    ])
