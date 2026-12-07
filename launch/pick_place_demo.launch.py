"""Pick-and-place demo: Gazebo + ros2_control + MoveIt + scene, in one launch.

Replaces the two-terminal setup (kortex_sim_control.launch.py + MoveIt sim.launch.py).
Based on kortex_bringup/launch/kortex_sim_control.launch.py (jazzy), with:
  * our world (worlds/pick_place.sdf: pedestal, table, cylinder) instead of empty.sdf
  * our robot description wrapper (urdf/gen3_pick_place.urdf.xacro) = stock Kinova
    description + Gazebo DetachableJoint system
  * only the controllers the demo needs
  * gz <-> ROS bridges for /clock and the attach/detach topics
  * MoveIt (move_group + RViz) started once the controllers are up
  * table/object added to the MoveIt planning scene

Order of events:
  gz sim + RSP + bridge -> spawn robot -> controller spawners (JSB -> arm, gripper)
  -> MoveIt sim.launch.py -> add_planning_scene.py
  and: spawn robot finished -> (3 s) detach once, so the object starts free.
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = get_package_share_directory('kinova_pick_place')
    world_file = os.path.join(pkg_share, 'worlds', 'pick_place.sdf')
    scene_params = os.path.join(pkg_share, 'config', 'scene.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    physics_engine = LaunchConfiguration('physics_engine')

    declared_args = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'physics_engine', default_value='gz-physics-bullet-featherstone-plugin',
            description='gz physics plugin (bullet-featherstone as in Kinova launch; '
                        'alternative: gz-physics-dartsim-plugin)'),
    ]

    # ---------------- Robot description (Gazebo side) ----------------
    controllers_yaml = PathJoinSubstitution(
        [FindPackageShare('kortex_description'), 'arms', 'gen3', '7dof', 'config', 'ros2_controllers.yaml'])
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([FindPackageShare('kinova_pick_place'), 'urdf', 'gen3_pick_place.urdf.xacro']),
        ' robot_ip:=xxx.yyy.zzz.www',
        ' name:=gen3 arm:=gen3 dof:=7 vision:=false prefix:=""',
        ' sim_gazebo:=true gripper:=robotiq_2f_85',
        ' simulation_controllers:=', controllers_yaml,
    ])
    robot_description = {'robot_description': ParameterValue(robot_description_content, value_type=str)}

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='both',
        parameters=[robot_description, {'use_sim_time': use_sim_time}],
    )

    # ---------------- Gazebo ----------------
    # Robotiq meshes are resolved through GZ_SIM_RESOURCE_PATH (same as Kinova launch)
    gz_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(get_package_prefix('robotiq_description'), 'share'))

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare('ros_gz_sim'), '/launch/gz_sim.launch.py']),
        launch_arguments={'gz_args': [' -r -v 3 ', world_file, ' --physics-engine ', physics_engine]}.items(),
    )

    spawn_robot = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'gen3', '-allow_renaming', 'true',
                   '-x', '0.0', '-y', '0.0', '-z', '0.3', '-R', '0.0', '-P', '0.0', '-Y', '0.0'],
    )

    # gz <-> ROS bridges:  ']' = ROS -> gz,  '[' = gz -> ROS
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/pick_place/attach@std_msgs/msg/Empty]gz.msgs.Empty',
            '/pick_place/detach@std_msgs/msg/Empty]gz.msgs.Empty',
            '/pick_place/attach_state@std_msgs/msg/String[gz.msgs.StringMsg',
        ],
    )

    # DetachableJoint may attach as soon as robot and object both exist:
    # release the object once at startup so it rests freely on the table.
    initial_detach = RegisterEventHandler(OnProcessExit(
        target_action=spawn_robot,
        on_exit=[TimerAction(period=3.0, actions=[ExecuteProcess(
            cmd=['gz', 'topic', '-t', '/pick_place/detach', '-m', 'gz.msgs.Empty', '-p', ' '],
            output='screen')])],
    ))

    # ---------------- Controllers ----------------
    def spawner(name):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, '--controller-manager', '/controller_manager'], output='screen')

    jsb_spawner = spawner('joint_state_broadcaster')
    arm_spawner = spawner('joint_trajectory_controller')
    gripper_spawner = spawner('robotiq_gripper_controller')

    start_controllers_after_jsb = RegisterEventHandler(OnProcessExit(
        target_action=jsb_spawner, on_exit=[arm_spawner, gripper_spawner]))

    # ---------------- MoveIt + planning scene ----------------
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([FindPackageShare('kinova_gen3_7dof_robotiq_2f_85_moveit_config'),
                                       '/launch/sim.launch.py']),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )
    add_scene = Node(
        package='kinova_pick_place', executable='add_planning_scene.py', output='screen',
        parameters=[scene_params, {'use_sim_time': use_sim_time}],
    )
    start_moveit_after_gripper = RegisterEventHandler(OnProcessExit(
        target_action=gripper_spawner, on_exit=[moveit, add_scene]))

    return LaunchDescription(declared_args + [
        gz_resource_path,
        gz_sim,
        robot_state_publisher,
        bridge,
        spawn_robot,
        initial_detach,
        jsb_spawner,
        start_controllers_after_jsb,
        start_moveit_after_gripper,
    ])
