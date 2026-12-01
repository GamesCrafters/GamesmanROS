"""
GamesmanROS launch file.

Bringup order:
  1. joint_state_bridge  — runs on Pi; bridges MyCobot degrees → /joint_states
  2. MoveIt 2            — ros2_control + move_group + RViz via
                           `ros2 launch mycobot_280_moveit_config demo.launch.py` (not here);
                           arm_controller's own MoveItPy params are loaded below
  3. arm_controller      — MoveIt 2 motion action server
  4. gripper_controller  — gripper action server
  5. vision_node         — AR tag TF2 listener (optional, set vision:=true)
     mycobot_topics + joint_trajectory — only with hardware:=true (real arm)
  6. robot_control       — Type class executor, depends on arm + gripper
  7. game_manager        — UWAPI game loop. NOT started here by default: it
                           prompts on stdin, which `ros2 launch` does not
                           attach. Run it in its own terminal once the arm is
                           ready:  ros2 run gamesmanros game_manager

Usage:
  ros2 launch gamesmanros gamesmanros.launch.py
  ros2 launch gamesmanros gamesmanros.launch.py vision:=true
  ros2 launch gamesmanros gamesmanros.launch.py game_id:=dao
  ros2 launch gamesmanros gamesmanros.launch.py hardware:=true port:=/dev/ttyAMA0 baud:=1000000
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, LifecycleNode
from launch_ros.parameter_descriptions import ParameterValue

from gamesmanros.calibration import BOARD_WIDTH_MM, ORIGIN_X_MM, ORIGIN_Y_MM


def _moveit_parameters():
    """MoveIt parameters for arm_controller's MoveItPy instance.

    Loaded from mycobot_280_moveit_config's demo.launch.py so that move_group and
    arm_controller are always configured identically (both pipelines: ompl + pilz).
    """
    path = os.path.join(get_package_share_directory('mycobot_280_moveit_config'),
                        'launch', 'demo.launch.py')
    spec = importlib.util.spec_from_file_location('mycobot_280_demo_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.moveit_parameters()


def generate_launch_description():
    vision_arg = DeclareLaunchArgument(
        'vision', default_value='false',
        description='Enable vision node (requires AR tag detection backend)')

    game_id_arg = DeclareLaunchArgument(
        'game_id', default_value='',
        description='Pre-select game ID (leave empty for interactive selection)')

    variant_id_arg = DeclareLaunchArgument(
        'variant_id', default_value='regular',
        description='Board variant; vision_node fetches cell layout for (game_id, variant_id)')

    game_manager_arg = DeclareLaunchArgument(
        'game_manager', default_value='false',
        description='Start game_manager from this launch (it has no terminal '
                    'for its prompts here; normally run it with `ros2 run`)')

    # Board placement in the arm's base frame (see calibration.py):
    #   x = u*width - origin_x,  y = (1-v)*height + origin_y
    board_mm_arg = DeclareLaunchArgument(
        'board_mm', default_value=str(BOARD_WIDTH_MM),
        description='Side of the square the whole UWAPI board image is fitted '
                    'into. Dodgem is 4 cells wide including its exit bars: '
                    '150 = 37.5 mm cells, 200 = 50 mm cells (the ROS 1 layout)')
    origin_x_arg = DeclareLaunchArgument(
        'origin_x_mm', default_value=str(ORIGIN_X_MM),
        description='Board left edge is this far in -x from the base centre')
    origin_y_arg = DeclareLaunchArgument(
        'origin_y_mm', default_value=str(ORIGIN_Y_MM),
        description='Board near edge is this far in +y from the base centre')

    eef_orientation_arg = DeclareLaunchArgument(
        'eef_orientation', default_value='full',
        description="arm_controller gripper pose: 'full' (rotated+tilted) or 'down' (straight down)")

    hardware_arg = DeclareLaunchArgument(
        'hardware', default_value='false',
        description='Real arm: also start mycobot_topics and joint_trajectory')
    port_arg = DeclareLaunchArgument(
        'port', default_value='/dev/ttyUSB0',
        description='Arm serial port (Pi-mounted arm: /dev/ttyAMA0)')
    baud_arg = DeclareLaunchArgument(
        'baud', default_value='115200',
        description='Arm baud rate (Pi-mounted arm: 1000000)')

    vision_enabled = LaunchConfiguration('vision')
    hardware       = LaunchConfiguration('hardware')
    eef_orientation = LaunchConfiguration('eef_orientation')
    game_id        = LaunchConfiguration('game_id')
    variant_id     = LaunchConfiguration('variant_id')

    joint_state_bridge = Node(
        package='gamesmanros',
        executable='joint_state_bridge',
        name='joint_state_bridge',
        output='screen',
    )

    arm_controller = Node(
        package='gamesmanros',
        executable='arm_controller',
        name='arm_controller',
        output='screen',
        parameters=_moveit_parameters() + [{'game_id': game_id,
                                            'eef_orientation': eef_orientation}],
    )

    mycobot_topics = Node(
        package='gamesmanros',
        executable='mycobot_topics',
        name='mycobot_topics',
        output='screen',
        condition=IfCondition(hardware),
        parameters=[{'port': LaunchConfiguration('port'),
                     'baud': ParameterValue(LaunchConfiguration('baud'), value_type=int)}],
    )

    joint_trajectory = Node(
        package='gamesmanros',
        executable='joint_trajectory',
        name='joint_trajectory',
        output='screen',
        condition=IfCondition(hardware),
    )

    gripper_controller = Node(
        package='gamesmanros',
        executable='gripper_controller',
        name='gripper_controller',
        output='screen',
    )

    vision_node = Node(
        package='gamesmanros',
        executable='vision_node',
        name='vision_node',
        output='screen',
        condition=IfCondition(vision_enabled),
        parameters=[{
            'camera_index': 0,
            # Cell layout is fetched from UWAPI for this (game, variant), so
            # irregular and non-grid boards need no extra configuration.
            'game':         game_id,
            'variant':      variant_id,
            'snap_radius':  0.12,
            'debug_view':   False,
            # Marker IDs: 0-39 pieces, 46-49 board corners (see vision_node).
            # TODO(calibrate): read the real IDs off the physical pieces and
            # list them here. Reprint the four corner markers as 46-49.
            'corner_ids':   [46, 47, 48, 49],
            'p1_tag_ids':   [],
            'p2_tag_ids':   [],
        }],
    )

    robot_control = Node(
        package='gamesmanros',
        executable='robot_control',
        name='robot_control',
        output='screen',
        parameters=[{
            'board_width_mm': ParameterValue(LaunchConfiguration('board_mm'), value_type=float),
            'board_height_mm': ParameterValue(LaunchConfiguration('board_mm'), value_type=float),
            'origin_x_mm': ParameterValue(LaunchConfiguration('origin_x_mm'), value_type=float),
            'origin_y_mm': ParameterValue(LaunchConfiguration('origin_y_mm'), value_type=float),
        }],
    )

    game_manager = LifecycleNode(
        package='gamesmanros',
        executable='game_manager',
        name='game_manager',
        namespace='',
        output='screen',
        condition=IfCondition(LaunchConfiguration('game_manager')),
    )

    return LaunchDescription([
        vision_arg,
        game_id_arg,
        variant_id_arg,
        hardware_arg,
        port_arg,
        baud_arg,
        eef_orientation_arg,
        game_manager_arg,
        board_mm_arg,
        origin_x_arg,
        origin_y_arg,
        joint_state_bridge,
        mycobot_topics,
        joint_trajectory,
        arm_controller,
        gripper_controller,
        vision_node,
        robot_control,
        game_manager,
    ])
