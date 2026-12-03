"""Start Gazebo and Nav2 with the Cartographer map and AMCL localization."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_share = Path(get_package_share_directory('so101_gazebo'))
    arm_share = Path(get_package_share_directory('so101_arm_control'))
    nav_share = Path(get_package_share_directory('so101_navigation'))
    params = str(nav_share / 'config' / 'nav2_params.yaml')
    map_file = LaunchConfiguration('map')
    default_bt = str(Path(get_package_share_directory('nav2_bt_navigator')) /
                     'behavior_trees' / 'navigate_to_pose_w_replanning_and_recovery.xml')
    common = [params, {'use_sim_time': True}]
    managed_nodes = [
        'map_server', 'amcl', 'planner_server', 'controller_server',
        'smoother_server', 'behavior_server', 'bt_navigator',
    ]
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('start_sim', default_value='true',
                              description='Start Gazebo and robot; false when another launch owns them'),
        DeclareLaunchArgument('arm_control', default_value='false',
                              description='Start Gazebo with SO101 arm trajectory controllers'),
        DeclareLaunchArgument('map', default_value=str(nav_share / 'maps' / 'unit_3_map.yaml'),
                              description='Saved occupancy-grid YAML from the mapping run'),
        DeclareLaunchArgument('bt_xml', default_value=default_bt,
                              description='NavigateToPose behavior tree XML'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_share / 'launch' / 'unit_2.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items(),
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('start_sim'), "' == 'true' and '",
                LaunchConfiguration('arm_control'), "' == 'false'",
            ])),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(arm_share / 'launch' / 'unit_4.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui')}.items(),
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('start_sim'), "' == 'true' and '",
                LaunchConfiguration('arm_control'), "' == 'true'",
            ])),
        ),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[params, {'use_sim_time': True, 'yaml_filename': map_file}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             output='screen', parameters=common),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=common),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=common),
        Node(package='nav2_smoother', executable='smoother_server', name='smoother_server',
             output='screen', parameters=common),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=common),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=common + [
                 {'default_nav_to_pose_bt_xml': LaunchConfiguration('bt_xml')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': managed_nodes}]),
    ])
