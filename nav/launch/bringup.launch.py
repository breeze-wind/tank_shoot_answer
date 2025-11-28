from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg = get_package_share_directory('tank_nav')

    params = os.path.join(pkg, 'config', 'tank_nav_params.yaml')

    return LaunchDescription([
        Node(
            package='nav2_map_server',
            executable='map_server',
            parameters=[params],
            output='screen'
        ),

        Node(
            package='nav2_controller',
            executable='controller_server',
            parameters=[params],
            output='screen'
        ),

        Node(
            package='nav2_planner',
            executable='planner_server',
            parameters=[params],
            output='screen'
        ),

        Node(
            package='nav2_behavior_tree',
            executable='bt_navigator',
            parameters=[params],
            output='screen'
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': [
                    'map_server',
                    'planner_server',
                    'controller_server',
                    'bt_navigator'
                ]
            }],
            output='screen'
        ),

        # RViz
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(pkg, 'config', 'tank_nav.rviz')],
            output='screen'
        ),
    ])