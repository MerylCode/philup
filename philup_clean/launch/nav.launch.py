from launch import LaunchDescription
from launch_ros.actions import Node
import os

MAP_YAML = os.path.expanduser('~/ros2_ws/src/philup_clean/map/map.yaml')
AMCL_PARAMS = os.path.expanduser('~/ros2_ws/src/philup_clean/config/amcl_params.yaml')
NAV2_PARAMS = os.path.expanduser('~/ros2_ws/src/philup_clean/config/nav2_params.yaml')

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            parameters=[{'yaml_filename': MAP_YAML, 'use_sim_time': False}],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            parameters=[AMCL_PARAMS],
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            parameters=[NAV2_PARAMS],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            parameters=[NAV2_PARAMS],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            parameters=[NAV2_PARAMS],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            parameters=[NAV2_PARAMS],
        ),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            parameters=[NAV2_PARAMS],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_nav',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': [
                    'map_server',
                    'amcl',
                    'controller_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator',
                    'waypoint_follower',
                ],
            }],
        ),
    ])
