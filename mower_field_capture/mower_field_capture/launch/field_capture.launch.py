from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration('config')
    enable_planner = LaunchConfiguration('enable_planner')
    rviz = LaunchConfiguration('rviz')
    planner_executable = LaunchConfiguration('planner_executable')
    route_component = LaunchConfiguration('route_component')
    default_config = PathJoinSubstitution([FindPackageShare('mower_field_capture'),
                                           'config', 'capture.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Operator capture settings YAML'),
        DeclareLaunchArgument('enable_planner', default_value='false',
                              description='Start the dedicated coverage planner and gateway'),
        DeclareLaunchArgument('ui', default_value='true', description='Open the integrated operator UI'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Open a second capture-only RViz; normally use the simulation RViz'),
        DeclareLaunchArgument('planner_executable', default_value='original_coverage_planner',
                              description='Migrated ROS1 backend (coverage_planner retains experimental backend)'),
        DeclareLaunchArgument('route_component', default_value='work',
                              description='Safe default: only S-shaped work rows inside the central lawn'),
        Node(package='mower_field_capture', executable='field_boundary',
             name='mower_field_capture', output='screen',
             parameters=[{'use_sim_time': True}, config]),
        Node(package='mower_field_capture', executable='operator_ui',
             name='mower_operator_ui', output='screen', parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('ui'))),
        Node(package='mower_field_capture', executable='planner_gateway',
             name='field_planner_gateway', output='screen',
             parameters=[{'use_sim_time': True},
                         PathJoinSubstitution([FindPackageShare('mower_field_capture'),
                                               'config', 'planner_gateway.yaml'])],
             condition=IfCondition(enable_planner)),
        Node(package='mower_path_export', executable='route_exporter',
             name='mower_path_exporter', output='screen',
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(enable_planner)),
        Node(package='farmland_path_core', executable=planner_executable,
             name='field_coverage_planner', output='screen',
             parameters=[{'use_sim_time': True, 'route_component': route_component,
                          'config_file': PathJoinSubstitution([FindPackageShare('mower_field_capture'),
                                                               'config', 'coverage_plan_demo.yaml'])}],
             condition=IfCondition(enable_planner),
             remappings=[('/planning/coverage_config', '/field_capture/planning/coverage_config'),
                         ('/planning/coverage_candidates', '/field_capture/planning/coverage_candidates'),
                         ('/planning/coverage_report', '/field_capture/planning/coverage_report'),
                         ('/planning/coverage/select', '/field_capture/planning/coverage/select'),
                         ('/planning/coverage/replan', '/field_capture/planning/coverage/replan')]),
        Node(package='rviz2', executable='rviz2', name='field_capture_rviz',
             arguments=['-d', PathJoinSubstitution([FindPackageShare('mower_field_capture'),
                                                    'rviz', 'field_capture.rviz'])],
             parameters=[{'use_sim_time': True}], output='screen',
             condition=IfCondition(rviz)),
    ])
