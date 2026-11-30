"""UAV navigation servers: map, perception, planner, controller, behavior, navigator + their
lifecycle manager.

use_composition:=true (default) loads the servers into one component container with
intra-process comms, so the map server's voxel_map snapshots reach the other servers without
being copied or serialized. use_composition:=false runs each server in its own process (they
then rebuild the map from the uav_nav_msgs/VoxelMapUpdate change stream), useful to debug or
restart one server alone.

perception:=true (default) runs the perception node: the map server maps its static_points
(the lidar scan without the moving objects) instead of the raw scan, and the moving objects go
to the planner, controller and behavior server. perception:=false maps the raw scan.

depth_camera:=true (default) adds the front depth camera's cloud (mapping.launch.py makes it
from the depth image): the perception removes the moving objects from it as well and passes it
on in static_points, so the map server maps both sensors (with perception:=false, the map
server takes it directly).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml

# (package, component plugin, executable, node name), in lifecycle start-up order.
SERVERS = [
    ('uav_map_server', 'uav_map_server::MapServer', 'map_server', 'map_server'),
    ('uav_perception', 'uav_perception::PerceptionNode', 'perception', 'perception'),
    ('uav_planner_server', 'uav_planner_server::PlannerServer', 'planner_server', 'planner_server'),
    ('uav_controller_server', 'uav_controller_server::ControllerServer', 'controller_server',
     'controller_server'),
    ('uav_behavior_server', 'uav_behavior_server::BehaviorServer', 'behavior_server',
     'behavior_server'),
    ('uav_navigator', 'uav_navigator::Navigator', 'navigator', 'navigator'),
]
# Servers that read the map: in separate processes they rebuild it from the change stream.
MAP_READERS = {'perception', 'planner_server', 'controller_server', 'behavior_server'}


def is_true(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def launch_servers(context, params, use_sim_time):
    """The servers (composed or not) and their lifecycle manager, for perception:=true|false."""
    perception = is_true(context, 'perception')
    servers = [s for s in SERVERS if perception or s[3] != 'perception']
    server_params = [params, {'use_sim_time': use_sim_time}]
    depth_cloud = LaunchConfiguration('depth_cloud_topic').perform(context)
    depth = is_true(context, 'depth_camera')

    def own_params(name):
        # topics.extra_clouds is not in nav.yaml: a node's own section there would beat these.
        if depth and name == 'perception':
            return [{'topics.extra_clouds': [depth_cloud]}]
        if depth and not perception and name == 'map_server':
            return [{'topics.extra_clouds': [depth_cloud]}]
        return []
    log_args = ['--ros-args', '--log-level', LaunchConfiguration('log_level')]

    def remappings(name):
        # The map server maps the perception's static scan instead of the raw one.
        if perception and name == 'map_server':
            return [('/lidar/points', '/static_points')]
        return []

    actions = []
    if is_true(context, 'use_composition'):
        actions.append(ComposableNodeContainer(
            name='nav_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            # One executor thread per server: a planner solve or a map insert never delays
            # the controller's setpoint stream.
            arguments=['--executor-type', 'single-threaded', '--isolated'] + log_args,
            output='screen',
            composable_node_descriptions=[
                ComposableNode(package=pkg, plugin=plugin, name=name,
                               parameters=server_params + own_params(name),
                               remappings=remappings(name),
                               extra_arguments=[{'use_intra_process_comms': True}])
                for pkg, plugin, _, name in servers
            ],
        ))
    else:
        # Separate processes: the map readers rebuild the map from the change stream
        # (voxel_map_updates) instead of receiving the whole map with every scan.
        actions += [
            Node(package=pkg, executable=exe, name=name, output='screen',
                 parameters=server_params + own_params(name) + (
                     [{'map_source': 'updates'}] if name in MAP_READERS else []),
                 remappings=remappings(name), arguments=log_args)
            for pkg, _, exe, name in servers
        ]
    actions.append(Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[params, {
            'use_sim_time': use_sim_time,
            'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool),
            'node_names': [name for _, _, _, name in servers],
        }],
    ))
    return actions


def generate_launch_description():
    share = get_package_share_directory('uav_nav_bringup')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    # auto_arm sits in the controller's own section of the params file, and a node's own
    # section beats any override passed as a dict or with -p (both land under /**): rewrite it
    # in the file instead, the way Nav2's bringup does.
    params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={'auto_arm': LaunchConfiguration('auto_arm')},
        convert_types=True)

    return LaunchDescription([
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'nav.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('auto_arm', default_value='false',
                              description='Let the controller switch PX4 to OFFBOARD and arm'),
        DeclareLaunchArgument('use_composition', default_value='true',
                              description='One container, zero-copy intra-process map'),
        DeclareLaunchArgument('perception', default_value='true',
                              description='Track moving objects; map only the static scan'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Configure and activate the servers at start-up'),
        DeclareLaunchArgument('mapping', default_value='true',
                              description='Also start drone_pose, the sensor frames and the '
                              'depth cloud (mapping.launch.py)'),
        DeclareLaunchArgument('gz_bridge', default_value='false',
                              description='Bridge the Gazebo lidar, depth camera and /clock (SITL)'),
        DeclareLaunchArgument('depth_camera', default_value='true',
                              description='Map and check the front depth camera cloud too'),
        DeclareLaunchArgument('depth_cloud_topic', default_value='/depth_camera/points'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Open RViz2 with the navigation view (config/nav.rviz)'),
        DeclareLaunchArgument('log_level', default_value='info'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mapping.launch.py')),
            condition=IfCondition(LaunchConfiguration('mapping')),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'),
                              'gz_bridge': LaunchConfiguration('gz_bridge'),
                              'depth_camera': LaunchConfiguration('depth_camera'),
                              'depth_cloud_topic': LaunchConfiguration('depth_cloud_topic')}.items(),
        ),

        OpaqueFunction(function=launch_servers, args=[params, use_sim_time]),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(share, 'config', 'nav.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
