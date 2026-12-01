"""What the map server needs: the tf chain to the sensors and their point clouds.

- map -> base_link comes from the drone_pose package (PX4 odometry), in the same NWU
  convention as the controller server's default `frame_convention`.
- base_link -> lidar_link, depth_camera_link, depth_camera_optical_frame come from
  robot_state_publisher with sim/models/x500_lidar_3d/x500_lidar_3d.urdf.xacro, kept in the
  model folder next to model.sdf (the folder run_px4_sitl.sh links into PX4's SITL models).
- The front depth camera's image becomes a point cloud (depth_image_proc PointCloudXyzNode):
  depth_image + its camera_info -> depth_cloud_topic, in depth_camera_optical_frame. The map
  server and the perception take it next to the lidar cloud (their topics.extra_clouds).

In simulation, `gz_bridge:=true` also bridges the Gazebo lidar cloud, the depth image and its
camera_info and /clock into ROS (needs use_sim_time:=true, since they are stamped with
simulation time). On a real drone, point depth_image and depth_camera_info at the camera
driver's topics (a RealSense: /camera/depth/image_rect_raw, /camera/depth/camera_info) and
set the camera_* mount arguments.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    sim = {'use_sim_time': use_sim_time}
    cloud_topic = LaunchConfiguration('cloud_topic')
    base_frame = LaunchConfiguration('base_frame')
    lidar_frame = LaunchConfiguration('lidar_frame')
    depth_image = LaunchConfiguration('depth_image')
    depth_info = LaunchConfiguration('depth_camera_info')
    depth_cloud = LaunchConfiguration('depth_cloud_topic')

    robot_description = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([FindPackageShare('uav_nav_bringup'), 'sim', 'models',
                                        'x500_lidar_3d', 'x500_lidar_3d.urdf.xacro']),
        ' base_frame:=', base_frame, ' lidar_frame:=', lidar_frame,
        ' lidar_z:=', LaunchConfiguration('lidar_z'),
        ' camera_x:=', LaunchConfiguration('camera_x'),
        ' camera_z:=', LaunchConfiguration('camera_z'),
        ' camera_pitch:=', LaunchConfiguration('camera_pitch'),
    ]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cloud_topic', default_value='/lidar/points'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('lidar_frame', default_value='lidar_link',
                              description='frame_id of the lidar point cloud'),
        # The sensor mounts: must match sim/models/x500_lidar_3d/model.sdf in simulation.
        DeclareLaunchArgument('lidar_z', default_value='0.30',
                              description='Lidar height above base_link [m]'),
        DeclareLaunchArgument('camera_x', default_value='0.12',
                              description='Depth camera ahead of base_link [m]'),
        DeclareLaunchArgument('camera_z', default_value='0.05',
                              description='Depth camera above base_link [m]'),
        DeclareLaunchArgument('camera_pitch', default_value='0.349',
                              description='Depth camera pitched down by [rad]'),
        DeclareLaunchArgument('depth_camera', default_value='true',
                              description='Turn the depth image into a point cloud'),
        DeclareLaunchArgument('depth_image', default_value='/depth_camera/image',
                              description='Depth image (32FC1 m or 16UC1 mm)'),
        DeclareLaunchArgument('depth_camera_info', default_value='/depth_camera/camera_info'),
        DeclareLaunchArgument('depth_cloud_topic', default_value='/depth_camera/points'),
        DeclareLaunchArgument('drone_pose', default_value='true',
                              description='Start drone_pose (map -> base_link tf from PX4)'),
        DeclareLaunchArgument('gz_bridge', default_value='false',
                              description='Bridge the Gazebo lidar, depth camera and /clock'),

        Node(
            # Not ros_gz_bridge's parameter_bridge: it aborts at shutdown in about half the
            # runs (it publishes after ROS has shut down). Same argument syntax.
            package='uav_nav_bringup',
            executable='gz_sensor_bridge',
            name='gz_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('gz_bridge')),
            arguments=[
                '/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                '/depth_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/depth_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            ],
            remappings=[('/lidar/points', cloud_topic),
                        ('/depth_camera/image', depth_image),
                        ('/depth_camera/camera_info', depth_info)],
            parameters=[sim],
        ),

        Node(
            package='drone_pose',
            executable='DronePoseExecutable',
            name='drone_pose',
            output='screen',
            condition=IfCondition(LaunchConfiguration('drone_pose')),
            parameters=[{'base_frame': 'map',
                         'child_frame': base_frame,
                         'pub.pose': True, 'pub.path': True, 'pub.vel': False}, sim],
        ),

        # base_link -> lidar_link, depth_camera_link, depth_camera_optical_frame
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='sensor_frames',
            parameters=[{'robot_description': robot_description}, sim],
        ),

        # depth image -> point cloud, in the depth image's frame
        ComposableNodeContainer(
            name='depth_cloud_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            condition=IfCondition(LaunchConfiguration('depth_camera')),
            composable_node_descriptions=[
                ComposableNode(
                    package='depth_image_proc',
                    plugin='depth_image_proc::PointCloudXyzNode',
                    name='depth_cloud',
                    remappings=[('image_rect', depth_image),
                                ('camera_info', depth_info),
                                ('points', depth_cloud)],
                    parameters=[sim],
                ),
            ],
            output='screen',
        ),
    ])
