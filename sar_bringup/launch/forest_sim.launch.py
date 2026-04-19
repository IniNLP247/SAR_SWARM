import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node

#PX4_DIR = '/home/spencer/Documents/SAR_SWARM/PX4-Autopilot/build/px4_sitl_default'


def generate_launch_description():
    # Locate the Package
    pkg_sar_sim = get_package_share_directory('sar_simulation')

    # Define the Path to the World File
    world_file = os.path.join(pkg_sar_sim, 'worlds', 'forest_world.sdf')

    # Define the Path to the Models
    gz_models_path = os.path.join(pkg_sar_sim, 'models')
    gz_worlds_path = os.path.join(pkg_sar_sim, 'worlds')

    # Inject the Path into Gazebo's Environment
    set_gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[gz_models_path, ':', gz_worlds_path]
    )

    # Find the Gazebo Launch file
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    # Bridge only the topics not handled by PX4
    # (imu, navsat, odometry, cmd_vel, enable are now owned by PX4)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock@gz.msgs.Clock',
            '/world/forest/model/x500/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image@gz.msgs.Image',
            '/world/forest/model/x500/link/camera_link/sensor/camera/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo',
            '/x500/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/x500/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/x500/altitude@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/model/x500/pose@geometry_msgs/msg/Pose@gz.msgs.Pose',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],
        output='screen'
    )

    static_tf_map_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        output='screen'
    )

    static_tf_base_lidar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '0.1', '--y', '0', '--z', '-0.06',
            '--roll', '0', '--pitch', '0.4', '--yaw', '0',
            '--frame-id', 'x500/base_link',
            '--child-frame-id', 'x500/lidar_link',
        ],
        output='screen'
    )

    static_tf_base_altimeter = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '0', '--y', '0', '--z', '-0.05',
            '--roll', '0', '--pitch', '1.5707', '--yaw', '0',
            '--frame-id', 'x500/base_link',
            '--child-frame-id', 'x500/altimeter_link/rangefinder',
        ],
        output='screen'
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_sar_sim, 'config', 'drone_debug.rviz')],
        output='screen'
    )

    # MicroXRCE-DDS Agent — bridges PX4 uXRCE-DDS to ROS2
    # Starts immediately; waits passively until PX4 connects
    micro_xrce_agent = ExecuteProcess(
        cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
        output='screen'
    )

    # GCS heartbeat — satisfies PX4's "No connection to GCS" preflight check
    # PX4's MAVLink GCS link listens on UDP 18570
    gcs_heartbeat = ExecuteProcess(
        cmd=['python3', os.path.join(
            get_package_share_directory('sar_bringup'), 'scripts', 'gcs_heartbeat.py')],
        output='screen'
    )

    # PX4 SITL — attaches to the already-spawned x500 model in Gazebo
    # (PX4_GZ_MODEL_NAME prevents PX4 from spawning a second drone)
    # Delayed 60 s to allow the large forest world to fully load
    px4_sitl = ExecuteProcess(
        cmd=[
            'bash', '-c',
            f'source {PX4_DIR}/rootfs/gz_env.sh && '
            f'{PX4_DIR}/bin/px4 {PX4_DIR}/etc -s etc/init.d-posix/rcS'
        ],
        cwd=f'{PX4_DIR}/rootfs',
        additional_env={
            'PX4_GZ_MODEL_NAME':  'x500',
            'PX4_SIM_MODEL':      'gz_x500_mono_cam_down',
            'PX4_SIMULATOR':      'gz',
            'PX4_GZ_WORLD':       'forest',
            'PX4_GZ_STANDALONE':  '1',
        },
        output='screen'
    )

    return LaunchDescription([
        set_gz_resource_path,
        gz_sim,
        bridge,
        static_tf_map_odom,
        static_tf_base_lidar,
        static_tf_base_altimeter,
        rviz,
        micro_xrce_agent,
        gcs_heartbeat,
        TimerAction(period=60.0, actions=[px4_sitl]),
    ])
