import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

PX4_DIR = '/opt/PX4-Autopilot/build/px4_sitl_default'

# Hokkaido Pelagic Sector Origin (matches maritime_world.sdf <spherical_coordinates>)
HOKKAIDO_HOME_LAT = '42.300000'
HOKKAIDO_HOME_LON = '141.500000'
HOKKAIDO_HOME_ALT = '2.50'

def generate_launch_description():
    pkg_sar_sim = get_package_share_directory('sar_simulation')
    pkg_sar_bringup = get_package_share_directory('sar_bringup')

    # Resolve source paths whether inside sar_drone_container (/home/inigo/ros2_ws) or host (/home/inigo/SAR_SWARM)
    ws_root = '/home/inigo/ros2_ws' if os.path.exists('/home/inigo/ros2_ws/sar_simulation') else '/home/inigo/SAR_SWARM'
    src_models_path = os.path.join(ws_root, 'sar_simulation', 'models')
    src_worlds_path = os.path.join(ws_root, 'sar_simulation', 'worlds')
    world_file = os.path.join(src_worlds_path, 'maritime_world.sdf')

    gz_models_path = os.path.join(pkg_sar_sim, 'models')
    gz_worlds_path = os.path.join(pkg_sar_sim, 'worlds')

    set_gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=f'{src_models_path}:{src_worlds_path}:{gz_models_path}:{gz_worlds_path}'
    )

    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    # ROS 2 <-> Gazebo Sensor Bridge for Holybro x500
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/world/default/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/world/default/model/x500/model/oakd_forward/link/camera_link/sensor/IMX214/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/world/default/model/x500/model/oakd_down/link/camera_link/sensor/IMX214/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/world/default/model/x500/model/oakd_forward/link/camera_link/sensor/StereoOV7251_Forward/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/world/default/model/x500/model/oakd_down/link/camera_link/sensor/StereoOV7251_Down/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/x500/lidar@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/x500/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/x500/altitude@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/model/x500/pose@geometry_msgs/msg/Pose@gz.msgs.Pose',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],
        remappings=[
            ('/world/default/model/x500/model/oakd_forward/link/camera_link/sensor/IMX214/image', '/camera_forward/image_raw'),
            ('/world/default/model/x500/model/oakd_down/link/camera_link/sensor/IMX214/image', '/camera_down/image_raw'),
            ('/world/default/model/x500/model/oakd_forward/link/camera_link/sensor/StereoOV7251_Forward/depth_image', '/camera_forward/depth/image_raw'),
            ('/world/default/model/x500/model/oakd_down/link/camera_link/sensor/StereoOV7251_Down/depth_image', '/camera_down/depth/image_raw'),
            ('/world/default/clock', '/clock'),
        ],
        output='screen'
    )

    clean_px4_params = ExecuteProcess(
        cmd=['bash', '-c', 'rm -f /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/parameters.bson /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/parameters_backup.bson'],
        output='screen'
    )

    # PX4 SITL — attaches to x500 on Mother Vessel Helipad at Hokkaido coordinates
    # Automatically streams MAVLink to MOIRAI GCS on UDP 14550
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
            'PX4_GZ_WORLD':       'default',
            'PX4_GZ_STANDALONE':  '1',
            'PX4_HOME_LAT':       HOKKAIDO_HOME_LAT,
            'PX4_HOME_LON':       HOKKAIDO_HOME_LON,
            'PX4_HOME_ALT':       HOKKAIDO_HOME_ALT,
        },
        output='screen'
    )

    micro_xrce_agent = ExecuteProcess(
        cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
        output='screen'
    )

    vessel_systems = ExecuteProcess(
        cmd=['python3', os.path.join(ws_root, 'sar_bringup', 'scripts', 'vessel_systems_node.py')],
        output='screen'
    )

    return LaunchDescription([
        clean_px4_params,
        set_gz_resource_path,
        gz_sim,
        bridge,
        vessel_systems,
        TimerAction(period=8.0, actions=[px4_sitl]),
        TimerAction(period=12.0, actions=[micro_xrce_agent]),
    ])
