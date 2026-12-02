import os
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

PX4_DIR = '/opt/PX4-Autopilot/build/px4_sitl_default'

# Tokachi Farm Base Station Shed Origin & Drone Home
TOKACHI_FARM_LAT = '43.114170'
TOKACHI_FARM_LON = '143.049339'
TOKACHI_FARM_ALT = '44.32'

NUM_DRONES = 4

def generate_launch_description():
    pkg_sar_sim = get_package_share_directory('sar_simulation')
    pkg_sar_bringup = get_package_share_directory('sar_bringup')
    sar_sim_lib_path = os.path.join(get_package_prefix('sar_simulation'), 'lib')

    # Resolve source paths whether inside sar_drone_container (/home/inigo/ros2_ws) or host (/home/inigo/SAR_SWARM)
    ws_root = '/home/inigo/ros2_ws' if os.path.exists('/home/inigo/ros2_ws/sar_simulation') else '/home/inigo/SAR_SWARM'
    src_models_path = os.path.join(ws_root, 'sar_simulation', 'models')
    src_worlds_path = os.path.join(ws_root, 'sar_simulation', 'worlds')
    world_file = os.path.join(src_worlds_path, 'farm_world.sdf')

    gz_models_path = os.path.join(pkg_sar_sim, 'models')
    gz_worlds_path = os.path.join(pkg_sar_sim, 'worlds')

    set_gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=f'{src_models_path}:{src_worlds_path}:{gz_models_path}:{gz_worlds_path}'
    )
    set_gz_plugin_path = AppendEnvironmentVariable(
        name='GZ_SIM_SYSTEM_PLUGIN_PATH',
        value=sar_sim_lib_path
    )

    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    # ROS 2 <-> Gazebo Bridge for 4x mitos_700_gimbal camera feeds and poses
    bridge_args = ['/world/default/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    bridge_remappings = [('/world/default/clock', '/clock')]

    for i in range(NUM_DRONES):
        gz_cam = f'/world/default/model/mitos_700_gimbal_{i}/link/camera_link/sensor/camera/image'
        ros_cam = f'/uav_{i+1}/camera/image_raw'
        gz_pose = f'/model/mitos_700_gimbal_{i}/pose'
        ros_pose = f'/uav_{i+1}/pose'

        bridge_args.append(f'{gz_cam}@sensor_msgs/msg/Image[gz.msgs.Image')
        bridge_args.append(f'{gz_pose}@geometry_msgs/msg/Pose@gz.msgs.Pose')

        bridge_remappings.append((gz_cam, ros_cam))
        bridge_remappings.append((gz_pose, ros_pose))

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=bridge_args,
        remappings=bridge_remappings,
        output='screen'
    )

    # Prepare isolated runtime directories for each PX4 SITL instance
    init_px4_dirs = ExecuteProcess(
        cmd=[
            'bash', '-c',
            'rm -rf /tmp/px4_instances && '
            'mkdir -p /tmp/px4_instances/instance_0 /tmp/px4_instances/instance_1 '
            '/tmp/px4_instances/instance_2 /tmp/px4_instances/instance_3'
        ],
        output='screen'
    )

    # MicroXRCEAgent for ROS 2 DDS bridging
    micro_xrce_agent = ExecuteProcess(
        cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
        output='screen'
    )

    # Spawn 4 PX4 SITL instances attached to mitos_700_gimbal_0..3
    # Each instance automatically streams MAVLink telemetry to MOIRAI GCS on UDP 14550 with MAV_SYS_ID = i + 1
    px4_actions = []
    for i in range(NUM_DRONES):
        inst_dir = f'/tmp/px4_instances/instance_{i}'
        proc = ExecuteProcess(
            cmd=[
                'bash', '-c',
                f'source {PX4_DIR}/rootfs/gz_env.sh && '
                f'{PX4_DIR}/bin/px4 -d {PX4_DIR}/etc -s etc/init.d-posix/rcS -i {i} -w {inst_dir}'
            ],
            cwd=inst_dir,
            additional_env={
                'PX4_GZ_MODEL_NAME':  f'mitos_700_gimbal_{i}',
                'PX4_SIM_MODEL':      'gz_x500_gimbal',
                'PX4_SIMULATOR':      'gz',
                'PX4_GZ_WORLD':       'default',
                'PX4_GZ_STANDALONE':  '1',
                'PX4_HOME_LAT':       TOKACHI_FARM_LAT,
                'PX4_HOME_LON':       TOKACHI_FARM_LON,
                'PX4_HOME_ALT':       TOKACHI_FARM_ALT,
                'px4_instance':       str(i),
            },
            output='screen'
        )
        # Stagger PX4 boots so each instance locks on without CPU contention
        px4_actions.append(TimerAction(period=3.0 + (i * 1.5), actions=[proc]))

    return LaunchDescription([
        set_gz_resource_path,
        set_gz_plugin_path,
        gz_sim,
        bridge,
        init_px4_dirs,
        TimerAction(period=4.0, actions=[micro_xrce_agent]),
        *px4_actions,
    ])
