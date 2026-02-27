import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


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

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/x500/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/x500/enable@std_msgs/msg/Bool@gz.msgs.Boolean',
            '/clock@rosgraph_msgs/msg/Clock@gz.msgs.Clock',
            '/world/forest/model/x500/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image@gz.msgs.Image',
            '/world/forest/model/x500/link/camera_link/sensor/camera/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo',
        ],
        output='screen'
    )
    
    return LaunchDescription([
        set_gz_resource_path,
        gz_sim,
        bridge,
    ])
