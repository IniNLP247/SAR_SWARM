import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    detection = ExecuteProcess(
        cmd=[
            "python3",
            "/home/inigo/ros2_ws/sar_perception/sar_perception/detection.py",
        ],
        output="screen",
        additional_env={
            # Ensure Roboflow key is available even when launching via ros2 launch.
            "ROBOFLOW_API_KEY": os.environ.get("ROBOFLOW_API_KEY", "gs0RDAcdOh4HO23i6jhw"),
        },
    )

    image_view = Node(
        package="rqt_image_view",
        executable="rqt_image_view",
        name="rqt_image_view",
        output="screen",
        arguments=["/person_detection/annotated"],
    )

    return LaunchDescription([detection, image_view])

#ros2 launch sar_bringup detection_view.launch.py

