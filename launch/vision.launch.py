from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="vision_node_cpp",
            executable="vision_node_cpp",
            name="vision_node_cpp",
            output="screen",
            parameters=[{
                "use_sim_time": True,      # 必须：相机时间戳来自仿真时钟
                "mode": 0,                 # 0=不控制 1=只瞄 2=瞄+开火
                "distance": 1.95,          # 台面中心到靶面
                "publish_debug_image": True,
            }],
        )
    ])
