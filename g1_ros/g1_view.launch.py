"""一条命令启动：G1 状态转换节点 + robot_state_publisher + RViz。

用法（先 source ~/unitree_ros2/setup_local.sh）:
    ros2 launch ~/g1_ros/g1_view.launch.py
"""
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.expanduser("~/unitree_ros/robots/g1_description/g1_29dof_rviz.urdf")
RVIZ_CFG = os.path.join(HERE, "g1.rviz")   # 第一次在 RViz 里设置好后保存到这里，以后自动加载


def generate_launch_description():
    with open(URDF) as f:
        robot_description = f.read()

    rviz_args = ["-d", RVIZ_CFG] if os.path.exists(RVIZ_CFG) else []

    return LaunchDescription([
        # 读 URDF + /joint_states，算出每个连杆的位置，发布到 TF
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}], output="screen"),
        # 我们自己写的节点
        ExecuteProcess(cmd=["python3", os.path.join(HERE, "g1_state_bridge.py")], output="screen"),
        # 可视化
        Node(package="rviz2", executable="rviz2", arguments=rviz_args, output="screen"),
    ])
