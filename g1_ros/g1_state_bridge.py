#!/usr/bin/env python3
"""把宇树 G1 的 /lowstate（unitree_hg/LowState）转换成 ROS 标准消息，用于 RViz 显示。

输入:  /lowstate          unitree_hg/msg/LowState   （仿真器或真机发布，约 900Hz）
输出:  /joint_states      sensor_msgs/JointState    （29 个关节角度/速度/力矩，降频到 50Hz）
       TF world -> pelvis                           （只有朝向，来自 IMU；位置固定）
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from unitree_hg.msg import LowState

# 宇树 SDK 的电机顺序（= URDF g1_29dof 的关节顺序 = 训练时的关节顺序）
JOINT_NAMES = [
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
]


class G1StateBridge(Node):
    def __init__(self):
        super().__init__("g1_state_bridge")
        # 参数：发布频率、骨盆的固定高度（LowState 里没有位置信息，只能给个常数）
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("base_height", 0.78)
        rate_hz = float(self.get_parameter("rate_hz").value)
        self.base_height = float(self.get_parameter("base_height").value)

        self.latest = None   # 最近收到的一条 LowState
        self.n_recv = 0      # 统计接收频率用

        # BEST_EFFORT：不要求重传，只要最新的数据。它能和任何发布者匹配，适合高频传感器数据
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LowState, "lowstate", self.on_lowstate, qos)

        self.js_pub = self.create_publisher(JointState, "joint_states", 10)
        self.tf_pub = TransformBroadcaster(self)

        self.create_timer(1.0 / rate_hz, self.on_timer)   # 每 20ms 发布一次
        self.create_timer(5.0, self.on_stats)             # 每 5 秒打印一次接收频率
        self.get_logger().info(f"等待 /lowstate ...（发布频率 {rate_hz} Hz）")

    def on_lowstate(self, msg: LowState):
        # 回调里只保存数据，不做处理：900Hz 的数据全部处理一遍没有必要
        self.latest = msg
        self.n_recv += 1

    def on_timer(self):
        if self.latest is None:
            return
        msg = self.latest
        now = self.get_clock().now().to_msg()

        # ① 29 个电机 -> JointState
        js = JointState()
        js.header.stamp = now
        js.name = JOINT_NAMES
        js.position = [float(msg.motor_state[i].q) for i in range(29)]
        js.velocity = [float(msg.motor_state[i].dq) for i in range(29)]
        js.effort = [float(msg.motor_state[i].tau_est) for i in range(29)]
        self.js_pub.publish(js)

        # ② IMU 朝向 -> TF world -> pelvis
        # 宇树的四元数顺序是 [w, x, y, z]，ROS 的是 x, y, z, w，要调换顺序
        w, x, y, z = msg.imu_state.quaternion
        tf = TransformStamped()
        tf.header.stamp = now
        tf.header.frame_id = "world"
        tf.child_frame_id = "pelvis"
        tf.transform.translation.z = self.base_height
        tf.transform.rotation.x = float(x)
        tf.transform.rotation.y = float(y)
        tf.transform.rotation.z = float(z)
        tf.transform.rotation.w = float(w)
        self.tf_pub.sendTransform(tf)

    def on_stats(self):
        self.get_logger().info(f"/lowstate 接收频率: {self.n_recv / 5.0:.0f} Hz")
        self.n_recv = 0


def main():
    rclpy.init()
    node = G1StateBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
