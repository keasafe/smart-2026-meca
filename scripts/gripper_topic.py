#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class SignalReceiver(Node):
    def __init__(self):
        super().__init__("signal_receiver")
        self.create_subscription(
            String,
            "/gripper_signal",
            self.signal_callback,
            10,
        )

    def signal_callback(self, msg):
        if msg.data == "left_open":
            self.get_logger().info("왼쪽 그리퍼가 열립니다.")
        elif msg.data == "left_closed":
            self.get_logger().info("왼쪽 그리퍼가 닫힙니다.")
        elif msg.data == "right_open":
            self.get_logger().info("오른쪽 그리퍼가 열립니다.")
        elif msg.data == "right_closed":
            self.get_logger().info("오른쪽 그리퍼가 닫힙니다.")
        else:
            self.get_logger().warn(f"알 수 없는 그리퍼 신호: {msg.data}")


def main(args=None):
    rclpy.init(args=args)
    node = SignalReceiver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
