import struct

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Empty, Int32MultiArray, Int64MultiArray
import zenoh


class ZenohRosBridge(Node):
    def __init__(self):
        super().__init__("zenoh_ros_bridge")

        # --- Zenoh Setup ---
        config = zenoh.Config()
        # NOTE: Change 127.0.0.1 to the IP of your Zenoh Router or ESP32 if not local
        config.insert_json5("connect/endpoints", '["tcp/127.0.0.1:7447"]')

        self.get_logger().info("Connecting to Zenoh...")
        self.session = zenoh.open(config)

        # --- Path 1: Counter (Zenoh -> ROS 2) ---
        self.ros_counter_pub = self.create_publisher(String, "robot/counter", 10)
        self.zenoh_counter_sub = self.session.declare_subscriber(
            "robot/counter",
            self.zenoh_counter_callback
        )

        # --- Path 2: Counter2 (Zenoh -> ROS 2) ---
        self.ros_counter2_pub = self.create_publisher(String, "robot/counter2", 10)
        self.zenoh_counter2_sub = self.session.declare_subscriber(
            "robot/counter2",
            self.zenoh_counter2_callback
        )

        # --- Path 3: Reset Command (ROS 2 -> Zenoh) ---
        self.zenoh_reset_pub = self.session.declare_publisher("robot/cmd/reset")
        self.ros_reset_sub = self.create_subscription(
            Empty,
            "robot/cmd/reset",
            self.ros_reset_callback,
            10
        )

        # --- Path 4: RTT Ping-Pong (Zenoh Loopback) ---
        self.zenoh_pong_pub = self.session.declare_publisher("robot/pong")
        self.zenoh_ping_sub = self.session.declare_subscriber(
            "robot/ping",
            self.zenoh_ping_callback
        )

        # --- Path 5: Encoder ticks (Zenoh -> ROS 2) ---
        self.ros_encoder_pub = self.create_publisher(Int64MultiArray,
                                                     "robot/encoder_ticks",
                                                     10)
        self.zenoh_encoder_sub = self.session.declare_subscriber(
            "robot/encoder_ticks",
            self.zenoh_encoder_callback
        )

        # --- Path 6: Velocity command (ROS 2 -> Zenoh) ---
        self.zenoh_velocity_pub = self.session.declare_publisher("robot/cmd/velocity")
        self.ros_velocity_sub = self.create_subscription(
            Int32MultiArray,
            "robot/cmd/velocity",
            self.ros_velocity_callback,
            10
        )

        self.get_logger().info(
            "Bridge Started. Tracking counters, RTT, encoder ticks, and velocity commands..."
        )

    def zenoh_ping_callback(self, sample):
        """
        RTT Loopback:
        Immediately returns the payload (timestamp) to the ESP32 via 'robot/pong'
        """
        self.zenoh_pong_pub.put(sample.payload)

    def zenoh_counter_callback(self, sample):
        try:
            val = sample.payload.to_bytes().decode("utf-8")
            msg = String()
            msg.data = val
            self.ros_counter_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f"Counter callback error: {e}")

    def zenoh_counter2_callback(self, sample):
        try:
            text = sample.payload.to_bytes().decode("utf-8")
            msg = String()
            msg.data = text
            self.ros_counter2_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f"Counter2 callback error: {e}")

    def zenoh_encoder_callback(self, sample):
        try:
            payload = sample.payload.to_bytes()
            if len(payload) < 16:
                self.get_logger().warn(
                    f"Encoder payload too short: {len(payload)} bytes"
                )
                return

            left, right = struct.unpack_from("<qq", payload, 0)
            msg = Int64MultiArray()
            msg.data = [left, right]
            self.ros_encoder_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f"Encoder callback error: {e}")

    def ros_reset_callback(self, msg):
        self.get_logger().info("Reset signal detected in ROS 2. Sending to ESP32...")
        self.zenoh_reset_pub.put("1")

    def ros_velocity_callback(self, msg: Int32MultiArray):
        try:
            if len(msg.data) < 2:
                self.get_logger().warn("Velocity requires [left, right]")
                return

            left = int(msg.data[0])
            right = int(msg.data[1])
            payload = struct.pack("<ii", left, right)
            self.zenoh_velocity_pub.put(payload)
        except Exception as e:
            self.get_logger().error(f"Velocity callback error: {e}")

    def destroy_node(self):
        self.zenoh_counter_sub.undeclare()
        self.zenoh_counter2_sub.undeclare()
        self.zenoh_reset_pub.undeclare()
        self.zenoh_pong_pub.undeclare()
        self.zenoh_ping_sub.undeclare()
        self.zenoh_encoder_sub.undeclare()
        self.zenoh_velocity_pub.undeclare()
        self.session.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = ZenohRosBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
