#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from tier4_vehicle_msgs.msg import ActuationCommandStamped
import sys, select, tty, termios

class KeyboardThrottleBrake(Node):
    def __init__(self):
        super().__init__('keyboard_throttle_brake')
        self.pub = self.create_publisher(ActuationCommandStamped, '/external/actuation_cmd', 10)
        self.accel = 0.0
        self.brake = 0.0
        self.step = 0.05
        self.max_val = 1.0
        self.get_logger().info("Use ↑ to throttle, ↓ to brake, SPACE to stop, Ctrl+C to quit")

    def switch_to_remote(self):
        client = self.create_client(Trigger, '/api/operation_mode/change_to_remote')
        self.get_logger().info("Attempting to switch to REMOTE mode...")
        while not client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Waiting for /change_to_remote service to become available...')
        req = Trigger.Request()
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() is not None and future.result().success:
            self.get_logger().info("✅ Successfully switched to REMOTE mode.")
        else:
            self.get_logger().error(f"❌ Failed to switch to REMOTE mode: {future.result().message if future.result() else 'no response'}")

    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        key = ''
        if rlist:
            key = sys.stdin.read(1)
            if key == '\x1b':  # Arrow key sequence starts
                key += sys.stdin.read(2)  # Read the rest
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        return key

    def run(self):
        while rclpy.ok():
            key = self.get_key()

            if key == '\x1b[A':  # UP arrow = throttle
                self.accel = min(self.accel + self.step, self.max_val)
                self.brake = 0.0
            elif key == '\x1b[B':  # DOWN arrow = brake
                self.brake = min(self.brake + self.step, self.max_val)
                self.accel = 0.0
            elif key == ' ':  # space = stop
                self.accel = 0.0
                self.brake = 0.0
            elif key == '\x03':  # Ctrl+C
                break

            msg = ActuationCommandStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.actuation.accel_cmd = self.accel
            msg.actuation.brake_cmd = self.brake
            self.pub.publish(msg)

            self.get_logger().info(f"Throttle: {self.accel:.2f}, Brake: {self.brake:.2f}")

def main():
    global settings
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = KeyboardThrottleBrake()
    try:
        node.switch_to_remote()
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
