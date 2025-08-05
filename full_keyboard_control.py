#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from autoware_adapi_v1_msgs.msg import PedalsCommand, ManualOperatorHeartbeat, VelocityCommand
from autoware_vehicle_msgs.msg import GearCommand
from tier4_external_api_msgs.msg import ControlCommandStamped
import sys
import termios
import tty
import select
import threading
import time
import math

class FullKeyboardController(Node):
    def __init__(self):
        super().__init__('full_keyboard_controller')

        # Publishers
        self.pedals_pub = self.create_publisher(PedalsCommand, '/external/remote/pedals_cmd', 10)
        self.gear_pub = self.create_publisher(GearCommand, '/external/remote/gear_cmd', 10)
        self.velocity_pub = self.create_publisher(VelocityCommand, '/api/control/command/velocity', 10)
        self.heartbeat_pub = self.create_publisher(ManualOperatorHeartbeat, '/external/remote/heartbeat', 10)
        self.steering_pub = self.create_publisher(ControlCommandStamped, '/control/command/control_cmd', 10)

        # Control states
        self.throttle = 0.0
        self.brake = 0.0
        self.target_velocity = 0.0
        self.steering_angle = 0.0
        self.current_gear = 1  # Neutral
        self.max_velocity = 20.0  # m/s
        self.max_steer = math.radians(22.5)
        self.steer_step = math.radians(1.0)

        # Gear values
        self.GEAR_NEUTRAL = 1
        self.GEAR_DRIVE = 2
        self.GEAR_REVERSE = 20
        self.GEAR_PARK = 22

        self.gear_names = {
            1: "NEUTRAL", 
            2: "DRIVE",
            20: "REVERSE",
            22: "PARK"
        }

        self.settings = termios.tcgetattr(sys.stdin)
        self.timer = self.create_timer(0.1, self.publish_commands)
        self.print_help()

    def print_help(self):
        print("="*70)
        print("Throttle ↑ (w), Brake ↓ (s), Stop [space]")
        print("Velocity + =, - _")
        print("Steer left j | right l | reset k")
        print("Gear: d (Drive), r (Reverse), n (Neutral), p (Park)")
        print("Quit: q")
        print("="*70)

    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        select.select([sys.stdin], [], [], 0)
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def publish_commands(self):
        now = self.get_clock().now().to_msg()

        # Pedals
        pedal = PedalsCommand()
        pedal.stamp = now
        pedal.throttle = self.throttle
        pedal.brake = self.brake
        self.pedals_pub.publish(pedal)

        # Gear
        gear = GearCommand()
        gear.stamp = now
        gear.command = self.current_gear
        self.gear_pub.publish(gear)

        # Velocity
        vel = VelocityCommand()
        vel.stamp = now
        vel.velocity = -self.target_velocity if self.current_gear == self.GEAR_REVERSE else self.target_velocity
        self.velocity_pub.publish(vel)

        # Steering
        steer = ControlCommandStamped()
        steer.stamp = now
        steer.control.steering_tire_angle = self.steering_tire_angle
        steer.control.stre
        self.steering_pub.publish(steer)

        # Heartbeat
        hb = ManualOperatorHeartbeat()
        hb.stamp = now
        hb.ready = True
        self.heartbeat_pub.publish(hb)

    def process_key(self, key):
        if key == 'w':
            self.throttle = min(1.0, self.throttle + 0.05)
            self.brake = max(0.0, self.brake - 0.05)
        elif key == 's':
            self.brake = min(1.0, self.brake + 0.05)
            self.throttle = max(0.0, self.throttle - 0.05)
        elif key in ['=', '+']:
            self.target_velocity = min(self.max_velocity, self.target_velocity + 0.5)
        elif key in ['-', '_']:
            self.target_velocity = max(0.0, self.target_velocity - 0.5)
        elif key == ' ':
            self.throttle = 0.0
            self.brake = 0.0
            self.target_velocity = 0.0
        elif key == 'j':
            self.steering_angle = min(self.max_steer, self.steering_angle + self.steer_step)
        elif key == 'l':
            self.steering_angle = max(-self.max_steer, self.steering_angle - self.steer_step)
        elif key == 'k':
            self.steering_angle = 0.0
        elif key == 'd':
            self.current_gear = self.GEAR_DRIVE
        elif key == 'r':
            self.current_gear = self.GEAR_REVERSE
        elif key == 'n':
            self.current_gear = self.GEAR_NEUTRAL
        elif key == 'p':
            self.current_gear = self.GEAR_PARK
        elif key == 'q':
            return False

        print(f"Throttle: {self.throttle:.2f}, Brake: {self.brake:.2f}, Velocity: {self.target_velocity:.1f} m/s, Steer(deg): {math.degrees(self.steering_angle):.1f}, Gear: {self.gear_names[self.current_gear]}")
        return True

def main():
    rclpy.init()
    controller = FullKeyboardController()
    running = True

    def keyboard_loop():
        nonlocal running
        try:
            while running and rclpy.ok():
                key = controller.get_key()
                if not controller.process_key(key):
                    running = False
                time.sleep(0.1)
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, controller.settings)

    thread = threading.Thread(target=keyboard_loop, daemon=True)
    thread.start()

    try:
        while running and rclpy.ok():
            rclpy.spin_once(controller, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

