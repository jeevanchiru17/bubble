#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from autoware_adapi_v1_msgs.msg import PedalsCommand, SteeringCommand, ManualOperatorHeartbeat
from autoware_vehicle_msgs.msg import GearCommand
import sys
import termios
import tty
import select
import threading
import time

class RemoteKeyboardController(Node):
    def __init__(self):
        super().__init__('remote_keyboard_controller')
        
        # Publishers for remote commands
        self.pedals_pub = self.create_publisher(
            PedalsCommand, 
            '/external/remote/pedals_cmd', 
            10
        )
        
        self.gear_pub = self.create_publisher(
            GearCommand,
            '/external/remote/gear_cmd',
            10
        )
        
        self.heartbeat_pub = self.create_publisher(
            ManualOperatorHeartbeat,
            '/external/remote/heartbeat',
            10
        )
        
        # Control values
        self.throttle = 0.0
        self.brake = 0.0
        self.current_gear = 1  # Start with NEUTRAL (1)
        self.increment = 0.05
        self.max_value = 1.0
        self.min_value = 0.0
        
        # Gear definitions (autoware_vehicle_msgs)
        self.GEAR_NEUTRAL = 1
        self.GEAR_DRIVE = 2
        self.GEAR_REVERSE = 20
        self.GEAR_PARK = 22
        self.GEAR_LOW = 23
        
        self.gear_names = {
            1: "NEUTRAL", 
            2: "DRIVE",
            20: "REVERSE",
            22: "PARK",
            23: "LOW"
        }
        
        # Timer for continuous publishing
        self.timer = self.create_timer(0.1, self.publish_commands)
        
        # Terminal settings
        self.settings = termios.tcgetattr(sys.stdin)
        
        print(" Remote Keyboard Control for Autoware Vehicle (With Heartbeat) ")
        print("=" * 70)
        print("PEDAL CONTROLS:")
        print("  ↑ (w)     : Increase throttle")
        print("  ↓ (s)     : Increase brake") 
        print("  SPACE     : Emergency stop (zero throttle and brake)")
        print("-" * 70)
        print("GEAR CONTROLS:")
        print("  d         : Drive gear")
        print("  r         : Reverse gear")
        print("  n         : Neutral gear")
        print("  p         : Park gear")
        print("-" * 70)
        print("  q         : Quit")
        print("=" * 70)
        print(f"Status - Throttle: {self.throttle:.2f}, Brake: {self.brake:.2f}, Gear: {self.gear_names[self.current_gear]}")
        print(" Heartbeat active - Vehicle should respond!")
        print("=" * 70)
        
    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        select.select([sys.stdin], [], [], 0)
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key
        
    def publish_commands(self):
        current_time = self.get_clock().now().to_msg()
        
        # Publish pedals command
        pedals_msg = PedalsCommand()
        pedals_msg.stamp = current_time
        pedals_msg.throttle = self.throttle
        pedals_msg.brake = self.brake
        self.pedals_pub.publish(pedals_msg)
        
        # Publish gear command
        gear_msg = GearCommand()
        gear_msg.stamp = current_time
        gear_msg.command = self.current_gear
        self.gear_pub.publish(gear_msg)
        
        # Publish heartbeat (CRITICAL for remote mode!)
        heartbeat_msg = ManualOperatorHeartbeat()
        heartbeat_msg.stamp = current_time
        heartbeat_msg.ready = True
        self.heartbeat_pub.publish(heartbeat_msg)
        
    def process_key(self, key):
        if key == 'w' or key == '\x1b[A':  # w or up arrow
            # Increase throttle, decrease brake
            self.throttle = min(self.max_value, self.throttle + self.increment)
            self.brake = max(self.min_value, self.brake - self.increment)
            print(f"THROTTLE UP - Throttle: {self.throttle:.2f}, Brake: {self.brake:.2f}")
            
        elif key == 's' or key == '\x1b[B':  # s or down arrow  
            # Increase brake, decrease throttle
            self.brake = min(self.max_value, self.brake + self.increment)
            self.throttle = max(self.min_value, self.throttle - self.increment)
            print(f"BRAKE ON - Throttle: {self.throttle:.2f}, Brake: {self.brake:.2f}")
            
        elif key == ' ':  # space bar
            # Emergency stop
            self.throttle = 0.0
            self.brake = 0.0
            print(f"EMERGENCY STOP - Throttle: {self.throttle:.2f}, Brake: {self.brake:.2f}")
            
        elif key == 'd': # d for drive
            self.current_gear = self.GEAR_DRIVE
            print(f"GEAR - Switched to {self.gear_names[self.current_gear]}")

        elif key == 'r': # r for reverse
            self.current_gear = self.GEAR_REVERSE
            print(f"GEAR - Switched to {self.gear_names[self.current_gear]}")

        elif key == 'n': # n for neutral
            self.current_gear = self.GEAR_NEUTRAL
            print(f"GEAR - Switched to {self.gear_names[self.current_gear]}")

        elif key == 'p': # p for park
            self.current_gear = self.GEAR_PARK
            print(f"GEAR - Switched to {self.gear_names[self.current_gear]}")
            
        elif key == 'q':
            print("Quitting...")
            return False
            
        return True

def main():
    rclpy.init()
    
    controller = RemoteKeyboardController()
    running = True
    
    def keyboard_thread():
        nonlocal running
        try:
            while rclpy.ok() and running:
                key = controller.get_key()
                if not controller.process_key(key):
                    running = False
                    break
                time.sleep(0.1)
        except KeyboardInterrupt:
            running = False
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, controller.settings)
    
    # Start keyboard input thread
    thread = threading.Thread(target=keyboard_thread)
    thread.daemon = True
    thread.start()
    
    try:
        while rclpy.ok() and running:
            rclpy.spin_once(controller, timeout_sec=0.1)
    except KeyboardInterrupt:
        running = False
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, controller.settings)
        # Send final stop command
        controller.throttle = 0.0
        controller.brake = 0.0
        controller.publish_commands()
        
        controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
