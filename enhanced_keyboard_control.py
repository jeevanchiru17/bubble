#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from autoware_adapi_v1_msgs.msg import PedalsCommand, ManualOperatorHeartbeat, VelocityCommand
from autoware_vehicle_msgs.msg import GearCommand
import sys
import termios
import tty
import select
import threading
import time

class EnhancedKeyboardController(Node):
    def __init__(self):
        super().__init__('enhanced_keyboard_controller')
        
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
        
        # Additional velocity command publisher
        self.velocity_pub = self.create_publisher(
            VelocityCommand,
            '/api/control/command/velocity',
            10
        )
        
        # Control values
        self.throttle = 0.0
        self.brake = 0.0
        self.target_velocity = 0.0  # New velocity control
        self.current_gear = 1  # Start with NEUTRAL (1)
        self.increment = 0.05
        self.velocity_increment = 0.5  # m/s increments
        self.max_value = 1.0
        self.min_value = 0.0
        self.max_velocity = 10.0  # Maximum velocity in m/s
        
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
        
        

        print("PEDAL CONTROLS (Throttle/Brake):")
        print("  ↑ (w)     : Increase throttle")
        print("  ↓ (s)     : Increase brake") 
        print("  SPACE     : Emergency stop (zero throttle and brake)")
        print("-" * 75)
        print("VELOCITY CONTROLS (Alternative):")
        print("  + (=)     : Increase target velocity")
        print("  - (_)     : Decrease target velocity")
        print("-" * 75)
        print("GEAR CONTROLS:")
        print("  d         : Drive gear")
        print("  r         : Reverse gear")
        print("  n         : Neutral gear")
        print("  p         : Park gear")
        print("-" * 75)
        print("  q         : Quit")
        print("=" * 75)
        print(f"Status - Throttle: {self.throttle:.2f}, Brake: {self.brake:.2f}")
        print(f"         Velocity: {self.target_velocity:.1f} m/s, Gear: {self.gear_names[self.current_gear]}")
        print(" Heartbeat active - Dual control mode!")
        print("=" * 75)
        
    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        select.select([sys.stdin], [], [], 0)
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key
        
    def publish_commands(self):
        # Check if the node context is still valid before publishing
        if not rclpy.ok() or not self.context.ok():
            return
            
        try:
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
            
            # Publish velocity command
            velocity_msg = VelocityCommand()
            velocity_msg.stamp = current_time
            # Apply direction based on gear
            if self.current_gear == self.GEAR_REVERSE:
                velocity_msg.velocity = -abs(self.target_velocity)
            else:
                velocity_msg.velocity = self.target_velocity
            self.velocity_pub.publish(velocity_msg)
            
            # Publish heartbeat (CRITICAL for remote mode!)
            heartbeat_msg = ManualOperatorHeartbeat()
            heartbeat_msg.stamp = current_time
            heartbeat_msg.ready = True
            self.heartbeat_pub.publish(heartbeat_msg)
            
        except Exception as e:
            # Silently handle publisher context errors during shutdown
            if "context is invalid" not in str(e):
                self.get_logger().warning(f"Publishing error: {e}")
        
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
            
        elif key == '=' or key == '+':  # + for increase velocity
            self.target_velocity = min(self.max_velocity, self.target_velocity + self.velocity_increment)
            print(f"VELOCITY UP - Target: {self.target_velocity:.1f} m/s")
            
        elif key == '-' or key == '_':  # - for decrease velocity
            self.target_velocity = max(0.0, self.target_velocity - self.velocity_increment)
            print(f"VELOCITY DOWN - Target: {self.target_velocity:.1f} m/s")
            
        elif key == ' ':  # space bar
            # Emergency stop
            self.throttle = 0.0
            self.brake = 0.0
            self.target_velocity = 0.0
            print(f"EMERGENCY STOP - All controls zeroed!")
            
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
    
    controller = EnhancedKeyboardController()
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
        controller.target_velocity = 0.0
        controller.publish_commands()
        
        controller.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
