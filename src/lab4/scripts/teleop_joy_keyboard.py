#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys
import termios
import tty
import select
from time import sleep


LINEAR_JOG_SPEED = 0.25
PUBLISH_RATE = 100.0

msg = """
---------------------------
Teleop Jog Keyboard Control:
---------------------------
u/U: move X-Axis positive
i/I: move Y-Axis positive
o/O: move Z-Axis positive

SPACE: Stop all movement
CTRL-C: Exit
---------------------------
"""
moveBindings = {
    'u': (1, 0, 0, 0), 'U': (1, 0, 0, 0),
    'i': (0, 1, 0, 0), 'I': (0, 1, 0, 0),
    'o': (0, 0, 1, 0), 'O': (0, 0, 1, 0),
}


class TeleopJogKeyboard(Node):
    def __init__(self):
        super().__init__('teleop_jog_keyboard')
        
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer_period = 1.0 / PUBLISH_RATE
        self.timer = self.create_timer(self.timer_period, self.timer_callback)

        self.linear_speed = self.declare_parameter('speed', LINEAR_JOG_SPEED).value
        
        self.current_twist = Twist()
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.th = 0.0

        self.settings = self.save_terminal_settings()
        print(msg)
        print(f"currently: speed {self.linear_speed:.2f}")

    def save_terminal_settings(self):
        if sys.stdin.isatty():
            return termios.tcgetattr(sys.stdin)
        return None

    def restore_terminal_settings(self, settings):
        if sys.stdin.isatty() and settings:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

    def get_key(self, timeout=0.01):
        if sys.stdin.isatty():
            tty.setraw(sys.stdin.fileno())
            rlist, _, _ = select.select([sys.stdin], [], [], timeout)
            if rlist:
                key = sys.stdin.read(1)
            else:
                key = ''
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
            return key
        return ''
    
    def process_key(self, key):

        if key in moveBindings:
            self.x = moveBindings[key][0]
            self.y = moveBindings[key][1]
            self.z = moveBindings[key][2]
            self.th = moveBindings[key][3]

            print(f"L_X: {self.x * self.linear_speed:.2f}, L_Y: {self.y * self.linear_speed:.2f}, L_Z: {self.z * self.linear_speed:.2f}")

        else:

            if key in (' ', '\n', '\r'):
                self.x = 0
                self.y = 0
                self.z = 0
                self.th = 0
                print("STOP")
            elif key == '\x03':
                raise KeyboardInterrupt
            
    def timer_callback(self):
        key = self.get_key()
        if key:
            self.process_key(key)

        self.current_twist.linear.x = self.x * self.linear_speed
        self.current_twist.linear.y = self.y * self.linear_speed
        self.current_twist.linear.z = self.z * self.linear_speed
        
        self.current_twist.angular.x = 0.0
        self.current_twist.angular.y = 0.0
        self.current_twist.angular.z = self.th * 0.0
        
        self.publisher_.publish(self.current_twist)


def main(args=None):
    rclpy.init(args=args)
    teleop_jog_keyboard_node = TeleopJogKeyboard()

    try:
        rclpy.spin(teleop_jog_keyboard_node)
    except KeyboardInterrupt:
        pass
    finally:
        if teleop_jog_keyboard_node.publisher_ is not None:
            teleop_jog_keyboard_node.current_twist = Twist()
            teleop_jog_keyboard_node.publisher_.publish(teleop_jog_keyboard_node.current_twist)
        
        teleop_jog_keyboard_node.restore_terminal_settings(teleop_jog_keyboard_node.settings)
        
        teleop_jog_keyboard_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()