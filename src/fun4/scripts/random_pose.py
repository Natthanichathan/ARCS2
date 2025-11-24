#!/usr/bin/python3

import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import PoseStamped
from fun4_interfaces.srv import Target  
from math import pi, sqrt

class RandomNode(Node):
    def __init__(self):
        super().__init__('random_pose')
        self.srv = self.create_service(
            Target,
            'random_pose',
            self.handle_random_pose
        )

        self.target_pub = self.create_publisher(PoseStamped, '/target', 10)
        self.get_logger().info("random_pose service ready.")  

    def generate_random_target(self, min_val=0.03, max_val=0.53):
        while True:
            u = np.random.uniform()
            theta = np.random.uniform(0.0, 2.0 * np.pi)
            phi = np.random.uniform(0.0, np.pi)

            r = (u * (max_val**3 - min_val**3) + min_val**3)**(1.0/3.0)

            x = r * np.sin(phi) * np.cos(theta)
            y = r * np.sin(phi) * np.sin(theta)
            z = r * np.cos(phi)

            z += 0.2

            total_distance = sqrt(x**2 + y**2 + z**2)

            if min_val <= total_distance <= max_val:
                # self.get_logger().info(f"Generated target: {x}, {y}, {z}, total distance: {total_distance}")
                return float(x), float(y), float(z)
            
    def handle_random_pose(self, request: Target.Request, response: Target.Response):
        x, y, z = self.generate_random_target()
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = "link_0"
        pose_msg.pose.position.x = x
        pose_msg.pose.position.y = y
        pose_msg.pose.position.z = z
        self.target_pub.publish(pose_msg)

        response.success = True
        response.solution = [x, y, z]

        self.get_logger().info(f"Generated target: {x:.2f}, {y:.2f}, {z:.2f}")
        return response

def main(args=None):
    rclpy.init(args=args)
    node = RandomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
