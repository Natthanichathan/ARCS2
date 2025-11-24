#!/usr/bin/python3

import rclpy
from rclpy.node import Node
import numpy as np
from geometry_msgs.msg import PoseStamped, Point
from sensor_msgs.msg import JointState
from fun4_interfaces.srv import Target 
import roboticstoolbox as rtb
from math import pi, sqrt
from spatialmath import SE3
from std_msgs.msg import String


class autoNode(Node):
    def __init__(self):
        super().__init__('auto_node')
    
        self.robot = rtb.DHRobot(
            [
                rtb.RevoluteMDH(d=0.2),
                rtb.RevoluteMDH(alpha=-pi/2.0, d=-0.12),
                rtb.RevoluteMDH(a=0.25, d=0.1),
            ],
            name="RRR_Robot"
        )
        self.robot.tool = SE3.Trans(0.28, 0.0, 0.0) * SE3.RPY(pi/2.0, 0.0, pi/2.0)
        
        # Initial parameters
        self.dt = 0.01
        self.q = np.array([0.0, 0.0, 0.0], dtype=float)
        self.q_sol = np.array([0.0, 0.0, 0.0], dtype=float)
        self.name = ["joint_1", "joint_2", "joint_3"]
        self.current_mode: str = ""
        self.ready = True
        self.target_start_time: float | None = None
        self.max_duration = 10.0

        self.joint_pub = self.create_publisher(
            JointState,
            "/joint_states", 
            10
        )
        self.mode_sub = self.create_subscription(
            String, 
            '/robot_mode', 
            self.mode_cb, 
            10
        )
        self.random_client = self.create_client(Target, 'random_pose')
        while not self.random_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('random_pose service not available, waiting...')

        self.create_timer(self.dt, self.sim_loop)
        self.get_logger().info("AutoNode started (Auto Mode controller).")

    def mode_cb(self, msg: String):
        self.current_mode = msg.data
        self.get_logger().info(f"Current mode set to: {self.current_mode}")

    def is_in_workspace(self, p:Point) -> bool:
        min_val = 0.03
        max_val = 0.53
        distance = sqrt(p.x**2 + p.y**2 + p.z**2)
        return min_val <= distance < max_val
    
    def solve_ik(self, p:Point):
        T_target = SE3(p.x, p.y, p.z)

        try:
            sol = self.robot.ikine_LM(T_target, q0=self.q)
        except Exception as e:
            self.get_logger().error(f"IK solver error: {e}")
            return False, self.q
        
        if not sol.success:
            return False, self.q
        return True, np.array(sol.q).flatten()
    
    # random pose
    def request_random_pose(self):
        if not self.random_client.service_is_ready():
            self.get_logger().warn("random_pose service not ready.")
            return
        
        req = Target.Request()
        future = self.random_client.call_async(req)
        future.add_done_callback(self.handle_random_pose_response)
        self.ready = False

    def handle_random_pose_response(self, future):
        try:
            response = future.result()
        except Exception as e:
            self.get_logger().error(f"Service call failed: {str(e)}")
            self.ready = True
            return
        
        if not response.success:
            self.get_logger().warn("random_pose service reported failure.")
            self.ready = True
            return
        
        if len(response.solution) != 3:
            self.get_logger().error("Invalid solution length from random_pose service.")
            self.ready = True
            return
        
        target = Point()
        target.x, target.y, target.z = response.solution

        self.get_logger().info(f"Received random target: {target.x:.3f}, {target.y:.3f}, {target.z:.3f}")

        if not self.is_in_workspace(target):
            self.get_logger().warn("Target out of workspace bounds. Requesting new target...")
            self.ready = True
            return
        
        ok, q_sol = self.solve_ik(target)
        if not ok:
            self.get_logger().warn("IK solution not found. Requesting new target...")
            self.ready = True
            return
        
        self.q_sol = q_sol
        self.target_start_time = self.get_clock().now().nanoseconds / 1e9
        self.get_logger().info(f"New IK solution set. Moving to target...")

    # motion helper
    def has_reached_target(self)-> bool:
        diff = float(np.linalg.norm(self.q - self.q_sol))
        return diff < 0.01
    
    def interpolate_to_target(self):
        direction = self.q_sol - self.q
        step = 0.02
        self.q = self.q + step * direction

    def publish_joint_state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.name = list(self.name)
        msg.position = [float(v) for v in self.q]
        self.joint_pub.publish(msg)

    # main loop
    def sim_loop(self):
        if self.current_mode != "Autonomous":
            return
        
        if self.ready:
            self.request_random_pose()
            return
        
        if self.target_start_time is not None:
            now = self.get_clock().now().nanoseconds / 1e9
            elapsed = now - self.target_start_time
            if elapsed > self.max_duration:
                self.get_logger().warn("Failed to reach target in time. Requesting new target...")
                self.ready = True
                self.target_start_time = None
                return  

        self.interpolate_to_target()
        self.publish_joint_state()

        if self.has_reached_target():
            self.get_logger().info("Target reached.")
            self.ready = True  
            self.target_start_time = None



def main(args=None):
    rclpy.init(args=args)
    node = autoNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
