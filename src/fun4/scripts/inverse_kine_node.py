#!/usr/bin/python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from fun4_interfaces.srv import Target  
import roboticstoolbox as rtb
from math import pi, sqrt
from spatialmath import SE3
from std_msgs.msg import String
import numpy as np

class InverseKinematicsNode(Node):
    def __init__(self):
        super().__init__('inverse_kine_node')
        
        self.robot = rtb.DHRobot(
            [
                rtb.RevoluteMDH(d=0.2),
                rtb.RevoluteMDH(alpha=-pi/2.0, d=-0.12),
                rtb.RevoluteMDH(a=0.25, d=0.1),
            ],
            name="RRR_Robot"
        )
        self.robot.tool = SE3.Trans(0.28, 0.0, 0.0) * SE3.RPY(pi/2.0, 0.0, pi/2.0)
        
        self.dt = 0.01
        self.q = np.array([0.0, 0.0, 0.0], dtype=float)
        self.q_sol = np.array([0.0, 0.0, 0.0], dtype=float)
        self.name = ["joint_1", "joint_2", "joint_3"]
        self.current_mode: str = ""

        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.mode_sub = self.create_subscription(String, '/robot_mode', self.mode_cb, 10)

        self.srv = self.create_service(Target, '/set_target', self.handle_set_target)
        self.create_timer(self.dt, self.sim_loop)

    def mode_cb(self, msg:String):
        self.current_mode = msg.data
        
    def is_in_workspace(self, x: float, y: float, z: float) -> bool:
        min_val = 0.03
        max_val = 0.53 
        distance = sqrt(x**2 + y**2 + z**2)
        return min_val <= distance < max_val
    
    # service callback    
    def handle_set_target(self, request: Target.Request, response: Target.Response):

        if self.current_mode != "Inverse Kinematics":
            response.success = False
            response.solution = list(self.q)
            self.get_logger().warn(f"Current mode is not Inverse Kinematics: {self.current_mode}")
            return response

        target = request.target
        x, y, z = target.x, target.y, target.z

        if not self.is_in_workspace(x, y, z):
            response.success = False
            response.solution = list(self.q)
            self.get_logger().warn(f"Target out of workspace: {x}, {y}, {z}")
            self.get_logger().info(f"Response: success={response.success}")
            return response
        
        T_0e = SE3.Trans(x, y, z)

        try:
            sol = self.robot.ikine_LM(T_0e, mask=[1, 1, 1, 0, 0, 0], q0=self.q)

        except Exception as e:
            self.get_logger().error(f"IK solver error: {e}")
            response.success = False
            response.solution = list(self.q)
            return response
        
        if not sol.success:
            response.success = False
            response.solution = list(self.q)
            self.get_logger().warn(f"IK solver failed for target: {x:.3f}, {y:.3f}, {z:.3f}")
            return response
        
        q_sol = np.array(sol.q).flatten()
        self.q_sol = q_sol
        response.success = True
        response.solution = [float(v) for v in q_sol]
        self.get_logger().warn(f"Target is in workspace: {x:.3f}, {y:.3f}, {z:.3f}")
        self.get_logger().info(f"Response: success={response.success}, solution={response.solution}")

        return response

    # main loop
    def sim_loop(self):
        if self.current_mode != "Inverse Kinematics":
            return

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"

        self.q = self.q + (self.q_sol - self.q) * (self.dt * 2.0)

        for i in range(len(self.q)):
            msg.position.append(float(self.q[i]))
            msg.name.append(self.name[i])

        self.joint_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = InverseKinematicsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
