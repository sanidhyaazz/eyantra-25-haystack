#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist
from eyantrasim_msgs.msg import Pose
from math import sqrt, atan2, pi
import ast

class BattalionController(Node):
    def __init__(self):
        super().__init__('battalion_controller')

        # --- Service client (for targets) ---
        self.cli = self.create_client(Trigger, '/eyantrasim/get_coordinates')
        self.req = Trigger.Request()

        # --- Publishers (for bots) ---
        self.pub_glacio = self.create_publisher(Twist, '/eyantrasim/glacio/cmd_vel', 10)
        self.pub_crystal = self.create_publisher(Twist, '/eyantrasim/crystal/cmd_vel', 10)
        self.pub_frostbite = self.create_publisher(Twist, '/eyantrasim/frostbite/cmd_vel', 10)

        # --- Subscribers (for bot poses) ---
        self.sub_glacio = self.create_subscription(Pose, '/eyantrasim/glacio/pose', self.pose_glacio_cb, 10)
        self.sub_crystal = self.create_subscription(Pose, '/eyantrasim/crystal/pose', self.pose_crystal_cb, 10)
        self.sub_frostbite = self.create_subscription(Pose, '/eyantrasim/frostbite/pose', self.pose_frostbite_cb, 10)

        # --- Storage placeholders ---
        self.targets_glacio = []
        self.targets_crystal = []
        self.targets_frostbite = []

        self.current_pose_glacio = None
        self.current_pose_crystal = None
        self.current_pose_frostbite = None

        # Example: get target coordinates
        response = self.get_targets()
        coordinates=ast.literal_eval(response.message)
        self.targets_glacio=coordinates[0:50]
        self.targets_crystal=coordinates[50:100]
        self.targets_frostbite=coordinates[100:150]
        self.get_logger().info(f"First Glacio target: {self.targets_glacio[0]}")

        # --- Timer for control loop ---
        self.timer = self.create_timer(0.1, self.control_loop)

    # --- Example method: request targets from service ---
    def get_targets(self):
        # call the ros2 service to get target coordinates
        future = self.cli.call_async(self.req)
        rclpy.spin_until_future_complete(self, future)
        response = future.result()
        if response.success:
            self.get_logger().info("Service call succeeded")
            # self.get_logger().info(f"Raw message:\n{response.message}") 
            return response
        else:
            self.get_logger().warn(f"Coordinate Service call failed: {response.message}")
        # return future.result()

    # --- Pose callbacks ---
    def pose_glacio_cb(self, msg):
        self.current_pose_glacio = msg
    
    def pose_crystal_cb(self, msg):
        self.current_pose_crystal = msg
    
    def pose_frostbite_cb(self, msg):
        self.current_pose_frostbite= msg

    # --- Example controller ---
    def compute_velocity(self, current_pose, target_pose):
        # pi = 3.14159265359
        vel = Twist()
        # implement P/PD controller
        # self.get_logger().info(f"target pose: {target_pose}")
        target_x = target_pose[0]
        target_y = target_pose[1]
        dx= target_x - current_pose.x
        dy= target_y - current_pose.y
        target_theta= atan2(dy,dx)
        theta_error=target_theta-current_pose.theta #theta to publish
        linear_distance = sqrt(dy**2 + dx**2)         #linear distance to publish

        # Normalize angle error to [-pi, pi]
        while theta_error > pi:
            theta_error -= 2*pi
        while theta_error < -pi:
            theta_error += 2*pi

        self.get_logger().warn(f"current_pose : {current_pose} | target pose: {target_pose}")
        self.get_logger().warn(f"theta_error : {theta_error} | linear distance : {linear_distance}")
        # self.get_logger().warn(f"")
        k_angular = 1
        k_linear  = 0.8
        max_linear = 0.8
        min_linear = 0.05
        max_angular = 1.5

        if abs(theta_error) > 0.05:   # not facing the target
            vel.angular.z = k_angular * theta_error
            vel.linear.x = 0.0       
        else:                        # facing target
            # vel.angular.z = 0.5 * theta_error
            if abs(linear_distance) > 0.05:
                vel.angular.z = 0.0
                vel.linear.x = k_linear * linear_distance

        # if abs(linear_distance) > 0.05:  # still far from target
        #     vel.angular.z = k_angular * theta_error
        #     vel.linear.x = k_linear * linear_distance
        # else:
        #     vel.linear.x = 0.0
        #     vel.angular.z = 0.0


        vel.linear.x = max(min_linear, min(max_linear, vel.linear.x))
        vel.angular.z = max(-max_angular, min(max_angular, vel.angular.z))

        return vel
        
    # --- Control loop for all bots ---
    def control_loop(self):
        #glacio
        if self.current_pose_glacio and self.targets_glacio:
            vel = self.compute_velocity(self.current_pose_glacio, self.targets_glacio[0])
            self.get_logger().info(f"velocity to publish glacio: {vel}")

            #remove the used target in coordinates
            dx = self.targets_glacio[0][0] - self.current_pose_glacio.x
            dy = self.targets_glacio[0][1] - self.current_pose_glacio.y
            distance = sqrt(dy**2 + dx**2)
            if distance <1.4:
                self.get_logger().info("already at the target, moving to next")
                self.targets_glacio.pop(0)
                vel=Twist()

            self.pub_glacio.publish(vel)

        #crystal
        if self.current_pose_crystal and self.targets_crystal:
            vel = self.compute_velocity(self.current_pose_crystal, self.targets_crystal[0])
            self.get_logger().info(f"velocity to publish crystal: {vel}")

            #remove the used target in coordinates
            dx = self.targets_crystal[0][0] - self.current_pose_crystal.x
            dy = self.targets_crystal[0][1] - self.current_pose_crystal.y
            distance = sqrt(dy**2 + dx**2)
            if distance <1.4:
                self.get_logger().info("already at the target, moving to next")
                self.targets_crystal.pop(0)
                vel=Twist()

            self.pub_crystal.publish(vel)
        
        #frostbite
        if self.current_pose_frostbite and self.targets_frostbite:
            vel = self.compute_velocity(self.current_pose_frostbite, self.targets_frostbite[0])
            self.get_logger().info(f"velocity to publish frostbite: {vel}")

            #remove the used target in coordinates
            dx = self.targets_frostbite[0][0] - self.current_pose_frostbite.x
            dy = self.targets_frostbite[0][1] - self.current_pose_frostbite.y
            distance = sqrt(dy**2 + dx**2)
            if distance <1.4:
                self.get_logger().info("already at the target, moving to next")
                self.targets_frostbite.pop(0)
                vel=Twist()

            self.pub_frostbite.publish(vel)

def main(args=None):    
    rclpy.init(args=args)
    node = BattalionController()
    # response = node.get_targets()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()