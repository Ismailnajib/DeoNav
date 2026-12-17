#!/usr/bin/env python3
import sys
import math
import argparse
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Quaternion

def quaternion_from_euler(roll, pitch, yaw):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q

class GoalSender(Node):
    def __init__(self, target_x, target_y, target_yaw):
        super().__init__('goal_sender')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        else:
            self.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.publisher_ = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.target_x = target_x
        self.target_y = target_y
        self.target_yaw = target_yaw
        self.timer = self.create_timer(0.5, self.publish_goal)
        self.count = 0

    def publish_goal(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x = float(self.target_x)
        msg.pose.position.y = float(self.target_y)
        msg.pose.position.z = 0.0
        msg.pose.orientation = quaternion_from_euler(0.0, 0.0, self.target_yaw)

        self.publisher_.publish(msg)
        self.get_logger().info(
            f"Sent Goal Pose to /goal_pose in Map frame: X={self.target_x:.2f}, Y={self.target_y:.2f}"
        )
        self.count += 1
        if self.count >= 3:
            self.get_logger().info("Goal successfully published to Nav2 / A* / RViz!")
            rclpy.shutdown()

def main():
    parser = argparse.ArgumentParser(description="Send End Position / Goal to Robot")
    parser.add_argument('--x', type=float, default=4.5, help="Target X coordinate in Gazebo (default: 4.5)")
    parser.add_argument('--y', type=float, default=3.5, help="Target Y coordinate in Gazebo (default: 3.5)")
    parser.add_argument('--yaw', type=float, default=0.0, help="Target Yaw angle in rad (default: 0.0)")
    parser.add_argument('--start-x', type=float, default=-4.5, help="Spawn X coordinate in Gazebo (default: -4.5)")
    parser.add_argument('--start-y', type=float, default=-3.8, help="Spawn Y coordinate in Gazebo (default: -3.8)")
    parser.add_argument('--map-frame', action='store_true', help="Interpret --x and --y directly in map frame")
    args, unknown = parser.parse_known_args()

    if args.map_frame:
        target_map_x = args.x
        target_map_y = args.y
    else:
        # Convert Gazebo world coordinates to SLAM map coordinates
        target_map_x = args.x - args.start_x
        target_map_y = args.y - args.start_y

    rclpy.init()
    node = GoalSender(target_map_x, target_map_y, args.yaw)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass

if __name__ == '__main__':
    main()
