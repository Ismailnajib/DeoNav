#!/usr/bin/env python3
"""
A* (A-Star) Path Planner & Autonomous Controller for Mobile Robot in Gazebo.
Correctly handles the coordinate transform between Gazebo World and ROS SLAM Map:
- Green Circle Start in Gazebo: (-4.5, -3.8) -> (0.0, 0.0) in SLAM Map
- Red Circle Goal in Gazebo: (+4.5, +3.5)   -> (+9.0, +7.3) in SLAM Map
- Full A* search with obstacle safety inflation and exploration over unknown space
- Pure Pursuit controller driving /cmd_vel until robot reaches the Red Circle
"""

import sys
import math
import heapq
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path, Odometry
import tf2_ros

def euler_from_quaternion(q):
    """Convert quaternion to yaw angle in radians."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

class AStarNode:
    """A* search node with priority queue ordering."""
    __slots__ = ('x', 'y', 'g', 'h', 'f', 'parent')
    def __init__(self, x, y, g=0.0, h=0.0, parent=None):
        self.x = x
        self.y = y
        self.g = g
        self.h = h
        self.f = g + h
        self.parent = parent

    def __lt__(self, other):
        return self.f < other.f

class AStarNavigator(Node):
    def __init__(self):
        super().__init__('astar_navigator')

        # Simulation Time (Ensures sync with Gazebo clock)
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        else:
            self.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])

        # Gazebo World Coordinates for Start (Green Circle) and Goal (Red Circle)
        self.declare_parameter('gazebo_start_x', -4.5)
        self.declare_parameter('gazebo_start_y', -3.8)
        self.declare_parameter('gazebo_goal_x', 4.5)
        self.declare_parameter('gazebo_goal_y', 3.5)

        # Control & Navigation Parameters
        self.declare_parameter('robot_radius', 0.22)     # Robot clearance margin (m)
        self.declare_parameter('max_linear_speed', 0.45) # m/s
        self.declare_parameter('max_angular_speed', 0.90)# rad/s
        self.declare_parameter('lookahead_dist', 0.50)   # Pure pursuit lookahead (m)
        self.declare_parameter('goal_tolerance', 0.35)   # Final arrival threshold (m)
        self.declare_parameter('replan_period', 2.0)     # Periodic A* re-evaluation (s)

        self.gz_start_x = float(self.get_parameter('gazebo_start_x').value)
        self.gz_start_y = float(self.get_parameter('gazebo_start_y').value)
        self.gz_goal_x = float(self.get_parameter('gazebo_goal_x').value)
        self.gz_goal_y = float(self.get_parameter('gazebo_goal_y').value)

        # Convert Gazebo World Goal to ROS SLAM Map Coordinates
        # (Since robot starts at 0,0 in SLAM map frame)
        self.map_goal_x = self.gz_goal_x - self.gz_start_x
        self.map_goal_y = self.gz_goal_y - self.gz_start_y

        self.robot_radius = float(self.get_parameter('robot_radius').value)
        self.max_v = float(self.get_parameter('max_linear_speed').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.lookahead = float(self.get_parameter('lookahead_dist').value)
        self.goal_tol = float(self.get_parameter('goal_tolerance').value)
        self.replan_period = float(self.get_parameter('replan_period').value)

        # Robot state in map frame
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.pose_received = False

        # Map and path state
        self.map_msg = None
        self.raw_grid = None
        self.path_points = []
        self.path_index = 0
        self.goal_reached = False
        self.is_planning = False
        self.last_replan_time = 0.0
        self.last_log_time = 0.0

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/plan', 10)
        self.astar_path_pub = self.create_publisher(Path, '/astar_path', 10)

        # QoS for Map
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )

        # Subscribers
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)

        # TF Buffer
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Control loop at 15 Hz
        self.control_timer = self.create_timer(1.0 / 15.0, self.control_loop)

        self.get_logger().info("=================================================================")
        self.get_logger().info("★ A* Autonomous Path Planner & Controller Started!")
        self.get_logger().info(f"  • Green Start (Gazebo): ({self.gz_start_x:.2f}, {self.gz_start_y:.2f})")
        self.get_logger().info(f"  • Red Goal    (Gazebo): ({self.gz_goal_x:.2f}, {self.gz_goal_y:.2f})")
        self.get_logger().info(f"  • Target in SLAM Map   : ({self.map_goal_x:.2f}, {self.map_goal_y:.2f}) [Distance: {math.hypot(self.map_goal_x, self.map_goal_y):.2f}m]")
        self.get_logger().info("=================================================================")

    def goal_callback(self, msg: PoseStamped):
        """Update goal if sent manually from RViz 2D Goal Pose tool."""
        self.map_goal_x = msg.pose.position.x
        self.map_goal_y = msg.pose.position.y
        self.goal_reached = False
        self.get_logger().info(f"📍 New Map Goal received from RViz: ({self.map_goal_x:.2f}, {self.map_goal_y:.2f}). Re-running A*...")
        self.plan_path()

    def odom_callback(self, msg: Odometry):
        """Backup pose estimation from odometry."""
        if not self.pose_received:
            self.robot_x = msg.pose.pose.position.x
            self.robot_y = msg.pose.pose.position.y
            self.robot_yaw = euler_from_quaternion(msg.pose.pose.orientation)
            self.pose_received = True

    def update_robot_pose(self):
        """Fetch exact robot pose from TF (map -> base_footprint)."""
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_footprint',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.04)
            )
            self.robot_x = t.transform.translation.x
            self.robot_y = t.transform.translation.y
            self.robot_yaw = euler_from_quaternion(t.transform.rotation)
            self.pose_received = True
            return True
        except Exception:
            return self.pose_received

    def map_callback(self, msg: OccupancyGrid):
        """Receive SLAM OccupancyGrid and trigger initial plan."""
        self.map_msg = msg
        width = msg.info.width
        height = msg.info.height
        raw_data = np.array(msg.data, dtype=np.int8).reshape((height, width))
        self.raw_grid = raw_data

        if not self.path_points and not self.goal_reached:
            self.plan_path()

    def build_extended_grid(self):
        """
        Build an extended search canvas covering the entire building layout
        from the robot's current position to the target goal (+9.0, +7.3).
        Known obstacles from SLAM are mapped and dilated; unexplored space is traversable.
        """
        info = self.map_msg.info
        res = info.resolution

        # Determine canvas boundaries in world meters
        min_x = min(info.origin.position.x, self.robot_x - 1.5, -1.0)
        min_y = min(info.origin.position.y, self.robot_y - 1.5, -1.0)
        max_x = max(info.origin.position.x + info.width * res, self.map_goal_x + 1.5, 10.5)
        max_y = max(info.origin.position.y + info.height * res, self.map_goal_y + 1.5, 8.5)

        ext_w = int(math.ceil((max_x - min_x) / res))
        ext_h = int(math.ceil((max_y - min_y) / res))

        # 0 = free/unknown traversable, 1 = obstacle
        ext_obstacles = np.zeros((ext_h, ext_w), dtype=bool)

        # Place known obstacles from SLAM
        slam_obstacles = (self.raw_grid > 60)
        slam_y_start = int(round((info.origin.position.y - min_y) / res))
        slam_x_start = int(round((info.origin.position.x - min_x) / res))

        h_copy = min(info.height, ext_h - slam_y_start)
        w_copy = min(info.width, ext_w - slam_x_start)
        if h_copy > 0 and w_copy > 0 and slam_y_start >= 0 and slam_x_start >= 0:
            ext_obstacles[slam_y_start:slam_y_start+h_copy, slam_x_start:slam_x_start+w_copy] = slam_obstacles[:h_copy, :w_copy]

        # Dilate obstacles by safety radius
        inflation_cells = max(1, int(round(self.robot_radius / res)))
        dilated = np.copy(ext_obstacles)
        for dx in range(-inflation_cells, inflation_cells + 1):
            for dy in range(-inflation_cells, inflation_cells + 1):
                if dx*dx + dy*dy <= inflation_cells * inflation_cells:
                    rolled = np.roll(np.roll(ext_obstacles, dx, axis=1), dy, axis=0)
                    dilated = dilated | rolled

        return dilated, min_x, min_y, ext_w, ext_h, res

    def astar_search(self):
        """Run pure A* search on the extended canvas."""
        dilated, min_x, min_y, ext_w, ext_h, res = self.build_extended_grid()

        sx = max(0, min(ext_w - 1, int(round((self.robot_x - min_x) / res))))
        sy = max(0, min(ext_h - 1, int(round((self.robot_y - min_y) / res))))
        gx = max(0, min(ext_w - 1, int(round((self.map_goal_x - min_x) / res))))
        gy = max(0, min(ext_h - 1, int(round((self.map_goal_y - min_y) / res))))

        # If goal or start is on an inflated border, find nearest free cell
        def get_free_cell(cx, cy):
            if not dilated[cy, cx]:
                return cx, cy
            for r in range(1, 15):
                for dx in range(-r, r + 1):
                    for dy in range(-r, r + 1):
                        nx, ny = cx + dx, cy + dy
                        if 0 <= nx < ext_w and 0 <= ny < ext_h and not dilated[ny, nx]:
                            return nx, ny
            return cx, cy

        sx, sy = get_free_cell(sx, sy)
        gx, gy = get_free_cell(gx, gy)

        open_set = []
        open_dict = {}
        closed_set = set()

        h_start = math.hypot(gx - sx, gy - sy)
        start_node = AStarNode(sx, sy, g=0.0, h=h_start)
        heapq.heappush(open_set, start_node)
        open_dict[(sx, sy)] = start_node

        SQRT2 = 1.41421356
        directions = [
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (-1, -1, SQRT2)
        ]

        iterations = 0
        max_iterations = 100000
        best_node = start_node
        best_h = h_start

        while open_set and iterations < max_iterations:
            iterations += 1
            current = heapq.heappop(open_set)
            pos = (current.x, current.y)

            if pos in open_dict and open_dict[pos].g < current.g:
                continue

            closed_set.add(pos)

            if current.h < best_h:
                best_h = current.h
                best_node = current

            # Reached goal?
            if math.hypot(current.x - gx, current.y - gy) <= 1.5:
                return self.reconstruct(current, min_x, min_y, res)

            for dx, dy, step_cost in directions:
                nx, ny = current.x + dx, current.y + dy
                if nx < 0 or nx >= ext_w or ny < 0 or ny >= ext_h:
                    continue
                if dilated[ny, nx]:
                    continue

                npos = (nx, ny)
                if npos in closed_set:
                    continue

                g_cost = current.g + step_cost
                h_cost = math.hypot(gx - nx, gy - ny)

                if npos not in open_dict or g_cost < open_dict[npos].g:
                    neighbor = AStarNode(nx, ny, g=g_cost, h=h_cost, parent=current)
                    open_dict[npos] = neighbor
                    heapq.heappush(open_set, neighbor)

        return self.reconstruct(best_node, min_x, min_y, res)

    def reconstruct(self, node, min_x, min_y, res):
        """Backtrack parent nodes to construct world path."""
        path = []
        curr = node
        while curr is not None:
            wx = min_x + (curr.x + 0.5) * res
            wy = min_y + (curr.y + 0.5) * res
            path.append((wx, wy))
            curr = curr.parent
        path.reverse()
        return path

    def smooth_path(self, raw_path):
        """Downsample and smooth path to eliminate staircase artifacts."""
        if not raw_path or len(raw_path) < 3:
            return raw_path
        smoothed = [raw_path[0]]
        step = max(1, len(raw_path) // 35)
        for i in range(step, len(raw_path) - 1, step):
            smoothed.append(raw_path[i])
        smoothed.append(raw_path[-1])
        return smoothed

    def plan_path(self):
        """Execute A* path search."""
        if self.map_msg is None or self.is_planning:
            return

        self.is_planning = True
        self.update_robot_pose()

        raw_path = self.astar_search()

        if not raw_path or len(raw_path) < 2:
            self.is_planning = False
            return

        smoothed = self.smooth_path(raw_path)
        self.path_points = smoothed
        self.path_index = 0
        self.publish_path_msg(smoothed)

        dist_remaining = math.hypot(self.map_goal_x - self.robot_x, self.map_goal_y - self.robot_y)
        self.get_logger().info(
            f"🛣️ A* Path planned ({len(smoothed)} waypoints). Remaining distance: {dist_remaining:.2f}m."
        )
        self.is_planning = False

    def publish_path_msg(self, points):
        """Publish path message to /plan for RViz."""
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        for x, y in points:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = 0.04
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)

        self.path_pub.publish(msg)
        self.astar_path_pub.publish(msg)

    def control_loop(self):
        """Pure Pursuit trajectory tracking controller on /cmd_vel."""
        if not self.update_robot_pose():
            return

        # Distance to target Red Goal
        dist_to_goal = math.hypot(self.map_goal_x - self.robot_x, self.map_goal_y - self.robot_y)

        # Periodic status log every 3 seconds
        now = self.get_clock().now().nanoseconds / 1e9
        if (now - self.last_log_time) > 3.0:
            self.last_log_time = now
            self.get_logger().info(
                f"🤖 Robot at Map ({self.robot_x:.2f}, {self.robot_y:.2f}) [Gazebo: ({self.robot_x + self.gz_start_x:.2f}, {self.robot_y + self.gz_start_y:.2f})] -> Distance to Red Goal: {dist_to_goal:.2f}m"
            )

        # GOAL REACHED?
        if dist_to_goal < self.goal_tol:
            stop_cmd = Twist()
            self.cmd_vel_pub.publish(stop_cmd)
            if not self.goal_reached:
                self.goal_reached = True
                self.path_points = []
                self.get_logger().info("==========================================================================")
                self.get_logger().info(f"🎉🎉 SUCCESS! Robot reached the RED GOAL CIRCLE in Gazebo (+4.50, +3.50)! 🎉🎉")
                self.get_logger().info("==========================================================================")
            return

        # Periodic A* re-planning to adapt to newly mapped obstacles
        if (now - self.last_replan_time) > self.replan_period and not self.is_planning and not self.goal_reached:
            self.last_replan_time = now
            self.plan_path()

        if not self.path_points:
            return

        # Lookahead point selection
        target_pt = self.path_points[-1]
        for i in range(self.path_index, len(self.path_points)):
            px, py = self.path_points[i]
            d = math.hypot(px - self.robot_x, py - self.robot_y)
            if d >= self.lookahead:
                target_pt = (px, py)
                self.path_index = i
                break

        # Heading alignment
        tx, ty = target_pt
        angle_to_target = math.atan2(ty - self.robot_y, tx - self.robot_x)
        angle_err = angle_to_target - self.robot_yaw
        angle_err = math.atan2(math.sin(angle_err), math.cos(angle_err))

        cmd = Twist()
        # Rotate in place if misalignment is large
        if abs(angle_err) > 0.6:
            cmd.linear.x = 0.05
            cmd.angular.z = max(-self.max_w, min(self.max_w, 1.8 * angle_err))
        else:
            speed_factor = max(0.3, math.cos(angle_err))
            cmd.linear.x = min(self.max_v, dist_to_goal * 0.4 + 0.15) * speed_factor
            cmd.angular.z = max(-self.max_w, min(self.max_w, 2.2 * angle_err))

        self.cmd_vel_pub.publish(cmd)

def main():
    rclpy.init()
    node = AStarNavigator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        stop_cmd = Twist()
        node.cmd_vel_pub.publish(stop_cmd)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
