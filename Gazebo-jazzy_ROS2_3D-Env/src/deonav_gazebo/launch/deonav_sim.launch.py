"""DeoNav in Gazebo Harmonic + ROS 2 Jazzy + Nav2.

    ros2 launch deonav_gazebo deonav_sim.launch.py env:=S              # S, M or C, with the Gazebo GUI and RViz
    ros2 launch deonav_gazebo deonav_sim.launch.py env:=C gui:=false rviz:=false   # headless (batch runs)
    ros2 launch deonav_gazebo deonav_sim.launch.py env:=S robot:=box              # the earlier box robot
    ros2 launch deonav_gazebo deonav_sim.launch.py env:=C labels:=false           # world without the floor names

Starts: Gazebo (world env_X_labels.sdf: names of the spaces on the floor, soft colours; labels:=false gives env_X.sdf,
the same world with plain floor colours; the floor is visual only, so physics, LiDAR, map and Nav2 are identical),
the robot (robot:=rover, default, or robot:=box) at the entrance of the building, the ROS-Gazebo bridge,
robot_state_publisher, Nav2 (map_server + AMCL on the known map, planner, controller, behaviors, BT navigator,
velocity smoother) and RViz. The decisions and the routes come from scripts/deonav_run.py.
"""
import json
import os
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = get_package_share_directory("deonav_gazebo")
# Same physics, sensors and plugins; only the look differs (see the header of deonav_rover.urdf.xacro).
ROBOTS = {"rover": "deonav_rover.urdf.xacro", "box": "deonav_robot.urdf.xacro"}


def setup(context):
    key = LaunchConfiguration("env").perform(context).upper()
    if key not in ("S", "M", "C"):
        raise RuntimeError(f"env must be S, M or C, not {key}")
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    rviz = LaunchConfiguration("rviz").perform(context).lower() == "true"
    params = LaunchConfiguration("params_file").perform(context)
    robot = LaunchConfiguration("robot").perform(context).lower()
    labels = LaunchConfiguration("labels").perform(context).lower() == "true"
    if robot not in ROBOTS:
        raise RuntimeError(f"robot must be one of {sorted(ROBOTS)}, not {robot}")
    layout = json.loads(open(os.path.join(PKG, "layouts", f"env_{key}.json")).read())
    stem = f"env_{key}_labels" if labels and os.path.exists(os.path.join(PKG, "worlds", f"env_{key}_labels.sdf")) \
        else f"env_{key}"
    world = os.path.join(PKG, "worlds", f"{stem}.sdf")
    gui_cfg = os.path.join(PKG, "worlds", f"{stem}.gui.config")
    x, y, yaw = layout["start"]
    sim = {"use_sim_time": True}

    gz_cmd = ["gz", "sim", "-r", world]
    if gui:
        if os.path.exists(gui_cfg):
            gz_cmd += ["--gui-config", gui_cfg]
    else:
        gz_cmd = ["gz", "sim", "-r", "-s", "--headless-rendering", world]
    gazebo = ExecuteProcess(cmd=gz_cmd, output="screen")

    urdf = xacro.process_file(os.path.join(PKG, "description", ROBOTS[robot])).toxml()
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
               parameters=[{"robot_description": urdf}, sim])
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-world", layout["world"], "-name", layout["robot_name"], "-topic", "robot_description",
                            "-x", str(x), "-y", str(y), "-z", "0.02", "-Y", str(yaw)])
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen", parameters=[sim],
                  arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                             "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                             "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                             "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
                             "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
                             "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                             "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
                             "/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                             # physical collisions of the chassis (contact sensor), for the scoring only
                             "/bumper@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts"])

    # ---- Nav2: localization on the known map
    loc = [
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=[params, sim, {"yaml_filename": os.path.join(PKG, "maps", f"env_{key}.yaml")}]),
        Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen",
             parameters=[params, sim, {"initial_pose.x": float(x), "initial_pose.y": float(y),
                                       "initial_pose.yaw": float(yaw)}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_localization",
             output="screen", parameters=[sim, {"autostart": True, "node_names": ["map_server", "amcl"]}]),
    ]
    # ---- Nav2: navigation
    nav_nodes = ["controller_server", "smoother_server", "planner_server", "behavior_server", "velocity_smoother",
                 "bt_navigator"]
    nav = [
        Node(package="nav2_controller", executable="controller_server", output="screen", parameters=[params, sim],
             remappings=[("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_smoother", executable="smoother_server", name="smoother_server", output="screen",
             parameters=[params, sim]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", output="screen",
             parameters=[params, sim]),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="screen",
             parameters=[params, sim], remappings=[("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother",
             output="screen", parameters=[params, sim],
             remappings=[("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")]),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="screen",
             parameters=[params, sim]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             output="screen", parameters=[sim, {"autostart": True, "node_names": nav_nodes}]),
    ]
    out = [gazebo, rsp, bridge, TimerAction(period=3.0, actions=[spawn]),
           TimerAction(period=6.0, actions=loc + nav)]
    if rviz:
        # top-down view framed on the building
        xs = [v for s in layout["spaces"] for v in (s["r"][0], s["r"][2])]
        ys = [v for s in layout["spaces"] for v in (s["r"][1], s["r"][3])]
        cfg = open(os.path.join(PKG, "rviz", "deonav.rviz")).read()
        cfg = cfg.replace("__CX__", f"{(min(xs) + max(xs)) / 2:.2f}").replace("__CY__", f"{(min(ys) + max(ys)) / 2:.2f}")
        cfg = cfg.replace("__SCALE__", f"{min(1100 / (max(xs) - min(xs) + 4), 650 / (max(ys) - min(ys) + 4)):.1f}")
        rv = os.path.join(tempfile.gettempdir(), f"deonav_{key}.rviz")
        open(rv, "w").write(cfg)
        out.append(Node(package="rviz2", executable="rviz2", output="screen", parameters=[sim], arguments=["-d", rv]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("env", default_value="S", description="environment: S, M or C"),
        DeclareLaunchArgument("gui", default_value="true", description="Gazebo GUI (false = headless server)"),
        DeclareLaunchArgument("rviz", default_value="true", description="start RViz"),
        DeclareLaunchArgument("robot", default_value="rover", description="rover (Robo Rover look) or box"),
        DeclareLaunchArgument("labels", default_value="true",
                              description="names of the spaces on the floor (false = plain floor colours)"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(PKG, "config", "nav2_params.yaml")),
        SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
        OpaqueFunction(function=setup),
    ])
