import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, EmitEvent, LogInfo
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, AndSubstitution
from launch_ros.actions import Node, LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
import xacro

def generate_launch_description():
    pkg_path = os.path.expanduser('~/Music/Gazebo-learning/src/my_robot_project')
    default_world_file = os.path.join(pkg_path, 'world', 'indoor_world.sdf')
    xacro_file = os.path.join(pkg_path, 'description', 'robot.urdf.xacro')
    rviz_config_file = os.path.join(pkg_path, 'rviz', 'robot_slam.rviz')
    slam_config_file = os.path.join(pkg_path, 'config', 'slam_toolbox_params.yaml')

    # Launch Configurations
    world_file = LaunchConfiguration('world')
    x_start = LaunchConfiguration('x_start')
    y_start = LaunchConfiguration('y_start')
    z_start = LaunchConfiguration('z_start')
    yaw_start = LaunchConfiguration('yaw_start')
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam = LaunchConfiguration('slam')
    rviz = LaunchConfiguration('rviz')

    # Arguments
    declare_world_cmd = DeclareLaunchArgument(
        'world', default_value=default_world_file,
        description='Full path to Gazebo world SDF file'
    )
    declare_x_start = DeclareLaunchArgument(
        'x_start', default_value='-4.5',
        description='Initial Robot X position (Green circle corner)'
    )
    declare_y_start = DeclareLaunchArgument(
        'y_start', default_value='-3.8',
        description='Initial Robot Y position (Green circle corner)'
    )
    declare_z_start = DeclareLaunchArgument(
        'z_start', default_value='0.1',
        description='Initial Robot Z position'
    )
    declare_yaw_start = DeclareLaunchArgument(
        'yaw_start', default_value='0.0',
        description='Initial Robot Yaw angle in radians'
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation clock from Gazebo'
    )
    declare_slam = DeclareLaunchArgument(
        'slam', default_value='true',
        description='Launch SLAM Toolbox for online mapping and map display in RViz'
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Launch RViz2 with preconfigured SLAM and sensor displays'
    )

    # Process Xacro URDF
    robot_description_config = xacro.process_file(xacro_file)
    robot_urdf = robot_description_config.toxml()

    # Robot State Publisher (Publishes robot TF tree)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_urdf},
            {'use_sim_time': use_sim_time}
        ]
    )

    # Gazebo Harmonic
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen'
    )

    # Spawn Robot Entity in Gazebo
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'my_autonomous_robot',
            '-topic', 'robot_description',
            '-x', x_start,
            '-y', y_start,
            '-z', z_start,
            '-Y', yaw_start
        ],
        output='screen'
    )

    # ROS 2 <-> Gazebo Bridge (LiDAR, Camera, IMU, Ultrasonic, Odom, TF, Clock, Cmd_Vel, Joints)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            # Horloge & Contrôle
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            # Odométrie et TF
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            # Capteur 1: LiDAR 2D
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            # Capteur 2: Caméra RGB-D (Image, Infos, Profondeur, Nuage de points 3D)
            '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            # Capteur 3: Centrale inertielle (IMU)
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            # Capteur 4: Télémètre Ultrasons avant
            '/ultrasonic/front@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        ],
        output='screen'
    )

    # SLAM Toolbox Node (Online Asynchronous Mapping)
    slam_node = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        namespace='',
        parameters=[
            slam_config_file,
            {'use_sim_time': use_sim_time}
        ],
        condition=IfCondition(slam)
    )

    configure_slam = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam_node),
            transition_id=Transition.TRANSITION_CONFIGURE
        ),
        condition=IfCondition(slam)
    )

    activate_slam = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam_node,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                LogInfo(msg="[SLAM] Activating SLAM Toolbox node..."),
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(slam_node),
                    transition_id=Transition.TRANSITION_ACTIVATE
                ))
            ]
        ),
        condition=IfCondition(slam)
    )

    # RViz 2 avec configuration complète
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(rviz)
    )

    return LaunchDescription([
        declare_world_cmd,
        declare_x_start,
        declare_y_start,
        declare_z_start,
        declare_yaw_start,
        declare_use_sim_time,
        declare_slam,
        declare_rviz,
        robot_state_publisher,
        gazebo,
        spawn_entity,
        bridge,
        slam_node,
        configure_slam,
        activate_slam,
        rviz2
    ])