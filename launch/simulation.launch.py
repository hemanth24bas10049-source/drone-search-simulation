from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():

    package_dir = get_package_share_directory('drone_search_sim')

    world_file = os.path.join(
        package_dir,
        'worlds',
        'search_world.sdf'
    )

    models_dir = os.path.join(
        package_dir,
        'models'
    )

    gazebo_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=models_dir + ':' + os.environ.get(
            'GZ_SIM_RESOURCE_PATH',
            ''
        )
    )

    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-s', world_file],
        output='screen'
    )
    unpause = TimerAction(
        period=2.0,
        actions=[
            ExecuteProcess(
                cmd=[
                     'gz', 'service',
                     '-s', '/world/search_world/control',
                     '--reqtype', 'gz.msgs.WorldControl',
                     '--reptype', 'gz.msgs.Boolean',
                     '--timeout', '2000',
                     '--req', 'pause: false'
                ],
                output='screen'
            )
        ]
    )
    # ============================================================
    # ROS <-> Gazebo bridges
    # ============================================================

    imu_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/world/search_world/model/search_drone/link/base_link/sensor/imu/imu@sensor_msgs/msg/Imu[gz.msgs.IMU'
        ],
        output='screen'
    )

    lidar_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/world/search_world/model/search_drone/link/lidar_link/sensor/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        ],
        output='screen'
    )

    rgb_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/world/search_world/model/search_drone/link/camera_link/sensor/rgb_camera/image@sensor_msgs/msg/Image[gz.msgs.Image'
        ],
        output='screen'
    )

    thermal_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/thermal_camera@sensor_msgs/msg/Image[gz.msgs.Image'
        ],
        output='screen'
    )
    odometry_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/model/search_drone/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry'
        ],
        output='screen'
    )

    uwb_pose_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/model/search_drone/pose@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V'
        ],
        output='screen'
    )

    flight_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/search_drone/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist'
        ],
        output='screen'
    )

    # ============================================================
    # Standardized sensor relay nodes
    # ============================================================

    imu_relay = Node(
        package='drone_search_sim',
        executable='imu_relay.py',
        output='screen'
    )

    lidar_relay = Node(
        package='drone_search_sim',
        executable='lidar_relay.py',
        output='screen'
    )

    rgb_camera_relay = Node(
        package='drone_search_sim',
        executable='rgb_camera_relay.py',
        output='screen'
    )

    thermal_camera_relay = Node(
        package='drone_search_sim',
        executable='thermal_camera_relay.py',
        output='screen'
    )

    odometry_relay = Node(
        package='drone_search_sim',
        executable='odometry_relay.py',
        output='screen'
    )

    # ============================================================
    # Custom sensor / system nodes
    # ============================================================

    uwb_range = Node(
        package='drone_search_sim',
        executable='uwb_range.py',
        output='screen'
    )

    co2_sensor = Node(
        package='drone_search_sim',
        executable='co2_sensor.py',
        output='screen'
    )

    mimo_radar = Node(
        package='drone_search_sim',
        executable='mimo_radar.py',
        output='screen'
    )

    communication_status = Node(
        package='drone_search_sim',
        executable='communication_status.py',
        output='screen'
    )

    flight_interface = Node(
        package='drone_search_sim',
        executable='flight_interface.py',
        output='screen'
    )

    return LaunchDescription([

        # Environment
        gazebo_resource_path,

        # Gazebo
        gazebo,
        unpause,

        # Bridges
        imu_bridge,
        lidar_bridge,
        rgb_bridge,
        thermal_bridge,
        odometry_bridge,
        uwb_pose_bridge,
        flight_bridge,

        # Relay nodes
        imu_relay,
        lidar_relay,
        rgb_camera_relay,
        thermal_camera_relay,
        odometry_relay,

        # Custom sensor/system nodes
        uwb_range,
        co2_sensor,
        mimo_radar,
        communication_status,
        flight_interface,
    ])
