from os.path import join
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                             TimerAction, GroupAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('basic_dif_bot_description')

    use_ros2_control = LaunchConfiguration('use_ros2_control', default='true')
    use_sim_time     = LaunchConfiguration('use_sim_time',     default='true')
    world            = LaunchConfiguration('world',
                           default=join(pkg, 'worlds', 'my_world.sdf'))

    robot_description = Command([
        'xacro ', join(pkg, 'urdf', 'robot_gz.urdf.xacro'),
        ' use_ros2_control:=', use_ros2_control
    ])

    # ── 1. Robot State Publisher ──────────────────────────────────────────
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(robot_description, value_type=str),
            'use_sim_time': True
        }]
    )

    # ── 2. Gazebo ─────────────────────────────────────────────────────────
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            join(get_package_share_directory('ros_gz_sim'),
                 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': [world, ' -r']}.items()
    )

    # ── 3. Clock bridge — PRIMERO, nodo separado ──────────────────────────
    # ── 3. Clock bridge con QoS TRANSIENT_LOCAL ───────────────────────────
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        parameters=[
            {'use_sim_time': False},
            {'qos_overrides./clock.publisher.durability': 'transient_local'},
            {'qos_overrides./clock.publisher.reliability': 'reliable'},
        ],
    output='screen'
)

    # ── 4. Spawn robot ────────────────────────────────────────────────────
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', '/robot_description',
                   '-name', 'dif_bot', '-z', '0.25']
    )

    # ── 5. Sensor bridge ─────────────────────────────────────────────────
    sensor_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='sensor_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/camera/depth/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/depth/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/camera/depth/image_raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # ── 6. Controladores ros2_control ────────────────────────────────────
    load_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster',
                   '--controller-manager', '/controller_manager'],
        output='screen'
    )

    load_diff = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller',
                   '--controller-manager', '/controller_manager'],
        output='screen'
    )

    # ── 7. EKF — arranca DESPUÉS de que el clock lleva 3 s publicando ────
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            join(pkg, 'config', 'ekf.yaml'),
            {'use_sim_time': True}
        ],
        remappings=[('odometry/filtered', '/odometry/filtered')]
    )

    # ── 8. SLAM Toolbox — arranca al final ───────────────────────────────
    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            join(pkg, 'config', 'slam_toolbox_params.yaml'),
            {'use_sim_time': True}
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_ros2_control', default_value='true'),
        DeclareLaunchArgument('use_sim_time',     default_value='true'),
        DeclareLaunchArgument('world',
            default_value=join(pkg, 'worlds', 'my_world.sdf')),

        # Orden estricto con delays
        gz,                                          # t=0  Gazebo arranca
        clock_bridge,                                # t=0  clock bridge inmediato
        rsp,                                         # t=0  RSP no necesita clock

        TimerAction(period=3.0,  actions=[spawn]),         # t=3  robot en GZ
        TimerAction(period=5.0,  actions=[sensor_bridge]), # t=5  sensores
        TimerAction(period=6.0,  actions=[load_jsb]),      # t=6  JSB
        TimerAction(period=8.0,  actions=[load_diff]),     # t=8  diff_drive
        TimerAction(period=12.0, actions=[ekf]),           # t=12 EKF (clock ya estable)
        TimerAction(period=16.0, actions=[slam]),          # t=16 SLAM (TF ya existe)
    ])