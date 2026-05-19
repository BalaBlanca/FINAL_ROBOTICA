from os.path import join
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg = get_package_share_directory('basic_dif_bot_description')

    use_ros2_control = LaunchConfiguration('use_ros2_control', default='true')
    world = LaunchConfiguration('world', default=join(pkg, 'worlds', 'my_world.sdf'))

    robot_description = Command([
        'xacro ', join(pkg, 'urdf', 'robot_gz.urdf.xacro'),
        ' use_ros2_control:=', use_ros2_control
    ])

    # 1. Robot State Publisher — con use_sim_time
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(robot_description, value_type=str),
            'use_sim_time': True
        }]
    )

    # 2. Gazebo — arranca con simulación en play (-r)
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': [world, ' -r']}.items()
    )

    # 3. Clock bridge — PRIMERO, sin use_sim_time (él ES la fuente del clock)
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        parameters=[{'use_sim_time': False}],
        output='screen'
    )

    # 4. Spawn robot
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', '/robot_description', '-name', 'dif_bot', '-z', '0.25']
    )

    # 5. Sensor bridge — con use_sim_time para sincronizar timestamps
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

    # 6. Controladores
    load_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    load_diff = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    # 7. Traductor de Velocidades (Twist Stamper)
    twist_stamper_node = Node(
        package='twist_stamper',
        executable='twist_stamper',
        name='twist_stamper',
        parameters=[{'use_sim_time': True}], # ¡Sincronizado con Gazebo!
        remappings=[
            ('cmd_vel_in', '/cmd_vel'),
            ('cmd_vel_out', '/diff_drive_controller/cmd_vel')
        ],
        output='screen'
    )

    # 8. SLAM Toolbox — sin EKF, solo necesita odom→base_link del diff_drive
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
        DeclareLaunchArgument('world', default_value=join(pkg, 'worlds', 'my_world.sdf')),

        gz,                                           # t=0
        clock_bridge,                                 # t=0
        rsp,                                          # t=0

        TimerAction(period=3.0,  actions=[spawn]),
        TimerAction(period=5.0,  actions=[sensor_bridge]),
        TimerAction(period=7.0,  actions=[load_jsb]),
        TimerAction(period=9.0,  actions=[load_diff]),
        TimerAction(period=11.0, actions=[twist_stamper_node]), # Arranca el traductor en automático
        #TimerAction(period=12.0, actions=[ekf]),     # SLAM al final, sin EKF
        #TimerAction(period=14.0, actions=[slam]),     # Lo ejecutamos MANUALMENTE
    ])