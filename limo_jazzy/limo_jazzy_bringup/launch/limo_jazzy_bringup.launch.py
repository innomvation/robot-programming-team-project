"""LIMO PRO 바퀴·센서를 ROS 2 Jazzy 컨테이너 안에서 켠다 (호스트 Humble `ros2 launch wego teleop_launch.py viz:=true` 대신).

목표는 호스트에서 잰 것과 **같은 노드 이름·토픽·frame_id·주기**:
  /limo/limo_base                -> /odom 50 Hz (odom->base_link), /imu 100 Hz (imu_link), /limo_status, <- /cmd_vel
  /ydlidar_ros2_driver_node      -> /scan 10 Hz BEST_EFFORT, laser_link, ±110°
  /camera/camera (Orbbec DaBai)  -> /camera/color/image_raw, /camera/depth/image_raw (색에 맞춤), depth_registered/points
  /ekf_filter_node               -> /odometry/filtered 30 Hz + odom->base_link TF
  /limo/robot_state_publisher    -> base_link, laser_link, imu_link, 바퀴 (LIMO 에서 쓰던 URDF 그대로)
                                    관절·URDF 토픽은 /limo/joint_states·/limo/robot_description (팔의 /joint_states·/robot_description 과 안 겹치게).
                                    /tf·/tf_static 은 팔과 같은 것을 쓴다 (프레임 이름이 안 겹침: LIMO base_link.. / 팔 world·link0..7)
  /rosbridge_websocket           -> 포트 9091 (호스트 본체용 rosbridge 와 같은 포트)
"확인 필요" 표시는 LIMO 호스트의 wego 원본을 읽고 맞춰야 하는 값 (docs/setup/limo_jazzy_port.md).

예:
  ros2 launch limo_jazzy_bringup limo_jazzy_bringup.launch.py
  ros2 launch limo_jazzy_bringup limo_jazzy_bringup.launch.py camera:=false rosbridge:=false   # 바퀴·라이다만
  ros2 launch limo_jazzy_bringup limo_jazzy_bringup.launch.py base_port:=../tmp/ttyLIMO_FAKE lidar:=false camera:=false  # 가짜 MCU 시험
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = get_package_share_directory('limo_jazzy_bringup')
    with open(os.path.join(share, 'urdf', 'limo_four_diff_wego.urdf')) as f:
        robot_description = f.read()

    LC = LaunchConfiguration
    args = [
        DeclareLaunchArgument('base', default_value='true', description='limo_base (바퀴·IMU 직렬)'),
        # limo_base 는 "/dev/" + port_name 을 열고, 이름에 "tty" 가 있어야 연다. 확인 필요: wego 가 주는 값 (Orin Nano UART = ttyTHS1 로 추정)
        DeclareLaunchArgument('base_port', default_value='ttyTHS1', description='/dev 아래 이름'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_params', default_value=os.path.join(share, 'config', 'ydlidar_limo.yaml')),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('ekf', default_value='true'),
        DeclareLaunchArgument('ekf_params', default_value=os.path.join(share, 'config', 'ekf.yaml')),
        DeclareLaunchArgument('rsp', default_value='true', description='robot_state_publisher'),
        DeclareLaunchArgument('camera_tf', default_value='true', description='base_link->camera_mount->camera_rotate->camera_link'),
        DeclareLaunchArgument('arm_tf', default_value='false', description='base_link->world (OMX-F 뿌리). 확인 필요: 장착 위치'),
        # base_link 기준 팔 뿌리 위치. 시뮬 LimoOmx.proto armMount (0, 0, 0.06) — 높이는 추정. 확인 필요: 실물 줄자
        DeclareLaunchArgument('arm_x', default_value='0.0'),
        DeclareLaunchArgument('arm_y', default_value='0.0'),
        DeclareLaunchArgument('arm_z', default_value='0.06'),
        DeclareLaunchArgument('rosbridge', default_value='true'),
        DeclareLaunchArgument('rosbridge_port', default_value='9091'),
    ]

    # 1) 바퀴·IMU. 토픽은 소스 안에서 절대 이름(/odom /imu /cmd_vel /limo_status)이라 namespace 는 노드 이름에만 붙는다.
    limo_base = Node(
        package='limo_base', executable='limo_base', name='limo_base', namespace='limo',
        output='screen', emulate_tty=True, condition=IfCondition(LC('base')),
        parameters=[{
            'port_name': LC('base_port'),
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'pub_odom_tf': False,       # odom->base_link 는 EKF 가 낸다 (호스트와 같게). 확인 필요: wego 값
            'use_mcnamu': False,
            'control_rate': 50,
        }],
    )

    # 2) 라이다. 원본 launch 는 LifecycleNode 로 감싸지만 노드는 일반 rclcpp::Node 라 Node 로 충분.
    #    원본의 base_link->laser_frame 정적 TF 는 넣지 않는다: frame 은 laser_link 이고 URDF(laser_joint)가 낸다.
    lidar = Node(
        package='ydlidar_ros2_driver', executable='ydlidar_ros2_driver_node', name='ydlidar_ros2_driver_node',
        output='screen', emulate_tty=True, condition=IfCondition(LC('lidar')),
        parameters=[LC('lidar_params')],
        # 장치를 못 열면 "Unknown error" 를 찍고 정상 종료(코드 0)한다 -> 라이다 USB 가 늦게 잡혀도 다시 시도
        respawn=True, respawn_delay=3.0,
    )

    # 3) Orbbec DaBai (OrbbecSDK_ROS2 v1.5.8 = LIMO 와 같은 판, dabai.launch.py -> /camera/camera).
    #    실측: 색 640x480 rgb8 ~30 Hz, 깊이는 하드웨어로 색에 맞춤(frame = camera_color_optical_frame), IR 640x400.
    #    확인 필요: wego 가 쓰는 orbbec launch 파일·인자 (DaBai DC1 인지, 해상도·fps·point cloud 설정).
    camera = GroupAction(condition=IfCondition(LC('camera')), actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('orbbec_camera'), 'launch', 'dabai.launch.py'])),
            launch_arguments={
                'camera_name': 'camera',
                'depth_registration': 'true',
                'enable_point_cloud': 'true',
                'enable_colored_point_cloud': 'true',
                'color_width': '640', 'color_height': '480', 'color_fps': '30',
                # 깊이 원본 640x400 -> 색에 맞추면 640x480 으로 나옴 (실측 /camera/depth/image_raw 640x480). 확인 필요
                'depth_width': '640', 'depth_height': '400', 'depth_fps': '30',
                'ir_width': '640', 'ir_height': '400', 'ir_fps': '30',
            }.items(),
        ),
    ])

    # 4) 카메라 받침 TF: 호스트 wego camera_tilt_launch.py (degree:=0) 와 같은 프레임 이름.
    #    값은 webots_ros2_limo 커밋 68d4fc0 주석의 "로봇 자체 값" camera_link = (0.2, 0.1, 0.06) 만 알고 마디별 값은 모른다
    #    -> 지금은 시뮬에서 쓴 값. 확인 필요: LIMO 에서 camera_tilt_launch.py 를 읽고 그대로 옮긴다.
    camera_tf = GroupAction(condition=IfCondition(LC('camera_tf')), actions=[
        Node(package='tf2_ros', executable='static_transform_publisher', name=name, output='log',
             arguments=['--x', x, '--y', y, '--z', z, '--frame-id', parent, '--child-frame-id', child])
        for name, x, y, z, parent, child in [
            ('base_link_to_camera_mount', '0.066', '0.065', '0.03', 'base_link', 'camera_mount'),
            ('camera_mount_to_roate', '0.0', '0.0', '0.0', 'camera_mount', 'camera_rotate'),
            ('rotate_to_camera_link', '0.03', '-0.05', '0.0', 'camera_rotate', 'camera_link'),
        ]
    ])

    # 5) 팔을 같은 TF 나무에 붙이기 (선택). OMX-F URDF 뿌리 = world (open_manipulator_description omx_f.urdf.xacro).
    arm_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='base_link_to_arm_world', output='log',
        condition=IfCondition(LC('arm_tf')),
        arguments=['--x', LC('arm_x'), '--y', LC('arm_y'), '--z', LC('arm_z'), '--frame-id', 'base_link', '--child-frame-id', 'world'],
    )

    # 6) EKF
    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
        condition=IfCondition(LC('ekf')), parameters=[LC('ekf_params')],
    )

    # 7) URDF. 팔 컨테이너(open_manipulator)도 /joint_states·/robot_description·robot_state_publisher 를 쓰므로 (도메인 0 같은 그래프)
    #    LIMO 쪽은 namespace limo 에 둔다 -> /limo/joint_states, /limo/robot_description, /limo/robot_state_publisher.
    #    두 나무는 /tf 에서 arm_tf (base_link->world) 정적 TF 하나로 잇는다.
    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
        namespace='limo', output='log', condition=IfCondition(LC('rsp')),
        parameters=[{'robot_description': robot_description}],
    )
    # 호스트도 바퀴 관절 0 을 10 Hz 로 냈다 (limo_sensors.py README: "the robot publishes zeros at 10 Hz").
    jsp = Node(
        package='joint_state_publisher', executable='joint_state_publisher', name='joint_state_publisher',
        namespace='limo', output='log', condition=IfCondition(LC('rsp')), parameters=[{'rate': 10}],
    )

    # 8) rosbridge (Jazzy apt ros-jazzy-rosbridge-server 2.x)
    rosbridge = GroupAction(condition=IfCondition(LC('rosbridge')), actions=[
        IncludeLaunchDescription(
            # FindPackageShare: rosbridge:=false 일 때 rosbridge_server 가 없어도 launch 가 뜨게 (바로 찾지 않음)
            AnyLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('rosbridge_server'), 'launch', 'rosbridge_websocket_launch.xml'])),
            launch_arguments={'port': LC('rosbridge_port')}.items(),
        ),
    ])

    return LaunchDescription(args + [
        LogInfo(msg=['limo_jazzy_bringup: base_port=/dev/', LC('base_port'), ' rosbridge_port=', LC('rosbridge_port')]),
        limo_base, lidar, camera, camera_tf, arm_tf, ekf, rsp, jsp, rosbridge,
    ])
