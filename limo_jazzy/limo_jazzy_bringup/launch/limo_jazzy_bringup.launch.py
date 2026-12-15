"""LIMO PRO 바퀴·센서를 ROS 2 Jazzy 컨테이너 안에서 켠다 (호스트 Humble `ros2 launch wego teleop_launch.py viz:=true` 대신).

목표는 호스트에서 잰 것과 **같은 노드 이름·토픽·frame_id·주기**:
  /limo/limo_base                -> /odom 50 Hz (odom->base_link), /imu 100 Hz (imu_link), /limo_status, <- /cmd_vel
  /ydlidar_ros2_driver_node      -> /scan 10 Hz BEST_EFFORT, laser_link, ±110°
  /camera/camera (astra_stereo_u3) -> /camera/color/image_raw, /camera/depth/image_raw, depth/points (registration 끔, 호스트 기본)
  /ekf_filter_node_odom          -> /odometry/filtered 30 Hz + odom->base_link TF
  /limo/robot_state_publisher    -> base_link, laser_link, imu_link, 바퀴 (LIMO 에서 쓰던 URDF 그대로)
                                    관절·URDF 토픽은 /limo/joint_states·/limo/robot_description (팔의 /joint_states·/robot_description 과 안 겹치게).
                                    /tf·/tf_static 은 팔과 같은 것을 쓴다 (프레임 이름이 안 겹침: LIMO base_link.. / 팔 world·link0..7)
  /rosbridge_websocket           -> 포트 9091 (호스트 본체용 rosbridge 와 같은 포트)
값은 2026-11-19 호스트 원본 기준 (limo_jazzy/host_ref/2026-11-19/SUMMARY.md). 실물에서만 확인되는 것은 docs/setup/limo_jazzy_port.md 7절.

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
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
        # limo_base 는 "/dev/" + port_name 을 열고, 이름에 "tty" 가 있어야 연다. 호스트: port_name=ttylimo (udev -> ttyTHS1, 460800 은 소스 고정). 컨테이너에는 ttyTHS1 로 넘김
        DeclareLaunchArgument('base_port', default_value='ttyTHS1', description='/dev 아래 이름 (호스트 udev ttylimo 와 같은 장치)'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('lidar_params', default_value=os.path.join(share, 'config', 'ydlidar_limo.yaml')),
        DeclareLaunchArgument('camera', default_value='true'),
        # 메모리 절약: false 면 카메라 점구름(색 포함)을 끈다 (호스트 기본은 켬). 이미지 토픽은 그대로
        DeclareLaunchArgument('camera_pointcloud', default_value='false'),   # 12/15 리드: 몸통 카메라는 컬러만 (점구름 받는 노드 0 개)
        DeclareLaunchArgument('camera_depth', default_value='false', description='깊이 (12/15: 받는 노드 0 개라 끔. 깊이 도구 쓸 때 true)'),
        DeclareLaunchArgument('camera_ir', default_value='false', description='적외선 (12/15: 끔)'),
        DeclareLaunchArgument('camera_color_fps', default_value='10', description='컬러 fps (12/15: 30 -> 10, 식기함·식탁 YOLO 용)'),
        DeclareLaunchArgument('ekf', default_value='true'),
        DeclareLaunchArgument('ekf_params', default_value=os.path.join(share, 'config', 'ekf.yaml')),
        DeclareLaunchArgument('rsp', default_value='true', description='robot_state_publisher'),
        DeclareLaunchArgument('camera_tf', default_value='true', description='base_link->camera_mount->camera_rotate->camera_link'),
        DeclareLaunchArgument('arm_tf', default_value='true', description='base_link->world (OMX-F 뿌리)로 팔 TF 를 한 나무로. 확인 필요: 장착 위치 (arm_z 0.06 m 는 시뮬 추정값)'),
        # base_link 기준 팔 뿌리 위치. 시뮬 LimoOmx.proto armMount (0, 0, 0.06) — 높이는 추정. 확인 필요: 실물 줄자
        DeclareLaunchArgument('arm_x', default_value='0.0'),
        DeclareLaunchArgument('arm_y', default_value='0.0'),
        DeclareLaunchArgument('arm_z', default_value='0.06'),   # 확인 필요: 시뮬레이션 추정값 (실측 전)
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

    # 3) Orbbec: 호스트 teleop_launch.py 와 같은 astra_stereo_u3.launch.py, 인자 없이 기본값 (호스트도 인자 없음):
    #    색 640x480 MJPG, depth_registration=false, camera_name=camera. 12/15 리드: 기본은 컬러만 10 fps (깊이·적외선·점구름 끔).
    #    예전처럼 다 켜려면 camera_depth:=true camera_ir:=true camera_pointcloud:=true camera_color_fps:=30
    camera = GroupAction(condition=IfCondition(LC('camera')), actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('orbbec_camera'), 'launch', 'astra_stereo_u3.launch.py'])),
            launch_arguments={
                'enable_point_cloud': LC('camera_pointcloud'),
                'enable_colored_point_cloud': LC('camera_pointcloud'),
                'enable_depth': LC('camera_depth'),
                'enable_ir': LC('camera_ir'),
                'color_fps': LC('camera_color_fps'),
            }.items(),
        ),
    ])

    # 4) 카메라 받침 TF: 호스트 wego camera_tilt_launch.py (degree:=0) 와 같은 프레임 이름.
    #    호스트 camera_tilt_launch.py 값 그대로 (degree 기본 0 -> rotate 는 0).
    camera_tf = GroupAction(condition=IfCondition(LC('camera_tf')), actions=[
        Node(package='tf2_ros', executable='static_transform_publisher', name=name, output='log',
             arguments=['--x', x, '--y', y, '--z', z, '--frame-id', parent, '--child-frame-id', child])
        for name, x, y, z, parent, child in [
            ('base_link_to_camera_mount', '0.2', '0.1', '0.06', 'base_link', 'camera_mount'),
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
        package='robot_localization', executable='ekf_node', name='ekf_filter_node_odom', output='screen',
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

    # 8) rosbridge 9091 (Jazzy apt ros-jazzy-rosbridge-server 2.7.x). 허용 목록 = config/rosbridge_9091.yaml
    #    (보내기는 우리 명령 토픽만, /cmd_vel 막음, 받기는 넓게, 서비스·액션·파라미터 막음).
    #    LIMO 에서는 limo_jazzy.sh 가 rosbridge:=false 로 켜고 같은 yaml 로 따로 켠다 (rb-up, 이미지 다시 빌드 없이 바꾸려고)
    rosbridge = GroupAction(condition=IfCondition(LC('rosbridge')), actions=[
        Node(
            package='rosbridge_server', executable='rosbridge_websocket', name='rosbridge_websocket',
            output='screen',
            parameters=[os.path.join(share, 'config', 'rosbridge_9091.yaml'), {'port': LC('rosbridge_port')}],
        ),
    ])

    return LaunchDescription(args + [
        LogInfo(msg=['limo_jazzy_bringup: base_port=/dev/', LC('base_port'), ' rosbridge_port=', LC('rosbridge_port')]),
        limo_base, lidar, camera, camera_tf, arm_tf, ekf, rsp, jsp, rosbridge,
    ])
