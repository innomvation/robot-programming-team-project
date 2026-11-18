"""물체 지도 모드(SCEN_SEMMAP=1) 에서 launch/scenario_launch.py 에 더하는 노드들 (11/18).

scenario_launch.py 는 이 모듈의 driver_args() 와 nodes() 만 부른다 (연결 지점 최소화).
  - Webots 드라이버: URDF 의 limo_sensors 플러그인을 limo_sensors_ekf.LimoSensorsEkf 로 바꾼 사본 (odom TF 끔) + PYTHONPATH
  - 고정 TF: base_link -> laser_link (0.103, z -0.034), base_link -> camera_mount -> camera_rotate -> camera_link (webots_ros2_limo robot_launch.py 와 같음)
  - robot_localization EKF (config/semmap/ekf.yaml): /odom + /imu -> odom -> base_link
  - map_server (벽만 지도) + AMCL (config/semmap/amcl.yaml, 처음 자세 없음) + lifecycle_manager
  - global_localizer (scripts/localize): 어디서 출발해도 위치 찾기
  - semantic_map_node: 물체 지도 (라이다 + 본체 깊이)
환경 변수: SEMMAP_DEPTH=0 (본체 카메라 안 씀), SEMMAP_LIDAR=0, SEMMAP_SAVE (물체 지도 저장 파일, 기본 /tmp/ts_semmap_objects.yaml — 시험마다 새로),
  SEMMAP_LOC_AUTOSTART (켜자마자 위치 찾기: scan|amcl, 비우면 /localize/start 를 기다림), SEMMAP_PARTICLES (AMCL 최대 입자 수),
  SEMMAP_SPIN_DEG (한 번 도는 양, 기본 360), SEMMAP_RVIZ=1 (RViz 로 물체 지도·스캔 보기).
"""
import math
import os
import subprocess
import sys

from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))


def static_map_yaml(S):
    out = os.path.join(S, 'worlds', 'generated')
    subprocess.run(['python3', os.path.join(S, 'scripts', 'localize', 'gen_static_map.py'), '--out', out], check=True, capture_output=True)
    return os.path.join(out, 'semmap_walls.yaml')


def driver_args(S):
    """robot_description 경로. 드라이버가 플러그인을 찾게 PYTHONPATH 를 launch 프로세스 환경에 더한다 (자식 프로세스가 물려받음)."""
    src = os.path.join(S, 'resource', 'limo_omx.urdf')
    txt = open(src).read().replace('webots_ros2_limo.limo_sensors.LimoSensors', 'limo_sensors_ekf.LimoSensorsEkf')
    dst = '/tmp/ts_semmap_limo_omx_%d.urdf' % os.getpid()
    open(dst, 'w').write(txt)
    os.environ['PYTHONPATH'] = HERE + os.pathsep + os.environ.get('PYTHONPATH', '')
    return dst


def nodes(S):
    cfg = os.path.join(S, 'config', 'semmap')
    walls = static_map_yaml(S)
    st = {'use_sim_time': True}
    out = []
    for name, args in (('semmap_laser_tf', ['--x', '0.103', '--z', '-0.034', '--frame-id', 'base_link', '--child-frame-id', 'laser_link']),
                       ('semmap_cam_mount_tf', ['--x', '0.066', '--y', '0.065', '--z', '0.03', '--frame-id', 'base_link', '--child-frame-id', 'camera_mount']),
                       ('semmap_cam_rot_tf', ['--frame-id', 'camera_mount', '--child-frame-id', 'camera_rotate']),
                       ('semmap_cam_link_tf', ['--x', '0.03', '--y', '-0.05', '--frame-id', 'camera_rotate', '--child-frame-id', 'camera_link'])):
        out.append(Node(package='tf2_ros', executable='static_transform_publisher', name=name, output='screen', arguments=args, parameters=[st]))
    out.append(Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
                    parameters=[os.path.join(cfg, 'ekf.yaml')]))
    amcl_yaml = os.path.join(cfg, 'amcl.yaml')
    amcl_over = {}
    if os.environ.get('SEMMAP_PARTICLES'):
        amcl_over['max_particles'] = int(os.environ['SEMMAP_PARTICLES'])
    backend = os.environ.get('SEMMAP_BACKEND', 'amcl')   # amcl (기본) | slam_map (slam_toolbox 지도 만들기) | slam_loc (slam_toolbox 위치 추정 모드, 비교용)
    if backend == 'furniture':
        # 11/18 (5) 벽 없는 시연장: AMCL·벽 지도 없이 가구(치마 직사각형) 기준 위치 찾기·고치기 (scripts/localize/furniture_localizer.py)
        out.append(Node(executable='python3', arguments=[os.path.join(S, 'scripts', 'localize', 'furniture_localizer.py')],
                        name='furniture_localizer', output='screen', parameters=[st]))
        out += _rest(S, cfg, '', st, localizer=False)
        return out
    if backend.startswith('slam'):
        out.append(slam_node(S, backend))
        # Jazzy slam_toolbox 는 lifecycle 노드 -> 켜 줘야 함 (bond 없음)
        out.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_slam', output='screen',
                        parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['slam_toolbox'], 'bond_timeout': 0.0}]))
        out += _rest(S, cfg, walls, st)
        return out
    out += [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[amcl_yaml, {'yaml_filename': walls}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', parameters=[amcl_yaml, amcl_over]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
             output='screen', parameters=[amcl_yaml]),
    ]
    out += _rest(S, cfg, walls, st)
    return out


def slam_node(S, backend):
    """slam_toolbox (비교 시험용). 지도 파일: SEMMAP_SLAM_MAP (확장자 없이, 기본 /tmp/ts_semmap_slam)."""
    import scenario_layout as L
    base = '/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_%s.yaml' % ('online_async' if backend == 'slam_map' else 'localization')
    p = {'use_sim_time': True, 'base_frame': 'base_link', 'odom_frame': 'odom', 'map_frame': 'map', 'scan_topic': '/scan',
         'min_laser_range': 0.12, 'max_laser_range': 8.0, 'resolution': 0.02, 'minimum_travel_distance': 0.2,
         'minimum_travel_heading': 0.3, 'transform_timeout': 0.3}
    if backend == 'slam_loc':
        hx, hy, hyaw = L.HOME
        p.update({'mode': 'localization', 'map_file_name': os.environ.get('SEMMAP_SLAM_MAP', '/tmp/ts_semmap_slam')})
        if os.environ.get('SEMMAP_SLAM_DOCK') == '1':
            p['map_start_at_dock'] = True       # 지도 만들 때 첫 자세에서 시작한다고 가정
        else:
            p['map_start_pose'] = [float(hx), float(hy), math.radians(hyaw)]
        exe = 'localization_slam_toolbox_node'
    else:
        p['mode'] = 'mapping'
        exe = 'async_slam_toolbox_node'
    return Node(package='slam_toolbox', executable=exe, name='slam_toolbox', output='screen', parameters=[base, p])


def _rest(S, cfg, walls, st, localizer=True):
    out = []
    if localizer:
        out.append(Node(executable='python3', arguments=[os.path.join(S, 'scripts', 'localize', 'global_localizer.py')],
                        name='global_localizer', output='screen',
                        parameters=[st, {'map_yaml': walls, 'autostart': os.environ.get('SEMMAP_LOC_AUTOSTART', ''),
                                         'spin_deg': float(os.environ.get('SEMMAP_SPIN_DEG', '360'))}]))
    save = os.environ.get('SEMMAP_SAVE', '/tmp/ts_semmap_objects_%s.yaml' % os.environ.get('ROS_DOMAIN_ID', '0'))
    if os.environ.get('SEMMAP_KEEP_SAVE') != '1' and os.path.exists(save):
        os.remove(save)
    out.append(Node(executable='python3', arguments=[os.path.join(HERE, 'semantic_map_node.py')], name='semantic_map', output='screen',
                    parameters=[st, {'objects_file': os.path.join(cfg, 'objects.yaml'), 'save_file': save, 'map_yaml': walls, 'obs_log': os.environ.get('SEMMAP_OBS_LOG', ''),
                                     'use_depth': os.environ.get('SEMMAP_DEPTH', '1') == '1',
                                     'use_lidar': os.environ.get('SEMMAP_LIDAR', '1') == '1'}]))
    if os.environ.get('SEMMAP_RVIZ') == '1':
        out.append(Node(package='rviz2', executable='rviz2', name='semmap_rviz', output='screen',
                        arguments=['-d', os.path.join(cfg, 'semmap.rviz')], parameters=[st]))
    return out
