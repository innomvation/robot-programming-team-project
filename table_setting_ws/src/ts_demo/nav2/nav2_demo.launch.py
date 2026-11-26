"""ts_demo Nav2 (Jazzy): 지도 서버·AMCL 없이 controller·planner·behavior·bt_navigator·waypoint_follower·collision_monitor 를 띄운다.

  ros2 launch ~/ts_demo/nav2/nav2_demo.launch.py                     # LIMO (ts_apps 컨테이너, 실행기와 같은 도메인)
  ros2 launch nav2_demo.launch.py use_sim_time:=true                 # 데스크탑 가짜 세상 (fake_ros_world.py 가 /clock)
  ros2 launch nav2_demo.launch.py use_composition:=false             # 노드를 따로 (디버그)

- map->odom 은 위치 추정 노드 ts_localizer.py 가 늘 낸다 (AMCL 자리, 부팅 때 Nav2 보다 먼저 켬: limo_jazzy.sh loc-up).
- 표준 입구 그대로: /goal_pose (RViz 2D Goal Pose, bt_navigator NavigateToPoseNavigator 가 받음), navigate_to_pose·
  navigate_through_poses·follow_waypoints 액션 (RViz Nav2 Goal·Nav2 패널), /initialpose 는 ts_localizer 가 받음.
- 메모리: 기본은 한 프로세스(component_container_isolated)에 모두 넣는다 (Nav2 bringup 의 use_composition 과 같은 방식).
- 바퀴로는 바로 안 보낸다: controller cmd_vel -> cmd_vel_nav -> collision_monitor -> /ts/nav2/cmd_vel -> ts_nav_bridge 문(또는 실행기가
  주행 중이면 실행기) 안전 검사 -> /cmd_vel.
"""
import os
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

HERE = os.path.dirname(os.path.realpath(__file__))
NODES = [  # (패키지, 플러그인, 이름, 실행 파일, cmd_vel 을 cmd_vel_nav 로)
    ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server', 'controller_server', True),
    ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server', 'planner_server', False),
    ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server', 'behavior_server', True),
    ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator', 'bt_navigator', False),
    ('nav2_waypoint_follower', 'nav2_waypoint_follower::WaypointFollower', 'waypoint_follower', 'waypoint_follower', False),
    ('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor', 'collision_monitor', 'collision_monitor', False),
]


def _params(params_file, use_sim_time):
    """params 파일에 use_sim_time 과 BT 절대 경로를 넣은 임시 파일 (Nav2 bringup 의 RewrittenYaml 과 같은 일)."""
    with open(params_file) as f:
        d = yaml.safe_load(f)

    def walk(x):
        if isinstance(x, dict):
            if 'ros__parameters' in x:
                x['ros__parameters']['use_sim_time'] = use_sim_time
            for v in x.values():
                walk(v)
    walk(d)
    d['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = os.path.join(HERE, 'bt', 'navigate_demo.xml')
    d['bt_navigator']['ros__parameters']['default_nav_through_poses_bt_xml'] = os.path.join(HERE, 'bt', 'navigate_through_poses_demo.xml')
    if 'docking_server' in d:   # 11/24: 도킹 대기 자리로 갈 때만 방향까지 맞추는 트리 (도착 기준 staging_goal_checker)
        d['docking_server']['ros__parameters']['navigator_bt_xml'] = os.path.join(HERE, 'bt', 'navigate_staging.xml')
    fd, path = tempfile.mkstemp(prefix='ts_nav2_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(d, f)
    return path


def _setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1')
    comp = LaunchConfiguration('use_composition').perform(context).lower() in ('true', '1')
    log_level = LaunchConfiguration('log_level').perform(context)
    p = _params(LaunchConfiguration('params_file').perform(context), use_sim_time)
    nodes = list(NODES)
    if LaunchConfiguration('with_docking').perform(context).lower() in ('true', '1'):
        # 11/24 리드: 식기함·식탁 옆에 붙는 마지막 접근을 Nav2 도킹 서버 (opennav_docking, 충전 없는 자리 SimpleNonChargingDock) 로 시험
        # 11/26 실물: 판 옆 3 cm 로 붙는 도킹의 마지막 구간을 collision_monitor Approach 가 '곧 닿음' 으로 보고 속도를 0 가까이 깎아
        # 'Timed out approaching dock' 이 났다 (0.3 s 로 줄여도 같음). Nav2 도킹은 자기 충돌 검사 (use_collision_detection, 도킹 자리
        # dock_collision_threshold 안은 빼고 검사) 를 가지고 있으므로, 도킹 명령은 collision_monitor 를 거치지 않고 바로 문(ts_nav_bridge)으로 보낸다.
        nodes.append(('opennav_docking', 'opennav_docking::DockingServer', 'docking_server', 'opennav_docking', '/ts/nav2/cmd_vel'))
    names = [n[2] for n in nodes]
    lm = {'autostart': True, 'node_names': names, 'bond_timeout': 10.0, 'use_sim_time': use_sim_time}

    def remap(nav):
        if isinstance(nav, str):
            return [('cmd_vel', nav)]
        return [('cmd_vel', 'cmd_vel_nav')] if nav else []
    extra = []
    if 'docking_server' in names:   # 11/25: 도킹 자리 찾기 (라이다 옆면 -> detected_dock_pose)
        with open(p) as f:        # 대기 거리는 도킹 설정 하나에서만 (11/25: 1.0 m 로 바꾼 뒤 노드가 0.7 로 계산해 30 cm 모자란 곳에 섬)
            stage = abs(float(yaml.safe_load(f)['docking_server']['ros__parameters']['nonchg']['staging_x_offset']))
        extra.append(ExecuteProcess(cmd=['python3', '-u', os.path.join(HERE, 'ts_dock_detector.py'), '--ros-args',
                                          '-p', 'use_sim_time:=%s' % ('true' if use_sim_time else 'false'),
                                          '-p', 'stage_m:=%.3f' % stage], output='screen'))
        # 가구 찾기 (11/25 리드: LIMO 혼자, 애매하면 다가가 다시 봄). BT 가 주문 시작 때 /ts/find_furniture 로 부른다
        extra.append(ExecuteProcess(cmd=['python3', '-u', os.path.join(HERE, 'ts_furniture_finder.py'), '--ros-args',
                                          '-p', 'use_sim_time:=%s' % ('true' if use_sim_time else 'false')], output='screen'))
    if comp:
        cn = [ComposableNode(package=pk, plugin=pl, name=nm, parameters=[p], remappings=remap(nav)) for pk, pl, nm, _, nav in nodes]
        cn.append(ComposableNode(package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
                                 name='lifecycle_manager_navigation', parameters=[lm]))
        return [ComposableNodeContainer(name='ts_nav2_container', namespace='', package='rclcpp_components',
                                        executable='component_container_isolated', composable_node_descriptions=cn,
                                        parameters=[{'use_sim_time': use_sim_time}], output='screen',
                                        # 컨테이너 전체 rcl 인자로도 params 파일: 컨트롤러·계획기 안에서 만드는 costmap 노드(local_costmap/local_costmap)는
                                        # ComposableNode parameters 로는 값을 못 받는다 (노드 이름별로 걸러짐)
                                        arguments=['--ros-args', '--log-level', log_level, '--params-file', p])] + extra
    out = [Node(package=pk, executable=ex, name=nm, parameters=[p], remappings=remap(nav), output='screen',
                arguments=['--ros-args', '--log-level', log_level]) for pk, _, nm, ex, nav in nodes]
    out.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
                    parameters=[lm], output='screen'))
    return out + extra


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(HERE, 'nav2_params.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_composition', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('with_docking', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
