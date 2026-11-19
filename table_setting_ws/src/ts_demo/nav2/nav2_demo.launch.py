"""ts_demo Nav2 (Jazzy): 지도 서버·AMCL 없이 controller·planner·behavior·bt_navigator·collision_monitor 만 띄운다.

  ros2 launch ~/ts_demo/nav2/nav2_demo.launch.py                     # LIMO (ts_apps 컨테이너, 실행기와 같은 도메인)
  ros2 launch nav2_demo.launch.py use_sim_time:=true                 # 데스크탑 가짜 세상 (fake_ros_world.py 가 /clock)
  ros2 launch nav2_demo.launch.py use_composition:=false             # 노드를 따로 (디버그)

- map->odom 은 실행기(nav2_client.py)가 가구로 고친 자세로 낸다. 실행기가 뜨기 전에는 costmap 이 TF 를 기다린다.
- 메모리: 기본은 한 프로세스(component_container_isolated)에 모두 넣는다 (Nav2 bringup 의 use_composition 과 같은 방식).
- 바퀴로는 바로 안 보낸다: controller cmd_vel -> cmd_vel_nav -> collision_monitor -> /ts/nav2/cmd_vel -> 실행기 안전 검사 -> /cmd_vel.
"""
import os
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

HERE = os.path.dirname(os.path.realpath(__file__))
NODES = [  # (패키지, 플러그인, 이름, 실행 파일, cmd_vel 을 cmd_vel_nav 로)
    ('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server', 'controller_server', True),
    ('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server', 'planner_server', False),
    ('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server', 'behavior_server', True),
    ('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator', 'bt_navigator', False),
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
    fd, path = tempfile.mkstemp(prefix='ts_nav2_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(d, f)
    return path


def _setup(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1')
    comp = LaunchConfiguration('use_composition').perform(context).lower() in ('true', '1')
    log_level = LaunchConfiguration('log_level').perform(context)
    p = _params(LaunchConfiguration('params_file').perform(context), use_sim_time)
    names = [n[2] for n in NODES]
    lm = {'autostart': True, 'node_names': names, 'bond_timeout': 10.0, 'use_sim_time': use_sim_time}

    def remap(nav):
        return [('cmd_vel', 'cmd_vel_nav')] if nav else []
    if comp:
        cn = [ComposableNode(package=pk, plugin=pl, name=nm, parameters=[p], remappings=remap(nav)) for pk, pl, nm, _, nav in NODES]
        cn.append(ComposableNode(package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
                                 name='lifecycle_manager_navigation', parameters=[lm]))
        return [ComposableNodeContainer(name='ts_nav2_container', namespace='', package='rclcpp_components',
                                        executable='component_container_isolated', composable_node_descriptions=cn,
                                        parameters=[{'use_sim_time': use_sim_time}], output='screen',
                                        # 컨테이너 전체 rcl 인자로도 params 파일: 컨트롤러·계획기 안에서 만드는 costmap 노드(local_costmap/local_costmap)는
                                        # ComposableNode parameters 로는 값을 못 받는다 (노드 이름별로 걸러짐)
                                        arguments=['--ros-args', '--log-level', log_level, '--params-file', p])]
    out = [Node(package=pk, executable=ex, name=nm, parameters=[p], remappings=remap(nav), output='screen',
                arguments=['--ros-args', '--log-level', log_level]) for pk, _, nm, ex, nav in NODES]
    out.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
                    parameters=[lm], output='screen'))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(HERE, 'nav2_params.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_composition', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=_setup),
    ])
