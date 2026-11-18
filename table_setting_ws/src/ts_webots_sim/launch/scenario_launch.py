# 11/18 새 시나리오용: test_launch.py 와 같지만 월드 경로를 그대로 받고 Webots 포트를 고를 수 있다 (WEBOTS_PORT, 기본 1234).
import math
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection
S = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..'))

# WebotsLauncher 는 월드를 /tmp 의 무작위 이름으로 복사해 연다 -> 창 배치 파일(.이름.wbproj)을 미리 둘 수 없다.
# 그래서 복사본 이름을 고정하고, 3D 화면만 크게(장면 트리·편집기 숨김, 손목 카메라 화면 숨김) 보이는 배치 파일을 같이 쓴다.
import webots_ros2_driver.webots_launcher as _wl  # noqa: E402
import types  # noqa: E402
_COPY = os.environ.get('SCEN_WORLD_COPY', '/tmp/ts_scenario_2seat_ros.wbt')
_wl.tempfile = types.SimpleNamespace(NamedTemporaryFile=lambda **kw: open(_COPY, 'w+'))
_proj = os.path.join(os.path.dirname(_COPY), '.' + os.path.basename(_COPY)[:-4] + '.wbproj')
open(_proj, 'w').write('''Webots Project File version R2025a
perspectives: 000000ff00000000fd00000002000000010000011c000002eafc0200000001fb0000001400540065007800740045006400690074006f00720000000017000002ea0000003f00ffffff00000003000003a3000000d9fc0100000001fb0000001a0043006f006e0073006f006c00650041006c006c0041006c006c0000000000000003a30000006900ffffff00000285000002ea00000001000000020000000100000008fc00000000
simulationViewPerspectives: 000000ff000000010000000200000000000007000100000002010000000100
sceneTreePerspectives: 000000ff0000000100000003000001e1000000cd000000000100000002010000000200
maximizedDockId: -1
centralWidgetVisible: 1
orthographicViewHeight: 1
textFiles: -1
consoles: Console:All:All
renderingDevicePerspectives: LIMO:wrist_camera;0;0.601563;0;0
''')


# 창을 최소화한 채로 띄우기 (11/18 리드: 화면에 안 뜨게, 렌더링은 켜 둠 -> 영상은 그대로). SCEN_MINIMIZE=0 이면 보통 창
if os.environ.get('SCEN_MINIMIZE', '1') == '1':
    _CS = _wl._ConditionalSubstitution

    def _cond(condition=None, false_value='', true_value=''):
        if false_value == '--minimize':
            return '--minimize'
        return _CS(condition=condition, false_value=false_value, true_value=true_value)
    _wl._ConditionalSubstitution = _cond


def generate_launch_description():
    port = os.environ.get('WEBOTS_PORT', '1234')
    world = os.environ.get('WEBOTS_WORLD', os.path.join(S, 'worlds', 'generated', 'scenario_2seat.wbt'))
    webots = WebotsLauncher(world=world, mode=os.environ.get('WEBOTS_MODE', 'realtime'), ros2_supervisor=True,
                            gui=os.environ.get('WEBOTS_GUI', '1') == '1', port=port)
    semmap = os.environ.get('SCEN_SEMMAP') == '1'   # 11/18 물체 지도 모드: scripts/semantic_map/semmap_launch.py 가 노드를 더함
    if semmap:
        import sys
        sys.path.insert(0, os.path.join(S, 'scripts', 'semantic_map'))
        import semmap_launch
        urdf = semmap_launch.driver_args(S)
    else:
        urdf = os.path.join(S, 'resource', 'limo_omx.urdf')
    driver = WebotsController(robot_name='LIMO', port=port, parameters=[
        {'robot_description': urdf, 'use_sim_time': True, 'set_robot_state_publisher': True},
        os.path.join(S, 'resource', 'ros2control.yaml')])
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': '<robot name=""><link name=""/></robot>'}])
    sp = [Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster', 'diffdrive_controller', 'arm_controller', 'gripper_controller',
                          '--controller-manager-timeout', '50'])]
    nodes = [webots, webots._supervisor, rsp, driver, WaitForControllerConnection(target_driver=driver, nodes_to_start=sp)]
    if semmap:
        nodes += semmap_launch.nodes(S)
    elif os.environ.get('SCEN_REAL') == '1':
        # 실물형: 라이다 + 미리 만든 지도로 AMCL. base_link -> laser_link 는 URDF 에 없어 고정 TF 로 (LimoOmx.proto: 앞 0.103 m)
        import sys
        sys.path.insert(0, os.path.join(S, 'scripts'))
        import scenario_layout as L
        hx, hy, hyaw = L.HOME
        amcl_yaml = os.path.join(S, 'config', 'scenario_amcl.yaml')
        nodes += [
            Node(package='tf2_ros', executable='static_transform_publisher', output='screen',
                 arguments=['--x', '0.103', '--z', '-0.034', '--frame-id', 'base_link', '--child-frame-id', 'laser_link'],
                 parameters=[{'use_sim_time': True}]),
            Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                 parameters=[amcl_yaml, {'yaml_filename': os.environ['SCEN_MAP']}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                 parameters=[amcl_yaml, {'initial_pose': {'x': hx, 'y': hy, 'z': 0.0, 'yaw': math.radians(hyaw)}}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
                 output='screen', parameters=[amcl_yaml]),
        ]
    return LaunchDescription(nodes)
