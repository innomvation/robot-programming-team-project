"""자리 세팅 BT 노드 (py_bt_ros 시나리오). 설계 설명: docs/design/bt-ppa.md (11/19 교수님 피드백 반영 PPA 재설계).

트리는 목표 조건에서 거꾸로 펼친다 (PPA = Postcondition-Precondition-Action, Backward chaining):
  모든 자리 완료 ← 작업마다 "물건이 자리에 놓임" ← [물건을 쥐고 있음, 자리 옆에 서 있음] → 놓기
  각 사후조건 = Fallback[조건 확인, 그 조건을 만드는 Sequence(사전조건들 …, 행동)].
  매 tick 다시 봐야 하는 것(비상 정지, 배터리, 사람 접근, 쥔 물건 떨어뜨림)은 ReactiveSequence/ReactiveFallback 이 본다.
  "다른 방법 고르기"(물러났다 다시, 다음 후보, 반대쪽 출발점 …)는 Replan 코드 안이 아니라 Fallback 자식이다.
  작업 결과(다시/넘김/미룸/포기)는 task_outcome.xml 의 조건 노드 + Fallback 이 정하고, SortQueue 는 순서만 바꾼다.
  사람에게 도움을 요청하지 않는다 (11/19 팀장 결정): 안 되면 다른 방법 → 미룸 → 나중에 한 번 더 → 포기 기록 후 계속.
  멈추는 것은 안전 잠금뿐이다: 비상 정지, 팔 안전 자세 확인 실패, 취소한 동작의 정지 확인 실패 (사람 요청이 아니라 잠금).
안전: 움직이는 명령은 앞 동작이 멈춘 것을 확인한 뒤에만 보낸다 ("정지 보장" 절). 트리 구조는 이 규칙과 중단 규칙을 바꾸지 않는다.
각 단계는 ROS 액션/서비스를 부르기만 한다. 실제 기능은 서버 쪽이 만들고, 지금은 scripts/mock_servers.py 가 대신한다.
인터페이스: ts_interfaces (액션 FindObject, PickObject, PlaceObject, ParkAlongSide, AlignToStation / 서비스 CheckSetting), Nav2 NavigateToPose,
nav2_msgs/ClearEntireCostmap, std_srvs/Trigger (/ts/fold_arm). 숫자·이름은 config.yaml 의 table_setting 아래에서 바꾼다.
"""

import itertools
import json
import math
import os
import re
import sys
import threading
import time
from datetime import datetime
from copy import deepcopy

import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav2_msgs.action import BackUp, DockRobot, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from std_msgs.msg import Bool, Empty, Float32, String
from std_srvs.srv import Trigger
from ts_interfaces.action import AlignToStation, ParkAlongSide
# 액션 타입 이름이 BT 노드 이름(FindObject 등)과 겹쳐서 끝에 _ 를 붙여 가져온다
from ts_interfaces.action import FindObject as FindObject_
from ts_interfaces.action import PickObject as PickObject_
from ts_interfaces.action import PlaceObject as PlaceObject_
from ts_interfaces.srv import CheckSetting

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import dock_ctrl  # noqa: E402  (우리 단순 도킹 제어기 식, 흉내 탐색과 같이 씀)
import furniture_check  # noqa: E402  (12/12 대기 자리에서 가구 찾기 계산, ROS 없음)
from modules import base_bt_nodes as _base
from modules.base_bt_nodes import (  # noqa: F401  (XML에서 이름으로 찾는다)
    AlwaysFailure,
    AlwaysSuccess,
    BTNodeList,
    Node,
    Parallel,
    Status,
)
from modules.base_bt_nodes_ros import ActionWithROSAction
from modules.utils import config
from rclpy.action import ActionClient

# 12/11: ROS 연결은 이름마다 하나만 만들어 BT 노드들이 같이 쓴다.
# 예전에는 XML 잎 노드 하나마다 ActionClient·서비스 클라이언트를 따로 만들어 /spin 80개, /navigate_to_pose 40개 등
# 액션 184개 + 서비스 77개 (대기 묶음 약 1,000개) 가 생겼다. rclpy 는 깨어날 때마다 이것을 전부 다시 훑어서
# 주문이 없을 때도 BT 가 LIMO CPU 59~71 % 를 먹었다 (12/11 py-spy·스레드별 CPU). 그 부하가 Nav2·위치 추정을 늦춰 주행이 멈칫거렸다.
# ActionClient·서비스 클라이언트는 goal·요청마다 따로 future 를 돌려주므로 같이 써도 서로 섞이지 않는다.
_SHARED_CLIENTS = {}


def shared_action_client(node, action_type, action_name):
    k = ('action', action_name)
    if k not in _SHARED_CLIENTS:
        _SHARED_CLIENTS[k] = ActionClient(node, action_type, action_name)
    return _SHARED_CLIENTS[k]


def shared_service_client(node, srv_type, srv_name):
    k = ('service', srv_name)
    if k not in _SHARED_CLIENTS:
        _SHARED_CLIENTS[k] = node.create_client(srv_type, srv_name)
    return _SHARED_CLIENTS[k]

BTNodeList.ACTION_NODES.extend([
    'GoTo', 'Park', 'Align', 'ClearCostmap', 'Relocalize', 'WaitFor', 'FindObject', 'PickObject', 'PlaceObject', 'SafeArm', 'StationFailed',
    'CheckAndRequeue', 'ReportDone', 'UseMethod', 'ChooseSide', 'ShiftAlong', 'NoteResult', 'Decide', 'DropLowPriority', 'SortQueue',
    'Turn', 'Dock', 'LeaveStation', 'FindFurniture', 'CheckFurniture',
])
BTNodeList.CONDITION_NODES.extend([
    'OrderReceived', 'AllSeatsDone', 'NoEStop', 'BatteryOk', 'WaitPersonClear', 'ItemAtSeat', 'Holding', 'AtStation', 'NearStation',
    'ReachHere', 'FurnitureKnown', 'GoingHome', 'PickUnreachable',
    # 작업 결과 판단 (task_outcome.xml)
    'TaskSucceeded', 'MissionAborted', 'HoldingIs', 'AttemptsLeft', 'RetryAllowed', 'FailedAt', 'SeatBlocked', 'SeatGaveUp',
    'LastFindAbsent', 'ItemEmpty', 'IsProbe', 'OtherWorkLeft', 'OtherSeatWantsItem', 'TimeEnough', 'CanDefer',
])
BTNodeList.DECORATOR_NODES.extend(['ForceSuccess', 'Inverter', 'RetryUntilSuccessful'])
# ForEachTask 는 자식이 2개(작업 하나 서브트리, 작업 결과 서브트리)라 제어 노드로 등록한다 (데코레이터는 자식 1개만 받는다)
BTNodeList.CONTROL_NODES.extend(['ForEachTask'])

HERE = os.path.dirname(os.path.realpath(__file__))
DEFAULTS = {
    'places_file': os.path.join(HERE, '..', '..', 'config', 'places.yaml'),
    'items': ['plate', 'cup', 'chopsticks'],   # 12/15 리드: 숟가락 뺌 (규모 줄임).   # 1인 4개 (11/26 리드). 우선순위 순서 (피드백 11: plate → cup → spoon → chopsticks)
    'max_attempts': 3,                     # 작업 하나를 몇 번까지 해 보나 (실패하면 건너뛰고 다음 작업). 시도마다 방법을 바꾼다 (replan)
    'recheck_rounds': 1,                   # 완료 확인 뒤 빠진 것을 다시 가져오는 횟수
    'use_align': True,                     # (예전 트리용) 마지막 맞추기 AlignToStation. 새 트리는 Park(옆면 따라 주차)를 쓴다
    # 옆면 따라 주차 (11/19 실물): 목표 간격과 성공 범위. 서버가 성공이라고 해도 BT 가 이 범위로 한 번 더 본다
    'park': {'target_gap_m': 0.03, 'gap_min_m': 0.005, 'gap_max_m': 0.08, 'along_tol_m': 0.05, 'yaw_tol_deg': 5.0},
    # Nav2 제자리걸음 판정: nav_progress_s 동안 남은 거리가 nav_min_progress_m 이상 줄지 않으면 취소하고 실패 (11/19 실물: 2분 제자리)
    'nav_progress_s': 12.0,
    'nav_recovery_stuck_s': 12.0,          # 12/12: 4 s 로 했다가 Nav2 가 식기함을 돌아가려 도는 중에 끊음 → 12 s (예전과 같음)                # 11/26 실물: 30 s 는 너무 길었다 (도착 근처에서 30 s 씩 제자리걸음)
    # 도착 근처 멈춤 = 도착 (11/26 실물 4차: Nav2 는 위치만 맞추고 (rpt-demo 4374ad4, goal checker yaw 3.14), 남은 거리가 0 근처에서 멈춘 채 안 끝남).
    #   남은 거리가 nav_arrive_m 안에서 nav_arrive_s 동안 머물면 Nav2 를 취소하고 도착으로 본다. 방향은 뒤따르는 Turn 이 맞춘다
    'nav_arrive_m': 0.10, 'nav_arrive_s': 5.0,
    # 지도 자리 (map->odom ∘ odom) 로 잰 목표까지 거리가 이 안이면 바로 도착 (11/26 실물 5차: Nav2 feedback 남은 거리가 0.00 으로만 와서
    #   위 규칙이 안 걸리고 제자리걸음까지 섰다). rpt-demo 39d762f staging xy 허용 0.12 와 같게. 제자리걸음 판정도 지도 자리 거리로 본다
    'nav_arrive_now_m': 0.12,
    # 대기 자리만: 제자리걸음 (Nav2 진행 실패 105 포함) 으로 멈췄을 때 지도 자리로 이 안이면 도착으로 보고 회전 → 도킹 (11/26 실물 6차:
    #   식탁 앞이 좁아 0.18·0.21 m 에서 못 들어감. 옆 어긋남은 도킹 제어가 고친다)
    'stage_arrive_m': 0.30,
    # 11/30 리드 "다음 단계로 넘어갈 때 대기가 너무 길다": 대기 자리 stage_arrive_m 안에서 멈춘 것은 어차피 도착으로 보므로 이만큼만 기다린다
    'stage_stuck_s': 3.0,
    # 12/11: 대기 자리를 지나쳐 목표가 뒤로 가면 (후진 금지라 MPPI 가 앞으로 0 만 내고 102 s 멈춤, 시뮬 room_1204 식탁 대기 자리)
    # 멈추고 '지금 자리에서 목표를 보는 방향' 을 도착 방향으로 다시 보낸다 → MPPI 가 먼저 그쪽으로 돌고 앞으로 감. 주차 방향은 다음 Turn[park] 이 맞춤
    'overshoot_deg': 100.0,                # 목표가 로봇 앞 방향에서 이만큼 넘게 뒤
    'overshoot_max_m': 1.0,                # 그리고 이 안 (멀리서 등 돌린 것은 지나친 게 아님)
    'overshoot_closer_m': 0.10,            # 그리고 보낸 뒤 한 번은 이만큼 가까워졌었음 (지나쳤다는 근거)
    'overshoot_retries': 2,
    'nav_min_progress_m': 0.05,
    'block_wait_s': 10.0,                  # 서기의 "기다렸다 다시" 가지: 길이 막혔으면 이만큼 기다린다 (사람이 지나가는 경우)
    'retry_wait_s': 3.0,                   # 11/29 리드: 막힘이 아닌 실패도 다시 하기 전에 이만큼 기다린다 (11/28 몇 초 만에 시도를 다 씀)
    # Nav2 도킹으로 서기 (11/25 Webots 시험 nav2_scenario_test.py 를 옮김). 가구 위치는 위치 추정 노드의 /ts/localizer/furniture_list.
    #   서기 = 대기 자리(주차 자리 뒤 stage_m) 위치까지 Nav2 → 제자리 회전(Spin) → 위치 안정 기다림 → /ts/dock/expected → DockRobot.
    #   빠지기 = 앞으로 곧게 (가구 앞 끝 + 몸 반 + exit_margin_m). 후진 없음 (11/25 리드: LIMO 뒤엔 라이다·카메라가 없다)
    'dock': {
        'pre_straight_m': 0.20,            # 11/26 리드: 대기 자리에서 주차 방향으로 돈 뒤 20 cm 곧게 가고 도킹
        'lat_tol_m': 0.02, 'lat_turn_deg': 30.0, 'lat_max_m': 0.35,   # 도킹 전 옆 어긋남을 회전·직진으로 맞춤 (곡선 대신)
        # 11/27 리드: 판 끝에 닿기 전까지 나눠 가며 계속 확인 (iterative). false 면 11/26 한 번만 맞추기 (pre_straight_m)
        #   대기 자리 → 판 앞 지점 (판 가까운 끝 − 회전 반경 sweep_r_m − 여유 sweep_margin_m) 까지 seg_m 씩 곧게. 한 토막마다 멈춰
        #   자리 찾기 (/detected_dock_pose) 로 옆·방향을 다시 재고, lat_tol_m·head_tol_deg 넘으면 회전 → 비스듬히 직진 → 회전.
        #   회전은 몸이 그리는 원 (sweep_r_m) 이 판에서 sweep_margin_m 넘게 떨어질 때만. 판 앞 지점에 맞춰 서면 DockRobot 이 곧게 들어감
        'iterative': True, 'seg_m': 0.15, 'head_tol_deg': 3.0, 'sweep_r_m': 0.195, 'sweep_margin_m': 0.05,
        # 11/28 리드 "맞았으면 곧게": 판 앞 지점에서 라이다 값이 straight_lat_m·straight_head_deg 안이면 DockRobot 대신 남은 거리를 곧게
        'straight_in': True, 'straight_lat_m': 0.02, 'straight_head_deg': 3.0, 'straight_v': 0.20,   # 11/30 리드: 도킹 직진 2.5배 (0.08 → 0.20)
       
        # 11/29 리드 "먼 곳에서 맞으면 확정": 11/28 은 판 바로 앞 라이다 값이 도킹 성패를 못 가렸다 (-15 cm 성공, -0.3 cm 실패).
        #   판 앞 지점까지 latch_min_m~latch_max_m 남은 확인에서 straight_lat_m·straight_head_deg 안이면 그 값으로 확정하고,
        #   주차 자리까지 남은 거리 전부를 odom 으로 곧게 간다 (가까운 라이다 값·DockRobot 안 씀). latch_at_m 에서는 꼭 한 번 멈춰 잰다.
        #   확정하지 못하면 예전대로 (straight_in → DockRobot). 거리 값은 기록이 적어 실물에서 정해야 함
        'latch_in': True, 'latch_at_m': 0.15, 'latch_min_m': 0.12, 'latch_max_m': 0.20,
        # 11/30 리드 (실물: 확정 뒤 직진이 식기함 쪽으로 들어가 충돌 감시에 0.68/0.73 m 에서 멈춤) "오른쪽으로 조금 꺾어서 직진":
        #   확정 때 남은 판 쪽 오차(옆 +)를 직진 거리 동안 없애고, fin_right_deg 만큼 판 반대쪽(오른쪽)으로 더 틀어 들어간다
        'fin_right_deg': 1.0,
        # 11/30 리드 "2면에 도킹할 때 10 cm 더 갔다": 앞뒤는 라이다로 안 고치고 지도·위치 추정 값이라 어긋날 수 있음.
        #   그 면의 마지막 곧게 들어가기만 이만큼 짧게 (관찰 1번 값, DockRobot 으로 넘어가면 적용 안 됨)
        'along_short_m': {'holder_s2': 0.10},
        'max_fix': 4, 'settle_s': 0.4, 'iter_v': 0.12, 'step_max_s': 15.0, 'iter_max_s': 120.0,
        # 11/30 리드 "후진 넣자": 팔이 '앞뒤로 along_x_m 가면 닿는다' 고 하면 다른 면 대신 같은 면에서 그 거리 + shift_margin_m 만 곧게 옮김
        #   (앞 +, 뒤 -). LIMO 뒤는 라이다가 못 봐서 (±110°) 후진 중에는 충돌 감시가 없다 → shift_max_m 로 거리를 제한
        'shift_margin_m': 0.05, 'shift_max_m': 0.40, 'shift_v': 0.10,
        'stage_m': 1.0,                    # nav2_params.yaml docking_server nonchg.staging_x_offset 과 같게 (부호만 반대)
        'gap_m': 0.06, 'body_half_w_m': 0.11, 'body_half_l_m': 0.161,   # 11/30 리드 '더 가까이' 8 → 6 cm (감지기 gap_m 과 같게)
        'sizes': {'holder': [0.60, 0.40], 'table': [0.65, 0.61]},   # 기본 크기 (가구 목록에 dims 가 없을 때)
        'start_xy': [0.0, 0.0],            # ①(출발 쪽 긴 면)·③(먼 짧은 면)을 가르는 출발 자리 (map)
        'turn_first_deg': 60.0,            # 대기 자리 쪽이 지금 방향과 이보다 다르면 먼저 제자리에서 돈다 (후진 없는 MPPI 는 제자리 180° 못 함)
        # 가까운 목표 (11/26 실물 3차: 대기 자리 위에 이미 서 있는데 목표 방향을 '지금 자리 → 대기 자리' 로 계산해 벽 쪽 114° 가 나왔고,
        #   RotationShim 없는 MPPI 는 제자리 회전만으로 못 가서 제자리걸음으로 끝남).
        #   near_goal_m 안이면 GoTo 를 보내지 않고 (Turn 이 방향만 맞춤), short_goal_m 안이고 목표 방향과 short_turn_deg 넘게 다르면 먼저 Turn
        'near_goal_m': 0.2, 'short_goal_m': 0.5, 'short_turn_deg': 60.0,
        'turn_tol_deg': 2.0,
        'still_s': 0.5, 'still_m': 0.002, 'still_deg': 0.2, 'still_max_s': 3.0,   # 위치 안정 (map->odom) 기다림
        'exit_margin_m': 0.10, 'exit_v': 0.12, 'exit_stall_s': 4.0, 'exit_near_m': 0.40,
        # 대기 자리용 Nav2 트리 (도착 기준 staging_goal_checker 5 cm). Nav2 가 도는 컴퓨터의 경로. TS_STAGE_BT 가 있으면 그것.
        #   빈 값이면 기본 트리 (도착 기준 25 cm) 라 도킹 시작 자리가 틀어진다. 실물 LIMO 경로는 확인 필요
        'stage_bt': '~/rpt-demo/table_setting_ws/src/ts_demo/nav2/bt/navigate_staging.xml',
        'dock_type': 'nonchg',
        # 12/11 리드: 표준 Nav2 도킹으로 단순하게. std = 대기 자리 이동·접근을 DockRobot 하나에 맡김 (navigate_to_staging_pose,
        #   graceful controller 곡선 접근). 우리 나눠 맞추기 (iterative)·곧게 (straight_in)·위치 안정 기다리기는 안 씀. false 면 예전대로
        'std': True,
        # 12/11 우리 단순 도킹 제어기 (feature/simple-dock-ctrl). ctrl 'simple' = Dock 노드 하나가 대기 자리 이동 (GoTo, stage_of) →
        #   주차 줄 따라 접근 (dock_ctrl.py, /detected_dock_pose 10 Hz, 멈췄다 돌기 없음). 'std' = 위의 std 설정대로 DockRobot.
        #   값은 ts_demo/scripts/tune_simple_dock.py 흉내에서 찾음 (0.25 m/s: 통과 314/320). 실물 확인 필요
        'ctrl': 'simple', 'ctrl_v': 0.25, 'ctrl_v_end': 0.10, 'ctrl_k_h': 1.73, 'ctrl_k_y': 1.32, 'ctrl_w_max': 0.50, 'ctrl_slow_m': 0.52,
        # 대기 자리 = 주차 줄 위에서 전역 costmap (inflation 포함) 비용이 낮은 가장 먼 점 (stage_pick). 콘이 어디 있든 같은 규칙
        'stage_cost_max': 20, 'stage_pick_min_m': 0.5, 'stage_pick_step_m': 0.05,
        'back_v': 0.12, 'back_max_m': 1.1, 'back_tries': 2,    # 접근 시작 때 옆 어긋남이 한계 (dock_ctrl.LIMIT) 를 넘으면 줄 맞추며 후진
        'ctrl_align_deg': 5.0,             # 12/16 리드 15→5° (대기 자리에서 -13~-14° 로 비스듬히 들어가 식탁 너무 가까움). 대기 자리에서 방향이 이보다 틀리면 접근 전에 한 번만 제자리 회전 (접근 중에는 안 멈춤)
        'ctrl_stale_s': 0.25, 'ctrl_lost_s': 0.5, 'ctrl_max_s': 30.0,    # odom 이 늦으면 명령 0, 자리 찾기가 끊기면 실패
        # 12/12 리드: 판 옆 마지막 구간은 충돌 감시처럼 라이다 점을 바로 쓴다 (옆면 직선 찾기 대신). LIMO 왼쪽 옆 상자 (몸 길이, 옆 0~side_box_m)
        #   의 몸 앞쪽 가구 옆면 (라이다가 앞 ±110° 만 봐서 몸 바로 옆은 안 보임) 직선 → 간격 (gap_m 목표) 과 평행 (직선 기울기). 남은 거리 side_start_m 안에서 켬. 끄기: side_mode False
        'side_mode': True, 'side_start_m': 0.50, 'side_box_m': 0.20, 'side_x0': 0.05, 'side_x1': 0.55, 'side_min_bins': 4, 'side_lidar_x': 0.103,
        # 12/14 리드: 앞 구간 (감지기, 5~10 cm 틀림) 은 gap_m (6 cm) 여유로 오고, 직진 구간 (남은 side_start_m 안, 라이다로 정확) 에서만
        #   이 간격으로 붙인다. 오늘 3 cm 판 실패는 직진 구간에 들어설 때 이미 0 cm 아래였기 때문 (docs/status/2026-12-14-docking-trials.md).
        #   식기함만 먼저 3 cm (흰 식탁은 충돌 감시에 먼저 걸림, 18:31). 가구 이름이 없으면 gap_m
        'side_gap_m': {'holder': 0.03, 'seat': 0.06},
        'side_too_close_m': 0.005, 'side_jump_m': 0.02, 'side_close_n': 3,   # 12/16 리드: 1.2 → 0.5 cm (정확히 붙었는데 너무 가까움으로 재도킹, 주차 성공 하한 gap_min_m 과 같게). 12/12: 앞 장보다 2 cm 넘게 튄 장은 버림, 너무 가까움은 3 장 연속일 때만
        # 12/12 리드: 물건 자리 기억 (스캔·집기로 본 map 자리). 다음 주문에서 처음부터 닿는 옆면으로 감. memo_s 지나면 안 씀
        'memo_s': 3600.0,   # 12/15 리드: 기억은 쓰고, 지우려면 /ts/memo/reset (std_msgs/Empty)
        # 빠지기를 뒤로 (UndockRobot 과 같은 동작: 주차 줄 따라 대기 자리까지 후진). 속도는 표준 도킹 제어기 최대 (docking_server
        #   controller.v_linear_max 0.15, UndockRobot 이 쓰는 값) 와 같게 (12/11 리드: 후진을 따로 느리게 하지 않음)
        'leave_reverse': True, 'leave_back_v': 0.25,
        # 12/12 리드: 후진 빠지기는 Nav2 BackUp (지역 costmap 으로 뒤 충돌 검사; 라이다는 뒤를 못 봐도 지나오며 본 벽이 남아 있음).
        #   거리 = 몸이 가구 옆에서 빠져나올 만큼 (대기 자리까지 아님). 시작부터 막히면 (가구 옆 '충돌') 앞으로 빠지기로 바꿈 (앞은 라이다가 봄)
        'leave_backup': True,       # 12/11 리드: 빠르게 (도킹 제어기 v_linear_max 0.25 와 같게)
    },
    # 물건마다 처음 서는 식기함 옆면 (11/24 팀장: 모두 ① holder_s1 에서 먼저 찾고, 안 닿으면 닿는 옆면으로). holder_spots 가 없으면 holder 하나
    'item_spot': {'plate': 'holder_s1', 'cup': 'holder_s1', 'spoon': 'holder_s1', 'chopsticks': 'holder_s1'},
    # 팔 닿기 예측 (ReachHere·ChooseSide). 가짜 팔 값, 실물 OMX-F 확인 필요 (config.yaml 설명)
    'reach': {'depth_m': 0.16, 'along_m': 0.05, 'side_end_m': 0.10, 'taught_x_m': 0.0, 'body_half_w_m': 0.11, 'gap_m': 0.03},
    # 리플랜 = 실패 원인에 따라 다음 시도를 다르게 하고, 남은 작업 순서를 다시 짠다 (README "리플랜"). Nav2 경로 재계획과는 다르다
    'replan': {
        'enabled': True,                   # false (또는 환경 변수 TS_REPLAN=0) 면 예전 방식: 같은 방법으로 다시, 순서 고정
        'order': 'seat_first',             # seat_first: 한 자리를 다 차리고 다음 자리 (기본, 11/18 팀장) | item_first: 접시를 자리마다 → 컵 → …
        # 실패한 단계 → 다음 시도에 쓸 방법 (앞에서부터, 이 작업에서 이미 쓴 방법은 건너뜀. 다 썼으면 normal)
        # (11/19 PPA) 방법 자체는 set_one_item.xml 의 Fallback 자식이다. 여기서는 "어느 실패 뒤에 그 방법을 써도 되나"만 정한다.
        # 식기함 옆에 서기의 다른 방법(costmap 비우고 다시, 반대쪽 출발점, 물러났다 다시 주차)은 at_holder.xml Fallback 에 있다.
        'strategies': {
            'find': ['reapproach', 'next_candidate'], 'pick': ['reapproach', 'next_candidate'],
        },
        'backoff_m': 0.30,                 # approach_alt 가 없을 때 서는 방향 반대로 이만큼 물러났다가 다시 들어온다 (확인 필요: 식기함 앞 공간)
        'empty_after': 2,                  # 식기함에 없다는 보고가 이 횟수면 "비었음"으로 보고 그 물건을 맨 뒤로 미룬다
        'seat_block_after': 2,             # 자리로 가는 이동·맞추기가 이 횟수 실패하면 "막힘"으로 보고 그 자리를 뒤로 미룬다
        'recheck_attempts': 1,             # 완료 확인에서 빠졌다고 나온 작업에 줄 시도 횟수 (안 쓴 방법부터)
        'time_budget_s': None,             # 주문 하나의 시간 상한 (초)을 직접 줄 때. None 이면 time_limit_s_per_seat × 자리 수
        'time_limit_s_per_seat': 300.0,    # 상한: 2명 10분 (11/19 팀장). 넘을 것 같으면 우선순위 낮은 물건부터 뺀다 (dropped). None 이면 안 봄
        'time_target_s_per_seat': 180.0,   # 목표: 2명 6분. 이 속도보다 늦으면 SortQueue 가 남은 작업을 물건 우선순위 순으로 바꾼다
        'home_reserve_s': 20.0,            # 시간 계산 때 홈 복귀에 남겨 둘 시간 (확인 필요)
        'battery_drop_v': None,            # 이 전압 아래면 남은 작업을 빼고 홈으로 (battery_min_v 보다 높게). None 이면 안 봄
        'rules': {'empty': True, 'seat': True, 'budget': True, 'requeue': True, 'defer': True},   # 규칙별 켜기/끄기
        'max_defers': 1,                   # (R-defer) 방법을 다 써도 안 된 작업을 뒤로 미루는 횟수. 다른 작업을 끝낸 뒤 한 번 더 하고, 또 안 되면 포기
    },
    # 서는 자리를 어디서 얻나. map = 가구 지도 (/ts/localizer/furniture_list, 없으면 FindFurniture 가 찾음, 실물 기본).
    #   places = places.yaml 값 그대로, 가구 찾기 안 함 (흉내 서버 시험 전용, TS_FURNITURE=places. 실물 실행 스크립트는 켜지 않는다)
    'furniture_source': 'map',
    # 12/12 대기 자리에서 가구 찾기 (CheckFurniture, 계산은 furniture_check.py). 키 뜻은 furniture_check.DEFAULTS 와 같다 (여기서 덮어씀).
    #   enabled false 면 CheckFurniture 는 아무것도 안 보고 바로 성공 (XML 을 안 고치고 끄는 길)
    'furniture_check': {'enabled': True},
    # 팔 모드 (11/26 리드). pick_skip = 집기·놓기 건너뜀: 찾기(scan)는 하고, 집기·놓기는 "건너뜀" 으로 남기고 식탁·홈까지 그대로 간다.
    #   arm_off = 팔 끔: 찾기·집기·놓기·팔 정리를 모두 안 부른다 (팔에 아무것도 안 보냄, 실행기 --no-arm). 주행만 시험할 때.
    #   환경 변수 SKIP_PICK=1 (TS_PICK_SKIP=1), ARM_OFF=1 (TS_ARM_OFF=1). 둘 다 켜면 arm_off
    'pick_skip': False,
    'arm_off': False,
    # 놓기 방식 (11/26 리드, 지금 단계). arm (= ik) = 팔로 놓기 (보통): 손목 노드 place 가 IK 로 놓을 점 위 → 내리기 → 그리퍼 열기 → 들기
    #   (wrist_vision_node place → visual_req.table_place, 안 닿으면 "팔이 안 닿음" 으로 거부). park_only = 진짜 팔로 찾고 집은 뒤, 자리 옆 주차까지만 하고
    #   팔은 쥔 채 이동 자세 (그리퍼 안 엶). 그 물건은 놓은 것으로 센다. 쥔 채로는 다음 물건을 집을 수 없으므로 주문 하나에 물건 하나만 하고
    #   남은 작업은 뺀다 (dropped). 홈으로 가서 쥔 채 기다리고, 사람이 물건을 받고 /ts/human_ok 를 보내기 전에는 새 주문을 받지 않는다.
    #   환경 변수 PLACE_MODE=park_only (TS_PLACE_MODE)
    'place_mode': 'arm',
    # 식탁 자리 안 놓을 곳 (가구 지도로 계산할 때, 실행기 demo_runner.yaml items.uv·yaw 와 같은 값).
    #   u = 주차한 LIMO 앞(+) 방향으로 옆면 가운데에서, v = 식탁 가장자리에서 안쪽으로, yaw = edge (옆면과 나란히) | inward (식탁 안쪽)
    'place_layout': {'plate': {'u': 0.0, 'v': 0.11, 'yaw': 'edge'}, 'cup': {'u': -0.125, 'v': 0.11, 'yaw': 'edge'},
                     'spoon': {'u': 0.09, 'v': 0.10, 'yaw': 'inward'}, 'chopsticks': {'u': 0.14, 'v': 0.115, 'yaw': 'inward'}},
    'battery_topic': None,                 # 예: /battery_voltage (std_msgs/Float32). None 이면 확인 안 함 (토픽 확인 필요)
    'battery_min_v': 10.0,                 # LIMO는 9.4 V 에서 꺼진다
    'server_wait_s': 5.0,                  # 서버가 이 시간 안에 안 뜨면 실패
    'timeouts_s': {'nav': 120.0, 'park': 40.0, 'align': 30.0, 'find': 30.0, 'pick': 45.0, 'place': 45.0, 'fold': 20.0, 'carry': 20.0,
                   'check': 15.0, 'clear': 3.0, 'relocalize': 20.0, 'dock': 60.0, 'spin': 30.0, 'leave': 30.0, 'find_furniture': 300.0},
    # 취소(cancel)를 보낸 뒤 서버가 "멈췄다"(goal 이 끝난 상태)고 알려 줄 때까지 기다리는 최대 시간.
    # 이 안에 확인이 안 오면 중단하고 사람을 부른다. 실제 서버가 멈추는 데 걸리는 시간은 확인 필요
    'stop_confirm_timeout_s': 5.0,
    'names': {
        'order': '/ts/order', 'status': '/ts/status', 'nav': '/navigate_to_pose', 'align': '/ts/align_to_station',
        'find': '/ts/find_object', 'pick': '/ts/pick_object', 'place': '/ts/place_object',
        'fold': '/ts/fold_arm', 'carry': '/ts/carry_arm', 'check': '/ts/check_setting', 'park': '/ts/park_along_side',
        'clear': ['/global_costmap/clear_entirely_global_costmap', '/local_costmap/clear_entirely_local_costmap'],
        'dock': '/dock_robot', 'spin': '/spin', 'cmd_vel': '/cmd_vel_nav', 'odom': '/odometry/filtered',
        'furniture': '/ts/localizer/furniture_list', 'dock_expected': '/ts/dock/expected', 'map_to_odom': '/ts/localizer/map_to_odom',
        'scan': '/scan',                   # 12/12 CheckFurniture 가 대기 자리에서 잠깐 구독 (가구 확인 동안만)
        'find_furniture': '/ts/find_furniture',  # 가구 찾기 (ts_furniture_finder, std_srvs/Trigger, LIMO 가 돌아보고 다가가 봄)
        'relocalize': '/ts/relocalize',    # 위치 다시 맞추기 + 가구(식기함·식탁 옆면) 다시 찾기 (std_srvs/Trigger, 실행기 담당)
        'say': '/ts/say',                  # 스피커로 말할 문장 (std_msgs/String). ts_voice 의 say_node 가 받아 소리로 낸다
        'human_ok': '/ts/human_ok',        # 사람이 로봇을 확인했다는 신호 (std_msgs/String, 내용 상관없음). 중단 잠금을 푼다
        'phase': '/ts/phase',
        'stop': '/ts/demo/stop',           # 앱 멈춤 (std_msgs/Empty). 하던 동작을 모두 취소하고 주문을 끝냄 (다시 시도 없음, 새 주문까지)              # BT 단계 drive | arm | idle (std_msgs/String, transient_local). Nav2·팔 쪽이 쉬는 때를 고른다
    },
    # 스피커 안내 문장 (docs/design/speaker.md 표). /ts/say 로 한 번씩 보낸다. 빈 문자열이면 그 안내는 말하지 않는다.
    # {table} = 테이블 번호, {people} = 인원. 인원은 주문의 자리 수와 같다 ("1 2" = 1번 테이블 2자리 = 2명)
    'speech': {
        'order_ok': '{table}번 테이블 {people}명 세팅 주문을 확인했습니다.',   # 주문을 받아들였을 때
        'start': '{table}번 테이블 세팅을 시작합니다.',                    # 바로 이어서 작업을 시작할 때
        'done': '{table}번 테이블 세팅을 완료했습니다.',                   # 모든 자리를 다 놓았고 중단이 없을 때만
        'person_near': '사람이 가까이에 있습니다. 잠시 멈추겠습니다.',       # person_near_topic 이 false → true 로 바뀔 때 한 번
        'result': '{table}번 테이블, {total}개 중 {placed}개를 놓았습니다.',   # 다 놓지 못했을 때 끝에 결과만 (사람에게 요청하지 않음)
        'locked': '안전을 위해 멈췄습니다. {reason}',                     # 안전 잠금 (비상 정지, 팔 안전 자세 확인 실패, 정지 확인 실패)
    },
    # 사람 가까이 신호 (std_msgs/Bool). 아직 사람 감지 기능이 없어 기본은 꺼짐 (None). 감지가 생기면 그 토픽 이름을 넣는다.
    # BT 는 이 신호로 말만 한다. 실제 정지는 주행 제어가 맡는다 (음성이 안 나와도 정지는 그대로)
    'person_near_topic': None,
    'person_pause_nav': True,              # 사람 가까이면 주행·주차를 멈추고 기다린다 (WaitPersonClear). 팔 동작은 멈추지 않는다
    'estop_topic': None,                   # 비상 정지 (std_msgs/Bool, true = 정지). 켜지면 모든 동작 취소·안전 잠금 (/ts/human_ok 로 해제)
    # 쥔 물건 떨어뜨림 감지 (std_msgs/Bool, true = 쥐고 있음). 그리퍼 각도·전류로 서버가 낸다. None 이면 안 봄
    'holding_topic': None,
    'drop_confirm_s': 0.3,                 # 이 시간 동안 계속 false 면 떨어뜨렸다고 본다 (튐 방지)
    'item_names': {'plate': '접시', 'cup': '컵', 'spoon': '숟가락', 'chopsticks': '젓가락'},   # 말할 때 쓰는 이름
    'stage_names': {'nav': '이동', 'park': '주차', 'align': '맞추기', 'find': '찾기', 'pick': '집기', 'place': '놓기',
                    'fold': '팔 접기', 'carry': '쥔 채 이동 자세'},
    'log_dir': '~/.ros/ts_runs',           # 주문마다 결과 한 줄을 runs.jsonl 에 남긴다 (성공률·시간·도움 횟수 집계용). None 이면 안 남김
                                           # 시험 때는 TS_LOG_DIR 환경 변수로 다른 폴더를 쓴다 (~/.ros/ts_runs 를 더럽히지 않게)
    # 자체 채점표 (RoboCup@Home Set the Table 채점표를 참고해 정한 임시 점수. docs/design/evaluation.md)
    'score': {'pick': 50, 'place': 100, 'all_bonus': 250, 'help': -100, 'drop': -40},
}


def _merge(dst, src):
    """설정 덮어쓰기. 사전(dict)은 안쪽까지 합치고, 나머지는 바꾼다."""
    for k, v in (src or {}).items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            _merge(dst[k], v)
        else:
            dst[k] = v
    return dst


def _cfg():
    c = deepcopy(DEFAULTS)
    _merge(c, config.get('table_setting') or {})
    if os.environ.get('TS_CFG'):               # 시험용: TS_CFG='{"timeouts_s": {"pick": 2}}' (JSON, config.yaml 위에 덮어씀)
        _merge(c, json.loads(os.environ['TS_CFG']))
    if os.environ.get('TS_ITEMS'):             # 시험용: TS_ITEMS=plate,cup
        c['items'] = [x for x in os.environ['TS_ITEMS'].split(',') if x]
    if os.environ.get('TS_FURNITURE'):         # 시험용: TS_FURNITURE=places 면 가구 지도 없이 places.yaml 서는 자리 그대로 (흉내 서버 시험)
        c['furniture_source'] = os.environ['TS_FURNITURE']
    if os.environ.get('TS_LOG_DIR'):           # 시험용: 결과 기록 폴더
        c['log_dir'] = os.environ['TS_LOG_DIR']
    if os.environ.get('TS_REPLAN') is not None:   # A/B 시험용: TS_REPLAN=0 이면 리플랜 끔
        c['replan']['enabled'] = os.environ['TS_REPLAN'] not in ('0', 'false', 'False', '')
    for keys, k in ((('SKIP_PICK', 'TS_PICK_SKIP'), 'pick_skip'), (('ARM_OFF', 'TS_ARM_OFF'), 'arm_off')):
        for e in keys:
            if os.environ.get(e) is not None:
                c[k] = os.environ[e] not in ('0', 'false', 'False', '')
    for e in ('PLACE_MODE', 'TS_PLACE_MODE'):
        if os.environ.get(e):
            c['place_mode'] = os.environ[e]
    if c.get('place_mode') == 'ik':           # ik = 손목 노드의 IK 놓기 (arm 과 같은 길)
        c['place_mode'] = 'arm'
    if not os.path.isabs(c['places_file']):
        c['places_file'] = os.path.join(HERE, c['places_file'])
    return c


CFG = _cfg()
with open(os.environ.get('TS_PLACES') or CFG['places_file']) as f:
    PLACES = yaml.safe_load(f)

_status_pub = None


def arm_mode():
    """'off' (팔 끔) | 'skip' (집기·놓기 건너뜀) | 'normal'."""
    return 'off' if CFG.get('arm_off') else ('skip' if CFG.get('pick_skip') else 'normal')


MISSION = {'running': False, 'rejected': []}   # 주문 하는 중인가 (홈 복귀 거절용), 거절한 글 (BT tick 에서 로그)
HOME_WORDS = {'home', 'go home', '홈', '홈 복귀', '홈으로', '출발 자리', '출발자리', '출발 자리 복귀', '출발자리 복귀', '복귀'}


def is_home_order(text):
    """홈 복귀 주문인가: 글 전체 (앞뒤 빈칸·대소문자 무시) 가 HOME_WORDS 중 하나."""
    return ' '.join((text or '').strip().lower().split()) in HOME_WORDS


HELD_LEFT = {'item': None}    # park_only: 주문이 끝났는데 아직 쥐고 있는 물건 (사람 확인 /ts/human_ok 전에는 새 주문을 안 받음)


def park_only():
    return CFG.get('place_mode') == 'park_only' and arm_mode() == 'normal'


ARM_MODE_KO = {'off': '팔 끔 (찾기·집기·놓기·팔 정리 안 함, 주행만)', 'skip': '집기·놓기 건너뜀 (찾기 scan 은 함)', 'normal': '보통 (찾기·집기·놓기)'}


def say(agent, text, level='info'):
    """로그 + /ts/status 로 진행 상황 한 줄."""
    global _status_pub
    node = agent.ros_bridge.node
    if _status_pub is None:
        _status_pub = node.create_publisher(String, CFG['names']['status'], 10)
    log = node.get_logger()
    # rclpy 는 한 줄(호출 위치)에서 심각도를 바꾸면 에러를 내서 심각도마다 따로 부른다
    if level == 'error':
        log.error(text)
    elif level == 'warn':
        log.warning(text)
    else:
        log.info(text)
    _status_pub.publish(String(data=text))


_say_pub = None


def speak(agent, text, level='info', tag='안내'):
    """스피커로 말할 문장을 /ts/say 로 한 번 보내고, 같은 내용을 로그에도 남긴다.
    /ts/say 는 전달 확인이 없다. 그래서 안전 동작은 이 함수의 결과에 기대지 않는다."""
    global _say_pub
    if _say_pub is None:
        _say_pub = agent.ros_bridge.node.create_publisher(String, CFG['names']['say'], 10)
    _say_pub.publish(String(data=text))
    say(agent, f'{tag}: {text}', level)


def announce(agent, key, **values):
    """config 의 speech[key] 문장에 값을 넣어 말한다. 문장이 비어 있으면 말하지 않는다."""
    tmpl = (CFG.get('speech') or {}).get(key)
    if not tmpl:
        return
    try:
        text = tmpl.format(**values)
    except (KeyError, IndexError, ValueError) as e:
        say(agent, f'안내 문장 설정이 틀림 ({key}: {e}) → 말하지 않음', 'warn')
        return
    speak(agent, text)


_person_sub = None


def watch_person_near(agent):
    """사람 가까이 신호를 듣는 자리. person_near_topic 이 없으면 아무것도 하지 않는다.
    true 가 계속 들어와도 false → true 로 바뀐 순간(진입)에만 한 번 말한다. 멈추는 동작은 하지 않는다."""
    global _person_sub
    topic = CFG.get('person_near_topic')
    if not topic or _person_sub is not None:
        return
    state = {'near': False}

    def on_msg(msg):
        if msg.data and not state['near']:
            announce(agent, 'person_near')
        state['near'] = bool(msg.data)

    _person_sub = agent.ros_bridge.node.create_subscription(Bool, topic, on_msg, 10)


def ko_item(item):
    return CFG['item_names'].get(item, item)


def ko_seat(seat):
    m = re.fullmatch(r'table(\d+)_seat(\d+)', seat or '')
    return f'{m.group(1)}번 테이블 {m.group(2)}번 자리' if m else str(seat)


def safety_lock(agent, bb, kind, reason):
    """안전 잠금 (사람에게 요청하는 것이 아니다): 비상 정지, 팔 안전 자세 확인 실패, 정지 확인 실패.
    모든 동작을 막고 남은 작업을 멈춘다. /ts/human_ok 가 와야 풀린다. 끝날 때 ReportDone 이 이유를 한 번 말한다."""
    if bb.get('abort_kind') not in ('stuck', 'arm', 'estop'):
        bb['abort'], bb['abort_kind'] = reason, kind
    latch(kind, reason)


def make_pose(p, frame=None):
    msg = PoseStamped()
    msg.header.frame_id = frame or PLACES.get('frame', 'map')
    msg.pose.position.x = float(p['x'])
    msg.pose.position.y = float(p['y'])
    yaw = math.radians(float(p.get('yaw_deg', 0.0)))
    msg.pose.orientation.z = math.sin(yaw / 2)
    msg.pose.orientation.w = math.cos(yaw / 2)
    return msg


def seat_entry(seat):
    m = re.fullmatch(r'table(\d+)_seat(\d+)', seat)
    return PLACES['tables'][int(m.group(1))]['seats'][int(m.group(2))]


def ko_stage(key):
    return CFG['stage_names'].get(key, key)


# ---------------------------------------------------------------- 정지 보장 (동작 잠금) ------------------------------------------
# 결론: 로봇을 움직이는 명령(주행·맞추기·찾기·집기·놓기·팔 접기)은 한 번에 하나만 보낸다. 앞 명령이 "끝났다"는 확인을
#       서버에서 받기 전에는 다음 명령을 보내지 않는다. 확인이 끝내 안 오면 중단하고 사람을 부른다.
# 어떻게:
#  1. 명령을 보낼 때 MOTION.begin() 으로 표(token)를 하나 받는다. 표가 하나라도 안 끝났으면 다른 노드는 명령을 못 보내고 기다린다.
#  2. 시간 초과·상위 단계 중단(halt) 때는 MOTION.request_stop() 으로 취소를 보내고, 그 표는 "멈추는 중"이 된다.
#     표는 서버가 goal 의 끝 상태(취소됨·실패·성공 결과)를 돌려줘야 지워진다. 취소를 보냈다는 것만으로는 지우지 않는다.
#  3. goal 응답(받아들임)이 늦게 와서, 이미 포기한 goal 의 핸들이 나중에 도착하면 그 자리에서 바로 취소하고 끝날 때까지 지켜본다.
#     응답은 표 번호로 찾아가므로 옛 goal 의 응답이 새 goal 이나 노드 상태를 바꾸지 못한다 (노드 상태는 BT tick 에서만 바꾼다).
#  4. "멈추는 중"인 표가 stop_confirm_timeout_s 안에 안 끝나면 bb['abort'] 를 남기고 잠금(LATCH)을 건다.
#     잠금이 걸리면 어떤 노드도 움직이는 명령을 보내지 않는다 (팔 정리·주행·다시 시도 모두). 사람이 /ts/human_ok 를 보내야 풀린다.
# halt() 는 프레임워크에서 동기(바로 끝나야 함)라서 그 안에서 기다릴 수 없다. 그래서 기다림은 "다음에 움직이려는 노드"가 한다.

LATCH = {'reason': None, 'kind': None}   # 사람 확인 전까지 모든 동작을 막는 잠금 (정지 확인 실패, 팔 정리 실패)


def latch(kind, reason):
    if not LATCH['reason']:
        LATCH.update(kind=kind, reason=reason)


STOP = {'req': False}    # 앱 멈춤 (/ts/demo/stop) 을 받았나. 새 주문을 받으면 지운다


def blocked_reason(bb):
    """움직이는 명령을 보내면 안 되는 이유 (없으면 None)."""
    if LATCH['reason']:
        return LATCH['reason']
    if STOP['req']:
        return '정지 요청 (/ts/demo/stop)'
    if bb.get('arm_state') == 'unknown':
        return '팔 상태 모름'
    return None


# ---------------------------------------------------------------- BT 단계 /ts/phase (11/26 리드) ------------------------------------
# 결론: 지금 로봇이 주행 중인지 (drive), 팔이 일하는지 (arm), 쉬는지 (idle) 를 /ts/phase (std_msgs/String, transient_local) 로 한 줄 낸다.
#       Nav2 쪽 (ts_dock_detector) 은 arm 동안 라이다 계산을 쉬고, 팔 쪽은 drive 동안 YOLO·확인을 쉰다 → Jetson CPU 를 나눠 쓴다.
# 한 곳에서만 정한다: 움직이는 명령은 모두 MOTION.begin(이름, key) 를 거치므로 거기서 key 로 단계를 고른다.
#   arm   = find, pick, place, fold, carry (찾기·집기·놓기·팔 접기·쥔 채 자세)
#   drive = 그 밖 (nav, spin, dock, park, align, relocalize). MOTION 을 안 쓰는 LeaveStation (cmd_vel)·FindFurniture 는 시작할 때 직접 부른다.
#   idle  = 시작 때 한 번, 주문을 기다리는 동안, 결과 보고 (끝·포기·중단) 뒤.
# 바뀔 때만 낸다. 동작이 끝나도 다음 동작이 시작될 때까지 앞 단계를 유지한다 (예: 도킹이 끝난 뒤 찾기 전까지 drive).
ARM_KEYS = ('find', 'pick', 'place', 'fold', 'carry')
PHASE = {'pub': None, 'cur': None, 'log': None, 'history': []}


def phase_of(key):
    return 'arm' if key in ARM_KEYS else 'drive'


def init_phase(agent):
    """/ts/phase 발행자를 만들고 idle 을 한 번 낸다 (늦게 뜬 구독자도 transient_local 로 마지막 값을 받는다)."""
    if PHASE['pub'] is None:
        node = agent.ros_bridge.node
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        PHASE['pub'], PHASE['log'] = node.create_publisher(String, CFG['names']['phase'], latched), node.get_logger()
        set_phase('idle', force=True)


def set_phase(phase, force=False):
    if phase == PHASE['cur'] and not force:
        return
    PHASE['cur'] = phase
    if PHASE['pub'] is None:
        return
    PHASE['pub'].publish(String(data=phase))
    PHASE['history'].append(phase)
    PHASE['log'].info(f'단계 {CFG["names"]["phase"]}: {phase}')


class MotionLock:
    def __init__(self):
        self._lock = threading.RLock()
        self._entries = {}       # token -> 표 (dict)
        self._next = 0
        self._events = []        # 콜백 스레드에서 생긴 일. BT tick 에서 say() 로 내보낸다 (로그 함수를 한 곳에서만 부르려고)

    def begin(self, name, key, kind='action'):
        set_phase(phase_of(key))     # 움직이는 명령은 모두 여기를 지난다 → /ts/phase 를 한 곳에서 정한다
        with self._lock:
            self._next += 1
            tk = self._next
            self._entries[tk] = {'name': name, 'key': key, 'kind': kind, 'handle': None, 'result_future': None,
                                 'future': None, 'rejected': False, 'done': False, 'status': None, 'result': None,
                                 'stopping': False, 't_stop': None, 'stuck': False, 'owned': True, 'feedback': None, 't_fb': None}
            return tk

    def get(self, tk):
        with self._lock:
            e = self._entries.get(tk)
            if e is not None:
                self._check(e)
            return e

    def _check(self, e):
        if e['done']:
            return True
        if e['rejected']:
            e['done'] = True
        elif e['result_future'] is not None and e['result_future'].done():
            r = e['result_future'].result()
            e['status'], e['result'] = (r.status, r.result) if r is not None else (None, None)
            e['done'] = True
        elif e['kind'] == 'service' and e['future'] is not None and e['future'].done():
            e['done'] = True
        return e['done']

    def on_goal_response(self, tk, future):
        """goal 응답 콜백 (ROS 스레드). 노드 상태는 건드리지 않고 표만 고친다."""
        cancel = None
        with self._lock:
            e = self._entries.get(tk)
            try:
                handle = future.result()
            except Exception as ex:  # noqa: BLE001
                handle = None
                self._events.append(('warn', f'{e["name"] if e else tk}: goal 응답 오류 {ex}'))
            if e is None:
                return
            if handle is None or not handle.accepted:
                e['rejected'] = True
                return
            e['handle'] = handle
            e['result_future'] = handle.get_result_async()
            if e['stopping']:
                # 이미 포기한 goal 의 응답이 늦게 왔다 → 바로 취소하고 끝날 때까지 지켜본다
                cancel = handle
                self._events.append(('warn', f'{e["name"]}: 포기한 뒤에 goal 응답이 늦게 옴 → 바로 취소'))
        if cancel is not None:
            cancel.cancel_goal_async()

    def on_feedback(self, tk, msg):
        """feedback 콜백 (ROS 스레드): 마지막 feedback 만 표에 적는다 (Nav2 남은 거리 → 제자리걸음 판정)."""
        with self._lock:
            e = self._entries.get(tk)
            if e is not None:
                e['feedback'], e['t_fb'] = msg.feedback, time.monotonic()

    def attach_future(self, tk, future):
        with self._lock:
            self._entries[tk]['future'] = future

    def request_stop(self, tk, why):
        """취소를 보내고 '멈추는 중'으로 둔다. 표는 서버가 끝 상태를 알려 줄 때 지워진다."""
        cancel = None
        with self._lock:
            e = self._entries.get(tk)
            if e is None or self._check(e) or e['stopping']:
                return
            e['stopping'], e['t_stop'] = True, time.monotonic()
            if e['handle'] is not None:
                cancel = e['handle']
                self._events.append(('warn', f'{e["name"]}: 정지 요청 ({why}) — 멈춤 확인 전에는 다음 동작을 보내지 않음'))
            elif e['kind'] == 'action':
                self._events.append(('warn', f'{e["name"]}: 정지 요청 ({why}) — goal 응답이 아직 없음. 오면 바로 취소'))
            else:
                self._events.append(('warn', f'{e["name"]}: 서비스는 취소할 수 없어 끝날 때까지 기다림 ({why})'))
        if cancel is not None:
            cancel.cancel_goal_async()

    def release(self, tk, owned=False):
        """노드가 표를 놓는다. 끝난 표는 지우고, 안 끝난 표는 주인 없이 '멈추는 중'으로 남긴다."""
        with self._lock:
            e = self._entries.get(tk)
            if e is None:
                return
            if self._check(e):
                del self._entries[tk]
            else:
                e['owned'] = owned

    def busy(self, exclude=None):
        """끝나지 않은 동작 이름 목록 (있으면 새 동작을 보내지 않는다)."""
        with self._lock:
            names = []
            for tk, e in list(self._entries.items()):
                if tk == exclude:
                    continue
                if self._check(e) and not e['owned']:
                    self._events.append(('info', f'{e["name"]}: 멈춤 확인됨 (상태 {e["status"]})'))
                    del self._entries[tk]
                    continue
                if not e['done']:
                    names.append(e['name'])
            return names

    def poll(self, agent, bb):
        """BT tick 에서 부른다: 콜백 소식을 로그로 내보내고, 정지 확인 시간을 넘긴 표가 있으면 중단·잠금."""
        self.busy()
        limit = float(CFG['stop_confirm_timeout_s'])
        stuck = []
        with self._lock:
            ev, self._events = self._events, []
            for e in self._entries.values():
                if e['stopping'] and not e['done'] and not e['stuck'] and time.monotonic() - e['t_stop'] > limit:
                    e['stuck'] = True
                    stuck.append(e)
        for level, text in ev:
            say(agent, text, level)
        for e in stuck:
            msg = f'{ko_stage(e["key"])} 정지 확인 실패'
            say(agent, f'{e["name"]}: 취소 뒤 {limit:.0f} s 안에 멈춤 확인이 안 옴 → 안전 잠금, 제자리 정지', 'error')
            if not LATCH['reason']:
                safety_lock(agent, bb, 'stuck', msg)
            if e['key'] in ('find', 'pick', 'place', 'fold', 'carry'):
                bb['arm_state'] = 'unknown'
            if e['key'] in ('pick', 'place', 'carry'):
                bb['holding'] = None

    def is_stuck(self, tk):
        with self._lock:
            e = self._entries.get(tk)
            return bool(e and e['stuck'])

    def clear(self):
        with self._lock:
            self._entries.clear()


MOTION = MotionLock()


def wait_for_motion_slot(node, agent, bb, exclude=None):
    """움직이는 명령을 보내도 되나. 안 되면 이유를 한 번 말하고 False (노드는 RUNNING 으로 기다린다)."""
    busy = MOTION.busy(exclude)
    if busy:
        if not getattr(node, '_said_wait', False):
            say(agent, f'{node.name}: 앞 동작({", ".join(busy)})이 멈춘 것을 확인할 때까지 기다림')
            node._said_wait = True
        return False
    node._said_wait = False
    return True


# ---------------------------------------------------------------- 리플랜: 세계 모델 ---------------------------------------------------
# 11/19 PPA 재설계로 예전 Replan 한 노드가 하던 일을 셋으로 나눴다 (docs/design/bt-ppa.md "바뀐 점"):
#  ① 다시 시도할 방법 고르기 → set_one_item.xml 의 Fallback 자식 (UseMethod 가 "이 방법을 지금 써도 되나"만 본다)
#  ② 이 작업을 다시/넘김/미룸/포기 → task_outcome.xml 의 조건 노드 + Fallback (Decide 는 고른 결과를 적기만 한다)
#  ③ 남은 작업 순서 → SortQueue (seat_first + 시간 목표). 시간 상한을 넘을 것 같으면 TimeEnough 실패 → DropLowPriority
# 판단 근거는 blackboard 의 세계 모델이다 (주문마다 새로 만든다):
#  supply[물건]   = {status: unknown|available|empty, not_found_count, bad_candidates, candidates_total, gave_up, told}
#  seat_state[자리] = {nav_fail_count, blocked, final_try, gave_up}   (nav_fail_count 는 자리로 가는 이동·주차가 실패할 때마다 +1)
#  history['물건@자리'] = 시도(방법)마다 {attempt, round, strategy, candidate, stage, reason, holding, result}
#  deferred / given_up / dropped = 미룬 작업 / 포기한 작업 / 시간 때문에 뺀 작업 (끝에 결과 기록과 음성 안내에 쓴다)
# 쥐고 있거나(holding) 쥐었는지 모르거나 중단(abort)·잠금이면 이 결정들이 안전 규칙을 바꾸지 않는다: 미루기·순서 바꾸기는 빈손일 때만,
# 쥔 채로는 같은 물건이 필요한 작업으로만 넘긴다(retarget), 중단은 그대로 중단.


def RP():
    return CFG['replan']


def replan_on():
    return bool(RP().get('enabled'))


def rule_on(name):
    return replan_on() and RP().get('rules', {}).get(name, True)


def tkey(t):
    return f'{t["item"]}@{t["seat"]}'


def josa(word, pair):
    """받침 따라 조사 고르기: josa('숟가락', '을를') → '숟가락을'."""
    ch = word[-1] if word else ''
    has = '가' <= ch <= '힣' and (ord(ch) - 0xAC00) % 28 != 0
    return word + (pair[0] if has else pair[1])


def init_world(bb):
    bb['supply'] = {it: {'status': 'unknown', 'not_found_count': 0, 'bad_candidates': [], 'candidates_total': 0,
                         'gave_up': False, 'told': False} for it in order_items(bb)}
    bb['seat_state'] = {s: {'nav_fail_count': 0, 'blocked': False, 'final_try': False, 'gave_up': False} for s in bb['seats']}
    bb['history'] = {}
    bb['replans'] = []
    bb['dropped'] = []
    bb['deferred'] = []
    bb['given_up'] = []
    bb['plan'] = None
    bb['episode'] = []
    bb['all_done'] = False


def note_replan(agent, bb, rule, text):
    """리플랜 결정 하나를 로그("리플랜: …")와 결과 기록(bb['replans'])에 남긴다."""
    bb.setdefault('replans', []).append({'t': round(time.monotonic() - bb.get('t0', time.monotonic()), 1),
                                         'time': datetime.now().isoformat(timespec='seconds'), 'rule': rule, 'text': text})
    say(agent, f'리플랜: {text}')


def spot_of(item):
    if PLACES.get('holder_spots'):
        return CFG['item_spot'].get(item, next(iter(PLACES['holder_spots'])))
    return 'holder'


def spot_pose(spot):
    if spot in (PLACES.get('holder_spots') or {}):
        return PLACES['holder_spots'][spot]['approach']
    return PLACES['holder']


def spot_alt_pose(spot):
    """다시 들어올 때 들르는 경유점: places.yaml 의 approach_alt, 없으면 서는 방향 반대로 backoff_m 물러난 점."""
    e = (PLACES.get('holder_spots') or {}).get(spot) or {}
    if e.get('approach_alt'):
        return e['approach_alt'], 'approach_alt'
    p = spot_pose(spot)
    yaw = math.radians(float(p.get('yaw_deg', 0.0)))
    d = float(RP()['backoff_m'])
    return {'x': float(p['x']) - d * math.cos(yaw), 'y': float(p['y']) - d * math.sin(yaw), 'yaw_deg': p.get('yaw_deg', 0.0)}, \
        f'{d:.2f} m 뒤'


def first_candidate(bb, item):
    sup = bb['supply'][item]
    i = 0
    while i in sup['bad_candidates']:
        i += 1
    if sup['candidates_total'] and i >= sup['candidates_total']:
        i = 0      # 후보를 다 써 봤다 → 처음부터 (확인 필요: 실제 인식 서버의 후보 수)
    return i


def behind_target(bb):
    """시간 목표(time_target_s_per_seat × 자리 수)보다 늦어질 것 같으면 그 설명, 아니면 None.
    지금까지 성공한 작업의 평균 시간 × 남은 작업 수 + 지난 시간 > 목표."""
    per_seat = RP().get('time_target_s_per_seat')
    if not per_seat or not bb.get('queue'):
        return None
    times = [r['time_s'] for r in bb.get('records', []) if r['result'] == 'success']
    if not times:
        return None
    target = float(per_seat) * len(bb['seats'])
    proj = time.monotonic() - bb['t0'] + sum(times) / len(times) * len(bb['queue'])
    return f'예상 {proj:.0f} s > 목표 {target:.0f} s' if proj > target else None


def sort_queue(bb):
    """남은 작업 순서: 미룬 것(막힌 자리 < 빈 물건)은 뒤로, 나머지는 replan.order 대로. 같은 조건이면 원래 순서.
    시간 목표보다 늦으면 seat_first 대신 물건 우선순위 순 (모든 자리에 중요한 물건부터)."""
    items, seats = CFG['items'], bb['seats']
    seat_first = replan_on() and RP().get('order') == 'seat_first' and not bb.get('behind')

    def key(t):
        ss = bb['seat_state'].get(t['seat'], {})
        rank = 0
        if ss.get('blocked') and not ss.get('final_try'):
            rank = 1
        if t.get('deferred_n'):
            rank = max(rank, 1)            # R-defer 로 미룬 작업은 다른 작업 뒤로
        if bb['supply'].get(t['item'], {}).get('status') == 'empty':
            rank = 2
        ip = items.index(t['item']) if t['item'] in items else len(items)
        si = seats.index(t['seat']) if t['seat'] in seats else len(seats)
        return (rank, si, ip) if seat_first else (rank, ip, si)
    bb['queue'].sort(key=key)


def make_queue(seats, items=None):
    items = list(items or CFG['items'])
    if replan_on() and RP().get('order') == 'seat_first':
        return [{'item': it, 'seat': s} for s in seats for it in items]
    # 물건 우선순위가 바깥 반복: 접시를 자리마다 다 놓고 → 컵 → 수저 (세팅 순서는 상관없어 우선순위 방식, 피드백 11)
    return [{'item': it, 'seat': s} for it in items for s in seats]


def order_items(bb):
    """이번 주문의 물건 (주문에 이름이 있으면 그것, 없으면 CFG items). 순서는 CFG items 우선순위."""
    return list(bb.get('items') or CFG['items'])


# 주문 글의 물건 이름 (11/26 리드): item_names (접시·컵·숟가락·젓가락) + 영어 키 + 아래 묶음 이름
ORDER_ALIASES = {'수저': ['spoon', 'chopsticks'], '종이컵': ['cup'], '숟갈': ['spoon'], '물컵': ['cup']}
# 주문 글에 늘 들어가는 말 (물건이 아니지만 모른다고 알리지 않음)
ORDER_WORDS = {'테이블', '번', '명', '자리', '세팅', '인분', '인', '주문', '해줘', '해', '주세요', 'table', 'seat', 'seats', 'people', 'person'}


def parse_order_items(text):
    """주문 글에서 물건 이름을 찾는다 → (물건 목록 (CFG items 우선순위 순, 중복 없음), 모르는 낱말 목록).
    이름이 하나도 없으면 물건 목록은 [] (= 예전처럼 CFG items 전부). 나눔: 빈칸·쉼표·가운뎃점 (· ･ ・).
    예: "1번 테이블 1명 컵 접시" → [plate, cup], "1 1 cup,plate" → [plate, cup], "1 1 수저" → [spoon, chopsticks]."""
    names = {}
    for k, v in (CFG.get('item_names') or {}).items():
        names[str(v)] = [k]
        names[k.lower()] = [k]
    for it in CFG['items']:
        names.setdefault(it.lower(), [it])
    for k, v in ORDER_ALIASES.items():
        names.setdefault(k, list(v))
    want, unknown = set(), []
    for w in re.split(r'[\s,·･・、/]+', text or ''):
        w = w.strip()
        if not w or re.search(r'\d', w) or w.lower() in ORDER_WORDS:
            continue
        hit = names.get(w) or names.get(w.lower())
        if hit:
            want.update(hit)
        else:
            unknown.append(w)
    prio = list(CFG['items']) + [k for k in (CFG.get('item_names') or {}) if k not in CFG['items']]
    return [it for it in prio if it in want], unknown


def time_limit_s(bb):
    """주문 하나의 시간 상한 (초). time_budget_s 가 있으면 그것, 없으면 time_limit_s_per_seat × 자리 수. None 이면 안 봄."""
    if RP().get('time_budget_s'):
        return float(RP()['time_budget_s'])
    per = RP().get('time_limit_s_per_seat')
    return float(per) * len(bb.get('seats', [])) if per else None


def budget_short(bb, just_done_s=None):
    """R-budget 판단: 시간 상한을 넘을 것 같거나 배터리가 낮으면 (이유, 남길 작업 수). 괜찮으면 None."""
    if not rule_on('budget') or not bb.get('queue') or bb.get('abort'):
        return None
    v, vmin = bb.get('battery_v'), RP().get('battery_drop_v')
    if v is not None and vmin is not None and v < float(vmin):
        return f'배터리 {v:.1f} V < {float(vmin):.1f} V', 0
    budget = time_limit_s(bb)
    if not budget:
        return None
    elapsed = time.monotonic() - bb['t0']
    times = [r['time_s'] for r in bb.get('records', []) if r['result'] == 'success']
    if just_done_s is not None:          # 방금 끝난 작업 (아직 records 에 안 들어감)
        times.append(just_done_s)
    if not times:
        return None
    per = sum(times) / len(times)
    left = budget - elapsed - float(RP().get('home_reserve_s') or 0)
    k = max(0, int(left // per))
    if k >= len(bb['queue']):
        return None
    return f'남은 시간 {max(0, left):.0f} s, 작업당 약 {per:.0f} s → {k}개만 가능', k


def drop_low_priority(agent, bb, why, keep):
    """우선순위 낮은 물건부터 남은 작업을 뺀다 (실패가 아니라 dropped). 끝에 ReportDone 이 무엇을 뺐는지 말한다."""
    items = CFG['items']
    by_prio = sorted(bb['queue'], key=lambda t: (items.index(t['item']) if t['item'] in items else 99))
    kept, drop = by_prio[:keep], by_prio[keep:]
    bb['queue'] = [t for t in bb['queue'] if any(t is k for k in kept)]
    for t in drop:
        bb['dropped'].append(dict(item=t['item'], seat=t['seat'], reason=why))
    bb['budget_out'] = True
    note_replan(agent, bb, 'R-budget', f'{why} → 우선순위 낮은 것부터 뺌: ' + ', '.join(tkey(t) for t in drop))


def allowed_attempts(t, default=None):
    """작업 하나에 쓸 수 있는 시도(방법) 수: 빈 물건 확인 1, 완료 확인으로 다시 넣은 작업 recheck_attempts, 그 밖 max_attempts."""
    if t.get('probe'):
        return 1
    return int(t.get('max_attempts') or default or CFG['max_attempts'])


def round_tries(bb, t):
    """이번 라운드에서 이 작업에 쓴 시도(방법) 기록 (결과 기록의 strategies)."""
    return [h for h in bb.get('history', {}).get(tkey(t), []) if h['round'] == bb.get('round', 0)]


def task_tries(bb, t):
    """이 작업을 이번에 꺼낸 뒤 쓴 시도(방법) 기록. 시도 횟수는 이것으로 센다 (미뤘다가 다시 꺼내면 0 부터)."""
    return bb.get('history', {}).get(tkey(t), [])[bb.get('task_hist0', 0):]


def last_stage(bb):
    return (bb.get('last_fail') or {}).get('stage') or ''


MEMO_PATH = os.path.expanduser('~/.config/ts_demo/item_memo.json')   # 12/12 리드: BT 를 다시 켜도 남게
try:
    ITEM_MEMO = {k: tuple(v) for k, v in json.load(open(MEMO_PATH)).items()}
except Exception:
    ITEM_MEMO = {}      # 물건 → (map x, y, 본 시각 time.time(), 어떻게 봤나)


def memo_reset():
    """12/15 리드: 물건 자리 기억을 모두 지운다 (/ts/memo/reset)."""
    n = len(ITEM_MEMO)
    ITEM_MEMO.clear()
    try:
        json.dump(ITEM_MEMO, open(MEMO_PATH, 'w'), ensure_ascii=False)
    except Exception as e:  # noqa: BLE001
        print(f'[기억] 리셋: 파일 못 씀 {e!r}', flush=True)
    print(f'[기억] 리셋: {n} 개 지움 → 다음 작업은 처음 옆면 ① 부터', flush=True)


def memo_item(bb, w, how):
    """물건 자리를 기억한다 (map x, y)."""
    if w is not None and bb.get('task'):
        ITEM_MEMO[bb['task']['item']] = (float(w[0]), float(w[1]), time.time(), how)
        try:
            os.makedirs(os.path.dirname(MEMO_PATH), exist_ok=True)
            json.dump(ITEM_MEMO, open(MEMO_PATH, 'w'), ensure_ascii=False)
        except Exception:
            pass


def memo_spot(bb):
    """기억한 자리에 닿는 옆면 (판 안쪽이 가장 얕은 것). 기억이 없거나 오래됐거나 닿는 옆면이 없으면 None."""
    item = bb['task']['item']
    m = ITEM_MEMO.get(item)
    if m is None or time.time() - m[2] > float(CFG['dock'].get('memo_s', 3600.0)):
        return None
    cands = []
    for n, e in side_spots():
        if e.get('blocked'):
            continue
        ok, depth, _ = side_reach(n, (m[0], m[1]), item)
        if ok:
            cands.append((depth, n))
    return min(cands)[1] if cands else None


def station_of(bb, kind):
    """지금 작업의 서는 곳 이름: kind=holder → holder_s1~s4 (없으면 holder), seat → table1_seat1 …
    12/12 리드: 정한 옆면이 없으면, 기억한 물건 자리에 닿는 옆면부터 (처음부터 ① 로 갔다가 ② 로 옮기는 왕복을 줄임)."""
    if kind == 'seat':
        return bb['task']['seat']
    pl = bb.get('plan') or {}
    if pl.get('spot'):
        return pl['spot']
    n = memo_spot(bb)
    if n is not None:
        m = ITEM_MEMO[bb['task']['item']]
        bb['plan'] = dict(pl, spot=n, candidate_index=0)
        print(f'[기억] {bb["task"]["item"]} 를 ({m[0]:.2f}, {m[1]:.2f}) 에서 봄 ({m[3]}, {time.time() - m[2]:.0f} s 전) → 처음부터 {side_label(n)}', flush=True)
        return n
    return spot_of(bb['task']['item'])


# ---------------------------------------------------------------- 식기함 옆면 (물건 위치 시나리오 ①~④, 11/24 팀장) ------------------

SIDE_KO = {1: '① 처음 옆면(판 오른쪽 긴 옆면)', 2: '② 반대 긴 옆면', 3: '③ 위 짧은 옆면', 4: '④ 아래 짧은 옆면'}


def side_spots():
    """식기함 옆면 서는 자리 [(이름, 항목)], 시나리오 번호(side) 순. side 가 없는 자리는 뺀다."""
    hs = PLACES.get('holder_spots') or {}
    return sorted(((n, e) for n, e in hs.items() if e.get('side')), key=lambda x: int(x[1]['side']))


def side_label(spot):
    e = (PLACES.get('holder_spots') or {}).get(spot) or {}
    return SIDE_KO.get(int(e['side']), spot) if e.get('side') else spot


def object_world(bb):
    """찾은 물체 위치 (map x, y) = 지금 주차한 옆면 출발점 + FindObject 결과 (base_link). 모르면 None."""
    p, spot = bb.get('object_pose'), bb.get('parked')
    if p is None:
        return None
    ox, oy = float(p.pose.position.x), float(p.pose.position.y)
    if not p.header.frame_id:                  # 찾았지만 자리를 모름 (진짜 팔 다리: 팔 목록에 xyz 가 없을 때)
        return None
    if p.header.frame_id == PLACES.get('frame', 'map'):
        return ox, oy
    if spot not in (PLACES.get('holder_spots') or {}):
        return None
    a = spot_pose(spot)
    yaw = math.radians(float(a.get('yaw_deg', 0.0)))
    return (float(a['x']) + math.cos(yaw) * ox - math.sin(yaw) * oy, float(a['y']) + math.sin(yaw) * ox + math.cos(yaw) * oy)


_ARM_PLAN = {'mod': None, 'why': None}


def arm_plan():
    """실제 팔이 쓰는 표준 접근 자세 계획 (approach_plan.py, ACT 실행기·손목 노드와 같은 파일). 못 불러오면 None.
    저장소: table_setting_ws/src/ts_webots_sim/scripts. LIMO: ~/ts_demo/bt/ts_webots_sim/scripts (같은 상대 경로, md5 같게). TS_ARM_IK_DIR 로 바꿈."""
    if _ARM_PLAN['mod'] is None and _ARM_PLAN['why'] is None:
        import importlib
        import sys
        d = os.environ.get('TS_ARM_IK_DIR') or os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..',
                                                                              'ts_webots_sim', 'scripts'))
        try:
            if d not in sys.path:
                sys.path.append(d)
            _ARM_PLAN['mod'] = importlib.import_module('approach_plan')
        except Exception as e:  # noqa: BLE001
            _ARM_PLAN['why'] = f'{d}: {e!r}'
    return _ARM_PLAN['mod']


def side_reach(spot, w, kind='cup'):
    """옆면 spot 에 섰을 때 팔이 물체 w (map) 에 닿나 → (닿음, 깊이 m, 앞뒤 m). 판은 LIMO 왼편.
    12/11: 실제 팔과 같은 판단으로 바꿈. 예전 규칙 (깊이 <= reach.depth_m 0.16, 간격 reach.gap_m 0.03) 은 흉내 팔 값이라
      ② 를 '깊이 12 cm 닿음' 으로 골랐는데 실제 팔은 안 닿음 (12/11 14:13 컵, 실제 도킹 간격 6 cm, 다시 잰 깊이 18 cm).
      지금: 주차 자리 (approach) 에서 본 물체 base_link (앞, 왼) 로 approach_plan 의 표준 접근 자세 IK 를 풀고 (ACT 실행기와 같은 함수·높이),
      옆면 안에서 (길이/2 - side_end_m + along_m) 까지 앞뒤로 옮겨 풀리면 닿음. 파일을 못 불러오면 예전 규칙.
    깊이 = 판 가장자리에서 판 안쪽 (LIMO 가운데에서 왼쪽 거리 - 몸 반폭 - 실제 도킹 간격 dock.gap_m), 기록·정렬용.
    앞뒤 = LIMO 가운데에서 앞(+)."""
    R = CFG['reach']
    e = PLACES['holder_spots'][spot]
    a = e['approach']
    yaw = math.radians(float(a.get('yaw_deg', 0.0)))
    dx, dy = w[0] - float(a['x']), w[1] - float(a['y'])
    lat = -math.sin(yaw) * dx + math.cos(yaw) * dy
    fwd = math.cos(yaw) * dx + math.sin(yaw) * dy
    gap = float((CFG.get('dock') or {}).get('gap_m', R['gap_m']))
    depth = lat - float(R['body_half_w_m']) - gap
    lim = max(0.0, float(e.get('side_len_m', 0.60)) / 2 - float(R['side_end_m']))
    ap = arm_plan()
    if ap is not None:
        L = lim + float(R['along_m'])
        for k in range(0, int(round(L * 100)) + 1):          # 앞뒤로 덜 옮기는 쪽부터 1 cm 씩 (approach_plan.need_move 와 같은 약속)
            for sgn in ((1,) if k == 0 else (1, -1)):
                sh = sgn * 0.01 * k
                try:
                    ap._solve_any(kind, (fwd - sh, lat), ap.BOARD_Z_FIXED, ap.h0_of(kind), ap.AP.PITCH0, None, None, None)
                    return True, depth, fwd
                except ValueError:
                    continue
        return False, depth, fwd
    s_want = fwd - float(R['taught_x_m'])
    over = max(0.0, abs(s_want) - lim)
    return depth <= float(R['depth_m']) and over <= float(R['along_m']), depth, fwd


# ---------------------------------------------------------------- 가구 지도로 서는 자리 계산 (Nav2 도킹, 11/25) ---------------------
# 결론: 식기함 네 면 (holder_s1~s4) 과 식탁 자리 (tables[n].seats[1·2]) 의 주차 자리를 가구 위치에서 계산해 PLACES 를 덮어쓴다.
#   가구 위치는 위치 추정 노드가 쓰는 것과 같은 것 (/ts/localizer/furniture_list, map 틀). 가구는 항상 LIMO 왼편, 간격 gap_m.
#   ① 출발 쪽 긴 면 ② 반대 긴 면 ③ 출발에서 먼 짧은 면 ④ 가까운 짧은 면 (nav2_scenario_test.py order_holder 와 같은 규칙).
#   식탁 자리 = 긴 면마다 1자리, 면 가운데 (ADR-7: 65 cm 면에 40 cm 자리는 하나). 자리 1 = 출발 쪽 긴 면.
#   목록이 안 왔으면 places.yaml 값을 그대로 쓴다 (흉내 서버 시험).

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def furniture_sides(cx, cy, yaw, size):
    """가구 네 옆면의 주차 자리 [(이름, x, y, LIMO 방향 rad, 면 길이, 앞 끝까지)]. 가구가 LIMO 왼편 (바깥 방향 m, 왼쪽 = -m)."""
    D = CFG['dock']
    u = (math.cos(yaw), math.sin(yaw))
    n = (-u[1], u[0])
    out = []
    for name, m, half, length in (('long+', n, size[1] / 2, size[0]), ('long-', (-n[0], -n[1]), size[1] / 2, size[0]),
                                  ('short+', u, size[0] / 2, size[1]), ('short-', (-u[0], -u[1]), size[0] / 2, size[1])):
        d = half + float(D['gap_m']) + float(D['body_half_w_m'])
        h = wrap(math.atan2(m[1], m[0]) + math.pi / 2)
        out.append((name, cx + m[0] * d, cy + m[1] * d, h, length, length / 2))
    return out


def place_targets(x, y, h):
    """주차 자리 (x, y, LIMO 방향 h, 가구는 LIMO 왼편) 에서 본 자리 안 놓을 곳 {물건: {x, y, yaw_deg}} (map).
    예전에는 places.yaml 의 시뮬 값을 그대로 써서 실물 가구 지도와 안 맞았다 (11/26). 옆면 가운데 = 주차 자리 + 왼쪽 (몸 반폭 + 간격)."""
    D = CFG['dock']
    fx, fy, lx, ly = math.cos(h), math.sin(h), -math.sin(h), math.cos(h)
    out = {}
    for it, L in (CFG.get('place_layout') or {}).items():
        side = float(D['body_half_w_m']) + float(D['gap_m']) + float(L['v'])
        yaw = h + (math.pi / 2 if L.get('yaw') == 'inward' else 0.0)
        out[it] = {'x': round(x + fx * float(L['u']) + lx * side, 4), 'y': round(y + fy * float(L['u']) + ly * side, 4),
                   'yaw_deg': round(math.degrees(wrap(yaw)), 2)}
    return out


def _spot(x, y, h, length, far, label):
    return {'x': round(x, 4), 'y': round(y, 4), 'yaw_deg': round(math.degrees(h), 2)}, \
        {'side_len_m': length, 'far_m': far, 'label': label}


FURN = {'list': None, 'sig': None}

# ---------------------------------------------------------------- 시연장 벽 지도로 대기 자리 당기기 (12/11) ------------------------------
# 12/11 리드: '④ 쓸 수 있는데 제자리 회전 쓰면 되잖아'. ④ 대기 자리 (주차 자리 1 m 뒤) 가 위쪽 벽에 붙어 설 수 없었다.
# 옆면마다 대기 자리의 제자리 회전 원 (반지름 rot_r) 과 대기→주차 줄의 몸 폭이 벽 지도 빈칸인지 보고, 막히면 대기 거리를
# 0.1 m 씩 줄인다 (최소 stage_min_m). 다 막히면 그 옆면은 blocked. 벽 지도 = 가구를 뺀 room_1204_clean (가구는 움직임).
# map(BT·위치 추정) ↔ room: T = home(map, poses.yaml) ∘ home(room, home_1204.json)^-1, room = T^-1 ∘ map (ts_localizer 와 같은 식)
_ROOM = {'m': None, 'why': None}


def _cmp(a, b):
    c, s_ = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s_ * b[1], a[1] + s_ * b[0] + c * b[1], a[2] + b[2])


def _inv(a):
    c, s_ = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s_ * a[1], s_ * a[0] - c * a[1], -a[2])


def _room():
    if _ROOM['m'] is None and _ROOM['why'] is None:
        try:
            import numpy as _np
            here = os.path.dirname(os.path.abspath(__file__))
            cands = [os.environ.get('TS_ROOM_MAP_DIR') or '', os.path.expanduser('~/ts_demo/nav2/maps'),
                     os.path.normpath(os.path.join(here, '..', '..', '..', 'ts_demo', 'nav2', 'maps'))]
            d = next(c for c in cands if c and os.path.exists(os.path.join(c, 'room_1204_clean.yaml')))
            meta = yaml.safe_load(open(os.path.join(d, 'room_1204_clean.yaml')))
            raw = open(os.path.join(d, meta['image']), 'rb').read()
            parts, i = [], 0                       # PGM (P5): 머리 4 토막 (P5, 너비, 높이, 최댓값) 뒤가 픽셀
            while len(parts) < 4:
                while raw[i:i + 1].isspace():
                    i += 1
                if raw[i:i + 1] == b'#':
                    i = raw.index(b'\n', i) + 1
                    continue
                j = i
                while not raw[j:j + 1].isspace():
                    j += 1
                parts.append(raw[i:j]); i = j
            w, h = int(parts[1]), int(parts[2])
            img = _np.frombuffer(raw[i + 1:i + 1 + w * h], dtype=_np.uint8).reshape(h, w)
            hr = json.load(open(os.path.join(d, 'home_1204.json')))['home_in_room_1204_map']
            hm = ((yaml.safe_load(open(os.path.expanduser(os.environ.get('TS_POSES') or '~/.config/ts_demo/poses.yaml'))) or {}).get('poses') or {}).get('home')
            if hm is None:
                raise ValueError('poses.yaml 에 home 없음')
            T = _cmp(tuple(float(v) for v in hm), _inv((float(hr['x']), float(hr['y']), float(hr['yaw']))))
            _ROOM['m'] = {'img': img, 'res': float(meta['resolution']), 'ox': float(meta['origin'][0]), 'oy': float(meta['origin'][1]),
                          'h': h, 'w': w, 'Tinv': _inv(T)}
        except Exception as e:  # noqa: BLE001
            _ROOM['why'] = repr(e)
    return _ROOM['m']


def room_free(x, y):
    """map 점이 벽 지도 빈칸이면 True. 벽·모르는 칸·지도 밖이면 False. 지도를 못 읽으면 True (막지 않음)."""
    R = _room()
    if R is None:
        return True
    p = _cmp(R['Tinv'], (x, y, 0.0))
    u = int(math.floor((p[0] - R['ox']) / R['res']))
    v = R['h'] - 1 - int(math.floor((p[1] - R['oy']) / R['res']))
    return 0 <= u < R['w'] and 0 <= v < R['h'] and int(R['img'][v, u]) >= 250


def costmap_of(agent):
    """전역 costmap (OccupancyGrid 0~100, map 틀) 을 받아 둔다. 처음 부르면 구독만 하고 None."""
    io = robot_io(agent)
    if 'costmap_sub' not in io:
        from map_msgs.msg import OccupancyGridUpdate
        from nav_msgs.msg import OccupancyGrid
        node = agent.ros_bridge.node
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

        def full(m):
            io['costmap'] = {'w': m.info.width, 'h': m.info.height, 'res': m.info.resolution,
                             'ox': m.info.origin.position.x, 'oy': m.info.origin.position.y, 'data': list(m.data)}

        def part(m):
            c = io.get('costmap')
            if c is None or m.x + m.width > c['w'] or m.y + m.height > c['h']:
                return
            for r in range(m.height):
                a = (m.y + r) * c['w'] + m.x
                c['data'][a:a + m.width] = m.data[r * m.width:(r + 1) * m.width]

        io['costmap_sub'] = (node.create_subscription(OccupancyGrid, '/global_costmap/costmap', full, latched),
                             node.create_subscription(OccupancyGridUpdate, '/global_costmap/costmap_updates', part, 10))
    return io.get('costmap')


def cost_at(c, x, y):
    u, v = int(math.floor((x - c['ox']) / c['res'])), int(math.floor((y - c['oy']) / c['res']))
    return c['data'][v * c['w'] + u] if 0 <= u < c['w'] and 0 <= v < c['h'] else 100


def stage_pick(c, e):
    """주차 줄 위에서 갈 수 있는 가장 먼 대기 거리와 그 비용. 가운데 비용이 stage_cost_max 이하이고 회전 원 안에 막힌 칸 (99 이상) 이 없는 곳.
    다 안 되면 가운데 비용이 가장 낮은 곳."""
    D = CFG['dock']
    px, py, ph = park_of(e)
    rr, step = float(D.get('stage_rot_r_m', 0.22)), float(D['stage_pick_step_m'])
    d, best = float(D['stage_m']), None
    while d >= float(D['stage_pick_min_m']) - 1e-9:
        sx, sy = px - d * math.cos(ph), py - d * math.sin(ph)
        cost = cost_at(c, sx, sy)
        ring = max(cost_at(c, sx + rr * math.cos(k * math.pi / 8), sy + rr * math.sin(k * math.pi / 8)) for k in range(16))
        if 0 <= cost <= int(D['stage_cost_max']) and ring < 99:
            return round(d, 2), cost, True
        score = (ring >= 99, cost if cost >= 0 else 100)
        if best is None or score < best[0]:
            best = (score, round(d, 2), cost)
        d -= step
    return best[1], best[2], False


def stage_room(e, d):
    """주차 자리 e 에서 대기 거리 d 일 때 막힌 이유 (없으면 None): 대기 자리 제자리 회전 원 + 대기→주차 줄의 몸 양옆."""
    px, py, ph = park_of(e)
    D = CFG['dock']
    rr = float(D.get('stage_rot_r_m', 0.22))
    sx, sy = px - d * math.cos(ph), py - d * math.sin(ph)
    for k in range(12):
        a = 2 * math.pi * k / 12
        if not room_free(sx + rr * math.cos(a), sy + rr * math.sin(a)):
            return f'대기 자리 {d:.1f} m 의 제자리 회전 원이 벽에 닿음'
    hw = float(D['body_half_w_m']) + 0.02
    for t in [i / 10 for i in range(0, 11)]:
        cx, cy = px - t * d * math.cos(ph), py - t * d * math.sin(ph)
        for sgn in (1, -1):
            if not room_free(cx - sgn * hw * math.sin(ph), cy + sgn * hw * math.cos(ph)):
                return f'대기 {d:.1f} m → 주차 줄이 벽에 닿음'
    return None


def apply_furniture(agent, lst):
    """가구 목록으로 PLACES 의 서는 자리를 다시 쓴다. 같은 목록이면 아무것도 안 한다."""
    sig = json.dumps(lst, sort_keys=True)
    if sig == FURN['sig']:
        return
    FURN['sig'], FURN['list'] = sig, lst
    D = CFG['dock']
    sx, sy = (float(v) for v in D['start_xy'])
    dist = lambda s_: math.hypot(s_[1] - sx, s_[2] - sy)
    holders = [f for f in lst if f.get('kind') == 'holder']
    tables = [f for f in lst if f.get('kind') == 'table']
    msg = []
    if holders:
        f = holders[0]
        size = f.get('dims') or D['sizes']['holder']
        S = furniture_sides(f['center'][0], f['center'][1], f['yaw'], size)
        longs = sorted([s_ for s_ in S if s_[0].startswith('long')], key=dist)
        shorts = sorted([s_ for s_ in S if s_[0].startswith('short')], key=lambda s_: -dist(s_))
        hs = PLACES.setdefault('holder_spots', {})
        for k, s_ in enumerate(longs + shorts, start=1):
            e = hs.setdefault(f'holder_s{k}', {})
            e.pop('blocked', None)              # 설 수 있는지는 Nav2 가 본다 (막히면 대기 자리 주행이 실패)
            e.pop('approach_alt', None)
            e.pop('approach_opposite', None)
            e['approach'], extra = _spot(s_[1], s_[2], s_[3], s_[4], s_[5], SIDE_KO.get(k))
            e.update(extra, side=k)
            # 12/11: 대기 자리가 벽에 막히면 주차 쪽으로 당김 (거기서 제자리 회전 → 곧게 도킹). 다 막히면 이 옆면은 설 수 없음
            e.pop('stage_m', None)
            d0, dmin = float(D['stage_m']), float(D.get('stage_min_m', 0.4))
            d_, why = d0, stage_room(e, d0)
            while why and d_ - 0.1 >= dmin - 1e-9:
                d_ = round(d_ - 0.1, 2)
                why = stage_room(e, d_)
            if why:
                e['blocked'] = f'벽 지도: {why}'
                msg.append(f'holder_s{k} 설 수 없음 ({why})')
            elif d_ < d0:
                e['stage_m'] = d_
                msg.append(f'holder_s{k} 대기 자리 {d0:.1f} → {d_:.1f} m (벽)')
        msg.append(f'식기함 ({f["center"][0]:.2f}, {f["center"][1]:.2f}, {math.degrees(f["yaw"]):.0f}°)')
    for i, f in enumerate(sorted(tables, key=lambda f: (f.get('number') or 99, math.hypot(f['center'][0] - sx, f['center'][1] - sy))), 1):
        num = int(f.get('number') or i)
        size = f.get('dims') or D['sizes']['table']
        S = furniture_sides(f['center'][0], f['center'][1], f['yaw'], size)
        longs = sorted([s_ for s_ in S if s_[0].startswith('long')], key=dist)
        seats = PLACES.setdefault('tables', {}).setdefault(num, {}).setdefault('seats', {})
        for k, s_ in enumerate(longs, start=1):
            e = seats.setdefault(k, {})
            e.pop('approach_opposite', None)
            e['approach'], extra = _spot(s_[1], s_[2], s_[3], s_[4], s_[5], f'{num}번 식탁 자리 {k}')
            e.update(extra)
            e['place'] = place_targets(s_[1], s_[2], s_[3])
            # 12/11: 식탁 대기 자리도 벽 지도 (콘 포함) 에 막히면 주차 쪽으로 당김. 다 막히면 거리를 그대로 둠 (Nav2 가 판단)
            e.pop('stage_m', None)
            d0, dmin = float(D['stage_m']), float(D.get('stage_min_m', 0.4))
            d_, why = d0, stage_room(e, d0)
            while why and d_ - 0.1 >= dmin - 1e-9:
                d_ = round(d_ - 0.1, 2)
                why = stage_room(e, d_)
            if not why and d_ < d0:
                e['stage_m'] = d_
                msg.append(f'{num}번 식탁 자리 {k} 대기 자리 {float(D["stage_m"]):.1f} → {d_:.1f} m (벽·콘)')
        msg.append(f'{num}번 식탁 ({f["center"][0]:.2f}, {f["center"][1]:.2f}, {math.degrees(f["yaw"]):.0f}°)')
    say(agent, '가구 지도로 서는 자리 계산: ' + ', '.join(msg))


def holder_center():
    """식기함 가운데 (map x, y). 가구 지도(FURN)에 있으면 그것, 없으면 places 의 holder, 둘 다 없으면 None."""
    for f in FURN['list'] or []:
        if f.get('kind') == 'holder' and f.get('center') is not None:
            return float(f['center'][0]), float(f['center'][1])
    h = PLACES.get('holder')
    if h and 'x' in h and 'y' in h:
        return float(h['x']), float(h['y'])
    return None


ROBOT = {'node': None}


def robot_io(agent):
    """가구 목록 구독, TF (map 자리), odom, cmd_vel_nav, /ts/dock/expected 를 한 번만 만든다."""
    if ROBOT['node'] is not None:
        return ROBOT
    node = agent.ros_bridge.node
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    ROBOT['node'] = node
    ROBOT['odom'] = None
    # TF 수신기는 쓰지 않는다 (11/25 실물: 파이썬 TF 수신기가 카메라 TF 까지 다 받아 Jetson CPU 를 80 % 넘게 먹고 Nav2 TF 가 늦어짐).
    # map 자리 = 위치 추정 노드의 map->odom (/ts/localizer/map_to_odom) ∘ odom
    ROBOT['m2o'] = None
    ROBOT['cmd'] = node.create_publisher(Twist, CFG['names']['cmd_vel'], 10)
    ROBOT['expected'] = node.create_publisher(PoseStamped, CFG['names']['dock_expected'], latched)

    def on_furn(m):
        try:
            ROBOT['furn_msg'] = json.loads(m.data)
        except ValueError:
            pass
    node.create_subscription(String, CFG['names']['furniture'], on_furn, latched)
    node.create_subscription(Odometry, CFG['names']['odom'], lambda m: ROBOT.__setitem__('odom', m), 20)
    node.create_subscription(PoseStamped, CFG['names']['map_to_odom'], lambda m: ROBOT.__setitem__(
        'm2o', (m.pose.position.x, m.pose.position.y, tf_yaw(m.pose.orientation))), 10)
    return ROBOT


def refresh_places(agent):
    """BT tick 에서 부른다 (콜백 스레드에서 PLACES 를 바꾸지 않으려고)."""
    lst = robot_io(agent).get('furn_msg')
    if lst:
        apply_furniture(agent, lst)


def tf_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def map_pose(agent, parent='map', child='base_link'):
    """(x, y, yaw) 또는 None. map->base_link = map->odom ∘ odom->base_link, map->odom 은 그 값만."""
    io = robot_io(agent)
    m2o, o = io.get('m2o'), io.get('odom')
    if m2o is None:
        return None
    if child == 'odom':
        return m2o
    if o is None:
        return None
    p = o.pose.pose
    b = (p.position.x, p.position.y, tf_yaw(p.orientation))
    c, s_ = math.cos(m2o[2]), math.sin(m2o[2])
    return m2o[0] + c * b[0] - s_ * b[1], m2o[1] + s_ * b[0] + c * b[1], wrap(m2o[2] + b[2])


def station_entry(bb, kind):
    """지금 작업의 서는 곳 항목 (approach, far_m, side_len_m ...)."""
    if kind == 'seat':
        return seat_entry(bb['task']['seat'])
    spot = station_of(bb, 'holder')
    return (PLACES.get('holder_spots') or {}).get(spot) or {'approach': PLACES['holder']}


def park_of(e):
    a = e['approach']
    return float(a['x']), float(a['y']), math.radians(float(a.get('yaw_deg', 0.0)))


def stage_of(e):
    x, y, h = park_of(e)
    d = float(e.get('stage_m') or CFG['dock']['stage_m'])        # 12/11: 벽 때문에 당긴 옆면은 그 거리
    return x - d * math.cos(h), y - d * math.sin(h), h


SEAT_STAGES = ('nav_seat', 'park_seat', 'align_seat', 'station_seat')


# ---------------------------------------------------------------- 주문 · 반복 ----------------------------------------------------

class OrderReceived(Node):
    """/ts/order (std_msgs/String, 예: "1 2" = 1번 테이블 2자리)를 기다렸다가 작업 목록을 만든다. 기다리는 동안 RUNNING."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Condition'
        self._msg = None
        self._handled = None
        self._human_ok = False
        agent.ros_bridge.node.create_subscription(String, CFG['names']['order'], self._on_msg, 10)
        agent.ros_bridge.node.create_subscription(String, CFG['names']['human_ok'], self._on_human_ok, 10)
        watch_person_near(agent)   # 사람 가까이 안내 (기본 꺼짐)
        init_phase(agent)          # /ts/phase: 시작 때 idle 한 번

    def _on_msg(self, msg):
        if MISSION['running'] and is_home_order(msg.data):
            # 주문 하는 중의 홈 복귀는 거절한다 (하던 동작을 이 콜백에서 멈추지 않는다: 멈춤은 BT tick 의 안전 규칙만 한다)
            MISSION['rejected'].append(msg.data)
            return
        self._msg = msg

    def _on_human_ok(self, _msg):
        self._human_ok = True

    async def run(self, agent, bb):
        while MISSION['rejected']:
            say(agent, f'홈 복귀 거절: "{MISSION["rejected"].pop(0)}" — 주문을 하는 중 (끝난 뒤 다시 보내 주세요)', 'warn')
        if self._human_ok:
            self._human_ok = False
            if LATCH['reason']:
                say(agent, f'사람 확인 받음 → 잠금 풂 (이유였던 것: {LATCH["reason"]})')
            LATCH.update(reason=None, kind=None)
            MOTION.clear()
            if HELD_LEFT['item']:
                say(agent, f'사람 확인 받음 → 쥐고 있던 {ko_item(HELD_LEFT["item"])} 를 사람이 받은 것으로 봄')
                HELD_LEFT['item'] = None
        msg = self._msg
        if msg is None or msg is self._handled:
            set_phase('idle')      # 주문 기다림
            self.status = Status.RUNNING
            return self.status
        self._handled = msg
        if LATCH['reason'] is None and is_home_order(msg.data):
            STOP['req'] = False                    # 홈 주문도 새 주문 (앞 정지 요청을 지움)
            # 홈 복귀 (11/26 리드, 태블릿 "출발 자리 복귀"): 팔 정리 → 앞으로 빠지기 → 홈 → 보고. 가구 찾기·작업 없음. 쥔 물건이 있어도 간다
            bb.clear()
            bb.update({'order': msg.data, 'go_home': True, 'all_done': True, 'table': None, 'people': 0, 'seats': [], 'queue': [],
                       'items': [], 'done': [], 'failed': [], 'round': 0, 'abort': None, 'abort_kind': None, 'arm_state': 'ok',
                       'arm_folded': True, 't0': time.monotonic(), 'records': [], 'stage_fail': {}, 'helps': [], 'drops': 0,
                       'dropped': [], 'supply': {}, 'seat_state': {}})
            bb['holding'] = bool(HELD_LEFT['item'])   # park_only 로 쥔 채면 carry (그리퍼 안 엶), 아니면 접기 (다리는 둘 다 그리퍼를 안 엶)
            MISSION['running'] = True
            say(agent, f'홈 복귀 주문 "{msg.data}" → 팔 정리 → 홈 ({PLACES["home"]["x"]:.2f}, {PLACES["home"]["y"]:.2f})')
            self.status = Status.SUCCESS
            return self.status
        if HELD_LEFT['item']:
            say(agent, f'주문 거절: 앞 주문 (park_only) 의 {ko_item(HELD_LEFT["item"])} 를 아직 쥐고 있음. 사람이 받고 '
                       f'{CFG["names"]["human_ok"]} 를 보내 주세요', 'warn')
            self.status = Status.RUNNING
            return self.status
        if LATCH['reason']:
            say(agent, f'주문 거절: 사람 확인 전에는 움직이지 않습니다 ({LATCH["reason"]}). 확인 뒤 {CFG["names"]["human_ok"]} 를 보내 주세요', 'warn')
            self.status = Status.RUNNING
            return self.status
        nums = [int(n) for n in re.findall(r'\d+', msg.data)]
        table = nums[0] if nums else 0
        n_seats = nums[1] if len(nums) > 1 else 1
        seats_cfg = PLACES.get('tables', {}).get(table, {}).get('seats', {})
        if not seats_cfg or n_seats < 1 or n_seats > len(seats_cfg):
            say(agent, f'주문 거절: "{msg.data}" (테이블 {table}, 자리 {n_seats}개 — places.yaml 에 없음)', 'warn')
            self.status = Status.RUNNING
            return self.status
        seats = [f'table{table}_seat{s}' for s in sorted(seats_cfg)[:n_seats]]
        if STOP['req']:
            say(agent, '앞 정지 요청을 지움 (새 주문)')
            STOP['req'] = False
        memo_reset()                           # 12/15 리드: 새 주문마다 물건 자리 기억 리셋 → 처음 옆면 ① 부터
        items, unknown = parse_order_items(msg.data)
        if unknown:
            say(agent, f'주문 글에서 모르는 낱말 무시: {", ".join(unknown)}', 'warn')
        queue = make_queue(seats, items)
        MISSION['running'] = True
        bb.clear()
        bb.update({'order': msg.data, 'items': items or list(CFG['items']), 'table': table, 'people': n_seats, 'seats': seats, 'queue': queue, 'done': [], 'failed': [], 'round': 0,
                   'abort': None, 'abort_kind': None, 'arm_state': 'ok', 'arm_folded': True,   # 시작 때 팔은 접혀 있다고 본다 (확인 필요)
                   't0': time.monotonic(), 'records': [], 'stage_fail': {}, 'helps': [], 'drops': 0})
        # 출발 자리·홈 = 주문을 받은 순간의 LIMO map 자리 (11/25 실물: poses.yaml home 은 odom 기록이라 위치 추정의 map 과 5 m 어긋남).
        # LIMO 를 출발 자리에 두고 주문한다. 자리를 모르면 places 의 home 그대로
        here = map_pose(agent)
        if here is not None:
            PLACES['home'] = {'x': here[0], 'y': here[1], 'yaw_deg': math.degrees(here[2])}
            CFG['dock']['start_xy'] = [here[0], here[1]]
            FURN['sig'] = None            # 출발 자리가 바뀌면 ①~④ 순서를 다시 계산
            say(agent, f'출발 자리 (map): ({here[0]:.2f}, {here[1]:.2f}, {math.degrees(here[2]):.0f}°)')
        init_world(bb)
        say(agent, f'주문: 테이블 {table}, {n_seats}자리 → 작업 {len(queue)}개 ({", ".join(order_items(bb))}'
                   f'{"" if items else ", 주문에 물건 이름 없음 → 기본"}), '
                   f'리플랜 {"켬 (" + RP()["order"] + ")" if replan_on() else "끔"}')
        # 스피커 안내: 주문 확인 → 시작. 주문마다 한 번씩 (거절한 주문은 말하지 않는다)
        announce(agent, 'order_ok', table=table, people=n_seats)
        announce(agent, 'start', table=table, people=n_seats)
        say(agent, f'팔 모드: {ARM_MODE_KO[arm_mode()]}' + (', 놓기 대신 주차만 (park_only, 주문당 물건 1개)' if park_only() else ''),
            'info' if arm_mode() == 'normal' and not park_only() else 'warn')
        self.status = Status.SUCCESS
        return self.status


class ForEachTask(Node):
    """blackboard['queue'] 의 작업을 하나씩 꺼내 첫 자식(set_one_item 서브트리 = "물건이 자리에 놓임")을 돌린다.
    한 번 돌린 결과가 나올 때마다 둘째 자식(task_outcome 서브트리)이 다음 할 일을 bb['decision'] 에 적는다
    (다시 / 다른 자리로 넘김 / 미룸 / 포기 / 중단). 이 노드는 그 결정을 큐에 반영하기만 한다.
    시도 횟수 = 이번 라운드에서 쓴 방법 수 (history). 작업마다 max_attempts (완료 확인으로 다시 넣은 작업은 replan.recheck_attempts,
    빈 물건 확인은 1). blackboard['abort'] 가 생기면 (쥔 채 실패, 팔 정리 실패, 정지 확인 실패) 남은 작업을 멈추고 FAILURE.
    상위 ReactiveSequence 가 멈추면 (배터리·비상 정지) halt() 가 진행 중이던 작업을 중단으로 기록한다."""

    def __init__(self, name, children, max_attempts=None):
        super().__init__(name)
        self.type = 'Control'
        self.children = list(children)
        self.child = self.children[0]
        self.outcome = self.children[1] if len(self.children) > 1 else None
        self.max_attempts = int(max_attempts or CFG['max_attempts'])
        self._bb = None
        self._run_started = False

    def allowed(self, t):
        return allowed_attempts(t, self.max_attempts)

    def _start(self, agent, bb):
        t = bb['queue'].pop(0)
        bb['task'] = t
        bb['task_hist0'] = len(bb.get('history', {}).get(tkey(t), []))
        bb['no_retry'] = False
        bb['holding'] = False
        bb['picked'] = False
        bb['task_t0'] = time.monotonic()
        if replan_on():
            sup = bb['supply'].get(t['item'], {})
            if rule_on('empty') and sup.get('status') == 'empty' and not t.get('probe'):
                t['probe'] = True
                note_replan(agent, bb, 'R-empty', f'미뤄 둔 {josa(ko_item(t["item"]), "을를")} 한 번만 확인 (식기함에 채워졌나)')
            if t.get('deferred_n'):
                note_replan(agent, bb, 'R-defer', f'미뤘던 {tkey(t)} 를 다른 작업을 끝낸 뒤 한 번 더 함')
            ss = bb['seat_state'].get(t['seat'], {})
            if ss.get('blocked') and not ss.get('final_try'):
                ss['final_try'] = True
                note_replan(agent, bb, 'R-seat', f'다른 자리를 다 끝냄 → 막혔던 {ko_seat(t["seat"])}에 마지막으로 한 번 더 가 봄')
        say(agent, f'작업 시작: {t["item"]} → {t["seat"]} (남은 작업 {len(bb["queue"])}개)')

    def _begin_run(self, bb):
        """set_one_item 을 한 번 돌리기 시작할 때: 직전 실패, 이번에 쓴 방법 목록, 시작 때 쥐고 있었나."""
        bb['last_fail'] = None
        bb['episode'] = []
        bb['run_t0_holding'] = bb.get('holding')
        bb['run_hist_n'] = len(bb.get('history', {}).get(tkey(bb['task']), []))
        self._run_started = True

    async def run(self, agent, bb):
        self._bb = bb
        MOTION.poll(agent, bb)
        if bb.get('abort') and bb.get('task') is None:
            self.child.halt()
            self.status = Status.FAILURE
            return self.status
        if bb.get('task') is None:
            if not bb.get('queue'):
                self.status = Status.SUCCESS
                return self.status
            self._start(agent, bb)
            self._run_started = False
        if not self._run_started:
            self._begin_run(bb)
        st = await self.child.run(agent, bb)
        if st == Status.RUNNING:
            trace_running(agent, self.child)
            self.status = Status.RUNNING
            return self.status
        self._run_started = False
        t = bb['task']
        fail = None if st == Status.SUCCESS else (bb.get('last_fail') or {'stage': '?', 'reason': bb.get('last_error', '')})
        hist = bb.setdefault('history', {}).setdefault(tkey(t), [])
        if len(hist) == bb.get('run_hist_n', 0):
            # 이번에 방법(UseMethod)을 하나도 안 썼다: 쥔 채 놓기만 다시(replace_only) 또는 집기 전 실패
            hist.append({'attempt': len(task_tries(bb, t)) + 1, 'round': bb.get('round', 0),
                         'strategy': 'replace_only' if bb.get('run_t0_holding') else 'normal',
                         'candidate': (bb.get('plan') or {}).get('candidate_index', 0), 'spot': (bb.get('plan') or {}).get('spot'),
                         'stage': None, 'reason': None, 'holding': None, 'result': 'running'})
        h = hist[-1]
        h.update({'stage': fail and fail.get('stage'), 'reason': fail and fail.get('reason'), 'holding': bb.get('holding'),
                  'result': 'success' if fail is None else 'fail'})
        n = len(task_tries(bb, t))
        bb['last_result'] = {'task': t, 'ok': st == Status.SUCCESS, 'attempt': n, 'allowed': self.allowed(t), 'fail': fail}
        bb.pop('decision', None)
        if self.outcome is not None:
            self.outcome.reset()
            await self.outcome.run(agent, bb)          # bb['decision'] 를 정하고, 시간을 보고, 남은 순서를 다시 짠다
        self._apply(agent, bb, bb.pop('decision', 'giveup'), n)
        bb.pop('last_result', None)
        self.child.reset()
        self.status = Status.RUNNING
        return self.status

    def _record(self, bb, t, result, attempts=None):
        tries = round_tries(bb, t)
        bb.setdefault('records', []).append({
            'item': t['item'], 'seat': t['seat'], 'result': result,
            'attempts': len(task_tries(bb, t)) if attempts is None else attempts, 'picked': bool(bb.get('picked')) if attempts is None else False,
            'time_s': round(time.monotonic() - bb.get('task_t0', time.monotonic()), 1) if attempts is None else 0.0,
            'round': bb.get('round', 0), 'strategies': [h['strategy'] for h in tries]})

    def _note(self, bb, key, t, reason):
        bb.setdefault(key, []).append({'item': t['item'], 'seat': t['seat'], 'reason': reason,
                                       't': round(time.monotonic() - bb.get('t0', time.monotonic()), 1)})

    def _apply(self, agent, bb, decision, n):
        t = bb['task']
        same = lambda f, x=t: f['item'] == x['item'] and f['seat'] == x['seat']  # noqa: E731
        if decision == 'done':
            bb['failed'] = [f for f in bb['failed'] if not same(f)]   # 앞서 포기했다가 다시 가져와 성공한 것
            bb['done'].append({'item': t['item'], 'seat': t['seat']})
            say(agent, f'작업 성공: {t["item"]} → {t["seat"]}')
            self._record(bb, t, 'success')
            bb['task'] = None
        elif decision == 'retry':
            say(agent, f'작업 실패: {t["item"]} → {t["seat"]}, 다시 시도 {n + 1}/{self.allowed(t)}', 'warn')
        elif decision == 'retarget':
            # 쥔 물건을 막힌 자리 대신 같은 물건이 필요한 다른 자리로 (빈손이 되기 전에는 다른 물건 작업으로 넘어가지 않는다)
            new = next(q for q in bb['queue'] if q['item'] == t['item'] and not bb['seat_state'][q['seat']]['blocked'])
            bb['queue'].remove(new)
            self._record(bb, t, 'deferred')
            self._note(bb, 'deferred', t, f'{ko_seat(t["seat"])} 막힘 → 든 물건을 {ko_seat(new["seat"])}에 먼저')
            bb['queue'].append({'item': t['item'], 'seat': t['seat']})
            note_replan(agent, bb, 'R-seat', f'{josa(ko_item(t["item"]), "을를")} 든 채 {ko_seat(t["seat"])} 대신 '
                                             f'{ko_seat(new["seat"])}에 먼저 놓음 (원래 자리는 뒤로)')
            bb['task'] = new
            bb['task_t0'] = time.monotonic()
            bb['task_hist0'] = len(bb.get('history', {}).get(tkey(new), []))
        elif decision == 'defer':
            self._record(bb, t, 'deferred')
            self._note(bb, 'deferred', t, bb.get('defer_why', ''))
            again = {k: v for k, v in t.items() if k != 'probe'}
            if bb.get('defer_rule') == 'R-defer':
                again['deferred_n'] = t.get('deferred_n', 0) + 1     # 다른 작업을 끝낸 뒤 한 번 더 (max_defers)
            bb['queue'].append(again)
            say(agent, f'작업 미룸: {t["item"]} → {t["seat"]}', 'warn')
            bb['task'] = None
        elif decision == 'abort':
            bb['failed'].append(dict(t, reason=bb['abort']))
            self._record(bb, t, 'abort')
            bb['task'] = None
        elif decision in ('giveup_item', 'giveup_seat'):
            if decision == 'giveup_item':
                bb['supply'][t['item']]['gave_up'] = True
                why = f'식기함에 {ko_item(t["item"])} 없음'
                rest = [q for q in bb['queue'] if q['item'] == t['item']]
            else:
                bb['seat_state'][t['seat']]['gave_up'] = True
                why = f'{ko_seat(t["seat"])} 로 갈 수 없음'
                rest = [q for q in bb['queue'] if q['seat'] == t['seat']]
            bb['queue'] = [q for q in bb['queue'] if not any(q is r for r in rest)]
            for x in [t] + rest:
                bb['failed'] = [f for f in bb['failed'] if not same(f, x)] + [dict(item=x['item'], seat=x['seat'], reason=why)]
                self._note(bb, 'given_up', x, why)
            self._record(bb, t, 'giveup')
            for x in rest:
                self._record(bb, x, 'giveup', attempts=0)
            note_replan(agent, bb, 'R-empty' if decision == 'giveup_item' else 'R-seat',
                        f'{why} → ' + ', '.join(tkey(x) for x in [t] + rest) + ' 를 더 시도하지 않고 포기')
            bb['task'] = None
        else:   # giveup
            why = bb.get('last_error', '알 수 없음')
            bb['failed'] = [f for f in bb['failed'] if not same(f)] + [dict(item=t['item'], seat=t['seat'], reason=why)]
            self._note(bb, 'given_up', t, why)
            if bb.get('holding') is not False:
                # 물건을 든 채로는 다음 작업(식기함에서 또 집기)을 할 수 없다 → 남은 작업을 끝내고 쥔 채 이동 자세로 홈 (사람 요청 없음)
                bb['abort'], bb['abort_kind'] = f'{t["item"]} 을 든 채 놓지 못함 → 남은 작업 끝냄', 'holding'
                say(agent, f'작업 포기: {t["item"]} 을 든 채라 남은 작업을 끝내고 쥔 채 이동 자세로 홈에 갑니다', 'warn')
            else:
                say(agent, f'작업 포기: {t["item"]} → {t["seat"]} ({why}), 다음 작업으로', 'warn')
            self._record(bb, t, 'giveup')
            bb['task'] = None
        if bb['task'] is None and bb.get('holding') and not bb.get('abort'):
            # 안전장치: 쥔 채로 다른 작업을 시작하지 않는다
            bb['abort'], bb['abort_kind'] = f'{t["item"]} 을 든 채 작업이 끝남 → 남은 작업 끝냄', 'holding'

    def halt(self):
        """상위 단계가 멈춤 (배터리 부족·비상 정지). 진행 중인 동작은 아래 노드들의 halt 가 취소하고, 작업은 중단으로 남긴다."""
        self.child.halt()
        bb = self._bb
        if bb is not None and bb.get('task') is not None and bb.get('order'):
            t = bb['task']
            bb['failed'].append(dict(t, reason=bb.get('abort') or '상위 단계가 멈춤'))
            self._record(bb, t, 'abort')
            bb['task'] = None
        self._run_started = False

    def reset(self):
        self.status = None
        self.child.reset()


# ---------------------------------------------------------------- 제어 노드 (halt 전파 + 가지 로그) ---------------------------------
# py_bt_ros 의 Sequence/Fallback.halt() 는 인덱스만 되돌리고 자식에게 halt 를 전하지 않는다. ReactiveSequence/ReactiveFallback 은 halt 가 없다.
# 그러면 Reactive 노드의 조건이 실패해도 손자인 GoTo 가 취소되지 않는다. 그래서 같은 이름으로 다시 만든다
# 주의: 프레임워크는 매 tick tree.reset() 으로 상태(status)만 지운다. reset() 에서 진행 위치(인덱스)를 지우면 안 된다.
# (bt_constructor 는 이 모듈에서 이름으로 클래스를 찾는다). 프레임워크 코드는 고치지 않는다.
# 가지 로그: label 이 붙은 Fallback 이 다음 자식으로 넘어갈 때, Reactive 노드가 하던 자식을 멈출 때 "가지[이름] …" 한 줄 (TS_TICK_LOG=0 이면 끔).
TICK_LOG = os.environ.get('TS_TICK_LOG', '1') not in ('0', 'false', '')


def node_label(n):
    return getattr(n, 'title', None) or getattr(n, 'label', None) or n.name


def branch_log(agent, node, text):
    if TICK_LOG and getattr(node, 'label', None):
        say(agent, f'가지[{node.label}] {text}')


_TRACE = {'t': 0.0, 'last': None}


def trace_running(agent, root):
    """TS_TRACE_S 초마다 (0 이면 끔) 지금 RUNNING 인 노드 경로를 한 줄로: "진행: 물건이 자리에 놓임 > … > GoTo[holder]".
    경로가 바뀌지 않았으면 다시 안 남긴다."""
    every = float(os.environ.get('TS_TRACE_S', '0') or 0)
    now = time.monotonic()
    if every <= 0 or now - _TRACE['t'] < every:
        return
    _TRACE['t'] = now
    path, n = [], root
    while n is not None:
        path.append(node_label(n))
        kids = [c for c in getattr(n, 'children', []) if c.status == Status.RUNNING]
        n = kids[0] if kids else None
    line = ' > '.join(path)
    if line != _TRACE['last']:
        _TRACE['last'] = line
        say(agent, f'진행: {line}')


def _halt_all(children):
    for c in children:
        c.halt()
        c.status = None


class Sequence(_base.Sequence):
    def __init__(self, name, children, label=None):
        super().__init__(name, children)
        self.label = label

    def halt_children(self):
        _halt_all(self.children)

    def halt(self):
        _halt_all(self.children)
        self.current_child_index = 0


class Fallback(_base.Fallback):
    """앞 자식이 실패하면 다음 자식(다른 방법). label 이 있으면 어느 가지로 넘어갔는지 로그 (quiet=true 면 안 남김:
    매번 첫 조건이 실패하는 것이 정상인 사후조건 Fallback 은 로그가 시끄럽다)."""

    def __init__(self, name, children, label=None, quiet=False):
        super().__init__(name, children)
        self.label = None if quiet else label
        self.title = label
        self._said = 0

    async def run(self, agent, bb):
        while self.current_child_index < len(self.children):
            i = self.current_child_index
            child = self.children[i]
            if i > 0 and self._said != i:
                self._said = i
                branch_log(agent, self, f'{node_label(self.children[i - 1])} 실패 → {node_label(child)}')
            st = await child.run(agent, bb)
            self.status = st
            if st == Status.RUNNING:
                return st
            if st == Status.SUCCESS:
                self.halt_children()
                self.current_child_index, self._said = 0, 0
                return st
            self.current_child_index += 1
        branch_log(agent, self, '모든 가지 실패')
        self.current_child_index, self._said = 0, 0
        self.halt_children()
        self.status = Status.FAILURE
        return self.status

    def halt_children(self):
        _halt_all(self.children)

    def halt(self):
        _halt_all(self.children)
        self.current_child_index, self._said = 0, 0


class ReactiveSequence(_base.ReactiveSequence):
    """매 tick 첫 자식부터 다시 본다. 앞 자식(조건)이 실패하면 하던 자식을 멈추고 실패.
    앞 자식이 다시 RUNNING 이 되면(예: 떨어뜨려서 다시 집으러 감) 뒤에서 하던 자식을 멈춘다 (BT.CPP 와 같은 규칙)."""

    def __init__(self, name, children, label=None):
        super().__init__(name, children)
        self.label = label
        self._running = None

    async def run(self, agent, bb):
        for i, child in enumerate(self.children):
            st = await child.run(agent, bb)
            if st == Status.FAILURE:
                if self._running is not None and self._running > i:
                    branch_log(agent, self, f'{node_label(child)} 실패 → 하던 {node_label(self.children[self._running])} 멈춤')
                self.halt()
                self.status = Status.FAILURE
                return self.status
            if st == Status.RUNNING:
                if self._running is not None and self._running > i:
                    branch_log(agent, self, f'{node_label(child)} 다시 필요 → 하던 {node_label(self.children[self._running])} 멈춤')
                    _halt_all(self.children[i + 1:])
                self._running = i
                self.status = Status.RUNNING
                return self.status
        self.halt()
        self.status = Status.SUCCESS
        return self.status

    def halt_children(self):
        _halt_all(self.children)

    def halt(self):
        _halt_all(self.children)
        self._running = None


class ReactiveFallback(_base.ReactiveFallback):
    """매 tick 첫 자식부터 다시 본다. 앞 자식(조건)이 성공하면 하던 자식을 멈추고 성공."""

    def __init__(self, name, children, label=None):
        super().__init__(name, children)
        self.label = label
        self._running = None

    async def run(self, agent, bb):
        for i, child in enumerate(self.children):
            st = await child.run(agent, bb)
            if st == Status.SUCCESS:
                if self._running is not None and self._running > i:
                    branch_log(agent, self, f'{node_label(child)} 성립 → 하던 {node_label(self.children[self._running])} 멈춤')
                self.halt()
                self.status = Status.SUCCESS
                return self.status
            if st == Status.RUNNING:
                if self._running is not None and self._running > i:
                    _halt_all(self.children[i + 1:])
                self._running = i
                self.status = Status.RUNNING
                return self.status
        self.halt()
        self.status = Status.FAILURE
        return self.status

    def halt_children(self):
        _halt_all(self.children)

    def halt(self):
        _halt_all(self.children)
        self._running = None


class ForceSuccess(Node):
    """자식이 끝나면 결과와 상관없이 SUCCESS (실패해도 다음 단계로 — 예: 남은 작업을 포기하고 홈 복귀)."""

    def __init__(self, name, child):
        super().__init__(name)
        self.type = 'Decorator'
        self.child = child
        self.children = [child]

    async def run(self, agent, bb):
        st = await self.child.run(agent, bb)
        self.status = Status.RUNNING if st == Status.RUNNING else Status.SUCCESS
        return self.status

    def halt(self):
        self.child.halt()


class Inverter(ForceSuccess):
    """자식의 SUCCESS ↔ FAILURE (조건을 뒤집을 때)."""

    async def run(self, agent, bb):
        st = await self.child.run(agent, bb)
        self.status = {Status.SUCCESS: Status.FAILURE, Status.FAILURE: Status.SUCCESS}.get(st, st)
        return self.status


class RetryUntilSuccessful(ForceSuccess):
    """자식이 실패하면 처음부터 다시 (num_attempts 번까지). 완료 확인 뒤 빠진 것을 다시 넣었을 때 한 바퀴 더 돌리는 데 쓴다."""

    def __init__(self, name, child, num_attempts=3):
        super().__init__(name, child)
        self.num_attempts = int(num_attempts)
        self._n = 0

    async def run(self, agent, bb):
        st = await self.child.run(agent, bb)
        if st == Status.FAILURE:
            self._n += 1
            if self._n < self.num_attempts:
                self.child.halt()
                self.child.reset()
                self.status = Status.RUNNING
                return self.status
        if st != Status.RUNNING:
            self._n = 0
        self.status = st
        return self.status

    def halt(self):
        self.child.halt()
        self._n = 0


# ---------------------------------------------------------------- 사후조건·사전조건 (조건 노드) -------------------------------------

class Cond(Node):
    """조건 노드 공통: check() 가 True 면 SUCCESS. 바로 끝나고 아무것도 움직이지 않는다."""

    def __init__(self, name, agent, **kw):
        super().__init__(name)
        self.type = 'Condition'
        self.kw = kw

    def check(self, agent, bb):
        raise NotImplementedError

    async def run(self, agent, bb):
        self.status = Status.SUCCESS if self.check(agent, bb) else Status.FAILURE
        return self.status


class GoingHome(Cond):
    """이번 주문이 "홈 복귀" 인가 (가구 찾기·작업 없이 팔 정리 → 홈 → 보고)."""

    def check(self, agent, bb):
        return bool(bb.get('go_home'))


class AllSeatsDone(Cond):
    """목표 조건: 모든 자리 완료 (완료 확인에서 빠진 것이 없거나, 더 할 수 있는 일이 없음)."""

    def check(self, agent, bb):
        return bool(bb.get('all_done'))


class ItemAtSeat(Cond):
    """사후조건: 이 작업의 물건이 이미 자리에 놓여 있나 (놓은 기록). 놓였으면 작업 하나를 통째로 건너뛴다."""

    def check(self, agent, bb):
        t = bb.get('task') or {}
        return any(d['item'] == t.get('item') and d['seat'] == t.get('seat') for d in bb.get('done', []))


class AtStation(Cond):
    """사전조건: 서는 곳(target=holder|seat)에 주차까지 끝나 있나. 바퀴가 움직이는 명령(GoTo·Park)을 보내면 지워진다."""

    def __init__(self, name, agent, target='holder'):
        super().__init__(f'AtStation[{target}]', agent)
        self.target = target

    def check(self, agent, bb):
        return bool(bb.get('task')) and bb.get('parked') == station_of(bb, self.target)


class NearStation(Cond):
    """출발점에는 도착했나 (주차만 실패). "30 cm 물러났다가 옆면 따라 다시 주차" 가지는 이때만 쓴다."""

    def __init__(self, name, agent, target='holder'):
        super().__init__(f'NearStation[{target}]', agent)
        self.target = target

    def check(self, agent, bb):
        return bool(bb.get('task')) and bb.get('near') == station_of(bb, self.target)


class NoEStop(Cond):
    """매 tick: 비상 정지가 안 눌렸나 (estop_topic, std_msgs/Bool). 눌리면 안전 잠금 → 모든 동작 취소, 해제 신호 전까지 아무것도 안 함."""

    def __init__(self, name, agent):
        super().__init__(name, agent)
        self._on = False
        if CFG.get('estop_topic'):
            agent.ros_bridge.node.create_subscription(Bool, CFG['estop_topic'], self._on_msg, 10)
        if CFG['names'].get('stop'):
            # 앱 멈춤 (11/26 실물: 세 번 보내도 BT 가 다음 시도를 시작해 BT 를 죽여야 했다)
            agent.ros_bridge.node.create_subscription(Empty, CFG['names']['stop'], lambda _m: STOP.__setitem__('req', True), 10)
        # 12/15 리드: 물건 자리 기억 리셋 버튼. 받으면 기억 (ITEM_MEMO, item_memo.json) 을 모두 지운다 → 다음 작업은 처음 옆면 ① 부터
        agent.ros_bridge.node.create_subscription(Empty, '/ts/memo/reset', lambda _m: memo_reset(), 10)

    def _on_msg(self, msg):
        self._on = bool(msg.data)                  # 풀려도 잠금(LATCH)은 사람 확인(/ts/human_ok) 전까지 남는다

    def check(self, agent, bb):
        if STOP['req']:
            # 멈춤: 매 tick 실패 → ReactiveSequence 가 하던 동작을 모두 취소 (Nav2·도킹·팔 goal). blocked_reason 이 새 명령을 막고
            # (팔 정리·홈 이동도 안 함), 결과 보고는 "중단: 정지 요청". 잠금은 아니다: 새 주문을 받으면 풀린다
            if bb.get('abort_kind') != 'stop':
                bb['abort'], bb['abort_kind'] = '정지 요청 (/ts/demo/stop)', 'stop'
                say(agent, '정지 요청 (/ts/demo/stop) → 하던 동작을 모두 취소하고 이 주문을 끝냄 (다시 시도 없음)', 'error')
            return False
        if not self._on:
            return True
        if not LATCH['reason']:
            safety_lock(agent, bb, 'estop', '비상 정지')
            say(agent, '비상 정지 신호 → 모든 동작 취소, 안전 잠금', 'error')
        return False


class WaitPersonClear(Node):
    """사람이 가까이 있으면 RUNNING (기다림). ReactiveSequence 맨 앞에 두면 뒤에서 하던 주행·주차가 취소되고,
    사람이 비키면 다시 보낸다. 이미 그 자리에 주차해 있으면 (팔 동작 중) 기다리지 않는다. person_pause_nav=false 면 항상 통과."""

    def __init__(self, name, agent, target='holder'):
        super().__init__(f'WaitPersonClear[{target}]')
        self.type = 'Condition'
        self.target = target
        self._near = False
        self._said = False
        topic = CFG.get('person_near_topic')
        if topic and CFG.get('person_pause_nav'):
            agent.ros_bridge.node.create_subscription(Bool, topic, self._on_msg, 10)

    def _on_msg(self, msg):
        self._near = bool(msg.data)

    async def run(self, agent, bb):
        if self._near and not (bb.get('task') and bb.get('parked') == station_of(bb, self.target)):
            if not self._said:
                self._said = True
                say(agent, '사람 가까이 → 주행을 멈추고 비킬 때까지 기다림', 'warn')
            self.status = Status.RUNNING
        else:
            if self._said:
                say(agent, '사람이 비킴 → 주행 다시')
            self._said = False
            self.status = Status.SUCCESS
        return self.status


# ---------------------------------------------------------------- 집기 방법 고르기 (Fallback 자식의 앞 조건) -------------------------

class UseMethod(Node):
    """집기 Fallback 의 자식마다 맨 앞에 둔다: "이 방법(method)을 지금 써도 되나". 되면 이번 시도 계획(bb['plan'])을 적고 SUCCESS.
      normal         보통 (첫 시도, 떨어뜨린 뒤 다시 집기). 미뤄 둔 빈 물건이면 probe (한 번만 찾아봄)
      reapproach     찾기·집기가 실패한 뒤: 경유점으로 물러났다가 다시 들어와 주차
      next_candidate 찾기·집기가 실패한 뒤: 그 후보를 bad_candidates 에 적고 다음 후보
    안 되는 경우: 중단·잠금, 쥐고 있거나 쥐었는지 모름, 시도 횟수를 다 씀, 이번에 이미 쓴 방법, 식기함이 빈 물건,
    리플랜이 꺼져 있음(normal 만), 직전 실패 단계가 그 방법에 맞지 않음 (replan.strategies)."""

    def __init__(self, name, agent, method='normal'):
        super().__init__(f'UseMethod[{method}]')
        self.type = 'Condition'
        self.method = method

    def _deny(self, bb):
        t = bb['task']
        m = self.method
        if bb.get('abort') or LATCH['reason']:
            return '중단'
        if bb.get('holding') is not False:
            return '쥐고 있거나 모름'
        if len(task_tries(bb, t)) >= allowed_attempts(t):
            return '시도 횟수 다 씀'
        if m in bb.get('episode', []):
            return '이번에 이미 씀'
        sup = bb['supply'].get(t['item'], {})
        if m == 'normal':
            return None
        if not replan_on() or t.get('probe'):
            return '리플랜 끔' if not replan_on() else '빈 물건 확인 중'
        if sup.get('status') == 'empty':
            return '식기함에 없음'
        if m not in RP()['strategies'].get(last_stage(bb), []):
            return f'직전 실패({last_stage(bb) or "없음"})에 맞지 않음'
        return None

    async def run(self, agent, bb):
        t = bb['task']
        why = self._deny(bb)
        if why:
            if self.method != 'normal':
                say(agent, f'집기 방법 {self.method} 건너뜀: {why}')
            self.status = Status.FAILURE
            return self.status
        hist = bb.setdefault('history', {}).setdefault(tkey(t), [])
        last = hist[-1] if hist else None
        if last is not None and last['result'] == 'running':
            # 같은 시도 안에서 앞 방법이 실패했다 → 그 기록을 닫는다
            f = bb.get('last_fail') or {}
            last.update({'stage': f.get('stage'), 'reason': f.get('reason'), 'holding': bb.get('holding'), 'result': 'fail'})
        # 12/11: 같은 작업의 다시 시도는 직전 시도가 마지막으로 선 옆면을 이어 쓴다. 예전에는 시도마다 기본 옆면 (①) 으로 되돌려,
        #   ① 안 닿음 → ② 로 옮겨 다시 찾음 → (② 에서 실패) → 2번째 시도가 이미 안 닿는다고 확인한 ① 로 돌아갔다 (12/11 14:14 컵)
        prev = bb.get('plan') or {}
        same = last is not None and prev.get('task') == tkey(t) and prev.get('spot')     # 다른 작업 (미룬 뒤 돌아온 것 등) 의 옆면은 안 씀
        spot = prev['spot'] if same else spot_of(t['item'])
        plan = {'strategy': self.method, 'spot': spot, 'candidate_index': first_candidate(bb, t['item']), 'task': tkey(t)}
        if prev.get('scenario') and spot == prev.get('spot'):
            plan['scenario'] = prev['scenario']
        if self.method == 'normal' and t.get('probe'):
            plan['strategy'] = 'probe'
        if self.method == 'next_candidate':
            sup = bb['supply'][t['item']]
            if last is not None and last['candidate'] not in sup['bad_candidates']:
                sup['bad_candidates'].append(last['candidate'])
            plan['candidate_index'] = first_candidate(bb, t['item'])
        bb['plan'] = plan
        bb.setdefault('episode', []).append(self.method)
        n = len(task_tries(bb, t)) + 1
        hist.append({'attempt': n, 'round': bb.get('round', 0), 'strategy': plan['strategy'], 'candidate': plan['candidate_index'],
                     'spot': plan['spot'], 'stage': None, 'reason': None, 'holding': None, 'result': 'running'})
        if plan['strategy'] not in ('normal', 'probe'):
            alt = spot_alt_pose(plan['spot'])[1]
            what = {'reapproach': f'팔 접기 확인 → {alt} 경유로 물러났다가 다시 들어와 주차',
                    'next_candidate': f'후보 {plan["candidate_index"]}번으로 바꿈 (안 되는 후보 {bb["supply"][t["item"]]["bad_candidates"]})'}
            note_replan(agent, bb, 'attempt', f'{tkey(t)} {n}번째 시도 = {plan["strategy"]}: {what[plan["strategy"]]}'
                                              + (f' (직전 실패: {last_stage(bb)})' if last_stage(bb) else ''))
        self.status = Status.SUCCESS
        return self.status


# ---------------------------------------------------------------- 작업 결과 판단 (task_outcome.xml) --------------------------------
# bb['last_result'] = {task, ok, attempt, allowed, fail}. 조건 노드는 읽기만 하고, Decide 만 결정을 적는다.

def _res(bb):
    return bb.get('last_result') or {}


def _fail_stage(bb):
    return (_res(bb).get('fail') or {}).get('stage', '')


class TaskSucceeded(Cond):
    def check(self, agent, bb):
        return bool(_res(bb).get('ok'))


class MissionAborted(Cond):
    """중단(쥔 채 실패, 팔 정리 실패, 정지 확인 실패, 배터리, 비상 정지). 중단은 리플랜이 바꾸지 않는다 (정지 보장)."""

    def check(self, agent, bb):
        return bool(bb.get('abort'))


class HoldingIs(Cond):
    """state=yes: 쥐고 있음 / unknown: 쥐었는지 모름 / no: 빈손."""

    def __init__(self, name, agent, state='yes'):
        super().__init__(f'HoldingIs[{state}]', agent)
        self.state = state

    def check(self, agent, bb):
        return {'yes': True, 'unknown': None, 'no': False}[self.state] is bb.get('holding') if self.state != 'yes' \
            else bool(bb.get('holding'))


class AttemptsLeft(Cond):
    """시도 횟수가 남았나 (이번 라운드에서 쓴 방법 수 < 허용 횟수)."""

    def check(self, agent, bb):
        r = _res(bb)
        return r.get('attempt', 0) < r.get('allowed', 0)


class RetryAllowed(Cond):
    """바로 다시 해도 되나. 놓은 뒤 실패(물건 위치 모름)면 안 된다 → 완료 확인이 다시 넣는다. 리플랜을 꺼도 같다."""

    def check(self, agent, bb):
        return not bb.get('no_retry')


class FailedAt(Cond):
    """직전 실패 단계가 stage 인가 (예: help_holder = 식기함 옆에 서기의 모든 방법이 실패하고 도움을 요청함)."""

    def __init__(self, name, agent, stage=''):
        super().__init__(f'FailedAt[{stage}]', agent)
        self.stage = stage

    def check(self, agent, bb):
        return _fail_stage(bb) == self.stage


class SeatBlocked(Cond):
    """자리 막힘: 자리로 가는 이동·주차가 seat_block_after 번 이상 실패했다 (NoteResult 가 표시)."""

    def check(self, agent, bb):
        ss = bb['seat_state'].get(_res(bb).get('task', {}).get('seat'), {})
        return rule_on('seat') and _fail_stage(bb) in SEAT_STAGES and bool(ss.get('blocked') or ss.get('gave_up'))


class SeatGaveUp(Cond):
    """막힌 자리에 마지막으로 가 봤는데도 실패."""

    def check(self, agent, bb):
        ss = bb['seat_state'].get(_res(bb).get('task', {}).get('seat'), {})
        return rule_on('seat') and _fail_stage(bb) in SEAT_STAGES and bool(ss.get('gave_up'))


class LastFindAbsent(Cond):
    """찾기가 "식기함에 없음"으로 실패했나."""

    def check(self, agent, bb):
        f = _res(bb).get('fail') or {}
        return rule_on('empty') and f.get('stage') == 'find' and bool(f.get('absent'))


class ItemEmpty(Cond):
    """물건 남음? 의 반대: 식기함이 비었다고 본 물건 (없다는 보고 empty_after 번)."""

    def check(self, agent, bb):
        return bb['supply'].get(_res(bb).get('task', {}).get('item'), {}).get('status') == 'empty'


class IsProbe(Cond):
    def check(self, agent, bb):
        return bool(_res(bb).get('task', {}).get('probe'))


class OtherWorkLeft(Cond):
    """differ=seat: 다른 자리 작업이 남았나 / differ=item: 다른 물건 작업이 남았나 (미뤄도 할 일이 있나)."""

    def __init__(self, name, agent, differ='seat'):
        super().__init__(f'OtherWorkLeft[{differ}]', agent)
        self.differ = differ

    def check(self, agent, bb):
        t = _res(bb).get('task', {})
        if self.differ == 'any':
            return bool(bb.get('queue'))
        return any(q[self.differ] != t.get(self.differ) for q in bb.get('queue', []))


class CanDefer(Cond):
    """R-defer: 이 작업을 뒤로 미뤄도 되나. 빈손, 남은 다른 작업이 있음, 아직 max_defers 번 안 미룸.
    미룬 작업은 다른 작업을 끝낸 뒤 한 번 더 한다. 또 안 되면 포기로 기록하고 계속 (사람 요청 없음)."""

    def check(self, agent, bb):
        t = _res(bb).get('task', {})
        return (rule_on('defer') and bb.get('holding') is False and bool(bb.get('queue'))
                and int(t.get('deferred_n', 0)) < int(RP().get('max_defers', 1)))


class OtherSeatWantsItem(Cond):
    """쥔 물건이 필요한, 막히지 않은 다른 자리가 남았나 (retarget)."""

    def check(self, agent, bb):
        t = _res(bb).get('task', {})
        return any(q['item'] == t.get('item') and not bb['seat_state'][q['seat']]['blocked'] for q in bb.get('queue', []))


class TimeEnough(Cond):
    """남은 시간(상한)과 배터리로 남은 작업을 다 할 수 있나. 작업이 계속되는 결정(retry·retarget)일 때는 보지 않는다."""

    def check(self, agent, bb):
        d = bb.get('decision')
        if d in ('retry', 'retarget') or bb.get('abort'):
            return True
        done_s = time.monotonic() - bb['task_t0'] if d == 'done' and bb.get('task_t0') else None
        short = budget_short(bb, done_s)
        bb['budget_short'] = short
        return short is None


class NoteResult(Node):
    """작업 결과로 세계 모델을 고친다 (자리 막힘 표시). 항상 SUCCESS."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'

    async def run(self, agent, bb):
        r = _res(bb)
        t = r.get('task') or {}
        if bb.get('holding') is None and bb.get('arm_state') == 'ok' and not LATCH['reason'] and not bb.get('abort'):
            # 쥐었는지 모름 (결과를 못 받음). 팔 정리(carry)는 이미 끝났다 → 쥔 것으로 보고 놓기를 한다.
            # 실제로 빈손이면 놓기 서버가 ERR_NOT_HOLDING 으로 알려 주고, 그때 다시 집는다 (사람 요청 없이 끝까지)
            bb['holding'] = True
            note_replan(agent, bb, 'R-unknown', f'{tkey(t)} 쥐었는지 모름 → 쥔 것으로 보고 자리에서 놓기 (빈손이면 놓기 서버가 알려 줌)')
        ss = bb['seat_state'].get(t.get('seat'))
        if not r.get('ok') and _fail_stage(bb) in SEAT_STAGES and ss is not None and rule_on('seat'):
            if ss['final_try']:
                ss['gave_up'] = True
            elif ss['nav_fail_count'] >= int(RP()['seat_block_after']) and not ss['blocked']:
                ss['blocked'] = True
                note_replan(agent, bb, 'R-seat', f'{ko_seat(t["seat"])} 이동·주차 {ss["nav_fail_count"]}번 실패 → 막힌 자리로 보고 그 자리 작업을 뒤로 미룸')
        self.status = Status.SUCCESS
        return self.status


class Decide(Node):
    """task_outcome Fallback 이 고른 결과를 bb['decision'] 에 적는다 (done|retry|retarget|defer|abort|giveup|giveup_item|giveup_seat)."""

    def __init__(self, name, agent, do='giveup'):
        super().__init__(f'Decide[{do}]')
        self.type = 'Action'
        self.do = do

    async def run(self, agent, bb):
        bb['decision'] = self.do
        r = _res(bb)
        t = r.get('task') or {}
        if self.do == 'defer':
            st = _fail_stage(bb)
            seat_ss = bb['seat_state'].get(t.get('seat'), {})
            if st == 'find' and (r.get('fail') or {}).get('absent'):
                why, rule = '식기함에 없음', 'R-empty'
            elif st in SEAT_STAGES and seat_ss.get('blocked'):
                why, rule = f'{ko_seat(t.get("seat"))} 막힘', 'R-seat'
            else:
                why, rule = f'방법을 다 써도 안 됨 ({st or "?"}) → 다른 작업을 끝낸 뒤 한 번 더', 'R-defer'
            bb['defer_why'], bb['defer_rule'] = why, rule
            note_replan(agent, bb, rule, f'{tkey(t)} 를 뒤로 미룸 ({why}), 다른 작업 먼저')
        if TICK_LOG and self.do != 'done':
            say(agent, f'작업 결과: {tkey(t)} → {self.do} (실패 단계 {_fail_stage(bb) or "-"}, 시도 {r.get("attempt")}/{r.get("allowed")})')
        self.status = Status.SUCCESS
        return self.status


class DropLowPriority(Node):
    """TimeEnough 가 실패했을 때: 우선순위 낮은 물건부터 남은 작업을 뺀다. 항상 SUCCESS."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'

    async def run(self, agent, bb):
        short = bb.pop('budget_short', None)
        if short:
            drop_low_priority(agent, bb, *short)
        self.status = Status.SUCCESS
        return self.status


class SortQueue(Node):
    """남은 작업 순서만 바꾼다: 미룬 것(막힌 자리, 빈 물건)은 뒤로, 나머지는 seat_first(같은 자리 먼저).
    시간 목표(2명 6분)보다 늦어지면 물건 우선순위 순으로 바꿔 모든 자리에 중요한 물건부터 놓는다. 항상 SUCCESS."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'

    async def run(self, agent, bb):
        if replan_on() and bb.get('queue') is not None and not bb.get('abort') and bb.get('order'):
            if not bb.get('behind') and RP().get('order') == 'seat_first':
                why = behind_target(bb)
                if why:
                    bb['behind'] = why
                    note_replan(agent, bb, 'R-pace', f'시간 목표보다 늦음 ({why}) → 남은 작업을 물건 우선순위 순으로')
            before = [tkey(t) for t in bb['queue']]
            sort_queue(bb)
            after = [tkey(t) for t in bb['queue']]
            if before != after:
                note_replan(agent, bb, 'order', '남은 순서 → ' + ', '.join(after))
        self.status = Status.SUCCESS
        return self.status


class BatteryOk(Node):
    """매 tick: 배터리 전압이 battery_min_v 이상인가. 토픽을 안 정했거나 값이 아직 없으면 통과 (확인 필요: LIMO 배터리 토픽).
    최상위 ReactiveSequence 맨 앞에 있어서, 낮아지면 그 tick 에 하던 동작을 모두 취소하고 (halt) 팔 정리 → 홈으로 간다."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Condition'
        self._v = None
        if CFG['battery_topic']:
            agent.ros_bridge.node.create_subscription(Float32, CFG['battery_topic'], self._on_msg, 1)

    def _on_msg(self, msg):
        self._v = msg.data

    async def run(self, agent, bb):
        bb['battery_v'] = self._v                      # 리플랜 R-budget 이 본다 (replan.battery_drop_v)
        if self._v is not None and self._v < CFG['battery_min_v']:
            if not bb.get('abort'):
                bb['abort'], bb['abort_kind'] = f'배터리 부족 {self._v:.1f} V', 'battery'
                say(agent, f'배터리 부족 ({self._v:.1f} V < {CFG["battery_min_v"]} V) → 하던 동작 취소, 남은 작업 멈추고 홈으로', 'error')
            self.status = Status.FAILURE
        else:
            self.status = Status.SUCCESS
        return self.status


class Holding(Node):
    """사전조건 "물건을 쥐고 있음". set_one_item 의 ReactiveSequence 가 매 tick 다시 본다.
    holding_topic (그리퍼 쥠 판정, std_msgs/Bool) 이 있으면, 운반 중(놓는 중이 아닐 때) drop_confirm_s 동안 false 면 떨어뜨렸다고 본다:
    bb['holding']=False, drops+1 → 실패 → Fallback 이 다시 집으러 가고, ReactiveSequence 가 하던 주행을 취소한다."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Condition'
        self._sensor = None
        self._false_since = None
        if CFG.get('holding_topic'):
            agent.ros_bridge.node.create_subscription(Bool, CFG['holding_topic'], self._on_msg, 10)

    def _on_msg(self, msg):
        self._sensor = bool(msg.data)
        if self._sensor:
            self._false_since = None
        elif self._false_since is None:
            self._false_since = time.monotonic()

    async def run(self, agent, bb):
        if bb.get('holding') and not bb.get('placing') and not bb.get('picking') and self._sensor is False \
                and self._false_since is not None and time.monotonic() - self._false_since >= float(CFG['drop_confirm_s']):
            t = bb.get('task') or {}
            bb['holding'] = False
            bb['drops'] = bb.get('drops', 0) + 1
            bb['episode'] = []                     # 다시 집기는 보통 방법부터
            say(agent, f'운반 중 {josa(ko_item(t.get("item", "")), "을를")} 떨어뜨림 (그리퍼 판정) → 하던 주행 취소, 다시 집으러 감', 'warn')
            note_replan(agent, bb, 'R-drop', f'{tkey(t)} 떨어뜨림 → 다시 집기 (드롭 {bb["drops"]}번째)')
        if bb.get('skip_hold') and bb.get('task') and bb['skip_hold'] == tkey(bb['task']):
            self.status = Status.SUCCESS           # 집기 건너뜀·팔 끔: 쥔 셈 치고 자리로 간다 (실제로는 빈손이라 떨어뜨림 감지 안 함)
            return self.status
        self.status = Status.SUCCESS if bb.get('holding') else Status.FAILURE
        return self.status


# ---------------------------------------------------------------- 액션 공통 ------------------------------------------------------

class TimedAction(ActionWithROSAction):
    """서버 대기 시간·실행 시간 제한, 거절된 goal 은 바로 FAILURE. 실패 이유는 blackboard['last_error'] 에 남긴다.

    프레임워크의 ActionWithROSAction.run/halt/_on_goal_response 는 쓰지 않고 여기서 다시 만든다 (리뷰 지적 1):
    - 상태: idle → active(보냄, 응답·결과 기다림) → stopping(취소 보냄, 멈춤 확인 기다림) → idle
    - 시간 초과면 취소를 보내고 stopping 에서 RUNNING 을 계속 돌려준다. 서버가 끝 상태를 알려 주면 그때 FAILURE.
      stop_confirm_timeout_s 안에 확인이 안 오면 MOTION.poll 이 중단·잠금을 걸고 FAILURE.
    - goal 응답·결과는 표(token)에만 기록되고, 이 노드의 상태는 BT tick 에서만 바뀐다. 그래서 늦은 응답이 'running' 으로 되돌리지 못한다.
    - halt() 는 기다릴 수 없어서 취소만 보내고 표를 '멈추는 중'으로 남긴다. 다음에 움직이려는 노드가 그 표가 끝날 때까지 기다린다."""

    def __init__(self, name, agent, spec, key):
        # ActionWithROSAction.__init__ 은 노드마다 ActionClient 를 새로 만들어서 부르지 않고, 같은 필드를 공유 클라이언트로 채운다 (12/11, 위 _SHARED_CLIENTS)
        Node.__init__(self, name)
        self.ros = agent.ros_bridge
        self.client = shared_action_client(self.ros.node, spec, CFG['names'][key])
        self._goal_handle, self._result_future, self._phase = None, None, 'idle'
        self.type = 'Action'
        self.key = key
        self.stage = key                  # 리플랜이 보는 실패 단계 이름 (GoTo·Align 은 nav_holder, align_seat 처럼 장소를 붙인다)
        self.timeout = float(CFG['timeouts_s'][key])
        self._t0 = None
        self._wait0 = None
        self._token = None
        self._stop_reason = None
        self._stop_code = None
        self._bb = None

    def fail(self, agent, bb, reason, code=None, **extra):
        """실패 기록. code = 실패 이유 코드 (docs/design/bt-ppa.md "액션 인터페이스" 표: NO_SERVER, REJECTED, TIMEOUT, NO_PROGRESS …)"""
        bb['last_error'] = f'{self.name}: {reason}'
        bb['last_fail'] = dict({'stage': self.stage, 'reason': reason, 'code': code or 'FAILED'}, **extra)
        stage = bb.setdefault('stage_fail', {})          # 단계별 실패 횟수 (결과 기록용)
        stage[self.key] = stage.get(self.key, 0) + 1
        say(agent, f'{self.name} 실패: {reason}', 'warn')
        self.status = Status.FAILURE
        return self.status

    def skip_motion(self, agent, bb):
        """움직이지 않고 끝낼 경우 (하위 클래스가 고른다). None 이면 보통대로 명령을 보낸다."""
        return None

    def ready(self, agent, bb):
        """명령을 보내기 전에 기다릴 것이 있으면 False (RUNNING 으로 기다림). Dock 이 위치 안정을 기다린다."""
        return True

    def after_ready(self, agent, bb):
        """ready 가 끝난 뒤 명령을 보내지 않고 끝낼 경우 상태를 돌려준다. None 이면 보통대로 보낸다."""
        return None

    async def run(self, agent, bb):
        self._bb = bb
        MOTION.poll(agent, bb)
        now = time.monotonic()
        if self._phase == 'idle':
            skip = self.skip_motion(agent, bb)
            if skip is not None:
                self.status = skip
                return self.status
            why = blocked_reason(bb)
            if why:
                # 잠금이 걸렸거나 팔 상태를 모르면 명령을 보내지 않는다 (사람 확인 전)
                bb['last_error'] = f'{self.name}: 명령 안 보냄 ({why})'
                bb['last_fail'] = {'stage': 'blocked', 'reason': why}
                say(agent, f'{self.name}: 움직이지 않음 — {why}', 'warn')
                self.status = Status.FAILURE
                return self.status
            if not wait_for_motion_slot(self, agent, bb):
                self.status = Status.RUNNING
                return self.status
            if not self.ready(agent, bb):
                self.status = Status.RUNNING
                return self.status
            early = self.after_ready(agent, bb)
            if early is not None:
                self.status = early
                return self.status
            if not self.client.server_is_ready():
                if self._wait0 is None:
                    self._wait0 = now
                if now - self._wait0 > CFG['server_wait_s']:
                    self._wait0 = None
                    return self.fail(agent, bb, f'서버 {CFG["names"][self.key]} 없음', 'NO_SERVER')
                self.status = Status.RUNNING
                return self.status
            self._wait0 = None
            goal = self._build_goal(agent, bb)
            if goal is None:
                return self.fail(agent, bb, '목표를 만들 수 없음')
            tk = MOTION.begin(self.name, self.key)
            self._token, self._t0, self._stop_reason = tk, now, None
            self.on_send(agent, bb)
            self.client.send_goal_async(goal, feedback_callback=lambda m, t=tk: MOTION.on_feedback(t, m)) \
                .add_done_callback(lambda f, t=tk: MOTION.on_goal_response(t, f))
            self._phase = 'active'
            self.status = Status.RUNNING
            return self.status

        e = MOTION.get(self._token)
        if self._phase == 'active':
            if e is not None and e['done']:
                self._finish()
                if e['rejected']:
                    return self.fail(agent, bb, '서버가 요청을 거절함', 'REJECTED')
                return self._interpret_result(e['result'], agent, bb, e['status'])
            stall = self.check_progress(agent, bb, now, e)
            if stall:
                self._stop_reason, self._stop_code = stall, 'NO_PROGRESS'
                MOTION.request_stop(self._token, stall)
                MOTION.poll(agent, bb)
                self._phase = 'stopping'
            elif now - self._t0 > self.timeout:
                self._stop_reason, self._stop_code = f'시간 초과 {self.timeout:g} s', 'TIMEOUT'
                MOTION.request_stop(self._token, self._stop_reason)
                MOTION.poll(agent, bb)
                self.state_unknown(agent, bb)
                self._phase = 'stopping'
            self.status = Status.RUNNING
            return self.status

        if self._phase == 'stopping':
            if e is None or e['done']:
                self._finish()
                return self.fail(agent, bb, f'{self._stop_reason} (취소 뒤 멈춤 확인됨, 상태 {e["status"] if e else "?"})', self._stop_code)
            if MOTION.is_stuck(self._token):
                self._finish(keep=True)
                return self.fail(agent, bb, f'{self._stop_reason}, 취소했지만 멈춤 확인 없음', 'STOP_UNCONFIRMED')
            self.status = Status.RUNNING
            return self.status

        self.status = Status.RUNNING
        return self.status

    def _finish(self, keep=False):
        if self._token is not None:
            MOTION.release(self._token)
        self._token, self._t0, self._phase = None, None, 'idle'
        if self._bb is not None:
            self.on_finish(self._bb)

    def on_send(self, agent, bb):
        """goal 을 보낼 때 (하위 클래스: 팔이 움직이기 시작했다고 적는 등)."""

    def on_finish(self, bb):
        """goal 이 끝났거나 멈췄을 때 (결과 해석 전)."""

    def on_halt(self, bb):
        """진행 중에 상위 단계가 멈췄을 때 (하위 클래스: 집기·놓기는 쥐었는지 모름으로 둔다)."""

    def check_progress(self, agent, bb, now, entry):
        """진행 중 매 tick: 멈춰야 할 이유(제자리걸음 등)가 있으면 그 설명. 없으면 None."""
        return None

    def _interpret_result(self, result, agent, bb, status_code=None):
        if status_code != GoalStatus.STATUS_SUCCEEDED:
            self.state_unknown(agent, bb)
            return self.fail(agent, bb, f'액션 상태 {status_code}')
        return self.judge(result, agent, bb)

    def judge(self, result, agent, bb):
        return Status.SUCCESS

    def state_unknown(self, agent, bb):
        """결과를 못 받고 끝났을 때 (시간 초과·abort). 집기·놓기는 쥐고 있는지 모르게 되므로 하위 클래스에서 처리한다."""

    def halt(self):
        # 동기 함수라 기다릴 수 없다: 취소를 보내고 표를 '멈추는 중'으로 남긴다. 다음 동작 노드가 멈춤 확인까지 기다린다.
        if self._token is not None:
            if self._phase == 'active':
                MOTION.request_stop(self._token, '상위 단계가 멈춤')
                if self._bb is not None:
                    self.on_halt(self._bb)
            MOTION.release(self._token)
            if self._bb is not None:
                self.on_finish(self._bb)
        self._token, self._t0, self._phase = None, None, 'idle'
        self._wait0 = None


# ---------------------------------------------------------------- 단계별 노드 ----------------------------------------------------

def opposite_pose(kind, bb):
    """반대쪽 출발점 (places.yaml approach_opposite). 식기함은 holder_spots[이름], 식탁은 자리 항목. 없으면 None."""
    if kind == 'seat':
        return seat_entry(bb['task']['seat']).get('approach_opposite')
    return ((PLACES.get('holder_spots') or {}).get(station_of(bb, 'holder')) or {}).get('approach_opposite')


def behind(p, d):
    """p 에서 서는 방향 반대로 d m 물러난 점."""
    yaw = math.radians(float(p.get('yaw_deg', 0.0)))
    return {'x': float(p['x']) - d * math.cos(yaw), 'y': float(p['y']) - d * math.sin(yaw), 'yaw_deg': p.get('yaw_deg', 0.0)}


# Nav2 오류 중 "길이 막힘" (ComputePathToPose START_OCCUPIED 205·GOAL_OCCUPIED 206·NO_VALID_PATH 208, FollowPath NO_VALID_CONTROL 106)
NAV_BLOCKED = {205, 206, 208, 106}


class GoTo(TimedAction):
    """Nav2 큰 이동 (목적지 = 옆면과 평행한 출발점). target:
      holder / seat                 이 작업의 식기함 출발점(holder_s1~s4, places.yaml) / 자리 출발점
      holder_opposite / seat_opposite  반대쪽 출발점 (places.yaml approach_opposite, 없으면 움직이지 않고 실패 → Fallback 다음 가지)
      holder_back                   reapproach 경유점 (approach_alt, 없으면 backoff_m 뒤)
      back                          마지막 이동 목표에서 backoff_m 물러난 점 ("30 cm 물러나기").
                                    [임시] Nav2 로 간다. 실행기에 똑바로 후진하는 BackOff 동작이 생기면 바꾼다 (bt-ppa.md 다음 단계)
      home                          홈
    제자리걸음: nav_progress_s 동안 Nav2 feedback 의 남은 거리가 nav_min_progress_m 이상 줄지 않으면 취소하고 실패 (NO_PROGRESS).
    자리로 가는 이동이 실패하면 seat_state.nav_fail_count +1 (자리 막힘 판단)."""

    def __init__(self, name, agent, target='holder'):
        super().__init__(name, agent, NavigateToPose, 'nav')
        self.target = target
        self._agent = agent
        self.name = f'GoTo[{target}]'
        self.kind = 'seat' if target.startswith('seat') else 'holder' if target.startswith('holder') else target
        self.stage = 'nav_' + self.kind
        self._best = None
        self._d0, self._ovs, self._retry, self._resend_yaw = None, None, 0, None   # 지나침 다시 보내기 (12/11)

    def _pose(self, bb):
        """(목표 dict, 이름). 없으면 (None, 이유)."""
        if self.target in ('holder_stage', 'seat_stage'):
            # 대기 자리 = 주차 자리 뒤 stage_m. 목표 방향은 그 옆면의 도킹 방향 (주차 방향) 으로 고정한다.
            # 예전에는 '지금 자리 → 대기 자리' 방향이라 대기 자리 근처에서는 아무 방향이나 나왔다 (11/26 실물 3차, -113°~114°)
            refresh_places(self._agent)
            e = station_entry(bb, self.kind)
            sx, sy, h = stage_of(e)
            return {'x': sx, 'y': sy, 'yaw_deg': math.degrees(h)}, f'{station_of(bb, self.kind)} 대기 자리'
        if self.target == 'seat':
            return seat_entry(bb['task']['seat'])['approach'], bb['task']['seat']
        if self.target == 'holder':
            spot = station_of(bb, 'holder')
            return spot_pose(spot), spot
        if self.target in ('holder_opposite', 'seat_opposite'):
            p = opposite_pose(self.kind, bb)
            return (p, f'{station_of(bb, self.kind)} 반대쪽 출발점') if p else (None, '반대쪽 출발점이 places.yaml 에 없음')
        if self.target == 'holder_back':
            spot = station_of(bb, 'holder')
            p, how = spot_alt_pose(spot)
            return p, f'{spot} 경유점 ({how})'
        if self.target == 'back':
            last = bb.get('last_goal_pose')
            if not last:
                return None, '물러날 기준(마지막 이동 목표)이 없음'
            d = float(RP()['backoff_m'])
            return behind(last, d), f'{d:.2f} m 물러나기'
        return PLACES[self.target], self.target

    def skip_motion(self, agent, bb):
        if self.target in ('holder_stage', 'seat_stage', 'home') and (bb.get('task') or self.target == 'home'):
            p = self._pose(bb)[0] if self.target != 'home' else PLACES['home']
            cur = map_pose(agent)
            if p is not None and cur is not None and math.hypot(float(p['x']) - cur[0], float(p['y']) - cur[1]) < float(CFG['dock']['near_goal_m']):
                # 이미 목표 위: Nav2 를 보내지 않는다 (가까운 목표의 제자리 회전은 MPPI 가 못 해 제자리걸음). 방향은 앞뒤 Turn 이 맞춘다
                say(agent, f'{self.name}: 이미 목표 {CFG["dock"]["near_goal_m"]:g} m 안 '
                           f'({math.hypot(float(p["x"]) - cur[0], float(p["y"]) - cur[1]):.2f} m) → 이동 안 함')
                if self.target != 'home':
                    bb['near'] = station_of(bb, self.kind)
                if not (self.target == 'home' and blocked_reason(bb)):
                    return Status.SUCCESS
        if self.target == 'home' and bb.get('order'):
            # 쥐고 있어도 바로 앞의 팔 정리(carry)가 성공했으면 쥔 채 이동 자세라 주행해도 된다.
            # 안전 잠금(팔 상태 모름 포함)일 때만 제자리에 멈춘다
            why = blocked_reason(bb)
            if why:
                say(agent, f'홈으로 가지 않고 제자리에서 멈춥니다 (안전 잠금: {why})', 'error')
                return Status.SUCCESS
        if self.target not in ('home',) and bb.get('task'):
            p, why = self._pose(bb)
            if p is None:
                # 움직이지 않고 실패 → Fallback 이 다음 방법으로 (자리 막힘 횟수에는 넣지 않는다)
                bb['last_error'] = f'{self.name}: {why}'
                bb['last_fail'] = {'stage': self.stage, 'reason': why, 'code': 'NO_TARGET'}
                say(agent, f'{self.name}: {why} → 건너뜀')
                return Status.FAILURE
        return None

    def on_send(self, agent, bb):
        bb['parked'], bb['near'] = None, None          # 바퀴가 움직인다 → 주차·출발점 도착 기록을 지운다
        self._best, self._near_t, self._arrived = None, None, False
        self._d0, self._ovs = None, None

    def _overshot(self, cur, g, d):
        """대기 자리를 지나쳤으면 설명 (그리고 다시 보낼 방향을 _ovs 에), 아니면 None."""
        if not self.target.endswith('_stage') or self._retry >= int(CFG['overshoot_retries']):
            return None
        bearing = math.atan2(g[1] - cur[1], g[0] - cur[0])
        rel = wrap(bearing - cur[2])
        best = self._best[0] if self._best else d
        if (d <= float(CFG['nav_arrive_now_m']) or d > float(CFG['overshoot_max_m']) or abs(rel) < math.radians(float(CFG['overshoot_deg']))
                or self._d0 is None or self._d0 - min(d, best) < float(CFG['overshoot_closer_m'])):
            return None
        self._ovs = bearing
        return f'지나침: 대기 자리가 뒤 {math.degrees(rel):+.0f}° · {d:.2f} m (후진 없음)'

    def check_progress(self, agent, bb, now, e):
        g, cur = getattr(self, '_goal_xy', None), map_pose(agent)
        if g is not None and cur is not None:
            # 지도 자리로 잰 거리 (Nav2 feedback 의 남은 거리는 실물에서 0.00 만 오는 때가 있다)
            d = math.hypot(g[0] - cur[0], g[1] - cur[1])
            if self._d0 is None:
                self._d0 = d
            ov = self._overshot(cur, g, d)
            if ov:
                return ov
            if d < float(CFG['nav_arrive_now_m']):
                self._arrived = True
                return f'도착: 지도 자리로 목표까지 {d:.2f} m (< {CFG["nav_arrive_now_m"]:g} m) → Nav2 취소하고 도착으로 봄'
        else:
            fb = (e or {}).get('feedback')
            if fb is None or not hasattr(fb, 'distance_remaining'):
                return None
            d = float(fb.distance_remaining)
        if d < float(CFG['nav_arrive_m']):
            if self._near_t is None:
                self._near_t = now
            elif now - self._near_t >= float(CFG['nav_arrive_s']):
                self._arrived = True               # 취소한 뒤 멈춤이 확인되면 fail() 이 도착 (SUCCESS) 으로 바꾼다
                return f'도착 근처 멈춤: 남은 거리 {d:.2f} m 가 {CFG["nav_arrive_s"]:g} s 동안 {CFG["nav_arrive_m"]:g} m 안 → 도착으로 봄'
        else:
            self._near_t = None
        if self._best is None or d < self._best[0] - float(CFG['nav_min_progress_m']):
            self._best = (d, now)
            return None
        lim = float(CFG['nav_progress_s'])
        fb = (e or {}).get('feedback')
        if fb is not None and int(getattr(fb, 'number_of_recoveries', 0) or 0) > 0:
            lim = min(lim, float(CFG['nav_recovery_stuck_s']))     # 12/12: Nav2 가 길을 못 만들어 복구 중 → 12 s 기다리지 않음
        if self.target.endswith('_stage') and g is not None and cur is not None and d < float(CFG['stage_arrive_m']):
            lim = float(CFG['stage_stuck_s'])
        if now - self._best[1] > lim:
            return f'제자리걸음: {lim:g} s 동안 남은 거리 {self._best[0]:.2f} m 에서 {CFG["nav_min_progress_m"]:g} m 도 못 줄임'
        return None

    def fail(self, agent, bb, reason, code=None, **extra):
        if self.target.endswith('_stage') and (code == 'NO_PROGRESS' or (code == 'NAV_FAILED' and extra.get('nav_error') == 105)):
            g, cur = getattr(self, '_goal_xy', None), map_pose(agent)
            d = math.hypot(g[0] - cur[0], g[1] - cur[1]) if g is not None and cur is not None else None
            if d is not None and d < float(CFG['stage_arrive_m']):
                self._arrived = False
                say(agent, f'{self.name}: 대기 자리 {d:.2f} m 에서 멈춤 → 도착으로 보고 도킹 ({reason})', 'warn')
                self.status = self.judge(None, agent, bb)
                return self.status
        if code == 'NO_PROGRESS' and self._ovs is not None:
            # 지나침: 멈춤은 확인됨 (stopping 단계에서 옴). 목표를 보는 방향으로 다시 보낸다 (다음 tick 에 idle 단계가 보냄)
            self._resend_yaw, self._ovs = self._ovs, None
            self._retry += 1
            say(agent, f'{self.name}: {reason} → 목표 쪽 {math.degrees(self._resend_yaw):.0f}° 를 보게 다시 보냄 '
                       f'({self._retry}/{int(CFG["overshoot_retries"])})', 'warn')
            self.status = Status.RUNNING
            return self.status
        if getattr(self, '_arrived', False) and code == 'NO_PROGRESS':
            # 도착 근처에서 멈춘 Nav2 를 취소했고 멈춤도 확인됨 → 도착
            self._arrived = False
            say(agent, f'{self.name}: {reason}')
            self.status = self.judge(None, agent, bb)
            return self.status
        if self.kind == 'seat' and bb.get('task'):
            ss = bb.get('seat_state', {}).get(bb['task']['seat'])
            if ss is not None:
                ss['nav_fail_count'] += 1
        return super().fail(agent, bb, reason, code or 'NAV_FAILED', **extra)

    def _interpret_result(self, result, agent, bb, status_code=None):
        if status_code != GoalStatus.STATUS_SUCCEEDED:
            # Nav2 가 길이 막혔다고 한 것 (자리·목표가 막힘, 길 없음, 장애물 때문에 못 움직임) 만 BLOCKED. 그때만 "기다렸다 다시" 가 기다린다
            code = int(getattr(result, 'error_code', 0) or 0) if result is not None else 0
            self.state_unknown(agent, bb)
            return self.fail(agent, bb, f'액션 상태 {status_code} (Nav2 오류 {code} {getattr(result, "error_msg", "") if result is not None else ""})',
                             'BLOCKED' if code in NAV_BLOCKED else 'NAV_FAILED', nav_error=code)
        return self.judge(result, agent, bb)

    def judge(self, result, agent, bb):
        if self.target in ('holder', 'seat', 'holder_opposite', 'seat_opposite', 'holder_stage', 'seat_stage'):
            bb['near'] = station_of(bb, self.kind)
        return Status.SUCCESS

    def _build_goal(self, agent, bb):
        if bb.get('task') or self.target == 'home':
            p, label = self._pose(bb) if self.target != 'home' else (PLACES['home'], 'home')
        else:
            p, label = PLACES[self.target], self.target
        if p is None:
            return None
        if self._resend_yaw is not None:
            p = dict(p, yaw_deg=math.degrees(self._resend_yaw))    # 지나침 다시 보내기: 도착 방향만 바꿈 (자리는 그대로)
            self._resend_yaw = None
        else:
            self._retry = 0                                          # 새로 보내는 이동
        if self.target != 'back':
            bb['last_goal_pose'] = dict(p)
        goal = NavigateToPose.Goal()
        goal.pose = make_pose(p)
        self._goal_xy = (float(p['x']), float(p['y']))
        # stamp 은 0 (= 가장 최근 변환). BT 노드 시계가 시뮬 시계가 아니면 '미래 시각' 변환 오류가 난다 (11/25 시험)
        if self.target.endswith('_stage'):
            goal.behavior_tree = os.path.expanduser(os.environ.get('TS_STAGE_BT') or CFG['dock']['stage_bt'] or '')
        say(agent, f'이동: {label} ({float(p["x"]):.2f}, {float(p["y"]):.2f}, {float(p.get("yaw_deg", 0)):.0f}°)')
        return goal


class Park(TimedAction):
    """옆면 따라 주차 (ParkAlongSide, 11/19 실물 구조). Nav2 가 출발점에 세운 뒤 라이다로 옆면을 따라 들어가 간격 3 cm 로 맞춘다.
    서버가 성공이라고 해도 결과 측정값이 park 범위(간격 0.5~8 cm, 앞뒤 ±5 cm, 방향 ±5°) 밖이면 실패 (OUT_OF_TOLERANCE).
    성공하면 bb['parked'] = 서는 곳 이름 → AtStation 이 참. 자리 주차 실패도 nav_fail_count +1."""

    def __init__(self, name, agent, target='holder'):
        super().__init__(name, agent, ParkAlongSide, 'park')
        self.target = target
        self.name = f'Park[{target}]'
        self.stage = f'park_{target}'

    def on_send(self, agent, bb):
        bb['parked'] = None

    def _build_goal(self, agent, bb):
        goal = ParkAlongSide.Goal()
        goal.station = station_of(bb, self.target)
        goal.target_gap_m = float(CFG['park']['target_gap_m'])
        return goal

    def fail(self, agent, bb, reason, code=None, **extra):
        if self.target == 'seat' and bb.get('task'):
            ss = bb.get('seat_state', {}).get(bb['task']['seat'])
            if ss is not None:
                ss['nav_fail_count'] += 1
        return super().fail(agent, bb, reason, code or 'PARK_FAILED', **extra)

    def judge(self, result, agent, bb):
        c = CFG['park']
        meas = f'간격 {result.gap_m * 100:.1f} cm, 앞뒤 {result.along_error_m * 100:+.1f} cm, 방향 {result.yaw_error_deg:+.1f}°'
        if not result.success:
            return self.fail(agent, bb, f'주차 실패 ({result.message}, {meas})', f'PARK_ERR_{result.error_code}')
        if not (c['gap_min_m'] <= result.gap_m <= c['gap_max_m'] and abs(result.along_error_m) <= c['along_tol_m']
                and abs(result.yaw_error_deg) <= c['yaw_tol_deg']):
            return self.fail(agent, bb, f'주차 범위 밖 ({meas})', 'OUT_OF_TOLERANCE')
        bb['parked'] = station_of(bb, self.target)
        say(agent, f'주차 완료: {bb["parked"]} ({meas})')
        return Status.SUCCESS


class Turn(TimedAction):
    """제자리 회전 (Nav2 Spin, 도는 동안 몸이 닿는지 Nav2 가 본다). toward:
      stage = 대기 자리 쪽을 보게. 지금 방향과 turn_first_deg 이하로 다르면 돌지 않는다 (후진 없는 MPPI 가 제자리 180° 를 못 해서, 11/25)
      park  = 주차 방향 (대기 자리에 선 뒤). turn_tol_deg 안이면 돌지 않는다.
    대기 자리 (가구에서 1 m) 와 빠진 자리 (가구 끝에서 26 cm, 모서리까지 30 cm > 회전 반경 19.5 cm) 에서만 쓴다."""

    def __init__(self, name, agent, target='holder', toward='park'):
        super().__init__(name, agent, Spin, 'spin')
        self.target, self.toward = target, toward
        self.name = f'Turn[{target}:{toward}]'
        self.stage = f'turn_{target}'
        self._d = None

    def _delta(self, agent, bb):
        """돌 양 (rad). 0 이면 안 돎. 가까운 목표 (short_goal_m 안) 면 목표 쪽이 아니라 목표의 방향 (대기 자리 = 주차 방향, 홈 = 홈 방향) 으로."""
        refresh_places(agent)
        cur = map_pose(agent)
        if cur is None:
            return None
        D = CFG['dock']
        if self.target == 'home':           # toward=home: 홈이 가까울 때만 홈 방향으로 돈다 (먼 홈은 Nav2 가 돎, 큰 회전 먼저 하기는 미룸). home_final = 도착 뒤
            hp = PLACES['home']
            gx, gy, gh = float(hp['x']), float(hp['y']), math.radians(float(hp.get('yaw_deg', 0.0)))
            if self.toward == 'home_final':
                # 11/26 리드: 홈에 도착하면 식기함을 바라보게 (다음 주문이 식기함 쪽으로 곧게 출발). 식기함을 모르면 저장 방향
                hc = holder_center()
                if hc is not None and math.hypot(hc[0] - cur[0], hc[1] - cur[1]) > 0.3:
                    return wrap(math.atan2(hc[1] - cur[1], hc[0] - cur[0]) - cur[2])
                return wrap(gh - cur[2])
            if math.hypot(gx - cur[0], gy - cur[1]) >= float(D['short_goal_m']):
                return 0.0
            return wrap(gh - cur[2])
        e = station_entry(bb, self.target)
        if self.toward == 'stage':
            sx, sy, sh = stage_of(e)
            dist = math.hypot(sx - cur[0], sy - cur[1])
            toward = math.atan2(sy - cur[1], sx - cur[0])
            if dist < float(D['short_goal_m']) and not (dist > 0.15 and abs(wrap(toward - cur[2])) > math.radians(90.0)):
                want = sh                   # 대기 자리 근처: 대기 자리 방향 (= 주차 방향) 으로 먼저 돈다
            elif dist < float(D['short_goal_m']):
                # 12/16 리드: 가까워도 대기 자리가 뒤쪽 (90° 넘게) 이면 그쪽을 먼저 본다. 후진 없는 MPPI 는 가까운 뒤 목표에서
                # 제자리걸음 (Failed to make progress) 으로 끝남 (12/16 18:41·20:38). 도착 뒤 주차 방향은 도킹 제어기가 맞춘다
                want = toward
            else:
                want = math.atan2(sy - cur[1], sx - cur[0])
        else:
            want = park_of(e)[2]
        return wrap(want - cur[2])

    def skip_motion(self, agent, bb):
        d = self._delta(agent, bb)
        if d is None:
            say(agent, f'{self.name}: 지금 방향을 몰라 (TF 없음) 돌지 않음', 'warn')
            return Status.SUCCESS
        lim = float(CFG['dock']['turn_first_deg' if self.toward == 'stage' else
                               'short_turn_deg' if self.toward == 'home' else 'turn_tol_deg'])   # park·home_final = turn_tol_deg
        if abs(math.degrees(d)) <= lim:
            return Status.SUCCESS
        self._d = d
        return None

    def on_send(self, agent, bb):
        bb['parked'] = None

    def _build_goal(self, agent, bb):
        if self._d is None:
            return None
        g = Spin.Goal()
        g.target_yaw = float(self._d)
        g.time_allowance.sec = int(self.timeout)
        say(agent, f'{self.name}: 제자리 회전 {math.degrees(self._d):+.0f}°')
        return g

    def fail(self, agent, bb, reason, code=None, **extra):
        # 12/11: 대기 자리 쪽으로 먼저 돌기 (toward=stage) 는 '돌아 두면 좋은' 단계다. 식기함에서 빠진 직후 160~180° 를 제자리에서 돌면
        #   몸 모서리가 가구·벽 칸을 쓸어 Nav2 Spin 이 'Collision Ahead' 로 거부 (오늘 8 번) → 옆면 서기 전체가 실패했다.
        #   거부되면 돌지 않고 다음 이동 (GoTo 대기 자리, MPPI 가 앞으로 가며 돎) 으로 넘긴다. 멈춤 확인은 TimedAction 이 이미 함
        if self.toward == 'stage' and code not in ('STOP_UNCONFIRMED',):
            say(agent, f'{self.name}: 제자리 회전 못 함 ({reason}) → 돌지 않고 대기 자리 이동으로 (Nav2 가 가며 돎)', 'warn')
            self.status = Status.SUCCESS
            return self.status
        return super().fail(agent, bb, reason, code, **extra)


class Dock(TimedAction):
    """주차 (Nav2 DockRobot, 대기 자리 주행 없이). 11/25 Webots 시험을 옮김: 대기 자리에서 주차 방향으로 돈 뒤
    1) 위치가 멈출 때까지 기다림 (map->odom 이 still_s 동안 still_m·still_deg 안, 최대 still_max_s)
       돌면 바퀴가 미끄러져 odom 이 몇 cm 틀어지고, 위치 추정은 멈춘 뒤 첫 몇 장에서 고친다. 그 전에 붙으면 틀린 자리로 들어간다.
    2) 자리 찾기 노드에 이번 주차 자리를 알림 (/ts/dock/expected, map). 자리 찾기가 라이다로 가구 옆면을 재 odom 틀로 낸다
    3) DockRobot (dock_type nonchg, navigate_to_staging_pose=False). 성공하면 bb['parked'] → AtStation 참.
    보내는 순간 bb['line'] 에 이 줄을 적는다 → 성공·실패 어느 쪽이든 LeaveStation 이 앞으로 곧게 빠진다."""

    def __init__(self, name, agent, target='holder'):
        super().__init__(name, agent, DockRobot, 'dock')
        self.target = target
        self.name = f'Dock[{target}]'
        self.stage = f'park_{target}'
        self._hist, self._w0 = [], None
        self._goto, self._drv, self._timer, self._picked = None, None, None, None
        self._repicks, self._repick_t = 0, 0.0
        if CFG['dock'].get('ctrl') == 'simple':
            self._goto = GoTo(f'GoTo_{target}_stage', agent, target=f'{target}_stage')
            self._timer = agent.ros_bridge.node.create_timer(0.05, self._ctrl_tick)
            costmap_of(agent)                                  # 미리 구독

    # ---- 12/11 우리 단순 도킹 제어기 (CFG dock.ctrl 'simple') ----
    def _pick_stage(self, agent, bb):
        c = costmap_of(agent)
        if c is None:
            if self._picked is None:
                self._picked = False
                say(agent, f'{self.name}: 전역 costmap 이 아직 없음 → 지도로 정한 대기 거리 사용', 'warn')
            return
        refresh_places(agent)
        e = station_entry(bb, self.target)
        d, cost, ok = stage_pick(c, e)
        e['stage_m'] = d
        self._picked = True
        say(agent, f'{self.name}: 대기 거리 {d:.2f} m (costmap 비용 {cost}' + ('' if ok else ', 낮은 곳이 없어 가장 나은 곳') + ')')

    def _repick(self, agent, bb):
        """가는 동안 새로 찍힌 장애물 (전역 costmap 은 라이다 2.5 m 안만 앎) 로 고른 대기 자리가 막혔으면 다시 골라 보냄."""
        c, now = costmap_of(agent), time.monotonic()
        if c is None or now - self._repick_t < 1.0 or self._repicks >= 3:
            return
        self._repick_t = now
        e = station_entry(bb, self.target)
        d0 = float(e.get('stage_m') or CFG['dock']['stage_m'])
        px, py, ph = park_of(e)
        cost = cost_at(c, px - d0 * math.cos(ph), py - d0 * math.sin(ph))
        if cost <= int(CFG['dock']['stage_cost_max']) + 10:
            return
        d, new_cost, ok = stage_pick(c, e)
        if abs(d - d0) < 0.04 or new_cost >= cost - 5:
            return
        self._repicks += 1
        e['stage_m'] = d
        say(agent, f'{self.name}: 대기 자리가 막힘 (비용 {cost}) → 대기 거리 {d0:.2f} → {d:.2f} m (비용 {new_cost}) 로 다시 보냄', 'warn')
        self._goto.halt()

    async def run(self, agent, bb):
        if CFG['dock'].get('ctrl') != 'simple' or self._goto is None:
            return await super().run(agent, bb)
        d = self._drv
        if d is None:                                          # 1) 대기 자리까지 Nav2 (지나침 다시 보내기·도착 인정은 GoTo 그대로)
            if self._goto.status != Status.RUNNING and station_of(bb, self.target):
                self._repicks, self._repick_t = 0, time.monotonic()
                self._pick_stage(agent, bb)
            elif station_of(bb, self.target):
                self._repick(agent, bb)
            st = await self._goto.run(agent, bb)
            if st == Status.RUNNING:
                self.status = Status.RUNNING
                return self.status
            if st != Status.SUCCESS:
                self.status = Status.FAILURE
                return self.status
            why = blocked_reason(bb)
            if why:
                return self.fail(agent, bb, f'움직이지 않음 — {why}', 'BLOCKED')
            if not wait_for_motion_slot(self, agent, bb):
                self.status = Status.RUNNING
                return self.status
            refresh_places(agent)
            io = robot_io(agent)
            e = station_entry(bb, self.target)
            self.on_send(agent, bb)                            # bb['line']: 성공·실패 어느 쪽이든 LeaveStation 이 빠짐
            self._ask_detector(io, e, time.monotonic())
            set_phase('drive')
            x, y, h = park_of(e)
            say(agent, f'{self.name}: {station_of(bb, self.target)} 주차 자리 ({x:.2f}, {y:.2f}, {math.degrees(h):.0f}°) 로 도킹')
            now = time.monotonic()
            self._drv = {'io': io, 'born': now, 'phase': 'wait', 't0': now, 'result': None, 'pose': None, 'det_t': now, 'odom': None, 'odom_t': now,
                         'backs': 0, 'agent': agent}
            self.status = Status.RUNNING
            return self.status
        if d['result'] is None:
            self.status = Status.RUNNING
            return self.status
        self._drv = None
        if d['result'] != 'ok':
            return self.fail(agent, bb, '도킹 실패: ' + d['result'], 'DOCK_FAILED')
        bb['parked'] = station_of(bb, self.target)
        # 12/12 리드: 도킹 끝에 라이다로 잰 실제 옆 간격 (가구 옆면 ~ 몸 옆면). 놓기가 지도 대신 이 값으로 놓을 자리를 정한다
        bb['dock_gap'] = {'station': bb['parked'], 'gap': d.get('side_prev'), 'herr': (d.get('end') or (0, 0, 0))[2]}
        try:                                                    # 12/14 리드: 도킹 끝 앞뒤를 라이다로 확인 (기록만, 동작은 안 바꿈)
            fe = self._front_edge(d['io'])
            line = bb.get('line') or {}
            if fe is not None and line.get('far') is not None:
                exp = float(line['far']) - float((d.get('end') or (0, 0, 0))[0])     # 지도로 계산한 가구 앞 끝 (몸 가운데 기준 앞으로 m)
                say(agent, f'{self.name}: 끝 모서리 (라이다) 몸 가운데 앞 {fe[0] * 100:.1f} cm (점 {fe[1]}), 지도로는 {exp * 100:.1f} cm → '
                           f'{(exp - fe[0]) * 100:+.1f} cm 더 앞으로 감' + (' (지도·위치 추정 쪽)' if abs(exp - fe[0]) > 0.03 else ''))
            else:
                say(agent, f'{self.name}: 끝 모서리 (라이다) 못 잼 (점 부족 또는 줄 정보 없음)', 'warn')
        except Exception as e:  # noqa: BLE001
            say(agent, f'{self.name}: 끝 모서리 재기 실패 {e!r}', 'warn')
        say(agent, f'{self.name}: 끝 (라이다 기준) 앞뒤 {d["end"][0] * 100:+.1f} cm, 옆 {d["end"][1] * 100:+.1f} cm, 방향 {math.degrees(d["end"][2]):+.1f}°'
                   + ('' if d.get('side_prev') is None else f', 라이다 옆 간격 {d["side_prev"] * 100:.1f} cm'))
        say(agent, f'주차 완료: {bb["parked"]}')
        self.status = Status.SUCCESS
        return self.status

    def _ctrl_tick(self):
        d = self._drv
        if d is None or d['result'] is not None:
            return
        D = CFG['dock']
        io = d['io']
        now = time.monotonic()
        stop = Twist()

        def end(result):
            io['cmd'].publish(stop)
            d['result'] = result

        det = io.get('det')
        if det is not None and det[0] >= d['born']:             # 앞 도킹에서 남은 감지 값은 쓰지 않음
            q = det[1].pose
            d['pose'], d['det_t'] = (q.position.x, q.position.y, tf_yaw(q.orientation)), det[0]
        o = io.get('odom')
        if o is not None:
            stamp = (o.header.stamp.sec, o.header.stamp.nanosec)
            if stamp != d['odom']:
                d['odom'], d['odom_t'] = stamp, now
        if now - d['t0'] > float(D['ctrl_max_s']) * (2 if d['phase'] == 'back' else 1):
            return end(f'접근이 {D["ctrl_max_s"]:g} s 를 넘음')
        if d['pose'] is None or o is None:
            if now - d['t0'] > 3.0:
                return end('자리 찾기 (/detected_dock_pose) 가 3 s 안에 안 옴')
            return io['cmd'].publish(stop)
        if now - d['det_t'] > float(D['ctrl_lost_s']) and d['phase'] == 'go':
            if now - d['det_t'] > float(D['ctrl_lost_s']) + 1.0 or now - d['odom_t'] <= float(D['ctrl_stale_s']):
                return end(f'자리 찾기가 {now - d["det_t"]:.1f} s 끊김')
        if now - d['odom_t'] > float(D['ctrl_stale_s']):
            return io['cmd'].publish(stop)                     # 위치가 늦으면 선다
        p = o.pose.pose
        s, lat, herr = dock_ctrl.to_line(p.position.x, p.position.y, tf_yaw(p.orientation), *d['pose'])
        if d['phase'] == 'wait':
            d['phase'] = 'align' if abs(math.degrees(herr)) > float(D['ctrl_align_deg']) else 'check'
        if d['phase'] == 'check':                               # 이 거리에서 지울 수 없는 옆 어긋남이면 후진해 더 먼 곳에서 다시
            if dock_ctrl.reachable(s, lat) or d['backs'] >= int(D['back_tries']) or -s >= float(D['back_max_m']) - 0.05:
                d['phase'] = 'go'
                d['t0'] = now
            else:
                d['backs'] += 1
                d['phase'], d['back_xy'], d['back_t'] = 'back', (p.position.x, p.position.y), now
                say(d['agent'], f'{self.name}: 옆 {100 * lat:+.0f} cm 는 남은 {-s:.2f} m 로 못 맞춤 → 줄 맞추며 후진', 'warn')
        if d['phase'] == 'back':
            if now - d['back_t'] > 1.5 and math.hypot(p.position.x - d['back_xy'][0], p.position.y - d['back_xy'][1]) < 0.03:
                d['phase'], d['backs'] = 'go', int(D['back_tries'])     # 뒤가 막혀 못 감 (collision_monitor) → 있는 자리에서 접근
                d['t0'] = now
                say(d['agent'], f'{self.name}: 뒤가 막혀 {-s:.2f} m 에서 접근', 'warn')
                return io['cmd'].publish(stop)
            if now - d['back_t'] > 1.5:
                d['back_xy'], d['back_t'] = (p.position.x, p.position.y), now
            if -s >= float(D['back_max_m']) or (-s > 0.6 and dock_ctrl.reachable(s, lat, 0.7) and abs(herr) < 0.12):
                d['phase'] = 'check'
                return io['cmd'].publish(stop)
            v, w = dock_ctrl.back_command(lat, herr, float(D['back_v']), float(D['ctrl_k_h']), float(D['ctrl_k_y']), float(D['ctrl_w_max']))
            t = Twist()
            t.linear.x, t.angular.z = float(v), float(w)
            return io['cmd'].publish(t)
        if d['phase'] == 'align':
            if abs(math.degrees(herr)) <= 5.0:
                d['phase'] = 'check'
                return io['cmd'].publish(stop)
            t = Twist()
            t.angular.z = -math.copysign(max(0.25, min(0.8, 1.5 * abs(herr))), herr)
            return io['cmd'].publish(t)
        if D.get('side_mode') and -s <= float(D['side_start_m']):
            sm = self._side_gap(io)
            if sm is not None and d.get('side_prev') is not None and abs(sm[0] - d['side_prev']) > float(D['side_jump_m']):
                d['side_drop'] = d.get('side_drop', 0) + 1
                if d['side_drop'] <= 2:                          # 튄 장: 버림 (3 장 연속 튀면 새 값으로 받아들임)
                    say(d['agent'], f'{self.name}: 라이다 옆 간격 {sm[0] * 100:.1f} cm 가 앞 장 {d["side_prev"] * 100:.1f} cm 에서 튐 → 이 장 버림', 'warn')
                    sm = None
            if sm is not None:
                g0, hm, nb = sm
                d['side_prev'], d['side_drop'] = g0, 0
                sg = D.get('side_gap_m')                         # 12/14 리드: 직진 구간 (라이다 옆 간격) 만 따로 붙이는 목표
                tgt = float((sg.get(self.target) if isinstance(sg, dict) else sg) or D['gap_m']) if sg is not None else float(D['gap_m'])
                d['close_n'] = d.get('close_n', 0) + 1 if g0 < float(D['side_too_close_m']) else 0
                if d['close_n'] >= int(D['side_close_n']):
                    say(d['agent'], f'{self.name}: 라이다 옆 간격 {g0 * 100:.1f} cm (너무 가까움, {d["close_n"]} 장 연속) → 멈춤', 'warn')
                    return end(f'옆 간격 {g0 * 100:.1f} cm 너무 가까움')
                lat_m, herr_m = tgt - g0, hm                         # lat + = 가구 쪽 (너무 가까움)
                if not d.get('side_on'):
                    d['side_on'] = True
                    say(d['agent'], f'{self.name}: 판 옆 (남은 {-s:.2f} m) → 라이다 옆 간격으로 들어감 (간격 {g0 * 100:.1f} cm, 방향 {math.degrees(hm):+.1f}°, '
                                    f'칸 {nb}, 목표 {tgt * 100:.0f} cm; 감지기 기준 옆 {lat * 100:+.1f} cm·방향 {math.degrees(herr):+.1f}°)')
                if now - d.get('side_log', 0.0) > 1.0:
                    d['side_log'] = now
                    say(d['agent'], f'{self.name}: 라이다 옆 간격 {g0 * 100:.1f} cm, 방향 {math.degrees(hm):+.1f}°, 칸 {nb}, 남은 {-s:.2f} m')
                lat, herr = lat_m, herr_m
        v, w, done = dock_ctrl.command(s, lat, herr, float(D['ctrl_v']), float(D['ctrl_k_h']), float(D['ctrl_k_y']),
                                       float(D['ctrl_w_max']), float(D['ctrl_slow_m']), float(D['ctrl_v_end']))
        d['end'] = (s, lat, herr)
        if done:
            return end('ok')
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        io['cmd'].publish(t)

    def _front_edge(self, io):
        """가구 앞 끝 모서리: 최근 /scan 에서 몸 왼쪽 띠 (옆 몸 가장자리 ~ +0.25 m, 앞 -0.1 ~ 1.0 m) 의 점 중 가장 앞 x (몸 가운데 기준, m) 와 점 수.
        띠 안 점이 3 개 미만이면 None. 가장 앞 점 하나는 튐일 수 있어 두 번째 것을 쓴다."""
        sc = io.get('side_scan')
        if sc is None or time.monotonic() - sc[0] > 0.5:
            return None
        m = sc[1]
        D = CFG['dock']
        W, lx = float(D['body_half_w_m']), float(D['side_lidar_x'])
        xs = []
        a = m.angle_min
        for r in m.ranges:
            if m.range_min < r < 1.5:
                x, y = lx + r * math.cos(a), r * math.sin(a)
                if W < y < W + 0.25 and -0.1 < x < 1.0:
                    xs.append(x)
            a += m.angle_increment
        if len(xs) < 3:
            return None
        xs.sort()
        return xs[-2], len(xs)

    def _side_gap(self, io):
        """12/12 리드: 충돌 감시처럼 라이다 점을 바로 쓴다. 라이다는 앞 ±110° 만 봐서 몸 바로 옆은 안 보인다 → 몸 앞쪽에 보이는 가구 옆면을 쓴다.
        최근 0.3 s 안 /scan 한 장에서 base_link 앞 side_x0~side_x1, 왼쪽 몸 가장자리 ~ +side_box_m 상자 점을 5 cm 칸마다 가장 가까운 것만 골라
        직선 y = a + b·x 로 맞춘다 → (몸 중심 옆 간격 a - 반폭, 방향 오차 -atan(b)). 칸이 side_min_bins 보다 적으면 None."""
        D = CFG['dock']
        if 'side_scan' not in io:
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import LaserScan
            io['side_scan'] = None
            io['node'].create_subscription(LaserScan, CFG['names']['scan'], lambda m: io.__setitem__('side_scan', (time.monotonic(), m)),
                                           qos_profile_sensor_data)
            return None
        sc = io.get('side_scan')
        if sc is None or time.monotonic() - sc[0] > 0.3:
            return None
        m = sc[1]
        W, lx, box = float(D['body_half_w_m']), float(D['side_lidar_x']), float(D['side_box_m'])
        x0, x1 = float(D['side_x0']), float(D['side_x1'])
        bins = {}
        a = m.angle_min
        for r in m.ranges:
            if m.range_min < r < 1.2:
                x, y = lx + r * math.cos(a), r * math.sin(a)
                if x0 <= x <= x1 and W < y < W + box:
                    k = int((x - x0) / 0.05)
                    if k not in bins or y < bins[k][1]:
                        bins[k] = (x, y)
            a += m.angle_increment
        if len(bins) < int(D['side_min_bins']):
            return None
        xs = [v[0] for v in bins.values()]; ys = [v[1] for v in bins.values()]
        n = len(xs); mx, my = sum(xs) / n, sum(ys) / n
        sxx = sum((x - mx) ** 2 for x in xs)
        b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx if sxx > 1e-6 else 0.0
        a0 = my - b * mx
        return a0 - W, -math.atan(b), n

    # ---- 11/27 리드: 판 끝까지 나눠 가며 계속 확인하는 도킹 전 접근 (CFG dock.iterative) ----
    def _ask_detector(self, io, e, now):
        """자리 찾기에 이번 주차 자리 (map) 를 알리고 /detected_dock_pose (odom) 구독을 한 번 만든다."""
        px, py, ph = park_of(e)
        ex = PoseStamped(); ex.header.frame_id = 'map'
        ex.pose.position.x, ex.pose.position.y = float(px), float(py)
        ex.pose.orientation.z, ex.pose.orientation.w = math.sin(ph / 2), math.cos(ph / 2)
        if 'det' not in io:
            io['det'] = None
            io['node'].create_subscription(PoseStamped, 'detected_dock_pose',
                                           lambda m: io.__setitem__('det', (time.monotonic(), m)), 10)
        io['det'] = None
        io['expected'].publish(ex)
        self._det_t0 = now

    def _park_odom(self, agent, io, e, now, x, y, yaw):
        """이번 주차 자리 (odom 틀 x, y, 방향, 출처). 1 s 안의 라이다 값이 있으면 그것, 없으면 지도 (map->odom) 로 옮긴 값."""
        det = io.get('det')
        if det is not None and now - det[0] < 1.0:
            q = det[1].pose
            return q.position.x, q.position.y, tf_yaw(q.orientation), '라이다'
        cur = map_pose(agent)
        if cur is None:
            return None
        px, py, ph = park_of(e)
        off = wrap(yaw - cur[2])                                 # map 방향 → odom 방향
        dx, dy = px - cur[0], py - cur[1]
        c, s_ = math.cos(off), math.sin(off)
        return x + c * dx - s_ * dy, y + s_ * dx + c * dy, wrap(ph + off), '지도'

    def _approach_iter(self, agent, now, bb):
        """대기 자리 → 판 앞 지점까지 나눠 가며 확인 (11/27 리드). 실물 LIMO 는 느린 곡선을 잘 못 따라가므로 (11/26 bag:
        v 0.05·w 0.27 명령에 실제 w 0.066) 회전·곧게만 쓴다. 한 토막 (seg_m) 갈 때마다 멈추고 settle_s 기다린 뒤 자리 찾기로 다시 잰다.
          옆 |lat| > lat_tol_m → 줄 쪽으로 lat_turn_deg 돌기 → 비스듬히 |lat|/sin 만큼 직진 → 주차 방향으로 돌기
          방향만 |오차| > head_tol_deg → 주차 방향으로 제자리 회전
        회전은 그 자리에서 몸이 그리는 원 (sweep_r_m) 이 판 (자리 찾기 줄 + 판 길이) 에서 sweep_margin_m 넘게 떨어질 때만 한다.
        비스듬히 직진은 끝점이 판 앞 지점을 넘지 않고 끝점 회전도 여유가 남는 만큼만. 판 앞 지점에 서면 True (→ DockRobot 이 곧게 들어감).
        명령은 cmd_vel_nav (collision_monitor 거침), 거리·방향은 odom, 한 동작 step_max_s·전체 iter_max_s 넘으면 그대로 도킹으로 넘김."""
        D = CFG['dock']
        io = robot_io(agent)
        o = io.get('odom')
        if o is None or io.get('cmd') is None or bb is None:
            return True
        p = o.pose.pose
        x, y, yaw = p.position.x, p.position.y, tf_yaw(p.orientation)
        e = station_entry(bb, self.target)
        st = getattr(self, '_pre', None)
        if st is None:
            self._ask_detector(io, e, now)
            st = self._pre = {'iter': True, 't0': now, 'phase': 'measure', 't_stop': now, 'n_fix': 0, 'n_seg': 0, 'k': 0, 'steps': []}
        far = float(e.get('far_m', float(e.get('side_len_m', 0.6)) / 2))
        off_b = float(D['body_half_w_m']) + float(D['gap_m'])        # 주차 줄 → 판 옆면
        R, M = float(D['sweep_r_m']), float(D['sweep_margin_m'])
        s_pre = -far - (R + M)                                         # 판 앞 지점 (주차 자리 기준 앞뒤)
        th = math.radians(float(D['lat_turn_deg']))

        def clear(s, l):
            """(s 앞뒤, l 옆 +판 쪽) 에서 제자리 회전 원과 판 (s ∈ [-far, far], l ≥ off_b, 판 폭은 넉넉히 무한) 사이 여유."""
            ds = max(-far - s, 0.0, s - far)
            dl = max(off_b - l, 0.0)
            return math.hypot(ds, dl) - R

        def finish(text, level='info'):
            io['cmd'].publish(Twist())
            say(agent, f'{self.name}: {text}', level)
            if hasattr(self, '_det_t0'):
                del self._det_t0
            return True

        if now - st['t0'] > float(D['iter_max_s']):
            return finish(f'판 앞 접근이 {D["iter_max_s"]:g} s 를 넘음 → 그대로 도킹', 'warn')

        if st['phase'] == 'measure':
            io['cmd'].publish(Twist())
            if now - st['t_stop'] < float(D['settle_s']):
                return False
            det = io.get('det')
            fresh = det is not None and det[0] > st['t_stop'] + 0.1      # 멈춘 뒤 잰 값
            if not fresh and now - st['t_stop'] < float(D['settle_s']) + 2.0:
                return False
            P = self._park_odom(agent, io, e, now, x, y, yaw)
            if P is None:
                return finish('주차 자리를 모름 (라이다·지도 없음) → 그대로 도킹', 'warn')
            px, py, ph, src = P
            c, s_ = math.cos(ph), math.sin(ph)
            s = (x - px) * c + (y - py) * s_
            lat = -(x - px) * s_ + (y - py) * c
            herr = wrap(yaw - ph)
            rem = s_pre - s
            k = st['n_seg'] + st['n_fix'] + 1
            head = (f'확인 {k}: 판 앞 지점까지 {rem:+.2f} m, 옆 {lat * 100:+.1f} cm, 방향 {math.degrees(herr):+.1f}°, '
                    f'회전 여유 {clear(s, lat) * 100:.0f} cm ({src})')
            bad = abs(lat) > float(D['lat_tol_m']) or abs(math.degrees(herr)) > float(D['head_tol_deg'])
            steps = []
            latch = bool(D.get('latch_in') and src == '라이다'
                         and float(D['latch_min_m']) - 1e-3 <= rem <= float(D['latch_max_m']) + 1e-3
                         and abs(lat) <= float(D['straight_lat_m'])
                         and abs(math.degrees(herr)) <= float(D['straight_head_deg']))
            if latch:
                fh = wrap(ph - math.atan2(max(lat, 0.0), max(-s, 0.1)) - math.radians(float(D.get('fin_right_deg', 0.0))))
                short = float((D.get('along_short_m') or {}).get((bb.get('plan') or {}).get('spot'), 0.0)) if self.target == 'holder' else 0.0
                steps = [('fin', max(-s - short, 0.05), fh)]                                  # 주차 자리까지 남은 거리 전부, 판 반대쪽으로 조금 꺾은 방향
                say(agent, f'{self.name}: {head} → 맞음, 여기서 확정 → 곧게 {steps[0][1]:.2f} m 들어감 (앞뒤 {-short * 100:+.0f} cm), 오른쪽 {math.degrees(wrap(ph - fh)):.1f}° (가까운 라이다·DockRobot 안 씀)')
            if not latch and bad and st['n_fix'] < int(D['max_fix']):
                if clear(s, lat) < M:
                    say(agent, f'{self.name}: {head} → 어긋났지만 회전 여유 부족, 보정 안 함', 'warn')
                elif abs(lat) > float(D['lat_tol_m']):
                    side = -1.0 if lat > 0 else 1.0                       # 줄 쪽으로
                    want = min(abs(lat) / math.sin(th), float(D['lat_max_m']))
                    diag = want
                    while diag > 0.0:                                     # 끝점이 판 앞 지점을 넘지 않고, 끝점 회전 여유가 남게
                        es, el = s + diag * math.cos(th), lat + side * diag * math.sin(th)
                        if es <= s_pre + 1e-3 and clear(es, el) >= M:
                            break
                        diag = round(diag - 0.01, 3)
                    if diag >= 0.02:
                        steps = [('rot', wrap(ph + side * th)), ('fwd', diag, wrap(ph + side * th)), ('rot', ph)]
                        say(agent, f'{self.name}: {head} → 멈춰 회전 {math.degrees(wrap(ph + side * th - yaw)):+.0f}° · '
                            f'비스듬히 {diag:.2f} m (옆 {side * diag * math.sin(th) * 100:+.1f} cm' +
                            ('' if diag >= want - 1e-3 else f', 판 때문에 {want:.2f} → {diag:.2f} m') + ') · 회전으로 줄에 맞춤')
                    elif abs(math.degrees(herr)) > float(D['head_tol_deg']):
                        steps = [('rot', ph)]
                        say(agent, f'{self.name}: {head} → 비스듬히 갈 자리 없음, 방향만 제자리 회전 {math.degrees(-herr):+.1f}°')
                    else:
                        say(agent, f'{self.name}: {head} → 비스듬히 갈 자리 없음 (판 앞 지점 가까움), 그대로', 'warn')
                else:
                    steps = [('rot', ph)]
                    say(agent, f'{self.name}: {head} → 방향만 제자리 회전 {math.degrees(-herr):+.1f}°')
                if steps:
                    st['n_fix'] += 1
            if not steps:
                if rem > 0.01:
                    d = min(float(D['seg_m']), rem)
                    if D.get('latch_in') and rem > float(D['latch_max_m']):
                        d = min(d, rem - float(D['latch_at_m']))              # 확정 지점을 건너뛰지 않게 거기서 멈춰 잼
                    steps = [('fwd', d, ph)]
                    st['n_seg'] += 1
                    say(agent, f'{self.name}: {head} → ' + ('맞음, ' if not bad else '') + f'곧게 {d:.2f} m')
                elif (D.get('straight_in') and src == '라이다' and -s > 0.02 and abs(lat) <= float(D['straight_lat_m'])
                        and abs(math.degrees(herr)) <= float(D['straight_head_deg'])):
                    short = float((D.get('along_short_m') or {}).get((bb.get('plan') or {}).get('spot'), 0.0)) if self.target == 'holder' else 0.0
                    steps = [('fin', max(-s - short, 0.05), ph)]           # 주차 자리까지 남은 앞뒤 거리 (면별로 덜 감), 주차선 방향 유지
                    say(agent, f'{self.name}: {head} → 맞음, 도킹 서버 대신 곧게 {steps[0][1]:.2f} m 들어감 (앞뒤 {-short * 100:+.0f} cm)')
                else:
                    return finish(f'{head} → 판 앞 지점 도착 (보정 {st["n_fix"]} 번, 토막 {st["n_seg"]} 개), DockRobot 으로 곧게')
            st.update(phase='move', steps=steps, k=-1, done=True)

        # phase == 'move': 회전·곧게 한 동작씩 (odom 되먹임)
        if st.get('done'):
            st['k'] += 1; st['done'] = False
            if st['k'] >= len(st['steps']):
                io['cmd'].publish(Twist())
                st.update(phase='measure', t_stop=now)
                return False
            st.update(x0=x, y0=y, best=0.0, t_best=now, t_step=now)
        step = st['steps'][st['k']]
        cmd = Twist()
        limit = float(D['step_max_s'])
        if step[0] == 'fin':                      # 긴 직진은 감속 (collision_monitor 50 %) 되어도 끝날 시간을 줌
            limit = max(limit, 3.0 * step[1] / float(D['straight_v']))
            if now - st['t_step'] > limit:
                self._straight = f'곧게 들어가기가 {limit:.0f} s 안에 안 끝남'
                return finish(self._straight, 'warn')
        if now - st['t_step'] > limit:
            say(agent, f'{self.name}: 동작 {step[0]} 이 {D["step_max_s"]:g} s 안에 안 끝남 → 멈추고 다시 잼', 'warn')
            st['done'] = True; io['cmd'].publish(Twist()); return False
        if step[0] == 'rot':
            err = wrap(step[1] - yaw)
            if abs(err) < math.radians(1.0):
                st['done'] = True; io['cmd'].publish(Twist()); return False
            cmd.angular.z = max(-0.5, min(0.5, 1.5 * err))
            if abs(cmd.angular.z) < 0.15:
                cmd.angular.z = 0.15 if err > 0 else -0.15
        else:
            dist, hold = step[1], step[2]
            s = (x - st['x0']) * math.cos(hold) + (y - st['y0']) * math.sin(hold)
            if s > st['best'] + 0.01:
                st['best'], st['t_best'] = s, now
            if step[0] == 'fin' and (s >= dist or now - st['t_best'] > 3.0):
                ok = s >= dist - 0.03
                self._straight = 'ok' if ok else f'곧게 들어가다 {s:.2f}/{dist:.2f} m 에서 더 못 감'
                return finish(f'곧게 {s:.2f}/{dist:.2f} m 들어감' + ('' if ok else ' (더 못 감)'), 'info' if ok else 'warn')
            if s >= dist or now - st['t_best'] > 3.0:
                if s < dist:
                    say(agent, f'{self.name}: 곧게 {s:.2f}/{dist:.2f} m 에서 더 못 감', 'warn')
                st['done'] = True; io['cmd'].publish(Twist()); return False
            cmd.linear.x = float(D['straight_v'] if step[0] == 'fin' else D['iter_v'])
            cmd.angular.z = max(-0.2, min(0.2, 1.5 * wrap(hold - yaw)))
        io['cmd'].publish(cmd)
        return False

    def _pre_straight(self, agent, now, bb=None):
        """도킹 직전 동작 (11/26 리드). LIMO 는 느린 곡선을 명령의 약 1/8 만 따라가서 도킹 제어기가 옆 어긋남을 곡선으로
        지우지 못하고 왼쪽으로 꺾기만 했다. 그래서 회전·직진만 쓴다: ① 주차 줄에서 옆으로 lat_tol_m 넘게 떨어졌으면
        줄 쪽으로 lat_turn_deg 돌기 → 비스듬히 직진 → 주차 방향으로 돌아오기 ② 그다음 남은 만큼 pre_straight_m 앞으로 곧게.
        옆 어긋남은 위치 추정 지도 기준 (주차 자리 park_of). 명령은 cmd_vel_nav (collision_monitor 거침). 끝나거나 막히면 True."""
        D = CFG['dock']
        if D.get('iterative'):
            return self._approach_iter(agent, now, bb)
        dist = float(D.get('pre_straight_m', 0.0))
        io = robot_io(agent)
        o = io.get('odom')
        if o is None or io.get('cmd') is None:
            return True
        p = o.pose.pose
        x, y, yaw = p.position.x, p.position.y, tf_yaw(p.orientation)
        if getattr(self, '_pre', None) is None:
            e = station_entry(bb, self.target) if bb is not None else None
            # 자리 찾기에 이번 주차 자리를 미리 알려 라이다로 잰 실제 주차 자리 (/detected_dock_pose, odom) 를 받는다 (최대 2 s)
            if e is not None and not hasattr(self, '_det_t0'):
                px, py, ph = park_of(e)
                ex = PoseStamped(); ex.header.frame_id = 'map'
                ex.pose.position.x, ex.pose.position.y = float(px), float(py)
                ex.pose.orientation.z, ex.pose.orientation.w = math.sin(ph / 2), math.cos(ph / 2)
                if 'det' not in io:
                    io['det'] = None
                    io['node'].create_subscription(PoseStamped, 'detected_dock_pose',
                                                   lambda m: io.__setitem__('det', (time.monotonic(), m)), 10)
                io['det'] = None
                io['expected'].publish(ex)
                self._det_t0 = now
            if hasattr(self, '_det_t0') and io.get('det') is None and now - self._det_t0 < 2.0:
                return False
            steps = []
            cur = map_pose(agent)
            det = io.get('det')
            if det is not None and now - det[0] < 1.0:
                q = det[1].pose
                px, py, ph = q.position.x, q.position.y, tf_yaw(q.orientation)    # odom 틀 실제 주차 자리
                lat = -(x - px) * math.sin(ph) + (y - py) * math.cos(ph)
                hd = ph
                src = '라이다'
            elif cur is not None and e is not None:
                px, py, ph = park_of(e)
                off = wrap(yaw - cur[2])                         # map 방향 → odom 방향
                lat = -(cur[0] - px) * math.sin(ph) + (cur[1] - py) * math.cos(ph)   # +: 줄 왼쪽
                hd = ph + off                                    # 주차 방향 (odom)
                src = '지도'
            else:
                lat = None
            if lat is not None:
                if abs(lat) > float(D.get('lat_tol_m', 0.02)):
                    th = math.radians(float(D.get('lat_turn_deg', 30.0)))
                    side = -1.0 if lat > 0 else 1.0              # 줄 쪽으로
                    diag = min(abs(lat) / math.sin(th), float(D.get('lat_max_m', 0.35)))
                    steps += [('rot', wrap(hd + side * th)), ('fwd', diag), ('rot', hd)]
                    dist = max(0.0, dist - diag * math.cos(th))
                else:
                    steps += [('rot', hd)]
                say(agent, f'{self.name}: 도킹 전 옆 어긋남 {lat * 100:+.1f} cm ({src}) → ' +
                    ('회전·비스듬히 직진·회전으로 줄에 맞춤, ' if len(steps) > 1 else '') + f'그다음 곧게 {dist:.2f} m')
            if dist > 0.0:
                steps.append(('fwd', dist))
            self._pre = {'steps': steps, 'k': -1}
        d = self._pre
        if d['k'] < 0 or d.get('done'):
            d['k'] += 1; d['done'] = False
            if d['k'] >= len(d['steps']):
                io['cmd'].publish(Twist())
                if hasattr(self, '_det_t0'):
                    del self._det_t0
                return True
            d.update(x0=x, y0=y, h0=yaw, best=0.0, t_best=now)
        kind, val = d['steps'][d['k']]
        cmd = Twist()
        if kind == 'rot':
            err = wrap(val - yaw)
            if abs(err) < math.radians(2.0) or now - d['t_best'] > 6.0:
                d['done'] = True; io['cmd'].publish(Twist()); return False
            cmd.angular.z = max(-0.5, min(0.5, 1.5 * err))
            if abs(cmd.angular.z) < 0.15:
                cmd.angular.z = 0.15 if err > 0 else -0.15
        else:
            s = (x - d['x0']) * math.cos(d['h0']) + (y - d['y0']) * math.sin(d['h0'])
            if s > d['best'] + 0.01:
                d['best'], d['t_best'] = s, now
            if s >= val or now - d['t_best'] > 3.0:
                say(agent, f'{self.name}: 곧게 {s:.2f} m 감' + ('' if s >= val else ' (더 못 감)'))
                d['done'] = True; io['cmd'].publish(Twist()); return False
            cmd.linear.x = float(D.get('exit_v', 0.08))
            cmd.angular.z = max(-0.2, min(0.2, 1.5 * wrap(d['h0'] - yaw)))
        io['cmd'].publish(cmd)
        return False

    def ready(self, agent, bb):
        D = CFG['dock']
        if D.get('std'):
            return True                         # 12/11: 표준 — 대기 자리 이동부터 DockRobot 이 함
        now = time.monotonic()
        if self._w0 is None:
            self._w0, self._hist = now, []
            self._pre = None                   # 새 도킹 시도마다 도킹 전 동작을 처음부터 (정지·실패 뒤 남은 단계를 이어 하지 않음)
            self._straight = None
            if hasattr(self, '_det_t0'):
                del self._det_t0
        # 도킹 전 동작(회전·직진)을 시작했으면 끝날 때까지 이어 한다. 도는 동안 map->odom 이 움직여 '위치 안정' 검사가 깨지면
        # 중간에 끊고 도킹으로 가 버렸다 (11/26 21:4x 실물)
        if getattr(self, '_pre', None) is not None:
            if self._pre_straight(agent, now, bb):
                self._w0, self._pre = None, None
                return True
            return False
        p = map_pose(agent, 'map', 'odom')
        if p is not None:
            self._hist.append((now,) + p)
        h = self._hist
        if h and h[-1][0] - h[0][0] >= float(D['still_s']):
            win = [x for x in h if h[-1][0] - x[0] <= float(D['still_s'])]
            if all(math.hypot(x[1] - h[-1][1], x[2] - h[-1][2]) < float(D['still_m'])
                   and abs(math.degrees(wrap(x[3] - h[-1][3]))) < float(D['still_deg']) for x in win):
                if getattr(self, '_pre', None) is None:
                    say(agent, f'{self.name}: 위치 안정 {now - self._w0:.1f} s')
                if self._pre_straight(agent, now, bb):
                    self._w0, self._pre = None, None
                    return True
                return False
        if now - self._w0 > float(D['still_max_s']):
            say(agent, f'{self.name}: 위치가 {D["still_max_s"]:g} s 안에 안 멈춤 → 그대로 도킹', 'warn')
            self._w0 = None
            return True
        return False

    def after_ready(self, agent, bb):
        r, self._straight = getattr(self, '_straight', None), None
        if r is None:
            return None                                  # 곧게 들어가지 않음 → DockRobot
        self.on_send(agent, bb)                          # bb['line'] (성공·실패 어느 쪽이든 LeaveStation 이 곧게 빠짐)
        if r != 'ok':
            return self.fail(agent, bb, r, 'DOCK_FAILED')
        bb['parked'] = station_of(bb, self.target)
        say(agent, f'주차 완료: {bb["parked"]}')
        self.status = Status.SUCCESS
        return self.status

    def on_send(self, agent, bb):
        bb['parked'] = None
        x, y, h = park_of(station_entry(bb, self.target))
        e = station_entry(bb, self.target)
        bb['line'] = {'station': station_of(bb, self.target), 'x': x, 'y': y, 'h': h,
                      'far': float(e.get('far_m', float(e.get('side_len_m', 0.6)) / 2)),
                      'stage_m': float(e.get('stage_m') or CFG['dock']['stage_m'])}

    def _build_goal(self, agent, bb):
        refresh_places(agent)
        x, y, h = park_of(station_entry(bb, self.target))
        g = DockRobot.Goal()
        g.use_dock_id = False
        g.dock_pose = PoseStamped()
        g.dock_pose.header.frame_id = 'map'             # stamp 0 = 가장 최근 변환
        g.dock_pose.pose.position.x, g.dock_pose.pose.position.y = float(x), float(y)
        g.dock_pose.pose.orientation.z, g.dock_pose.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
        g.dock_type = CFG['dock']['dock_type']
        g.max_staging_time = float(self.timeout)
        g.navigate_to_staging_pose = bool(CFG['dock'].get('std'))      # 12/11: 표준이면 서버가 대기 자리까지 Nav2 로 감
        robot_io(agent)['expected'].publish(g.dock_pose)
        say(agent, f'{self.name}: {station_of(bb, self.target)} 주차 자리 ({x:.2f}, {y:.2f}, {math.degrees(h):.0f}°) 로 도킹')
        return g

    def fail(self, agent, bb, reason, code=None, **extra):
        if self.target == 'seat' and bb.get('task'):
            ss = bb.get('seat_state', {}).get(bb['task']['seat'])
            if ss is not None:
                ss['nav_fail_count'] += 1
        return super().fail(agent, bb, reason, code or 'DOCK_FAILED', **extra)

    def judge(self, result, agent, bb):
        if not result.success:
            return self.fail(agent, bb, f'도킹 실패 (오류 {result.error_code})', f'DOCK_ERR_{result.error_code}')
        bb['parked'] = station_of(bb, self.target)
        say(agent, f'주차 완료: {bb["parked"]}')
        return Status.SUCCESS

    def halt(self):
        self._w0 = None
        if self._drv is not None:
            self._drv['io']['cmd'].publish(Twist())
            self._drv = None
        if self._goto is not None:
            self._goto.halt()
        super().halt()


class LeaveStation(Node):
    """주차한 (또는 도킹하다 멈춘) 가구 옆에서 앞으로 곧게 빠진다. 후진 없음 (11/25 리드: LIMO 뒤엔 라이다·카메라가 없다).
    거리 = 그 줄의 가구 앞 끝까지 + 몸 반 길이 + exit_margin_m (지금 자리에서). odom 으로 거리를 재며 출발 방향을 지킨다.
    명령은 cmd_vel_nav 로 보내 Nav2 정지 구역 (collision_monitor Approach) 을 거친다 → 앞에 무언가 있으면 줄이거나 멈춘다.
    exit_stall_s 동안 못 나아가면 그 자리에 멈춘 채 실패. 빠질 줄이 없거나 (bb['line'] 없음) 줄에서 exit_near_m 넘게 떨어져 있으면 바로 성공.
    Nav2 의 DriveOnHeading·도킹·MPPI 는 가구 옆 3 cm 에서 지금 자리부터 '충돌' 로 봐서 못 움직였다 (11/25)."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'
        self.io = robot_io(agent)
        self._drv = None
        self._bk = None
        # 20 Hz 주행 고리는 노드 하나에 타이머 하나만 (11/25 실물: LeaveStation 마다 타이머를 만들면 트리 안 10 여 개가 초당 수백 번 깨어나 Jetson CPU 를 먹음)
        if 'leave_timer' not in self.io:
            self.io['leave_active'] = None
            self.io['leave_timer'] = agent.ros_bridge.node.create_timer(
                0.05, lambda: self.io['leave_active'] and self.io['leave_active']._tick())

    def _pose(self):
        o = self.io.get('odom')
        if o is None:
            return None
        p = o.pose.pose
        return p.position.x, p.position.y, tf_yaw(p.orientation)

    def _tick(self):
        d = self._drv
        if d is None or d.get('result') is not None:
            return
        p = self._pose()
        if p is None:
            return
        now = time.monotonic()
        s = d.get('sign', 1.0) * ((p[0] - d['x0']) * math.cos(d['h0']) + (p[1] - d['y0']) * math.sin(d['h0']))   # 지나온 거리 (후진이면 뒤로 간 거리)
        if s >= d['dist']:
            d['result'] = 'ok'
        elif s > d['best'] + 0.01:
            d['best'], d['t_best'] = s, now
        elif now - d['t_best'] > float(CFG['dock']['exit_stall_s']):
            d['result'] = 'stall'
        if d['result'] is not None:
            self.io['cmd'].publish(Twist())
            return
        cmd = Twist()
        cmd.linear.x = float(CFG['dock']['exit_v']) if d.get('sign', 1.0) > 0 else -float(CFG['dock']['leave_back_v'])
        cmd.angular.z = max(-0.2, min(0.2, 1.5 * wrap(d['h0'] - p[2])))
        self.io['cmd'].publish(cmd)
        d['s'] = s

    async def run(self, agent, bb):
        line = bb.get('line')
        if not line:
            self.status = Status.SUCCESS
            return self.status
        if self._drv is None:
            why = blocked_reason(bb)
            if why:
                bb['last_fail'] = {'stage': 'blocked', 'reason': why}
                self.status = Status.FAILURE
                return self.status
            if not wait_for_motion_slot(self, agent, bb):
                self.status = Status.RUNNING
                return self.status
            cur, odom = map_pose(agent), self._pose()
            if odom is None and cur is None:
                # odom·TF 가 한 번도 안 옴 = 로봇이 없는 흉내 서버 시험. 실제 로봇에서는 아래 실패로 간다
                say(agent, 'LeaveStation: odom·TF 없음 (흉내 서버 시험) → 빠진 것으로 침', 'warn')
                bb['line'], bb['parked'], bb['near'] = None, None, None
                self.status = Status.SUCCESS
                return self.status
            if cur is None or odom is None:
                say(agent, 'LeaveStation: 지금 자리를 몰라 빠지지 않음', 'warn')
                bb['last_fail'] = {'stage': 'leave', 'reason': '자리 모름', 'code': 'NO_POSE'}
                self.status = Status.FAILURE
                return self.status
            dx, dy = cur[0] - line['x'], cur[1] - line['y']
            s = dx * math.cos(line['h']) + dy * math.sin(line['h'])
            lat = -dx * math.sin(line['h']) + dy * math.cos(line['h'])
            D = CFG['dock']
            back = bool(D.get('leave_reverse'))
            # 12/11: 후진 빠지기 = UndockRobot 과 같은 동작 (주차 줄 따라 대기 자리까지). 앞 빠지기 = 가구 끝을 지나칠 때까지
            if back and D.get('leave_backup'):
                # 몸 앞 끝이 가구 뒤 끝 (주차 줄 -far) 을 지날 만큼 + 여유 (대기 자리까지는 아님)
                dist = s + float(line['far']) + float(D['body_half_l_m']) + float(D['exit_margin_m'])
            else:
                dist = (s + float(line.get('stage_m') or D['stage_m'])) if back else \
                    line['far'] - s + float(D['body_half_l_m']) + float(D['exit_margin_m'])
            if abs(lat) > float(D['exit_near_m']) or dist < 0.02:
                bb['line'] = None
                self.status = Status.SUCCESS
                return self.status
            if back and D.get('leave_backup'):
                cl = shared_action_client(agent.ros_bridge.node, BackUp, 'backup')
                if cl.server_is_ready():
                    g = BackUp.Goal()
                    g.target.x = float(dist)
                    g.speed = float(D['leave_back_v'])
                    g.time_allowance.sec = int(CFG['timeouts_s']['leave'])
                    self._bk = {'fb': 0.0, 'handle': None, 'res': None, 't0': time.monotonic(), 'dist': dist, 'line': line, 's': s}
                    fut = cl.send_goal_async(g, feedback_callback=lambda m: self._bk and self._bk.__setitem__('fb', float(m.feedback.distance_traveled)))
                    fut.add_done_callback(lambda f: self._bk and self._bk.__setitem__('handle', f.result()))
                    self._drv = {'backup': True, 'dist': dist, 'result': None, 's': 0.0, 't0': time.monotonic()}
                    bb['parked'], bb['near'] = None, None
                    set_phase('drive')
                    say(agent, f'뒤로 빠짐 (Nav2 BackUp, 뒤 충돌 검사): {line["station"]} 에서 {dist:.2f} m')
                    self.status = Status.RUNNING
                    return self.status
                say(agent, 'LeaveStation: Nav2 BackUp 서버 없음 → 앞으로 빠지기', 'warn')
                back = False
                dist = line['far'] - s + float(D['body_half_l_m']) + float(D['exit_margin_m'])
            self._drv = {'x0': odom[0], 'y0': odom[1], 'h0': odom[2], 'dist': dist, 'best': 0.0, 't_best': time.monotonic(),
                         't0': time.monotonic(), 'result': None, 's': 0.0, 'sign': -1.0 if back else 1.0}
            bb['parked'], bb['near'] = None, None
            self.io['leave_active'] = self
            set_phase('drive')     # MOTION 을 안 거치는 주행 (cmd_vel)
            say(agent, f'{"뒤로 곧게 빠짐 (대기 자리까지)" if back else "앞으로 곧게 빠짐"}: {line["station"]} 에서 {dist:.2f} m')
            self.status = Status.RUNNING
            return self.status
        d = self._drv
        if d.get('backup'):
            return self._backup_step(agent, bb, d)
        if d['result'] is None and time.monotonic() - d['t0'] > float(CFG['timeouts_s']['leave']):
            d['result'] = 'timeout'
            self.io['cmd'].publish(Twist())
        if d['result'] is None:
            self.status = Status.RUNNING
            return self.status
        self._drv = None
        if self.io.get('leave_active') is self:
            self.io['leave_active'] = None
        if d['result'] == 'ok':
            say(agent, f'빠짐 완료 ({d["dist"]:.2f} m)')
            bb['line'] = None
            self.status = Status.SUCCESS
            return self.status
        why = f'앞으로 빠지기 {"막힘" if d["result"] == "stall" else "시간 초과"} ({d["s"]:.2f}/{d["dist"]:.2f} m, 멈춘 채)'
        bb['last_error'] = f'LeaveStation: {why}'
        bb['last_fail'] = {'stage': 'leave', 'reason': why, 'code': 'LEAVE_BLOCKED'}
        say(agent, why, 'warn')
        self.status = Status.FAILURE
        return self.status

    def _backup_step(self, agent, bb, d):
        """Nav2 BackUp 결과 기다림. 다 가면 성공, 뒤가 막혀 (COLLISION_AHEAD) 일부만 가면 그 자리에서 성공 (뒤 벽 앞에서 멈춘 것),
        시작부터 못 가면 (가구 옆 '충돌' 로 봄) 앞으로 빠지기로 바꿈."""
        bk = self._bk
        h = bk.get('handle')
        if h is not None and not h.accepted:
            bk['res'] = ('rejected', None)
        elif h is not None and bk.get('rf') is None:
            bk['rf'] = h.get_result_async()
        if bk.get('rf') is not None and bk['rf'].done():
            r = bk['rf'].result()
            bk['res'] = (r.status, r.result)
        if bk['res'] is None:
            if time.monotonic() - bk['t0'] > float(CFG['timeouts_s']['leave']) + 5.0:
                if h is not None:
                    h.cancel_goal_async()
                bk['res'] = ('timeout', None)
            else:
                self.status = Status.RUNNING
                return self.status
        st, res = bk['res']
        code = int(getattr(res, 'error_code', 0) or 0) if res is not None else -1
        moved = float(bk.get('fb') or 0.0)
        self._drv, self._bk = None, None
        if st == GoalStatus.STATUS_SUCCEEDED:
            say(agent, f'빠짐 완료 (Nav2 BackUp {bk["dist"]:.2f} m)')
            bb['line'] = None
            self.status = Status.SUCCESS
            return self.status
        if moved >= 0.15:
            # 일부 가다가 멈춤 (뒤 막힘 등): 몸이 가구에서 어느 정도 빠졌으므로 그 자리에서 다음으로 (Nav2 가 돌아서 앞으로)
            say(agent, f'뒤로 빠지다 멈춤 ({moved:.2f}/{bk["dist"]:.2f} m, Nav2 오류 {code} {getattr(res, "error_msg", "") if res is not None else st}) '
                       f'→ 뒤가 막혀 여기서 멈춤, 다음 이동으로', 'warn')
            bb['line'] = None
            self.status = Status.SUCCESS
            return self.status
        # 시작부터 못 감 → 앞으로 빠지기 (앞은 라이다·충돌 감시가 봄)
        line = bk['line']
        odom = self._pose()
        D = CFG['dock']
        dist = line['far'] - bk['s'] + float(D['body_half_l_m']) + float(D['exit_margin_m'])
        say(agent, f'Nav2 BackUp 이 시작부터 못 감 ({moved:.2f} m, 오류 {code} {getattr(res, "error_msg", "") if res is not None else st}) '
                   f'→ 앞으로 곧게 빠짐 {dist:.2f} m', 'warn')
        if odom is None or dist < 0.02:
            bb['last_fail'] = {'stage': 'leave', 'reason': 'BackUp 못 감, 앞 빠지기 불가', 'code': 'LEAVE_BLOCKED'}
            self.status = Status.FAILURE
            return self.status
        self._drv = {'x0': odom[0], 'y0': odom[1], 'h0': odom[2], 'dist': dist, 'best': 0.0, 't_best': time.monotonic(),
                     't0': time.monotonic(), 'result': None, 's': 0.0, 'sign': 1.0}
        self.io['leave_active'] = self
        self.status = Status.RUNNING
        return self.status

    def halt(self):
        bk = getattr(self, '_bk', None)
        if bk and bk.get('handle') is not None:
            bk['handle'].cancel_goal_async()
        self._bk = None
        if self._drv is not None:
            self._drv['result'] = 'halt'
            self.io['cmd'].publish(Twist())
        self._drv = None
        if self.io.get('leave_active') is self:
            self.io['leave_active'] = None


class ClearCostmap(Node):
    """Nav2 costmap 비우기 (nav2_msgs/ClearEntireCostmap, global·local). 움직이지 않는다. 서비스가 없으면 건너뛴다. 항상 SUCCESS."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'
        self.clients = [shared_service_client(agent.ros_bridge.node, ClearEntireCostmap, n) for n in CFG['names']['clear']]
        self._futs, self._t0 = None, None

    async def run(self, agent, bb):
        now = time.monotonic()
        if self._futs is None:
            ready = [c for c in self.clients if c.service_is_ready()]
            if not ready:
                say(agent, 'costmap 비우기 서비스 없음 → 건너뜀', 'warn')
                self.status = Status.SUCCESS
                return self.status
            self._futs = [c.call_async(ClearEntireCostmap.Request()) for c in ready]
            self._t0 = now
        if all(f.done() for f in self._futs) or now - self._t0 > float(CFG['timeouts_s']['clear']):
            say(agent, f'costmap 비움 ({sum(f.done() for f in self._futs)}/{len(self._futs)})')
            self._futs = None
            self.status = Status.SUCCESS
            return self.status
        self.status = Status.RUNNING
        return self.status

    def halt(self):
        self._futs = None


class StationFailed(Node):
    """서기 Fallback 의 마지막: 모든 방법이 안 됐다고 실패 단계 station_<what> 을 남기고 FAILURE (움직이지 않음, 사람 요청 없음).
    작업 결과 처리(task_outcome)가 이 작업을 미루고 다른 작업을 먼저 한 뒤 한 번 더 하거나, 또 안 되면 포기로 기록하고 계속한다."""

    def __init__(self, name, agent, what='holder'):
        super().__init__(f'StationFailed[{what}]')
        self.type = 'Action'
        self.what = what

    async def run(self, agent, bb):
        reason = f'{"자리" if self.what == "seat" else "식기함"} 옆에 서기 실패 (모든 방법)'
        bb['last_error'] = f'{self.name}: {reason}'
        bb['last_fail'] = {'stage': f'station_{self.what}', 'reason': reason, 'code': 'ALL_METHODS_FAILED'}
        say(agent, f'{reason} → 이 작업은 미루거나 포기하고 다음 작업으로', 'warn')
        self.status = Status.FAILURE
        return self.status


class FurnitureKnown(Cond):
    """가구 지도에 식기함과 주문한 번호의 식탁이 있나 (/ts/localizer/furniture_list). 없으면 FindFurniture 가 LIMO 혼자 찾는다."""

    def check(self, agent, bb):
        if CFG.get('furniture_source') == 'places':     # 흉내 서버 시험: 가구 지도·가구 찾기 서버가 없다 → places.yaml 그대로
            return True
        refresh_places(agent)
        lst = FURN.get('list') or []
        t = bb.get('table')
        return any(f.get('kind') == 'holder' for f in lst) and any(
            f.get('kind') == 'table' and (t is None or int(f.get('number') or 0) == int(t)) for f in lst)


class FindFurniture(Node):
    """가구 찾기 (11/25 리드: 클로드·사람 없이 LIMO 혼자). /ts/find_furniture 를 불러 끝날 때까지 RUNNING.
    찾는 쪽이 제자리에서 보고 → 돌아보고 → 애매한 윤곽 옆으로 다가가 다시 본다 (바퀴는 Nav2). 찾으면 위치 추정 노드·지도 파일에 넣는다.
    서버가 없거나 못 찾으면 FAILURE (주문을 시작하지 않고 결과 보고로)."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'
        self.client = shared_service_client(agent.ros_bridge.node, Trigger, CFG['names']['find_furniture'])
        self._fut, self._t0, self._wait_list = None, None, None

    async def run(self, agent, bb):
        now = time.monotonic()
        if self._wait_list is not None:
            if FurnitureKnown.check(self, agent, bb) or now - self._wait_list > 5.0:
                self._wait_list = None
                self.status = Status.SUCCESS
            else:
                self.status = Status.RUNNING
            return self.status
        if self._fut is None:
            if blocked_reason(bb):
                self.status = Status.FAILURE
                return self.status
            if not wait_for_motion_slot(self, agent, bb):
                self.status = Status.RUNNING
                return self.status
            if self._t0 is None:
                self._t0 = now
            if not self.client.service_is_ready():
                if now - self._t0 > CFG['server_wait_s']:
                    say(agent, f'가구 찾기 서버 {CFG["names"]["find_furniture"]} 없음', 'error')
                    bb['last_fail'] = {'stage': 'find_furniture', 'reason': '서버 없음', 'code': 'NO_SERVER'}
                    self._t0 = None
                    self.status = Status.FAILURE
                    return self.status
                self.status = Status.RUNNING
                return self.status
            set_phase('drive')     # 가구 찾기 = Nav2 Spin·NavigateToPose (MOTION 을 안 거침)
            say(agent, '가구 지도에 식기함·식탁이 없어 LIMO 가 직접 찾습니다')
            self._fut, self._t0 = self.client.call_async(Trigger.Request()), now
            bb['parked'], bb['near'], bb['line'] = None, None, None
        if not self._fut.done():
            if now - self._t0 > float(CFG['timeouts_s']['find_furniture']):
                say(agent, '가구 찾기 시간 초과', 'error')
                self._fut, self._t0 = None, None
                self.status = Status.FAILURE
                return self.status
            self.status = Status.RUNNING
            return self.status
        r = self._fut.result()
        self._fut, self._t0 = None, None
        say(agent, f'가구 찾기: {r.message if r else "응답 없음"}', 'info' if r and r.success else 'warn')
        if r is not None and r.success:
            self._wait_list = now          # 위치 추정 노드가 새 가구 목록을 낼 때까지 (다음 tick 들에서 확인)
            self.status = Status.RUNNING
        else:
            bb['last_fail'] = {'stage': 'find_furniture', 'reason': r.message if r else '응답 없음', 'code': 'NOT_FOUND'}
            self.status = Status.FAILURE
        return self.status

    def halt(self):
        self._fut, self._t0, self._wait_list = None, None, None


# 12/16: CheckFurniture 들이 같이 쓰는 라이다 구독 하나. 확인 중인 노드 (owner) 가 없으면 받자마자 버린다 (위치 조회도 안 함)
_SCAN_SHARED = {'sub': None, 'owner': None}


def _shared_scan_sub(node, agent):
    if _SCAN_SHARED['sub'] is not None:
        return
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    def on_scan(m):
        o = _SCAN_SHARED['owner']
        if o is not None:
            o._latest = (map_pose(agent), m)
    _SCAN_SHARED['sub'] = node.create_subscription(LaserScan, CFG['names']['scan'], on_scan, qos_profile_sensor_data)


class CheckFurniture(Node):
    """대기 자리에서 가구 찾기 (12/12 리드: "식기 예상 지점으로 가서 식기함을 찾고 그곳에 도킹". 식탁도 같게).
    target = holder | table (식탁은 이 작업 자리의 번호). GoTo[*_stage] 로 대기 자리에 선 뒤, 도킹 (Dock) 앞에 둔다.
    제자리에서 라이다 looks 장을 판별해 (furniture_check.NearCheck = ts_demo/scripts 의 geom_detect·furniture_prior 그대로) 가구 목록의 예상 자리
    근처 (1.0 m, 20°) 에 그 가구가 정말 있는지 본다. 바퀴·팔은 안 움직인다 (돌지도 다가가지도 않음. 못 찾으면 FAILURE).
      찾음 → 찾은 자리가 예상보다 3 cm·2° 넘게 다르면 BT 의 가구 목록 사본만 찾은 자리로 바꿔 서는 자리·주차 자리를 다시 계산 → SUCCESS
             (위치 추정 노드·가구 지도 파일은 고치지 않는다: 로봇 자세 오차가 가구 자리에 실려 저장되는 12/11 15:47 사고를 피함.
              위치 추정 노드가 새 가구 목록을 내면 그 값으로 돌아간다)
      못 찾음 → FAILURE, bb['last_fail'] = {'stage': 'check_furniture', 'code': 'FURNITURE_ABSENT'} → 서기 Fallback 의 다음 가지
    움직이는 동안 (0.03 m/s·0.06 rad/s 넘게) 의 장은 세지 않는다. 라이다 구독은 이 노드가 도는 동안만."""

    def __init__(self, name, agent, target='holder'):
        super().__init__(f'CheckFurniture[{target}]')
        self.type = 'Action'
        self.target = target
        self.kind = 'holder' if target == 'holder' else 'table'
        self._node = agent.ros_bridge.node
        self._chk, self._item, self._t0, self._sub, self._latest, self._last = None, None, None, None, None, None

    def _stop(self):
        # 12/16: 구독을 지우지 않는다 (지우는 순간 spin 스레드가 그 구독을 쓰고 있으면 rclpy 가 'destruction was requested' 를 내고
        # BT 의 spin 스레드가 죽어 BT 가 아무 메시지도 못 받음 — 12/16 19:39·20:0x 두 번). 공유 구독의 주인만 놓는다
        if _SCAN_SHARED['owner'] is self:
            _SCAN_SHARED['owner'] = None
        self._chk, self._item, self._t0, self._sub, self._latest, self._last = None, None, None, None, None, None

    def _fail(self, bb, code, reason, level='warn', agent=None):
        if agent is not None:
            say(agent, f'{self.name}: {reason}', level)
        bb['last_fail'] = {'stage': 'check_furniture', 'reason': reason, 'code': code}
        self._stop()
        self.status = Status.FAILURE
        return self.status

    async def run(self, agent, bb):
        o = CFG.get('furniture_check') or {}
        if not o.get('enabled', True):
            self.status = Status.SUCCESS
            return self.status
        now = time.monotonic()
        io = robot_io(agent)
        if self._chk is None:
            refresh_places(agent)
            lst = io.get('furn_msg') or []
            num = furniture_check.table_number(bb) if self.kind == 'table' else None
            item = furniture_check.pick_item(lst, self.kind, num)
            ko = '식기함' if self.kind == 'holder' else f'{num}번 식탁' if num is not None else '식탁'
            if item is None:
                return self._fail(bb, 'NO_FURNITURE', f'{ko}이 가구 목록에 없음', agent=agent)
            try:
                mods = furniture_check.load_mods([o['scripts_dir']] if o.get('scripts_dir') else [])
                self._chk = furniture_check.NearCheck(item, o, mods)
            except Exception as e:  # noqa: BLE001
                return self._fail(bb, 'NO_DETECTOR', f'가구 판별 모듈을 못 불러옴: {e}', 'error', agent)
            self._item, self._t0, self._ko = item, now, ko
            self._face_t0 = now                       # 12/12 리드: 가구를 등지고 서 있으면 (라이다 앞 ±110°) 먼저 가구 쪽으로 돈다

            _shared_scan_sub(self._node, agent)     # 12/16: BT 전체에서 라이다 구독 하나 (처음 한 번 만들고 지우지 않음)
            self._latest = None
            _SCAN_SHARED['owner'] = self
            self._sub = True
            c = item['center']
            say(agent, f'{self.name}: {ko} 예상 자리 ({c[0]:.2f}, {c[1]:.2f}, {math.degrees(item["yaw"]):.0f}°) 근처를 라이다 '
                       f'{int(self._chk.o["looks"])} 장으로 확인 (창 {self._chk.o["radius_m"]:g} m·{self._chk.o["yaw_deg"]:g}°)')
        if getattr(self, '_face_t0', None) is not None:
            cur = map_pose(agent)
            c = self._item['center']
            if cur is not None:
                e = wrap(math.atan2(c[1] - cur[1], c[0] - cur[0]) - cur[2])
                lim = math.radians(float(o.get('face_deg', 60.0)))
                if getattr(self, '_facing', False) is False and abs(e) > lim:
                    self._facing = True
                    say(agent, f'{self.name}: {self._ko} 이 로봇 {math.degrees(e):+.0f}° 쪽 (라이다 앞 ±110° 밖일 수 있음) → 제자리에서 그쪽으로 돌고 확인', 'warn')
                if getattr(self, '_facing', False):
                    if abs(e) > math.radians(10.0) and now - self._face_t0 < 12.0:
                        t = Twist()
                        t.angular.z = math.copysign(max(0.25, min(0.6, 1.2 * abs(e))), e)
                        io['cmd'].publish(t)
                        self.status = Status.RUNNING
                        return self.status
                    io['cmd'].publish(Twist())
                    say(agent, f'{self.name}: {self._ko} 쪽으로 돎 (남은 {math.degrees(e):+.0f}°) → 확인 시작')
                    self._t0 = time.monotonic()
                    chk = self._chk
            self._face_t0, self._facing = None, False
        chk, lat = self._chk, self._latest
        if lat is not None and lat[1] is not self._last:
            self._last = lat[1]
            rp, m = lat
            od = io.get('odom')
            moving = od is not None and (abs(od.twist.twist.linear.x) > float(chk.o['still_v'])
                                         or abs(od.twist.twist.angular.z) > float(chk.o['still_w']))
            if rp is not None and not moving:
                chk.add(rp, m.angle_min, m.angle_increment, m.ranges, list(m.intensities))
        if chk.frames < int(chk.o['looks']) and now - self._t0 < float(chk.o['timeout_s']):
            self.status = Status.RUNNING
            return self.status
        ko, item, r = self._ko, self._item, chk.result()
        if chk.frames == 0:
            return self._fail(bb, 'NO_SCAN', f'{ko} 확인: 라이다 장·로봇 자세를 못 받음 ({float(chk.o["timeout_s"]):g} s)', 'error', agent)
        if r is None or not r['confirmed']:
            n = r['frames_agreed'] if r else 0
            return self._fail(bb, 'FURNITURE_ABSENT', f'{ko}이 예상 자리 근처에 없음 (맞은 장 {n}/{chk.frames}, 창 {chk.o["radius_m"]:g} m·{chk.o["yaw_deg"]:g}°)'
                                                      f' → 이 자리로 도킹하지 않음', agent=agent)
        info = {'moved_m': r['moved_m'], 'dyaw_deg': r['dyaw_deg'], 'frames': f'{r["frames_agreed"]}/{r["frames_looked"]}', 'how': r['how'],
                'applied': False}
        if chk.worth_applying(r):
            io['furn_msg'] = furniture_check.corrected_list(io.get('furn_msg') or [], item, r)
            refresh_places(agent)
            info['applied'] = True
            say(agent, f'{self.name}: {ko} 찾음 (맞은 장 {info["frames"]}): 예상보다 {r["moved_m"] * 100:.0f} cm·{r["dyaw_deg"]:.1f}° 어긋남 '
                       f'→ 찾은 자리 ({r["x"]:.2f}, {r["y"]:.2f}, {math.degrees(r["yaw"]):.0f}°) 로 서는 자리·주차 자리를 다시 계산')
        else:
            say(agent, f'{self.name}: {ko} 찾음 (맞은 장 {info["frames"]}): 예상과 같음 (어긋남 {r["moved_m"] * 100:.1f} cm·{r["dyaw_deg"]:.1f}°) → 그대로')
        bb.setdefault('furn_check', {})[self.target] = info
        self._stop()
        self.status = Status.SUCCESS
        return self.status

    def halt(self):
        self._stop()


class WaitFor(Node):
    """seconds 동안 기다린다 (RUNNING). 길이 막혔을 때 사람이 지나가길 기다리는 가지. seconds 가 없으면 block_wait_s."""

    def __init__(self, name, agent, seconds=None):
        super().__init__(name)
        self.type = 'Action'
        self.seconds = seconds
        self._t0 = None

    async def run(self, agent, bb):
        lim = float(self.seconds if self.seconds is not None else CFG['block_wait_s'])
        now = time.monotonic()
        f = bb.get('last_fail') or {}
        if self._t0 is None:
            if self.seconds is None and f.get('code') != 'BLOCKED':
                # 막힘이 아닌 실패 (제자리걸음·시간 초과·회전 거부): 짧게만 기다린다 (11/29 리드. 11/26 의 '바로 다시' 를 바꿈)
                self._lim = float(CFG['retry_wait_s'])
                say(agent, f'길 막힘이 아님 ({f.get("code") or "?"}) → {self._lim:g} s 기다렸다 다시')
            else:
                self._lim = lim
                say(agent, f'{lim:g} s 기다렸다 다시' if self.seconds is not None else f'길이 막혔을 수 있음 → {lim:g} s 기다렸다 다시')
            self._t0 = now
        lim = self._lim
        if now - self._t0 >= lim:
            self._t0 = None
            self.status = Status.SUCCESS
        else:
            self.status = Status.RUNNING
        return self.status

    def halt(self):
        self._t0 = None


class Relocalize(Node):
    """위치 다시 맞추기 + 가구(식기함·식탁 옆면) 다시 찾기 (/ts/relocalize, std_srvs/Trigger, 실행기 담당).
    제자리 회전 등 바퀴가 움직일 수 있어 동작 잠금을 쓴다. 서버가 없거나 실패하면 FAILURE → 서기 Fallback 의 다음 가지."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'
        self.client = shared_service_client(agent.ros_bridge.node, Trigger, CFG['names']['relocalize'])
        self._future, self._t0, self._token = None, None, None
        self._absent_t = None   # 서버나 그 뒤 서비스가 '없음' 으로 답한 때. absent_retry_s 동안은 부르지 않고 바로 건너뜀 (11/26 리드: 가만히 있는 시간 없게)

    def _reset(self):
        if self._token is not None:
            MOTION.release(self._token)
        self._future, self._t0, self._token = None, None, None

    async def run(self, agent, bb):
        MOTION.poll(agent, bb)
        now = time.monotonic()
        if self._future is None:
            if blocked_reason(bb):
                self.status = Status.FAILURE
                return self.status
            if self._absent_t is not None and now - self._absent_t < float(CFG.get('relocalize_absent_retry_s', 120.0)):
                self.status = Status.FAILURE       # 없는 기능: 기다리지 않고 다음 가지 (말도 한 번만 했음)
                return self.status
            if not self.client.service_is_ready() and self._t0 is None and self._absent_t is not None:
                self._absent_t = now
                self.status = Status.FAILURE
                return self.status
            if not wait_for_motion_slot(self, agent, bb):
                self.status = Status.RUNNING
                return self.status
            if self._t0 is None:
                self._t0 = now
            if not self.client.service_is_ready():
                if now - self._t0 > CFG['server_wait_s']:
                    say(agent, f'위치 다시 맞추기 서버 {CFG["names"]["relocalize"]} 없음 → 이 방법 건너뜀 (한동안 다시 안 부름)', 'warn')
                    self._absent_t = now
                    self._reset()
                    self.status = Status.FAILURE
                    return self.status
                self.status = Status.RUNNING
                return self.status
            say(agent, '위치 다시 맞추기 + 가구 다시 찾기')
            bb['parked'], bb['near'] = None, None
            self._token = MOTION.begin(self.name, 'relocalize', kind='service')
            self._future = self.client.call_async(Trigger.Request())
            MOTION.attach_future(self._token, self._future)
            self._t0 = now
        if self._future.done():
            res = self._future.result()
            ok = res is not None and res.success
            if not ok:
                msg = getattr(res, "message", "")
                if '없음' in msg:                   # 다리가 '가구 다시 배우기 서비스 없음' 이라 답함 → 한동안 바로 건너뜀
                    self._absent_t = now
                    say(agent, f'위치 다시 맞추기 없음 ({msg}) → 한동안 이 방법은 바로 건너뜀', 'warn')
                else:
                    say(agent, f'위치 다시 맞추기 실패 ({msg})', 'warn')
            self._reset()
            self.status = Status.SUCCESS if ok else Status.FAILURE
            return self.status
        if now - self._t0 > CFG['timeouts_s']['relocalize']:
            # 서비스는 취소할 수 없다: 표를 '멈추는 중'으로 남겨 다음 동작이 끝날 때까지 기다리게 한다
            MOTION.request_stop(self._token, '시간 초과')
            MOTION.release(self._token)
            self._future, self._t0, self._token = None, None, None
            say(agent, '위치 다시 맞추기 시간 초과', 'warn')
            self.status = Status.FAILURE
            return self.status
        self.status = Status.RUNNING
        return self.status

    def halt(self):
        if self._token is not None and self._future is not None and not self._future.done():
            MOTION.request_stop(self._token, '상위 단계가 멈춤')
        self._reset()


class Align(TimedAction):
    """Nav2 도착 뒤 마지막 맞추기. use_align=false 면 건너뛴다 (아직 서버가 없을 때)."""

    def __init__(self, name, agent, target='holder'):
        super().__init__(name, agent, AlignToStation, 'align')
        self.target = target
        self.name = f'Align[{target}]'
        self.stage = f'align_{target}'

    def skip_motion(self, agent, bb):
        return None if CFG['use_align'] else Status.SUCCESS

    def _build_goal(self, agent, bb):
        goal = AlignToStation.Goal()
        if self.target == 'seat':
            goal.station = bb['task']['seat']
        else:   # 식기함: 서는 자리 이름 (holder_s1~s4, 없으면 holder)
            goal.station = (bb.get('plan') or {}).get('spot') or spot_of(bb['task']['item'])
        return goal

    def judge(self, result, agent, bb):
        if not result.success:
            return self.fail(agent, bb, f'맞추기 실패 ({result.message})')
        say(agent, f'맞추기 완료: 거리 오차 {result.distance_error_m * 100:.1f} cm, 각도 오차 {result.angle_error_deg:.1f}°')
        return Status.SUCCESS


class ReachHere(Cond):
    """① 지금 선 옆면에서 팔이 찾은 물체에 닿나 (side_reach). 물체 위치나 옆면을 모르면 닿는다고 보고 집기에 맡긴다."""

    def check(self, agent, bb):
        if arm_mode() != 'normal':
            return True                            # 집기 건너뜀·팔 끔: 다른 옆면으로 옮기지 않는다 (실행기 pick.skip 과 같음)
        # 옆면에 서 있으면 BT 예측으로는 떠나지 않는다 (11/26 실물 4차: 예측 자리가 10~20 cm 어긋나 ① 가장자리 근처 접시를 두고 ② 로 갔다).
        # 늘 진짜 집기 (손목 노드 IK) 를 먼저 하고, 옆면은 집기가 need_move 로 실패했을 때만 팔이 본 자리로 바꾼다 (pick_side PickUnreachable).
        # 예측은 기록만 한다 (옆면마다 판 안쪽 깊이·앞뒤)
        spot, w = bb.get('parked'), object_world(bb)
        arm = '' if bb.get('arm_reach') is None else f', 팔 판단 {"닿음" if bb["arm_reach"] else "안 닿음"}'
        if w is not None and spot in (PLACES.get('holder_spots') or {}):
            per = []
            for n, e in side_spots():
                ok, depth, fwd = side_reach(n, w, bb['task']['item'] if bb.get('task') else 'cup')
                per.append(f'{n} 깊이 {depth * 100:.0f} cm 앞뒤 {fwd * 100:+.0f} cm {"닿음" if ok else "안 닿음"}')
            say(agent, f'팔 닿기 예측 (기록만, 지금 {spot}): 물체 map ({w[0]:.3f}, {w[1]:.3f}) | ' + ' | '.join(per) + arm
                + ' → 진짜 집기를 먼저 함')
        elif arm:
            say(agent, f'팔 닿기{arm} → 진짜 집기를 먼저 함')
        # 12/11 리드: "멀다고 판단되면 다른 도킹 자리로 가서 바로 잡아야". 손목 노드가 찾을 때 이미 팔 IK 로 '안 닿음' (reach=no) 을
        #   알려 주면 팔을 펴 보지 않고 바로 다른 옆면 (ChooseSide) 으로. 손목 노드 판단은 로봇 기준 상대 위치라 위치 추정 오차가 안 섞인다
        #   (11/26 에 끈 것은 지도 기준 BT 예측). 판단이 없으면 (None) 예전처럼 진짜 집기를 먼저 함
        if bb.get('arm_reach') is False and w is not None:
            say(agent, f'손목 노드: 지금 {spot} 에서 팔이 안 닿음 → 팔을 펴지 않고 닿는 옆면으로 바로 옮김')
            bb['last_fail'] = {'stage': 'pick', 'reason': '손목 노드 판단: 안 닿음', 'code': 'UNREACHABLE'}
            return False
        return True


class PickUnreachable(Cond):
    """방금 집기가 "지금 옆면에서 안 닿음" (need_move) 으로 실패했고 물체 자리 (map) 를 아는가 → 닿는 다른 옆면으로 옮겨 다시 (11/26 실물 2차:
    접시가 ① 에서 판 안쪽 깊이 있어 get 이 need_move, 물체 자리를 몰라 옆면을 못 골랐다)."""

    def check(self, agent, bb):
        f = bb.get('last_fail') or {}
        ok = f.get('code') == 'UNREACHABLE' and object_world(bb) is not None
        if f.get('code') == 'UNREACHABLE' and not ok:
            say(agent, '집기가 안 닿음으로 실패했지만 물체 자리를 몰라 옆면을 못 고름 → 다음 방법', 'warn')
        return ok


class ChooseSide(Node):
    """②③④ 물체에 닿는 다른 옆면을 골라 그쪽으로 서게 한다 (11/24 팀장: 간격을 다시 줄이지 않고 바로 옮김).
    후보 = 지금 옆면이 아니고, 설 수 있고 (places.yaml blocked 없음), 팔이 닿는 옆면. 그중 판 안쪽 깊이가 가장 얕은 것.
    고르면 bb['plan']['spot'] = 그 자리 → 다음 at_holder 가 그 옆면으로 간다. 후보가 없으면 FAILURE (집기 방법 Fallback 다음 가지)."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'

    async def run(self, agent, bb):
        cur, w = bb.get('parked'), object_world(bb)
        lf = bb.get('last_fail') or {}
        if w is None and cur and lf.get('stage') == 'find' and '못 찾' in str(lf.get('reason')):
            # 11/30 실물: 반대편 컵을 스캔이 못 알아봄 → 위치를 몰라도 반대편 옆면 (1↔2, 3↔4) 으로 가서 다시 찾는다
            sides = {n: int(e['side']) for n, e in side_spots() if not e.get('blocked')}
            here = {n: int(e['side']) for n, e in side_spots()}.get(cur)
            opp = {1: 2, 2: 1, 3: 4, 4: 3}.get(here)
            order = sorted((n for n in sides if n != cur), key=lambda n: (sides[n] != opp, sides[n]))
            if order:
                n = order[0]
                bb['plan'] = dict(bb.get('plan') or {}, spot=n, scenario=sides[n], candidate_index=0)
                note_replan(agent, bb, 'side', f'{ko_item(bb["task"]["item"])}: {side_label(cur)} 에서 못 찾음 → {side_label(n)} 로 옮겨 다시 찾음')
                self.status = Status.SUCCESS
                return self.status
        if w is None:
            bb['last_fail'] = {'stage': 'find', 'reason': '물체 위치 모름', 'code': 'NO_SIDE'}
            self.status = Status.FAILURE
            return self.status
        cands, far = [], []
        for n, e in side_spots():
            if n == cur:
                continue
            ok, depth, fwd = side_reach(n, w, bb['task']['item'] if bb.get('task') else 'cup')
            if not e.get('blocked'):
                far.append((depth, int(e['side']), n))
            if e.get('blocked'):
                if ok:
                    say(agent, f'{side_label(n)} 은 닿지만 설 수 없음 ({e["blocked"]})')
                continue
            if ok:
                cands.append((depth, int(e['side']), n))
        if not cands and far:
            # 11/30 리드 "다른 면으로 가야 되는데 실행이 안 됐다": 예측 (reach 값은 실물 미확인, 간격 오차도 있음) 으로는 포기하지 않고,
            #   설 수 있는 다른 옆면 중 가장 얕은 곳으로 가서 다시 찾고 진짜 집기로 확인한다 (pick_side 는 한 번만 옮김)
            d0, _, n0 = min(far)
            say(agent, f'닿는다고 예측되는 옆면 없음 → 그래도 {side_label(n0)} (판 안쪽 {d0 * 100:.0f} cm) 로 가서 다시 확인')
            cands = [min(far)]
        if not cands:
            why = f'물체 ({w[0]:.2f}, {w[1]:.2f}) 에 닿는 다른 옆면 없음'
            bb['last_error'] = f'ChooseSide: {why}'
            bb['last_fail'] = {'stage': 'find', 'reason': why, 'code': 'NO_SIDE'}
            say(agent, why, 'warn')
            self.status = Status.FAILURE
            return self.status
        depth, k, n = min(cands)
        bb['plan'] = dict(bb.get('plan') or {}, spot=n, scenario=k, candidate_index=0)   # 11/30 실물: 앞 면의 '후보 1번' 이 남아 새 면에서 가짜 후보를 고름
        note_replan(agent, bb, 'side', f'{ko_item(bb["task"]["item"])}: {side_label(cur)} 에서 안 닿음 → {side_label(n)} 로 바로 옮김 '
                                       f'(판 안쪽 {depth * 100:.0f} cm)')
        self.status = Status.SUCCESS
        return self.status


class ShiftAlong(Node):
    """집기가 안 닿음 (need_move) 이고 팔이 along_x_m (옆면을 따라 앞 + / 뒤 - 로 가면 닿는 거리) 을 알려 줬으면, 선 채로 odom 으로 곧게
    앞뒤로 옮긴다 (11/30 실물: 앞으로 3 cm 면 닿는데 다른 면으로 감). 값이 없거나 못 옮기면 FAILURE 이고 last_fail 은 그대로 둔다
    → 트리의 다음 가지 (다른 옆면) 가 이어받는다. 명령은 cmd_vel_nav (충돌 감시를 거침, 단 뒤는 라이다가 못 봄)."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'
        self.io = robot_io(agent)
        self._drv = None
        if 'leave_timer' not in self.io:                 # LeaveStation 과 같은 20 Hz 타이머 하나를 같이 쓴다
            self.io['leave_active'] = None
            self.io['leave_timer'] = agent.ros_bridge.node.create_timer(
                0.05, lambda: self.io['leave_active'] and self.io['leave_active']._tick())

    _pose = LeaveStation._pose

    def _end(self):
        self.io['cmd'].publish(Twist())
        if self.io.get('leave_active') is self:
            self.io['leave_active'] = None

    def _tick(self):
        d = self._drv
        if d is None or d.get('result') is not None:
            return
        p = self._pose()
        if p is None:
            return
        now = time.monotonic()
        s = d['sign'] * ((p[0] - d['x0']) * math.cos(d['h0']) + (p[1] - d['y0']) * math.sin(d['h0']))
        d['s'] = s
        if s >= d['dist']:
            d['result'] = 'ok'
        elif s > d['best'] + 0.01:
            d['best'], d['t_best'] = s, now
        elif now - d['t_best'] > float(CFG['dock']['exit_stall_s']):
            d['result'] = 'stall'
        if d['result'] is None and now - d['t0'] > 20.0:
            d['result'] = 'timeout'
        if d['result'] is not None:
            self.io['cmd'].publish(Twist())
            return
        cmd = Twist()
        cmd.linear.x = d['sign'] * float(CFG['dock']['shift_v'])
        cmd.angular.z = max(-0.2, min(0.2, 1.5 * wrap(d['h0'] - p[2])))
        self.io['cmd'].publish(cmd)

    async def run(self, agent, bb):
        if self._drv is None:
            D = CFG['dock']
            m = re.search(r'"along_x_m": (-?[0-9.]+)', str((bb.get('last_fail') or {}).get('reason')))
            along = float(m.group(1)) if m else None
            if along is None or abs(along) < 0.005 or abs(along) > float(D['shift_max_m']) or not bb.get('parked'):
                self.status = Status.FAILURE
                return self.status
            if blocked_reason(bb):
                self.status = Status.FAILURE
                return self.status
            if not wait_for_motion_slot(self, agent, bb):
                self.status = Status.RUNNING
                return self.status
            odom = self._pose()
            if odom is None:
                self.status = Status.FAILURE
                return self.status
            dist = min(abs(along) + float(D['shift_margin_m']), float(D['shift_max_m']))
            self._drv = {'x0': odom[0], 'y0': odom[1], 'h0': odom[2], 'sign': 1.0 if along > 0 else -1.0, 'dist': dist, 'best': 0.0, 's': 0.0,
                         't0': time.monotonic(), 't_best': time.monotonic(), 'result': None}
            bb['plan'] = dict(bb.get('plan') or {}, candidate_index=0)
            self.io['leave_active'] = self
            set_phase('drive')
            say(agent, f'팔: 옆면을 따라 {along * 100:+.0f} cm 면 닿음 → 같은 면에서 {"앞으로" if along > 0 else "뒤로"} {dist * 100:.0f} cm 옮김')
            self.status = Status.RUNNING
            return self.status
        d = self._drv
        if d['result'] is None:
            self.status = Status.RUNNING
            return self.status
        self._drv = None
        self._end()
        say(agent, f'옮김 {"완료" if d["result"] == "ok" else "못 함 (" + d["result"] + ")"} ({d["s"]:.2f}/{d["dist"]:.2f} m)',
            'info' if d['result'] == 'ok' else 'warn')
        self.status = Status.SUCCESS if d['result'] == 'ok' else Status.FAILURE
        return self.status

    def halt(self):
        if self._drv is not None:
            self._end()
        self._drv = None


class FindObject(TimedAction):
    def __init__(self, name, agent):
        super().__init__(name, agent, FindObject_, 'find')

    def skip_motion(self, agent, bb):
        if arm_mode() == 'off':
            bb['object_pose'] = None
            say(agent, f'팔 끔: {ko_item(bb["task"]["item"])} 찾기 (scan) 건너뜀')
            return Status.SUCCESS
        return None

    def fail(self, agent, bb, reason, code=None, **extra):
        if arm_mode() == 'skip':
            # 집기 건너뜀 모드: scan 결과는 기록만 하고 식탁으로 계속 간다 (실행기 pick.skip)
            bb['object_pose'] = None
            say(agent, f'{self.name}: {reason} → 집기 건너뜀 모드라 그대로 계속', 'warn')
            self.status = Status.SUCCESS
            return self.status
        return super().fail(agent, bb, reason, code, **extra)

    def on_send(self, agent, bb):
        bb['arm_folded'] = False                       # 팔 카메라를 움직인다

    def _build_goal(self, agent, bb):
        bb['object_pose'], bb['arm_reach'] = None, None
        goal = FindObject_.Goal()
        goal.object = bb['task']['item']
        goal.candidate_index = int((bb.get('plan') or {}).get('candidate_index', 0))
        return goal

    def judge(self, result, agent, bb):
        item = bb['task']['item']
        sup = bb.get('supply', {}).get(item)
        if sup is not None and result.candidates_total:
            sup['candidates_total'] = int(result.candidates_total)
        if not result.found:
            if result.item_absent and sup is not None:
                # 세계 모델: 식기함에 없다는 보고. empty_after 번이면 "비었음" → 사람에게 한 번 채워 달라고 하고 그 물건을 뒤로 미룬다
                sup['not_found_count'] += 1
                if rule_on('empty') and sup['not_found_count'] >= int(RP()['empty_after']) and sup['status'] != 'empty':
                    sup['status'] = 'empty'
                    if not sup['told']:
                        sup['told'] = True
                        name = ko_item(item)
                        note_replan(agent, bb, 'R-empty', f'{name} 없음 {sup["not_found_count"]}번 → 비었음으로 보고 {name} 작업을 모두 맨 뒤로')
            return self.fail(agent, bb, f'{item} 못 찾음 ({result.message}{", 식기함에 없음" if result.item_absent else ""})',
                             absent=bool(result.item_absent))
        if sup is not None:
            if sup['status'] == 'empty':
                note_replan(agent, bb, 'R-empty', f'{ko_item(item)} 다시 보임 → 채워졌다고 보고 보통대로 진행')
                bb['task'].pop('probe', None)
            sup['status'], sup['not_found_count'] = 'available', 0
        bb['object_pose'] = result.pose
        m = re.match(r'reach=(ok|no)\b', result.message or '')
        bb['arm_reach'] = (m.group(1) == 'ok') if m else None
        say(agent, f'찾음: {item} (후보 {(bb.get("plan") or {}).get("candidate_index", 0)}번/{result.candidates_total or "?"}개, '
                   f'확신도 {result.confidence:.2f})')
        return Status.SUCCESS


_TASK_SEQ = itertools.count(1)


def new_task_id(bb, key):
    """집기·놓기 요청 이름 (docs/design/pick-place-contract.md). 보낼 때마다 새 이름: 다시 시도도 새 요청이다.
    같은 이름은 '같은 요청을 다시 보냄' (응답 유실 뒤 재전송) 에만 쓴다 → 서버는 다시 움직이지 않고 처음 결과를 준다."""
    t = bb.get('task') or {}
    return f'{os.getpid()}-{next(_TASK_SEQ)}-{t.get("item", "?")}@{t.get("seat", "?")}-{key}'


def _result_note(result):
    """결과의 오류 코드·판정 근거를 한 줄로 (기록용). 예전 서버(필드 없음)면 빈 글."""
    code = getattr(result, 'error_code', None)
    if code is None:
        return ''
    by = [n for n, f in (('그리퍼', 'judged_by_gripper'), ('손목 카메라', 'judged_by_wrist_camera'), ('본체 카메라', 'judged_by_body_camera'))
          if getattr(result, f, False)]
    held = getattr(result, 'held_object_id', '')
    return f' [error_code {code}{", 들고 있음 " + held if held else ""}{", 판정 " + "·".join(by) if by else ""}' \
           f'{", 재요청 결과" if getattr(result, "duplicate", False) else ""}]'


class PickObject(TimedAction):
    def __init__(self, name, agent):
        super().__init__(name, agent, PickObject_, 'pick')

    def skip_motion(self, agent, bb):
        if arm_mode() == 'normal':
            return None
        bb['skip_hold'] = tkey(bb['task'])
        say(agent, f'집기 건너뜀 ({ARM_MODE_KO[arm_mode()]}): {ko_item(bb["task"]["item"])} — 쥔 셈 치고 식탁으로')
        return Status.SUCCESS

    def on_send(self, agent, bb):
        bb['arm_folded'] = False
        bb['picking'] = True

    def on_finish(self, bb):
        bb['picking'] = False

    def on_halt(self, bb):
        # 상위 단계가 멈춤 (배터리·비상 정지·사람 등): 서버는 멈춘 뒤 접기/carry 를 하지만 BT 는 결과를 못 본다 → 쥐었는지 모름
        bb['holding'] = None

    def _build_goal(self, agent, bb):
        goal = PickObject_.Goal()
        goal.object = bb['task']['item']
        if bb.get('object_pose') is not None:
            goal.pose = bb['object_pose']
        goal.task_id = bb['task_id'] = new_task_id(bb, 'pick')
        return goal

    def judge(self, result, agent, bb):
        bb['holding'] = bool(result.holding_object)
        bb['picked'] = bb.get('picked') or bool(result.holding_object)
        if not result.success and getattr(result, 'error_code', None) == PickObject_.Result.ERR_UNREACHABLE and not result.holding_object:
            # 팔이 지금 옆면에서 안 닿음 (need_move). 다리가 팔이 본 물체 자리를 target_map=(x, y) 로 주면 그 자리로 다른 옆면을 고른다
            m = re.match(r'target_map=\(([-\d.]+), ([-\d.]+)\)', result.message or '')
            mb = re.search(r'"target_base_xy": \[([-\d.]+), ([-\d.]+)\]', result.message or '')
            sp = bb.get('parked')
            if mb and sp in (PLACES.get('holder_spots') or {}):
                # 12/15 리드: 다리의 map 자리 (위치 추정으로 바꿈, 19:48 에 13 cm 틀림) 대신 식기함 기준으로 계산한다.
                #   주차 자리 (approach) 는 라이다로 찾은 식기함에서 계산했고 도킹이 라이다로 붙였으므로, 주차 자리 + 팔이 본 base_link (앞, 왼) = 식기함 기준 물체 자리
                a = spot_pose(sp)
                yaw = math.radians(float(a.get('yaw_deg', 0.0)))
                bx, by = float(mb.group(1)), float(mb.group(2))
                wx = float(a['x']) + math.cos(yaw) * bx - math.sin(yaw) * by
                wy = float(a['y']) + math.sin(yaw) * bx + math.cos(yaw) * by
                say(agent, f'물체 자리: 식기함 기준 ({wx:.3f}, {wy:.3f}) 로 씀 (주차 자리 {sp} + 팔이 본 앞 {bx:.3f}·왼 {by:.3f}; 다리 map 값 '
                           + (f'({m.group(1)}, {m.group(2)})' if m else '없음') + ' 은 안 씀)')
                m = re.match(r'(.*)', f'{wx:.3f}, {wy:.3f}')
                bb['object_pose'] = make_pose({'x': wx, 'y': wy}, 'map')
                memo_item(bb, (wx, wy), '안 닿음 때 팔이 본 자리 (식기함 기준)')
            elif m:
                bb['object_pose'] = make_pose({'x': float(m.group(1)), 'y': float(m.group(2))}, 'map')
                memo_item(bb, (float(m.group(1)), float(m.group(2))), '안 닿음 때 팔이 본 자리')
            return self.fail(agent, bb, f'집기 실패: 지금 옆면에서 팔이 안 닿음 ({result.message}){_result_note(result)}', 'UNREACHABLE',
                             target=bool(m))
        if not result.success:
            # 쥐었지만 이동 자세까지 못 감: 새로 집지 않는다. 팔 정리(carry)로 쥔 채 이동 자세를 만든 뒤 그대로 자리로 가서 놓는다
            return self.fail(agent, bb, f'집기 실패 ({result.message}, 쥐고 있음={result.holding_object}){_result_note(result)}')
        if not result.holding_object:
            return self.fail(agent, bb, '집기 성공이라는데 쥐고 있지 않다고 보고함')
        memo_item(bb, object_world(bb), '집은 자리')
        say(agent, f'집음: {bb["task"]["item"]} (이동 자세){_result_note(result)}')
        return Status.SUCCESS

    def state_unknown(self, agent, bb):
        # 결과를 못 받음 → 쥐었는지 모름. 팔 정리는 carry(그리퍼를 열지 않음)로 하고, 작업 결과 처리(NoteResult)가 판단한다
        bb['holding'] = None


class PlaceObject(TimedAction):
    def __init__(self, name, agent):
        super().__init__(name, agent, PlaceObject_, 'place')

    def skip_motion(self, agent, bb):
        if park_only() and bb.get('holding'):
            # 놓기 대신 주차만 (11/26 리드): 팔은 쥔 채 이동 자세 그대로, 그리퍼를 열지 않는다. 놓은 것으로 세고, 주문은 이 물건 하나로 끝낸다
            t = bb['task']
            bb.setdefault('parked_only', []).append({'item': t['item'], 'seat': t['seat']})
            for q in bb['queue']:
                bb['dropped'].append(dict(item=q['item'], seat=q['seat'], reason='park_only: 쥔 채라 다음 물건을 집지 않음'))
            bb['queue'] = []
            bb['park_only_end'] = True
            say(agent, f'놓기 대신 주차만 (PLACE_MODE=park_only): {ko_item(t["item"])} 를 쥔 채 {t["seat"]} 옆에 섬 → 놓은 것으로 셈. '
                       f'쥔 채로는 다음 물건을 못 집어 이 주문은 여기서 끝 (남은 작업 {len(bb["dropped"])}개 뺌)', 'warn')
            return Status.SUCCESS
        if arm_mode() == 'normal' or bb.get('holding'):
            return None
        t = bb['task']
        bb.pop('skip_hold', None)
        bb.setdefault('skipped', []).append({'item': t['item'], 'seat': t['seat'], 'mode': arm_mode()})
        say(agent, f'놓기 건너뜀 ({ARM_MODE_KO[arm_mode()]}): {ko_item(t["item"])} → {t["seat"]}')
        return Status.SUCCESS

    def on_send(self, agent, bb):
        bb['arm_folded'] = False
        bb['placing'] = True                           # 놓는 중에는 그리퍼가 열리므로 떨어뜨림 감지를 하지 않는다

    def on_finish(self, bb):
        bb['placing'] = False

    def on_halt(self, bb):
        bb['holding'] = None

    def _build_goal(self, agent, bb):
        t = bb['task']
        goal = PlaceObject_.Goal()
        goal.object = t['item']
        goal.seat = t['seat']
        goal.target = make_pose(seat_entry(t['seat'])['place'][t['item']])
        # 12/12 리드: 놓을 자리를 지도 좌표 대신 '도킹 끝에 라이다로 잰 실제 식탁 옆면' 기준으로 (지도·위치 추정 오차로 21~32 cm 로 흔들림)
        dg, L, cur = bb.get('dock_gap') or {}, (CFG.get('place_layout') or {}).get(t['item']), map_pose(agent)
        if L is not None and cur is not None and dg.get('station') == t['seat'] and isinstance(dg.get('gap'), (int, float)) \
                and 0.0 < float(dg['gap']) < 0.15:
            x, y, h = cur
            side = float(CFG['dock']['body_half_w_m']) + float(dg['gap']) + float(L['v'])
            u = float(L['u'])
            yaw = h + (math.pi / 2 if L.get('yaw') == 'inward' else 0.0)
            p = {'x': x + math.cos(h) * u - math.sin(h) * side, 'y': y + math.sin(h) * u + math.cos(h) * side, 'yaw_deg': math.degrees(wrap(yaw))}
            goal.target = make_pose(p)
            say(agent, f'놓을 자리: 라이다 옆 간격 {float(dg["gap"]) * 100:.1f} cm 기준 → 몸 옆 {side * 100:.1f} cm (식탁 가장자리에서 {float(L["v"]) * 100:.0f} cm 안쪽)')
        else:
            say(agent, f'놓을 자리: 라이다 옆 간격이 없어 지도 자리 그대로 ({dg.get("station")}·{dg.get("gap")})', 'warn')
        goal.task_id = bb['task_id'] = new_task_id(bb, 'place')
        return goal

    def judge(self, result, agent, bb):
        bb['holding'] = bool(result.holding_object)
        if not result.success:
            if result.holding_object:
                # 놓기 전에 실패해서 아직 쥐고 있다 (서버는 지지 위치가 확인되기 전에는 그리퍼를 열지 않는다).
                # 다시 할 때는 집기를 건너뛰고 (Holding) 이동 자세로 만든 뒤 자리에서 놓기만 다시 한다.
                return self.fail(agent, bb, f'놓기 실패, 아직 쥐고 있음 ({result.message}){_result_note(result)}')
            if getattr(result, 'error_code', None) == PlaceObject_.Result.ERR_NOT_HOLDING:
                # 시작할 때 쥐고 있지 않았다 = 오는 길에 떨어뜨림 (떨어뜨림 감지가 없거나 놓쳤을 때). 물건은 자리에 없으므로 다시 집으러 간다
                bb['drops'] = bb.get('drops', 0) + 1
                return self.fail(agent, bb, f'놓으려는데 쥐고 있지 않음 (오는 길에 떨어뜨림){_result_note(result)}', 'NOT_HOLDING')
            # 놓은 뒤 실패 (예: 놓았지만 위치·방향이 틀림): 빈손. 물건이 어디 있는지 모르므로 바로 다시 하지 않고,
            # 완료 확인(CheckSetting)이 빠졌다고 하면 다시 가져온다.
            bb['no_retry'] = True
            bb['drops'] = bb.get('drops', 0) + 1
            return self.fail(agent, bb, f'놓기 실패, 손은 비었음 ({result.message}){_result_note(result)}')
        if result.holding_object:
            return self.fail(agent, bb, '놓기 성공이라는데 아직 쥐고 있다고 보고함')
        bb['arm_folded'] = True                        # 놓기 서버는 팔을 이동 자세로 접고 끝낸다 (PlaceObject.action)
        return Status.SUCCESS

    def state_unknown(self, agent, bb):
        bb['holding'] = None



class SafeArm(Node):
    """실패 뒤 팔을 편 채 두지 않는다 (어깨 ID12 과부하). 빈손이면 /ts/fold_arm (접기), 쥐고 있거나 모르면 /ts/carry_arm
    (그리퍼를 연 채로 두지 않고 쥔 채 이동 자세). 둘 다 std_srvs/Trigger.
    - 앞 동작이 멈춘 것이 확인되기 전에는 부르지 않는다 (동작 잠금).
    - 서버 없음·실패 응답·시간 초과면 팔이 안전 자세인지 모른다 → bb['abort'] 와 잠금을 걸고 FAILURE (리뷰 지적 2).
      그 뒤로는 사람 확인 전까지 주행·다시 시도·다른 팔 동작을 하지 않는다.
    - 잠금이 이미 걸려 있으면 아무 명령도 보내지 않고 FAILURE."""

    def __init__(self, name, agent, when=None):
        super().__init__(name)
        self.type = 'Action'
        # when="unfolded": 빈손이고 팔이 접힌 것이 확인 안 됐을 때만 접는다 (그 밖에는 바로 SUCCESS).
        #   집기 방법을 바꿀 때마다 앞에 둔다: 팔을 편 채 다음 시도를 기다리지 않는다 (OMX 어깨 ID12 과부하)
        self.when = when
        node = agent.ros_bridge.node
        self.clients = {k: shared_service_client(node, Trigger, CFG['names'][k]) for k in ('fold', 'carry')}
        self._future = None
        self._t0 = None
        self._token = None
        self._key = 'fold'

    def _reset(self):
        if self._token is not None:
            MOTION.release(self._token)
        self._future, self._t0, self._token = None, None, None

    def _ok(self, bb):
        self._reset()
        bb['arm_state'] = 'ok'
        bb['arm_folded'] = self._key == 'fold'
        self.status = Status.SUCCESS
        return self.status

    def _arm_fail(self, agent, bb, reason):
        """팔 정리 실패 = 안전 잠금. 팔이 안전 자세인지 모르므로 주행·다시 시도·다른 팔 동작을 하지 않는다."""
        msg = f'팔 정리 실패({ko_stage(self._key)}: {reason})'
        bb['arm_state'] = 'unknown'
        bb['last_error'] = f'{self.name}: {msg}'
        safety_lock(agent, bb, 'arm', msg)
        say(agent, f'{msg} → 안전 잠금: 주행·다시 시도를 멈추고 제자리 정지', 'error')
        if self._token is not None and self._future is not None and not self._future.done():
            # 서비스는 취소할 수 없다. 표는 '멈추는 중'으로 남겨 다른 동작을 계속 막는다
            MOTION.request_stop(self._token, reason)
        self._reset()
        self.status = Status.FAILURE
        return self.status

    async def run(self, agent, bb):
        if arm_mode() == 'off':
            if bb.get('arm_state') != 'off':
                say(agent, '팔 끔: 팔 정리 (접기·carry) 를 부르지 않음')
            bb['arm_state'], bb['arm_folded'] = 'off', True
            self.status = Status.SUCCESS
            return self.status
        MOTION.poll(agent, bb)
        now = time.monotonic()
        if self._future is None and self.when == 'unfolded' and self._t0 is None:
            if bb.get('arm_folded') or bb.get('holding') is not False:
                self.status = Status.SUCCESS
                return self.status
        if self._future is None:
            why = blocked_reason(bb)
            if why:
                if self._t0 is None:
                    say(agent, f'팔 정리 안 함 — {why} (사람 확인 전에는 팔을 움직이지 않음)', 'warn')
                self._t0 = None
                self.status = Status.FAILURE
                return self.status
            if not wait_for_motion_slot(self, agent, bb):
                self.status = Status.RUNNING
                return self.status
            if self._t0 is None:
                self._t0 = now
                self._key = 'fold' if bb.get('holding') is False else 'carry'
            client = self.clients[self._key]
            if not client.service_is_ready():
                if now - self._t0 > CFG['server_wait_s']:
                    return self._arm_fail(agent, bb, f'서버 {CFG["names"][self._key]} 없음')
                self.status = Status.RUNNING
                return self.status
            say(agent, '팔 천천히 접기' if self._key == 'fold' else '쥔 채 이동 자세로')
            self._token = MOTION.begin(self.name, self._key, kind='service')
            self._future = client.call_async(Trigger.Request())
            MOTION.attach_future(self._token, self._future)
            self._t0 = now
        if self._future.done():
            res = self._future.result()
            if res is None or not res.success:
                return self._arm_fail(agent, bb, f'실패 응답 "{getattr(res, "message", "")}"')
            return self._ok(bb)
        if now - self._t0 > CFG['timeouts_s'][self._key]:
            return self._arm_fail(agent, bb, f'시간 초과 {CFG["timeouts_s"][self._key]:g} s')
        self.status = Status.RUNNING
        return self.status

    def halt(self):
        if self._token is not None and self._future is not None and not self._future.done():
            MOTION.request_stop(self._token, '상위 단계가 멈춤')
        self._reset()


class CheckAndRequeue(Node):
    """사후조건 "모든 자리 완료"를 확인하는 행동. 자리마다 CheckSetting 을 불러 빠진 물건을 queue 에 다시 넣는다 (recheck_rounds 번까지).
    다시 넣은 것이 있으면 FAILURE → 위의 RetryUntilSuccessful 이 작업 반복을 한 바퀴 더 돌린다.
    더 할 일이 없으면 (모두 있음, 서버 없음, 확인 횟수 다 씀, 중단, 시간 때문에 뺌) bb['all_done']=True 로 SUCCESS."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'
        self.client = shared_service_client(agent.ros_bridge.node, CheckSetting, CFG['names']['check'])
        self._reset_state()

    def _reset_state(self):
        self._i, self._future, self._t0, self._missing = 0, None, None, []

    async def run(self, agent, bb):
        if (arm_mode() != 'normal' or bb.get('park_only_end')) and not bb.get('all_done'):
            say(agent, f'완료 확인 건너뜀 ({ARM_MODE_KO[arm_mode()]}: 놓은 것이 없음)')
            bb['all_done'] = True
            self.status = Status.SUCCESS
            return self.status
        if bb.get('abort') or bb.get('round', 0) >= CFG['recheck_rounds'] or bb.get('budget_out'):
            # 중단, 이미 확인함, 또는 시간·배터리 때문에 작업을 뺐으면 (R-budget) 다시 가져오지 않는다
            bb['all_done'] = True
            self.status = Status.SUCCESS
            return self.status
        now = time.monotonic()
        seats = bb['seats']
        if self._t0 is None:
            self._t0 = now
        if not self.client.service_is_ready():
            if now - self._t0 > CFG['server_wait_s']:
                say(agent, '완료 확인 서버 없음 → 확인 건너뜀', 'warn')
                self._reset_state()
                bb['all_done'] = True
                self.status = Status.SUCCESS
                return self.status
            self.status = Status.RUNNING
            return self.status
        if self._future is None:
            req = CheckSetting.Request()
            req.seat = seats[self._i]
            req.expected = order_items(bb)
            self._future = self.client.call_async(req)
            self._t0 = now
        if not self._future.done():
            if now - self._t0 > CFG['timeouts_s']['check']:
                say(agent, f'완료 확인 시간 초과: {seats[self._i]}', 'warn')
                self._future = None
                self._i += 1
            self.status = Status.RUNNING
            if self._i < len(seats):
                return self.status
        else:
            res = self._future.result()
            self._future = None
            if res is not None and not res.complete:
                self._missing += [{'item': it, 'seat': seats[self._i]} for it in res.missing]
            self._i += 1
            self._t0 = now
            if self._i < len(seats):
                self.status = Status.RUNNING
                return self.status
        bb['round'] = bb.get('round', 0) + 1
        n_before = len(bb['queue'])
        if self._missing:
            say(agent, '완료 확인: 빠진 것 ' + ', '.join(f'{m["item"]}@{m["seat"]}' for m in self._missing))
            self.requeue(agent, bb, self._missing)
        else:
            say(agent, '완료 확인: 모든 자리 세트 있음')
        self._reset_state()
        if len(bb['queue']) > n_before:
            self.status = Status.FAILURE           # 다시 넣었다 → 한 바퀴 더 (RetryUntilSuccessful)
        else:
            bb['all_done'] = True
            self.status = Status.SUCCESS
        return self.status

    @staticmethod
    def requeue(agent, bb, missing):
        """R-requeue: 빠진 작업을 같은 리플랜 규칙으로 다시 넣는다. 시도 기록(history)은 이어서 쓰고, 시도는 recheck_attempts 번.
        식기함에 없어서 포기한 물건, 갈 수 없어 포기한 자리, 시간 때문에 뺀 작업은 다시 넣지 않는다. 순서는 뒤따르는 Replan 이 정한다."""
        if not rule_on('requeue'):
            bb['queue'] += missing          # 예전 방식: 그대로 뒤에 붙이고 max_attempts 번
            say(agent, '완료 확인: 빠진 것을 다시 가져옴')
            return
        add, skip = [], []
        for m in missing:
            if bb['supply'].get(m['item'], {}).get('gave_up') or bb['seat_state'].get(m['seat'], {}).get('gave_up') \
                    or any(d['item'] == m['item'] and d['seat'] == m['seat'] for d in bb.get('dropped', [])):
                skip.append(m)
            else:
                add.append(dict(m, max_attempts=int(RP()['recheck_attempts']), requeued=True))
        bb['queue'] += add
        if add or skip:
            note_replan(agent, bb, 'R-requeue', '완료 확인 뒤 다시 넣음: ' + (', '.join(tkey(m) for m in add) or '없음')
                        + (f' / 다시 안 넣음(포기한 물건·자리): {", ".join(tkey(m) for m in skip)}' if skip else '')
                        + f' (작업마다 {RP()["recheck_attempts"]}번, 안 쓴 방법부터)')

    def halt(self):
        self._reset_state()


class ReportDone(Node):
    """결과 보고. 사람에게 요청하지 않고 결과만 말한다 ("N개 중 K개를 놓았습니다"). 점수를 계산하고, 결과 한 줄을 파일에 남긴다.
    못 한 작업과 이유는 blackboard 의 failed·given_up·deferred·dropped 와 runs.jsonl 에 남는다.
    다음 주문을 기다리도록 SUCCESS."""

    def __init__(self, name, agent):
        super().__init__(name)
        self.type = 'Action'

    @staticmethod
    def score(bb):
        """자체 채점표: 집기·놓기 점수, 전부 성공 보너스, 사람 도움·놓다가 실패 감점."""
        w = CFG['score']
        key = lambda r: (r['item'], r['seat'])  # noqa: E731
        picked = {key(r) for r in bb.get('records', []) if r['picked']}
        skipped = {key(r) for r in bb.get('skipped', [])}
        placed = {key(r) for r in bb.get('done', [])} - skipped
        expected = len(order_items(bb)) * len(bb.get('seats', []))
        perfect = expected > 0 and len(placed) == expected and not bb.get('failed') and not bb.get('abort') and not skipped
        total = (w['pick'] * len(picked) + w['place'] * len(placed) + (w['all_bonus'] if perfect else 0)
                 + w['help'] * len(bb.get('helps', [])) + w['drop'] * bb.get('drops', 0))
        return {'total': total, 'picked': len(picked), 'placed': len(placed), 'expected': expected, 'perfect': perfect}

    async def run(self, agent, bb):
        # 멈추는 중인 동작이 있으면 멈춤 확인(또는 확인 실패 판정)까지 기다린 뒤 보고한다 (보고가 실제 상태와 같도록)
        MOTION.poll(agent, bb)
        if not LATCH['reason'] and MOTION.busy():
            self.status = Status.RUNNING
            return self.status
        dt = time.monotonic() - bb.get('t0', time.monotonic())
        MISSION['running'] = False
        if bb.get('go_home'):
            say(agent, f'MISSION_DONE 홈 복귀 "{bb.get("order")}": {dt:.0f} s' + (f', 중단: {bb["abort"]}' if bb.get('abort') else '')
                + (f' (안전 잠금: {LATCH["reason"]})' if LATCH['reason'] else ''))
            set_phase('idle')
            self.status = Status.SUCCESS
            return self.status
        # 사람에게 요청하지 않는다 (11/19 팀장 결정). 끝날 때 결과만 말한다. 안전 잠금이면 그 사실만 한 번 말한다.
        if LATCH['reason']:
            announce(agent, 'locked', reason=LATCH['reason'])
            say(agent, f'안전 잠금 중: 해제 신호({CFG["names"]["human_ok"]}) 전에는 새 주문을 받지 않습니다', 'warn')
        sc = self.score(bb)
        if sc['perfect'] and not bb.get('dropped') and not LATCH['reason']:
            announce(agent, 'done', table=bb.get('table'), people=bb.get('people'))
        else:
            announce(agent, 'result', table=bb.get('table'), total=sc['expected'], placed=sc['placed'])
        failed = '; '.join(f'{f["item"]}@{f["seat"]}({f.get("reason", "")})' for f in bb.get('failed', []))
        say(agent, f'MISSION_DONE 주문 "{bb.get("order")}": 성공 {len(bb.get("done", []))}개, 실패 {len(bb.get("failed", []))}개, '
                   f'{dt:.0f} s, 점수 {sc["total"]}, 도움 요청 {len(bb.get("helps", []))}회, 리플랜 {len(bb.get("replans", []))}회'
                   + (f', 뺀 작업 {len(bb["dropped"])}개' if bb.get('dropped') else '')
                   + (f', 집기·놓기 건너뜀 {len(bb["skipped"])}개 ({arm_mode()})' if bb.get('skipped') else '')
                   + (f', 놓기 대신 주차만 {len(bb["parked_only"])}개 (park_only, 쥔 채)' if bb.get('parked_only') else '')
                   + (f', 중단: {bb["abort"]}' if bb.get('abort') else '') + (f' | 실패: {failed}' if failed else ''))
        if bb.get('park_only_end') and bb.get('holding') is not False:
            t = (bb.get('parked_only') or [{}])[-1]
            HELD_LEFT['item'] = t.get('item') or '?'
            say(agent, f'park_only: {ko_item(HELD_LEFT["item"])} 를 쥔 채 끝남 → 사람이 받고 {CFG["names"]["human_ok"]} 를 보내기 전에는 '
                       f'새 주문을 받지 않음 (쥔 채로 다음 물건을 집지 않음)', 'warn')
        self.write_log(agent, bb, dt, sc)
        set_phase('idle')          # 끝 (성공·포기·중단 모두)
        self.status = Status.SUCCESS
        return self.status

    def write_log(self, agent, bb, dt, sc):
        """주문 하나의 결과를 runs.jsonl 에 한 줄로 남긴다 (연습 때마다 성공률·자리당 시간·도움 횟수를 모으기 위해)."""
        if not CFG.get('log_dir'):
            return
        row = {
            'time': datetime.now().isoformat(timespec='seconds'), 'order': bb.get('order'), 'items': order_items(bb),
            'seats': bb.get('seats', []), 'complete': sc['perfect'], 'done': len(bb.get('done', [])),
            'failed': bb.get('failed', []), 'abort': bb.get('abort'), 'total_s': round(dt, 1),
            's_per_seat': round(dt / max(1, len(bb.get('seats', []))), 1), 'helps': bb.get('helps', []),
            'drops': bb.get('drops', 0), 'stage_fail': bb.get('stage_fail', {}), 'score': sc, 'tasks': bb.get('records', []),
            'abort_kind': bb.get('abort_kind'), 'arm_state': bb.get('arm_state'), 'latch': LATCH['reason'],
            # 리플랜 (11/16): 결정 목록(시각 포함), 시간·배터리로 뺀 작업(실패와 따로), 세계 모델 요약
            'replan_enabled': replan_on(), 'order_mode': RP().get('order') if replan_on() else 'item_first',
            'replans': bb.get('replans', []), 'dropped': bb.get('dropped', []),
            # PPA (11/19): 미룬 작업·포기한 작업 (블랙보드에 남긴 그대로), 떨어뜨림, 시간 목표보다 늦었나
            'deferred': bb.get('deferred', []), 'given_up': bb.get('given_up', []), 'behind': bb.get('behind'),
            'supply': bb.get('supply', {}), 'seat_state': bb.get('seat_state', {}),
            'arm_mode': arm_mode(), 'skipped': bb.get('skipped', []), 'place_mode': CFG.get('place_mode'),
            'parked_only': bb.get('parked_only', []),
        }
        try:
            d = os.path.expanduser(CFG['log_dir'])
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, 'runs.jsonl'), 'a', encoding='utf-8') as f:
                f.write(json.dumps(row, ensure_ascii=False) + '\n')
        except OSError as e:
            say(agent, f'결과 기록 실패: {e}', 'warn')
