#!/usr/bin/env python3
"""손목 노드의 taught_pick (손으로 가르친 자세로 잡기·다시 잡기) 를 데스크탑에서 끝까지 돌려 본다: 가짜 팔 + 진짜 팔 데몬 + 노드 (카메라·YOLO 없이).
usage (ROS 2 Jazzy 를 source 한 셸, 이 폴더에서):
  python3 check_taught_pick.py           물건 있음 (가짜 그리퍼가 0.42 에서 막힘) → 1번에 잡고 held·grasped·clear, 끝 접은 자세
  python3 check_taught_pick.py ""        빈손 → 열고 물러나 retry 다음 자리로 다시, 2번 다 못 잡으면 스스로 접음
보는 것: 결과 JSON, 실행기용 순간(9-19), 데몬 로그의 busy 거부 수 (0 이어야: 이어 받기 대기열, 9-18). 실물·화면 안 씀. 도메인 85, 포트 47879.
"""
import os, sys, json, time, subprocess, threading, tempfile, shutil
HERE = os.path.dirname(os.path.abspath(__file__))
S = tempfile.mkdtemp(prefix='check_tp_')
os.makedirs(S + '/teach'); shutil.copy(os.path.join(HERE, '..', 'config', 'visual_teach', 'cup_2_taught.json'), S + '/teach/')
obj = sys.argv[1] if len(sys.argv) > 1 else '0.42'
env = dict(os.environ, ROS_DOMAIN_ID='85', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROBOT_MODE='real', RIO_ARM_TOPIC='/leader/joint_trajectory',
           RIO_GRIPPER='arm_joint', REAL_CONFIRMED='1', PYTHONUNBUFFERED='1', ARMD_LISTEN='tcp:127.0.0.1:47879', FAKE_OBJECT=obj,
           FAKE_INIT='0.0,-0.798,0.983,0.939,0.0,-0.1')
env.pop('ROS_LOCALHOST_ONLY', None)
os.environ.update(env); os.environ['WV_TEACH_DIR'] = S + '/teach'; os.environ['WV_OUT_DIR'] = S + '/out'
ps = [subprocess.Popen([sys.executable, 'fake_arm_controller.py'], cwd=HERE, env=env, stdout=open(S + '/fake.log', 'w'), stderr=subprocess.STDOUT),
      subprocess.Popen([sys.executable, 'arm_daemon.py'], cwd=HERE, env=env, stdout=open(S + '/daemon.log', 'w'), stderr=subprocess.STDOUT)]
try:
    sys.path.insert(0, HERE)
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    import wrist_vision_node as W
    rclpy.init()
    class V(W.Vision):
        def __init__(self):        # 카메라·YOLO 없이 노드 부분만
            Node.__init__(self, 'wv_test')
            from std_msgs.msg import String
            from sensor_msgs.msg import CompressedImage
            self.pub = self.create_publisher(String, '/ts/arm/vision', 10)
            self.traj_pub = self.create_publisher(String, '/ts/arm/traj', 10)
            self.photo_pub = self.create_publisher(CompressedImage, '/ts/arm/wrist_photo', 20)
            self.phase_pub = self.create_publisher(String, '/ts/arm/vision_events', 20)
            self.create_subscription(String, '/ts/arm/status', self.on_arm, 10)
            self.create_subscription(String, '/ts/arm/result', self.on_result, 10)
            self.create_subscription(String, '/ts/arm/events', self.on_arm_event, 50)
            self.arm = None; self.arm_t = 0.0; self.results = {}; self.watch = {}; self.queued = None; self.phases = {}; self.arm_events = {}
            self.frame = None; self.lock = threading.Lock(); self.qlock = threading.Lock(); self.busy = False; self.bad = 0
            self.last = {'id': 'tp1', 't': time.time()}; self.still_since = None; self.last_motion = 0.0
            self.model = None; self.state = {}
    v = V(); ex = MultiThreadedExecutor(); ex.add_node(v); threading.Thread(target=ex.spin, daemon=True).start()
    t0 = time.time()
    while (v.arm is None or not v.arm.get('q')) and time.time() - t0 < 20:
        time.sleep(0.2)
    print('팔 상태 받음', v.arm and v.arm.get('q'), flush=True)
    res = v.taught_pick({'id': 'tp1', 'preset': 'cup_2', 'tries': 2, 'speed': 1.0})
    print('결과', json.dumps(res, ensure_ascii=False))
    print('순간', v.phases.get('tp1'))
    t1 = time.time()
    while v.arm.get('busy') and time.time() - t1 < 40:
        time.sleep(0.5)
    print('끝 자세', v.arm.get('q'), 'busy', v.arm.get('busy'), '총 %.1f s' % (time.time() - t0))
    print('데몬 busy 거부 %d 번, 로그 %s' % (sum('busy' in ln for ln in open(S + '/daemon.log')), S))
finally:
    for p in ps:
        p.terminate()
    for p in ps:
        p.wait(5)
