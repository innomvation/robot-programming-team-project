# /status: 2 초마다 LIMO 컨테이너 프로세스 (읽기만)
import subprocess,threading,time,json
COMP=[ # (묶음, 이름, 컨테이너, 찾는 글자)
 ('센서','바퀴 (limo_base)','limo_jazzy','limo_base/lib/limo_base'),
 ('센서','라이다','limo_jazzy','ydlidar_ros2_driver_node'),
 ('센서','본체 카메라','limo_jazzy','camera_container'),
 ('센서','EKF (odom 합치기)','limo_jazzy','ekf_node'),
 ('센서','rosbridge 9091','limo_jazzy','rosbridge_9091'),
 ('주행','Nav2','ts_apps','component_container_isolated'),
 ('주행','위치 추정 (ts_localizer)','ts_apps','ts_localizer.py'),
 ('주행','Nav2 다리 (ts_nav_bridge)','ts_apps','ts_nav_bridge.py'),
 ('주행','도킹 감지기','ts_apps','ts_dock_detector.py'),
 ('주행','가구 찾기','ts_apps','ts_furniture_finder.py'),
 ('주행','SLAM (지도 만들기)','ts_apps','async_slam_toolbox_node'),
 ('BT','BT (main.py)','ts_apps','main.py --config'),
 ('BT','팔-BT 다리','ts_apps','ts_arm_bt_bridge.py'),
 ('BT','앱 rosbridge 9093','ts_apps','rosbridge_app'),
 ('BT','음성','ts_apps','ts_voice.say_node'),
 ('팔','팔 제어 (ros2_control)','open_manipulator','ros2_control_node'),
 ('팔','팔 데몬','open_manipulator','arm_daemon.py'),
 ('팔','손목 카메라 인식','physical_ai_server','wrist_vision_node.py'),
 ('팔','모방학습 실행기 (ACT)','physical_ai_server','ts_act_runner.py'),
 ('팔','팔 rosbridge 9092','physical_ai_server','rosbridge_websocket_9092'),
]
STATUS={'t':0,'items':[]}
def poll():
    cs=sorted({c for _,_,c,_ in COMP})
    cmd=';'.join(f'echo "##{c}"; docker exec {c} ps -eo pcpu,etimes,args --no-headers 2>/dev/null' for c in cs)
    while True:
        try:
            out=subprocess.run(['ssh','-o','ConnectTimeout=4',LIMO,cmd],capture_output=True,text=True,timeout=8).stdout
            ps={};cur=None
            for l in out.splitlines():
                if l.startswith('##'): cur=l[2:]; ps[cur]=[]; continue
                p=l.split(None,2)
                if cur and len(p)==3: ps[cur].append((float(p[0]),int(p[1]),p[2]))
            items=[]
            for g,n,c,pat in COMP:
                hit=[x for x in ps.get(c,[]) if pat in x[2] and 'pgrep' not in x[2]]
                cpu=max([x[0] for x in hit],default=0); up=max([x[1] for x in hit],default=0)
                items.append({'g':g,'n':n,'on':bool(hit),'cpu':cpu,'up':up})
            STATUS.update(t=time.time(),items=items,ok=True)
        except Exception as e: STATUS.update(ok=False,err=str(e))
        time.sleep(2)
threading.Thread(target=poll,daemon=True).start()
