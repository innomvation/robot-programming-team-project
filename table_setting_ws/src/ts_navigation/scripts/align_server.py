#!/usr/bin/env python3
"""AlignToStation 액션 서버 (/ts/align_to_station): BT 의 Align 노드가 부른다.

  python3 aruco_align.py serve [--dry-run]     # ts_interfaces 를 빌드한 워크스페이스를 source 한 뒤

- goal.station (holder_a / holder_b / tableN_seatM) = 자리 파일(stations.yaml)의 이름. 마커 ID 는 가르칠 때 저장한 값.
- result: success, distance_error_m (남은 거리 오차, 모르면 -1), angle_error_deg (모르면 -1), message.
  맞추기 실패(가르치지 않은 자리, 마커 놓침, 제한 초과, 시간 초과)도 goal 은 '성공'으로 끝내고 success=false 로 알린다
  (BT 의 TimedAction 은 상태가 SUCCEEDED 일 때만 결과를 읽어 메시지를 남긴다. 가짜 서버 mock_servers.py 와 같은 방식).
- 취소: 즉시 0 속도 -> 멈춤 확인(odom 이 있으면 속도 0, 없으면 0 속도 0.3 s) -> goal 을 '취소됨'으로 끝낸다
  (BT README "정지 보장": 실제로 멈춘 뒤에 끝 상태를 보낸다).
- 맞추는 중에 온 새 goal 은 거절한다 (BT 는 동작 잠금으로 한 번에 하나만 보낸다).
"""
import threading

from align_station import fmt_result, make_cmd_pub, plugins, run_align, stop_robot, _odom_sub


def cmd_serve(cfg, args, aa):
    import rclpy
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from ts_interfaces.action import AlignToStation

    rclpy.init()
    node = rclpy.create_node('%s_server' % getattr(aa, 'NODE_PREFIX', 'aruco_align'))
    send = make_cmd_pub(node, cfg, args.dry_run)
    odom = _odom_sub(node, cfg)
    feed = aa.StatusFeed(cfg, None)
    busy = threading.Lock()
    log = node.get_logger()

    def on_goal(req):
        if busy.locked():
            log.warn('맞추기 중이라 새 goal 거절: %s' % req.station)
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(gh):
        with busy:
            station = gh.request.station
            log.info('MOTION 시작 align %s' % station)

            def on_state(s):
                fb = AlignToStation.Feedback()
                fb.state = s
                gh.publish_feedback(fb)
            r = run_align(cfg, feed, station, send, lambda: gh.is_cancel_requested, on_state,
                          log=lambda s: log.info(s), **plugins(aa))
            res = AlignToStation.Result()
            res.success = bool(r.get('success'))
            de, ae = r['distance_error_m'], r['angle_error_deg']
            res.distance_error_m = float(de) if de == de else -1.0      # nan -> -1 (모름)
            res.angle_error_deg = float(ae) if ae == ae else -1.0
            res.message = str(r.get('message', ''))
            if r.get('canceled'):
                ok = stop_robot(send, odom)
                log.info('MOTION 정지 align %s (취소됨, 멈춤 확인 %s)' % (station, '됨' if ok else '실패: odom 속도가 0 이 안 됨'))
                gh.canceled()
                return res
            stop_robot(send, odom)
            log.info('MOTION 정지 align %s %s' % (station, fmt_result(r)))
            gh.succeed()   # 맞추기 실패도 결과(success=false, message)로 알린다 (BT judge 가 읽음)
            return res

    ActionServer(node, AlignToStation, cfg['action_name'], execute_callback=execute, goal_callback=on_goal,
                 cancel_callback=lambda gh: CancelResponse.ACCEPT, callback_group=ReentrantCallbackGroup())
    log.info('AlignToStation 서버 %s 준비 (cmd_vel %s%s, 자리 파일 %s)' % (
        cfg['action_name'], cfg['cmd_vel_topic'], ' dry-run' if args.dry_run else '', cfg['stations_path']))
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        stop_robot(send, None)
        feed.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
