#!/usr/bin/env python3
"""팔 명령 데몬(arm_daemon.py) 클라이언트. 표준 라이브러리만 쓴다 (rclpy 를 띄우지 않아 수십 ms 로 끝난다).

usage:
  arm_cli.py run "<묶음>" [--scale X] [--tol a,b,c,d,e]   묶음 실행 (문법 = arm_seq.py: A / G / C / M / W, '|' 로 이음)
  arm_cli.py traj '<JSON>'                                관절값 목록 따라가기 (예: '{"preset": "cup_1", "speed_scale": 0.3}', 문서 9-5)
  arm_cli.py status                                       데몬 상태 (상태 메시지 나이, 관절값, 잠금 ...)
  arm_cli.py stop                                         지금 위치 유지 궤적 → 멈춤
  arm_cli.py disable | enable                             run 받지 않기 / 다시 받기 (disable 은 stop 도 함)
옵션: --addr tcp:127.0.0.1:47800 (기본: 환경 변수 ARMD_LISTEN, 없으면 이 값) --json (응답 그대로) --timeout 초 (기본 300)
종료 코드: 0 성공, 2 거부(잠금·문법·한계·busy), 3 단계 실패(도착 못 함·쥠 확인 실패), 4 멈춤(stop), 1 데몬에 연결 못 함
run 도중 Ctrl+C: 연결이 끊기면 데몬이 멈춘다 (stop_on_disconnect), 그리고 stop 도 한 번 보낸다.
예: arm_cli.py run "A 2.0 [0,-0.6,0.3,0.3,0] | G 0.30 1.5 0.60 | C 0.35"
"""
import json
import os
import socket
import sys
import time

DEFAULT_ADDR = os.environ.get('ARMD_LISTEN', 'tcp:127.0.0.1:47800')


def connect(addr, timeout):
    kind, _, rest = addr.partition(':')
    if kind == 'unix':
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(timeout)
        s.connect(rest)
        return s
    host, _, port = rest.rpartition(':')
    s = socket.create_connection((host.strip('[]'), int(port)), timeout=timeout)
    s.settimeout(timeout)
    return s


def request(req, addr=DEFAULT_ADDR, timeout=300.0):
    s = connect(addr, timeout)
    try:
        s.sendall((json.dumps(req) + '\n').encode('utf-8'))
        buf = b''
        while not buf.endswith(b'\n'):
            chunk = s.recv(65536)
            if not chunk:
                break
            buf += chunk
    finally:
        s.close()
    return json.loads(buf.decode('utf-8'))


def fmt_run(r):
    lines = []
    if r.get('refused'):
        return 'REFUSED: %s' % r['refused']
    steps = r.get('steps', [])
    head = 'OK' if r.get('ok') else ('STOPPED' if r.get('code') == 4 else 'FAIL')
    lines.append('%s%s %d 단계, 전체 %.2f s (scale %.2f, 상태 %s)' % (
        '[DRY] ' if r.get('dry') else '', head, len(steps), r.get('total_s', 0), r.get('scale', 0), r.get('src')))
    for st in steps:
        op, t = st['op'], st.get('elapsed_s', 0)
        mark = 'ok' if st.get('ok') else 'XX'
        if op == 'A':
            err = st.get('err') or {}
            worst = max(err, key=err.get) if err else None
            lines.append('  %d A %s %.2f s (궤적 %.2f = %.2f×%.2f)%s%s' % (
                st['i'], mark, t, st.get('t_traj', 0), st.get('t_req', 0), r.get('scale', 0),
                '  최대오차 %s %.3f' % (worst, err[worst]) if worst else '',
                '  오차 ' + ' '.join('%.3f' % err[j] for j in sorted(err)) if err else ''))
        elif op == 'G':
            lines.append('  %d G %s %.2f s 목표 %.2f -> %s %s' % (
                st['i'], mark, t, st.get('target', 0), st.get('g'), st.get('reason', '')))
        elif op == 'C':
            lines.append('  %d C %s 그리퍼 %s >= %s' % (st['i'], mark, st.get('g'), st.get('min')))
        elif op == 'M':
            lines.append('  %d M %s @ %.2f s' % (st['i'], st.get('name'), st.get('at_s', 0)))
        else:
            lines.append('  %d %s %s %.2f s' % (st['i'], op, mark, t))
        if st.get('why'):
            lines.append('      이유: %s' % st['why'])
    lines.append('  끝 자세 q=%s g=%s' % (r.get('q'), r.get('g')))
    return '\n'.join(lines)


def main(argv):
    addr, as_json, timeout, scale, tol = DEFAULT_ADDR, False, 300.0, None, None
    args = []
    it = iter(argv)
    for a in it:
        if a == '--addr':
            addr = next(it)
        elif a == '--json':
            as_json = True
        elif a == '--timeout':
            timeout = float(next(it))
        elif a == '--scale':
            scale = float(next(it))
        elif a == '--tol':
            tol = [float(v) for v in next(it).replace(',', ' ').split()]
        else:
            args.append(a)
    if not args or args[0] not in ('run', 'traj', 'status', 'stop', 'disable', 'enable') or (args[0] in ('run', 'traj') and len(args) < 2):
        print(__doc__)
        return 2
    req = {'cmd': args[0]}
    if args[0] == 'traj':
        try:
            req = dict(json.loads(' '.join(args[1:])), cmd='traj')
        except ValueError as e:
            print('traj JSON 이 깨짐: %s' % e)
            return 2
    if args[0] == 'run':
        req['seq'] = ' '.join(args[1:])
        if scale is not None:
            req['scale'] = scale
        if tol is not None:
            req['tol'] = tol
    t0 = time.monotonic()
    try:
        r = request(req, addr, timeout)
    except KeyboardInterrupt:
        try:
            request({'cmd': 'stop'}, addr, 5.0)
            print('Ctrl+C: stop 보냄')
        except OSError as e:
            print('Ctrl+C: stop 못 보냄 (%s)' % e)
        return 4
    except (OSError, ValueError) as e:
        print('데몬에 연결 못 함 (%s): %s - 컨테이너에서 arm_daemon.py 가 떠 있나?' % (addr, e))
        return 1
    rtt = time.monotonic() - t0
    if as_json:
        print(json.dumps(r, ensure_ascii=False))
    elif args[0] == 'run':
        print(fmt_run(r))
    elif args[0] == 'traj':
        print(fmt_run(r))
        for j in r.get('judgements') or []:
            print('  판정 %s: holding_object=%s 그리퍼 %s (%s)' % (j['at'], j['holding_object'], j['grip_pos'], j['note']))
        if r.get('fold') is not None:
            print('  접기: %s' % r['fold'])
    elif args[0] == 'status':
        keys = ['alive', 'uptime_s', 'mode', 'dry', 'rmw', 'domain', 'arm_topic', 'arm_subscribers', 'gripper', 'scale',
                'tol', 'src', 'state_age_s', 'age_controller_state_s', 'age_joint_states_s', 'q', 'g',
                'zero_msgs_dropped', 'enabled', 'busy', 'locked', 'lock_reasons', 'alarm', 'ros_entry', 'ros_run_id',
                'last_result']
        print('\n'.join('%s: %s' % (k, r.get(k)) for k in keys))
    else:
        print(json.dumps(r, ensure_ascii=False))
    if not as_json:
        print('(왕복 %.0f ms)' % (rtt * 1000))
    return int(r.get('code', 2))


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
