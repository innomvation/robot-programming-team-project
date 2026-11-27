#!/usr/bin/env python3
"""[LIMO 호스트에서 실행] 명령 하나로: 점검 → scan → 대상 고르기 → 물체 가까이 가기 (approach) → 멈춘 뒤 사진 → 접힘 확인.
사람이 "종이컵 가장 왼쪽 가까이 가 봐" 하면 이 명령 하나만 LIMO 에 보내고, 이후 LIMO 가 혼자 끝까지 한다 (11/23 정후 요청).
보내는 쪽은 그 뒤 읽기만 한다: 결과 파일 (--out-dir/result.json, 사진), 팔 상태.

usage (LIMO 호스트):
  python3 ~/ts_sim/scripts/approach_item.py --kind cup --rule leftmost        종이컵 중 사진에서 가장 왼쪽
  python3 ~/ts_sim/scripts/approach_item.py --kind plate                      접시 (하나면 그것)
  python3 ~/ts_sim/scripts/approach_item.py --id paper_cup#1                  id 를 직접 (scan 목록의 id, 새 scan 뒤 id 가 바뀔 수 있음)
  --kind  cup | plate | spoon | chopsticks      --rule  leftmost | rightmost | only   (기본 leftmost)
  --dry-select   scan 까지만 하고 어느 것을 고를지 적고 끝 (접근 안 함, 팔은 scan 때만 움직임)

하는 일 / 안 하는 일:
  - 점검에서 하나라도 어긋나면 팔을 움직이지 않고 끝난다 (경보, 접힌 자세 아님, 직전 접기 실패, 그리퍼가 쥠 범위).
  - 고른 물체가 안 닿으면 다른 물체로 바꾸지 않고 끝난다 (need_move 를 결과에 남김).
  - 접근 뒤 데몬이 스스로 접는 것을 기다리고, 안 접혔고 팔이 멈춰 있으면 접힌 자세로 보낸다 (팔을 뻗은 채 두지 않음 = 어깨 ID12 과부하 방지).
  - 경보가 나면 팔 멈춤 (arm_cli stop) 만 하고 끝난다. 모터 재부팅·드라이버 끄기는 사람이 한다.
  - 쥐지 않는다. 쥐기·놓기·ACT 는 부르지 않는다.
종료 코드: 0 성공, 2 점검 실패 (팔 안 움직임), 3 경보, 4 대상 못 고름·안 닿음, 5 접근 실패, 6 접힘 실패.
"""
import argparse
import base64
import json
import os
import shlex
import subprocess
import sys
import time

ROSENV = ('source /opt/ros/jazzy/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=${TS_ROS_DOMAIN_ID:-53} '
          'FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_LOCALHOST_ONLY')
FOLD_Q = [0.0, -0.7823, 0.9971, 0.9618, 0.0015]        # 접힌 기본 자세 (arm_safe_stop 의 접기와 같은 값)
KIND_OF = {'cup': 'paper_cup', 'plate': 'plate', 'spoon': 'spoon', 'chopsticks': 'chopsticks'}
STEPS = []


def log(msg):
    line = '%s %s' % (time.strftime('%H:%M:%S'), msg)
    STEPS.append(line)
    print(line, flush=True)


def run(cmd, timeout=60):
    p = subprocess.run(['bash', '-c', cmd], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True, timeout=timeout)
    return p.returncode, p.stdout


def dexec(container, cmd, timeout=60, env=''):
    return run('docker exec %s %s bash -c %s' % (env, container, shlex.quote(cmd)), timeout)


def arm_status():
    rc, out = run('docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py --json status', 20)
    for line in reversed(out.strip().splitlines()):
        if line.startswith('{'):
            try:
                return json.loads(line)
            except ValueError:
                pass
    return None


def arm_run(seq, timeout=60):
    rc, out = run('docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py run %s' % shlex.quote(seq), timeout)
    return ('OK' in out.splitlines()[0] if out.strip() else False), out.strip()


def vision(args, timeout=150):
    b64 = base64.b64encode(json.dumps(args).encode()).decode()
    rc, out = dexec('physical_ai_server', '%s; python3 /root/ts_vision/scripts/vision_cli.py --b64 %s' % (ROSENV, b64), timeout, env='-e VC_TIMEOUT=%d' % (timeout - 20))
    for line in reversed(out.strip().splitlines()):
        if line.startswith('{'):
            try:
                return json.loads(line)
            except ValueError:
                pass
    return {'ok': False, 'why': '응답 없음: %s' % out.strip()[-200:]}


def objects():
    rc, out = dexec('physical_ai_server', '%s; timeout 8 ros2 topic echo --once /ts/arm/objects --field data' % ROSENV, 40)
    s = out.strip().split('\n---')[0].strip().strip("'")
    try:
        d = json.loads(s)
    except ValueError:
        return None
    return d.get('objects', d) if isinstance(d, dict) else d


def fold_state(st):
    """(접힘 끝남?, 이유). last_result.fold 기준."""
    lr = (st or {}).get('last_result') or {}
    f = lr.get('fold')
    if isinstance(f, dict):
        return f.get('done') is True, f.get('why') or ''
    return None, ''


def near(q, ref, tol):
    return q is not None and max(abs(a - b) for a, b in zip(q, ref)) <= tol


def preflight(st):
    """점검. 어긋나면 이유를 돌려준다 (None 이면 통과)."""
    if st is None:
        return '팔 데몬 상태를 못 읽음 (데몬 꺼짐?)'
    al = st.get('alarm') or {}
    if al.get('state') == 'alarm':
        return '팔 경보: %s' % ' / '.join(al.get('reasons') or [])
    if st.get('busy') or st.get('locked'):
        return '팔이 바쁨/잠김: %s' % (st.get('lock_reasons') or '')
    if not near(st.get('q'), FOLD_Q, 0.25):
        return '팔이 접힌 자세가 아님 (q %s)' % [round(v, 2) for v in (st.get('q') or [])]
    done, why = fold_state(st)
    if done is False:
        return '직전 접기 실패 (%s) → 데몬 상태가 남았을 수 있어 시작 안 함 (데몬 재시작)' % why
    g = st.get('g')
    if g is None:
        return '그리퍼 값을 못 읽음'
    if 0.2 < g < 0.55:
        return '그리퍼 %.2f: 쥠 범위 (0.2~0.55) → 열린 상태(0.60)여야 함' % g
    return None


def pick_target(objs, kind, rule, want_id=None, max_age=60.0):
    """scan 직후 목록에서 대상을 고른다. (id, 이유) 또는 (None, 이유)."""
    if not objs:
        return None, '물체 목록이 비어 있음'
    seen = [o for o in objs if o.get('state') == 'seen' and float(o.get('age_s') or 0) <= max_age]
    if want_id:
        for o in seen:
            if o.get('id') == want_id:
                return o, 'id 지정'
        return None, '%s 가 목록에 없음 (있는 것: %s)' % (want_id, [o.get('id') for o in seen])
    cand = [o for o in seen if o.get('kind') == KIND_OF[kind]]
    if not cand:
        return None, '%s 가 안 보임 (있는 것: %s)' % (kind, [o.get('id') for o in seen])
    if rule == 'only':
        if len(cand) != 1:
            return None, '%s 가 %d 개라 only 규칙으로 못 고름: %s' % (kind, len(cand), [o.get('id') for o in cand])
        return cand[0], 'only'

    def cx(o):
        b = o.get('box_px')
        return (b[0] + b[2]) / 2.0 if b else None
    withbox = [o for o in cand if cx(o) is not None]
    if not withbox:
        return None, '사진 위 위치(box_px)가 없어 %s 규칙을 못 씀' % rule
    best = min(withbox, key=cx) if rule == 'leftmost' else max(withbox, key=cx)
    return best, '%s (사진 x 중심 %.0f, 후보 %s)' % (rule, cx(best), [(o['id'], round(cx(o))) for o in withbox])


def wait_idle_folded(timeout, who):
    """팔이 멈추고 접기가 끝날 때까지 기다린다. (st, 접힘끝남?, 이유)"""
    t0 = time.time()
    st = None
    while time.time() - t0 < timeout:
        time.sleep(1.0)
        st = arm_status()
        if st is None:
            continue
        if (st.get('alarm') or {}).get('state') == 'alarm':
            return st, False, '경보'
        if st.get('busy'):
            continue
        done, why = fold_state(st)
        if done is True or near(st.get('q'), FOLD_Q, 0.12):
            return st, True, ''
        if done is False:
            return st, False, why
    return st, False, '%s 뒤 %d s 안에 접히지 않음' % (who, timeout)


def force_fold(why):
    """접히지 않은 채 멈춰 있으면 접힌 자세로 보낸다 (팔을 뻗은 채 두지 않음)."""
    log('팔이 뻗은 채라 접힌 자세로 보냄 (%s)' % why)
    st = arm_status()
    if st and st.get('g') is not None and st['g'] < 0.58:
        arm_run('G 0.60 1.0', 30)
    ok, out = arm_run('A 6.0 %s' % json.dumps(FOLD_Q), 60)
    log('접기 결과: %s' % out.splitlines()[0] if out else '접기 결과 없음')
    return ok


def finish(result, code, out_dir):
    result['steps'] = STEPS
    result['t_end'] = time.strftime('%F %T')
    result['exit_code'] = code
    with open(os.path.join(out_dir, 'result.json'), 'w') as f:
        json.dump(result, f, ensure_ascii=False, indent=1)
    log('결과 파일: %s (종료 코드 %d)' % (os.path.join(out_dir, 'result.json'), code))
    sys.exit(code)


def tail(a, res, ap_r):
    # 4. 접근 결과 정리 (접근 전 점검과 계산은 노드 안에서; 안 닿으면 팔 안 움직임)
    m = ap_r.get('meta') or {}
    tip_t, tip_a = m.get('tip_start_xyz'), m.get('tip_arrived_xyz')
    err = [round((x - y) * 1000, 1) for x, y in zip(tip_a, tip_t)] if tip_t and tip_a else None
    res['approach'] = {'ok': ap_r.get('ok'), 'why': ap_r.get('why'), 't_s': ap_r.get('t_s'), 'hold_s': ap_r.get('hold_s'), 'settled': m.get('settled'),
                       'target_tip': tip_t, 'arrived_tip': tip_a, 'err_mm_xyz': err, 'r_from_joint1': m.get('r_from_joint1'),
                       'g_arrived': m.get('g_arrived'), 'warnings': ap_r.get('warnings'), 'need_move': ap_r.get('need_move'), 'photo': m.get('start_photo')}
    log('approach: ok=%s %s t_s=%s settled=%s err_mm=%s' % (ap_r.get('ok'), ap_r.get('why') or '', ap_r.get('t_s'), m.get('settled'), err))
    if m.get('start_photo'):
        rc, _ = run('docker cp physical_ai_server:/tmp/ts_vision/%s %s/' % (m['start_photo'], shlex.quote(a.out_dir)), 30)
        res['approach']['photo_file'] = os.path.join(a.out_dir, m['start_photo']) if rc == 0 else None

    # 5. 접힘 확인 (hold 뒤 데몬이 접는다). 안 접히면 접힌 자세로 보낸다.
    st, folded, fwhy = wait_idle_folded(25, 'approach')
    if fwhy == '경보':
        run('docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py stop', 20)
        res['why'] = '경보 → 팔 멈춤 (모터 재부팅은 사람이)'
        finish(res, 3, a.out_dir)
    if not folded:
        if st and not st.get('busy'):
            force_fold('approach 후 ' + fwhy)
            st, folded, fwhy = wait_idle_folded(15, '접기')
        res['approach']['auto_fold_failed'] = fwhy
    st = arm_status() or st
    res['final'] = {'q': (st or {}).get('q'), 'g': (st or {}).get('g'), 'alarm': ((st or {}).get('alarm') or {}).get('state'),
                    'temp_max_c': ((st or {}).get('alarm') or {}).get('temp_max_c'), 'folded': bool(folded)}
    log('최종: 접힘=%s q=%s g=%s 경보=%s' % (folded, res['final']['q'], res['final']['g'], res['final']['alarm']))
    if not folded:
        res['why'] = '접근은 했지만 접히지 못함: %s' % fwhy
        finish(res, 6, a.out_dir)
    res['ok'] = bool(ap_r.get('ok'))
    res['why'] = None if ap_r.get('ok') else ap_r.get('why')
    finish(res, 0 if ap_r.get('ok') else 5, a.out_dir)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--kind', choices=sorted(KIND_OF))
    ap.add_argument('--rule', choices=['leftmost', 'rightmost', 'only'], default='leftmost')
    ap.add_argument('--id', dest='want_id')
    ap.add_argument('--dry-select', action='store_true')
    ap.add_argument('--speed', type=float, default=1.0, help='scan 이동과 approach 이동 속도 배수 (기본 1.0 = 데몬 상한, 11/27 전 기본 0.6). 1.0 을 넘으면 데몬이 거부')
    ap.add_argument('--no-chain', action='store_true', help='예전 방식: scan 뒤 접고, 목록을 읽어 고른 뒤 접근 (scan 과 접근 사이에 접힘)')
    ap.add_argument('--out-dir', default=os.path.expanduser('~/approach_runs/%s' % time.strftime('%Y%m%d_%H%M%S')))
    a = ap.parse_args()
    if not a.kind and not a.want_id:
        ap.error('--kind 또는 --id 가 필요')
    os.makedirs(a.out_dir, exist_ok=True)
    res = {'t_start': time.strftime('%F %T'), 'request': {'kind': a.kind, 'rule': a.rule, 'id': a.want_id, 'dry_select': a.dry_select}, 'ok': False}

    # 1. 점검 (팔 안 움직임)
    st = arm_status()
    why = preflight(st)
    res['preflight'] = {'ok': why is None, 'why': why, 'q': (st or {}).get('q'), 'g': (st or {}).get('g')}
    if why:
        log('점검 실패 → 팔 안 움직임: %s' % why)
        res['why'] = why
        finish(res, 3 if '경보' in why else 2, a.out_dir)
    log('점검 통과 (경보 없음, 접힌 자세, 그리퍼 %.2f)' % st['g'])

    # 2'. 새 방식 (기본): scan 요청 하나에 접근을 붙인다. 사진·인식 직후 접지 않고 노드 안에서 대상을 골라 바로 접근한다 (11/23 정후).
    #     hold_s 8 s: 인식이 끝날 때까지 팔이 전체 보기에 선 채로 기다림. 접근이 안 이어지면 (못 고름·안 닿음) 그 뒤 데몬이 접는다.
    if not a.no_chain and not a.dry_select:
        apq = {'kind': a.kind, 'rule': a.rule, 'speed': a.speed}
        if a.want_id:
            apq = {'object_id': a.want_id, 'speed': a.speed}
        sc = vision([json.dumps({'cmd': 'scan', 'hold_s': 8, 'speed': a.speed, 'approach': apq})], 170)
        res['scan'] = {k: sc.get(k) for k in ('ok', 'why', 't_s', 'counts', 'seen', 'reach')}
        res['select'] = sc.get('select')
        log('scan+접근: scan ok=%s %s seen=%s 선택=%s' % (sc.get('ok'), sc.get('why') or '', sc.get('seen'), sc.get('select')))
        if not sc.get('ok'):
            res['why'] = 'scan 실패: %s' % sc.get('why')
            st, folded, fwhy = wait_idle_folded(20, 'scan')
            if not folded and fwhy != '경보' and st and not st.get('busy'):
                force_fold(fwhy)
            finish(res, 5, a.out_dir)
        ap_r = sc.get('approach') or {'ok': False, 'why': '접근 결과 없음'}
        if not ap_r.get('ok') and (not (sc.get('select') or {}).get('target') or '안 닿' in (ap_r.get('why') or '')):
            res['approach'] = {'ok': False, 'why': ap_r.get('why'), 'need_move': ap_r.get('need_move')}
            res['why'] = ap_r.get('why')
            st, folded, fwhy = wait_idle_folded(25, 'scan')
            if not folded and fwhy != '경보' and st and not st.get('busy'):
                force_fold(fwhy)
                wait_idle_folded(15, '접기')
            finish(res, 4, a.out_dir)
        tail(a, res, ap_r)

    # 2. scan (팔이 잠깐 뻗었다 접힘)
    sc = vision(['scan', 'speed=%s' % a.speed], 150)
    res['scan'] = {k: sc.get(k) for k in ('ok', 'why', 't_s', 'counts', 'seen', 'reach')}
    log('scan: ok=%s %s seen=%s' % (sc.get('ok'), sc.get('why') or '', sc.get('seen')))
    if not sc.get('ok'):
        res['why'] = 'scan 실패: %s' % sc.get('why')
        st, folded, fwhy = wait_idle_folded(20, 'scan')
        if not folded and fwhy != '경보' and st and not st.get('busy'):
            force_fold(fwhy)
        finish(res, 5, a.out_dir)
    st, folded, fwhy = wait_idle_folded(25, 'scan')
    if fwhy == '경보':
        run('docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py stop', 20)
        res['why'] = '경보 → 팔 멈춤 (모터 재부팅은 사람이)'
        finish(res, 3, a.out_dir)
    if not folded:
        if st and not st.get('busy'):
            force_fold('scan 후 ' + fwhy)
        else:
            res['why'] = 'scan 후 접힘 확인 못 함: %s' % fwhy
            finish(res, 6, a.out_dir)
        st, folded, fwhy = wait_idle_folded(15, '접기')
        if not folded:
            res['why'] = 'scan 후 접지 못함: %s' % fwhy
            finish(res, 6, a.out_dir)
    log('scan 뒤 접힘 확인')

    # 3. 대상 고르기
    objs = objects()
    target, how = pick_target(objs, a.kind, a.rule, a.want_id)
    res['select'] = {'target': target and target.get('id'), 'how': how, 'objects': objs}
    if target is None:
        log('대상 못 고름: %s' % how)
        res['why'] = how
        finish(res, 4, a.out_dir)
    tid = target['id']
    reach = target.get('reach') or {}
    log('대상: %s (%s) conf=%s reach=%s' % (tid, how, target.get('conf'), reach or '-'))
    if reach and reach.get('ok') is False:
        res['why'] = '%s 는 안 닿음 (다른 물체로 바꾸지 않음): along_x_m=%s' % (tid, reach.get('along_x_m'))
        log(res['why'])
        finish(res, 4, a.out_dir)
    if a.dry_select:
        res.update(ok=True, why='dry-select: 접근 안 함')
        finish(res, 0, a.out_dir)

    # 4. 접근 (접근 전 점검과 계산은 노드 안에서; 안 닿으면 팔 안 움직임)
    ap_r = vision(['approach', 'object_id=%s' % tid, 'speed=%s' % a.speed], 120)
    tail(a, res, ap_r)


if __name__ == '__main__':
    main()
