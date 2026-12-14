#!/usr/bin/env python3
"""손으로 가르치기 기록 (11/18 컵 옆 잡기에서 씀). 팔 데몬 상태를 0.1 s 마다 읽어 한 줄에 {t, q, g} 를 쓴다.
어디서: 팔 데몬과 같은 곳 (open_manipulator 컨테이너 안, 데몬 소켓 127.0.0.1:47800 = ARMD_PORT).
usage: python3 teach_record.py <초=120> [저장 파일=/tmp/teach.jsonl]
순서 (docs/setup/arm_daemon.md 손으로 가르치기): 리드 옆에서 토크 끄기 → 이것 켜기 → 자세를 잡고 1 s 이상 멈추기를 되풀이 →
  arm_cli.py stop (목표를 지금 자세로 맞춤) → 토크 켜기 → teach_check.py 로 자세마다 한계·몸통 확인.
"""
import json, os, socket, sys, time
dur = float(sys.argv[1]) if len(sys.argv) > 1 else 120
path = sys.argv[2] if len(sys.argv) > 2 else '/tmp/teach.jsonl'
out = open(path, 'w'); t0 = time.time(); n = 0
while time.time() - t0 < dur:
    try:
        s = socket.create_connection(('127.0.0.1', int(os.environ.get('ARMD_PORT', '47800'))), timeout=1.0)
        s.sendall((json.dumps({'cmd': 'status'}) + '\n').encode()); buf = b''
        while not buf.endswith(b'\n'):
            c = s.recv(65536)
            if not c: break
            buf += c
        s.close(); st = json.loads(buf)
        out.write(json.dumps({'t': round(time.time() - t0, 2), 'q': st.get('q'), 'g': st.get('g')}) + '\n'); out.flush(); n += 1
    except Exception as e:
        out.write(json.dumps({'t': round(time.time() - t0, 2), 'err': repr(e)[:80]}) + '\n'); out.flush()
    time.sleep(0.1)
print('기록 %d 줄 → %s' % (n, path))
