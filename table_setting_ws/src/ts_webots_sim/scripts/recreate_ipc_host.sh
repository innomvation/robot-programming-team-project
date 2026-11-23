#!/bin/bash
# physical_ai_server 를 --ipc host 로 다시 만든다 (LIMO 호스트에서 실행, 11/23 밤).
# 왜: ROS 2 Jazzy 표준 LOCALHOST 통신(공유 메모리 + 루프백)은 모든 ROS 컨테이너가 같은 /dev/shm(--ipc host)·같은 사용자(root)
#     여야 통한다. open_manipulator 는 이미 ipc host·root, physical_ai_server 만 ipc private 이라 손목 노드·rb9092 가 끊긴다.
# 어떻게: 안의 것(손목 노드 /root/ts_vision, /root/rb9092.sh, /tmp/wy_yolo 모델 등)을 잃지 않게
#   ① docker commit 으로 지금 상태를 이미지 태그로 백업 ② 같은 실행 설정(docker inspect 에서 읽음) + --ipc host 로 그 이미지에서 다시 만듦.
#   이미지의 Env·Entrypoint·WorkingDir·User 는 commit 에 그대로 들어간다. 바꾸는 것은 IpcMode 하나뿐.
# usage:
#   bash recreate_ipc_host.sh            보여 주기만 (만들 docker run 명령)
#   bash recreate_ipc_host.sh --apply    백업 + 다시 만들기 (팔이 움직이지 않을 때, 리드 입회)
# 되돌리기: docker rm -f physical_ai_server && 옛 설정으로 같은 백업 태그에서 다시 만들거나, ~/physical_ai_tools/docker 에서 compose up
set -euo pipefail
C=${C:-physical_ai_server}
APPLY=0; [ "${1:-}" = --apply ] && APPLY=1
TAG="ts_backup/${C}:$(date +%Y%m%d_%H%M%S)"
J=$(docker inspect "$C")
ARGS=$(python3 - "$J" <<'PY'
import json, shlex, sys
d = json.loads(sys.argv[1])[0]; h = d['HostConfig']
a = ['--name', d['Name'].lstrip('/'), '--network', h['NetworkMode'], '--ipc', 'host']
rp = h.get('RestartPolicy') or {}
if rp.get('Name'): a += ['--restart', rp['Name']]
if h.get('Privileged'): a.append('--privileged')
if h.get('Runtime') and h['Runtime'] != 'runc': a += ['--runtime', h['Runtime']]
for r in h.get('DeviceRequests') or []:
    if r.get('Driver') == 'nvidia' and r.get('Count') == -1: a += ['--gpus', 'all']
for c in h.get('CapAdd') or []: a += ['--cap-add', c.replace('CAP_', '')]
for s in h.get('SecurityOpt') or []: a += ['--security-opt', s]
for g in h.get('GroupAdd') or []: a += ['--group-add', g]
for b in h.get('Binds') or []: a += ['-v', b]
for dv in h.get('Devices') or []: a += ['--device', '%s:%s:%s' % (dv['PathOnHost'], dv['PathInContainer'], dv['CgroupPermissions'])]
for u in h.get('Ulimits') or []: a += ['--ulimit', '%s=%s:%s' % (u['Name'], u['Soft'], u['Hard'])]
if h.get('ShmSize'): a += ['--shm-size', str(h['ShmSize'])]
if h.get('Init'): a.append('--init')
print(' '.join(shlex.quote(x) for x in a))
PY
)
echo "지금: $(docker inspect -f '{{.Name}} ipc={{.HostConfig.IpcMode}} user=[{{.Config.User}}] image={{.Config.Image}}' "$C")"
echo "다시 만들 명령: docker run -d $ARGS $TAG"
[ $APPLY = 1 ] || { echo "(보여 주기만. 실제로 하려면 --apply)"; exit 0; }
if docker exec open_manipulator python3 /root/ts_sim/scripts/arm_cli.py status 2>/dev/null | grep -q "^busy: True"; then
  echo "팔이 움직이는 중 -> 그만둠"; exit 3; fi
echo "== 백업 이미지 $TAG (안의 파일 그대로)"; docker commit "$C" "$TAG" >/dev/null && echo "백업 됨"
echo "== 다시 만들기"; docker rm -f "$C" >/dev/null
eval docker run -d $ARGS "$TAG" >/dev/null && sleep 3
echo "결과: $(docker inspect -f '{{.Name}} ipc={{.HostConfig.IpcMode}} status={{.State.Status}}' "$C")"
echo "다음: bash ~/ts_sim/scripts/limo_boot.sh arm  (rb9092·손목 노드를 다시 켬)"
