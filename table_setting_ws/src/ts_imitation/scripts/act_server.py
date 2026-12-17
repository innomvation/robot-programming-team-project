#!/usr/bin/env python3
"""ACT 정책 서버 (데스크탑 GPU). LIMO 의 act_client.py 가 손목 영상(JPEG)과 팔로워 각도를 보내면
다음 행동 묶음(chunk, 기본 100 스텝 = 30 fps 로 3.3 s)을 돌려준다.

프로토콜 (TCP, 메시지마다 4바이트 길이 + 내용):
  클라이언트 -> 서버: JSON {"state": [6], "reset": bool} 다음 메시지로 JPEG 바이트
  서버 -> 클라이언트: JSON {"actions": [[6] x N], "ms": 추론 시간}
사용: ~/lerobot-venv/bin/python act_server.py ~/lerobot_runs/act_test/checkpoints/002000/pretrained_model [--port 5555]
"""
import argparse
import io
import json
import socket
import struct
import time

import numpy as np
import torch
from PIL import Image


def send_msg(s, b):
    s.sendall(struct.pack('>I', len(b)) + b)


def recv_exact(s, n):
    buf = b''
    while len(buf) < n:
        c = s.recv(n - len(buf))
        if not c:
            raise ConnectionError('closed')
        buf += c
    return buf


def recv_msg(s):
    return recv_exact(s, struct.unpack('>I', recv_exact(s, 4))[0])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('model')
    ap.add_argument('--port', type=int, default=5555)
    ap.add_argument('--task', default='pick up the paper cup')
    a = ap.parse_args()
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors
    pol = ACTPolicy.from_pretrained(a.model).to('cuda').eval()
    pre, post = make_pre_post_processors(pol.config, pretrained_path=a.model)
    img_key = [k for k in pol.config.input_features if 'image' in k][0]
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('0.0.0.0', a.port))
    srv.listen(1)
    print('ACT server on :%d (%s, chunk %d)' % (a.port, img_key, pol.config.chunk_size), flush=True)
    while True:
        c, addr = srv.accept()
        c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print('client', addr, flush=True)
        pol.reset()
        try:
            while True:
                hdr = json.loads(recv_msg(c))
                jpg = recv_msg(c)
                if hdr.get('reset'):
                    pol.reset()
                t = time.time()
                img = torch.from_numpy(np.array(Image.open(io.BytesIO(jpg)).convert('RGB'))).permute(2, 0, 1).float()[None] / 255.0
                batch = {'observation.state': torch.tensor([hdr['state']], dtype=torch.float32), img_key: img, 'task': [a.task]}
                with torch.no_grad():
                    act = post(pol.predict_action_chunk(pre(batch)))
                ms = (time.time() - t) * 1000
                send_msg(c, json.dumps({'actions': act.cpu().numpy()[0].round(5).tolist(), 'ms': ms}).encode())
        except (ConnectionError, OSError) as e:
            print('client gone:', e, flush=True)
            c.close()


if __name__ == '__main__':
    main()
