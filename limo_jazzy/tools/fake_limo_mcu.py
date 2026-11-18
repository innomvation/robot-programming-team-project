#!/usr/bin/env python3
"""가짜 LIMO 하판(MCU) — limo_base 를 실물 없이 데스크탑에서 시험하려고 만든 직렬 흉내.

가상 직렬 포트(pty) 한 쌍을 만들고, 한쪽을 <link> 이름으로 걸어 둔다 (예: /tmp/ttyLIMO_FAKE).
limo_base 는 port_name 앞에 "/dev/" 를 붙이고 이름에 "tty" 가 있어야 열기 때문에
port_name 을 "../tmp/ttyLIMO_FAKE" 처럼 주면 /dev/../tmp/ttyLIMO_FAKE 로 열린다.

보내는 것 (agilexrobotics/limo_ros2 humble limo_protocol.h 형식: 0x55 0x0E idH idL d0..d7 count sum):
  0x221 움직임 상태 (선속도·각속도, 50 Hz)  -> limo_base 가 /odom 을 낸다
  0x211 시스템 상태 (모드 0 = 4륜 차동, 배터리 12.0 V, 10 Hz) -> /limo_status
  0x321/0x322/0x323 IMU 가속도·각속도·오일러 (100 Hz) -> /imu
받는 것: 0x111 움직임 명령 (/cmd_vel 이 바뀐 것) -> 다음 상태에 그대로 되돌려 준다 (명령 = 실제 속도인 이상적 바퀴).
         0x421 명령 모드 켜기 -> 로그만.

사용: python3 fake_limo_mcu.py /tmp/ttyLIMO_FAKE   (Ctrl+C 로 끝)
"""
import math
import os
import pty
import select
import struct
import sys
import time
import tty

HEADER, LENGTH = 0x55, 0x0E


def frame(fid, data8):
    data8 = bytes(data8)
    assert len(data8) == 8
    # limo_driver.cpp processRxData: 체크섬 = 데이터 8바이트 합 (count 바이트는 안 더함)
    return bytes([HEADER, LENGTH, fid >> 8, fid & 0xFF]) + data8 + bytes([0, sum(data8) & 0xFF])


def i16(v):
    return struct.pack('>h', max(-32768, min(32767, int(round(v)))))


def main():
    link = sys.argv[1] if len(sys.argv) > 1 else '/tmp/ttyLIMO_FAKE'
    master, slave = pty.openpty()
    tty.setraw(slave)
    if os.path.lexists(link):
        os.remove(link)
    os.symlink(os.ttyname(slave), link)
    print(f'fake LIMO MCU on {link} -> {os.ttyname(slave)}', flush=True)

    v = w = 0.0          # 마지막 명령 (m/s, rad/s)
    yaw = 0.0            # deg
    rx = bytearray()
    t0 = time.monotonic()
    n = 0
    n_cmd = 0
    try:
        while True:
            n += 1
            now = time.monotonic()
            # 100 Hz: IMU
            yaw = math.degrees(math.atan2(math.sin(math.radians(yaw) + w * 0.01), math.cos(math.radians(yaw) + w * 0.01)))
            out = frame(0x321, i16(0) + i16(0) + i16(9.81 * 100) + b'\0\0')
            out += frame(0x322, i16(0) + i16(0) + i16(math.degrees(w) * 100) + b'\0\0')
            out += frame(0x323, i16(yaw * 100) + i16(0) + i16(0) + b'\0\0')
            if n % 2 == 0:   # 50 Hz
                out += frame(0x221, i16(v * 1000) + i16(w * 1000) + i16(0) + i16(0))
            if n % 10 == 0:  # 10 Hz
                out += frame(0x211, bytes([0, 1]) + struct.pack('>H', 120) + b'\0\0' + bytes([0, 0]))
            os.write(master, out)
            # 받은 명령 읽기
            while select.select([master], [], [], 0)[0]:
                rx += os.read(master, 256)
            while len(rx) >= 14:
                i = rx.find(bytes([HEADER, LENGTH]))
                if i < 0:
                    rx.clear()
                    break
                if len(rx) - i < 14:
                    del rx[:i]
                    break
                f = rx[i:i + 14]
                del rx[:i + 14]
                fid = (f[2] << 8) | f[3]
                d = f[4:12]
                if f[13] != (sum(d) & 0xFF):
                    print('bad checksum from limo_base', flush=True)
                    continue
                if fid == 0x111:
                    v = struct.unpack('>h', d[0:2])[0] / 1000.0
                    w = struct.unpack('>h', d[2:4])[0] / 1000.0
                    n_cmd += 1
                    if n_cmd % 50 == 1:
                        print(f'cmd v={v:.3f} w={w:.3f} (#{n_cmd})', flush=True)
                elif fid == 0x421:
                    print('enableCommandedMode received', flush=True)
            time.sleep(max(0.0, t0 + n * 0.01 - time.monotonic()))
    except KeyboardInterrupt:
        pass
    finally:
        if os.path.islink(link):
            os.remove(link)


if __name__ == '__main__':
    main()
