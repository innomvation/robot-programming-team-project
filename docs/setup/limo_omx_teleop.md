# LIMO 에서 OMX-AI 리더·팔로워 텔레오퍼레이션

2026-10-28 LIMO(젯슨)에 OMX-AI 리더·팔로워를 USB 로 둘 다 꽂고 텔레오퍼레이션까지 확인한 기록.
공식 절차는 노션 "OMX 사용법"(로보티즈 문서 기준)을 따르고, 여기에는 **우리 LIMO 에서 달랐던 점과 고친 값**만 적는다.

## 환경 (확인한 값)
| 항목 | 값 |
|---|---|
| LIMO | Jetson Orin Nano 8GB, JetPack 36.4.7, Ubuntu 22.04.5, ROS 2 Humble |
| OMX 실행 | Docker 이미지 `robotis/open-manipulator:5.1.4` (컨테이너 `open_manipulator`, ROS 2 Jazzy, RMW Zenoh, `ROS_DOMAIN_ID=30`) |
| 소스 | LIMO `~/open_manipulator` (ROBOTIS main, 2026-10-28) — 컨테이너가 이 폴더를 마운트해서 쓴다 |
| 팔로워 보드 | `/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_8E173F32503059384C2E3120FF0A1723-if00` (모터 ID 11~16, 12V) |
| 리더 보드 | `/dev/serial/by-id/usb-ROBOTIS_OpenRB-150_E2342846503059384C2E3120FF09263F-if00` (모터 ID 1~6, USB 전원) |

> ⚠️ 컨테이너는 `restart: always` 라서 LIMO 를 켜면 자동으로 같이 켜진다.

## 우리가 바꾼 설정 (LIMO `~/open_manipulator`, 원본은 `*.orig` 로 백업)
| 파일 | 바꾼 것 | 이유 |
|---|---|---|
| `open_manipulator_bringup/launch/omx_f_follower_ai.launch.py` | `port_name` → 팔로워 by-id 주소 | `/dev/ttyACM*` 번호는 꽂는 순서로 바뀜 |
| `open_manipulator_bringup/launch/omx_l_leader_ai.launch.py` | `port_name` → 리더 by-id 주소 | 기본값이 `/dev/ttyACM2` 라 리더를 못 찾음 |
| `open_manipulator_bringup/config/omx_l_leader_ai/hardware_controller_manager.yaml` | `offsets` 의 `gripper_joint_1`: `0.0 → -0.15` | 리더를 끝까지 쥐어도 팔로워 그리퍼에 틈이 남음 (아래) |

스크립트로 다시 적용: `table_setting_ws/src/ts_manipulation/scripts/omx_tools/setports.py`, `set_grip_offset.py` (LIMO 호스트에서 `python3` 로 실행).

## 실행 순서 (LIMO, 컨테이너 안)
```bash
# 0) Zenoh 라우터 (컨테이너를 켤 때마다 1번)
docker exec -d open_manipulator bash -c 'source /opt/ros/jazzy/setup.bash && ros2 run rmw_zenoh_cpp rmw_zenohd > /tmp/zenohd.log 2>&1'
# 1) 텔레오퍼레이션
docker exec -it open_manipulator bash
ros2 launch open_manipulator_bringup omx_ai.launch.py
```
- 켜면 팔로워가 초기 자세(1단계: 전부 0 = 위로 똑바로, 2단계: 접기)로 움직인 뒤 리더가 켜진다.
- **켜기 전에 리더와 팔로워를 같은 방향·비슷한 자세로** 맞춘다.

## 겪은 문제와 해결
| 증상 | 원인 | 해결 |
|---|---|---|
| `docker: permission denied` | wego 가 docker 그룹이 아님 | `sudo usermod -aG docker $USER` → 재로그인 |
| `Goal reached, success!` 에서 멈추고 리더 안 켜짐 | 관절 하나가 초기 자세(허용 0.15 rad)에 못 감 — 손목 joint5 가 113° 돌아가 있었음 | `/joint_states` 확인 → 손으로 돌려놓고 재실행 |
| 팔로워 일부 관절이 리더를 안 따라감 | 모터 Overload Error `0x20` → 그 모터 토크 꺼짐 | 실행 끄기 → `dxl_reboot.py` (원격) 또는 12V 뽑았다 꽂기 → 재실행 |
| Overload 원인 | 리더 몸통이 180° 반대 / 리더를 팔로워 한계보다 더 접음 → 팔로워가 한계 자세에서 팔 무게를 계속 버팀 | 켜기 전에 자세 맞추기, 리더를 중간 범위에서 사용, 쉴 때는 **텔레오퍼레이션 끄기** |
| 어깨·팔꿈치가 덜 따라감 | 팔로워 한계 (joint2 약 -1.87~+1.66, joint3 약 -1.57~+1.68 rad) | 정상. 리더를 끝까지 꺾지 않기 |
| 그리퍼가 끝까지 안 닫힘 | 팔로워 그리퍼 범위 0.00(닫힘)~1.91(벌림) rad 인데 텔레오퍼레이션 때 0.02~0.70 만 사용 | 리더 gripper offset `-0.15` (팔로워 목표 = -리더 + offset) → 끝까지 쥐면 -0.06~-0.09 로 완전히 닫힘, 놓으면 0.55 |

### 리더를 내려놓으면 왜 부하가 큰가
리더는 모터 힘이 없어서 손을 놓으면 뒤로 접힌 자세로 눕는다. 그 자세에서 팔로워는 어깨가 뒤로 약 107° 젖혀진 채(한계) 팔 무게를 버틴다 → 부하가 가장 큰 자세. **쉴 때는 꺼 두는 게 가장 안전.**

## 도구 (`table_setting_ws/src/ts_manipulation/scripts/omx_tools/`)
컨테이너에 복사해서 실행 (`docker cp <파일> open_manipulator:/tmp/`). 모터 직접 읽기는 **텔레오퍼레이션을 끈 상태**에서만 (포트를 한 프로그램만 쓸 수 있음). 컨테이너에 `pip install --break-system-packages pyserial` 필요.

| 파일 | 하는 일 | 팔 움직임 |
|---|---|---|
| `dxl_read.py` | 모든 모터 에러 코드·전압·온도·토크 | 없음 |
| `dxl_reboot.py` | 에러 있는 팔로워 모터만 재부팅 (Overload 해제) | 없음 (토크 꺼진 채로 재시작) |
| `dxl_grip.py` | 팔로워 그리퍼 현재 위치 (손으로 닫고/벌리고 범위 재기) | 없음 |
| `omx_watch.py` | 텔레오퍼레이션 중 리더·팔로워 관절 비교 40초, 새 Hardware Error 나오면 자동 정지 | — |
| `omx_stop.sh` | 텔레오퍼레이션 프로세스 정지 (`pkill -f` 가 자기 셸까지 죽이는 문제 피함) | 정지 |
| `setports.py`, `set_grip_offset.py` | 위 설정 다시 적용 (LIMO 호스트에서) | 없음 |

정상값 (10-28): 팔로워 ID11~13 11.7V, ID14~16 5.0V, 리더 4.5V, 에러 `0x00`. 큰 모터(ID11~13)가 40°C 를 넘으면 쉬게 한다.

## 다음 (제안)
- 물건 잡기는 **모방학습(ACT)** 으로: 리더로 시범 ~50회 녹화 → 데스크탑 RTX 5060 Ti 에서 학습(약 3시간) → 추론. 절차는 노션 "OMX 사용법" (Cyclo Intelligence 신형)
- 강화학습은 집기 접촉 시뮬·sim-to-real 이 어려워 이번 일정(중간 11/30, 기말 12/17)에는 비추천
- 리더 자세가 팔로워 범위를 넘으면 목표를 범위 안으로 자르는 기능 (과부하 방지) — 확인 필요
