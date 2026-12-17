# ts_rl — OMX-F 강화학습(PPO) 선택 실험 (MuJoCo → Webots)

본 시연은 모방학습이고, 이 패키지는 **선택 실험**이다. MuJoCo에서 PPO로 팔을 처음부터 학습하고, 학습한 Reach 정책을 Webots 통합 시뮬(`ts_webots_sim`)에서 그대로 돌려 오차를 비교한다. 결과: `docs/status/2026-11-06-rl-ppo-experiment.md`.

## 준비 (한 번)
`~/rl-tutorial` 가상환경(Python 3.12)에 설치. 시스템 파이썬은 건드리지 않는다.
```bash
~/rl-tutorial/bin/python -m pip install mujoco "stable-baselines3[extra]" tensorboard pyyaml
```

## 파일
| 파일 | 내용 |
|---|---|
| `ts_rl/model.py` | MuJoCo 모델(MJCF). 관절 위치·질량은 OMX-F URDF, 충돌 도형·모터 토크 한계는 Webots `OmxFArm.proto`, 관절 한계·팔 받침 높이는 `omx_ik.py` 그대로 |
| `ts_rl/reach_env.py` | Reach 환경(도구점을 목표점에) |
| `ts_rl/cup_env.py` | 종이컵 들기 환경(엎어 놓은 컵, 3 cm 이상 1초). `--pyramid 0.7` = 70% 에피소드를 데모 탑(아래 컵 2개 위의 컵) 맨 위 컵 집기로, `--smooth` = 행동 변화 벌점 |
| `ts_rl/residual_env.py` | 잔차 RL 종이컵 집기(Johannink et al. ICRA 2019): IK로 짠 집기 동작 + 강화학습의 작은 보정(관절 ±0.06 rad). 컵 위치는 카메라 추정처럼 오차(σ 1.5 cm)를 넣어 준다. 행동 0 = IK만 |
| `ts_rl/caps_ppo.py` | PPO + CAPS(정책 출력이 갑자기 바뀌지 않게 하는 손실 항, Mysore et al. ICRA 2021). `--caps-t`/`--caps-s`를 주면 사용 |
| `ts_rl/np_policy.py` | 학습한 정책을 numpy만으로 실행(결정적, Webots 쪽은 torch 없이 시스템 ROS 파이썬) |
| `scripts/train.py` | PPO 학습 (`--task reach|cup|residual`) |
| `scripts/eval_reach.py`, `eval_ckpts.py`, `eval_cup.py` | MuJoCo 평가(IK 기준과 같은 목표 100개) |
| `scripts/export_policy.py` | 정책 → `policy_np.npz` |
| `scripts/check_webots_reach.sh`, `webots_reach.py`, `webots_reach_report.py` | Webots에서 목표 10개 실행·비교 |
| `worlds/limo_omx_reach.wbt`, `controllers/reach_probe/` | Webots 월드(LIMO + 팔만) + 도구점 측정용 감독 컨트롤러 |
| `scripts/servo_test.py` | 같은 정책을 서보 모델만 바꿔(학습용 / 10배 강성 / 명령 그대로) MuJoCo에서 다시 돌림 — Webots 차이 원인 확인용 |
| `scripts/run_reach_real.sh`, `real_reach.py` | 실물 확인(계획). `robot_io.py` 경유, **먼저 `DRY_RUN=1`**, 실물은 팀장과 함께 |
| `scripts/make_cup_world.py`, `worlds/limo_omx_cup_demo.wbt`, `controllers/cup_probe/` | 종이컵 데모 월드 복사본(컵을 로봇 쪽으로 옮김) + 컵 상태를 내는 감독 컨트롤러 |
| `scripts/check_webots_cup.sh`, `webots_cup.py` | Webots 종이컵 시험(관측을 −90° 돌려 왼쪽 컵을 앞쪽처럼 보이게) |
| `scripts/replay_webots.py` | Webots 시험 기록(관절·컵 자세)을 MuJoCo로 다시 그려 영상으로(창 없음, 받침대·식탁·주행은 대략) |
| `scripts/gpu_bench.py` | 물리 속도 측정: CPU 1코어 vs GPU(MuJoCo Warp) 병렬 환경. 결과와 판단은 보고서 4-7절 |
| `scripts/cup_shape_bench.py` | 종이컵 충돌 모양(box / mesh / sdf)별 CPU·GPU 속도. 모양은 환경 변수 `TS_CUP_SHAPE`로 고르며 다른 스크립트에도 똑같이 쓴다(기본 box). 보고서 4-8절 |
| `ts_rl/gpu_cup_env.py`, `scripts/train_gpu.py` | 종이컵 학습을 GPU로(MuJoCo Warp 환경 수천 개 + PyTorch PPO, SB3 형식으로 저장). 보고서 4-9절 |
| `scripts/eval_gpu.py`, `scripts/check_gpu_env.py` | GPU에서 수천 회 평가 / CPU 환경과 GPU 환경이 같게 움직이는지 비교 |
| `scripts/wrist_cup_locate.py`, `scripts/wrist_cup_error_study.py` | 손목 카메라 한 장 + 종이컵 치수·받침대 높이로 맨 위 컵 위치 계산(Webots에서 진짜 위치와 비교) / 오차 원인별 영향. 보고서 4-11절 |
| `scripts/plots.py` | 보고서 그래프 |
| `scripts/watch.py` | (선택) 학습 중 최신 체크포인트를 MuJoCo 창으로 보기. 창이 뜨므로 평소에는 TensorBoard 사용 |

## 실행 (이 폴더에서)
```bash
PY=~/rl-tutorial/bin/python
$PY scripts/train.py --task reach --dr --steps 15000000 --envs 24 --out runs/reach_dr     # 약 40분 (CPU 12코어). --dr 없으면 Webots에서 실패 (보고서 3절)
$PY scripts/export_policy.py runs/reach_dr && $PY scripts/eval_reach.py runs/reach_dr
$PY scripts/eval_ckpts.py runs/reach_dr                                                 # 학습 곡선용
WEBOTS_GUI=0 ROS_DOMAIN_ID=113 bash scripts/check_webots_reach.sh runs/reach_dr 10       # Webots, 목표 10개 (끝에 ik 를 붙이면 IK 기준)
$PY scripts/webots_reach_report.py runs/reach_dr
source /opt/ros/jazzy/setup.bash && DRY_RUN=1 bash scripts/run_reach_real.sh runs/reach_dr 10   # 실물 명령 출력만
$PY scripts/train.py --task cup --cup-version 3 --steps 6000000 --envs 24 --ent 0.005 --out runs/cup_v3   # 약 30분
$PY scripts/eval_cup.py runs/cup_v3/ckpt/06000000 --n 100                                # --k 10 이면 서보 강성 10배
$PY scripts/train.py --task cup --cup-version 3 --dr --init runs/cup_v3/ckpt/06000000 --steps 6000000 --envs 32 --ckpt 1000000 --out runs/cup_v3_drft   # 서보 무작위화로 이어 학습, 약 18분
$PY scripts/export_policy.py runs/cup_v3_drft/ckpt/05000000
$PY scripts/train.py --task cup --cup-version 3 --dr --pyramid 0.7 --smooth 0.1 --init runs/cup_v3_drft/ckpt/05000000 --steps 12000000 --envs 16 --ckpt 2000000 --ent 0.002 --out runs/cup_pyr   # 탑 맨 위 컵 + 부드럽게(벌점). --smooth 대신 --caps-t 0.2 --caps-s 0.1 이면 CAPS
$PY scripts/eval_cup.py runs/cup_pyr/ckpt/12000000 --n 100 --pyramid 1                   # 아래 컵을 건드린 횟수·행동 변화량도 출력
$PY scripts/train.py --task cup --cup-version 3 --dr --kmax 30 --torsion-dr --grip-z 1.0 --pyramid 0.7 --caps-t 0.2 --caps-s 0.1 --init runs/cup_pyr_caps/ckpt/12000000 --steps 8000000 --envs 32 --ckpt 1000000 --ent 0.002 --out runs/cup_grip   # 무게중심 높이에서 잡기(보고서 4-6절), 약 1시간
$PY scripts/eval_cup.py ik --residual --n 100 --pyramid 1                            # 잔차 RL의 기준: IK 집기만(행동 0), 위치 오차 σ 1.5 cm
$PY scripts/train.py --task residual --pyramid 0.7 --dr --steps 6000000 --envs 16 --out runs/res_pyr   # 잔차 RL 학습 (eval은 --residual)
MODES="lower2 lower3 top" WEBOTS_GUI=0 ROS_DOMAIN_ID=113 bash scripts/check_webots_cup.sh runs/cup_v3_drft/ckpt/05000000   # Webots 종이컵 데모 월드
REPEAT=forever MODES=top WEBOTS_GUI=0 ROS_DOMAIN_ID=113 bash scripts/check_webots_cup.sh runs/cup_v3_drft/ckpt/05000000   # 끝없이 반복(시험마다 Webots 새로), 결과는 summary.txt. 멈출 때는 Ctrl+C
SPEED=2 DRIVE_V=0.2 DRIVE_ACC=0.3 OVERLAP=1 PLACE=1 HANDOFF=1 MODES="top top top" WEBOTS_GUI=0 ROS_DOMAIN_ID=113 bash scripts/check_webots_cup.sh runs/cup_grip/ckpt/08000000   # 탑 맨 위 컵 집어 식탁에 놓기, 13~15 s, 16/16 (보고서 4-6절, 먼저 export_policy.py)
$PY scripts/replay_webots.py out.mp4 "이름=runs/cup_grip/ckpt/08000000/webots_cup/trial1_top"   # Webots 기록을 MuJoCo로 다시 그린 영상(창 없음)
systemd-run --user --scope -p MemoryMax=12G $PY scripts/train_gpu.py --envs 4096 --steps 8000000 --init runs/cup_pyr_caps/ckpt/12000000 --out runs/cup_grip_gpu_desync   # GPU 학습 약 18분 (보고서 4-9절)
$PY scripts/eval_gpu.py runs/cup_grip_gpu_desync --n 2048 --k 10   # GPU 평가 2,048회 (--k 0 --torsion -1 = 학습 때 무작위 조건)
TS_CUP_SHAPE=mesh $PY scripts/train_gpu.py --cam --envs 4096 --steps 20000000 --init runs/cup_grip_gpu_mesh --out runs/cup_cam_mesh   # 카메라처럼 틀린 컵 위치로 학습 (보고서 4-10절)
CAM=0.01,0.003,0.06 SPEED=2 DRIVE_V=0.2 DRIVE_ACC=0.3 OVERLAP=1 PLACE=1 HANDOFF=1 MODES=top WEBOTS_GUI=0 bash scripts/check_webots_cup.sh runs/cup_cam_mesh2   # Webots에서도 같은 카메라 흉내
REC=1 SPEED=2 DRIVE_V=0.2 DRIVE_ACC=0.3 OVERLAP=1 PLACE=1 HANDOFF=1 MODES=top WEBOTS_GUI=0 ROS_DOMAIN_ID=113 bash scripts/check_webots_cup.sh runs/cup_grip/ckpt/08000000   # Webots 카메라 화면 녹화(창 없음) -> 시험 폴더의 webots.mp4
# 놓기 관련 환경 변수: SPEED(BT 팔 동작 배율) DRIVE_V/DRIVE_ACC(주행) OVERLAP(돌리며 주행) ARC_W(돌리기 joint1 최고 rad/s, 1.0)
#   GRIP_ASSIST(손가락이 컵에 막히면 더 조일 양, 0.45, 0=끔) HANDOFF_DZ/HANDOFF_N(넘겨받기: 0.015 m, 2 step) RELEASE(0.70)
#   PLACE_REF(놓을 자리 기준: rim=테두리 중심, centre)
# webots_cup.py 환경 변수: LOOP=1 이면 Webots 하나에서 집기 → 팔 원위치 → 0.5 m 되돌아가기 → 컵 원위치를 반복,
#   LEAD=0.05 는 정책 명령 하나를 몇 초 동안 따라가게 할지(0.1은 더 부드러웠지만 컵을 놓침, 11-06 2/5)
~/rl-tutorial/bin/tensorboard --logdir runs                                             # 학습 곡선 (브라우저 localhost:6006)
```
학습 결과물(`runs/`, 모델·로그)은 커밋하지 않는다(`.gitignore`).

## 정해 둔 것
- 좌표: LIMO 기준(`omx_ik.py`와 같음), 단위 m. 목표 범위: joint1 축에서 반경 0.12~0.30 m, 앞쪽 ±90°, 높이 −0.02~0.20 m, **IK 기준이 닿는 점만**.
- 제어 20 Hz, 행동 = 관절 위치 변화(한 번에 최대 0.05 rad), 실물 관절 한계로 자름. joint5는 0 고정(Reach에서 손목 회전은 도구점에 거의 영향 없음).
- Webots에서는 모든 명령이 `omx_ik.check_limits`를 지나야 보낸다(거부되면 그 목표 중단).
