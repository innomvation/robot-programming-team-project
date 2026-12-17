# 2026-11-23 Webots 실행기 시연 결과 (넘겨받는 사람용)

**결론**: 실물 크기에 맞춘 시뮬(검은 판, 엎은 종이컵 다리)에서 사람이 모든 에피소드에 끼어드는 조건으로 5 회를 돌렸고 4 회 성공했다.
사람과 닿은 적은 없다. 다만 f(비슷한 물체)·g(사이 장애물)는 새 시뮬에서 아직 한 번도 안 돌렸다. 토큰을 아끼라는 리드 지시로 16:30 에 멈췄다.

## 종류별 결과 (11/23 15:38~16:30, 씨앗 2311, 모든 에피소드에 사람)
| 종류 | 결과 | 실패 이유 | 사람 사건 (사이에 서기) | 사람과 닿음 | 사람-몸 최소 간격 | 잘못 등록 |
|---|---|---|---|---|---|---|
| a 기본 | 1 회 중 0 회 성공 | 수저를 든 채 식탁 출발점으로 '지도에서 길이 없음' -> 중단 (고침 42186cd 앞 코드) | 4 (1) | 0 | 0.23 m | 0 |
| b 먼 옆면 | 1 회 중 1 회 성공 | - | 10 (1) | 0 | 0.32 m | 0 |
| c 구역 밖 식기함 | 1 회 중 1 회 성공 | - | 10 (5) | 0 | 0.17 m | 0 |
| d 다른 곳 식탁 | 1 회 중 1 회 성공 | - | 10 (2) | 0 | 0.22 m | 0 |
| e 사람 많음 | 1 회 중 1 회 성공 | - | 12 (7) | 0 | 0.07 m | 0 |
| f 비슷한 물체 | 새 시뮬에서 안 돌림 | 11/22 19:42 실패 '스캔이 안 옴' = 터미널 세션이 닫히며 Webots 가 꺼진 것 (journal), 실행기 잘못 아님 | - | - | - | - |
| g 사이 장애물 | 새 시뮬에서 안 돌림 (11/22 옛 시뮬 5 회 중 3 회 성공) | - | - | - | - | - |

- 사람 닿음 = 감독이 잰 사람 다리-LIMO 몸 간격 0 이하. 11/22 g 에서 한 번 닿았다 (-0.06). 원인은 경유점 바로 너머에 선 사람 앞 9 cm 까지 가서 돈 것이고, 42186cd 로 고쳤다.
- 식탁 위 사진(자리 배치: 자리에서 보아 오른쪽부터 젓가락·숟가락 -> 접시 -> 물컵): `assets/2026-11-23-webots-table-top.png`. 사진 위쪽이 손님 자리 변이다.
- 시뮬과 실물 크기 비교: `2026-11-23-sim-real-sizes.md`

## 영상 (`~/Videos/ts_sim_clips/`, raw = 원본, edited = 3 배 빠름 + 자막(종류·몇 번째 시도·결과·사람 사건 수))
| 종류 | 원본 | 3 배 빠름 |
|---|---|---|
| a | `raw/a_try1_FAIL_ep001.mp4` (실패) | `edited/a_try1_FAIL_ep001_x3.mp4` |
| b | `raw/b_try1_OK_ep002.mp4` | `edited/b_try1_OK_ep002_x3.mp4` |
| c | `raw/c_try1_OK_ep003.mp4` | `edited/c_try1_OK_ep003_x3.mp4` |
| d | `raw/d_try1_OK_ep004.mp4` | `edited/d_try1_OK_ep004_x3.mp4` |
| e | `raw/e_try1_OK_ep005.mp4` | `edited/e_try1_OK_ep005_x3.mp4` |
| 사람 막기 | `raw/p_try2_OK_ep002_b.mp4` | `edited/p_try2_OK_ep002_b_x3.mp4` |
| a·g (옛 시뮬 11/22) | `old_1122/raw/a_ep003.mp4`, `old_1122/raw/g_ep002.mp4` | `old_1122/edited/*_x3.mp4` |
| f | 없음 | - |

## 돌리는 법
```bash
SIM_RECORD=1 bash table_setting_ws/src/ts_webots_sim/scripts/run_webots_demo.sh   # 화면 :1, ROS_DOMAIN_ID 77, 이 PC 안에서만
DEMO_TYPES=f,g,a SIM_RECORD=1 bash .../run_webots_demo.sh                          # 남은 종류만
bash table_setting_ws/src/ts_webots_sim/scripts/stop_webots_demo.sh                # 멈춤 (PID 파일 ~/webots_demo.pids)
grep -E 'RESULT|PEOPLE|CLIP' ~/webots_demo.log                                      # 결과
```
영상은 종류마다 첫 성공만 남는다 (아직 없으면 첫 실패도 FAIL 로). 이미 있는 종류는 다시 안 찍으니, 새로 찍으려면 `raw/<종류>_*` 를 옮기면 된다.
터미널을 닫으면 Webots 도 같이 꺼진다. 그러면 그 에피소드는 INVALID 로 남고 반복도 끝난다.

## 남은 문제
- f·g 를 새 시뮬에서 돌려 영상 찍기, a 성공 영상 찍기.
- a/b '돌 곳 없음' 중단: 4dd28e0 이후로는 다시 안 나왔다. 대신 주차 각도가 참값과 4° 넘게 틀린 채 성공으로 끝나는 일이 있었고, 19e9099 로 고쳤다 (Webots 에서 아직 확인 안 함). 식기함 옆 주차 10 회 연속 목표는 재지 못했다.
- 판 끝에 아주 가까운 물체(+0.17 m)는 옆면 따라 앞으로 옮기기가 '판 옆면이 안 보임' 으로 실패한다 (예전 move 규칙도 같음).
- 가짜 세상 holder4 `current_side_reach` 가 실패한다 (바꾸기 전 코드 200e17a 도 같은 실패).
- 오늘 실행기 커밋 중 실물 동작도 바뀌는 것: 961d782 (출발 전 팔 확인), ec7f673 (팔 busy 기다림), f8aaf23 (reach 없음 -> 옆면 따라 찾기), 42186cd (사람·자국 길 고르기), 19e9099 (주차 끝 확인).
- Webots 사용자 설정 `~/.config/Cyberbotics/Webots-R2025a.conf`: 백업 `…conf.bak_before_ts_webots_demo` 가 있다. 지금과 다른 것은 Webots 가 스스로 적는 최근 파일 목록뿐이다 (창 자리는 멈춤 스크립트가 되돌림).
