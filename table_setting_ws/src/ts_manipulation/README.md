# ts_manipulation — 로봇팔

> **요약:** 지금 이 폴더에는 ROS 패키지 코드가 없고, 실물 OMX 팔(LIMO 위 리더·팔로워)을 점검·복구하는 보조 스크립트 `scripts/omx_tools/`만 있다.
> 집기·놓기 액션 서버(`/ts/pick_object`, `/ts/place_object`)는 아직 없다. 인터페이스는 [PR #45](https://github.com/innomvation/robot-programming-team-project/pull/45)에서 정하는 중이다.
> 담당: 김정후 (11/8 분담 "팔 + 눈"). `omx_tools`는 권혁신이 10/28·11/2에 만들었다.

## 무엇을 하는 패키지인가

계획은 팔로 식기를 집고 놓는 기능이다. 원래 뼈대에서는 MoveIt(로봇팔 경로 계획 도구)을 쓸 예정이었다. 반면 지금 설계에서 집기는 모방학습(ACT) 정책을 집기 액션 서버로 묶고, 팔 계산은 자체 IK(`ts_webots_sim/scripts/omx_ik.py`)를 쓴다. MoveIt은 필요하면 쓴다 (확인 필요) ([설계 개요](../../../docs/design/overview.md) "기술 스택").

## 들어 있는 것 (`scripts/omx_tools/`)

자세한 사용법과 배경은 [omx_tools/README.md](scripts/omx_tools/README.md)와 [docs/setup/limo_omx_teleop.md](../../../docs/setup/limo_omx_teleop.md)에 있다.

| 파일 | 설명 |
|---|---|
| `omx_soft_start.py` | 팔로워를 켜기 전 점검: 에러 난 모터 재부팅, 처진 관절을 천천히 한계 안으로, 몸통 방향 비교 |
| `dxl_read.py` | 모든 모터의 에러 코드·전압·온도·토크 읽기 |
| `dxl_reboot.py` | 에러 난 팔로워 모터만 재부팅 (과부하 해제) |
| `dxl_grip.py` | 팔로워 그리퍼 현재 위치 읽기 |
| `dxl_probe.py` | 모터 설정·상태 읽기(`info`), 손목 ID 14를 손으로 돌린 범위 기록(`watch`) |
| `dxl_wrist_home.py` | 팔로워 손목 ID 14 0점(Homing Offset) 읽기/쓰기 |
| `omx_watch.py` | 원격 조종 중 리더·팔로워 관절 비교, 새 에러가 나면 자동 정지 |
| `omx_stop.sh` | 원격 조종 프로세스 정지 |
| `setports.py`, `set_grip_offset.py` | LIMO의 포트 설정·리더 그리퍼 offset 다시 적용 (LIMO 호스트에서) |
| `follower_fixes_1102.patch` | 11/2 팔로워 과부하 수정 패치 |

## 실행 방법

[limo_omx_teleop.md](../../../docs/setup/limo_omx_teleop.md)에 적힌 그대로다. 모터를 직접 읽는 `dxl_*.py`는 **원격 조종을 끈 상태**에서 팔 컨테이너 안에서 실행한다. 예:

```bash
python3 dxl_probe.py info          # 모터 설정·에러·온도
python3 dxl_wrist_home.py 860      # 손목 0점 쓰기 (11-02 값)
```

## 상태와 관련 PR

- `omx_tools`: [#10](https://github.com/innomvation/robot-programming-team-project/pull/10), [#26](https://github.com/innomvation/robot-programming-team-project/pull/26) (합쳐짐)
- 집기·놓기 서버: 아직 없음. 인터페이스 [#45](https://github.com/innomvation/robot-programming-team-project/pull/45) (열림)
