# 시연판과 실험판 나누기 (2026-12-04)

## 결론
- 지금까지 LIMO에는 **코드가 한 벌**뿐이었다. 그래서 실험하려고 파일을 바꾸거나 노드를 다시 켜면, 시연 중인 프로그램도 바로 바뀌었다.
- 그래서 잘 되는 상태를 **시연판**으로 얼려 두고(스냅샷), 시연 때는 시연판과 같은지 확인한 뒤 **고정된 설정으로 한 번에** 켠다.
- 실험은 지금처럼 원래 폴더(`~/ts_demo` 등)에서 한다. 그 대신 **시연판 폴더(`~/ts_release/demo_*`)는 아무도 고치지 않는다.**

## 왜 필요했나 (12/04 실제 일)
1. 15:33에 손목 카메라 노드 파일이 바뀌면서 노드가 다시 켜졌다.
2. 이때 카메라 장치 설정(`WV_DEV`)이 빠져서, 노드가 없는 `/dev/video0`을 열려고 했다. 실제 손목 카메라는 `/dev/video2`다.
3. 그래서 15:35 주문에서 접시 찾기가 "사진 없음"으로 실패하고, 안전 잠금으로 멈췄다.

`demo_up.sh`는 이런 경우를 잡는다. 손목 카메라 노드가 틀린 장치·발견 범위·도메인으로 떠 있으면, 시연 설정으로 다시 켠다.

## 파일
| 파일 | 저장소 | LIMO |
|---|---|---|
| 스냅샷 만들기 | `tools/limo_release/snapshot.sh` | `~/ts_release/tools/snapshot.sh` |
| 시연판 켜기·확인·되돌리기 | `tools/limo_release/demo_up.sh` | `~/ts_release/tools/demo_up.sh` |
| 시연판 (만든 뒤) | - | `~/ts_release/demo_MMDD/` (읽기 전용) |

시연판 폴더에 담기는 것:
- `ts_demo/`: 호스트 `~/ts_demo` (BT, Nav2, 위치 추정, 벽 지도, `bt/ws` 빌드). 로그·녹화·사진·백업은 뺀다 (약 35 MB)
- `config_ts_demo/`: `~/.config/ts_demo` (가구 자리 `map.yaml`, 출발 자리 `poses.yaml`). 위치 상태 파일은 뺀다
- `ts_vision/`: `physical_ai_server:/root/ts_vision/{scripts,config}` (손목 카메라 노드)
- `ts_sim/`: `open_manipulator:/root/ts_sim/{scripts,config}` (팔 데몬)
- `host_ts_sim/`: 호스트 `~/ts_sim` (`limo_boot.sh`)
- `ts_act/`: `ts_act_runner.py`, `ts_act_up.sh` (ACT 모델 가중치는 크기 때문에 복사하지 않는다. `INFO.txt`에 쓰는 모델 폴더를 적어 둔다)
- `limo_jazzy/`: `limo_jazzy.sh`, `limo_jazzy.env`
- `MANIFEST.md5`: 위 모든 파일의 md5 (지문 같은 값. 파일이 한 글자라도 바뀌면 달라진다)
- `demo.env`: 시연 때 고정할 값

## demo.env 고정 값
| 값 | 시연 값 | 뜻 |
|---|---|---|
| `TS_ROS_DOMAIN_ID` | 53 | 팀 전용 ROS 도메인 |
| `TS_DISCOVERY` | LOCALHOST | 팔 쪽 노드는 이 컴퓨터 안 노드만 찾음 |
| `WV_DEV_BYID` | `/dev/v4l/by-id/...USB_2.0_Camera...-video-index0` | 손목 카메라. 번호(`/dev/video2`)는 꽂는 순서에 따라 바뀌어서 고정 이름을 쓴다 |
| `MOCK` / `ARM_OFF` / `SKIP_PICK` | 0 / 0 / 0 | 진짜 팔로 집고 놓음 |
| `TS_ITEMS`, `PLACE_MODE` | 비움 | BT 기본값 |
| `WALL_RELOC` | 1 | 벽 지도 위치 찾기 켜기 (`docs/setup/wall_reloc.md`) |

## 쓰는 법 (LIMO에서)

### 1. 시연판 만들기 (잘 되는 상태일 때 한 번)
```bash
bash ~/ts_release/tools/snapshot.sh --dry     # 무엇을 복사할지 보기
bash ~/ts_release/tools/snapshot.sh           # ~/ts_release/demo_MMDD 만들기 (이미 있으면 멈춤)
```

### 2. 시연 날
```bash
bash ~/ts_release/tools/demo_up.sh check      # 지금 파일이 시연판과 같은지
bash ~/ts_release/tools/demo_up.sh up         # 같으면 켬 (켜진 것은 건너뜀, 설정 틀린 손목 카메라·BT 는 다시 켬)
```
- `up`은 파일이 하나라도 다르면 **켜지 않는다.** 이때는 아래 3번으로 되돌린다.
- 켜는 순서: 팔 쪽(`limo_boot.sh arm`: zenoh → 팔 드라이버 → 팔 데몬 → rosbridge → 손목 카메라) → ACT 실행기 → 위치 추정 → Nav2 → BT → 벽 지도.
- 이름을 안 주면 가장 최근 `demo_*`를 쓴다. 먼저 볼 때는 `DRY=1`을 붙인다 (명령만 보여 줌).

### 3. 실험하다가 시연판으로 돌아가기
```bash
bash ~/ts_release/tools/demo_up.sh restore    # 바뀐 파일을 시연판으로 (지금 파일은 ~/ts_release/dev_backup_시각/ 에 먼저 백업)
bash ~/ts_release/tools/demo_up.sh restart    # 우리 노드를 끄고 다시 켬 (팔 드라이버·데몬은 안 끔)
```

## 규칙
1. `~/ts_release/demo_*`는 고치지 않는다 (읽기 전용으로 만들어진다). 시연판을 바꾸려면 **새 스냅샷**을 만든다 (예: `demo_1210`).
2. 실험은 원래 폴더에서 한다. 실험이 끝나면 `demo_up.sh check`로 무엇이 바뀌었는지 본다.
3. 실험 결과가 좋으면 저장소에 PR로 올리고, 새 스냅샷을 만든 뒤 팀에 알린다.
4. 시연 전날·당일에는 실험하지 않는다. `check`가 "바뀜 0, 없음 0"인 상태로 둔다.
5. `FORCE=1 demo_up.sh up`은 다른 파일로 켜는 것이다 (= 실험판). 시연 때는 쓰지 않는다.

## 확인한 것 / 안 한 것
- 확인함: 두 스크립트 `bash -n` 문법 검사. LIMO에서 `snapshot.sh --dry` (복사할 것 1,026 + 167 + 83 + 87개, 약 40 MB, 손목 카메라 `/dev/video2` 찾음).
- 확인함: 가짜 시연판(일부 파일 + 일부러 틀린 md5)으로 `check`(바뀜·없음 잡음), `DRY=1 up`(다르면 거부), `DRY=1 FORCE=1 up`(켜는 명령 순서), `DRY=1 restore`(백업 뒤 되돌리는 명령).
- 안 함: 실제 스냅샷 만들기, 실제 `up`·`restart`·`restore`. 12/04 팔 접기 버그 수정이 끝난 뒤 스냅샷을 찍는다.
- 확인 필요: `restart` 뒤 ACT 실행기가 손목 카메라와 GPU를 같이 쓸 때 괜찮은지 (11/30에 CUDA 메모리 부족이 있었음. 지금 `ts_act_up.sh`는 GPU를 안 쓴다).
