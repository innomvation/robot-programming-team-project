# LIMO BT 보기 (노트북에서 실시간)

LIMO 에서 지금 어떤 도구가 켜져 있고 일하는 중인지, BT 가 어느 노드를 돌고 있는지 브라우저로 본다.
**LIMO 는 읽기만 한다** (ssh 로 `ps`·로그 `tail`). LIMO 설정·프로그램은 안 바꾼다.

## 켜기
```bash
python3 tools/limo_btview/server.py            # ~/.ssh/config 의 Host limo 로 접속
LIMO_SSH=wego@100.74.196.60 python3 tools/limo_btview/server.py   # Host 이름이 다르면
```
브라우저에서 `http://127.0.0.1:8766/` 를 연다. 포트를 바꾸려면 `PORT=8800`.
필요한 것: Tailscale 로 LIMO 에 ssh 가 비밀번호 없이 되는 노트북 (키 등록), python3 (추가 패키지 없음).

## 화면
- 맨 위: 지금 하는 일 (BT 로그의 마지막 노드) + 단계 `/ts/phase`
- 도구 줄: 센서·주행·BT·팔 20 개. ● 켜짐 (CPU %), ○ 꺼짐, ▶ 주황 = 최근 4 초 안에 그 도구 로그가 나옴 (일하는 중)
- BT 그래프: `table_setting.xml` 부터 SubTree 를 펼친 트리. 주황 = 도는 중, 초록 = 끝, 빨강 = 실패. 박스를 누르면 펼치기·접기
- 맨 아래: BT 로그

## 한계
- 색은 로그로 추측한다. 로그를 안 남기는 노드 (`AtStation` 등) 는 색이 안 바뀐다. 이름이 같은 노드 (`AlwaysFailure`) 는 함께 칠해진다
- BT XML 은 처음 켤 때 LIMO 에서 `xml/` 로 받아 온다. LIMO 의 XML 이 바뀌면 `xml/` 를 지우고 다시 켠다
