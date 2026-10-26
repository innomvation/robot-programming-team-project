# 협업 규칙

널리 쓰이는 두 가지 방식을 그대로 따른다.

- 브랜치 흐름: [GitHub Flow](https://docs.github.com/en/get-started/using-github/github-flow)
- 커밋 메시지: [Conventional Commits](https://www.conventionalcommits.org/ko/v1.0.0/)

## 한눈에 보기

1. `main`에서 자기 브랜치를 만든다.
2. 브랜치에서 작업하고 커밋한다.
3. GitHub에 올리고 Pull Request(PR)를 연다.
4. 팀원 1명 이상이 확인(Approve)하면 `main`에 합친다.

`main`에는 직접 push 하지 않는다. `main`은 항상 실행되는 상태로 둔다.

## 기말 프로젝트 브랜치 규칙 (2026-10-26~)

기말 프로젝트부터는 `main` 앞에 통합 브랜치 `dev`를 둔다.

- 작업 브랜치는 **`dev`에서** 만들고, PR도 **`dev`로** 연다. (`main`에 바로 PR을 열지 않는다.)
- `dev` → `main` 병합은 Lead가 스프린트 끝(데모 직전)에 한다. `main`은 항상 실행되는 상태.
- BT 과제 제출 시점은 태그 `bt-homework-submitted`로 남겨 두었다.
- 설계 문서와 결정 기록은 `docs/`가 기준이고, AI 컨텍스트는 `CLAUDE.md`에 둔다. Notion은 칸반·일정용.

## 브랜치

| 담당 | 브랜치 |
|---|---|
| 1번: 트리거·위치 | `feature/1-trigger` |
| 2번: 이동 | `feature/2-move` |
| 3번: 사진 | `feature/3-capture` |
| 4번: 통합·문서 | `feature/4-integration` |

그 밖의 작업은 `종류/짧은-설명` 형식으로 만든다. 예: `fix/return-goal-frame`, `docs/manual`

## 작업 순서

```bash
# 1. 최신 main 받기
git switch main
git pull

# 2. 자기 브랜치로 이동 (처음이면 -c 로 새로 만든다)
git switch feature/2-move

# 3. main의 최신 내용을 자기 브랜치에 반영
git merge main

# 4. 작업 후 커밋
git add 바꾼_파일
git commit -m "feat(move): add MoveToGoal action node"

# 5. GitHub에 올리기
git push -u origin feature/2-move
```

그다음 GitHub 저장소 화면에서 **Compare & pull request** 버튼을 눌러 PR을 연다.

## 커밋 메시지

형식: `종류(범위): 한 줄 설명`

| 종류 | 언제 쓰나 |
|---|---|
| `feat` | 새 기능 |
| `fix` | 버그 수정 |
| `docs` | 문서만 변경 |
| `refactor` | 동작은 그대로, 코드 정리 |
| `test` | 테스트 추가·수정 |
| `chore` | 설정, 폴더 정리 등 |

범위는 `trigger`, `move`, `capture`, `bt`, `docs` 중에서 고른다. 생략해도 된다.

예시:

```
feat(capture): add capture_image_server service node
fix(move): send goal in map frame
docs: add run manual
```

- 설명은 한국어, 영어 모두 가능하다.
- 커밋 하나에는 한 가지 변경만 담는다.

## Pull Request

- 제목도 커밋 메시지와 같은 형식으로 쓴다.
- PR 템플릿의 체크리스트를 채운다.
- 작게 자주 올린다. 완성 전이라도 Draft PR로 열어 두면 서로 진행 상황을 볼 수 있다.
- 팀원 1명 이상이 Approve 한 뒤 합친다. 합치는 방식은 **Squash and merge**.
- 합친 뒤에도 담당 브랜치(`feature/번호-이름`)는 지우지 않고 계속 쓴다.

## 충돌을 줄이는 규칙

- `scenarios/tb3_capture/bt_nodes.py`는 1, 2, 3번이 모두 고친다. 각자 **자기 클래스만** 추가한다.
- 파일 상단의 `CUSTOM_ACTION_NODES`, `CUSTOM_CONDITION_NODES` 목록과 `default_bt.xml`은 4번이 정리한다. 다른 사람은 PR 설명에 "목록에 추가할 이름"을 적는다.
- Blackboard 키, 서비스 이름, 노드 이름은 [TEAM_ROLES.md](TEAM_ROLES.md)의 표대로 쓴다. 바꿔야 하면 그 표를 먼저 고치는 PR을 연다.

## 올리지 않는 것

- `build/`, `install/`, `log/` (colcon 결과물)
- `__pycache__/`, `*.pyc`
- 찍은 사진(`~/bt_captures/`), 큰 영상 파일
- 비밀번호, 토큰 등 개인 정보

## 이슈

할 일과 버그는 Issues에 적는다. PR 설명에 `Closes #번호`를 쓰면 PR이 합쳐질 때 이슈가 자동으로 닫힌다.
