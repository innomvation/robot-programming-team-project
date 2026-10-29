# 협업 규칙

널리 쓰이는 두 가지 방식을 그대로 따른다.

- 브랜치 흐름: [GitHub Flow](https://docs.github.com/en/get-started/using-github/github-flow)
- 커밋 메시지: [Conventional Commits](https://www.conventionalcommits.org/ko/v1.0.0/)

## 한눈에 보기

1. `dev`에서 자기 브랜치를 만든다.
2. 브랜치에서 작업하고 커밋한다.
3. GitHub에 올리고 `dev`로 Pull Request(PR)를 연다.
4. 팀원 1명 이상이 확인(Approve)하면 `dev`에 합친다.

`main`에는 직접 push 하지 않는다. `main`은 항상 실행되는 상태로 둔다.

## 기말 프로젝트 브랜치 규칙 (2026-10-26~)

기말 프로젝트부터는 `main` 앞에 통합 브랜치 `dev`를 둔다.

- 작업 브랜치는 **`dev`에서** 만들고, PR도 **`dev`로** 연다. (`main`에 바로 PR을 열지 않는다.)
- `dev` → `main` 병합은 Lead가 스프린트 끝(데모 직전)에 한다. `main`은 항상 실행되는 상태.
- BT 과제 제출 시점은 태그 `bt-homework-submitted`로 남겨 두었다.
- 설계 문서와 결정 기록은 `docs/`가 기준이고, AI 컨텍스트는 `CLAUDE.md`에 둔다. Notion은 칸반·일정용.

## 브랜치

BT 과제 때 쓴 담당 브랜치 (보관용, 새 작업에는 쓰지 않는다):

| 담당 | 브랜치 |
|---|---|
| 1번: 트리거·위치 | `feature/1-trigger` |
| 2번: 이동 | `feature/2-move` |
| 3번: 사진 | `feature/3-capture` |
| 4번: 통합·문서 | `feature/4-integration` |

기말 프로젝트 작업은 `종류/짧은-설명` 형식으로 만든다. 예: `fix/return-goal-frame`, `docs/manual`

## 작업 순서

```bash
# 1. 최신 dev 받기
git switch dev
git pull

# 2. dev에서 자기 브랜치 만들기 (이미 있으면 -c 없이 이동)
git switch -c feature/ts-perception-table

# 3. dev의 최신 내용을 자기 브랜치에 반영
git merge dev

# 4. 작업 후 커밋
git add 바꾼_파일
git commit -m "feat(perception): detect table pose from depth"

# 5. GitHub에 올리기
git push -u origin feature/ts-perception-table
```

그다음 GitHub 저장소 화면에서 **Compare & pull request** 버튼을 눌러 PR을 연다. base 브랜치가 **`dev`**인지 꼭 확인한다.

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

범위는 패키지 이름에서 따온다(`perception`, `navigation`, `manipulation`, `bt`, `docs` 등). 생략해도 된다.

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

- 여러 사람이 같은 파일을 고쳐야 하면(예: BT 노드 목록) 각자 **자기 부분만** 추가하고, 공용 목록·XML 정리는 Lead가 한다. (BT 과제 때의 규칙: `archive/bt-homework/`)
- 다른 사람이 정리해야 하는 이름·목록은 PR 설명에 적는다.
- Blackboard 키, 서비스·토픽·노드 이름처럼 팀이 함께 쓰는 이름은 `docs/design/overview.md`와 ADR에 적힌 대로 쓴다. 바꿔야 하면 문서를 먼저 고치는 PR을 연다.

## 올리지 않는 것

- `build/`, `install/`, `log/` (colcon 결과물)
- `__pycache__/`, `*.pyc`
- 찍은 사진(`~/bt_captures/`), 큰 영상 파일
- 비밀번호, 토큰 등 개인 정보

## 이슈

할 일과 버그는 Issues에 적는다. PR 설명에 `Closes #번호`를 쓰면 PR이 합쳐질 때 이슈가 자동으로 닫힌다.
