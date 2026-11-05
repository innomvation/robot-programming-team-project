# 협업 규칙

기말 프로젝트(자리 세팅 로봇)의 브랜치, 커밋, PR 규칙이다. 사람과 AI 모두 같은 규칙을 따른다.

## Git 규칙 (반드시 지킨다)

1. **작업 시작 전에 항상 `git pull` 한다.** 다른 사람이 올린 변경을 덮어쓰지 않는다.
2. **큰 작업 단위 하나가 끝나면 커밋 하나로 묶어서 바로 `git push` 한다.** (예: "기획서 2번 항목 작성", "Vehicle SDK 연동")
   파일 하나 고칠 때마다 커밋하지 않고, 반대로 여러 작업을 한 커밋에 섞지도 않는다.
3. **커밋에 Claude(또는 다른 AI)를 기여자로 넣지 않는다.** 커밋 메시지에 `Co-Authored-By: Claude …`, `Generated with Claude Code` 같은 줄을 절대 쓰지 않는다. 작성자는 작업한 팀원 본인만 표시한다.
4. **커밋 메시지는 한국어로, 무엇을 왜 바꿨는지 쓴다.**

> 3번 규칙은 2026-11-05부터 적용한다. 그 전 커밋에 남은 AI 표시는 히스토리를 다시 쓰지 않고 그대로 둔다.

## 브랜치

```
main  ←  dev  ←  feature/...  docs/...  fix/...
```

- `main`: 항상 실행되는 상태. Lead가 스프린트 끝(데모 직전)에 `dev`를 합친다. 직접 push 하지 않는다.
- `dev`: 통합 브랜치. 직접 push 하지 않고 PR로만 합친다.
- 작업 브랜치: **`dev`에서** 만들고, PR도 **`dev`로** 연다.
- 이름은 `종류/짧은-설명` 형식이다. 예: `feature/real-limo-io`, `fix/cup-demo-failure-propagation`, `docs/status-1103-pm`
- PR이 합쳐진 작업 브랜치는 지워도 된다. (GitHub PR 화면의 **Delete branch** 버튼)

## 작업 순서

```bash
# 1. 최신 dev 받기 (규칙 1)
git switch dev
git pull

# 2. 작업 브랜치 만들기
git switch -c feature/짧은-설명

# 3. 작업 단위 하나를 끝내고 커밋 하나로 묶기 (규칙 2, 4)
git add 바꾼_파일
git commit -m "feat(perception): 젓가락 인식 노드 추가

수저통의 젓가락 위치를 알아야 팔이 집을 수 있다.
손목 카메라 이미지에서 YOLO로 젓가락을 찾아 위치를 발행한다."

# 4. 바로 올리기
git push -u origin feature/짧은-설명
```

그다음 GitHub 저장소 화면에서 **Compare & pull request** 버튼을 눌러 `dev`로 PR을 연다.

작업 도중 `dev`가 바뀌었으면 자기 브랜치에 반영한다.

```bash
git switch dev && git pull
git switch feature/짧은-설명
git merge dev
```

## 커밋 메시지

형식은 `종류(범위): 한국어 한 줄 요약`이다. 그리고 한 줄을 띄운 뒤 **왜 바꿨는지**를 적는다.

| 종류 | 언제 쓰나 |
|---|---|
| `feat` | 새 기능 |
| `fix` | 버그 수정 |
| `docs` | 문서만 변경 |
| `refactor` | 동작은 그대로 두고 코드만 정리 |
| `test` | 테스트 추가·수정 |
| `chore` | 설정, 폴더 정리 등 |

범위는 패키지나 영역 이름에서 따온다(`sim`, `perception`, `navigation`, `manipulation`, `bt`, `maps`, `status` 등). 생략해도 된다.

좋은 예:

```
fix(sim): 실물 그리퍼 닫힘 값을 0.30으로 변경

컵의 좁은 쪽이 0.40 근처에서 걸려서 그리퍼가 끝까지 닫히지 않았다.
그래서 닫힘 값은 0.30, 잡힘 판정 기준은 0.35 이상으로 바꿨다.
```

나쁜 예:

```
fix: update                      ← 무엇을 왜 바꿨는지 없음
feat: 맵 추가, 그리퍼 수정, 문서   ← 여러 작업이 한 커밋에 섞임
Co-Authored-By: Claude ...       ← AI 기여자 표시 금지
```

## Pull Request

- 제목은 커밋 메시지와 같은 형식(한국어)으로 쓴다.
- PR 템플릿의 체크리스트를 채운다.
- 팀원 1명 이상이 Approve 한 뒤 합친다. 합치는 방식은 **Squash and merge**다. 이때 합쳐지는 커밋 메시지에도 AI 표시가 없는지 확인한다.
- 완성 전이라도 Draft PR로 열어 두면 서로 진행 상황을 볼 수 있다.

## AI(Claude Code 등)로 작업할 때

- 규칙은 사람과 같다. 특히 **3번**(AI 기여자 표시 금지)을 AI에게 꼭 알려 준다. `CLAUDE.md`(Claude Code용)와 `AGENTS.md`(Codex용)에도 적어 두었다.
- Claude Code는 기본으로 커밋·PR에 AI 표시를 붙인다. 그래서 저장소의 `.claude/settings.json`에서 `attribution`을 빈 값으로 꺼 두었다. 이 파일은 지우지 않는다.
- 커밋하기 전에 `git log -1`로 메시지 끝에 `Co-Authored-By`나 `Generated with` 줄이 없는지 확인한다.
- AI가 만든 커밋이라도 작성자는 작업을 맡은 팀원 본인이다.

## 충돌을 줄이는 규칙

- 여러 사람이 같은 파일을 고쳐야 하면(예: BT 노드 목록) 각자 **자기 부분만** 추가한다. 공용 목록·XML 정리는 Lead가 한다.
- 다른 사람이 정리해야 하는 이름·목록은 PR 설명에 적는다.
- 토픽·서비스·노드 이름, Blackboard 키처럼 팀이 함께 쓰는 이름은 `docs/design/overview.md`와 ADR에 적힌 대로 쓴다. 바꿔야 하면 문서를 먼저 고치는 PR을 연다.

## 올리지 않는 것

- `build/`, `install/`, `log/` (colcon 빌드 결과물)
- `__pycache__/`, `*.pyc`
- 찍은 사진, 큰 영상 파일
- 비밀번호, 토큰 등 개인 정보

## 이슈

할 일과 버그는 Issues에 적는다. PR 설명에 `Closes #번호`를 쓰면 PR이 합쳐질 때 이슈가 자동으로 닫힌다.

## 지난 규칙

BT 과제(`archive/bt-homework/`) 때는 `main`에서 바로 브랜치를 만들고, 담당별 브랜치(`feature/1-trigger` 등)를 썼다. 제출 시점은 태그 `bt-homework-submitted`로 남아 있다.
