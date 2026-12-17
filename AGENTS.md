# AGENTS.md (Codex 등 AI 에이전트용)

이 저장소의 AI 작업 지침은 **[CLAUDE.md](CLAUDE.md)가 기준**이다. 작업 전에 반드시 `CLAUDE.md`를 끝까지 읽고 그대로 따른다.
둘의 내용이 다르면 `CLAUDE.md`를 따른다. 그래서 규칙을 고칠 때는 `CLAUDE.md`를 고치고, 이 파일은 아래 요약만 맞춘다.

## 꼭 지킬 Git 규칙 (요약)

1. 작업 시작 전에 항상 `git switch dev && git pull`. 다른 사람이 올린 변경을 덮어쓰지 않는다.
2. 큰 작업 단위 하나가 끝나면 커밋 하나로 묶어 바로 `git push`. 파일마다 커밋하지 않고, 여러 작업을 한 커밋에 섞지 않는다.
3. **커밋·PR에 AI를 기여자로 넣지 않는다.** `Co-Authored-By: …`, `Generated with …` 같은 줄을 절대 쓰지 않는다. 작성자는 작업한 팀원 본인만.
4. 커밋 메시지는 한국어로, 무엇을 왜 바꿨는지 쓴다. 형식: `종류(범위): 한국어 요약` + 빈 줄 + 이유

## 브랜치

- 작업 브랜치는 `dev`에서 만들고, PR은 `--base dev`로 연다.
- `main`, `dev`에 직접 push 하지 않는다. 강제 push(`--force`)도 하지 않는다.
- PR은 팀원이 Approve 한 뒤 합친다. AI가 스스로 합치지 않는다.

자세한 규칙: [CONTRIBUTING.md](CONTRIBUTING.md)
