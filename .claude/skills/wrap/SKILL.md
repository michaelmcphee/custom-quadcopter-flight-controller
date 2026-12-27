---
name: wrap
description: End a work session by recording progress and committing. Use when the user says "wrap", "done for today" or "save progress".
disable-model-invocation: true
---
1. Run the tests and report the real result.
2. Tick finished tasks in `docs/PLAN.md`. Move the current milestone only if its "Done when" is met.
3. Add to `docs/DECISIONS.md` only for real choices, and to Known traps in `CLAUDE.md` only for things that cost time.
4. Check `git status`. Nothing from `out/`, no venv, no secrets and no `CLAUDE.local.md` may be staged.
5. Commit with a short plain message, then ask before pushing.
6. End with one line: the first thing to do next time.
