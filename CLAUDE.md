@GEMINI.md

## Claude Code Workspace Notes
- **Environment:** All simulation work runs on the Linux EC2 host (since R1). Run Python and tests through the repo `.venv` (Python 3.13.7): `source .venv/bin/activate` then `python ...` / `pytest`, with `export USE_LIBSUMO=1` for batch runs. See `docs/runbook-linux.md`.
- **Current Project State:** Read the latest `docs/task-m<N>.md` and `docs/walkthrough-m<N>.md` (highest milestone number present) at the start of each session to verify completed milestones before planning.
- **Verification Gate:** Run `/verify-milestone M<N>` after completing any milestone and pause for human approval before advancing.

## Git Commit Discipline
- Make small, atomic Conventional Commits (`feat(...)`, `fix(...)`, `test(...)`, `docs(...)`, `refactor(...)`) after each cohesive unit of work (e.g., one algorithmic refinement, one script, or one analysis module) rather than batching an entire milestone into one commit.
- Never commit failing code: run the relevant `pytest` subset and confirm exit code `0` before committing.
- Never commit raw SUMO simulation dumps (`results/**/*.xml`, `results/**/*.csv`) or `.venv/` artifacts; check `git status --short` before staging.
- Verify a clean working tree before starting any refactor or algorithmic refinement so `git diff` isolates changes cleanly.
