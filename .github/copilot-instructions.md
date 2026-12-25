# Copilot instructions

Follow [AGENTS.md](../AGENTS.md), which summarizes the rules of [CLAUDE.md](../CLAUDE.md) and
[docs/internal/AGENT_WORKFLOW.md](../docs/internal/AGENT_WORKFLOW.md). Read those files before changing anything.

The rules that matter most:
- Everything is in English: answers to the user, messages between sessions, code, comments, commits, PRs and docs.
- Tests that fail on the old code; no numbers without the command that produced them.
- Before every push, run the checks of CLAUDE.md, "Before every push" (affected tests only).
- Upstream 1.0.324 API compatibility.
- No mesh files in the repository; no GPL sources.
- Never read or port Triangle / Triangle.NET code or the owner's existing quadtree (clean room).
