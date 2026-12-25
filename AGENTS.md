# Instructions for coding agents

These rules apply to every agent working in this repository (Claude Code, GitHub Copilot, Codex and others).
The full rules are in [CLAUDE.md](CLAUDE.md), and how we work in [docs/internal/AGENT_WORKFLOW.md](docs/internal/AGENT_WORKFLOW.md).
Read both before you change anything. If anything below conflicts with them, they take precedence.

## Essentials

- Everything is in English: answers to the user, messages between sessions, code, comments, commit messages, PRs and docs.
- Times for the user are given in the Europe/Berlin time zone (CET / CEST, as in Amsterdam), not in UTC, eg
  "08:40 (Berlin)". Times in logs, commits and machine output stay as they are.
- Choose a tier (S/M/L, docs/internal/AGENT_WORKFLOW.md §1) and work only within the task brief: its scope, non-goals and
  acceptance criteria.
- Every change comes with tests, if possible ones that fail on the old code; check them by breaking the change.
  - New or changed operations also get the invariance, reuse and determinism tests described in CLAUDE.md.
  - Success-path tests check the result (closed, manifold, finite), not only the status.
- **No claim without output.** Every performance or quality number names the command that produced it and comes
  with before/after values (`benchmarks/`).
- Before every push, run the checks of CLAUDE.md, "Before every push" (affected tests only, not the whole suite). Every push gets a PR, and red CI is fixed right
  away.
- Before a merge, the PR gets an independent review (a different agent or model, given the diff but not the
  author's reasoning) with the matching classes of [docs/internal/REVIEW_CHECKLIST.md](docs/internal/REVIEW_CHECKLIST.md) (diff triggers; the review names the classes it checked).
- Cost controls (docs/internal/AGENT_WORKFLOW.md §8) are binding: report only results, decisions or blockers; pause when
  nothing is on the critical path; long runs go to runner sessions as harness-tracked background tasks.
- Stay API compatible with upstream 1.0.324.
- No mesh files in the repository; generate test meshes procedurally.
- Licenses: implement from papers, or port only from MIT / Apache / BSD sources. Never use GPL code (CGAL, parts of
  TetWild). List sources in docs/SOURCES.md.

## Restricted areas

- **Exact arithmetic and `mesh_ops/ExactMesh*`** (`math/Exact*`, `math/AdaptivePredicates.cs`, implicit points,
  error bounds) are tier L. They always need a bounds review, and the review lists the mutants it applied by hand, each
  with the input that kills it (Stryker was retired 2026-12-07, see CLAUDE.md).
- **Clean-room work.** The 2D spatial index ([docs/internal/design/QUADTREE2D_SPEC.md](docs/internal/design/QUADTREE2D_SPEC.md)) and
  2D meshing ([docs/internal/design/MESHING2D_SPEC.md](docs/internal/design/MESHING2D_SPEC.md)) may only be implemented from the
  spec and published papers.
  - Never read, open or port Triangle / Triangle.NET code or the owner's existing quadtree.
  - An agent that has seen that code must not implement these items.
- **Company code** (C:\Projekte\Base) is never a source.

## Pull requests and reviews

- **Upstream classes** (those that exist in upstream 1.0.324) change their behaviour or output only where a test shows a
  defect on `master`. Errors that threw keep throwing, and ordinary inputs keep their last bits and their order.
- **One PR per feature, never stacked on another PR.** Bring `origin/master` in with a merge commit; never rebase,
  amend or force-push a pushed branch.
  - **Exception for demos and prototypes (owner 2026-12-16):** a PR that changes only `demos/`, the tests of a demo or
    a benchmark tool of a demo may be stacked on another such PR. The body names the base PR and the merge order, each
    layer gets its own review and its own green `full-ci`, and a PR is retargeted to `master` (not rebased) when its
    base merges. Library code (everything outside `demos/` and demo tools, in particular `math/`, `mesh_ops/` and
    anything exact or API-visible) keeps the rule above: never stacked.
- **Benchmarks** compare against current `origin/master`, on the same machine, with the runs interleaved.
- **Reply to a review in one PR comment per push**, with the numbers of the review's findings:
  - the head SHA;
  - per finding: `fixed` with the test that shows it, `not fixed` with the reason, or a question;
  - the hand-applied mutants, each with the input or test that kills it;
  - the local checks that ran.
- **Never put raw logs, private data or local paths** (eg `/home/<user>/...`, scratch files) into PR bodies, comments,
  commits or docs.
