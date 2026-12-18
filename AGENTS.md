# AMoDE engineering rules

Read [README.md](README.md), [architecture](docs/architecture.md), [the workflow](docs/workflow.md), component guides, tool locks and applicable contracts before editing. Verify Git root, branch, working tree and index. Preserve unrelated changes and original course material.

## Git workflow

- Use `feature/*` → `dev` → `main`. Keep `main` as the default branch for approved releases. This workflow takes precedence over older team examples that start ordinary work from `main`.
- Start new work from the latest `dev`. Preserve ongoing work on existing branches. When migrating legacy code, carry over only verified changes, dependencies, contracts and tests. Record the source commit in the PR.
- Run relevant tests locally and report results and any skipped checks. AI agents may run [local checks](docs/checks.md) to help the reviewer. Merge decisions rely on teammate review and testing.
- Push only the authorized working branch and open a PR targeting `dev`. A teammate reviews the changes and tests the affected behavior before merging. Never push directly to `dev` or `main`.
- Only the Git maintainer may merge a release PR from `dev` into `main` after team approval and separate authorization. Verify the release commit and relevant integration and hardware results first.
- Preserve shared history. Never force-push or use reset, restore, revert or historical checkout to recover work.
- Split changes by purpose and review explicitly staged paths for secrets and size. Commit only when requested, using English Conventional Commits. Verify the remote SHA after publishing. Keep Jira updates as Korean drafts unless separately requested. Keep Smart Commits disabled.

## Implementation

- Follow the [agent prompts](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/8356353), [Git workflow §2.1](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/4653106) and [standards 01–06](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/4358173) with applicable technology guides. Before generating files, inspect ignore rules, tracked files and staged files. Check excluded and retained paths with `git check-ignore --no-index -v`.
- Review [HW/SW Main and Dev](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/360590), [all four state diagrams](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/8192050), [UR](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/2883600), [SR](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/557330), [interfaces](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/8028663) and [scenarios](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/8028678). Report conflicts and access gaps before dependent work.
- Combine administration and fleet monitoring in one PyQt6 desktop app. Keep Kotlin Android for customers. Use Python for Main Control and the customer Web Service. Exclude Java application code and separate Admin Web implementation. Only Main Control accesses PostgreSQL directly.
- Isolate domain rules from ROS, clocks, files and databases. Use typed ports and adapters with explicit units, frames, time origins, input limits, errors and resource ownership. Add patterns only for a demonstrated need.
- Use Python 3.12, locked Ruff 0.14.4 and ROS 2 Jazzy on Ubuntu 24.04. Use English for contracts, comments and documentation, and Korean explanations in README.md.
- Keep secrets, device settings, private evidence, generated outputs and model weights outside Git. Preserve historical release artifacts. Keep motion disabled and separate physical verification from simulations. Distinguish command acceptance, observed execution, facility release and eligibility. Check the 70% charging guard separately from route energy and connectivity.
- For classroom operation follow the workspace startup rules. Preserve the existing database, volume, accounts and emulator. Do not start hardware or replace storage during repository checks.
