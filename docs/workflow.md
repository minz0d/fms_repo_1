# Integration and release workflow

## Feature work

Start a new `feature/*` branch from the latest `dev` in a clean working tree. Keep ongoing work on its existing branch.

```sh
git fetch origin refs/heads/dev:refs/remotes/origin/dev
git switch --no-track -c feature/driving-controller origin/dev
```

Use a unique branch name. When importing older work, move only the verified code, dependencies, contracts and tests. Credit the original authors and record the source branch and commit in the PR. The [archive tag](https://github.com/sesac-robotics/fms_repo_1/tree/archive/pre-reconstruction) preserves the earlier layout.

## Review and release

1. Run the relevant [local checks](checks.md) and test the affected behavior. Push only your working branch.
2. Open a PR to `dev` with a summary, test results and any gaps. A teammate reviews and tests the change before merging it.
3. Test the integrated system on `dev`. Record simulations and physical results separately. After team approval, the Git maintainer verifies the tested commit and merges the release PR from `dev` into `main`.

Keep `main` as the default branch. Preserve both shared branches and their history. Use pull requests for all changes to them.

## Starting branch inventory

Remote tips observed on 2026-12-08 KST before creating `dev`. This inventory records provenance. Branch owners may continue committing. It does not indicate approval or freeze any branch.

| Branch | Observed commit |
| --- | --- |
| `car-light-test` | [`4da1a4b49b82a9b8e3010354f42fa5ff998d08f9`](https://github.com/sesac-robotics/fms_repo_1/commit/4da1a4b49b82a9b8e3010354f42fa5ff998d08f9) |
| `codex/amode-real-graph-drive` | [`b367f82784d2812a611e333e0bb51d98849a1c2f`](https://github.com/sesac-robotics/fms_repo_1/commit/b367f82784d2812a611e333e0bb51d98849a1c2f) |
| `doublecam-face-recognize` | [`173f42a6baa37a5532125938c9a0b58f63fcf1f3`](https://github.com/sesac-robotics/fms_repo_1/commit/173f42a6baa37a5532125938c9a0b58f63fcf1f3) |
| `feature/amo-driving` | [`55a861affd6fe841edcc098fedb7651e6b7ec13f`](https://github.com/sesac-robotics/fms_repo_1/commit/55a861affd6fe841edcc098fedb7651e6b7ec13f) |
| `feature/amo-multilingual-platforms` | [`57184625f74a30c5c4052b33e0653184a905e8ec`](https://github.com/sesac-robotics/fms_repo_1/commit/57184625f74a30c5c4052b33e0653184a905e8ec) |
| `feature/amode-ai-interface` | [`e8a3d7fd1177a7a0c194a67cec16e4bfa7f45dd7`](https://github.com/sesac-robotics/fms_repo_1/commit/e8a3d7fd1177a7a0c194a67cec16e4bfa7f45dd7) |
| `feature/amode-main-integration` | [`6d4dbe0a44804eeaa2e46d64b895aaba6e6fd09c`](https://github.com/sesac-robotics/fms_repo_1/commit/6d4dbe0a44804eeaa2e46d64b895aaba6e6fd09c) |
| `feature/amode-project-structure` | [`8e0f1c33f3f31d32f47941630202b9c7a3651fa4`](https://github.com/sesac-robotics/fms_repo_1/commit/8e0f1c33f3f31d32f47941630202b9c7a3651fa4) |
| `feature/amode-vision-ros2-integration` | [`89f0819bee419afaeda8b0d2e0d9feb67e1e8a55`](https://github.com/sesac-robotics/fms_repo_1/commit/89f0819bee419afaeda8b0d2e0d9feb67e1e8a55) |
| `feature/driving-obstacle-detour` | [`0eed0a3b7c193230b61d68cbf426e9e63623747f`](https://github.com/sesac-robotics/fms_repo_1/commit/0eed0a3b7c193230b61d68cbf426e9e63623747f) |
| `feature/driving-vision-baseline` | [`c223d4a3be215d3d681990b9d5131e1606255767`](https://github.com/sesac-robotics/fms_repo_1/commit/c223d4a3be215d3d681990b9d5131e1606255767) |
| `feature/repository-structure` | [`2550956a3345a02a4805f7c3976900e5c6eceaaa`](https://github.com/sesac-robotics/fms_repo_1/commit/2550956a3345a02a4805f7c3976900e5c6eceaaa) |
| `feature/signal-kit` | [`f62e82319c2ea4099ebf74f3df20b84cbfbf2660`](https://github.com/sesac-robotics/fms_repo_1/commit/f62e82319c2ea4099ebf74f3df20b84cbfbf2660) |
| `fix/role-display-names` | [`be95abaf180e0bc9516fef8004d12365484318dd`](https://github.com/sesac-robotics/fms_repo_1/commit/be95abaf180e0bc9516fef8004d12365484318dd) |
| `main` | [`f73221aaf6b8a646d4cca6ae001451c1fca60be5`](https://github.com/sesac-robotics/fms_repo_1/commit/f73221aaf6b8a646d4cca6ae001451c1fca60be5) |
| `vision-self-position` | [`89ade4c9696207003e0db520f3669c04aad05511`](https://github.com/sesac-robotics/fms_repo_1/commit/89ade4c9696207003e0db520f3669c04aad05511) |
