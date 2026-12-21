# Scope and verification record

This standalone experiment does not call ROS, vehicle controls, the Main Control service, operational account APIs, or PostgreSQL. Its SQLite database is a local experiment adapter. Identity, measured geometry, experimental liveness and the combined verdict remain separate. Operator labels never override decisions.

The publication preserves the final responsive/either thresholds. It extracts camera/network, geometry, persistence, rendering and session stages from the running prototype. The capture CLI retains preview/board collection; historical nine-point mathematics and tests remain, while live face measurement uses the dense application. Remote addresses and the project window title are configurable/generic. New installations require an explicit flag for rejected calibration; the demo launcher does not silently enable it. Model assets are checked against the manifest before use.

## Contracts

- Camera tuples contain local monotonic delivery timestamp (ns), sequence and BGR image. These are not exposure timestamps.
- Remote `/clock` returns `remote_ns`. `/frame.jpg` returns JPEG plus `X-Capture-Ns` and `X-Sequence`; requests require `X-Lab-Token`. Offset converts remote timestamps into the local monotonic domain. HTTP calls have bounded timeouts.
- Calibration contains K1/K2/D1/D2/R/T/F and image_size; translations and measured coordinates use millimetres. Runtime image dimensions must match calibration.
- Dense geometry accepts matching Nx2 pixel coordinates and returns Nx3 measured points, a validity mask, epipolar distance and maximum reprojection error. Invalid points do not become assumed face depth.
- Surface summaries contain optional signed delta_h_mm, a camera-facing unit normal, regional validity counts and an explicit status. Missing regions stay unavailable.
- Decision inputs are per-camera optional cosine scores, geometric evidence, optional measured surface and monotonic time (seconds). Outputs contain identity/liveness/combined verdicts, challenge state and experimental_only=true.
- The session state is owned by a single UI loop. NumPy arrays, third-party detector handles and heterogeneous legacy result maps retain permissive boundary annotations. Strict static type analysis was not adopted in this experiment.
- Raw logs and embeddings are local biometric data. Published JSON contains aggregate counts and a small, anonymous development example; it does not contain embeddings or the full facial point cloud.

## Sources read before publication

Repository root AGENTS.md and README.md; AMoDE Agent prompts; Git Workflow section 2.1 and publication rules; coding standards 01 through 06; Python standard; UR, SR, System Architecture, State Architecture, interface specification and system scenarios. Hardware and software Main/Dev drawings and taxi, rental, cargo and integrated state drawings were read. Relevant requirements are UR-13, SR-009 and the IF-08/09 boundary. The documented IF-03 drawing naming discrepancy remains unchanged.

Root repository instructions and README explicitly require at most 200 formatted physical source lines with no approved exceptions. The current Agent-prompt page removes that limit for its example prompt. This publication follows the stricter repository-local requirement and does not introduce an exception. Korean README/report content follows repository README convention and the user's explicit Korean-report request. Source comments and this engineering record are English.

## Toolchain and checks

- Observed execution: Ubuntu 24.04 x86_64 CPU, Python 3.12.3; exact runtime packages in requirements.lock.
- Repository baseline recommends Python 3.12.8. No separate 3.12.8 installation test was run. Support is restricted to the 3.12 minor series; runtime patch parity remains to verify.
- Formatter/linter: Ruff 0.14.4, target py312, width 88, single quotes, E4/E7/E9/F/I.
- Run from this directory: `python -m unittest selftest test_calibration_pipeline test_face_relief test_demo_decision test_remote_clock test_shape_pipeline -v` (34 tests).
- Run `ruff check .` and `ruff format --check .`; from the repository root run `python3 tests/repository/check_tree.py`.
- Check actual ignored runtime/model/credential paths using `git check-ignore --no-index -v`; explicitly stage source and reviewed report paths.
- A clean environment installation on another physical machine, hardware exposure synchronization, independent person/photo classification accuracy and operational integration were not verified.

The source commit and the Korean report/data commit are independently reviewable. The main branch is not changed and no Jira records are updated.
