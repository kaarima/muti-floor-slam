# Contributing / dev rules

- C++17, Eigen only in `core/` (no ROS, no GTSAM/Ceres there; those only for validation scripts).
- Implement algorithms from scratch; cite papers in comments where useful.
- Every new feature comes with unit tests in `core/tests/` (plain CTest executables, no external test framework).
- `cmake --build` and `ctest` must pass before every commit.
- Small, focused commits with clear messages (e.g. `core: add point-to-line ICP`).
- Update `PROGRESS.md` (newest first) and tick items in `ROADMAP.md` at the end of each work session.
- Design decisions go in `docs/`.
