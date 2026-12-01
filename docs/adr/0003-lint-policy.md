# ADR 0003: Lint policy

- **Status:** accepted (2026-12-03)
- **Decision:** every package runs `ament_lint_auto` (flake8, pep257, cpplint, uncrustify, cppcheck, lint_cmake) in `colcon test` and CI, with two exceptions:
  1. **copyright**: the MIT licence is declared once in the repository `LICENSE`, not repeated in every file header.
  2. **xmllint**: it downloads the package-format XSD from `download.ros.org` on every run. Locally this produced **intermittent "no result file" failures** (reproduced by hand: 1 of 3 runs printed nothing). A flaky test trains people to ignore red CI, so it is excluded. `package.xml` validity is still enforced by colcon's parser and by `rosdep` in CI.
- **Consequences:** CI is deterministic. Code style issues still fail the build. For example, on Day 3 pep257 caught an over-indented docstring and flake8 caught a line over 99 characters.
