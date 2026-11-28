# Dependencies and licenses

Pinned versions are what this repository was verified with; "role" says whether a component is
redistributed, linked, or only used as a development tool. Updated in the same change that adds a
dependency.

| Component | Version | License | Role | Source |
|---|---|---|---|---|
| PyYAML | ≥ 6.0 (verified 6.0.3) | MIT | runtime (CLI) | PyPI |
| pytest | ≥ 8.0 (verified 9.0.3) | MIT | dev/test | PyPI |
| Ruff | 0.8.6 | MIT | dev/lint | PyPI |
| xacro | 2.1.1 | BSD-3-Clause | dev (URDF expansion off-ROS) | PyPI |
| jsonschema | ≥ 4.20 (verified 4.26.0) | MIT | dev/test | PyPI |
| CMake (pip wheel) | 3.31.6 | BSD-3-Clause | build tool | PyPI `cmake` |
| Ninja (pip wheel) | 1.11.1.4 | Apache-2.0 | build tool | PyPI `ninja` |
| gitleaks | 8.30.1 | MIT | dev tool (secret scan), not redistributed | GitHub release, SHA-256 verified |
| GoogleTest | 1.17.0 | BSD-3-Clause | test-only, fetched at configure time (not redistributed) | GitHub release, SHA-256 `65fab701…b27c` |
| MSVC (VS 2026 Build Tools) | 19.50.35729 | proprietary (host toolchain) | build tool on Windows | pre-installed |
| NumPy | ≥ 1.26 (verified 2.3.5) | BSD-3-Clause | optional (reports/rendering) | PyPI |
| Matplotlib | ≥ 3.8 (verified 3.10.7) | Matplotlib (PSF-style) | optional (rendering) | PyPI |
| Pillow | ≥ 10.0 (verified 12.0.0) | MIT-CMU | optional (rendering) | PyPI |
