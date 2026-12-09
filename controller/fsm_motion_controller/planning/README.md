# SCN Planning

Planning components for SHEREC Crawler Navigation (SCN), developed at UPM / CVAR-UPM.
This repository contains the ROS 2 package `scn_planning`. The package implements the reusable BPE plugin `scn_planning/CoverageLanes` and
`scn_planning/CleaningPlanner` for cleaning missions; cutting is a separate development.

The geometric algorithm is implemented independently in C++20. The original
Python COP-BINPAT implementation (Marco Luna, 2024; modifications and integration
by Pedro Espinosa, 2024–2026) was studied as a functional reference. This version
uses analytic strip intersections instead of porting that source code. No Python
planner source is included. The repository is intended for private GitLab
development; confirm licensing and attribution with the project before any public release.

See [package documentation](scn_planning/README.md) for geometry, configuration,
Docker/colcon development and tests, and Pixi package distribution. The interface definitions are maintained
in the separate `scn_msgs` repository.
