<!-- SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM -->
<!-- SPDX-License-Identifier: BSD-3-Clause -->

# SCN Planning

Planning components for SHEREC Crawler Navigation (SCN), developed at UPM / CVAR-UPM.
This repository contains the ROS 2 package `scn_planning`. The package implements the reusable BPE plugin `scn_planning/CoverageLanes` and
`scn_planning/CleaningPlanner` for cleaning missions; cutting is a separate development.

## Authors and scientific background

- **Santiago Tapia-Fernández** — design and implementation of the current C++20
  planning components and their integration with the Block Plugin Engine (BPE).
- **Pedro Espinosa Angulo** — development, adaptation and integration of the
  preceding Python planner for SHEREC (2024–2026).

The earlier planner built on the Python COP-BINPAT implementation by
**Marco Andrés Luna Aguirre (2024)**. That research and the subsequent SHEREC
implementation were studied as functional references. The current geometric
algorithm was implemented independently in C++20, using analytic strip
intersections rather than porting the Python source. No source code from the
preceding Python planner is included.

We gratefully acknowledge Marco Andrés Luna Aguirre's research as a scientific
antecedent of this work:

Luna Aguirre, M. A. (2024). *Planificación de Rutas de Cobertura de Área y Gestión
Dinámica de Misiones para Sistemas Multi-UAV*. Doctoral thesis, Universidad
Politécnica de Madrid. Supervisors: Pascual Campoy Cervera and Martín Molina
González.
[https://doi.org/10.20868/UPM.thesis.83836](https://doi.org/10.20868/UPM.thesis.83836).

The current package is distributed under the BSD 3-Clause License
(see [LICENSE](scn_planning/LICENSE)).

See [package documentation](scn_planning/README.md) for geometry, configuration,
Docker/colcon development and tests, and Pixi package distribution. The interface definitions are provided
by [`scn_msgs`](../interfaces/scn_msgs) in SCN.
