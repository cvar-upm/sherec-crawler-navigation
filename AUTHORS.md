<!-- SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM -->
<!-- SPDX-License-Identifier: BSD-3-Clause -->

# Authors and contributions

SHEREC Crawler Navigation (SCN) was developed at the Universidad Politécnica
de Madrid (UPM), in the Computer Vision and Aerial Robotics research group
(CVAR-UPM). The authorship of the software is documented below by component,
including contributions to earlier implementations that formed the basis of
the current system.

## Component authorship

| Component | ROS 2 packages | Authors |
| --- | --- | --- |
| Interfaces | `scn_msgs` | Santiago Tapia-Fernández; Julián Camilo Giraldo Castro; Guanliang Li |
| Mission and coverage planning | `scn_planning` | Santiago Tapia-Fernández; Pedro Espinosa Angulo |
| FSM motion control and odometry | `crawler_motion_controller`, `crawler_odometry` | Santiago Tapia-Fernández; Pedro Espinosa Angulo; Irene Fernández Albares |
| MPC motion control | `crawler_mpc_controller`, `crawler_mpc_controller_plugins` | Guanliang Li |
| State estimation | `crawler_estimator_bringup`, `crawler_estimator_core`, `crawler_estimator_evaluation`, `crawler_estimator_learning`, `crawler_estimator_msgs`, `crawler_estimator_plugins` | Guanliang Li |
| Visual localization | `hkkn_aruco_detection`, `hkkn_aruco_plugins` | Iván Clemente Alvarez del Río; Julián Camilo Giraldo Castro |
| Simulation | `crawler_rviz_plugins`, `crawler_sim_core`, `crawler_sim_msgs`, `crawler_sim_ros` | Guanliang Li |

## Contributions and development history

- **Iván Clemente Alvarez del Río** — original Python implementation of the
  ArUco-based visual localization components.
- **Pedro Espinosa Angulo** — development and adaptation of the preceding
  Python planner for SHEREC, and contributions to earlier motion control
  and odometry implementations.
- **Irene Fernández Albares** — contributions to preceding motion control
  and odometry developments.
- **Julián Camilo Giraldo Castro** — SCN interfaces, C++ implementation of
  the ArUco-based visual localization components and BPE integration.

See the individual component READMEs for additional details.
- **Guanliang Li** — SCN interfaces, MPC motion control, state estimation,
  and simulation.
- **Santiago Tapia-Fernández** — SCN interfaces, design and implementation of
  the current planning, FSM motion control and odometry components, and
  integration with the Block Plugin Engine (BPE).

## Scientific background

The planning component takes earlier SHEREC development and the research of
**Marco Andrés Luna Aguirre** as functional and scientific references.
The current C++20 geometric planning algorithm was implemented independently.
See [planning/README.md](planning/README.md) for the development history.

Luna Aguirre, M. A. (2024). *Planificación de Rutas de Cobertura de Área y Gestión
Dinámica de Misiones para Sistemas Multi-UAV*. Doctoral thesis, Universidad
Politécnica de Madrid. Supervisors: Pascual Campoy Cervera and Martín Molina
González.
[https://doi.org/10.20868/UPM.thesis.83836](https://doi.org/10.20868/UPM.thesis.83836).

SCN uses the [Block Plugin Engine (BPE)](https://github.com/cvar-upm/blockpluginengine)
as its execution and integration framework.

## Maintainers

- CVAR-UPM — gi.cvar@upm.es
- CVAR-UPM (Development Team) — cvar.upm3@gmail.com
- Santiago Tapia-Fernández — santiago.tapia@upm.es

For the software citation metadata, see [CITATION.cff](CITATION.cff).
