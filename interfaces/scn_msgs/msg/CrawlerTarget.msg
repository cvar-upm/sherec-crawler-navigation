# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

# Definition of a target point and movement

# Maneuver flags
uint8 PASS=1

# Tool state flags
uint8 CUTTING=1
uint8 CLEANING=2

# Behavior when reaching the target
uint8 maneuver

# State for the outgoing segment
bool backward
uint8 tool_state

geometry_msgs/Pose pose
