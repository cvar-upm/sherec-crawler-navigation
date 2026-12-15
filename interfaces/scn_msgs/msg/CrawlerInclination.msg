# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

std_msgs/Header header

# Direct SCL3300 tilt observation, converted to SI.
uint64 gateway_timestamp_ms   # Gateway time since boot; not necessarily sample time

float64 x                     # rad
float64 y                     # rad
float64 z                     # rad
