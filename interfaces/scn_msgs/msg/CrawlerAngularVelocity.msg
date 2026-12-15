# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

std_msgs/Header header
# Direct BMI088 gyroscope observation, converted to SI.
uint64 gateway_timestamp_ms   # Gateway time since boot; not necessarily sample time
float64 x                     # rad/s
float64 y                     # rad/s
float64 z                     # rad/s
