# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

# Direct accelerometer observation (BMI088 or SCL3300), converted to SI.
std_msgs/Header header
# Published independently for each source and subscribed stream.
uint64 gateway_timestamp_ms   # Gateway time since boot; not necessarily sample time
float64 x               # m/s^2
float64 y               # m/s^2
float64 z               # m/s^2
