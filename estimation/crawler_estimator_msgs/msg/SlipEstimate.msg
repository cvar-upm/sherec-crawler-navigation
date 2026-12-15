# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

# Slip of both tracks: slip velocity = track speed - ground speed [m/s].

uint8 SOURCE_NONE = 0
uint8 SOURCE_GYRO_YAW = 1          # detector, yaw channel
uint8 SOURCE_ACCELEROMETER = 2     # detector, acceleration channel
uint8 SOURCE_ORACLE_LABELS = 3     # offline only
uint8 SOURCE_ORACLE_VELOCITY = 4   # offline only
uint8 SOURCE_FILTER = 5            # slip filter

builtin_interfaces/Time stamp

float64 left_probability
float64 right_probability
float64 left_velocity_mean         # [m/s]
float64 right_velocity_mean
float64 left_velocity_variance     # [(m/s)^2]
float64 right_velocity_variance

uint8 source
