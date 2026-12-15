# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

# SIMULATOR TRUTH. Continuous slip quantities and derived labels. Index 0 = left, 1 = right.
std_msgs/Header header
float64[2] track_speed      # belt speed relative to body [m/s]
float64[2] ground_speed     # hull-relative longitudinal speed at the track centre line [m/s]
float64[2] slip_velocity    # track_speed - ground_speed [m/s]
float64[2] slip_ratio
float64[2] normal_load      # [N]
float64[2] motor_current    # [A]
float64[2] friction_force_x # hull -> track, body frame [N]
float64[2] friction_force_y
float64 normal_total        # adhesion + gravity normal component [N]
bool[2] track_slip
bool lateral_slip
bool sliding                # body moves while tracks are (nearly) still
bool detached
