# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

# State estimator diagnostics.

std_msgs/Header header

# Slip estimate of the latest encoder update.
SlipEstimate slip

# Slip detector channels (NaN if none).
float64 slip_yaw_residual              # [rad/s]
float64 slip_accel_sigma

# Measurement statistics per kind.
string[] measurement_kinds
uint64[] received
uint64[] duplicates
uint64[] out_of_order
uint64[] missed
uint64[] invalid
uint64 held_motor_updates
uint64 hold_current_pauses

# Pipeline statistics.
uint64 skipped
uint64 gated_specific_force
uint64 gated_imu_specific_force
uint64 slip_left_updates
uint64 slip_right_updates
uint64 dropped_for_slip

geometry_msgs/Vector3 imu_accel_bias   # [m/s^2] body frame

# Contact context from turning (NaN before any turning) and the turn slide in use.
float64 context_turn_ratio              # yaw rate * geometric B / (v_R - v_L)
float64 context_turning_current         # differential current * force per current * efficiency / (m g)
float64 context_turning_time            # [s] effective turning behind the estimates
bool context_out_of_range               # outside the trained ranges (clamped)
float64 turn_slide_along                # [m/rad]
float64 turn_slide_across               # [m/rad]

# Timing: delay model and fixed lag.
uint64 too_old                          # measurements older than the backend can apply
uint64 repeated                         # samples applied before
uint64 delay_predictions                # by the delay model
uint64 delay_lattice                    # of them conditioned on the sampling lattice
uint64 delay_encoder_clock              # of them on the encoder clock
float64 delay_hypotheses_mean           # hypotheses per delay PDF
float64 delay_probability_beyond_lag    # summed over the measurements
float64[] time_offsets                  # [s] inclinometer, left motor, right motor vs the IMU; empty if none
float64[] time_offset_std               # [s]
float64 update_time_mean                # [s] of the pipeline updates of this block
float64 update_time_max                 # [s]
