# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

std_msgs/Header header

# Direct observation of a single motor, without odometry or integration.
# An observation is emitted when a change in ticks or RPM is detected.
uint32 motor_id               # Gateway motor ID (1 or 2)
uint64 gateway_timestamp_ms   # Gateway time since boot; not necessarily sample time
int32 raw_ticks               # Encoder counter as represented in protobuf

float64 ticks_to_rads         # rad; direct conversion, no overflow correction
float64 ticks_to_meters       # m; physical conversion parameters applied
float64 angular_velocity      # rad/s; RPM converted to SI
float64 linear_velocity       # m/s; physical conversion parameters applied

int32 current_d               # Filtered current (mA)
int32 current_q               # Raw current (mA)
int32 power_voltage           # Power supply voltage (mV)
int32 logic_voltage           # Logic supply voltage (mV)

## Original proto message.

# message MotorState {
#  uint32 motor_id = 1;  // 1 or 2
#
#  // Position/velocity
#  int32 position = 2;       // Encoder counts (ticks)
#  int32 velocity_rpm = 3;   // Current velocity (RPM)
#  int32 target_position = 4;
#  int32 target_velocity = 5;
#
#  // Currents (mA)
#  int32 current_d = 6;      // Filtered current (mA)
#  int32 current_q = 7;      // Raw current (mA)
#
#  // Temperatures (°C)
#  int32 coil_temp = 8;           // Motor coil temperature
#  int32 board_temp = 9;          // Controller board temperature
#
#  // Voltages (mV)
#  int32 power_voltage = 13;      // Power supply voltage (mV)
#  int32 logic_voltage = 14;      // Logic supply voltage (mV)

#  // Status flags
#  uint32 status_word = 10;  // CANopen status word
#  uint32 error_code = 11;
#
#  // Gear protection state
#  GearProtectionState gear_state = 12;
#}
