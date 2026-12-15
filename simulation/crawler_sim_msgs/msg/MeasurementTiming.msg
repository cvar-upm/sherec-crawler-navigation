# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

# SIMULATOR TRUTH. Not available on the real robot.
# Timing chain of one measurement channel inside one gateway output.
uint64 gateway_seq       # = seq of the observable message
string channel           # gyro | accel | inclinometer | motor_{encoder,current,voltage}_{l,r}
uint64 measurement_id    # the measurement that was delivered
uint64 trigger_id        # the measurement whose frame triggered the message
bool fresh               # this channel's frame triggered the message
bool payload_stale       # gateway race: stamped for the new frame, content of the previous one
float64 t_s              # physical sampling time        [s, simulation time]
float64 t_r              # read out by the device MCU
float64 t_q              # queued for CAN transmission
float64 t_tx             # won arbitration, transmission start
float64 t_g              # received by the gateway
float64 t_stamp          # timestamp taken (CAN RX interrupt)
float64 t_out            # gateway emitted the message
float64 stamp            # reported gateway timestamp T_k
float64[] truth          # noise-free values at t_s
float64[] value          # reported values
