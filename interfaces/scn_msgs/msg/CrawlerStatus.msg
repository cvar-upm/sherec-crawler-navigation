# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

# Last known communication and control-session status.
# 'logged_in' reflects the last confirmed state, not guaranteed current authority.
builtin_interfaces/Time stamp
bool connected
bool receiver_running
bool subscriptions_ready
bool logged_in
uint32 session_timeout_ms
uint32 applied_max_rpm
uint32 last_error_code
uint64 received_messages
