# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

# Latest messages of one motor (crawler_msgs/CrawlerMotor), oldest first.
uint64 last_index                        # running number of the newest one
scn_msgs/CrawlerMotor[] samples
uint64[] receive_time_ns                 # host monotonic clock
