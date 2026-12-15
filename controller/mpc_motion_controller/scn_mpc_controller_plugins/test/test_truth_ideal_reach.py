#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause


import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from scn_msgs.msg import CrawlerMission, CrawlerTarget


class TruthIdealMissionTest(Node):
    def __init__(self, mode, target_x, target_y, timeout_s, via):
        super().__init__("mpc_truth_ideal_mission_test")

        self.mission_publisher = self.create_publisher(
            CrawlerMission, "/crawler/mission", 10)
        self.create_subscription(
            Odometry, "/truth/odom", self.odom_callback, 20)
        self.create_subscription(
            Twist, "/cmd_vel", self.command_callback, 20)

        self.mode_name = mode
        self.target_x = target_x
        self.target_y = target_y
        self.via = via
        self.position_tolerance = 0.025
        self.linear_velocity_tolerance = 0.012
        self.angular_velocity_tolerance = 0.02
        self.timeout_s = timeout_s

        self.latest_x = None
        self.latest_y = None
        self.latest_linear_velocity = 0.0
        self.latest_angular_velocity = 0.0
        self.saw_motion = False
        self.saw_expected_motion = False
        self.stable_cycles = 0
        self.mission_sent = False
        self.start_time = self.get_clock().now()

    def odom_callback(self, message):
        self.latest_x = message.pose.pose.position.x
        self.latest_y = message.pose.pose.position.y

        if not self.mission_sent:
            self.publish_mission()

    def publish_mission(self):
        mission = CrawlerMission()

        if self.mode_name == "backward":
            via_x, via_y = self.via
            mission.targets.append(self.make_target(
                via_x, via_y, backward=True))
            self.get_logger().info(
                f"Via target (forward): ({via_x:.3f}, {via_y:.3f})")

        mission.targets.append(self.make_target(
            self.target_x, self.target_y))

        self.mission_publisher.publish(mission)
        self.mission_sent = True
        self.get_logger().info(
            f"Published {self.mode_name.upper()} mission: "
            f"({self.target_x:.3f}, {self.target_y:.3f})"
        )

    @staticmethod
    def make_target(x, y, backward=False):
        target = CrawlerTarget()
        target.maneuver = 0
        target.backward = backward
        target.tool_state = 0
        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.orientation.w = 1.0
        return target

    def command_callback(self, message):
        self.latest_linear_velocity = message.linear.x
        self.latest_angular_velocity = message.angular.z

        if (
            abs(self.latest_linear_velocity) > 0.005
            or abs(self.latest_angular_velocity) > 0.005
        ):
            self.saw_motion = True

        if self.mode_name == "backward":
            self.saw_expected_motion |= self.latest_linear_velocity < -0.005
        else:
            self.saw_expected_motion |= self.latest_linear_velocity > 0.005

        if not self.saw_motion or self.latest_x is None:
            return

        distance = math.hypot(
            self.latest_x - self.target_x,
            self.latest_y - self.target_y,
        )

        at_target = (
            distance <= self.position_tolerance
            and abs(self.latest_linear_velocity)
            <= self.linear_velocity_tolerance
            and abs(self.latest_angular_velocity)
            <= self.angular_velocity_tolerance
        )

        if at_target:
            self.stable_cycles += 1
        else:
            self.stable_cycles = 0

    def finished(self):
        elapsed = (
            self.get_clock().now() - self.start_time
        ).nanoseconds / 1.0e9

        if self.stable_cycles >= 5 and self.saw_expected_motion:
            self.get_logger().info(
                "PASS: target reached and command stayed stopped"
            )
            return True, 0

        if elapsed >= self.timeout_s:
            distance = float("inf")
            if self.latest_x is not None:
                distance = math.hypot(
                    self.latest_x - self.target_x,
                    self.latest_y - self.target_y,
                )

            self.get_logger().error(
                f"FAIL: timeout={self.timeout_s:.1f}s "
                f"position=({self.latest_x}, {self.latest_y}) "
                f"distance={distance:.4f} "
                f"v={self.latest_linear_velocity:.4f} "
                f"w={self.latest_angular_velocity:.4f} "
                f"saw_motion={self.saw_motion} "
                f"saw_expected_motion={self.saw_expected_motion}"
            )
            return True, 1

        return False, 0


def main():
    parser = argparse.ArgumentParser(
        description="Run a Truth + ideal-interface MPC mission test."
    )
    parser.add_argument(
        "--mode",
        choices=["reach", "backward"],
        default="reach",
        help="mission target mode (default: reach)",
    )
    parser.add_argument(
        "--target-x",
        type=float,
        default=0.5,
        help="target x position in meters (default: 0.5)",
    )
    parser.add_argument(
        "--target-y",
        type=float,
        default=0.0,
        help="target y position in meters (default: 0.0)",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=15.0,
        help="test timeout in seconds (default: 15)",
    )
    parser.add_argument(
        "--via",
        type=float,
        nargs=2,
        metavar=("X", "Y"),
        help="backward mode: first target, reached forward; "
             "the robot then reverses to --target-x/--target-y",
    )
    args = parser.parse_args()

    if args.mode == "backward" and args.via is None:
        parser.error("--mode backward requires --via X Y")

    rclpy.init()
    node = TruthIdealMissionTest(
        args.mode,
        args.target_x,
        args.target_y,
        args.timeout,
        args.via,
    )
    exit_code = 1

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            done, exit_code = node.finished()
            if done:
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
