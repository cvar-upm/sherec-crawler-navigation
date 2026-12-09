#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

"""Send one request to the BPE example and plot its actual response."""
import argparse
import math
import time
import secrets

import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
import rclpy
from geometry_msgs.msg import Point32
from scn_msgs.msg import CoverageRequest, CoverageLanesResult


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--shape", choices=["rectangle", "triangle", "trapezoid"], default="trapezoid")
    parser.add_argument("--width", type=float, default=0.5)
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()
    if not math.isfinite(args.width) or args.width <= 0 or args.timeout <= 0:
        parser.error("width and timeout must be positive")
    points = {
        "rectangle": [(0, 0), (6, 0), (6, 3), (0, 3)],
        "triangle": [(0, 0), (4, 0), (0, 2)],
        "trapezoid": [(0, 0), (4, 0), (3, 2), (0, 2)],
    }[args.shape]
    rclpy.init()
    node = rclpy.create_node("coverage_plotter")
    req = CoverageRequest()
    req.header.frame_id = "map"
    req.request_id = secrets.randbits(64)
    req.working_width = args.width
    req.area.points = [Point32(x=float(x), y=float(y), z=0.0) for x, y in points]
    responses = []

    def receive(msg):
        if msg.request_id == req.request_id:
            responses.append(msg)

    sub = node.create_subscription(CoverageLanesResult, "/coverage/lanes", receive, 10)
    pub = node.create_publisher(CoverageRequest, "/coverage/request", 10)
    try:
        deadline = time.monotonic() + args.timeout
        while (pub.get_subscription_count() == 0 or sub.get_publisher_count() == 0):
            if time.monotonic() >= deadline:
                raise RuntimeError("Planning boundaries not discovered; start BPE first")
            rclpy.spin_once(node, timeout_sec=0.1)
        req.header.stamp = node.get_clock().now().to_msg()
        pub.publish(req)
        deadline = time.monotonic() + args.timeout
        while not responses and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not responses:
            raise RuntimeError("Timed out waiting for matching request_id")
        result = responses[0]
        if result.status != CoverageLanesResult.SUCCESS:
            raise RuntimeError(f"Planning failed: status {result.status}")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    fig, ax = plt.subplots()
    for i, lane in enumerate(result.lanes):
        a, b = lane.start, lane.end
        length = math.hypot(b.x-a.x, b.y-a.y)
        nx, ny = -(b.y-a.y)/length*args.width/2, (b.x-a.x)/length*args.width/2
        ax.add_patch(Polygon([(a.x+nx,a.y+ny),(b.x+nx,b.y+ny),
                              (b.x-nx,b.y-ny),(a.x-nx,a.y-ny)],
                             closed=True, alpha=0.18))
        ax.plot([a.x,b.x],[a.y,b.y], marker=".")
        ax.text((a.x+b.x)/2,(a.y+b.y)/2,str(i+1))
    ax.add_patch(Polygon(points, closed=True, fill=False, linewidth=2, edgecolor="black"))
    ax.autoscale_view()
    ax.set_aspect("equal", adjustable="box")
    ax.set(xlabel="x [m]", ylabel="y [m]", title=f"{len(result.lanes)} coverage lanes")
    ax.grid(True)
    plt.show()


if __name__ == "__main__":
    main()
