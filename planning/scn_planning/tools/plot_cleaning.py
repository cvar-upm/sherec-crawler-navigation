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
from scn_msgs.msg import CoverageRequest, CrawlerMission, CrawlerTarget


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--shape", choices=["rectangle", "triangle", "trapezoid"], default="trapezoid")
    parser.add_argument("--width", type=float, default=0.5)
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()
    if not math.isfinite(args.width) or args.width <= 0 or not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("width and timeout must be positive")
    points = {
        "rectangle": [(0, 0), (6, 0), (6, 3), (0, 3)],
        "triangle": [(0, 0), (4, 0), (0, 2)],
        "trapezoid": [(0, 0), (4, 0), (3, 2), (0, 2)],
    }[args.shape]
    rclpy.init()
    node = rclpy.create_node("cleaning_plotter")
    req = CoverageRequest()
    req.header.frame_id = "map"
    req.request_id = secrets.randbits(64)
    req.working_width = args.width
    req.area.points = [Point32(x=float(x), y=float(y), z=0.0) for x, y in points]
    responses = []

    def receive(msg):
        if msg.request_id == req.request_id:
            responses.append(msg)

    sub = node.create_subscription(CrawlerMission, "/cleaning/mission", receive, 10)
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
        if not result.targets:
            raise RuntimeError("Received an empty mission; check diagnostic topics")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    fig, ax = plt.subplots()
    lengths = {"Cleaning": 0.0, "Backward": 0.0, "Forward": 0.0}
    colors = {"Cleaning": "tab:green", "Backward": "tab:orange", "Forward": "tab:gray"}
    headings = []
    seen = set()
    for a, b in zip(result.targets, result.targets[1:]):
        p, q = a.pose.position, b.pose.position
        dx, dy = q.x - p.x, q.y - p.y
        length = math.hypot(dx, dy)
        if not length:
            continue
        kind = "Cleaning" if a.tool_state & CrawlerTarget.CLEANING else (
            "Backward" if a.backward else "Forward")
        lengths[kind] += length
        headings.append(math.atan2(dy, dx) + (math.pi if a.backward else 0))
        color = colors[kind]
        if kind == "Cleaning":
            nx, ny = -dy / length * args.width / 2, dx / length * args.width / 2
            ax.add_patch(Polygon([(p.x+nx,p.y+ny),(q.x+nx,q.y+ny),
                                  (q.x-nx,q.y-ny),(p.x-nx,p.y-ny)],
                                 closed=True, color=color, alpha=0.15))
        ax.plot([p.x,q.x], [p.y,q.y], color=color,
                linestyle="--" if a.backward else "-",
                label=kind if kind not in seen else None)
        seen.add(kind)
        ax.annotate("", xy=(p.x+0.58*dx,p.y+0.58*dy),
                    xytext=(p.x+0.42*dx,p.y+0.42*dy),
                    arrowprops=dict(arrowstyle="->", color=color))
    stops = 0
    for i, t in enumerate(result.targets):
        p = t.pose.position
        passing = bool(t.maneuver & CrawlerTarget.PASS)
        stops += not passing
        label = "PASS" if passing else "STOP"
        ax.plot(p.x,p.y, marker="o" if passing else "s", linestyle="none",
                markerfacecolor="white" if passing else "black", markeredgecolor="black",
                label=label if label not in seen else None)
        seen.add(label)
        ax.annotate(str(i+1), (p.x,p.y), xytext=(4,4), textcoords="offset points", fontsize=8)
    turns = [abs(math.remainder(b-a, 2*math.pi)) for a,b in zip(headings,headings[1:])]
    count = sum(bool(t.tool_state & CrawlerTarget.CLEANING) for t in result.targets[:-1])
    print(f"Request {result.request_id}: {count} lanes, {len(result.targets)} targets, {stops} stops")
    for kind, length in lengths.items():
        print(f"{kind}: {length:.3f} m")
    print(f"Total between targets: {sum(lengths.values()):.3f} m")
    print(f"Maximum heading change between segments: {math.degrees(max(turns, default=0)):.2f} deg")
    ax.add_patch(Polygon(points, closed=True, fill=False, linewidth=2, edgecolor="black"))
    ax.autoscale_view()
    ax.set_aspect("equal", adjustable="box")
    ax.set(xlabel="x [m]", ylabel="y [m]", title=f"Cleaning mission: {count} lanes")
    ax.grid(True)
    ax.legend()
    plt.show()


if __name__ == "__main__":
    main()
