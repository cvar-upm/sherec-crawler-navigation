# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause

"""Random timing configurations and motions (simulator overlays)."""

# CAN ids of the simulated devices (crawler_sim_core default.yaml) and the motor heartbeats.
DEVICE_IDS = {0x190, 0x290, 0x1A0, 0x2A0, 0x181, 0x281, 0x381, 0x182, 0x282, 0x382, 0x701, 0x702}
def frame_bits(dlc):
    return 55 + 10 * dlc  # about, with stuffing


def background_load(bus):
    """Share of the bus taken by its background frames."""
    return sum(frame_bits(b["dlc"]) / bus["bitrate"] / b["period"] for b in bus["background"])


def uniform(rng, bounds):
    return float(rng.uniform(bounds[0], bounds[1]))


def timing_overlay(rng, spec):
    """Simulator overlay of a random timing: CAN bus, background frames, device latencies. A share of the
    configurations is drawn from the high-load regime (spec["high_load"])."""
    high = spec.get("high_load")
    load_bounds = [0.0, spec.get("max_background_load", 1.0)]
    ids = spec["background_id"]
    if high and rng.random() < high["probability"]:
        spec = {**spec, "bitrate": high["bitrate"], "background_frames": high["background_frames"]}
        load_bounds = high["background_load"]
        if rng.random() < high.get("high_priority", 0.0):
            ids = [ids[0], min(DEVICE_IDS)]  # the background wins every arbitration
    background = [
        {"name": "hb_motor_l", "id": 0x701, "dlc": 1, "period": 1.0, "phase": 0.1},
        {"name": "hb_motor_r", "id": 0x702, "dlc": 1, "period": 1.0, "phase": 0.2},
    ]
    bitrate = int(rng.choice(spec["bitrate"]))
    frames = int(rng.integers(spec["background_frames"][0], spec["background_frames"][1] + 1))
    free = [i for i in range(ids[0], ids[1]) if i not in DEVICE_IDS]
    while True:
        periods = [uniform(rng, spec["background_period"]) for _ in range(frames)]
        if load_bounds[0] <= sum(frame_bits(8) / bitrate / p for p in periods) <= load_bounds[1]:
            break
    for i, (frame_id, period) in enumerate(zip(rng.choice(free, size=frames, replace=False), periods)):
        background.append({"name": f"load_{i + 1}", "id": int(frame_id), "dlc": 8,
                           "period": round(period, 4), "phase": round(float(rng.uniform(0.0, period)), 4)})
    delays = spec["imu_first_frame_delay_ticks"]
    return {
        "communication": {"mode": "can", "can_bus": {"bitrate": bitrate, "background": background}},
        "sensors": {
            "imu": {"first_frame_delay_ticks": delays[int(rng.integers(len(delays)))]},
            "inclinometer": {"readout": {"latency": uniform(rng, spec["inclinometer_readout_latency"]),
                                         "jitter": uniform(rng, spec["inclinometer_readout_jitter"])}},
            "motors": {"common": {"tx_latency": uniform(rng, spec["motor_tx_latency"]),
                                  "tx_jitter": uniform(rng, spec["motor_tx_jitter"])}},
        },
    }


def motion_overlay(rng, spec, duration):
    """Random command profile: straight segments both ways, turns either side, pauses."""
    motion = spec["motion"]
    segments = [{"pause": 1.0}]
    for _ in range(int(rng.integers(motion["segments"][0], motion["segments"][1] + 1))):
        kind = rng.choice(["forward", "turn", "pause"], p=[0.5, 0.3, 0.2])
        if kind == "forward":
            distance = uniform(rng, motion["forward_distance"]) * (1 if rng.random() < 0.6 else -1)
            segments.append({"forward": round(distance, 3), "v": round(uniform(rng, motion["forward_speed"]), 3)})
        elif kind == "turn":
            angle = uniform(rng, motion["turn_angle"]) * (1 if rng.random() < 0.5 else -1)
            segments.append({"turn": round(angle, 1), "w": round(uniform(rng, motion["turn_rate"]), 3)})
        else:
            segments.append({"pause": round(uniform(rng, motion["pause"]), 2)})
    return {"simulation": {"duration": float(duration)}, "command": {"loop": True, "segments": segments}}


def merge(*overlays):
    """Overlays merged key by key (maps), later ones win."""
    result = {}
    for overlay in overlays:
        for key, value in overlay.items():
            if isinstance(value, dict) and isinstance(result.get(key), dict):
                result[key] = merge(result[key], value)
            else:
                result[key] = value
    return result


GRAVITY = 9.81


def physics_overlay(rng, spec):
    """Simulator overlay of a random robot and hull from the dimensionless groups of spec (config/physics.yaml),
    and the sampled context. Draws again until the robot can hold on the plate, also sideways, and can turn in
    place (the motors overcome the sideways friction)."""
    robot, surface = spec["robot"], spec["surface"]
    while True:
        mass = uniform(rng, robot["mass"])
        lateral = uniform(rng, robot["lateral_friction_ratio"])
        margin = uniform(rng, surface["traction_margin"])
        static_ratio = uniform(rng, surface["static_ratio"])
        turn_margin = 2.0 * robot["motor_force"] / (lateral * margin * mass * GRAVITY)
        if (min(static_ratio * margin, lateral * static_ratio * margin) >= surface["min_hold_margin"] and
                turn_margin >= robot["min_turn_margin"]):
            break
    mu_kinetic = uniform(rng, surface["mu_kinetic"])
    adhesion = margin * mass * GRAVITY / mu_kinetic
    separation = robot["track_separation"]
    contact_length = uniform(rng, robot["contact_length_ratio"]) * separation
    efficiency = uniform(rng, robot["gear_efficiency"])
    overlay = {
        "robot": {"mass": round(mass, 3), "inertia_zz": round(0.43 * mass / 15.0, 4),
                  "track_separation": separation, "track_contact_length": round(contact_length, 4)},
        "contact": {"adhesion_force": round(adhesion, 1), "lateral_friction_ratio": round(lateral, 4)},
        "motor": {"gear_efficiency": round(efficiency, 4)},
        "surface": {"contact": {"mu_static": round(static_ratio * mu_kinetic, 4), "mu_kinetic": round(mu_kinetic, 4),
                                "adhesion_scale": 1.0}, "patches": []},
    }
    patches = spec.get("patches")
    patch_margins = []
    if patches and rng.random() < patches["probability"]:
        for i in range(int(rng.integers(patches["count"][0], patches["count"][1] + 1))):
            patch_margin = uniform(rng, patches["margin"])
            patch_margins.append(round(patch_margin, 3))
            overlay["surface"]["patches"].append({
                "name": f"patch_{i + 1}", "shape": "rect",
                "center": [round(uniform(rng, patches["center"][0]), 3), round(uniform(rng, patches["center"][1]), 3)],
                "size": [round(uniform(rng, patches["size"][0]), 3), round(uniform(rng, patches["size"][1]), 3)],
                "mu_static": round(static_ratio * mu_kinetic, 4), "mu_kinetic": round(mu_kinetic, 4),
                "adhesion_scale": round(patch_margin / margin, 4)})
    context = {"mass": mass, "traction_margin": margin, "lateral_margin": lateral * margin, "turn_margin": turn_margin,
               "static_ratio": static_ratio, "lateral_friction_ratio": lateral,
               "gear_efficiency": efficiency, "contact_length_ratio": contact_length / separation,
               "mu_kinetic": mu_kinetic, "adhesion_force": adhesion, "patch_margins": patch_margins}
    return overlay, context
