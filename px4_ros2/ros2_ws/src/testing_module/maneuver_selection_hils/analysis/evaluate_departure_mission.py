"""Evaluate the diverging-departure flight from simultaneous Gazebo model poses."""

import argparse
import json
import re
from decimal import Decimal
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from compare_leader_follower import ALONG, PAIRS, SIDES, load
from evaluate_leader_follower_orbit import (
    COLORS,
    NAMES,
    first_sustained,
    save,
    write_csv,
)
from evaluate_three_lap_mission import nose
from matplotlib.patches import Circle

GUIDANCE = "leader_follower_departure"
HZ = 20
TOL = 10.0
LOG_EVENT = re.compile(r"^\[[^\]]+\] \[([\d.]+)\].*?\[(Formation|Preflight)\] (.*)$", re.MULTILINE)
ROUTE = re.compile(
    r"route=(\w+) origin=([-\d.]+),([-\d.]+) course=([-\d.]+) "
    r"straight=([\d.]+) curve=([\d.]+) amplitude=([\d.]+) radius=([\d.]+)"
)


def scalar(value):
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value).__name__)


def read_events(logs, raw, time):
    events = []
    geometry = None
    wall = raw["receive_wall_ns"]
    for vehicle, log in enumerate(logs):
        for stamp, source, description in LOG_EVENT.findall(log):
            ns = int(Decimal(stamp) * 10**9)
            if ns < wall[0] or ns > wall[-1]:
                continue
            event = None
            if source == "Preflight":
                if description.startswith(("fixed-wing transition complete", "천이 완료")):
                    event = "fixed_wing"
                if description.startswith(("stabilization complete", "안정화 완료")):
                    event = "stabilized"
            elif description.startswith("mission "):
                event = description.split("=", 1)[-1]
                if "lap=" in description:
                    event = "lap_" + event
            elif description.startswith("route="):
                record = ROUTE.fullmatch(description)
                if not record:
                    raise ValueError(description)
                event = record[1]
                geometry = list(map(float, record.groups()[1:]))
            elif description.startswith("cruise complete"):
                event = "pursuit"
            elif description.startswith("formation complete received"):
                event = "hold_received"
            elif description.startswith("orbit command handoff avoidance"):
                event = "avoidance"
            if event:
                events.append(
                    {"vehicle": vehicle, "event": event, "t_s": float(np.interp(ns, wall, time))}
                )
    return sorted(events, key=lambda r: r["t_s"]), geometry


def analyze_departure(run):
    logs = [(run / f"guidance_{i}.log").read_text(errors="replace") for i in range(5)]
    shadow = "enabled=1 shadow_only=1 " in logs[0]
    time, pos, _ = load(run, shadow, GUIDANCE)
    raw = np.genfromtxt(run / "gazebo_truth.csv", delimiter=",", names=True)[: len(time)]
    case = json.loads((run / "initial_layout/case.json").read_text())
    events, geometry = read_events(logs, raw, time)

    def event(name, vehicle=0):
        matches = [r["t_s"] for r in events if r["vehicle"] == vehicle and r["event"] == name]
        if not matches:
            raise ValueError(f"{run}: aircraft {vehicle}, missing {name}")
        return matches[0]

    start_orbit = event("acquire_orbit")
    join, hold, straight, curve, orbit = map(
        event, ("join", "hold", "straight", "s_curve", "large_orbit")
    )
    end = np.floor(time[-1] * HZ) / HZ
    if not 0 < start_orbit < join < hold <= straight < curve < orbit < end:
        raise ValueError("Incomplete mission sequence")
    grid = np.arange(round(end * HZ) + 1) / HZ
    tracks = np.array([[np.interp(grid, time, series) for series in p.T] for p in pos]).transpose(
        0, 2, 1
    )
    yaw = np.array(
        [np.interp(grid, time, np.unwrap(raw[f"nose_yaw_enu_rad{i}"])) for i in range(5)]
    )
    if not np.isfinite(tracks).all() or not np.isfinite(yaw).all():
        raise ValueError("Missing pose or body yaw")
    gap = np.diff(time[time >= -0.25]).max()
    if gap > 0.30:
        raise ValueError(f"{gap:.3f} s truth gap prevents continuous assessment")
    leader = tracks[0, :, :2]
    velocity = np.gradient(leader, grid, axis=0)
    speed = np.linalg.norm(velocity, axis=1)
    if speed.min() < 1.0:
        raise ValueError("Missing fixed-wing speed")
    f = velocity / speed[:, None]
    right = np.stack([-f[:, 1], f[:, 0]], axis=1)
    slots = leader + ALONG[:, None, None] * (
        f[None, :, :] + SIDES[:, None, None] * right[None, :, :]
    )
    error = np.linalg.norm(tracks[1:, :, :2] - slots, axis=2)
    fits = error.max(axis=0) <= TOL
    distances = np.array([np.linalg.norm(tracks[a] - tracks[b], axis=1) for a, b in PAIRS])
    hdist = np.array(
        [np.linalg.norm(tracks[a, :, :2] - tracks[b, :, :2], axis=1) for a, b in PAIRS]
    )
    purs = np.array([event("pursuit", i) for i in range(1, 5)])
    ack = np.array([event("hold_received", i) for i in range(1, 5)])
    fw = np.array([event("fixed_wing", i) for i in range(5)])
    stable = np.array([event("stabilized", i) for i in range(5)])
    laptimes = np.array([event(f"lap_{i}") for i in range(1, 4)])
    orbit_config = re.search(r"\[Formation\] orbit N=([-\d.]+) E=([-\d.]+) R=([\d.]+)", logs[0])
    if not orbit_config:
        raise ValueError("Missing initial orbit configuration")
    nc, ec, initial_radius = map(float, orbit_config.groups())
    bearing = np.unwrap(np.arctan2(leader[:, 1] - ec, leader[:, 0] - nc))
    captures = [r["t_s"] for r in events if r["event"] == "count_laps" and r["vehicle"] == 0]
    turns = []
    for t in laptimes:
        bout = max(c for c in captures if c < t)
        turns.append(
            (np.interp(t, grid, bearing) - np.interp(bout, grid, bearing)) / (2 * np.pi)
            + sum(laptimes < bout)
        )
    # Source of axes is the commanded exit tangent. Anchor to the simulator pose at
    # the same time so Gazebo's map scale is not counted as a formation or route offset.
    _, _, course, length, curve_length, amplitude, radius = geometry
    frame_f = np.array([np.cos(course), np.sin(course)])
    frame_r = np.array([-np.sin(course), np.cos(course)])
    origin = np.array([np.interp(straight, grid, axis) for axis in leader.T])
    delta = tracks[:, :, :2] - origin
    along = delta @ frame_f
    lateral = delta @ frame_r
    orbit_bearing = np.unwrap(np.arctan2(lateral[0] - radius, along[0] - length - curve_length))
    large_turns = (orbit_bearing[-1] - np.interp(orbit, grid, orbit_bearing)) / (2 * np.pi)
    after = grid >= max(purs)
    entered = first_sustained(grid[after], fits[after])
    st = grid >= hold
    start_idx = np.searchsorted(grid, start_orbit) - 1
    pair_growth = hdist[:, start_idx] - hdist[:, 0]
    courses = np.asarray(case["courses_rad"])
    headings = np.stack([np.cos(courses), np.sin(courses)], axis=1)
    outward = ((tracks[:, start_idx, :2] - tracks[:, 0, :2]) * headings).sum(axis=1)
    regions = [
        ("outward", 0, start_orbit),
        ("waiting_for_laps", start_orbit, join),
        ("rendezvous", join, hold),
        ("straight", straight, curve),
        ("s_curve", curve, orbit),
        ("large_orbit", orbit, end),
    ]
    phase_metrics = []
    for name, lo, hi in regions:
        m = (grid >= lo) & ((grid <= hi) if name == "large_orbit" else (grid < hi))
        worst_vehicle, worst_index = np.unravel_index(np.argmax(error[:, m]), error[:, m].shape)
        phase_metrics.append(
            {
                "phase": name,
                "start_s": lo,
                "end_s": hi,
                "duration_s": hi - lo,
                "mean_slot_error_m": error[:, m].mean(),
                "max_slot_error_m": error[:, m].max(),
                "worst_follower": int(worst_vehicle + 1),
                "worst_time_s": grid[m][worst_index],
                "any_outside_tolerance_s": np.count_nonzero(~fits[m]) / HZ,
                "all_four_within_10m_percent": 100 * fits[m].mean(),
                "min_3d_separation_m": distances[:, m].min(),
                "avoidance_handoffs": sum(
                    r["event"] == "avoidance" and lo <= r["t_s"] < hi for r in events
                ),
            }
        )
    pair, when = np.unravel_index(np.argmin(distances), distances.shape)
    sc = (grid >= curve) & (grid < orbit)
    radial = np.hypot(along[0] - (length + curve_length), lateral[0] - radius)
    in_large = grid >= orbit
    in_straight = (grid >= straight) & (grid < curve)
    before_signal = (grid >= hold - 10.0) & (grid <= hold)
    before_ok = bool(fits[before_signal].all())
    summary = {
        "seed": case["seed"],
        "policy": "shadow" if shadow else "avoidance",
        "duration_s": end,
        "max_truth_gap_s": gap,
        "last_fw_transition_s": fw.max(),
        "last_stabilized_s": stable.max(),
        "initial_orbit_command_s": start_orbit,
        "departure_pair_growth_m": pair_growth.tolist(),
        "min_departure_pair_growth_m": pair_growth.min(),
        "outward_displacement_m": outward.tolist(),
        "measured_turns_at_release": turns,
        "release_s": join,
        "first_pursuit_s": min(purs),
        "last_pursuit_s": max(purs),
        "physics_confirmed_s": None if entered is None else entered + 10,
        "complete_signal_s": hold,
        "physics_confirmation_minus_signal_s": None if entered is None else entered + 10 - hold,
        "all_within_tolerance_10s_before_signal": before_ok,
        "worst_error_10s_before_signal_m": error[:, before_signal].max(),
        "all_followers_received_s": max(ack),
        "straight_start_s": straight,
        "s_curve_start_s": curve,
        "large_orbit_start_s": orbit,
        "large_orbit_turns": large_turns,
        "straight_length_m": length,
        "curve_length_m": curve_length,
        "measured_straight_advance_m": np.interp(curve, grid, along[0]),
        "measured_straight_max_cross_track_m": np.abs(lateral[0, in_straight]).max(),
        "initial_orbit_radius_m": initial_radius,
        "large_orbit_radius_m": radius,
        "s_curve_lateral_range_m": [lateral[0, sc].min(), lateral[0, sc].max()],
        "large_orbit_mean_radius_m": radial[in_large].mean(),
        "post_signal_mean_slot_error_m": error[:, st].mean(),
        "post_signal_max_slot_error_m": error[:, st].max(),
        "post_signal_all_four_within_10m_percent": 100 * fits[st].mean(),
        "min_3d_separation_m": distances[pair, when],
        "closest_pair": list(PAIRS[pair]),
        "closest_time_s": grid[when],
        "avoidance_commands": sum(r["event"] == "avoidance" for r in events),
    }
    summary["observed_all_route_stages"] = True
    checks = {
        "all_stabilized_before_orbit": stable.max() <= start_orbit,
        "all_five_disperse": np.all(pair_growth > 0) and np.all(outward > 0),
        "three_physical_laps": np.allclose(turns, [1, 2, 3], atol=0.03),
        "join_after_release": min(purs) >= join - 0.15,
        "completion_received_by_all_four": min(ack) >= hold - 0.15,
        "four_slots_in_tolerance_for_10s_at_signal": before_ok,
        "ten_seconds_observed_independently": entered is not None,
        "s_curve_both_lobes": lateral[0, sc].min() < -0.4 * amplitude
        and lateral[0, sc].max() > 0.4 * amplitude,
        "one_full_large_orbit": large_turns >= 1.0,
    }
    summary["checks"] = {key: bool(value) for key, value in checks.items()}
    summary["sequence_verified"] = all(checks.values())
    summary["formation_maintained_every_sample"] = bool(fits[st].all())
    return {
        "summary": summary,
        "metrics": phase_metrics,
        "events": events,
        "time": time,
        "pos": pos,
        "grid": grid,
        "tracks": tracks,
        "yaw": yaw,
        "error": error,
        "forward": f,
        "right": right,
        "along": along,
        "lateral": lateral,
        "course": course,
        "length": length,
        "curve_length": curve_length,
        "amplitude": amplitude,
        "radius": radius,
        "case": case,
    }


def draw_flight(res, output):
    grid, tracks, yaw = res["grid"], res["tracks"], res["yaw"]
    row = res["summary"]
    fig, axes = plt.subplots(2, 2, figsize=(13, 8.6), layout="constrained")
    whole, depart, route, relative = axes.flat
    ii = np.searchsorted(grid, row["initial_orbit_command_s"])
    release_i = np.searchsorted(grid, row["release_s"])
    crop = res["time"] <= row["initial_orbit_command_s"]
    for i, (name, color) in enumerate(zip(NAMES, COLORS)):
        path = res["pos"][i]
        whole.plot(path[:, 1] / 1000, path[:, 0] / 1000, c=color, lw=1.25, label=name)
        n, e = tracks[i, release_i, :2]
        nose(whole, e / 1000, n / 1000, yaw[i, release_i], color, 120)
        depart.plot(path[crop, 1], path[crop, 0], c=color, lw=1.6, label=name)
        x, y = res["case"]["east_north_m"][i]
        depart.plot(x, y, "o", mfc="white", mec=color, ms=5)
        pose = tracks[i, ii]
        nose(depart, pose[1], pose[0], yaw[i, ii], color, 130)
    whole.plot([], [], marker=">", color=".3", ls="", label="At join signal")
    depart.plot([], [], "o", mfc="white", mec=".3", label="Spawn")
    whole.set(xlabel="East (km)", ylabel="North (km)")
    depart.set(xlabel="East (m)", ylabel="North (m)")
    # The lower map uses local axes along and to the right of the tangent at release.
    # Geometrical right is drawn down; matrix (right, forward) would put forward up.
    length, curve_length, amp, radius = [
        res[k] for k in ("length", "curve_length", "amplitude", "radius")
    ]
    u = np.linspace(0, 2 * np.pi, 240)
    x = np.linspace(length, length + curve_length, len(u))
    y = amp * (0.5 * np.sin(u) - 0.25 * np.sin(2 * u))
    route.plot([0, length], [0, 0], "--", c=".60", lw=1.3, label="Leader reference")
    route.plot(x, -y, "--", c=".60", lw=1.3)
    route.plot(
        length + curve_length + radius * np.cos(u),
        -radius - radius * np.sin(u),
        "--",
        c=".6",
        lw=1.3,
    )
    m = grid >= row["straight_start_s"]
    for i, (name, color) in enumerate(zip(NAMES, COLORS)):
        route.plot(res["along"][i, m], -res["lateral"][i, m], c=color, lw=1.12, label=name)
        # ENU yaw increases counterclockwise, as does the map bearing relative to the route.
        nose(
            route,
            res["along"][i, -1],
            -res["lateral"][i, -1],
            yaw[i, -1] - (np.pi / 2 - res["course"]),
            color,
            112,
        )
    route.set(xlabel="Along exit course (m)", ylabel="Left of exit course (m)")
    # A fixed time in the last complete orbit gives simultaneous measured positions.
    fv, rv = res["forward"][-1], res["right"][-1]
    rel = tracks[:, -1, :2] - tracks[0, -1, :2]
    for sign in (1, -1):
        relative.plot([0, sign * ALONG[-1]], [0, ALONG[-1]], ls="--", color=".74", lw=1)
    for j in range(4):
        relative.add_patch(
            Circle(
                (SIDES[j] * ALONG[j], ALONG[j]),
                TOL,
                fill=False,
                ec=".55",
                lw=1.1,
                label="10 m slot tolerance" if j == 0 else None,
            )
        )
    for i, (name, color) in enumerate(zip(NAMES, COLORS)):
        body = np.array([np.sin(yaw[i, -1]), np.cos(yaw[i, -1])])
        nose(relative, rel[i] @ rv, rel[i] @ fv, np.arctan2(body @ fv, body @ rv), color, 265)
    relative.plot(
        [], [], marker="^", ms=7, color=".3", ls="", label=f"Aircraft at {int(grid[-1])} s"
    )
    relative.set(
        xlabel="Right of leader (m)",
        ylabel="Forward of leader (m)",
        xlim=(-100, 100),
        ylim=(-30, 100),
    )
    for ax in axes.flat:
        ax.set_aspect("equal", adjustable="box")
        ax.grid(alpha=0.20)
        ax.legend(loc="best", ncol=2 if ax is not relative else 1, fontsize=8, framealpha=0.94)
    save(fig, output / "flight_tracks")


def draw_errors(res, output):
    s = res["summary"]
    grid = res["grid"]
    e = res["error"]
    fig, axes = plt.subplots(2, 1, figsize=(10.2, 6.3), layout="constrained")
    windows = [grid >= s["release_s"], grid >= s["straight_start_s"]]
    for ax, mask in zip(axes, windows):
        for i in range(4):
            ax.plot(grid[mask], e[i, mask], lw=1.2, c=COLORS[i + 1], label=NAMES[i + 1])
        ax.axhline(TOL, c=".4", ls="--", lw=1.1, label="10 m tolerance")
        ax.set(
            xlabel="Time since all aircraft entered mission mode (s)",
            ylabel="Forward-slot error (m)",
        )
        ax.set_xlim(grid[mask][0], grid[-1])
        for k, label, style in [
            ("complete_signal_s", "Formation signal", ":"),
            ("s_curve_start_s", "S-curve", "--"),
            ("large_orbit_start_s", "Large orbit", "-."),
        ]:
            if s[k] >= grid[mask][0] - 0.1:
                ax.axvline(s[k], color=".34", ls=style, lw=1, label=label)
        ax.grid(alpha=0.2)
        ax.legend(loc="best", ncol=3, fontsize=8, framealpha=0.95)
    axes[0].set_yscale("symlog", linthresh=2)
    for ax in axes:
        ax.set_ylim(bottom=0)
    save(fig, output / "formation_history")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log_dir", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    res = analyze_departure(args.log_dir)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "summary.json").write_text(
        json.dumps(res["summary"], indent=2, default=scalar, allow_nan=False) + "\n"
    )
    write_csv(args.output / "phase_metrics.csv", res["metrics"][0].keys(), res["metrics"])
    write_csv(args.output / "events.csv", res["events"][0].keys(), res["events"])
    draw_flight(res, args.output)
    draw_errors(res, args.output)
    print(json.dumps(res["summary"], default=scalar))
    if not (
        res["summary"]["sequence_verified"] and res["summary"]["formation_maintained_every_sample"]
    ):
        raise SystemExit(
            "Flight recorded; at least one mission phase did not meet its verification criterion."
        )


if __name__ == "__main__":
    main()
