"""Evaluate the staged flight using simultaneous Gazebo positions and body headings."""

import argparse
import re
from decimal import Decimal
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from compare_leader_follower import ALONG, FORMATION_ACTIVATED, SIDES, load
from evaluate_leader_follower_orbit import (
    COLORS,
    NAMES,
    STAMP,
    analyze,
    first_sustained,
    save,
    wall_stamps,
    write_csv,
)
from matplotlib.path import Path as MarkerPath
from matplotlib.transforms import Affine2D

GUIDANCE = "leader_follower_three_lap"
# The tip points along body +X. Markers stay legible at either map scale.
TRIANGLE = MarkerPath(
    [(1, 0), (-0.65, 0.48), (-0.65, -0.48), (1, 0)],
    [MarkerPath.MOVETO, MarkerPath.LINETO, MarkerPath.LINETO, MarkerPath.CLOSEPOLY],
)


def nose(ax, x, y, angle, color, size=68):
    marker = TRIANGLE.transformed(Affine2D().rotate(angle))
    ax.scatter(
        [x], [y], marker=marker, s=size, c=[color], edgecolors="white", linewidths=0.45, zorder=7
    )


def analyze_mission(run):
    logs = [(run / f"guidance_{i}.log").read_text() for i in range(5)]
    mode = "baseline" if "enabled=1 shadow_only=1 " in logs[0] else "avoidance"
    time, _, _ = load(run, mode == "baseline", GUIDANCE)
    seconds = int(np.floor(time[-1]))
    result = analyze(run, mode, seconds, GUIDANCE)
    raw = np.genfromtxt(run / "gazebo_truth.csv", names=True, delimiter=",")[: len(time)]
    wall = raw["receive_wall_ns"]
    headings = np.stack([np.unwrap(raw[f"nose_yaw_enu_rad{i}"]) for i in range(5)])
    if not np.all(np.isfinite(headings)):
        raise ValueError("Missing Gazebo model headings")
    log = logs[0]
    leader_start = wall_stamps(log, FORMATION_ACTIVATED)[0]
    events = []
    for stamp, kind, value in re.findall(STAMP + r"mission (phase|lap)=(\w+)", log, re.MULTILINE):
        ns = int(Decimal(stamp) * 10**9)
        if max(leader_start, wall[0]) <= ns <= wall[-1]:
            events.append((float(np.interp(ns, wall, time)), kind, value))

    def first(kind, value):
        matches = [t for t, k, v in events if k == kind and v == value]
        if not matches:
            raise ValueError(f"{run}: flight ended before mission {kind}={value}")
        return matches[0]

    cruise = first("phase", "cruise")
    acquire = first("phase", "acquire_orbit")
    join = first("phase", "join")
    hold = first("phase", "hold")
    t_lap = np.array([first("lap", str(i)) for i in (1, 2, 3)])
    if not cruise < acquire < t_lap[0] < t_lap[1] < t_lap[2] <= join < hold < seconds:
        raise ValueError(f"{run}: inconsistent leader mission transitions")
    # Integrate signed winding independently from model origins. Any interrupted
    # attempt loses the fraction since its last completed lap, as on the leader.
    north, east, _radius = result["circle"]
    coords = result["positions"][0]
    angle = np.unwrap(np.arctan2(coords[:, 1] - east, coords[:, 0] - north))

    def bearing(t):
        return np.interp(t, time, angle)

    bouts = []
    entered = None
    for t, k, v in events:
        if k != "phase" or t > join:
            continue
        if v == "count_laps":
            entered = t
        elif entered is not None and v in ("acquire_orbit", "join"):
            ended_laps = sum(entered < t_l <= t for t_l in t_lap)
            bouts.append((entered, t, ended_laps))
            entered = None
    if not bouts:
        raise ValueError("No observed on-orbit interval")
    # For each logged lap, compare actual travel in the corresponding bout.
    truth_laps = []
    for t_l in t_lap:
        start, _, _ = next(b for b in bouts if b[0] < t_l <= b[1])
        prior = sum(q <= start for q in t_lap)
        truth_laps.append(prior + (bearing(t_l) - bearing(start)) / (2 * np.pi))
    starts = np.asarray(result["join_times"])
    grid = result["grid"]
    errors = result["error"]
    fits = errors.max(axis=0) <= 10.0
    since_join = grid >= max(starts)
    acquisition = first_sustained(grid[since_join], fits[since_join])
    confirm = None if acquisition is None else acquisition + 10.0
    # Score every sample following the controller declaration, even if Gazebo
    # only confirms formation later, or never confirms it.
    maintained = grid >= hold
    if not maintained.any():
        raise ValueError("No post-acquisition observation")
    maintained_start = grid[maintained][0]
    breaks = np.flatnonzero(maintained & ~fits)
    first_break = grid[breaks[0]] if breaks.size else seconds
    row = result["row"]
    row.pop("cruise_setting_s")
    prejoin = grid < join
    for phase, interval in (
        ("cruise", prejoin),
        ("join", (grid >= join) & (grid < hold)),
        ("hold", maintained),
    ):
        if interval.any():
            row[f"{phase}_minimum_3d_m"] = result["mindist"][interval].min()
    courses = np.asarray(result["case"]["courses_rad"])[1:]
    cruise_paths = result["tracks"][1:, prejoin, :2]
    displacement = cruise_paths - cruise_paths[:, :1, :]
    cross_track = -displacement[:, :, 0] * np.sin(courses[:, None]) + displacement[
        :, :, 1
    ] * np.cos(courses[:, None])
    cruise_length = np.linalg.norm(np.diff(cruise_paths, axis=1), axis=2).sum(axis=1)
    for i in range(4):
        row[f"{NAMES[i + 1]}_straight_cruise_km"] = cruise_length[i] / 1000.0
        row[f"{NAMES[i + 1]}_max_cross_track_m"] = np.abs(cross_track[i]).max()
    row.update(
        leader_initial_cruise_s=acquire - cruise,
        orbit_capture_s=bouts[0][0],
        lap1_s=t_lap[0],
        lap2_s=t_lap[1],
        lap3_s=t_lap[2],
        truth_turns_at_lap1=truth_laps[0],
        truth_turns_at_lap2=truth_laps[1],
        truth_turns_at_lap3=truth_laps[2],
        join_signal_s=join,
        first_follower_pursuit_s=starts.min(),
        last_follower_pursuit_s=starts.max(),
        online_hold_s=hold,
        truth_formation_confirmed_s=confirm,
        verified_hold=bool(confirm is not None and fits[maintained].all()),
        post_hold_s=seconds - maintained_start,
        continuously_in_slot_from_hold_s=first_break - maintained_start,
        post_hold_turns=(bearing(seconds) - bearing(maintained_start)) / (2 * np.pi),
        post_hold_all_in_slot_fraction=fits[maintained].mean(),
        post_hold_max_height_spread_m=np.ptp(result["tracks"][:, maintained, 2], axis=0).max(),
        post_hold_worst_slot_error_m=errors[:, maintained].max(),
        post_hold_mean_slot_error_m=errors[:, maintained].mean(),
    )
    if np.max(np.abs(np.asarray(truth_laps) - [1, 2, 3])) > 0.03:
        raise ValueError(f"Physics winding disagrees with mission events: {truth_laps}")
    # ROS log writes and physics receive stamps are separately sampled.
    if starts.min() < join - 0.15:
        raise ValueError("Follower pursued before the three-lap release")
    result.update(
        headings=headings,
        events=events,
        bouts=bouts,
        laps=t_lap,
        hold=hold,
        join=join,
        confirmed=confirm,
        mapped_turns=angle,
    )
    return result


def draw_tracks(result, output):
    time, paths, angles = result["time"], result["positions"], result["headings"]
    row = result["row"]
    center_n, center_e, radius = result["circle"]
    fig, (overview, orbit, station) = plt.subplots(
        1, 3, figsize=(14.4, 4.9), gridspec_kw={"width_ratios": [1, 1, 1]}, layout="constrained"
    )

    def pose(i, t):
        return (
            *[np.interp(t, time, paths[i, :, j]) for j in (1, 0)],
            np.interp(t, time, angles[i]),
        )

    inbound = result["laps"][0]
    final = row["seconds"]
    ref = np.linspace(0, 2 * np.pi, 361)
    overview.plot(
        (center_e + radius * np.sin(ref)) / 1000,
        (center_n + radius * np.cos(ref)) / 1000,
        color=".55",
        lw=1,
        ls="--",
    )
    for i, (p, color, name) in enumerate(zip(paths, COLORS, NAMES)):
        overview.plot(p[:, 1] / 1000, p[:, 0] / 1000, c=color, lw=1.12, label=name)
        x, y = result["case"]["east_north_m"][i]
        overview.plot(x / 1000, y / 1000, marker="o", mfc="white", mec=color, ms=4.8)
        x, y, a = pose(i, inbound)
        nose(overview, x / 1000, y / 1000, a, color, 165)
    overview.plot([], [], "o", mfc="white", mec=".25", label="Spawn")
    overview.plot([], [], marker=TRIANGLE, ms=9, ls="", color=".3", label="At lap 1")
    overview.set(xlabel="East (km)", ylabel="North (km)", aspect="equal")
    overview.margins(0.13)
    overview.legend(loc="upper left", ncol=2, fontsize=8, columnspacing=0.7, handlelength=1.3)
    orbit.plot(
        center_e + radius * np.sin(ref),
        center_n + radius * np.cos(ref),
        "--",
        color=".55",
        lw=1.3,
        label=f"Orbit ({radius:g} m)",
    )
    for i, (p, color) in enumerate(zip(paths, COLORS)):
        approach = (time >= result["join"]) & (time < result["hold"])
        stable = time >= result["hold"]
        orbit.plot(p[approach, 1], p[approach, 0], c=color, lw=1.1, ls=":", alpha=0.82)
        orbit.plot(p[stable, 1], p[stable, 0], c=color, lw=1.5)
        x, y, a = pose(i, final)
        nose(orbit, x, y, a, color, 165)
    orbit.plot([], [], ":", color=".3", label="Joining")
    orbit.plot([], [], "-", color=".3", label="Holding formation")
    orbit.plot([], [], marker=TRIANGLE, ms=9, ls="", color=".3", label=f"At {final} s")
    limit = radius + 180
    orbit.set(
        xlim=(center_e - limit, center_e + limit),
        ylim=(center_n - limit, center_n + limit),
        xlabel="East (m)",
        ylabel="North (m)",
        aspect="equal",
    )
    orbit.legend(loc="upper left", fontsize=8)
    # Body noses use Gazebo attitude. Slot geometry uses the leader ground track.
    n0, e0 = result["tracks"][0, -1, :2]
    d = result["tracks"][0, -1, :2] - result["tracks"][0, -2, :2]
    f = d / np.linalg.norm(d)
    right = np.array([-f[1], f[0]])
    for side in (1, -1):
        station.plot([0, side * ALONG[1]], [0, -ALONG[1]], "--", c=".78", lw=1)
    station.scatter(
        SIDES * ALONG,
        -ALONG,
        facecolors="none",
        edgecolors=".45",
        marker="o",
        s=260,
        linewidths=1,
        zorder=5,
        label="Target slot",
    )
    for i, c in enumerate(COLORS):
        x, y, a = pose(i, final)
        rel = np.array([y - n0, x - e0])
        direction = np.array([np.sin(a), np.cos(a)])
        nose(station, rel @ right, rel @ f, np.arctan2(direction @ f, direction @ right), c, 350)
    station.plot([], [], marker=TRIANGLE, ms=9, ls="", color=".3", label="Tip = nose")
    station.set(
        xlabel="Right of leader (m)",
        ylabel="Forward of leader (m)",
        aspect="equal",
        xlim=(-95, 95),
        ylim=(-110, 80),
    )
    station.legend(loc="upper left", fontsize=8)
    for ax in (overview, orbit, station):
        ax.grid(alpha=0.20)
    save(fig, output / "flight_tracks")


def draw_history(result, output):
    row = result["row"]
    join = result["join"]
    grid = result["grid"]
    fig, (laps, slots) = plt.subplots(2, 1, figsize=(9, 5.8), layout="constrained")
    angle = result["mapped_turns"]
    time = result["time"]
    for i, (t0, t1, _) in enumerate(result["bouts"]):
        mask = (time >= t0) & (time <= t1)
        before = sum(t <= t0 for t in result["laps"])
        laps.plot(
            time[mask],
            before + (angle[mask] - np.interp(t0, time, angle)) / (2 * np.pi),
            color=COLORS[0],
            label="Measured clockwise turns" if i == 0 else None,
        )
    after = time >= join
    turns_after_join = 3 + (angle[after] - np.interp(join, time, angle)) / (2 * np.pi)
    laps.plot(time[after], turns_after_join, color=COLORS[0])
    for i, t in enumerate(result["laps"]):
        laps.plot(t, i + 1, "o", color=COLORS[0], ms=4)
    laps.set(ylabel="Leader laps", yticks=np.arange(int(np.ceil(turns_after_join[-1])) + 1))
    for i, color in enumerate(COLORS[1:]):
        slots.plot(grid, result["error"][i], c=color, lw=1.3, label=NAMES[i + 1])
    slots.axhline(10.0, ls="--", c=".34", label="10 m tolerance")
    slots.set_yscale("symlog", linthresh=2)
    ticks = [v for v in (0, 2, 10, 100, 1000, 10000) if v <= result["error"].max() * 1.1]
    slots.set_yticks(ticks, [str(v) for v in ticks])
    slots.set_ylim(bottom=0)
    slots.set(
        xlabel="Time since all aircraft entered mission mode (s)", ylabel="Rear-slot error (m)"
    )
    for ax in (laps, slots):
        ax.set_xlim(0, row["seconds"])
        ax.axvline(join, color="#8B5700", ls="--", label="Join signal")
        ax.axvline(result["hold"], ls=":", c="black", label="Formation hold")
        ax.grid(alpha=0.2)
        ax.legend(loc="best", ncol=3, fontsize=8)
    save(fig, output / "mission_history")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log_dir", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = analyze_mission(args.log_dir)
    args.output.mkdir(parents=True, exist_ok=True)
    draw_tracks(result, args.output)
    draw_history(result, args.output)
    write_csv(args.output / "mission.csv", result["row"].keys(), [result["row"]])
    rows = [{"sim_s": t, "event": k, "value": v} for t, k, v in result["events"]]
    rows += [
        {"sim_s": t, "event": "follower_pursuit", "value": i + 1}
        for i, t in enumerate(result["join_times"])
    ]
    write_csv(args.output / "events.csv", rows[0].keys(), sorted(rows, key=lambda r: r["sim_s"]))
    if not result["row"]["verified_hold"]:
        raise SystemExit(
            "Gazebo did not verify continuous formation from the declared hold to the end. See mission.csv."
        )


if __name__ == "__main__":
    main()
