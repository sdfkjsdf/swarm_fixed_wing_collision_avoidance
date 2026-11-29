#!/usr/bin/env python3
"""Offline report figures from one preserved run. No runtime publication or SILS.

Reuse the existing 10 Hz bag-receipt-time track alignment and pair evaluator;
verify against that run's summary before exporting. Requires sourced ROS setup.
"""
import json
import sqlite3
from pathlib import Path
import hashlib
import argparse

import build_method_report_pdf as report
import matplotlib.pyplot as plt
from matplotlib.path import Path as MplPath
from matplotlib.transforms import Affine2D
from matplotlib.font_manager import fontManager
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from analyze_point_convergence_bag import (
    interpolate_tracks, separation_history, fleet_standard_deviations,
)

ROOT = report.ROOT
RUN = "hybrid_formation_stopped_observation_200s_20260908_01"
SUMMARY_DIR = ROOT / "result/summary" / RUN
OUT = report.OUT / "experiment_figures"
TMP = report.TMP / "experiment"
COLORS = report.AIRCRAFT_COLORS
INK = "#203A50"
GRAY = "#596875"
RED = "#B7473A"


def read_odometry(bag):
    messages = {}
    for database in sorted(bag.glob("*.db3")):
        with sqlite3.connect(f"file:{database}?mode=ro", uri=True) as db:
            for topic_id, name, kind in db.execute("SELECT id,name,type FROM topics"):
                if name not in {f"/common/px4_{i}/trans_vehicle_odometry" for i in range(5)}:
                    continue
                cls = get_message(kind)
                records = messages.setdefault(name, [])
                for stamp, payload in db.execute(
                    "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp",
                    (topic_id,),
                ):
                    records.append((stamp, deserialize_message(payload, cls)))
    return messages


def style():
    report.register()
    fontManager.addfont(str(report.REG))
    fontManager.addfont(str(report.BOLD))
    plt.rcParams.update({
        "font.family": "NanumGothic", "font.size": 12,
        "axes.unicode_minus": False, "pdf.fonttype": 42,
        "axes.labelsize": 12, "xtick.labelsize": 11, "ytick.labelsize": 11,
        "text.color": INK, "axes.labelcolor": INK, "axes.edgecolor": "#80909B",
        "xtick.color": GRAY, "ytick.color": GRAY,
    })


def save(fig, stem):
    fig.savefig(OUT / f"{stem}.pdf", facecolor="white")
    fig.savefig(OUT / f"{stem}.png", dpi=600, facecolor="white")
    fig.savefig(TMP / f"{stem}_preview.png", dpi=140, facecolor="white")
    plt.close(fig)


def plane_marker(yaw):
    # A fixed-wing silhouette, nose north at zero NED heading. Display size only.
    return MplPath(Affine2D().rotate(-float(yaw)).transform(report.AIRCRAFT_OUTLINE), closed=True)


def snapshot_plot(t, tracks, velocities, headings):
    mid = int(np.argmin(np.abs(t - 90.0)))
    if not np.isclose(t[mid], 90.0, atol=1e-9):
        raise ValueError("The common evaluation grid has no 90-second sample")
    fig, axes = plt.subplots(1, 3, figsize=(16.8, 5.05))
    fig.subplots_adjust(left=.057, right=.985, bottom=.14, top=.90, wspace=.22)
    initial_center = tracks[:, 0, :2].mean(axis=0)
    centers = [initial_center, initial_center, tracks[:, -1, :2].mean(axis=0)]
    indices = [0, mid, len(t) - 1]
    windows = [t <= 0, t <= 90, t >= t[-1] - 2]
    bound = max(float(np.max(np.abs(tracks[:, mask, :2] - center)))
                for mask, center in zip(windows, centers))
    lim = np.ceil((bound + 35) / 50) * 50
    for panel, (ax, k, center, mask) in enumerate(zip(axes, indices, centers, windows)):
        for i in range(5):
            p = tracks[i, k, :2] - center
            if panel:
                history = tracks[i, mask, :2] - center
                ax.plot(history[:, 1], history[:, 0], color=COLORS[i],
                        lw=1.2 if panel == 1 else 1.6,
                        linestyle=(0, (2.8, 2.2)) if panel == 1 else "-",
                        alpha=.78 if panel == 1 else .55)
                if panel == 1:
                    ax.scatter(history[0, 1], history[0, 0], s=20,
                               facecolor="white", edgecolor=COLORS[i], zorder=4)
            ax.scatter(p[1], p[0], marker=plane_marker(headings[i, k]),
                       s=280, color=COLORS[i], edgecolors="white", linewidths=.6, zorder=5)
            # Offsets chosen from actual relative positions, not equal-spaced mock data.
            offset = (12, 12) if i in (0, 1, 3) else (-25, -20)
            if panel == 2:
                offset = [(12, -20), (-5, 16), (12, 12), (-5, -21), (-18, -21)][i]
            elif panel == 1:
                offset = [(-18, 7), (-20, -2), (12, 9), (12, 6), (10, -10)][i]
            ax.annotate(str(i), (p[1], p[0]), xytext=offset, textcoords="offset points",
                        fontsize=12, color=COLORS[i], fontweight="bold", zorder=6)
        ax.set(xlim=(-lim, lim), ylim=(-lim, lim), aspect="equal",
               xlabel="동쪽 상대 위치 [m]")
        ax.set_ylabel("북쪽 상대 위치 [m]" if panel == 0 else "")
        titles = ["(a) 초기 배치 · 0 s", "(b) 중간 상태 · 90 s",
                  f"(c) 마지막 상태 · {t[-1]:.0f} s"]
        ax.set_title(titles[panel], fontsize=14, pad=13)
        ax.set_xticks(np.arange(-300, 301, 150))
        ax.set_yticks(np.arange(-300, 301, 150))
        ax.grid(color="#DDE4E9", linewidth=.7, alpha=.75)
        ax.set_axisbelow(True)
    save(fig, "07_initial_mid_final_formation")


def separation_plot(t, minimum, pair, nearest, threshold):
    fig, ax = plt.subplots(figsize=(11.6, 4.65))
    fig.subplots_adjust(left=.085, right=.98, bottom=.20, top=.91)
    line, = ax.plot(t, minimum, color=COLORS[0], lw=1.7, label="전체 10쌍 중 최소 3D 분리거리")
    rule = ax.axhline(threshold, color=RED, lw=1.6, ls=(0, (6, 3)), label=f"목표 안전거리 {threshold:.0f} m")
    k = int(np.argmin(minimum))
    ax.scatter(t[k], minimum[k], color=RED, s=35, zorder=6)
    ax.annotate(f"최솟값 {minimum[k]:.2f} m\n{t[k]:.1f} s · 기체 {pair[nearest[k]][0]}–{pair[nearest[k]][1]}",
                xy=(t[k], minimum[k]), xytext=(52, 105), textcoords="data",
                fontsize=12, color=INK, ha="left", va="center",
                bbox=dict(boxstyle="round,pad=.4", facecolor="white", edgecolor="#DDE4E9"),
                arrowprops=dict(arrowstyle="->", color=GRAY, lw=1.2,
                                connectionstyle="angle3,angleA=0,angleB=80"))
    ax.set(xlim=(0, t[-1]), ylim=(0, np.ceil(minimum.max() / 50) * 50 + 5),
           xlabel="공통 Formation 평가 시작 이후 시간 [s]", ylabel="최소 3D 분리거리 [m]")
    ax.set_xticks(np.arange(0, t[-1]+.01, 20))
    ax.grid(color="#DDE4E9", lw=.7)
    ax.set_axisbelow(True)
    ax.legend(handles=[line, rule], loc="upper right", frameon=True,
              facecolor="white", edgecolor="none", fontsize=11)
    fig.text(.5, .055,
             f"200초 기록 중 5대 공통 평가 {t[-1]:.0f}초 · 0.1초 간격 · 목표 안전거리 미만 표본 {np.count_nonzero(minimum < threshold)}개",
             ha="center", fontsize=10.5, color=GRAY)
    save(fig, "08_minimum_separation")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshots-only", action="store_true",
                        help="Leave the minimum-separation figure unchanged")
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    TMP.mkdir(parents=True, exist_ok=True)
    summary = json.loads((SUMMARY_DIR / "summary.json").read_text())
    manifest = json.loads((SUMMARY_DIR / "run_manifest.json").read_text())
    timing_path = ROOT / "result/plot" / RUN / "pi_computation_targets_report.json"
    timing = json.loads(timing_path.read_text())
    assert RUN in timing["log"] and manifest["run_id"] == RUN
    messages = read_odometry(Path(summary["bag"]))
    grid, t, tracks, velocities, headings = interpolate_tracks(
        messages, summary["sample_hz"], summary["actual_evaluation_start_ns"])
    pairs, distances, minimum, horizontal, nearest = separation_history(tracks)
    position_std, velocity_std = fleet_standard_deviations(tracks, velocities)
    checks = {
        "minimum_3d_m": (float(minimum.min()), summary["actual_minimum_3d_separation_m"]),
        "common_duration_s": (float(t[-1]), summary["common_duration_s"]),
        "final_position_std_m": (float(position_std[-1]), summary["final_position_standard_deviation_m"]),
        "final_velocity_std_mps": (float(velocity_std[-1]), summary["final_velocity_standard_deviation_mps"]),
    }
    for name, (actual, expected) in checks.items():
        if not np.isclose(actual, expected, atol=1e-8, rtol=1e-10):
            raise ValueError(f"Run reconstruction mismatch: {name} {actual} != {expected}")
    np.savez_compressed(TMP / "tracks.npz", grid=grid, t=t, tracks=tracks,
                        velocities=velocities, headings=headings, minimum=minimum)
    style()
    snapshot_plot(t, tracks, velocities, headings)
    if not args.snapshots_only:
        separation_plot(t, minimum, pairs, nearest, summary["desired_separation_distance_m"])
    evidence = {
        "run_id": RUN, "bag": summary["bag"], "timing_report": str(timing_path),
        "source_summary_sha256": hashlib.sha256((SUMMARY_DIR / "summary.json").read_bytes()).hexdigest(),
        "checks_against_preserved_summary": checks,
        "time_basis": "Existing bag receipt timestamps and 10 Hz common grid, unchanged; no new source-time alignment",
        "evaluation_start_ns": int(grid[0]), "evaluation_end_ns": int(grid[-1]),
        "initial_position_ned_m": tracks[:, 0].tolist(),
        "intermediate_time_s": 90.0,
        "intermediate_position_ned_m": tracks[:, int(np.argmin(abs(t-90.0)))].tolist(),
        "snapshot_display": "Three panels; same scale; initial/mid referenced to initial centroid, final to final centroid; mid history 0–90 s, final history last 2 s",
        "final_position_ned_m": tracks[:, -1].tolist(),
        "initial_heading_ned_deg": np.rad2deg(headings[:, 0]).tolist(),
        "final_heading_ned_deg": (np.rad2deg(headings[:, -1]) % 360).tolist(),
        "initial_velocity_std_mps": float(velocity_std[0]),
        "dsd_violation_sample_count": int(np.count_nonzero(minimum < 10)),
        "safety_scope": "Finite interpolated samples, not a continuous-time or universal safety guarantee",
        "visualization": "Measured odometry reconstruction; no synthetic flight or new Gazebo screenshot",
    }
    (OUT / "experiment_figure_sources.json").write_text(json.dumps(evidence, indent=2), encoding="utf-8")
    print(json.dumps({"out": str(OUT), "checks": checks,
                      "initial": tracks[:,0].tolist(), "final": tracks[:,-1].tolist()}, indent=2))


if __name__ == "__main__":
    main()
