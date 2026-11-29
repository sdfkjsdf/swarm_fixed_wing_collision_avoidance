#!/usr/bin/env python3
"""Export recorded common-NED odometry as an offline QGroundControl map replay.

No ROS node, publishers, sockets, PX4 commands, or control-loop changes. The
output is a reconstructed MAVLink telemetry log, not an original onboard log.
Open it with QGC's telemetry-log replay while disconnected from live vehicles.

Source ROS Humble and this workspace before running; requires pymavlink.
Example:
  python export_qgc_tlog.py --summary result/summary/RUN/summary.json \
    --origin 47.397742 8.545594 488 --output /path/to/replay.tlog
"""

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import struct

import numpy as np
from pymavlink.dialects.v20 import common as mav
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from analyze_point_convergence_bag import interpolate_tracks, separation_history


VEHICLE_COUNT = 5
EARTH_RADIUS_M = 6371000.0  # PX4 azimuthal-equidistant map projection.


def ned_to_geodetic(position, origin):
    """Inverse local map projection: N/E metres and down-positive altitude.

    The shared NED origin must be supplied from the recorded scenario. Spawn
    offsets are already in trans_vehicle_odometry and MUST NOT be added again.
    """
    north, east, down = map(float, position)
    lat0, lon0 = map(math.radians, origin[:2])
    radius = math.hypot(north, east)
    if radius == 0:
        return float(origin[0]), float(origin[1]), float(origin[2]) - down
    angle = radius / EARTH_RADIUS_M
    sc, cc = math.sin(angle), math.cos(angle)
    sl, cl = math.sin(lat0), math.cos(lat0)
    latitude = math.asin(max(-1.0, min(1.0, cc * sl + north / radius * sc * cl)))
    longitude = lon0 + math.atan2(east * sc, radius * cl * cc - north * sl * sc)
    return math.degrees(latitude), (math.degrees(longitude) + 180) % 360 - 180, float(origin[2]) - down


def odometry_messages():
    return {f"/common/px4_{i}/trans_vehicle_odometry": [] for i in range(VEHICLE_COUNT)}


def read_odometry(bag):
    """Read only odometry, using SQLite read-only connections and ROS decoding."""
    records = odometry_messages()
    databases = sorted(bag.glob("*.db3"))
    if not databases:
        raise ValueError(f"No SQLite rosbag files in {bag}")
    for database in databases:
        with sqlite3.connect(database.resolve().as_uri() + "?mode=ro", uri=True) as db:
            for topic_id, name, kind in db.execute("SELECT id,name,type FROM topics"):
                if name not in records:
                    continue
                if kind != "px4_msgs/msg/VehicleOdometry":
                    raise ValueError(f"Unexpected type on {name}: {kind}")
                cls = get_message(kind)
                records[name].extend(
                    (int(stamp), deserialize_message(payload, cls))
                    for stamp, payload in db.execute(
                        "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp,id",
                        (topic_id,),
                    )
                )
    for name, rows in records.items():
        rows.sort(key=lambda row: row[0])
        if len(rows) < 2:
            raise ValueError(f"Insufficient samples for {name}")
    return records


def validate_odometry(message):
    if message.pose_frame != 1 or message.velocity_frame != 1:
        raise ValueError("Map replay requires common NED position, orientation and velocity")
    for field in (message.position, message.velocity, message.q, message.angular_velocity):
        if not np.all(np.isfinite(field)):
            raise ValueError("Non-finite odometry in replay window")
    q = np.asarray(message.q, dtype=float)
    norm = np.linalg.norm(q)
    if norm < 1e-6:
        raise ValueError("Invalid attitude quaternion")
    return q / norm


def telemetry_messages(message, origin, boot_ms):
    q = validate_odometry(message)
    lat, lon, alt = ned_to_geodetic(message.position, origin)
    w, x, y, z = q
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    velocities = [int(round(float(v) * 100)) for v in message.velocity]
    if any(not -32768 <= v <= 32767 for v in velocities):
        raise ValueError("Velocity exceeds MAVLink GLOBAL_POSITION_INT range")
    position = mav.MAVLink_global_position_int_message(
        boot_ms, round(lat * 1e7), round(lon * 1e7), round(alt * 1000),
        round(-float(message.position[2]) * 1000), *velocities,
        round(math.degrees(yaw) * 100) % 36000,
    )
    attitude = mav.MAVLink_attitude_quaternion_message(
        boot_ms, *q, *map(float, message.angular_velocity),
    )
    return position, attitude


def heartbeat():
    # Playback-only metadata: identify a fixed-wing icon and allow its flight
    # trail to draw. Arming/autopilot mode was not measured by these bag topics.
    # No battery, satellite count, airspeed or fictitious PX4 mode is supplied.
    return mav.MAVLink_heartbeat_message(
        mav.MAV_TYPE_FIXED_WING, mav.MAV_AUTOPILOT_GENERIC,
        mav.MAV_MODE_FLAG_SAFETY_ARMED, 0, mav.MAV_STATE_ACTIVE, 3,
    )


def write_tlog(output, records, start_ns, duration_s, origin):
    end_ns = start_ns + round(duration_s * 1e9)
    events = []
    counts = []
    for vehicle in range(VEHICLE_COUNT):
        topic = f"/common/px4_{vehicle}/trans_vehicle_odometry"
        rows = records[topic]
        if rows[0][0] > start_ns or rows[-1][0] < end_ns:
            raise ValueError(f"{topic} does not cover the entire replay window")
        selected = [(stamp, msg) for stamp, msg in rows if start_ns <= stamp <= end_ns]
        if not selected:
            raise ValueError(f"No samples in replay window for {topic}")
        for stamp, msg in selected:
            validate_odometry(msg)
            events.append((stamp, 1, vehicle, msg))
        for beat_ns in range(start_ns, end_ns + 1, 1_000_000_000):
            events.append((beat_ns, 0, vehicle, None))
        if (end_ns - start_ns) % 1_000_000_000:
            events.append((end_ns, 0, vehicle, None))
        counts.append(len(selected))
    events.sort(key=lambda event: event[:3])
    encoders = [mav.MAVLink(None, srcSystem=i + 1, srcComponent=1) for i in range(VEHICLE_COUNT)]
    types = Counter()
    with output.open("xb") as stream:
        for stamp, event_type, vehicle, odometry in events:
            boot_ms = (stamp - start_ns) // 1_000_000
            messages = (heartbeat(),) if event_type == 0 else telemetry_messages(odometry, origin, boot_ms)
            encoder = encoders[vehicle]
            for message in messages:
                # QGC tlog framing: big-endian Unix microseconds, then MAVLink.
                stream.write(struct.pack(">Q", stamp // 1000))
                stream.write(message.pack(encoder))
                encoder.seq = (encoder.seq + 1) % 256
                types[message.get_type()] += 1
    return counts, dict(types)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--summary", type=Path, required=True, help="Preserved analyzer summary.json")
    parser.add_argument("--origin", type=float, nargs=3, required=True, metavar=("LAT", "LON", "ALT"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=200.0)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or not 0 < args.duration < 4294967:
        parser.error("duration must be finite, positive and fit a MAVLink millisecond clock")
    lat, lon, alt = args.origin
    if not all(map(math.isfinite, args.origin)) or not -90 < lat < 90 or not -180 <= lon <= 180:
        parser.error("invalid geodetic origin")
    output = args.output.resolve()
    if output.suffix != ".tlog":
        parser.error("output must end in .tlog")
    manifest_path = output.with_suffix(".json")
    if output.exists() or manifest_path.exists():
        parser.error("output already exists; choose a new filename")
    summary = json.loads(args.summary.read_text())
    bag = Path(summary["bag"]).resolve()
    start_ns = int(summary["actual_evaluation_start_ns"])
    records = read_odometry(bag)
    # Use the existing analysis alignment to report the replay window's actual
    # separation; the tlog itself retains original samples without resampling.
    grid, elapsed, tracks, _, _ = interpolate_tracks(records, 10.0, start_ns)
    if int(grid[0]) != start_ns or elapsed[-1] < args.duration:
        raise ValueError("Requested time window is not covered by all five aircraft")
    minimum = separation_history(tracks[:, elapsed <= args.duration, :])[2]
    output.parent.mkdir(parents=True, exist_ok=True)
    counts, types = write_tlog(output, records, start_ns, args.duration, args.origin)
    manifest = {
        "source_bag": str(bag), "source_summary": str(args.summary.resolve()),
        "output": str(output), "duration_s": args.duration,
        "bag_start_ns": start_ns, "bag_end_ns": start_ns + round(args.duration * 1e9),
        "time_basis": "Original bag-receipt timestamps, matching preserved analysis",
        "origin_lat_lon_alt": args.origin,
        "coordinate_conversion": "Inverse PX4 spherical map projection, shared NED; no second spawn offset",
        "system_ids": {f"px4_{i}": i + 1 for i in range(VEHICLE_COUNT)},
        "odometry_samples_per_aircraft": counts, "message_counts": types,
        "minimum_separation_10hz_m": float(minimum.min()),
        "below_10m_sample_count_10hz": int(np.count_nonzero(minimum < 10)),
        "synthetic_metadata": "1 Hz generic fixed-wing armed heartbeat, replay-relative boot time; display only",
        "recorded_fields": "Position, quaternion, NED velocity, body angular velocity; no trajectory resimulation",
        "not_recorded": "GPS telemetry, battery, airspeed, PX4 mode and arming status are not recovered",
        "transport": "Offline file only; no ROS publication, UDP transmission or flight commands",
        "sha256": hashlib.sha256(output.read_bytes()).hexdigest(),
    }
    with manifest_path.open("x") as stream:
        json.dump(manifest, stream, indent=2)
        stream.write("\n")
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
