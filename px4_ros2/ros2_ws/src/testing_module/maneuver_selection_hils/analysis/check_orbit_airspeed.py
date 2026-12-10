"""Compare the orbit guidance EAS floor with PX4 settings and synchronized flight samples."""
import argparse
import csv
from pathlib import Path
import re

import numpy as np
from pyulog import ULog

TOPICS = ("fixed_wing_longitudinal_setpoint", "fixed_wing_lateral_setpoint",
          "vehicle_attitude", "vehicle_status", "airspeed_validated")


def inspect(log_dir, vehicle, ulog, duration_s=None):
    text = (log_dir / f"guidance_{vehicle}.log").read_text()
    match = re.search(r"Airframe spec: airspeed=\[([^,]+),([^\]]+)\]", text)
    if match is None:
        raise ValueError(f"Missing airspeed limits for aircraft {vehicle}")
    level, maximum = map(float, match.groups())
    px4 = ULog(str(ulog), TOPICS)
    params = px4.initial_parameters
    source = {topic:px4.get_dataset(topic).data for topic in TOPICS}
    longitudinal = source["fixed_wing_longitudinal_setpoint"]
    time = longitudinal["timestamp"].astype(np.int64)

    def recent(topic, fields, max_age_us):
        data = source[topic]
        stamps = data["timestamp"].astype(np.int64)
        idx = stamps.searchsorted(time, side="right")-1
        age = time-stamps[np.maximum(idx,0)]
        usable = (idx>=0) & (age<=max_age_us)
        return [np.where(usable,data[field][np.maximum(idx,0)],np.nan) for field in fields]

    speed = longitudinal["equivalent_airspeed"]
    (lat,) = recent("fixed_wing_lateral_setpoint",["lateral_acceleration"],100000)
    (vehicle_type,) = recent("vehicle_status",["vehicle_type"],1000000)
    w,x,y,z = recent("vehicle_attitude",[f"q[{i}]" for i in range(4)],100000)
    cas, sensor = recent("airspeed_validated",["calibrated_airspeed_m_s","airspeed_source"],300000)
    # Direct lateral acceleration identifies the post-transition guidance/avoidance channel.
    valid = (vehicle_type==2) & np.isfinite(lat) & np.isfinite(speed) & np.isfinite(w+x+y+z)
    if not valid.any():
        raise ValueError(f"No synchronized fixed-wing commands for aircraft {vehicle}")
    if duration_s is not None:
        start = time[valid][0]
        if time[valid][-1] < start + duration_s*1.e6:
            raise ValueError(f"Aircraft {vehicle} did not cover {duration_s} seconds")
        valid &= time <= start + duration_s*1.e6
    roll = np.arctan2(2*(w*x+y*z),w*w-x*x-y*y+z*z)
    floor = np.minimum(maximum, level/np.sqrt(np.maximum(np.cos(roll),1.e-6)))
    gap = speed-floor
    idx = np.flatnonzero(valid)[gap[valid].argmin()]
    cas_valid = valid & np.isin(sensor,[1,2,3]) & np.isfinite(cas)
    # ULog attitude and the controller's DDS odometry can have different sample times.
    changed = [value for _,name,value in px4.changed_parameters if name=="FW_AIRSPD_MIN"]
    return dict(vehicle=vehicle, guidance_min_eas_mps=level, px4_min_cas_mps=params["FW_AIRSPD_MIN"],
                config_match=(np.isclose(params["FW_AIRSPD_MIN"],level) and
                              all(np.isclose(value,level) for value in changed)),
                fixed_wing_command_samples=int(valid.sum()), lowest_command_eas_mps=float(speed[valid].min()),
                min_command_minus_measured_bank_floor_mps=float(gap[idx]),
                roll_at_min_margin_deg=float(np.degrees(roll[idx])),
                samples_below_measured_bank_floor_by_0p2_mps=int((valid & (gap < -.2)).sum()),
                sensor_samples_matched=int(cas_valid.sum()),
                min_sensor_cas_minus_measured_bank_floor_mps=float((cas-floor)[cas_valid].min()) if cas_valid.any() else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log_dir",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--seconds",type=float,help="use the first N seconds of each fixed-wing command stream")
    args = parser.parse_args()
    if args.seconds is not None and (not np.isfinite(args.seconds) or args.seconds <= 0):
        parser.error("seconds must be positive")
    rows = []
    for vehicle in range(5):
        paths = list((args.log_dir/"px4_instances"/str(vehicle)/"log").glob("*/*.ulg"))
        if len(paths)!=1:
            parser.error(f"expected one flight log for aircraft {vehicle}, found {len(paths)}")
        rows.append(inspect(args.log_dir,vehicle,paths[0],args.seconds))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open("w",newline="") as stream:
        writer = csv.DictWriter(stream,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    if not all(row["config_match"] for row in rows):
        parser.exit(1,"Guidance and logged PX4 airspeed minimum differ; see flight report.\n")

if __name__ == "__main__":
    main()
