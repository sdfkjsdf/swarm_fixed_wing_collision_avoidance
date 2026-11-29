"""Score an exact common 200 s window offline; never loaded by a flight node."""
import csv
import itertools
import json
import sqlite3
import sys
from pathlib import Path

import numpy as np
from rclpy.serialization import deserialize_message
from px4_msgs.msg import VehicleOdometry

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[2] / "analysis"))
from measure_trajectory_transport import matched_delays, parse, stats


def final_geometry(bag, t):
    files = sorted(bag.glob("*.db3"))
    vels, positions = [], []
    for i in range(5):
        topic = f"/common/px4_{i}/trans_vehicle_odometry"
        left, right = [], []
        for path in files:
            with sqlite3.connect(f"file:{path}?mode=ro", uri=True) as db:
                for buf, op, sort in [(left, "<=", "DESC"), (right, ">=", "ASC")]:
                    buf.extend(db.execute(
                        f"SELECT timestamp,data FROM messages WHERE topic_id IN "
                        f"(SELECT id FROM topics WHERE name=?) AND timestamp {op} ? "
                        f"ORDER BY timestamp {sort} LIMIT 1", (topic,t)))
        a, b = max(left,key=lambda r:r[0]), min(right,key=lambda r:r[0])
        messages=[deserialize_message(r[1],VehicleOdometry) for r in [a,b]]
        alpha=0.0 if a[0]==b[0] else (t-a[0])/(b[0]-a[0])
        for field,target in [("velocity",vels),("position",positions)]:
            av,bv=(np.array(getattr(msg,field),dtype=float) for msg in messages)
            target.append(av+(bv-av)*alpha)
    headings=np.degrees(np.arctan2(np.array(vels)[:,1],np.array(vels)[:,0]))
    return dict(final_course_spread_deg=float(max(abs((a-b+180)%360-180)
            for a,b in itertools.combinations(headings,2))),
        final_fleet_diameter_m=float(max(np.linalg.norm(a-b)
            for a,b in itertools.combinations(positions,2))))


def score(root, run):
    base=root/"summary"/run
    out=base/"link_test"
    load=lambda f: json.loads(f.read_text())
    summary,transport,relay = map(load,[base/"summary.json", out/"transport.json",out/"relay.json"])
    t=int(summary["actual_evaluation_start_ns"])
    if relay["common_start_wall_ns"] != summary["requested_evaluation_start_ns"] or summary["common_duration_s"] < 200:
        raise ValueError("Missing/mismatched evaluation window")
    with (base/"separation_history.csv").open() as f:
        hist=[r for r in csv.DictReader(f) if float(r["elapsed_s"])<=200]
    if len(hist)!=2001: raise ValueError("Expected 10 Hz inclusive 200 s grid")
    closest=min(hist,key=lambda r:float(r["minimum_3d_separation_m"]))
    with (out/"relay.csv").open() as f:
        relay_rows=[r for r in csv.DictReader(f) if t//1000<=int(r["source_us"])<t//1000+200_000_000]
    hold={}
    approach_keys=set()
    for r in relay_rows:
        key=(int(r["peer"]),int(r["source_us"]))
        hold.setdefault(key,set()).add(int(r["requested_ms"]))
        if 8_000_000_000 <= int(r["received_pc_wall_ns"])-relay["common_start_wall_ns"] < 25_000_000_000:
            approach_keys.add(key)
    blocks=[]
    for path in sorted((root/"log"/run).glob("guidance_*.log")):
        blocks.extend(parse(path.read_text()))
    def selected(role):
        return [dict(b, rows=[r for r in b["rows"] if r[2]==0]) for b in blocks if b["role"]==role
                and (b["vehicle"]!=0 if role=="tx" else b["vehicle"]==0)]
    links,_=matched_delays(selected("tx"),selected("rx"),0,transport["clock"]["midpoint_ns"],t//1000,t//1000+199_999_999)
    observed={}
    early=[]
    for (src,_),rows in links.items():
        for r in rows:
            req=hold.get((src,r["source_us"]),set())
            if len(req)!=1: raise ValueError("Received batch cannot be attributed uniquely to the relay")
            observed.setdefault(next(iter(req)),[]).append(r["corrected_ms"])
            if (src,r["source_us"]) in approach_keys:
                early.append(r["corrected_ms"])
    expected={"control":{0},"fixed30":{30},"fixed50":{50},"burst100":{0,100}}[relay["case"]]
    if set(observed)!=expected or {int(r["peer"]) for r in relay_rows}!=set(range(1,5)):
        raise ValueError("Missing test condition or publisher")
    if any(relay["delayed_topic_subscribers"].get(str(i)) != ["vtol_guidance_0"] for i in range(1,5)):
        raise ValueError("Did not verify exclusive receiving worker on all four delayed topics")
    stats_by_target={}
    for target,data in observed.items():
        held=[int(r["held_ns"])/1e6 for r in relay_rows if int(r["requested_ms"])==target]
        if min(held)+1e-6 < target: raise ValueError("Released before requested delay")
        stats_by_target[target]=dict(relay_hold=stats(held),pc_to_pi_delivery=stats(data))
    activation={}
    for aircraft in summary["activation_state_diagnostics"]:
        events=sorted((r["time_s"],active) for key,active in [("starts",True),("ends",False)]
                      for r in aircraft[key] if 0<=r["time_s"]<=200)
        activation[aircraft["vehicle_id"]]=dict(starts=sum(active for _,active in events),
            last_transition_s=events[-1][0] if events else None,
            active_at_end=events[-1][1] if events else False)
    result=dict(run=run,case=relay["case"],measurement_window_s=200,execution_requests=activation,
        formation_start_minimum_separation_m=float(hist[0]["minimum_3d_separation_m"]),
        approach_8_to_25s=dict(pc_to_pi_delivery=stats(early),minimum_separation_m=min(
            float(r["minimum_3d_separation_m"]) for r in hist if 8<=float(r["elapsed_s"])<25)),
        minimum_separation_m=float(closest["minimum_3d_separation_m"]),
        closest_pair=[int(closest["closest_aircraft_a"]),int(closest["closest_aircraft_b"])],
        closest_time_s=float(closest["elapsed_s"]),
        under_10m_s=sum(int(r["below_dsd"]) for r in hist[:-1])/10,
        final_velocity_sigma_mps=float(hist[-1]["velocity_standard_deviation_mps"]),
        last20s_max_velocity_sigma_mps=max(float(r["velocity_standard_deviation_mps"]) for r in hist[-201:]),
        **final_geometry(root/"rosbag"/run,t+200_000_000_000),
        last20s_position_sigma_range_m=[f(float(r["position_standard_deviation_m"])
            for r in hist[-201:]) for f in (min,max)],
        pc_to_pi_clock_uncertainty_ms=transport["directions"]["PC_to_Pi"]["clock_uncertainty_ms"],
        pc_to_pi_coverage_candidates=transport["directions"]["PC_to_Pi"]["coverage"],
        pi_to_pc_delay=transport["directions"]["Pi_to_PC"]["corrected_send_to_callback"],
        by_requested_ms=stats_by_target)
    (out/"score.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    if sys.argv[1]=="--compare":
        import argparse
        ap=argparse.ArgumentParser()
        ap.add_argument("--compare",type=Path,required=True,metavar="OUTPUT_JSON")
        ap.add_argument("--production-commit")
        ap.add_argument("--pi-image-id")
        ap.add_argument("--wifi-mhz",type=int)
        ap.add_argument("scores",type=Path,nargs=3)
        args=ap.parse_args()
        runs=[json.loads(path.read_text()) for path in args.scores]
        if {r["case"] for r in runs} not in ({"control","fixed30","burst100"},{"control","fixed50","burst100"}):
            raise ValueError("Expected control, one fixed delay, and burst100")
        comparison=dict(scope="Hybrid Gazebo SILS; aircraft 0 guidance on physical Raspberry Pi 5, aircraft 1..4 on PC",
            production_commit=args.production_commit,pi_image_id=args.pi_image_id,wifi_frequency_mhz=args.wifi_mhz,
            application="Only trajectory batches from PC aircraft 1..4 to aircraft 0 take the relay. Other messages unchanged.",
            reference_window_s=200, burst_common_formation_window_s=[8,25],
            delay_metric="Original PC publish call to Pi callback entry, with endpoint-probe clock correction. Includes Wi-Fi, DDS and relay.",
            safety_metric="Minimum 3-D separation among 10 pairs on 10 Hz common odometry grid; not continuous ground truth.",
            limitations=["One independent flight per condition; not a causal threshold or success probability.",
                "Zero extra delay uses the same relay; it is not a direct-path/no-Wi-Fi comparison."],
            runs=runs)
        args.compare.write_text(json.dumps(comparison,indent=2)+"\n")
    else:
        score(Path(sys.argv[1]),sys.argv[2])
