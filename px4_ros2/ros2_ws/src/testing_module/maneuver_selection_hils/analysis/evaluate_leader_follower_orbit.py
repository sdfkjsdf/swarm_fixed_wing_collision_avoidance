"""Score matched PX4/Gazebo orbit flights against the leader's moving rear slots."""
import argparse
import csv
from decimal import Decimal
import json
from pathlib import Path
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from compare_leader_follower import ALONG, FORMATION_ACTIVATED, PAIRS, SIDES, load

COLORS = ("#202020", "#0072B2", "#D55E00", "#009E73", "#9C4B82")
NAMES = ("Leader", "R50", "R100", "L50", "L100")
SAMPLE_HZ = 20
STAMP = r"^\[[^\]]+\] \[([\d.]+)\].*?\[Formation\] "


def wall_stamps(log, event):
    return [int(Decimal(t) * 10**9) for t in re.findall(STAMP + event, log, re.M)]


def first_sustained(grid, fits):
    # Count complete sample intervals, including both end points.
    changes = np.diff(np.r_[False, fits, False].astype(int))
    for start, stop in zip(np.flatnonzero(changes == 1), np.flatnonzero(changes == -1)):
        if grid[stop-1] - grid[start] >= 10.0:
            return grid[start]
    return None


def analyze(run, mode, seconds, guidance="leader_follower_orbit"):
    time, positions, _ = load(run, mode == "baseline", guidance)
    raw = np.genfromtxt(run / "gazebo_truth.csv", delimiter=",", names=True)
    # load() truncates the series at the first flight-mode exit.
    wall = raw["receive_wall_ns"][:len(time)]
    grid = np.arange(seconds*SAMPLE_HZ+1)/SAMPLE_HZ
    if time[-1] < seconds or np.max(np.diff(time[(time >= -.3) & (time <= seconds+.3)])) > .3:
        raise ValueError(f"{run}: incomplete common physics interval")
    tracks = np.array([[np.interp(grid,time,axis) for axis in path.T] for path in positions]).transpose(0,2,1)
    if not np.isfinite(tracks).all():
        raise ValueError(f"{run}: missing physics poses")

    logs = [(run/f"guidance_{i}.log").read_text(errors="replace") for i in range(5)]
    configs = [re.search(r"\[Formation\] orbit N=([\d.+-]+) E=([\d.+-]+) R=([\d.]+) (?:leader_)?cruise_s=([\d.]+)", log)
               for log in logs]
    if any(m is None for m in configs) or len({m.groups() for m in configs}) != 1:
        raise ValueError(f"{run}: inconsistent orbit configuration")
    north, east, radius, cruise = map(float, configs[0].groups())
    def sim(w):
        if not wall[0] <= w <= wall[-1]:
            raise ValueError(f"{run}: clock outside physics coverage")
        return np.interp(w,wall,time)
    joins, join_times = [], []
    for log in logs[1:]:
        active = wall_stamps(log, FORMATION_ACTIVATED)[0]
        stamps = [w for w in wall_stamps(log, "cruise complete") if active <= w <= wall[-1]]
        if len(stamps) != 1:
            raise ValueError(f"{run}: expected one cruise-to-join transition, got {len(stamps)}")
        join_times.append(sim(stamps[0]))
        joins.append(join_times[-1]-sim(active))

    leader = tracks[0,:,:2]
    vel = np.gradient(leader,grid,axis=0)
    speed = np.linalg.norm(vel,axis=1)
    if np.min(speed) < 1. or np.any(-tracks[:,:,2] < 1.):
        raise ValueError(f"{run}: fixed-wing flight incomplete")
    forward = vel / speed[:,None]
    right = np.column_stack((-forward[:,1],forward[:,0]))
    slot = leader + ALONG[:,None,None]*(-forward[None,:,:]+SIDES[:,None,None]*right[None,:,:])
    error = np.linalg.norm(tracks[1:,:,:2]-slot,axis=2)
    dist = np.array([np.linalg.norm(tracks[a]-tracks[b],axis=1) for a,b in PAIRS])
    radial = np.linalg.norm(leader-[north,east],axis=1) - radius
    last = grid >= seconds-10.
    formed = np.all(error <= 10.,axis=0)
    tform = first_sustained(grid,formed)
    torbit = first_sustained(grid,np.abs(radial)<=10.)
    azimuth = np.unwrap(np.arctan2(leader[:,1]-east,leader[:,0]-north))
    laps = None if torbit is None else (azimuth[-1]-azimuth[np.searchsorted(grid,torbit)])/(2*np.pi)
    closest, idx = np.unravel_index(np.argmin(dist),dist.shape)
    case = json.loads((run/"initial_layout/case.json").read_text())
    summary_file = run.parents[1]/"summary"/run.name/"summary.json"
    diagnostics = json.loads(summary_file.read_text())
    start_ns = diagnostics["actual_evaluation_start_ns"]
    def diag_time(seconds_into_summary):
        w = start_ns + round(seconds_into_summary*1e9)
        return sim(w) if wall[0]<=w<=wall[-1] else None
    handoffs = []
    full_entries = full_exits = 0
    for i, log in enumerate(logs):
        command_events = [(w, "avoidance", None, None) for w in wall_stamps(log, "orbit command handoff avoidance")]
        for stamp, active, reason in re.findall(STAMP + r"orbit command handoff nominal active=(\d+) reason=(\d+)", log, re.M):
            command_events.append((int(Decimal(stamp)*10**9), "nominal", int(active), int(reason)))
        vehicle_dist = dist[[i in pair for pair in PAIRS]].min(axis=0)
        for w, command, active, reason in sorted(command_events):
            if wall[0] <= w <= wall[-1] and sim(w) >= 0.:
                full_entries += int(command=="avoidance")
                full_exits += int(command=="nominal")
            if wall[0] <= w <= wall[-1] and 0 <= sim(w) <= seconds:
                t = sim(w)
                window = (grid>=t) & (grid<=t+4.5)
                min_after = vehicle_dist[window].min() if command == "nominal" and t+4.5<=seconds else None
                handoffs.append(dict(vehicle=i,sim_s=t,command=command,activation_still_requested=active,
                                     reason_at_publication=reason,min_3d_next_4p5s_m=min_after))
    if mode == "baseline" and (full_entries or full_exits):
        raise ValueError("Shadow-only flight published an avoidance command")
    releases = []
    for diag in diagnostics["activation_state_diagnostics"]:
        i = diag["vehicle_id"]
        vehicle_dist = dist[[i in pair for pair in PAIRS]].min(axis=0)
        for event in diag["ends"]:
            t = diag_time(event["time_s"])
            if t is None or not 0 <= t <= seconds:
                continue
            window = (grid >= t) & (grid <= t+4.5)
            min_after = vehicle_dist[window].min() if t+4.5 <= seconds else None
            resumes = [row["sim_s"]-t for row in handoffs
                       if row["vehicle"] == i and row["command"] == "nominal" and abs(row["sim_s"]-t)<=.5]
            releases.append(dict(vehicle=i,sim_s=t,reason=event["reason"],min_3d_next_4p5s_m=min_after,
                                 nominal_handoff_delta_s=min(resumes,key=abs) if resumes else None))

    exits = [r["sim_s"] for r in handoffs if r["command"] == "nominal"]
    last_exit = max(exits) if exits else None
    reformed = None
    if last_exit is not None:
        after = grid >= last_exit
        reformed = first_sustained(grid[after],formed[after])
    full_active = positions[:,time>=0,:]
    full_min = min(np.min(np.linalg.norm(full_active[a]-full_active[b],axis=1)) for a,b in PAIRS)
    row = dict(seed=case["seed"],mode=mode,seconds=seconds,minimum_3d_m=dist[closest,idx],
               full_common_duration_s=time[-1],full_minimum_3d_m=full_min,
               full_command_entries=full_entries,full_command_exits=full_exits,
               closest_pair=f"{PAIRS[closest][0]}-{PAIRS[closest][1]}",closest_s=grid[idx],
               minimum_height_m=-tracks[:,:,2].max(),orbit_radius_m=radius,cruise_setting_s=cruise,
               shortest_cruise_s=min(joins),longest_cruise_s=max(joins),orbit_acquired_s=torbit,
               turns_since_orbit_acquired=laps,orbit_last10_mean_abs_error_m=np.abs(radial[last]).mean(),
               first_formation_s=tform,formed_fraction=formed.mean(),last10_all_within_10m=bool(formed[last].all()),
               last10_mean_slot_error_m=error[:,last].mean(),last10_max_slot_error_m=error[:,last].max(),
               command_entries=sum(r["command"]=="avoidance" for r in handoffs),
               command_exits=len(exits),release_flags=len(releases),last_command_exit_s=last_exit,
               regained_formation_after_last_exit_s=None if reformed is None else reformed-last_exit)
    for i in range(4):
        row[f"{NAMES[i+1]}_last10_mean_m"] = error[i,last].mean()
    return dict(row=row, time=time, positions=positions, grid=grid, error=error, radial=radial,
                mindist=dist.min(axis=0), tracks=tracks, releases=releases, handoffs=handoffs,
                circle=(north,east,radius), case=case, join_times=join_times)


def write_csv(path, fields, rows):
    with path.open("w",newline="") as out:
        writer = csv.DictWriter(out,fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def save(fig, path):
    for suffix in (".png",".svg"):
        fig.savefig(path.with_suffix(suffix),dpi=165)
    plt.close(fig)


def plot(result, output):
    row = result["row"]
    name = f"{row['seed']}_{row['mode']}"
    north,east,radius = result["circle"]
    fig, (ax, snapshot) = plt.subplots(1,2,figsize=(10.8,5.7),width_ratios=(1.5,1),
                                       layout="constrained")
    angle = np.linspace(0,2*np.pi,361)
    ax.plot(east+radius*np.sin(angle), north+radius*np.cos(angle), "--", color="0.60",
            lw=1.35, label=f"Reference orbit ({radius:g} m)")
    for i,(path,color,label) in enumerate(zip(result["positions"],COLORS,NAMES)):
        ax.plot(path[:,1],path[:,0],color=color,lw=1.25,label=label)
        x,y=result["case"]["east_north_m"][i]
        ax.plot(x,y,marker="o",mfc="white",mec=color,ms=5.2,zorder=5)
        if i:
            t_join = result["join_times"][i-1]
            ax.plot(np.interp(t_join,result["time"],path[:,1]),
                    np.interp(t_join,result["time"],path[:,0]),
                    marker="^",color=color,mec="white",mew=.5,ms=6,zorder=5)
        endpoint = result["tracks"][i,-1]
        ax.plot(endpoint[1],endpoint[0],marker="s",color=color,ms=4,zorder=5)
    ax.plot([],[],"o",mfc="white",mec="0.3",label="Spawn")
    ax.plot([],[],"^",color="0.3",label="Join begins")
    ax.plot([],[],"s",color="0.3",label=f"At {row['seconds']} s")
    ax.set(xlabel="East (m)",ylabel="North (m)",aspect="equal")
    bottom,top = ax.get_ylim()
    ax.set_ylim(bottom,top+.22*(top-bottom))
    ax.legend(loc="upper center",ncol=3,fontsize=8.0,framealpha=.96,columnspacing=.9,handlelength=1.8)
    ax.grid(alpha=.24)
    # Resolve positions at the assessment endpoint in the leader track frame.
    tracks = result["tracks"]
    forward = tracks[0,-1,:2]-tracks[0,-2,:2]
    forward /= np.linalg.norm(forward)
    right = np.array([-forward[1],forward[0]])
    relative = tracks[:,-1,:2]-tracks[0,-1,:2]
    snapshot.axhline(0,color="0.85",lw=.7)
    snapshot.axvline(0,color="0.85",lw=.7)
    for side in (1,-1):
        snapshot.plot([0,side*ALONG[1]],[0,-ALONG[1]],"--",color="0.72",lw=1)
    snapshot.scatter(SIDES*ALONG,-ALONG,marker="x",s=64,c="black",lw=1.4,
                     label="Target slot",zorder=4)
    for (x,y),color in zip(np.column_stack((relative @ right,relative @ forward)),COLORS):
        snapshot.plot(x,y,marker="o",color=color,ms=7,alpha=.8)
    snapshot.plot([],[],"o",color="0.38",label=f"Aircraft at {row['seconds']} s")
    snapshot.set(xlabel="Right of leader (m)",ylabel="Forward of leader (m)",aspect="equal")
    snapshot.margins(.17)
    snapshot.legend(loc="best",fontsize=8.4)
    snapshot.grid(alpha=.2)
    save(fig,output/f"tracks_{name}")
    grid=result["grid"]
    fig,axes=plt.subplots(3,1,figsize=(8.3,7.3),sharex=True,layout="constrained")
    for i,error in enumerate(result["error"]):
        axes[0].plot(grid,error,label=NAMES[i+1],color=COLORS[i+1],lw=1.15)
    axes[0].axhline(10.,ls="--",color="0.45",label="10 m tolerance")
    axes[0].set_ylabel("Rear-slot error (m)")
    axes[1].plot(grid,result["radial"],color=COLORS[0],lw=1.2,label="Leader")
    axes[1].axhspan(-10.,10.,color="#cadfcd",alpha=.55,label="±10 m band")
    axes[1].set_ylabel("Radius error (m)")
    axes[2].plot(grid,result["mindist"],color="#284b63",lw=1.25,label="Nearest pair")
    axes[2].axhline(10.,ls="--",color="#9e3b30",label="10 m separation")
    axes[2].set_ylabel("3D separation (m)")
    axes[2].set_xlabel("Time since all five aircraft entered formation mode (s)")
    for ax in axes:
        ax.legend(loc="best",ncol=3,fontsize=8.2)
        ax.grid(alpha=.2)
    save(fig,output/f"formation_{name}")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("--seeds",nargs="+",type=int,required=True)
    p.add_argument("--seconds",type=int,default=180)
    args=p.parse_args()
    if args.seconds<10:
        p.error("at least ten seconds required")
    output=args.root/"evaluation"
    output.mkdir(exist_ok=True)
    scores, releases, commands = [], [], []
    for seed in args.seeds:
        runs=[analyze(args.root/"log"/f"orbit_{seed}_{mode}",mode,args.seconds)
              for mode in ("baseline","avoidance")]
        if runs[0]["case"] != runs[1]["case"] or runs[0]["circle"] != runs[1]["circle"]:
            raise ValueError("Mismatched pair")
        for result in runs:
            plot(result,output)
            row=result["row"]
            scores.append(row)
            for key,rows in (("releases",releases),("handoffs",commands)):
                rows.extend(dict(seed=seed,mode=row["mode"],**event) for event in result[key])
    write_csv(output/"results.csv",scores[0].keys(),scores)
    write_csv(output/"releases.csv",
              ("seed","mode","vehicle","sim_s","reason","min_3d_next_4p5s_m","nominal_handoff_delta_s"),releases)
    write_csv(output/"command_transitions.csv",("seed","mode","vehicle","sim_s","command",
              "activation_still_requested","reason_at_publication","min_3d_next_4p5s_m"),commands)

if __name__ == "__main__":
    main()
