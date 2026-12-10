"""Evaluate the parallel rendezvous using synchronized Gazebo model poses.

The map never draws commanded paths. Controller log stamps are interpolated
onto Gazebo time only for phase boundaries. Slot errors use the physical
leader's track, while nose markers use each aircraft's measured body yaw.
"""
import argparse
import json
import re
from pathlib import Path
from decimal import Decimal

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager, pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon
import numpy as np

from compare_leader_follower import PAIRS, SIDES, load
from evaluate_departure_mission import read_events, scalar
from evaluate_leader_follower_orbit import first_sustained, save, write_csv

MODE = "leader_follower_sweep"
COLORS = ("#103d72", "#008277", "#629e33", "#ce5139", "#db8900")
NAMES = ("대장기", "후속기 1", "후속기 2", "후속기 3", "후속기 4")
INK = "#17324e"
VIOLET = "#774798"
HZ = 20
TOL = 10.0
font_names = {f.name for f in font_manager.fontManager.ttflist}
font = next((f for f in ("Noto Sans CJK KR", "Noto Sans CJK JP", "NanumGothic",
                          "Malgun Gothic", "AppleGothic") if f in font_names), "DejaVu Sans")
plt.rcParams.update({"font.family": font, "axes.unicode_minus": False,
                     "font.size": 12, "svg.fonttype": "path", "legend.framealpha": .97,
                     "axes.edgecolor": "#bfccd7", "axes.labelcolor": INK,
                     "xtick.color": "#4e6479", "ytick.color": "#4e6479",
                     "lines.solid_capstyle": "round", "lines.solid_joinstyle": "round"})


def parse(log, pattern):
    match = re.search(pattern, log)
    if match is None:
        raise ValueError(f"Configuration not found: {pattern}")
    return tuple(map(float, match.groups()))


def evaluate(run):
    logs = [(run/f"guidance_{i}.log").read_text(errors="replace") for i in range(5)]
    case = json.loads((run/"initial_layout/case.json").read_text())
    shadow = "enabled=1 shadow_only=1 " in logs[0]
    # Never infer disabled selection from a missing log line alone.
    disabled = False
    config = run / "policy.yaml"
    if config.is_file():
        import yaml
        params = yaml.safe_load(config.read_text())["/**"]["ros__parameters"]
        disabled = params.get("maneuver_selection_enabled", True) is False
    time, pos, _ = load(run, shadow, MODE, selection_disabled=disabled)
    raw = np.genfromtxt(run/"gazebo_truth.csv", delimiter=",", names=True)[:len(time)]
    events, geometry = read_events(logs, raw, time)
    # Times below are relative to the last of the five Formation activations.
    def event(name, vehicle=0, last=False):
        matches = [r["t_s"] for r in events if r["vehicle"] == vehicle and r["event"] == name]
        if not matches:
            raise ValueError(f"Missing {name} on aircraft {vehicle}")
        return matches[-1 if last else 0]

    fw = np.array([event("fixed_wing", i) for i in range(5)])
    stable = np.array([event("stabilized", i) for i in range(5)])
    purs = np.array([event("pursuit", i) for i in range(1, 5)])
    ack = np.array([event("hold_received", i, True) for i in range(1, 5)])
    join = event("join")
    first_aligned = event("aligned")
    aligned = event("aligned", last=True)
    alignment_times = [e["t_s"] for e in events if e["event"] == "aligned"]
    withdrawals = [e["t_s"] for e in events if e["event"] == "join" and e["t_s"] > first_aligned]
    leave, straight, curve, ellipse = (event(name) for name in ("hold", "straight", "s_curve", "ellipse"))
    end = np.floor(time[-1] * HZ)/HZ
    if not (0 < join < aligned < leave <= straight < curve < ellipse < end):
        raise ValueError("Incomplete or out-of-order mission")
    gap = np.max(np.diff(time))
    if gap > .30 or not np.isfinite(pos).all():
        raise ValueError(f"Missing ground-truth data, max gap {gap:.3f} s")
    grid = np.arange(round(end*HZ)+1)/HZ
    tracks = np.array([[np.interp(grid, time, axis) for axis in p.T] for p in pos]).transpose(0,2,1)
    yaw = np.array([np.interp(grid, time, np.unwrap(raw[f"nose_yaw_enu_rad{i}"])) for i in range(5)])
    vel = np.gradient(tracks[:,:,:2], grid, axis=1)
    speed = np.linalg.norm(vel[0],axis=1)
    if speed.min() < 1. or not np.isfinite(yaw).all():
        raise ValueError("Undefined leader track or aircraft heading")
    forward = vel[0]/speed[:,None]
    right = np.stack([-forward[:,1], forward[:,0]], axis=1)
    # Original sweep logs predate adjustable spacing and used exactly 50 m.
    spacing = [re.search(r"\[Formation\] sweep .*?slot_step_m=([0-9.eE+-]+)", log) for log in logs]
    if any(spacing) and not all(spacing):
        raise ValueError("Incomplete sweep spacing metadata")
    steps = [float(m[1]) if m else 50.0 for m in spacing]
    if len(set(steps)) != 1 or not np.isfinite(steps[0]) or steps[0] <= 0.0:
        raise ValueError("Inconsistent sweep spacing")
    along_slots = steps[0] * np.array([1.,2.,1.,2.]) / np.sqrt(2.0)
    offsets = along_slots[:,None,None]*(forward[None]+SIDES[:,None,None]*right[None])
    slots = tracks[0,:,:2]+offsets
    error = np.linalg.norm(tracks[1:,:,:2]-slots, axis=2)
    fits = np.all(error <= TOL, axis=0)
    distances = np.array([np.linalg.norm(tracks[a]-tracks[b],axis=1) for a,b in PAIRS])
    # Also check the minimum directly at *every* original physics stamp.
    raw_dist = np.array([np.linalg.norm(pos[a]-pos[b],axis=1) for a,b in PAIRS])
    pair, when = np.unravel_index(raw_dist.argmin(),raw_dist.shape)
    initial = min(np.linalg.norm(pos[a,0,:2]-pos[b,0,:2]) for a,b in PAIRS)
    headings = np.array([raw[f"nose_yaw_enu_rad{i}"][0] for i in range(5)])
    start = np.searchsorted(grid,join)
    entered = first_sustained(grid[start:],fits[start:])
    nc,ec,radius,approach = parse(logs[0],r"sweep N=([-\d.]+) E=([-\d.]+) R=([\d.]+) approach=([\d.]+)")
    a,b,bridge = parse(logs[0],r"ellipse major=([\d.]+) minor=([\d.]+) bridge=([\d.]+)")
    _,_,course,length,curve_length,_,_ = geometry
    origin = np.array([np.interp(straight,grid,axis) for axis in tracks[0,:,:2].T])
    delta = tracks[0,:,:2]-origin
    along = delta @ [np.cos(course),np.sin(course)]
    across = delta @ [-np.sin(course),np.cos(course)]
    # The controller stays in SCurve on the straight bridge. Use the measured
    # along-track crossing to score only the two lobes as the S segment.
    bridge_start = grid[np.flatnonzero((grid>=curve)&(along>=length+curve_length))[0]]
    during_curve = (grid>=curve)&(grid<bridge_start)
    on_ellipse = grid>=ellipse
    x = (along[on_ellipse]-length-curve_length-bridge)/a
    y = (across[on_ellipse]-b)/b
    theta = np.unwrap(np.arctan2(x,-y))
    turns = (theta[-1]-theta[0])/(2*np.pi)
    # Use 201 interpolated instants covering exactly the 10 seconds up to
    # the signal, avoiding a shortened check at fractional sample times.
    slot_v = vel[0]+speed[None,:,None]/radius*np.stack((-offsets[:,:,1],offsets[:,:,0]),axis=2)
    velocity_error = np.linalg.norm(vel[1:]-slot_v,axis=2)
    physical_windows = []
    for signal in alignment_times:
        times = signal + np.linspace(-10.,0.,10*HZ+1)
        physical_windows.append(dict(
            signal_s=signal,
            max_position_error_m=np.max([np.interp(times,grid,e) for e in error]),
            max_velocity_error_mps=np.max([np.interp(times,grid,e) for e in velocity_error])))
    err_at_signal = physical_windows[-1]["max_position_error_m"]
    since_first = grid >= first_aligned
    in_orbit = (grid>=aligned)&(grid<=straight)
    circle = tracks[0,in_orbit,:2]-[nc,ec]
    on_circle = np.linalg.norm(circle,axis=1)
    turn_from_signal = np.unwrap(np.arctan2(circle[:,1],circle[:,0]))
    exit_index = np.searchsorted(grid,straight)
    bearing = np.degrees(np.arctan2(*forward[exit_index,::-1]))
    initial_advance = np.linalg.norm(tracks[0,start,:2]-pos[0,0,:2])
    phase_rows = []
    phases = [("parallel",0.,join), ("joining",join,first_aligned)]
    if first_aligned<aligned:
        phases.append(("before_reconfirmation",first_aligned,aligned))
    phases.extend([("await_tangent",aligned,straight),
                   ("straight",straight,curve), ("s_curve",curve,bridge_start),
                   ("bridge",bridge_start,ellipse), ("ellipse",ellipse,end)])
    for name,lo,hi in phases:
        m = (grid>=lo)&(grid<hi if name!="ellipse" else grid<=hi)
        phase_rows.append(dict(phase=name, start_s=lo, end_s=hi, samples=int(m.sum()),
                               min_3d_separation_m=float(distances[:,m].min()),
                               mean_slot_error_m=float(error[:,m].mean()),
                               max_slot_error_m=float(error[:,m].max()),
                               all_four_within_10m_percent=100.*fits[m].mean()))
    after = grid>=straight

    def first_log(log, phrase):
        stamp = re.search(r"^\[[^\]]+\] \[([\d.]+)\].*?\[Formation\] "+phrase, log, re.M)
        return int(Decimal(stamp[1])*10**9)

    start_ns = first_log(logs[0],"mission phase=join")
    offsets_ms = [(first_log(log,"cruise complete")-start_ns)/1.e6 for log in logs[1:]]
    summary = dict(seed=case["seed"], slot_step_m=steps[0], policy="disabled" if disabled else "baseline" if shadow else "avoidance",
                   time_reference="seconds since last Formation activation (Gazebo time)",
                   physical_samples=len(raw), max_ground_truth_gap_s=gap, duration_s=end,
                   initial_min_distance_m=initial, initial_course_spread_deg=np.degrees(np.ptp(headings)),
                   all_fixed_wing_s=fw.max(), all_stable_s=stable.max(),
                   join_s=join, leader_advance_at_join_m=initial_advance,
                   follower_start_offsets_wall_ms=offsets_ms, approach_radius_m=approach,
                   first_10s_inside_end_s=None if entered is None else entered+10.,
                   physical_10s_windows=physical_windows,
                   first_aligned_s=first_aligned, join_to_first_aligned_s=first_aligned-join,
                   alignment_times_s=alignment_times, alignment_withdrawals_s=withdrawals,
                   aligned_s=aligned, join_to_aligned_s=aligned-join,
                   first_signal_to_end_max_slot_error_m=error[:,since_first].max(),
                   first_signal_to_end_all_four_within_10m_percent=100.*fits[since_first].mean(),
                   max_physical_slot_error_before_signal_10s_m=err_at_signal,
                   last_ack_s=ack.max(), hold_s=leave, straight_s=straight,
                   waiting_for_tangent_s=straight-aligned, exit_course_deg=bearing,
                   join_radius_m=radius, measured_radius_after_signal_m=on_circle.mean(),
                   turns_from_signal_to_exit=(turn_from_signal[-1]-turn_from_signal[0])/(2*np.pi),
                   s_curve_s=curve, bridge_s=bridge_start, s_curve_range_m=[across[during_curve].min(),across[during_curve].max()],
                   ellipse_s=ellipse, ellipse_semiaxes_m=[a,b], ellipse_turns=turns,
                   ellipse_measured_width_height_m=[np.ptp(x)*a,np.ptp(y)*b],
                   min_3d_separation_m=raw_dist[pair,when], closest_pair=PAIRS[pair],
                   closest_time_s=time[when],
                   avoidance_handoffs=sum(e["event"]=="avoidance" for e in events),
                   after_exit_mean_slot_error_m=error[:,after].mean(),
                   after_exit_95th_slot_error_m=np.percentile(error[:,after],95),
                   after_exit_samples=int(after.sum()),
                   after_exit_all_four_within_10m_samples=int(fits[after].sum()),
                   after_exit_min_3d_separation_m=distances[:,after].min(),
                   after_exit_max_slot_error_m=error[:,after].max(),
                   after_exit_all_four_within_10m_percent=100.*fits[after].mean(),
                   after_signal_all_four_within_10m_percent=100.*fits[grid>=aligned].mean())
    checks = dict(parallel_start=initial>=300 and np.ptp(headings)<.01,
                  ready_before_join=fw.max()<=stable.max()<=join,
                  simultaneous_join=np.max(np.abs(purs-join))<.15,
                  independently_formed=entered is not None and err_at_signal<=TOL,
                  all_received=np.max(np.abs(ack-aligned))<.15,
                  east_tangent=abs(bearing-90.)<3 and np.max(np.abs(on_circle-radius))<20,
                  s_curve=across[during_curve].min()<-60 and across[during_curve].max()>60,
                  ellipse_completed=turns>=1 and np.max(np.abs(np.hypot(x,y)-1))<.06)
    summary["checks"] = {name:bool(ok) for name,ok in checks.items()}
    summary["sequence_verified"] = all(checks.values())
    return dict(summary=summary, events=events, phases=phase_rows, time=time, pos=pos, grid=grid,
                tracks=tracks, yaw=yaw, slots=slots, error=error, distances=distances, forward=forward)


def decorate(ax, xlabel="동쪽 위치 (m)", ylabel="북쪽 위치 (m)"):
    ax.set_axisbelow(True)
    ax.grid(True, lw=.7, color="#d9e2eb", alpha=.78)
    ax.set_xlabel(xlabel, labelpad=7)
    ax.set_ylabel(ylabel, labelpad=7)
    ax.tick_params(length=3, labelsize=10.5)
    ax.spines[["right","top"]].set_visible(False)


def triangle(xy, heading, size):
    axis = np.array([np.cos(heading), np.sin(heading)]) * size
    side = np.array([-axis[1], axis[0]]) * .33
    return np.array([xy+.63*axis, xy-.37*axis+side, xy-.37*axis-side])


def aircraft(ax, xy, yaw, size, i):
    poly = Polygon(triangle(xy, yaw, size), closed=True, fc=COLORS[i], ec="white",
                   lw=.75, zorder=9)
    ax.add_patch(poly)
    return poly


def handles():
    return [Line2D([],[],color=c,lw=2.6,label=name) for c,name in zip(COLORS,NAMES)]


def key(ax, items, **options):
    legend = ax.legend(handles=items, labelcolor=INK, facecolor="white", edgecolor="#e2eaf2",
                       borderpad=.6, columnspacing=1.3, handlelength=1.6,
                       handletextpad=.45, **options)
    legend.set_zorder(30)
    return legend


def route_map(result, output, detail):
    summary, grid = result["summary"], result["grid"]
    time,pos = result["time"],result["pos"]
    t_join, aligned, straight = [summary[name+"_s"] for name in ("join","aligned","straight")]
    cutoff = min(straight+60., grid[-1]) if detail else grid[-1]
    mask = time <= cutoff
    xy = pos[:,mask,:2][:,:,::-1]
    fig, ax = plt.subplots(figsize=((14.5,8.1) if detail else (19.5,6.55)),layout="constrained")
    decorate(ax)
    ax.set_aspect("equal", adjustable="box")
    for i in (4,3,1,2,0):
        ax.plot(*xy[i].T,color=COLORS[i],lw=2.15 if not i else 1.52,zorder=4)
        ax.plot(*xy[i,0],marker="o",ms=6,markerfacecolor="white",mec=COLORS[i],mew=1.6,zorder=7)
        idx = np.searchsorted(grid,t_join)
        ax.plot(*result["tracks"][i,idx,:2][::-1],marker="s",mfc="white",mec=VIOLET,ms=6,mew=1.4,zorder=8)
    # Overlay measurements only at the specified wall-log events.
    milestones = [(aligned,"D",VIOLET,"편대 형성 완료"),(straight,"o",INK,"선회 이탈")]
    if summary["first_aligned_s"] < aligned:
        milestones[0] = (aligned,"D",VIOLET,"편대 재확정")
        milestones.insert(0,(summary["first_aligned_s"],"P","#8b4461","최초 합류"))
    for t,marker,color,_ in milestones:
        j = np.searchsorted(grid,t)
        ax.plot(*result["tracks"][0,j,:2][::-1],marker=marker,mec=color,mew=2.,mfc="white",ms=8,zorder=12)
    def mark(t, ids, size):
        if t > cutoff:
            return
        j = np.searchsorted(grid,t)
        for i in ids:
            aircraft(ax,result["tracks"][i,j,:2][::-1],result["yaw"][i,j],size,i)
    mark(.36*t_join, range(5), 74 if detail else 97)
    mark(t_join+48, range(5), 75 if detail else 95)
    mark(t_join+119, range(5), 58 if detail else 74)
    mark(straight+49, range(5), 43 if detail else 57)
    if not detail:
        mark(summary["s_curve_s"]+25.,range(5),57)
        mark(summary["s_curve_s"]+83.,range(5),57)
        mark(summary["ellipse_s"]+54.,range(5),57)
        mark(summary["ellipse_s"]+150.,range(5),57)
    entries = handles()
    for _,symbol,color,label in [(t_join,"s",VIOLET,"동시 제어 시작")]+milestones:
        entries.append(Line2D([],[],marker=symbol,mfc="white",mec=color,mew=1.5,ls="none",label=label))
    key(ax,entries,loc="upper center",ncol=len(entries),fontsize=11.1)
    lo,hi = xy.min(axis=(0,1)), xy.max(axis=(0,1))
    ax.set_xlim(lo[0]-165,hi[0]+185)
    ax.set_ylim(lo[1]-155,hi[1]+(400 if detail else 475))
    save(fig,output/("rendezvous_tracks" if detail else "flight_tracks"))


def snapshots(result, output):
    # World-oriented views centered at the measured leader, with no rotation.
    s = result["summary"]
    fig, axes = plt.subplots(1,3,figsize=(17.5,6.55),layout="constrained")
    for ax,t,name in zip(axes,(s["aligned_s"],s["straight_s"]+45.,s["ellipse_s"]+47.),
                         ("편대 재확정" if s["alignment_withdrawals_s"] else "편대 형성 완료",
                          "직진 비행", "타원 선회")):
        k = np.searchsorted(result["grid"],t)
        ref = result["tracks"][0,k,:2][::-1]
        actual = result["tracks"][:,k,:2][:,::-1]-ref
        slots = result["slots"][:,k,::-1]-ref
        decorate(ax,"대장기 기준 동쪽 거리 (m)","대장기 기준 북쪽 거리 (m)" if ax is axes[0] else "")
        ax.set_aspect("equal")
        ax.set_xlim(-125,125)
        ax.set_ylim(-125,147)
        ax.set_xticks(np.arange(-100,101,50))
        ax.set_yticks(np.arange(-100,101,50))
        ax.text(.045,.955,name,ha="left",va="top",transform=ax.transAxes,
                color=INK,weight="bold",fontsize=13)
        for pair in ([0,1,2],[0,3,4]):
            ax.plot(*actual[pair].T,color="#8296a9",ls="--",lw=1)
        for i in range(5):
            track = result["tracks"][i,k-2*HZ:k+1,:2][:,::-1]-ref
            ax.plot(*track.T,color=COLORS[i],lw=1.3,alpha=.55)
            if i:
                ax.add_patch(plt.Circle(slots[i-1],TOL,fc="none",ec="#607890",ls=(0,(3,2)),lw=1.2))
            aircraft(ax,actual[i],result["yaw"][i,k],13,i)
            # Offset the labels sideways from the recorded heading.
            direction = result["forward"][k]
            outward = np.array([direction[0],-direction[1]])*(1 if i<=2 else -1)
            if not i:
                outward = -direction[::-1]
            ax.annotate(NAMES[i],actual[i],xytext=outward*23,textcoords="offset points",
                        ha="center",va="center",color=INK,fontsize=9.8,zorder=20,
                        bbox=dict(boxstyle="round,pad=.07",fc="white",ec="none",alpha=.88))
        key(ax, [Line2D([],[],marker="o",ls="none",mfc="none",mec="#607890",
                        label="목표 위치 반경 10 m")],loc="lower right",fontsize=9.3)
    save(fig,output/"formation_snapshots")


def errors(result, output):
    g,s,values = result["grid"],result["summary"],result["error"]
    fig,axes = plt.subplots(2,1,figsize=(14,7.8),layout="constrained")
    first = s["first_aligned_s"]
    for ax,start,end in [(axes[0],s["join_s"],first),(axes[1],first,g[-1])]:
        decorate(ax,"합류 제어 시작 후 경과 시간 (s)" if ax is axes[1] else "","목표 위치 오차 (m)")
        for i in range(1,5):
            ax.plot(g-s["join_s"],values[i-1],color=COLORS[i],lw=1.4)
        ax.set_xlim(start-s["join_s"],end-s["join_s"])
        m = (g>=start)&(g<=end)
        ax.set_ylim(0,max(14,np.max(values[:,m])*1.32))
        ax.axhline(TOL,ls="--",color=INK,lw=1.)
        key(ax,handles()[1:]+[Line2D([],[],ls="--",color=INK,label="10 m 기준")],
            loc="upper right",ncol=5,fontsize=10)
    for t,restored in zip(s["alignment_withdrawals_s"],s["alignment_times_s"][1:]):
        axes[1].axvspan(t-s["join_s"],restored-s["join_s"],color="#f0dccb",alpha=.50,zorder=0)
        axes[1].text((t+restored)*.5-s["join_s"],axes[1].get_ylim()[1]*.90,
                     "재정렬",ha="center",color="#995224",fontsize=9.5)
    for key_name,label in (("straight_s","직진"),("s_curve_s","S자"),("ellipse_s","타원")):
        x = s[key_name]-s["join_s"]
        axes[1].axvline(x,color="#718497",ls=":",lw=1.1)
        axes[1].text(x+3,axes[1].get_ylim()[1]*.814,label,color=INK,fontsize=10)
    save(fig,output/"formation_errors")


def animate(result, output):
    """Replay the five physical poses with a common time cursor and a detail view."""
    from matplotlib.animation import FFMpegWriter
    s,g = result["summary"],result["grid"]
    tracks,yaw = result["tracks"],result["yaw"]
    fig = plt.figure(figsize=(16,9),facecolor="white")
    ax = fig.add_axes([.067,.448,.907,.534])
    zoom = fig.add_axes([.065,.079,.322,.276])
    err = fig.add_axes([.46,.087,.509,.266])
    for a in (ax,zoom):
        a.set_aspect("equal",adjustable="box")
    decorate(ax)
    decorate(zoom,"대장기 기준 동쪽 거리 (m)","북쪽 거리 (m)")
    decorate(err,"합류 제어 시작 후 경과 시간 (s)","목표 위치 오차 (m)")
    xy = tracks[:,:,:2][:,:,::-1]
    lo = xy.min(axis=(0,1))
    hi = xy.max(axis=(0,1))
    ax.set_xlim(lo[0]-180,hi[0]+180)
    ax.set_ylim(lo[1]-180,hi[1]+660)
    key(ax,handles(),loc="upper center",ncol=5,fontsize=11)
    key(err,handles()[1:],loc="upper right",ncol=4,fontsize=10)
    key(zoom,[Line2D([],[],marker="o",mfc="none",color="#627c92",ls="none",
                     label="목표 위치")],loc="upper left",fontsize=9)
    hist = []
    nose,closeup,targets = [],[],[]
    t_join = s["join_s"]
    err.set_xlim(g[0]-t_join,g[-1]-t_join)
    err.set_yscale("symlog", linthresh=10.)
    err.set_ylim(0,5500)
    levels = [0,5,10,50,200,1000]
    err.set_yticks(levels,labels=list(map(str,levels)))
    err.axhline(10.,lw=1.3,color="#68818d",ls="--")
    for i,c in enumerate(COLORS):
        ax.plot(*xy[i].T,color="#e2e8ee",lw=1.05)
        hist.append(ax.plot([],[],c=c,lw=1.55 if i else 2.2,zorder=4)[0])
        nose.append(aircraft(ax,xy[i,0],yaw[i,0],97,i))
        closeup.append(aircraft(zoom,[0.,0.],yaw[i,0],15,i))
        if i:
            targets.append(zoom.plot([],[],marker="o",mfc="none",mec="#627c92",ms=14,mew=.95,ls="none")[0])
            err.plot(g-t_join,result["error"][i-1],color=c,lw=1.25)
    cursor = err.axvline(g[0]-t_join,color=INK,lw=1.55)
    stage = ax.text(.02,.922,"",transform=ax.transAxes,color=INK,fontsize=13,weight="bold")
    clock = ax.text(.98,.922,"",transform=ax.transAxes,color=INK,ha="right",fontsize=13)
    stages = [(0.,"평행 순항"),(t_join,"선회 중 합류"),
              *((t,"편대 형성 완료") for t in s["alignment_times_s"]),
              *((t,"편대 재정렬") for t in s["alignment_withdrawals_s"]),
              (s["straight_s"],"편대 직진"),(s["s_curve_s"],"S자 비행"),
              (s["bridge_s"],"편대 직진"),(s["ellipse_s"],"타원 선회")]
    stages.sort()
    # Fixed increment in Gazebo time throughout the replay. Freeze the last pose.
    frames = np.r_[np.arange(0,len(g),HZ),np.full(30,len(g)-1)]
    writer = FFMpegWriter(fps=24,codec="libx264",extra_args=["-preset","veryfast","-crf","17",
                                                             "-pix_fmt","yuv420p","-movflags","+faststart"])
    with writer.saving(fig, str(output/"flight_replay.mp4"), dpi=100):
        for j in frames:
            stage.set_text(next(label for when,label in stages[::-1] if when<=g[j]))
            clock.set_text(f"{g[j]:.0f} s    ·    24배속")
            cursor.set_xdata([g[j]-t_join]*2)
            relative = xy[:,j]-xy[0,j]
            extent = max(134.,1.24*np.abs(relative).max())
            zoom.set_xlim(-extent,extent)
            zoom.set_ylim(-extent,extent)
            for i in range(5):
                hist[i].set_data(*xy[i,:j+1].T)
                nose[i].set_xy(triangle(xy[i,j],yaw[i,j],96 if extent>240 else 46))
                closeup[i].set_xy(triangle(relative[i],yaw[i,j],extent*.13))
                if i:
                    slot = result["slots"][i-1,j,::-1]-xy[0,j]
                    targets[i-1].set_data([slot[0]],[slot[1]])
                    targets[i-1].set_markersize(max(3.,14.*134./extent))
                    targets[i-1].set_visible(g[j]>=t_join)
            writer.grab_frame()
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--movie",action="store_true")
    args = parser.parse_args()
    result = evaluate(args.run)
    args.output.mkdir(exist_ok=True,parents=True)
    summary = json.dumps(result["summary"],ensure_ascii=False,indent=2,allow_nan=False,default=scalar)
    (args.output/"summary.json").write_text(summary+"\n")
    print(summary,flush=True)
    for field,name in (("events","events"),("phases","phase_metrics")):
        rows = result[field]
        write_csv(args.output/f"{name}.csv",list(rows[0]),rows)
    for detail in (True,False):
        route_map(result,args.output,detail)
    snapshots(result,args.output)
    errors(result,args.output)
    if args.movie:
        animate(result,args.output)
    if not result["summary"]["sequence_verified"]:
        raise SystemExit("One or more sequence checks failed. See summary.json.")


if __name__=="__main__":
    main()
