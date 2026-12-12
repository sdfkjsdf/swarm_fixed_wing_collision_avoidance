"""Compare two leader-follower flights using synchronous Gazebo model origins."""
import argparse
import csv
from decimal import Decimal
from itertools import combinations
from pathlib import Path
import re

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

LABELS = ('Baseline', 'Avoidance')
SIDES = np.array([1.,1.,-1.,-1.])
ALONG = np.array([50.,100.,50.,100.]) / np.sqrt(2.0)
PAIRS = list(combinations(range(5),2))
FORMATION_ACTIVATED = r"(?:activated|활성화)"


def load(run, shadow_only, guidance='leader_follower', *, selection_disabled=False):
    activation = []
    exits = []
    overrides = []
    pattern = re.compile(r'^\[[^\]]+\] \[([\d.]+)\].*\[Formation\] ' + FORMATION_ACTIVATED, re.M)
    for vehicle in range(5):
        log = (run/f'guidance_{vehicle}.log').read_text(errors='replace')
        if f'{guidance} vehicle={vehicle} leader=0' not in log:
            raise ValueError(f'{run}: aircraft {vehicle} did not select leader-follower guidance')
        if selection_disabled:
            if ('distributed maneuver selection: enabled=1' in log
                    or 'orbit command handoff avoidance' in log
                    or 'collision-avoidance override:' in log):
                raise ValueError(f'{run}: unexpected active selection or override on {vehicle}')
        elif f'distributed maneuver selection: enabled=1 shadow_only={int(shadow_only)} ' not in log:
            raise ValueError(f'{run}: unexpected collision-avoidance policy for aircraft {vehicle}')
        match = pattern.search(log)
        if match is None:
            raise ValueError(f'{run}: aircraft {vehicle} never joined formation')
        activation.append(int(Decimal(match[1])*10**9))
        deactivations = re.findall(r'^\[[^\]]+\] \[([\d.]+)\].*\[Formation\] (?:deactivated|비활성화)', log, re.M)
        exits.extend(stamp for x in deactivations if (stamp := int(Decimal(x)*10**9)) >= activation[-1])
        overrides.extend(int(Decimal(x)*10**9) for x in re.findall(
            r'^\[[^\]]+\] \[([\d.]+)\].*\[Formation\] collision-avoidance override:', log, re.M))
    data=np.genfromtxt(run/'gazebo_truth.csv',delimiter=',',names=True)
    if exits:
        data = data[data['receive_wall_ns'] < min(exits)]
    if data.size < 2:
        raise ValueError(f'{run}: insufficient common active physics samples')
    wall=data['receive_wall_ns']
    time=data['sim_s']
    if not (np.all(np.diff(wall)>0) and np.all(np.diff(time)>0)
            and wall[0] <= max(activation) < wall[-1]):
        raise ValueError(f'{run}: ground truth does not cover all-aircraft activation')
    start=np.interp(max(activation),wall,time)
    tracked=np.stack([np.column_stack([data[f'{axis}{i}'] for axis in ('north','east','down')])
                      for i in range(5)])
    return time-start,tracked,np.interp(overrides,wall,time)-start

def score(run, data, grid):
    time,traj,override = data
    # Allow interpolation between adjacent Gazebo measurements only.
    used = (time>=grid[0]-.3) & (time<=grid[-1]+.3)
    gap = np.max(np.diff(time[used]))
    if gap > .3:
        raise ValueError(f'{run}: ground truth gap {gap:.2f}s')
    tracks=np.array([[np.interp(grid,time,axis) for axis in path.T] for path in traj]).transpose(0,2,1)
    distances=np.array([np.linalg.norm(tracks[a]-tracks[b],axis=1) for a,b in PAIRS])
    pair,t=np.unravel_index(np.argmin(distances),distances.shape)
    # Use the leader's horizontal ground track, as in the flight guidance.
    velocity=np.gradient(tracks[0,:,:2],grid,axis=0)
    speed=np.linalg.norm(velocity,axis=1)
    if np.min(speed)<1:
        raise ValueError(f'{run}: leader ground track undefined')
    forward=velocity/speed[:,None]
    right=np.column_stack((-forward[:,1],forward[:,0]))
    slots=tracks[0,:,:2]+ALONG[:,None,None]*(forward[None,:,:]+SIDES[:,None,None]*right[None,:,:])
    error=np.linalg.norm(tracks[1:,:,:2]-slots,axis=2)
    minimum=distances.min(axis=0)
    below=minimum < 10.
    below_fraction = (below[:-1].astype(float) + below[1:].astype(float)) / 2.0
    seconds_below = np.dot(below_fraction, np.diff(grid))
    tail=grid >= grid[-1]-10.0
    return dict(flight=run.name, duration_s=grid[-1],minimum_3d_m=minimum[t],
        minimum_model_height_m=-tracks[:,:,2].max(),
        closest_pair=f'{PAIRS[pair][0]}-{PAIRS[pair][1]}',closest_time_s=grid[t],
        entered_below_10m=int(below.any()), seconds_below_10m=round(seconds_below,3),
        mean_horizontal_slot_error_m=error.mean(),last10s_mean_horizontal_slot_error_m=error[:,tail].mean(),
        logged_override_in_window=int(np.any((override>=0)&(override<=grid[-1]))),
        max_truth_gap_s=gap),minimum,error.mean(axis=0)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('baseline',type=Path)
    p.add_argument('avoidance',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--seconds',type=float,default=60.)
    args=p.parse_args()
    if args.seconds < 10:
        p.error("the final ten-second slot metric requires at least ten seconds")
    runs=[args.baseline,args.avoidance]
    records=[load(run, shadow_only) for run, shadow_only in zip(runs, (True, False))]
    grid=np.arange(round(args.seconds*20)+1)/20
    if any(time[-1]<grid[-1] for time,_,_ in records):
        raise ValueError('Both flights must cover the requested simulation interval')
    results=[score(run,rec,grid) for run,rec in zip(runs,records)]
    args.output.mkdir(exist_ok=True, parents=True)
    with (args.output/'comparison.csv').open('w',newline='') as handle:
        writer=csv.DictWriter(handle,fieldnames=list(results[0][0]))
        writer.writeheader()
        for row,_,_ in results:
            writer.writerow(row)
            print(row)
    np.savetxt(args.output/'history.csv', np.column_stack([grid,results[0][1],results[1][1],results[0][2],results[1][2]]),
               delimiter=',', header='sim_s,baseline_min_m,avoidance_min_m,baseline_slot_error_m,avoidance_slot_error_m', comments='')
    fig,axes=plt.subplots(2,1,figsize=(8.4,5.8),sharex=True,layout='constrained')
    for label,color,(_,minimum,slot_error) in zip(LABELS,['#606970','#146596'],results):
        axes[0].plot(grid,minimum,label=label,color=color)
        axes[1].plot(grid,slot_error,label=label,color=color)
    axes[0].axhline(10.,label='10 m separation',color='#b04727',ls='--')
    axes[0].set_ylabel('Minimum 3D separation (m)')
    axes[1].set_ylabel('Mean horizontal slot error (m)')
    axes[1].set_xlabel('Time since all five aircraft entered formation (s)')
    for ax in axes:
        ax.legend(loc='best')
        ax.grid(alpha=.2)
    for ext in ('svg','png'):
        fig.savefig(args.output/f'leader_follower.{ext}',dpi=170)
    plt.close(fig)

if __name__=='__main__':
    main()
