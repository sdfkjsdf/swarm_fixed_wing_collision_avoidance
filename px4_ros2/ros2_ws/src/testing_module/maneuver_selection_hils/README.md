# Five-aircraft maneuver-selection HILS

This test asset drives five fixed-wing vehicles through intersecting paths. It
is not a formation controller. The original pattern uses one common NED point;
the `opposite_edge_crossing` pattern assigns each vehicle a different
destination on the opposite edge of the initial pentagon. Both compare actual
minimum pair separation with and without the distributed maneuver-selection
override.

The production default remains `test_guidance_mode=flocking`. This scenario
selects `point_convergence` only through its test YAML.

## One case

```bash
# Apply the selected maneuver tuple.
scripts/run_point_convergence_case.sh avoidance

# Keep the selector in shadow mode for a baseline bag.
scripts/run_point_convergence_case.sh baseline

# Cross the center and continue to five opposite-edge destinations.
scripts/run_opposite_edge_crossing_case.sh avoidance

# Use the production FlockingGuidance with the formation HILS spawn/config.
scripts/run_flocking_case.sh avoidance

# Reuse the 250 m-radius pentagon spawn and run FlockingGuidance only.
FLOCKING_LAYOUT=pentagon scripts/run_flocking_case.sh baseline

# The HILS default evaluates all 7^5 = 16,807 roll combinations.
scripts/run_point_convergence_case.sh avoidance

# Explicit comparison only: restore Current Best + two alternates.
MANEUVER_SEARCH_MODE=heuristic scripts/run_point_convergence_case.sh avoidance
```

The opposite-edge mapping is cyclic: vehicle 0 targets the midpoint of the
initial positions of vehicles 2 and 3, vehicle 1 targets 3 and 4, and so on.
The resulting common-NED targets are stored in each run's summary and rendered
as five color-matched stars in the PNG and MP4.

The flocking case reuses `testing_module/formation_hils/config/spawn_config.yaml`,
production `collision_avoidance/config/flocking_params.yaml`, and
`test_guidance_mode=flocking`. It does not add a test-only flocking controller.
The avoidance form uses the same installed
`collision_avoidance/config/amac_distributed_formation.yaml` AMAC policy on
local and onboard workers. It is still a research configuration rather than a
flight-qualified policy, but there is no test-only copy that can drift from the
onboard image.
The first smoke case starts the five vehicles in a 35 m-spaced line with a
common northbound course and checks whether the normal 30 m flocking spacing
causes any unnecessary V4 override.
`FLOCKING_LAYOUT=pentagon` keeps that same production controller and northbound
initial course but reuses the existing 250 m-radius pentagon spawn and common-
NED transform. In `baseline` mode, collision avoidance remains shadow-only so
the measured separation is attributable to flocking guidance alone.

Run the two execution policies as separate SILS cases with the same scenario
configuration. The AMAC case uses the strict `AD < 0` activation boundary;
the 10 m DSD remains inside MASD and is not added again as an AD threshold.

```bash
scripts/run_execution_policy_comparison.sh
```

The generated run IDs end in `_amac_ad_0m` and `_mode_b_cbf`.
The first case uses legacy AMAC selection with `AD < 0`; the second
selects `closed_form_backup_mode_b` under `continuous_v4`. Its independent
Left/Right backup certificates and scalar interpolation define the primary
safety path; it is not combined with the legacy-only `horizon_gated_v4`
supervisor.
An empty V4 safe set remains an explicit infeasible diagnostic and is not
reported as a safety guarantee.

The runner starts five headless PX4 SITL instances, one DDS agent per instance,
the shared-coordinate transformer, and one guidance node per aircraft. It
records first and performs all analysis after the bag has been finalized.
The run is rejected unless all five vehicles enter the mode lifecycle that
executes `point_convergence` after fixed-wing transition and stabilization.

## Hybrid one-Raspberry-Pi HILS

The hybrid runner keeps Gazebo, five PX4 SITL instances, five MicroXRCEAgents,
the common-coordinate transformer, rosbag, and guidance workers 1..4 on the
local PC. Guidance worker 0 runs in the same built image on one Raspberry Pi.
Both locations invoke the installed `run_guidance_vehicle.sh`; only the vehicle
ID and execution host differ.

Build `collision-avoidance:distributed` from the same Git commit on the
Raspberry Pi, ensure passwordless SSH and Docker access work, then run locally:

```bash
REMOTE_SSH_TARGET=ubuntu@192.168.1.50 \
REMOTE_DOCKER_IMAGE=collision-avoidance:distributed \
FLOCKING_LAYOUT=pentagon \
RUN_ID=hybrid_1rpi_4local_formation_200s \
RUN_DURATION_SECONDS=200 \
scripts/run_hybrid_1rpi_4local_case.sh avoidance
```

For the nominal-step hybrid experiment, use the installed
`collision_avoidance/config/amac_nominal_step_hybrid.yaml` as
`AMAC_POLICY_CONFIG` with the same package revision on both hosts.
The hybrid profile keeps the individual return checks and 18 m flocking
target. It leaves Gazebo lockstep off. Both sides need synchronized clocks
and the PX4 instances need the normal DDS timestamp translation.

The runner rejects duplicate or missing assignments: vehicle 0 is remote and
vehicles 1..4 are local exactly once. Remote stdout is retained as the local
`guidance_0.log`, so the existing activation-time checks and offline analyzer
are reused without a hybrid-only analysis path. Both hosts must use the same
`ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY=0`, compatible RMW implementations, and a
network that carries the required DDS discovery and data traffic.

If the LAN blocks multicast discovery, run a Fast DDS Discovery Server on the
local PC and pass its unicast address to the hybrid runner. The remote launcher
forwards both variables into the temporary Raspberry Pi container:

```bash
# Local terminal 1: leave this process running during the test.
source /opt/ros/humble/setup.bash
fastdds discovery -i 0 -l 192.168.50.25 -p 11811

# Local terminal 2: use the same server for all local and remote workers.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DISCOVERY_SERVER=192.168.50.25:11811
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0

REMOTE_SSH_TARGET=agent0@192.168.50.73 \
REMOTE_DOCKER_IMAGE=collision-avoidance:distributed \
FLOCKING_LAYOUT=pentagon \
RUN_ID=hybrid_1rpi_4local_formation_smoke \
RUN_DURATION_SECONDS=55 \
scripts/run_hybrid_1rpi_4local_case.sh avoidance
```

`ROS_DISCOVERY_SERVER` changes discovery only; DDS data still uses the normal
host-network interfaces. The Docker image does not need to be rebuilt when
only this runtime variable changes.

The evaluation epoch is the latest of those five activation timestamps. All
odometry, decisions, plots, metrics, and video before that common
point-convergence epoch are excluded. The `FormationMode` class name is only
the existing execution container; this HILS explicitly verifies that its
configured guidance is `point_convergence`, not flocking.

Generated artifacts are grouped by run ID:

- `result/rosbag/<run_id>`
- `result/summary/<run_id>/summary.json`
- `result/summary/<run_id>/separation_history.csv`
- `result/plot/<run_id>/actual_maneuver_overview.png`
- `result/video/<run_id>/actual_maneuver.mp4` (opt-in only)

To rebuild the plot and video without rerunning Gazebo:

```bash
scripts/process_point_convergence_bag.sh <run_id>

# Generate the MP4 only after explicitly requesting it.
GENERATE_VIDEO=true scripts/process_point_convergence_bag.sh <run_id>
```

PNG/CSV/JSON generation is the development default. MP4 rendering is disabled
unless `GENERATE_VIDEO=true` is set, because long scenarios otherwise spend
most of their post-processing time encoding frames.

### Trajectory transport and common-time peer state

With the seven-candidate interaction graph, each aircraft publishes the initial
library of each 250 ms epoch on `/common/px4_N/trajectory_intent` as one
`TrajectoryIntentBatch`. That same library stays fixed for distributed scoring.
Intermediate 50 ms refreshes use `/common/px4_N/trajectory_intent/selected`
and the smaller `TrajectoryIntent` message. A normal complete epoch therefore
carries 7 + 1 + 1 + 1 + 1 trajectories. Local generation still keeps all seven
candidates available. Each message includes its own state, covariance, source
time and last published control. The single curve represents the selected
candidate, or the continuous Recovery command during Recovery. Before the
first selection the bootstrap candidate is level roll. If a selected curve
cannot be constructed the sender retains the full batch as a fallback.

Use matching builds on every peer. A single update never completes a missing
library. The receiver checks candidate ID and input revision for live monitoring
and keeps the original report times for freshness checks. The guidance tracker
passes its compensated state to the live monitor for the same peer, epoch,
source time and held command. Only the remaining interval is propagated.
If no compatible tracker estimate is available, the execution model aligns
the source independently. Within a decision the live prediction is shared by
nominal return and Recovery. Frozen scoring uses the common transmitted data
so local odometry cannot change the agreed library. Stage-1 odometry DCPA
retains its independent measurement history.

When stopped diagnostics are enabled, `[stop-peer-alignment]` reports the
receiver, peer, tracker uses, independent evaluations and same-pass cache hits.
Record both topics when auditing communication. The three-candidate and V4
transport paths retain their original batch cadence.

HILS validation publishes all seven lateral candidates per aircraft and
evaluates all `7^5 = 16,807` combinations by default. Pair trajectory
calculations are cached as ten aircraft pairs times `7 x 7 = 490` unique pair
evaluations before the joint combinations are reduced to the best result.

`MANEUVER_SEARCH_MODE=heuristic` is retained only for an explicit comparison.
It keeps the current best candidate and ranks two alternates by worst pairwise
AD, then evaluates `3^5 = 243` joint combinations. It is not used implicitly by
the HILS runner.

Selection and execution are separate. Selection proposals are refreshed at
4 Hz, while the existing 20 Hz trajectory refresh monitors ownship-versus-
threat AD. Under `amac_ad_threshold`, `AD < 0` starts avoidance. The default
AMAC policy has two independent checks during avoidance.

**Stage 1 — Is the original conflict clear?** Wadley et al. (2013),
*Development of an Automatic Aircraft Collision Avoidance System for Fighter
Aircraft*, §IV.A, p. 10 (AIAA 2013-4727), describe an alternative to the
range-rate and timeout rule in Turner et al. (2012), §4.6. The alternative
compares the predicted closest approach with the original activation
criterion. The papers do not name this rule “DCAS”.

For each affected ownship–peer pair, let `r` and `v` be its relative 3D
position and velocity at the same time. The project evaluates
`t_CPA = max(0, -dot(r,v)/dot(v,v))` and `DCPA = norm(r + v*t_CPA)`.
Equal velocities or a closest approach in the past use current range.
There is no 4.5 s cutoff on this projection. The comparison is strict.
Every affected pair must satisfy `DCPA > MASD_at_first_trigger`.

Project choices include tracking directly unsafe peers and the originators
of new coordinated requests. A newly affected peer gets its own threshold.
Changes of maneuver do not overwrite earlier thresholds. The result,
`cpa_clear`, is rechecked until handoff and may revert to false.

**Stage 1 state source for the individual AMAC policy**

Both switches default to false. Enable at most one. The flight controller
and the selection worker must share the same time base.

| Configuration | Ownship and peer state sources |
| --- | --- |
| Both off | Ownship EKF sample within two trajectory refresh periods, plus peer trajectory state aligned using its reported execution input. |
| `amac_dcpa_use_compensated_belief: true` | Same sources with the age check applied to the compensated EKF publication. The raw sample must still postdate the trigger and fit `maximum_belief_delay_us`. |
| `amac_dcpa_use_odometry: true` | Common-NED `vehicle_odometry` position and velocity for both ownship and every affected peer. |

For the odometry trial, point `AMAC_POLICY_CONFIG` at
[the SITL profile](config/amac_dcpa_odometry_sitl.yaml). It keeps the
18 m flocking target and roll-damping Recovery. The worker receives the
existing Formation subscriptions to `/common/px4_<id>/trans_vehicle_odometry`
through a separate queue. An odometry callback cannot trigger a new
trajectory prediction. At the scheduled decision time, the worker selects
the newest non-future sample per aircraft and advances each position to
that time using its measured NED velocity. Both sample timestamps must
postdate the pair's first trigger. The freshness bound is two trajectory
refresh periods (100 ms by default). A missing or stale track, invalid
frame, non-finite vector or queue overflow blocks clearance. An estimator
reset discards that aircraft's older history. There is no fallback to
Belief in the odometry check.

All three configurations use Belief and its covariance for prediction,
AD, the original per-pair MASD, the nominal handoff forecast and the
Recovery command forecast. Only the instantaneous stage-1 check changes.

**Existing handoff check — Can nominal guidance resume?**
The return policy checks each ownship–peer pair over the common horizon.
It uses the latest flocking or leader–follower command for ownship and
checks both nominal flight and continued avoidance for an active peer.
A conflict between two other aircraft does not veto release. No fleet
release vote is required. A fresh conflict request from the same
coordination component still blocks release.

The worker checks the committed avoidance candidates now and again after
one trajectory refresh (50 ms by default) of nominal ownship motion. The
projection uses the current commands and propagates state and uncertainty.
It cannot anticipate new guidance or a different coordinated selection.
The sweep profile requires both checks to pass continuously for 250 ms,
with at least 1 m of extra AD in the handoff check.
Missing inputs or a failed check reset the interval. There is no lockout.
Reason 4 denotes an individual return. During the active episode the
post-release margin covers the local checks performed up to the first
failing stage. An inactive all-nominal diagnostic may still be used by the
optional formation entry gate.

**Optional Recovery during the handoff interval**

The simulation parameter `amac_recovery_mode` has four values. It applies
to the individual AMAC policy with `amac_full_horizon_ad_enabled` enabled.

Keep the stage-1 source constant when comparing Recovery laws. The
original three-way Recovery experiment used compensated Belief throughout.
A 152 ms PX4 fusion delay alone prevents the raw 100 ms gate from opening.

| Value | Action after CPA clearance when the evaluated nominal return is unsafe |
| --- | --- |
| `disabled` (default) | Keep the coordinated emergency command. |
| `roll_damping` | Use a zero bank reference with proportional and derivative roll feedback. |
| `nearest_alignment` | Match the horizontal ground course of the peer with the smallest future 3D DCPA across all other aircraft. |
| `nominal_step` | Move the bank command toward the current nominal guidance command, with a freshly checked hold as a fallback. |

For alignment, the reference bank is
`atan2(0.55 * horizontal_speed * wrapped_course_error, g)`. Opposite
courses with an ambiguous turn direction use a zero reference. The two
controllers use `reference + 0.35 * (reference - roll) - 0.12 * roll_rate`.
The target bank is limited to 25 degrees and the command slews from the
previous command at up to 60 degrees per second. These experimental
gains and limits are project choices. Each PD update checks a single input.

Use `config/amac_nominal_step_sitl.yaml` for the experimental non-PD mode.
It preserves the safety margins, release dwell and odometry selection from
`config/amac_dcpa_odometry_sitl.yaml` and opts into Gazebo lockstep timing. The bank target comes from the current nominal
lateral acceleration and is clipped to ±25 degrees. The first step starts
from the actuator-limited emergency command. Later steps start from the
last accepted Recovery command. The slew rate is at most 60 degrees per
second and each update advances by at most one period (3 degrees at 50 ms).
Speed and altitude targets stay with the latched maneuver.

If the proposed step fails, the worker may recheck the last distinct
Recovery input against the latest state and peer reports. This applies
only during continuous Recovery with matching longitudinal targets and a
previous command no older than two periods. The worker evaluates at most
two inputs per update, without an optimizer. On first entry there is no
previous Recovery input to hold.

The command must pass the configured AD margin through the full horizon
against nominal and reported active peer commands. The worker also checks
next-tick DCPA for each affected pair. Loss of clearance or rejection of
all eligible inputs restores the latched emergency command. Recovery may
continue during the handoff dwell. If nominal guidance is already safe on
the first clear tick, Recovery is skipped.

**Late execution reports in nominal-step Recovery**

The existing `amac_nominal_step_hybrid.yaml` profile retains its original
behavior. A late report blocks a Recovery update. The individual handoff
uses its existing mode and trajectory checks without a separate report-age
gate. Both profiles log `peer_report_us` and `peer_state_us` alongside
`stamp_us` for holds and fallbacks. A zero stamp means that the source time
is unavailable. Compare each source time with the worker's decision time
to distinguish missing, early and delayed data.

For a separate HILS trial, select the installed
`collision_avoidance/config/amac_report_gap_hybrid.yaml` on both hosts.
It enables `amac_recovery_report_gap_hold` (default false). This option
requires `nominal_step`, full-horizon AD, independent DCPA odometry and
the exhaustive seven-roll test library.

In this trial all peer execution reports must have a nonzero timestamp no later
than the decision time and at most two refresh periods old (100 ms at
20 Hz) to enter Recovery, change the input or advance the nominal handoff
dwell. An incomplete evaluation resets that dwell. The hybrid profile
requires 250 ms of consecutive passing evaluations for handoff.

An aircraft already in Recovery can recheck its exact previous input for
up to two periods after the last complete evaluation. Holding never renews
this deadline. A missing local target requires fresh peer reports. The
following additional case covers a single late peer report.

- Its age must be over two and at most three periods (100–150 ms at 20 Hz).
  The last qualified report must indicate nominal flight and its nominal
  target must have been current at that instant. The local target is required.
- A complete seven-roll batch from that peer must be at most three periods
  old and carry the last published input. The worker checks full-horizon
  AD against the nominal trajectory, that input and all seven alternatives.
  The normal checks for every other peer remain in force.
- The worker checks measured DCPA for the delayed pair even if that peer
  did not trigger avoidance. Both odometry observations must postdate
  the report and be at most one period old. The current command monitor,
  episode DCPA and applicable next-step DCPA checks must also pass.

A successful hold logs `event=hold reason=report_gap`. A missing timestamp,
a future report, a delayed active peer, or insufficient evidence prevents
this hold. A failed check during Recovery restores the emergency command.
The extra period is a simulation hypothesis. Discrete alternatives cannot
cover every possible future control input. This policy does not alter the
default disabled Recovery mode.

**Simulation clock**

The `amac_sitl_lockstep` parameter defaults to false. Use it only with
the five local PX4 instances in one Gazebo Classic world. The scenario
runner sets `PX4_PARAM_UXRCE_DDS_SYNCT=0` for this profile and keeps
PX4 parameter writes in the run directory. The shared simulator sensor
clock then reaches all workers without a separate host-clock translation
per agent. The worker drains incoming data asynchronously and makes at
most one decision per local sensor instant. The nominal target retains
the observation time used by the controller, including on a repeated
publication. Hardware and remote guidance require their own time base.

The bag summary includes `selection_timing`. It reports first qualification,
repeated decision stamps, common epochs and the spread of first recorder
receipts per epoch. Receipt spread includes scheduling and transport.
Only worker-side traces can establish local cache contents at evaluation.

Outside lockstep, an asynchronous selection result or coordination
commit can require a decision between trajectory frames. The worker advances
the Belief and covariance to its local decision time using published input
history. Missing history prevents certification. Peer timestamps cannot advance
the local clock. A late report cannot authorize a new command or handoff.

After an actual Recovery abort, the first certified retry starts a confirmation
interval. A later certified command may resume Recovery after at least one
trajectory period (50 ms here), once every peer has reported execution status
dated after the first passing check. A failed check, clock regression or gap
longer than two periods restarts confirmation. The emergency command remains
in effect while confirmation is pending. This gate does not delay the first
Recovery entry, emergency fallback or a separately certified nominal handoff.

`command_execution_requested` covers both types of override.
`recovery_active` distinguishes Recovery from emergency execution.
`recovery_timestamp_us` dates the status report in either mode.
Peers use `recovery_input` when the flag is set. The discrete candidate
remains available as a fallback. Rebuild all participants and bag readers
together after the `ManeuverCoordination` interface change.

Under `continuous_v4`, AMAC activation and latching stay
disabled; every newly coordinated V4 tuple is eligible for execution.
Under `horizon_gated_v4`, AMAC activation remains separate and V4 execution is
controlled by the 4.5 s robust-cone horizon gate described above. V4
cutover uses a two-phase bootstrap: every aircraft first advertises that it can
generate a non-empty V4 candidate set while legacy intents remain available,
then V4 intents enter the existing distributed proposal/confirmation path.
Local readiness alone never enables command execution.

Active AMAC best replacement uses the HILS-only project policy in
`config/amac_dynamic_best.yaml`. The initial calibration values are
`Delta_cost_switch = 0.01` and `Delta_AD_switch = 1.0 m`. They are provisional
project values because the public Lockheed sources do not disclose numerical
`clearly superior` margins. The old command continues through proposal
agreement and an all-peer readiness exchange; the new command is applied as
one `ACTIVE(M1) -> ACTIVE(M2)` handoff without a Flocking sample or activation
timestamp reset.

```bash
scripts/run_flocking_case.sh avoidance
```

For the position-only `standard_vtol` series, freeze one plan **before** running
any flights. Each case independently places five aircraft uniformly in the
250 m disk centred at (east 300 m, north 300 m); reject a whole draw if any
ground-spawn centre distance is at or below 10 m. Heading, spawn height,
airframe, wind and control policy are unchanged. This is not a filter on
later encounters: keep takeoff/transition failures and non-convergent runs in
the trial count. No intentional communication delay is requested. Use the
usual hybrid network/image environment for a Pi run.

```bash
# From maneuver_selection_hils. Only the first command creates fixtures; no flight.
python3 scripts/random_formation_layout.py plan --seed 20261127 --count 30 \
  --output result/initial_conditions/standard_vtol_30.json
# When ready to fly an individual case (choose a fresh RUN_ID for repeats):
FLOCKING_LAYOUT=random FORMATION_PLAN="$PWD/result/initial_conditions/standard_vtol_30.json" \
  FORMATION_CASE_ID=1 RUN_ID=random_xy_01 RUN_DURATION_SECONDS=225 \
  scripts/run_hybrid_1rpi_4local_case.sh avoidance
```

The selected positions, seed and both simulator/transformer YAMLs are saved in
`result/log/<RUN_ID>/initial_layout/`. The saved JSON, not a fresh RNG draw,
determines the coordinates in each replay. Ground spawn and the first instant
all five are in Formation are different: report both separately when assessing
initial safety. The legacy line and pentagon cases remain the defaults.

Use `AMAC_POLICY_CONFIG=/absolute/path/to/another.yaml` to run a separately
recorded calibration. The public sources do not disclose those two numerical
margins, so every override remains a project parameter rather than a Lockheed
Martin value.

The analyzer now includes `formation_gate_diagnostics`. The invariant
`inhibited_while_command_active_count == 0` verifies that formation never ends
an active episode. The v2 hard-gate smoke improved the line-flocking minimum
separation to 9.502 m, but did not meet the 10 m DSD, and a point-collision
stress run reached 2.684 m. These are recorded failures, not evidence for
profile promotion; see
`md_file/LOCKHEED_FLOCKING_THREATWISE_INTEGRATION_PLAN.md`.

### Leader–follower crossing experiment

Select `test_guidance_mode=leader_follower` to use the horizontal guidance from
`fixed_wing_uav_0213`. Aircraft 0 flies straight at the preflight cruise speed.
In its ground-track frame, aircraft 1 and 2 track the +45° slots at 50 and
100 m, and 3 and 4 track the −45° slots at 50 and 100 m. Positive forward
offsets reproduce the original geometry. Followers use the time-aligned
leader track already available in FormationMode. They compute the LOS from
along-track and cross-track errors and cross-track error rate, retaining the
original lookahead and smooth roll limit. The reference's speed target goes
to the existing PX4 speed adapter. Leader track angle and rate are derived
from horizontal velocity. A follower with no usable leader enters the existing
cruise fallback and resets its course-rate history.

The test uses five simulated vehicles on one machine. The near followers
start on opposite sides of their assigned slots. The two conditions use the
same spawn, initial courses, Gazebo seed, 10 m desired separation and AMAC
policy. Baseline computes decisions in shadow mode. Avoidance also applies
the selected commands. The test uses neither a potential field nor a packet
delay relay.

Run these commands from the ROS workspace with the simulation bench idle.

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select collision_avoidance --symlink-install
source install/setup.bash
hils=src/testing_module/maneuver_selection_hils
export RESULT_ROOT="$PWD/leader_follower_results" GAZEBO_SEED=21301 LEADER_FOLLOWER_SCENARIO=straight
RUN_ID=lf_baseline bash "$hils/scripts/run_leader_follower_case.sh" baseline
RUN_ID=lf_avoidance bash "$hils/scripts/run_leader_follower_case.sh" avoidance
python3 "$hils/analysis/compare_leader_follower.py" \
  "$RESULT_ROOT/log/lf_baseline" "$RESULT_ROOT/log/lf_avoidance" "$RESULT_ROOT/comparison"
```

The comparison uses the first 60 simulated seconds after the last aircraft
enters Formation. It interpolates the five synchronous Gazebo poses at 20 Hz
and reports the minimum across all ten 3D pair distances, time below 10 m,
and mean horizontal distance from the four moving slots. The final ten-second
mean describes how closely the four followers regained their positions.
`comparison.csv`, `history.csv` and the Matplotlib figure are saved alongside
the individual flight summaries. Startup, membership, timing and sampling
checks must pass before counting a pair.

### Circular leader and cruise-to-join followers

Select `LEADER_FOLLOWER_SCENARIO=orbit` to run the eight-second cruise experiment.
The five vehicles take off from positions drawn uniformly inside the 250 m
disk around (300 m north, 300 m east), subject to the existing 10 m spawn
separation. Each vehicle completes its normal PX4 transition to fixed-wing.
The leader follows a clockwise vector field around a 350 m circle at 20 m/s.
The followers hold their preflight course for 8 s after their own formation-mode
entry. They then track slots 50 or 100 m diagonally aft on either side.
The velocity reference includes motion of the slots as the leader turns.
The orbit run holds the cruise altitude captured at transition through both
normal guidance and lateral avoidance. Avoidance may engage during either phase.

In the orbit scenario, the simulator reads the level-flight minimum from the
guidance profile into `FW_AIRSPD_MIN`. Each run has its own PX4 parameter and
ULog directory. Both normal and avoidance publications use the higher of the
commanded-turn floor and the floor for the latest valid ownship bank angle.
The measured-bank contribution is capped at the configured maximum EAS.
The airspeed CSV compares the five logged PX4 parameter values against the
guidance log and records command and sensor margins versus measured bank.
Offline attitude and the ROS odometry used for guidance are sampled independently.

A coordinated release checks predicted normal trajectories, the local return
while active peers continue maneuvering, and fresh affirmative votes from
all other aircraft. Only votes evaluated strictly after this aircraft's current
avoidance activation qualify. The selected post-return state must pass the
existing nonnegative AD check. Loss of execution qualification is separately
visible in the command handoff logs.

The launcher chooses a new seed unless `GAZEBO_SEED` is set. The seed and
initial positions are recorded under each run's `initial_layout/case.json`.
For one matched pair, run from the ROS workspace with its environment loaded.

```bash
hils=src/testing_module/maneuver_selection_hils
export LEADER_FOLLOWER_SCENARIO=orbit RESULT_ROOT="$PWD/orbit_results" GAZEBO_SEED=42701
for mode in avoidance baseline; do
    RUN_ID="orbit_${GAZEBO_SEED}_${mode}" bash "$hils/scripts/run_leader_follower_case.sh" "$mode"
done
python3 "$hils/analysis/evaluate_leader_follower_orbit.py" "$RESULT_ROOT" --seeds "$GAZEBO_SEED"
```

The evaluator uses the first 180 simulated seconds after all five enter formation
mode, and synchronizes all model origins from a single Gazebo physics topic.
Formation acquisition requires all four horizontal rear-slot errors to stay
within 10 m for 10 consecutive seconds. Orbit acquisition uses the same
duration and radial tolerance. Controller release flags, including shadow
decisions in baseline mode, and published command transitions are reported
separately. The trajectory figures cover the entire recorded common flight.

### Three leader laps, rendezvous and formation hold

The default leader-follower scenario is `three_lap`. A seed fixes the five
departures and the preflight headings. The leader starts within 250 m of the
orbit centre. Each follower starts 6.8–7.8 km away on an inbound course.
The four departure sectors have a random rotation and randomized assignments.
Their range allows a straight cruise toward the rendezvous area while the
leader completes three circuits. The three-lap layout selects
`px4_map_reference`. Each EKF supplies its own geodetic reference. Its
estimated position is inverted from its local PX4 map and projected onto one
common PX4 map (spherical azimuthal equidistant, radius 6,371,000 m).
Gazebo model poses are reserved for independent scoring.

After fixed-wing transition, the leader cruises straight for 15 s before
enabling the 350 m clockwise orbit field. Its own measured ground position
sets the release time. Counting starts within 10 m of the reference radius
with a clockwise tangent component above 90% of horizontal speed.
Signed bearing changes subtract reverse movement. A sample gap over 1 s
or a radial error above 20 m discards the uncompleted fraction of a lap.
The leader publishes its phase through a reliable, transient-local ROS topic.
Followers continue cruising on their departure courses until the leader
announces the third complete lap. Avoidance remains available throughout.

The leader confirms formation hold after every follower remains within 10 m
horizontally of its moving rear slot for 10 continuous seconds. The check
uses synchronized peer tracks with odometry timestamps within 250 ms of the
leader sample. All four followers continue tracking their slots during hold.
The evaluator measures actual hold duration, turns, error and any excursion
from simultaneous Gazebo model poses. The triangles in the plan view and
leader-relative view use each model's recorded body heading at the marked
instant. Distances for each departure are in the frozen layout and CSV.

```bash
hils=src/testing_module/maneuver_selection_hils
export RESULT_ROOT="$PWD/three_lap_results"
bash "$hils/scripts/run_leader_follower_case.sh" avoidance
```

One flight runs for 665 seconds after guidance registration by default.
Set `GAZEBO_SEED` to repeat a layout. Each run saves the flight maps (PNG and
SVG), timeline, event times and metrics under `evaluation/<run ID>/`.
For analysis of a completed bag, supply the same mode and run ID to
`process_point_convergence_bag.sh` with `SCENARIO_LABEL=leader_follower_three_lap`.

### Diverging departures and forward formation

Set `LEADER_FOLLOWER_SCENARIO=departure` when running
`scripts/run_leader_follower_case.sh avoidance`. The seed fixes five dispersed
spawn locations, their outward courses and initial Gazebo body headings.
After all five VTOLs transition, the leader enters its rendezvous orbit.
Three measured laps release the followers to track the four forward slots.
Once all four meet the 10 m horizontal tolerance for 10 s, the leader
broadcasts completion and departs along its current ground track. It commands
a 1.5 km straight segment, an S-curve extending 2.2 km along track and a
650 m radius clockwise orbit. The phase CSV and figures under
`evaluation/<run ID>/` use Gazebo model poses. They report both the mission
sequence and the actual time within formation tolerance in each segment.

### Parallel departure, simultaneous rendezvous and ellipse

Set `LEADER_FOLLOWER_SCENARIO=eastbound_sweep` to replay the eastbound
departure in the mission diagram. The five digitized east/north positions
in metres are (−160, −752), (−125, −360), (230, 0), (−240, 340) and
(115, 820), in vehicle ID order. The layout translates every position by
(460, 1052) m into the sweep controller's Gazebo map. The closest initial
pair is 393.6 m apart. All five Gazebo body headings and PX4 course commands
point east. The subsequent flight uses the existing sweep guidance and
formation confirmation logic. The bench policy can set
`sweep_entry_distance_m` and `sweep_slot_step_m`.

Use `LEADER_FOLLOWER_SCENARIO=sweep` for the five-vehicle simulation.
This option leaves the three-lap and diverging-departure missions available.
From the built ROS workspace, with the local PX4/Gazebo test bench idle:

```bash
hils=src/testing_module/maneuver_selection_hils
export RESULT_ROOT="$PWD/sweep_results" GAZEBO_SEED=20261209
export LEADER_FOLLOWER_SCENARIO=sweep RUN_ID=sweep_01
bash "$hils/scripts/run_leader_follower_case.sh" avoidance
```

The rightmost aircraft (0) starts at east/north (300, 300) m. The seeded
layout draws adjacent east gaps of 310–365 m and north offsets of ±25 m.
The body headings and initial courses are 35° clockwise from north. All
ten horizontal distances are checked against the 300 m minimum.

After the standard hover, fixed-wing transition and stabilization, each
follower reports Formation activation. The leader waits for fresh tracks,
the four reports, 15 s of cruise and the 1,100 m entry line. It sends one
common join signal and follows a 1,250 m radius clockwise arc tangent to
the 520 m rendezvous circle. The followers track the moving forward slots
at one and two times the configured step, ±45° from the leader track.
The default step is 50 m. Set the positive ROS parameter `sweep_slot_step_m`
in a test-only copy of `AMAC_POLICY_CONFIG` to change it for all five nodes.
Guidance, the leader’s readiness check and offline evaluation use the same step.
This leaves spawn positions and the minimum separation requirement unchanged. Their initial relative velocity
corrections ramp up together. No follower receives a circular waypoint.

The leader requires fresh tracks (250 ms), horizontal errors up to 8 m and
horizontal velocity-vector errors up to 2 m/s relative to each rotating
slot for 10 continuous seconds on the circle. Losing these conditions
withdraws readiness and restarts the dwell. The first valid north-side
eastbound tangent releases the formation. A 1,500 m straight, 2,200 m S
and 600 m connecting straight lead to a clockwise ellipse with semiaxes
780 and 560 m. The runner stops after a measured ellipse revolution plus
5 s. The default 1,200 s runner timeout bounds the test only. It never
forces departure from the rendezvous circle.

`analysis/evaluate_sweep_mission.py` reads the five guidance logs and
synchronous Gazebo model poses. The maps include takeoff. The 20 Hz slot
metrics start at the last Formation activation and use the physical leader
ground track. Slot tolerance for independent evaluation is 10 m horizontally
for all four followers at the same sample. Minimum 3D separation uses every
original pose across all ten pairs. Wall-clock log events are mapped to the
simulator time recorded at pose reception. The report distinguishes first
alignment, any withdrawals, final confirmation and tangent exit. Route
completion and uninterrupted formation are separate results.

To replay a completed run with the project's analysis Python environment:

```bash
python3 "$hils/analysis/evaluate_sweep_mission.py" \
    "$RESULT_ROOT/log/$RUN_ID" "$RESULT_ROOT/evaluation/$RUN_ID" --movie
```

### Paired sweep evaluation

Use a single frozen layout, Gazebo seed, slot step, guidance binary and
timing configuration for both flights. Run one at a time. The baseline
is a shadow run. It computes and advertises decisions while guidance
continues to fly formation. Only avoidance can override the guidance
command. A separate test with maneuver_selection_enabled set to false
is needed to estimate the process CPU cost of adding the entire subsystem.

Set STOPPED_STAGE_TIMING_ENABLED=true for both runs. Validate each stage
dump with analysis/analyze_stopped_stage_timing.py and reject truncated
or dropped records. The activation monitor includes inactive decisions.
Selection time sums snapshot, search and application. Report elapsed
dispatch-to-apply time separately because it includes scheduling delays.
Compare distributions and overruns, not just average stage time.

After recording, run the following in a shell with the ROS overlay sourced.

```bash
python3 "$hils/analysis/audit_sweep_avoidance.py" "$RESULT_ROOT" "$RUN_ID" "$RESULT_ROOT/$RUN_ID.audit.json"
```

Count negative entry margins without activation, activation without a
request and request windows without a guidance handoff separately. In
shadow mode a lack of handoffs is intentional. Inspect negative all-nominal
margins separately from the selected-candidate activation criterion.
An overlapping guidance window documents publication, not PX4 receipt.
Check the raw ten-pair separation, time below the required separation,
formation errors, route completion and fast re-entries together. Neither
a smaller command count nor a single close encounter estimates the
general false-negative rate.


### Independent sweep and flocking recovery experiments

Use `scripts/make_guidance_variants.py` with a baseline YAML containing
`amac_release_margin_m` and either `sweep_slot_step_m` for rendezvous or
`flocking_desired_distance` for flocking. The generated variants are
independent and opt-in. Use the same layout and Gazebo seed per scenario.
Set `RECORD_GAZEBO_TRUTH=true` to record the same physical positions and
headings during a flocking run.

* The table uses pair spacing S, current range R, closure C, the pair's
  current MASD D including position uncertainty, and a horizon T of 4.5 s.
  The lookup argument is S - D - abs(R - S). Entry requires
  abs(R - S) + T abs(C) <= S - D - release_margin. Retention drops the
  release margin. The two-node tables implement those lines exactly.
  The symmetric test is conservative for a pair moving toward its target.
  It describes local spacing stability only. It cannot certify full
  formation geometry or predict closed-loop turns. No near-distance
  blanket exemption is used. New local activation can be inhibited only
  for a classified pair with a safe joint nominal rollout. Active
  avoidance and peer requests retain priority.
* The rejoin variant projects the bounded horizontal velocity reference
  onto per-neighbor closing-speed limits after the first avoidance handoff.
  It uses target spacing, the 4.5 s horizon, 0.25 s peer freshness limit
  and the existing speed and bank limits. Sweep followers use their
  slot-pursuit velocity until departure. Flocking uses a one-step
  velocity reference through the end of the mode, preserving the vertical
  channel. Where all limits are met the reference is unchanged.
  Infeasible projections retain the original reference. Check the
  counts in the guidance log. Previews while avoiding are included.
  The projection assumes constant peer velocity. Physical vehicles lag
  their references, so verify separation independently.
* Neither experiment changes the existing release conditions, hides
  risks during active avoidance or adds a cooldown.
