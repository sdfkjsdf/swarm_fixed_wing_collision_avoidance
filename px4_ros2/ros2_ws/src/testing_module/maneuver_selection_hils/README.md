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
next-tick DCPA for each affected pair. Stale peer reports, loss of clearance,
or rejection of all eligible inputs restore the latched emergency command.
Recovery may continue during the handoff dwell. If nominal guidance is
already safe on the first clear tick, Recovery is skipped.

During `nominal_step`, an incomplete return evaluation prevents both
handoff and entry into Recovery. An aircraft already in Recovery may
hold its exact previous input for up to two trajectory periods (100 ms)
since the last complete evaluation. Each hold requires fresh peer reports,
a valid current-command monitor, live CPA clearance and a new forecast
against every peer. Holds never extend this deadline. The normal handoff
still needs a continuous 250 ms of passing evaluations in the SITL profile.
The local guidance log identifies holds and fallbacks with the decision
timestamp, the last limiting check and the peer ID when applicable.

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
history. Missing history prevents certification. Future or expired reports
remain invalid. Peer timestamps cannot advance the local clock.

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
