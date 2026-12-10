"""Make independent table and rejoin SITL policies from either guidance baseline.

The discriminator looks up a pair's remaining distance tolerance, in metres.
No flight log, aircraft count or formation shape is used to make the table.
"""
import argparse
from copy import deepcopy
from math import isfinite
from pathlib import Path
import yaml


def variants(base):
    table, rejoin = deepcopy(base), deepcopy(base)
    p = table['/**']['ros__parameters']
    if p.get('formation_discrimination_enabled') or p.get('project_rejoin'):
        raise ValueError('Expected an unmodified guidance baseline')
    step = float(p['sweep_slot_step_m'] if 'sweep_slot_step_m' in p else p['flocking_desired_distance'])
    margin = float(p['amac_release_margin_m'])
    if not (isfinite(step) and isfinite(margin) and step > margin > 0):
        raise ValueError('Require target spacing > release margin > 0')
    horizon = 4.5  # common trajectory duration in seconds
    p.update(
        formation_discrimination_enabled=True,
        formation_clearance_table=True,
        formation_profile_name='pair_spacing_clearance',
        formation_aggregation_policy='per_threat_exemption_only',
        formation_lookup_policy='reject_outside_table',
        formation_closure_upper_entry_table=[margin, 0., step, (step-margin)/horizon],
        formation_closure_upper_exit_table=[0., 0., step, step/horizon],
        formation_fdz_entry_limit_m=0.0, formation_fdz_exit_limit_m=0.0,
        formation_max_range_entry_m=2*step, formation_max_range_exit_m=2*step,
        formation_maximum_state_age_s=0.25,
        formation_maximum_timestamp_skew_s=0.25,
        formation_maximum_future_skew_s=0.0,
    )
    rejoin['/**']['ros__parameters']['project_rejoin'] = True
    return table, rejoin


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline', type=Path)
    args = parser.parse_args()
    policies = variants(yaml.safe_load(args.baseline.read_text()))
    for name, policy in zip(('table', 'rejoin'), policies):
        path = args.baseline.with_stem(args.baseline.stem + name)
        with path.open('x') as f:
            yaml.safe_dump(policy, f, sort_keys=False)
        print(path)
