"""Check that the optional sweep profile preserves the shared AMAC release policy."""

from pathlib import Path

import pytest
import yaml

HILS = Path(__file__).resolve().parents[1]


def parameters(path):
    return yaml.safe_load(path.read_text())["/**"]["ros__parameters"]


def test_diagram_is_opt_in_and_keeps_the_shared_return_policy():
    shared = parameters(HILS.parents[1] / "collision_avoidance/config/amac_distributed_formation.yaml")
    sweep = parameters(HILS / "config/amac_formation_diagram_sitl.yaml")
    assert shared["formation_discrimination_enabled"] is False
    assert sweep["formation_discrimination_enabled"] is True
    assert sweep["formation_aggregation_policy"] == "per_threat_exemption_only"
    assert sweep["formation_lookup_policy"] == "reject_outside_table"
    assert sweep["formation_fdz_entry_limit_m"] == sweep["formation_fdz_exit_limit_m"] == 0.0
    assert sweep["sweep_slot_step_m"] == sweep["flocking_desired_distance"] == 28.0
    for key, value in shared.items():
        if key.startswith("amac_"):
            assert sweep[key] == value


def test_entry_and_retention_use_consistent_knots():
    sweep = parameters(HILS / "config/amac_formation_diagram_sitl.yaml")
    entry = sweep["formation_closure_upper_entry_table"]
    exit_table = sweep["formation_closure_upper_exit_table"]
    assert len(entry) == len(exit_table) == 8
    assert entry[::2] == [10.0, 11.0, 67.0, sweep["formation_max_range_entry_m"]]
    assert exit_table[::2] == [*entry[:-2:2], sweep["formation_max_range_exit_m"]]
    assert exit_table[-2] > entry[-2]
    assert 0 < entry[1] == entry[3] < entry[5] == entry[7]
    assert exit_table[1::2] == pytest.approx([1.2 * v for v in entry[1::2]])
    assert sweep["formation_closure_lower_entry_mps"] == sweep["formation_closure_lower_exit_mps"] < 0
