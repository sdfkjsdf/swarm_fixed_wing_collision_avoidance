"""Coverage for the isolated simulator profile and recorder timing summary."""
from pathlib import Path
from types import SimpleNamespace

import yaml

HILS = Path(__file__).resolve().parents[1]


def test_lockstep_profile_preserves_odometry_release_policy():
    def parameters(name):
        return yaml.safe_load((HILS / "config" / name).read_text())["/**"]["ros__parameters"]

    expected = parameters("amac_dcpa_odometry_sitl.yaml")
    assert "amac_sitl_lockstep" not in expected
    expected.update(amac_sitl_lockstep=True, amac_recovery_mode="nominal_step")
    assert parameters("amac_nominal_step_sitl.yaml") == expected
    hybrid = HILS.parents[1] / "collision_avoidance/config/amac_nominal_step_hybrid.yaml"
    expected["amac_sitl_lockstep"] = False
    expected["amac_evaluation_clock"] = "synchronized"
    assert yaml.safe_load(hybrid.read_text())["/**"]["ros__parameters"] == expected
    trial = hybrid.with_name("amac_report_gap_hybrid.yaml")
    assert yaml.safe_load(trial.read_text())["/**"]["ros__parameters"] == {
        **expected, "amac_recovery_report_gap_hold": True,
    }


def test_first_recorder_receipt_counts_once_per_epoch(monkeypatch):
    monkeypatch.syspath_prepend(str(HILS / "analysis"))
    from selection_timing import selection_timing_summary

    assert not selection_timing_summary([[]] * 5, [[]] * 5, 0)["available"]
    # The late duplicate for vehicle zero must not inflate the first spread.
    intents = [[(10_000_000 * i, SimpleNamespace(selection_epoch=1)),
                (400_000_000, SimpleNamespace(selection_epoch=1)),
                (500_000_000 + 90_000_000 * i, SimpleNamespace(selection_epoch=2))]
               for i in range(5)]
    intents[1].append((950_000_000, SimpleNamespace(selection_epoch=3)))
    report = SimpleNamespace(coordination_qualified=True, local_selection_epoch=1,
                             recovery_timestamp_us=1_000_000)
    decisions = [[(0.1, report), (0.2, report)] for _ in range(5)]
    decisions[-1] = []
    result = selection_timing_summary(intents, decisions, 0)
    assert result["observed_epochs"] == 3
    assert result["common_epochs"] == 2
    assert result["common_epochs_over_250_ms"] == 1
    assert result["all_aircraft_qualified"] is False
    assert result["by_aircraft"][0]["repeated_decision_timestamps"] == 1
    assert result["by_aircraft"][4]["first_qualified_receipt_s"] is None
