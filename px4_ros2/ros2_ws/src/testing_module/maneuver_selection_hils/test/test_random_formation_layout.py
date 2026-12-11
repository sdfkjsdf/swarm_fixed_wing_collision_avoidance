import json
import math
from pathlib import Path
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import random_formation_layout as layout


def test_eastbound_sweep_preserves_diagram_geometry(tmp_path):
    plan = layout.make_plan(20261209, 1, layout.EAST_SWEEP)
    out = tmp_path / "east"
    layout.prepare(plan, 1, out, layout.EAST_SWEEP)
    case = json.loads((out / "case.json").read_text())
    assert case["east_north_m"][0] == list(layout.CENTER)
    assert case["spawn_min_distance_m"] == pytest.approx(393.56, abs=.01)
    spawn = yaml.safe_load((out / "spawn.yaml").read_text())["spawn_positions"]
    params = yaml.safe_load((out / "coordinate.yaml").read_text())["coordinate_transformer_node"]["ros__parameters"]
    for i, (east, north) in enumerate(layout.DIAGRAM_START):
        p = spawn[f"px4_{i}"]
        assert [p["x"]-460., p["y"]-1052.] == [east, north]
        assert [params["spawn_offset_x"][i], params["spawn_offset_y"][i]] == [p["x"], p["y"]]
        assert p["yaw"] == 0 and case["courses_rad"][i] == math.pi / 2


def test_replay_and_sampling():
    cases = layout.make_plan(20261127, 30)["cases"]
    assert cases == layout.make_plan(20261127, 30)["cases"]
    assert cases[:2] == layout.make_plan(20261127, 2)["cases"]
    assert len({tuple(map(tuple, c["east_north_m"])) for c in cases}) == 30
    for c in cases:
        points = c["east_north_m"]
        assert c["spawn_min_distance_m"] > 10
        assert all(math.dist(p, [300, 300]) <= 250 for p in points)
        # A translated or rotated regular pentagon would have just two pair distances.
        assert len({round(math.dist(a, b), 3) for i, a in enumerate(points) for b in points[:i]}) > 2


def test_rejects_whole_draw_on_boundary(monkeypatch):
    bad = [[100, 300], [110, 300], [200, 300], [300, 300], [400, 300]]
    good = [[111, 300], [122, 300], [222, 300], [333, 300], [444, 300]]
    draws = iter(bad + good)
    monkeypatch.setattr(layout, "disk_point", lambda rng: next(draws))
    result = layout.make_case(0, 1)
    assert result["draws"] == 2 and result["east_north_m"] == good


def test_all_rendered_configs_match_frozen_positions(tmp_path):
    plan = layout.make_plan(20261127, 30)
    template = yaml.safe_load((layout.CONFIG / "coordinate_point_convergence.yaml").read_text())
    ref = template["coordinate_transformer_node"]["ros__parameters"]
    for c in plan["cases"]:
        out = tmp_path / str(c["case_id"])
        layout.prepare(plan, c["case_id"], out)
        assert json.loads((out / "case.json").read_text()) == {**layout.protocol_metadata(), **c}
        spawn = yaml.safe_load((out / "spawn.yaml").read_text())
        ros = yaml.safe_load((out / "coordinate.yaml").read_text())["coordinate_transformer_node"]["ros__parameters"]
        assert ros == {**ref, "spawn_offset_x": [p[0] for p in c["east_north_m"]],
                       "spawn_offset_y": [p[1] for p in c["east_north_m"]]}
        assert spawn["total_agent_num"] == 5
        for i, (x, y) in enumerate(c["east_north_m"]):
            assert spawn["spawn_positions"][f"px4_{i}"] == dict(x=x, y=y, z=0.83)
    with pytest.raises(FileExistsError):
        layout.prepare(plan, 1, tmp_path / "1")


def test_invalid_plan_not_launched(tmp_path):
    plan = layout.make_plan(0, 1)
    out = tmp_path / "invalid"
    with pytest.raises(ValueError):
        layout.prepare(plan, 0, out)
    points = plan["cases"][0]["east_north_m"]
    points[0] = points[1]
    with pytest.raises(ValueError):
        layout.prepare(plan, 1, out)
    assert not out.exists()


def test_three_lap_departures_are_reproducible_and_face_inbound(tmp_path):
    import math

    plan = layout.make_plan(77, 2, layout.INBOUND)
    assert plan == layout.make_plan(77, 2, layout.INBOUND)
    assert plan["cases"][0]["east_north_m"] != plan["cases"][1]["east_north_m"]
    for case in plan["cases"]:
        output = tmp_path / str(case["case_id"])
        layout.prepare(plan, case["case_id"], output, layout.INBOUND)
        config = yaml.safe_load((output / "coordinate.yaml").read_text())
        assert (
            config["coordinate_transformer_node"]["ros__parameters"]["transform_mode"]
            == "px4_map_reference"
        )
        points = case["east_north_m"]
        assert math.dist(points[0], layout.CENTER) <= layout.RADIUS
        for (e, n), course in zip(points[1:], case["courses_rad"][1:]):
            assert 6799.999 <= math.dist((e, n), layout.CENTER) <= 7800.001
            assert course == pytest.approx(math.atan2(layout.CENTER[0] - e, layout.CENTER[1] - n))
    with pytest.raises(ValueError):
        layout.prepare(plan, 1, tmp_path / "wrong")


def test_outward_layout_increases_every_pair_distance_and_aligns_spawn_yaw(tmp_path):
    plan = layout.make_plan(2495, 5, layout.OUTWARD)
    for case in plan['cases']:
        folder = tmp_path / str(case['case_id'])
        layout.prepare(plan, case['case_id'], folder, layout.OUTWARD)
        spawn = yaml.safe_load((folder / 'spawn.yaml').read_text())['spawn_positions']
        points = case['east_north_m']
        future = []
        for i, ((east, north), course) in enumerate(zip(points,case['courses_rad'])):
            yaw = spawn[f'px4_{i}']['yaw']
            assert yaw == pytest.approx(math.pi/2-course,abs=1.e-6)
            future.append((east+100*math.sin(course), north+100*math.cos(course)))
        for i in range(5):
            for j in range(i):
                assert math.dist(future[i],future[j]) > math.dist(points[i],points[j])


def test_sweep_seed_parallel_spacing_and_yaw(tmp_path):
    plan = layout.make_plan(20261209, 100, layout.SWEEP)
    for case in plan["cases"]:
        points = case["east_north_m"]
        assert layout.min_distance(points) >= 300.
        assert points[0] == list(layout.CENTER)
        assert all(p[0] < points[0][0] for p in points[1:])
        assert case["courses_rad"] == [layout.COURSE]*5
    layout.prepare(plan, 1, tmp_path/"launch", layout.SWEEP)
    spawn = yaml.safe_load((tmp_path/"launch"/"spawn.yaml").read_text())
    assert all(math.isclose(p["yaw"], math.pi/2-layout.COURSE, abs_tol=1e-6)
               for p in spawn["spawn_positions"].values())
    plan["cases"][0]["courses_rad"][2] += .5
    with pytest.raises(ValueError):
        layout.prepare(plan, 1, tmp_path/"bad", layout.SWEEP)
