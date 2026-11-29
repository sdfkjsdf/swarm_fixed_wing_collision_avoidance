"""Offline conversion tests; no ROS node or MAVLink link is started."""
import math
import struct
from types import SimpleNamespace

import numpy as np
import pytest

mav = pytest.importorskip("pymavlink.dialects.v20.common", reason="Optional offline QGC export dependency")

from export_qgc_tlog import ned_to_geodetic, odometry_messages, telemetry_messages, write_tlog


ORIGIN = (47.397742, 8.545594, 488.0)


def sample(north=0, east=0, down=-100):
    return SimpleNamespace(
        position=[north, east, down], velocity=[20, 0, 0], q=[1, 0, 0, 0],
        angular_velocity=[0, 0, 0], pose_frame=1, velocity_frame=1,
    )


def test_origin_and_ned_axes():
    assert np.allclose(ned_to_geodetic([0, 0, 0], ORIGIN), ORIGIN)
    north = ned_to_geodetic([100, 0, -100], ORIGIN)
    east = ned_to_geodetic([0, 100, -100], ORIGIN)
    assert north[0] > ORIGIN[0] and abs(north[1] - ORIGIN[1]) < 1e-10
    assert east[1] > ORIGIN[1] and abs(east[0] - ORIGIN[0]) < 1e-6
    assert north[2] == 588


def test_yaw_velocity_and_altitude_units():
    state = sample(100, 30)
    state.q = [math.sqrt(.5), 0, 0, math.sqrt(.5)]
    pos, att = telemetry_messages(state, ORIGIN, 1200)
    assert pos.time_boot_ms == att.time_boot_ms == 1200
    assert pos.alt == 588000 and pos.relative_alt == 100000
    assert pos.vx == 2000 and pos.vy == pos.vz == 0
    assert pos.hdg == 9000
    assert np.allclose([att.q1, att.q2, att.q3, att.q4], state.q)


@pytest.mark.parametrize("field,value", [("pose_frame", 2), ("velocity_frame", 3),
                                         ("position", [float("nan"), 0, 0]),
                                         ("q", [0, 0, 0, 0])])
def test_reject_invalid_state(field, value):
    state = sample()
    setattr(state, field, value)
    with pytest.raises(ValueError):
        telemetry_messages(state, ORIGIN, 0)


def test_tlog_framing_five_ids_timestamps_and_no_commands(tmp_path):
    start = 1_790_000_000_000_000_000
    records = odometry_messages()
    for i, topic in enumerate(records):
        records[topic] = [(start + j * 1_000_000_000, sample(i * 20, j * 10)) for j in range(3)]
    path = tmp_path / "replay.tlog"
    counts, types = write_tlog(path, records, start, 2, ORIGIN)
    assert counts == [3] * 5
    assert types == {"HEARTBEAT": 15, "GLOBAL_POSITION_INT": 15, "ATTITUDE_QUATERNION": 15}
    parser = mav.MAVLink(None)
    decoded = []
    stamps = []
    with path.open("rb") as stream:
        while header := stream.read(8):
            stamps.append(struct.unpack(">Q", header)[0])
            msg = None
            while msg is None:
                byte = stream.read(1)
                assert byte, "truncated MAVLink frame"
                msg = parser.parse_char(byte)
            decoded.append(msg)
    assert stamps == sorted(stamps)
    assert stamps[-1] - stamps[0] == 2_000_000
    assert {msg.get_srcSystem() for msg in decoded} == {1, 2, 3, 4, 5}
    assert {msg.get_type() for msg in decoded} == set(types)
    for vehicle in range(1, 6):
        assert [msg.get_seq() for msg in decoded if msg.get_srcSystem() == vehicle] == list(range(9))
    with pytest.raises(FileExistsError):
        write_tlog(path, records, start, 2, ORIGIN)


def test_no_extrapolation_past_recording(tmp_path):
    records = odometry_messages()
    for topic in records:
        records[topic] = [(0, sample()), (1_000_000_000, sample())]
    with pytest.raises(ValueError, match="entire replay window"):
        write_tlog(tmp_path / "bad.tlog", records, 0, 2, ORIGIN)
