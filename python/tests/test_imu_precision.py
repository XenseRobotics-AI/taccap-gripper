import math
from dataclasses import replace
from threading import Event
from types import SimpleNamespace as Row

import numpy as np
import pytest
import xense.taccap as t
from test_imu_fusion import mag, sample, trace
from xense.taccap import imu_live
from xense.taccap.imu_calibration import Model, Record, State
from xense.taccap.imu_precision import G, correct, fit_precision, observation


def indexed(matrix, bias, magnitude):
    return [
        (
            sign * (axis + 1),
            magnitude,
            *(np.linalg.solve(matrix, np.eye(3)[axis] * sign * magnitude) + bias),
        )
        for axis in range(3)
        for sign in (-1, 1)
    ]


def test_full_model():
    ma = np.array([[1.02, 0.01, 0], [0, 0.97, 0], [0, 0, 0.99]])
    mw = np.diag([0.98, 1.01, 1.03])
    b = np.array([0.01, -0.1, 0.08, 0.001, -0.002, 0.0001])
    k = np.array([0.01, 0.001, 0, 0.0001, 0, 0])
    faces = indexed(ma, b[:3], G)
    turns = indexed(mw, 0, math.pi)
    val = indexed(mw, 0, math.pi / 3)

    def heat(temp):
        return (
            *((b + (temp - 30) * k) + np.r_[np.linalg.solve(ma, [0, 0, G]), 0, 0, 0]),
            temp,
        )

    thermal = ([heat(20), heat(30), heat(40)], [heat(38), heat(22)])
    model, report = fit_precision(
        t.ImuProfile(),
        5,
        faces=(faces, faces.copy()),
        turns=(turns, val),
        thermal=thermal,
    )
    assert model.flags == 15 and max(report.values()) < 1e-10
    a, w = correct(model, heat(32)[:3], heat(32)[3:6], 32)
    np.testing.assert_allclose(a, [0, 0, G], atol=1e-6)
    np.testing.assert_allclose(w, [0, 0, 0], atol=1e-8)
    with pytest.raises(ValueError):
        correct(model, a, w, 42)
    with pytest.raises(ValueError):
        fit_precision(t.ImuProfile(), 5, faces=(faces[:-1], faces))
    with pytest.raises(ValueError):
        fit_precision(t.ImuProfile(), 5, turns=(turns, indexed(mw, 0.1, 1)))
    with pytest.raises(ValueError):
        fit_precision(
            t.ImuProfile(),
            5,
            faces=(faces, faces),
            turns=(turns, val),
            thermal=(thermal[0], [heat(28), heat(31)]),
        )
    with pytest.raises(ValueError):
        replace(model, matrix=(1,) * 18).encode()


def test_native_integral():
    rows = [sample(i, gyro=[0, 0, 90 if 50 <= i < 150 else 0]) for i in range(205)]
    np.testing.assert_allclose(
        observation(rows, trace(), "turn"), [0, 0, math.pi / 2], atol=1e-8
    )
    with pytest.raises(ValueError):
        observation(rows, trace(), "face")
    with pytest.raises(ValueError):
        observation(rows[:77] + rows[78:], trace(), "turn")
    rows[66].saturation_mask = 4
    with pytest.raises(ValueError):
        observation(rows, trace(), "turn")


def test_fused_stream_and_capture(monkeypatch):
    model = replace(
        Model.profile(t.ImuProfile(), 11),
        flags=7,
        bias=(0, 0, 0, 0, 0, math.radians(0.05)),
    )
    saved = Record((4, 5, 6), (0, 1, 2), 1, (0, 0, 0), model.matrix[:9], model)
    state = State("11" * 12, 1, 123, 1, 0, 0, 0, 3, 5, saved, saved, ())
    events = []
    cancel = Event()

    class Fake:
        is_streaming = False
        is_exchanging = False

        def on_data_v3(self, cb):
            self.cb = cb
            return 1

        def off(self, n):
            events.append("off")

        def start_configured_imu_v3(self, p, d, hz):
            assert d == 11
            for i in range(230):
                self.cb(sample(i, gyro=[0, 0, 0.05]))
            return Row(generation=4, session=123)

        def native_trace(self, g):
            return trace(accel_cfg=37, gyro_cfg=39, offset_words=[1, 2, 5, 4, 5, 6])

        def finish_native_imu(self):
            events.append("stop")

        def read_config(self, g):
            self.i = getattr(self, "i", 0) + 1
            return mag(self.i)

    g = Fake()
    g.imu = g
    monkeypatch.setattr(imu_live.Calibration, "read", lambda _: state)
    ticks = iter([0.01 * i for i in range(5000)])
    monkeypatch.setattr(imu_live, "monotonic", lambda: next(ticks))
    rows = []

    def emit(*data):
        rows.append(data)
        if len(rows) >= 20:
            cancel.set()

    imu_live.monitor(g, cancel, emit, field_ut=50)
    assert events == ["stop", "off"] and any(r[2] == "9axis" for r in rows)
    np.testing.assert_allclose(rows[-1][-1], 0, atol=1e-12)
    cancel.clear()
    row = imu_live.capture(g, state, t.ImuProfile(), 11, "face", 2, cancel)
    assert abs(row[2] - G) < 1e-8
    g.native_trace = lambda _: trace(session=999)
    with pytest.raises(ValueError):
        imu_live.monitor(g, cancel, emit)
    assert events == ["stop", "off"] * 3


def test_precision_external_holdouts_cannot_reuse_training():
    faces = indexed(np.eye(3), 0, G)
    turns = indexed(np.eye(3), 0, math.pi)
    other = indexed(np.eye(3), 0, math.pi / 2)
    for kwargs in [
        dict(faces=(faces, list(reversed(faces)))),
        dict(turns=(turns, turns.copy())),
        dict(turns=(turns, turns[:2] + other[2:])),
    ]:
        with pytest.raises(ValueError, match="reused"):
            fit_precision(t.ImuProfile(), 1, strict_holdout=True, **kwargs)
    model, report = fit_precision(
        t.ImuProfile(), 1, turns=(turns, other), strict_holdout=True
    )
    assert model.flags & 4 and report["gyro_rad"] < 1e-6


@pytest.mark.parametrize("fault", ["period", "shock", "spike"])
def test_observation_blocks_isolated_faults_despite_small_standard_deviation(fault):
    rows = [sample(i) for i in range(1100)]
    if fault == "period":
        rows[500].mcu_timestamp_us += 7000
    if fault == "shock":
        rows[500].accel_mps2[0] += 1.0
    if fault == "spike":
        rows[500].gyro_radps[0] = math.radians(2)
    with pytest.raises(ValueError):
        observation(rows, trace(), "face")


def test_final_thermal_model_must_still_fit_faces():
    faces = indexed(np.eye(3), np.zeros(3), G)
    turns = indexed(np.eye(3), np.zeros(3), math.pi)

    def heat(temp):
        return (0.5, 0, G, 0, 0, 0, temp)

    with pytest.raises(ValueError, match="final"):
        fit_precision(
            t.ImuProfile(),
            5,
            strict_holdout=True,
            faces=(faces, indexed(np.eye(3), np.array([1e-5, 0, 0]), G)),
            turns=(turns, indexed(np.eye(3), np.zeros(3), math.pi / 2)),
            thermal=([heat(20), heat(30), heat(40)], [heat(22), heat(38)]),
        )
