from dataclasses import replace

import numpy as np
import pytest
from test_imu_fusion import trace
from test_imu_magnetic import HARD, SOFT, fit, observations
from xense.taccap.imu_fusion import Attitude
from xense.taccap.imu_magnetic import FieldSweep, MagneticSurvey


def sweep(i):
    rows = observations(180, 1000 + i * 500, seed=72 + i)
    field = np.array([SOFT @ (np.array(s.raw) * 0.15 - HARD) for s in rows])
    for r in rows:
        r.session = 123
        r.generation = 4
    return FieldSweep("a", trace(), rows, [v.time_us for v in rows], field)


def survey(**kwargs):
    args = dict(
        device_id="a",
        trace=trace(),
        calibration=fit(),
        reference_id="fixture-01",
        independent_reference=True,
        stages=dict(standalone=sweep(0), assembled=sweep(1), powered=sweep(2)),
    )
    return MagneticSurvey.evaluate(**(args | kwargs))


def test_passed_survey_bound_to_gripper():
    q = survey()
    assert q.passed
    Attitude("a", trace(), magnetic_survey=q)
    for asset, t, r in [
        ("b", trace(), q),
        ("a", trace(role=2), q),
        ("a", trace(), replace(q, reference_id="x")),
    ]:
        with pytest.raises(ValueError):
            Attitude(asset, t, magnetic_survey=r)


def test_equal_strength_rotation_and_missing_states_fail_closed():
    bad = sweep(2)
    q = survey(
        stages=dict(
            standalone=sweep(0),
            assembled=sweep(1),
            powered=replace(bad, reference_ut=np.roll(bad.reference_ut, 1, axis=1)),
        )
    )
    assert not q.passed
    with pytest.raises(ValueError):
        Attitude("a", trace(), magnetic_survey=q)
    for change in [
        dict(stages={}),
        dict(independent_reference=False),
        dict(stages=dict(standalone=sweep(0), assembled=sweep(1), powered=sweep(1))),
    ]:
        with pytest.raises(ValueError):
            survey(**change)


@pytest.mark.parametrize(
    "issue", ["wrong_device", "replay", "time", "generation", "reorder", "flag"]
)
def test_magnetic_reference_and_source_must_match(issue):
    stage = sweep(2)
    if issue == "time":
        stage = replace(stage, reference_us=np.array(stage.reference_us) + 1001)
    if issue == "reorder":
        stage.reference_us[50] = stage.reference_us[49]
    if issue == "generation":
        stage.rows[6].generation += 1
    if issue == "flag":
        stage.rows[2].status = 3
    if issue == "wrong_device":
        stage = replace(stage, device_id="other")
    if issue == "replay":
        stage = sweep(0)
    with pytest.raises(ValueError):
        survey(stages=dict(standalone=sweep(0), assembled=sweep(1), powered=stage))


def test_distinct_streams_are_allowed_only_for_same_profile():
    stage = sweep(1)
    for v in stage.rows:
        v.generation = 7
    stage = replace(stage, trace=trace(generation=7))
    assert survey(
        stages=dict(standalone=sweep(0), assembled=stage, powered=sweep(2))
    ).passed
    stage = replace(stage, trace=trace(generation=7, accel_cfg=6))
    with pytest.raises(ValueError):
        survey(stages=dict(standalone=sweep(0), assembled=stage, powered=sweep(2)))


def test_fit_counts_cannot_be_reused_with_fresh_timestamps():
    stage = sweep(1)
    for row, old in zip(stage.rows, observations(180, 400, 48)):
        row.raw = old.raw
    with pytest.raises(ValueError, match="repeated"):
        survey(stages=dict(standalone=sweep(0), assembled=stage, powered=sweep(2)))


def test_gripper_cannot_be_its_own_reference():
    with pytest.raises(ValueError):
        survey(reference_id="a")
