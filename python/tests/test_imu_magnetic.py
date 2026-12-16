from types import SimpleNamespace as Row

import numpy as np
import pytest
from test_imu_fusion import mag, sample, trace, yaw
from xense.taccap.imu_fusion import Attitude
from xense.taccap.imu_magnetic import MagneticCalibration

HARD = np.array([65, -41, 15.0])
SOFT = np.array([[1.08, 0.04, 0.02], [0.04, 0.94, -0.02], [0.02, -0.02, 1.02]])


def observations(n, start=0, seed=20):
    rng = np.random.default_rng(seed)
    xyz = rng.normal(size=(n, 3))
    xyz *= 50 / np.linalg.norm(xyz, axis=1)[:, None]
    raw = np.rint((np.linalg.solve(SOFT, xyz.T).T + HARD) / 0.15).astype(int)
    return [
        Row(index=i + start, time_us=10000 * (i + start + 1), raw=list(r), status=1)
        for i, r in enumerate(raw)
    ]


def fit(**changes):
    return MagneticCalibration.fit(
        **(
            dict(
                device_id="a",
                trace=trace(),
                training=observations(400),
                validation=observations(180, 400, 48),
                field_ut=50,
                confirmed_clean=True,
            )
            | changes
        )
    )


def test_triaxial_fit_and_raw_feedback_are_not_compensated_twice():
    model = fit()
    np.testing.assert_allclose(model.hard_iron_ut, HARD, atol=0.025)
    np.testing.assert_allclose(
        np.reshape(model.soft_iron_row_major, (3, 3)), SOFT, atol=0.002
    )
    assert model.validation_rms_ut < 0.1 and model.validation_peak_ut < 0.2
    with pytest.raises(ValueError):
        Attitude("wrong", trace(), magnetic_calibration=model)
    with pytest.raises(ValueError):
        Attitude("a", trace(), field_ut=47, magnetic_calibration=model)
    pose = Attitude("a", trace(), magnetic_calibration=model)
    raw = np.rint((np.linalg.solve(SOFT, [40, 0, 30]) + HARD) / 0.15)
    for i in range(12):
        m = mag(i, mag_raw=raw, mag_uT=[999, 0, 0])
        pose.feed(sample(i), m)
        assert m.mag_uT == [999, 0, 0]
    assert pose.mode == "9axis" and abs(yaw(pose.rotation)) < 1e-7
    pose.feed(sample(12), mag(12, mag_raw=[1, 2, -32768]))
    assert pose.mode == "6axis"
    assert pose.reason == "invalid field"


@pytest.mark.parametrize(
    "issue",
    [
        "planar",
        "short",
        "spike",
        "status",
        "time",
        "repeat",
        "overlap",
        "narrow",
        "unconfirmed",
        "invalid",
        "copy",
        "same_data",
    ],
)
def test_refuse_incomplete_contaminated_or_unverified_data(issue):
    t = observations(400)
    v = observations(180, 400, 48)
    if issue == "planar":
        for s in t:
            s.raw[2] = 15
    if issue == "short":
        t = t[:100]
    if issue == "spike":
        v[30].raw[0] += 900
    if issue == "status":
        t[1].status = 3
    if issue == "time":
        v[-1].time_us += 50000
    if issue == "repeat":
        v[9].index -= 1
    if issue == "overlap":
        v = observations(180, 350, 48)
    if issue == "narrow":
        for s in v:
            s.raw = [900, 180, 200]
    if issue == "invalid":
        v[1].raw = [-32768, 0, 1]
    if issue == "copy":
        v = t
    if issue == "same_data":
        for s, p in zip(v, t):
            s.raw = p.raw
    with pytest.raises(ValueError):
        fit(training=t, validation=v, confirmed_clean=issue != "unconfirmed")
