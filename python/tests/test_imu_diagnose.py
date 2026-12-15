import json
import sys
from pathlib import Path

import pytest


@pytest.fixture
def diagnosis(monkeypatch):
    monkeypatch.syspath_prepend(
        str(Path(__file__).resolve().parents[2] / "scripts/imu_trace")
    )
    import diagnose

    yield diagnose
    sys.modules.pop("diagnose", None)
    sys.modules.pop("capture", None)


def config():
    return dict(
        mag_path="shadow",
        require_mag_io=True,
        require_mag_startup=True,
        require_mag_history=True,
        strict_imu=True,
        firmware_commit="fw",
        sdk_commit="sdk",
        master=dict(sn="m", port="one"),
        slave=dict(sn="s", port="two"),
    )


@pytest.mark.parametrize("bad", ["master", "slave", None])
def test_failure_is_local_to_one_wrist(tmp_path, monkeypatch, diagnosis, bad):
    seen = []

    def record(root, cfg, role, d, info):
        seen.append((role, d))
        if role == bad:
            info["failure_mag_io"] = dict(detail=4)
            raise RuntimeError("dirty mode")
        info["result"] = {}

    monkeypatch.setattr(diagnosis, "record", record)
    assert diagnosis.run(tmp_path, config()) is (bad is None)
    for role in ("master", "slave"):
        assert [d for r, d in seen if r == role] == (
            [4] if bad == role else [4, 5, 3, 4]
        )
    if bad:
        info = json.loads((tmp_path / f"{bad}-1-d4" / "diagnostic.json").read_text())
        assert not info["passed"] and info["failure_mag_io"] == dict(detail=4)


def test_interrupt_stops_both(tmp_path, monkeypatch, diagnosis):
    def interrupt(*args):
        raise KeyboardInterrupt

    monkeypatch.setattr(diagnosis, "record", interrupt)
    with pytest.raises(KeyboardInterrupt):
        diagnosis.run(tmp_path, config())
    assert len(list(tmp_path.iterdir())) == 1


def test_fault_pages_read_independently(diagnosis):
    class Device:
        def mag_io(self, generation):
            raise RuntimeError("unavailable")

        def mag_startup(self, generation):
            return type("Status", (), dict(generation=generation, reason=3))()

    info = {}
    diagnosis.failure_snapshot(Device(), 7, info)
    assert info["mag_io_error"] == "unavailable"
    assert info["failure_mag_startup"] == dict(generation=7, reason=3)
