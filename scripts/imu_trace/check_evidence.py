"""Check deterministic host-emulated firmware replies against the public SDK vectors."""

import argparse
import json
from pathlib import Path


def check(log):
    vectors = json.loads(Path(__file__).with_name("evidence_v1.json").read_bytes())
    if vectors["synthetic"] is not True or vectors["schema"] != 1:
        raise ValueError("unexpected fixture schema")
    lines = log.read_text(encoding="utf-8").splitlines()
    for role in ("master", "slave"):
        marker = f"IMU paired fixture {role.upper()}"
        if lines.count(marker) != 1:
            raise ValueError(f"expected one host test for {role}")
        start = lines.index(marker) + 1
        expected = [vectors["capabilities"][role], *vectors["pairs"]]
        if len(expected) != 8:
            raise ValueError("incomplete fixture")
        for i, payload in enumerate(expected):
            if (
                start + i >= len(lines)
                or lines[start + i] != payload
                or len(payload) != (160 if i else 80)
            ):
                raise ValueError(f"{role} response {i} differs from wire fixture")
        print(f"{role}: 40-byte capabilities and 7 x 80-byte paired snapshots match")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "log",
        type=Path,
        help="stdout from the firmware slave_imu_test/run.sh host tests",
    )
    check(parser.parse_args().log)
