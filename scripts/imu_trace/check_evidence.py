"""Check deterministic host-emulated firmware replies against the public SDK vectors."""

import argparse
import json
from pathlib import Path


def check(log, profile="auto"):
    vectors = json.loads(Path(__file__).with_name("evidence_v1.json").read_bytes())
    if vectors["synthetic"] is not True or vectors["schema"] != 1:
        raise ValueError("unexpected fixture schema")
    lines = log.read_text(encoding="utf-8").splitlines()
    actual = {}
    for role in ("master", "slave"):
        marker = f"IMU paired fixture {role.upper()}"
        if lines.count(marker) != 1:
            raise ValueError(f"expected one host test for {role}")
        start = lines.index(marker) + 1
        actual[role] = lines[start : start + 8]

    # Match both roles together. A release leader and a development follower
    # do not constitute evidence for a single firmware revision.
    profiles = {"legacy": vectors["capabilities"], **vectors["firmware"]}
    matches = [
        name
        for name, caps in profiles.items()
        if profile in ("auto", name)
        and all(rows and rows[0] == caps[role] for role, rows in actual.items())
    ]
    if len(matches) != 1:
        raise ValueError(f"unexpected master/slave capabilities for {profile}")
    name = matches[0]
    pairs = vectors["pairs" if name == "legacy" else "base_pairs"]
    if len(pairs) != 7:
        raise ValueError("incomplete fixture")
    for role, rows in actual.items():
        expected = [profiles[name][role], *pairs]
        for i, payload in enumerate(expected):
            if (
                i >= len(rows)
                or rows[i] != payload
                or len(payload) != (160 if i else 80)
            ):
                raise ValueError(f"{role} response {i} differs from wire fixture")
    print(f"{name}: both roles match 40-byte capabilities and 7 x 80-byte pairs")
    return name


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "log",
        type=Path,
        help="stdout from the firmware slave_imu_test/run.sh host tests",
    )
    parser.add_argument(
        "--profile",
        choices=("auto", "legacy", "release", "dev", "private"),
        default="auto",
    )
    args = parser.parse_args()
    check(args.log, args.profile)
