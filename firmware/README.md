# Prebuilt TC-GU-01 firmware

Current firmware images for the TacCap-Gripper MCU. The firmware source is not
part of this SDK.

| Image | Role | Version | Protocol | Size | CRC32 |
| --- | --- | --- | --- | --- | --- |
| `tc-gu-01-master-1.3.5.bin` | leader (SN ends **`m`**) | **1.3.5** | V2.12 | 169,160 B | `0x033affda` |
| `tc-gu-01-slave-1.3.5.bin` | follower (SN ends **`s`**) | **1.3.5** | V2.12 | 226,532 B | `0xf933516d` |

The follower's RobStride motor runs its own firmware; its images are listed
under `motors` in the manifest (see [Motor firmware](#motor-firmware)):

| Image | Motor | Version | Size | CRC32 |
| --- | --- | --- | --- | --- |
| `EL05_1.0.5.0.4.bin` | EL05 | **1.0.5.0.4** | 92,584 B | `0x845a0474` |

Only the current release is kept here; older images are in git history.
[`manifest.json`](manifest.json) carries the same data machine-readably —
`ota_update.py` picks the file through it and verifies the image by CRC32.

Leader and follower firmware are **versioned independently** (1.3.5.0 happens to be
shared); different numbers on the two halves of a pair are normal. The SDK refuses to drive a follower
below **1.2.5**.

> **1.3.5** (official release, `v1.3.5` tag commit `eb15173`; SHA-256 leader `bd7b1862…`,
> follower `8ad9f418…`) reports `1.3.5.0`. This is the 1.3.5 build after the tag was moved: the
> 1.3.5 released on 2026-12-29 with `db5465d` used the native IMU MCU grid and was withdrawn.
> Native FIFO now publishes every chip sample with the sample's own timestamp; the MCU
> 1125/divisor grid is gone. The grid skipped ticks on slow chips and dropped records on fast
> chips, leaving adjacent timestamps up to two periods apart while `seq` stayed contiguous, so
> collectors that count missing samples by a 1.5-period gap falsely reported `imu_lost_samples`.
> The native rate follows the chip ODR (about 1120–1136 Hz); channel metadata `rate_hz` stays
> the nominal value. Every raw sample is published once, never repeated or interpolated.
> Both images' `0x6B {01 0B}` query returns schema 2 nominal `t_imu_optical` (optical origin in
> the IMU/body frame) and `q_imu_from_optical` (xyzw, Rz(-90°)). The version was raised from
> 1.3.4.0 to 1.3.5.0 because collectors gate body-axis IMU handling on firmware >= 1.3.4.6 and
> would otherwise misclassify 1.3.4.0 as chip-axis firmware. TIM1 capture build. Requires SDK
> 0.5.4 or newer (SDK 0.5.3 also reads these images).

> **1.3.3** (tc-gu-01 `release/1.3.3` `c476cc4`, PR #39 / tag `v1.3.3`; SHA-256 leader `33c045eb…`,
> follower `840d1ec9…`) fixes the 1125 Hz IMU sampling gaps: the ~9 ms gap after every stream start
> (leader and follower), the ~10 ms gap when a motor enable / status command preempted the
> follower's IMU SPI transfer, and a follower disable race in which a stale MIT frame re-enabled the
> motor after the disable ACK (7/300 on 1.3.2.0, 0/300 on 1.3.3.0). Protocol V2.12 is unchanged since
> 1.3.2 (which added IMU V3 raw counts, `0x19`). Built with `arm-none-eabi-gcc 13.3.1` (STM32CubeIDE
> 1.19.0), reproducibly. Cold-boot accepted on leader 0116m + RS00 follower 9s (60 min at 1125 Hz,
> about 4.07 M IMU samples per gripper, 0 lost; 100/100 stream starts); EL05 is not
> hardware-verified on this release.

> **1.3.1** (tc-gu-01 `v1.3.1`, `1d98d4b`; SHA-256 leader `c8f3afce…`, follower `bff0683c…`)
> stores two fisheye calibrations, 640x480 and 1920x1080 (protocol V2.11), and delivers the
> requested rates: follower motor status fresh at `motor_rate`, IMU above 100 Hz exactly on
> the MCU clock. Both roles now carry the same number. Built with Ubuntu 24.04
> `arm-none-eabi-gcc 13.2.1`, reproducibly. Verified on two RS00 followers and two leaders;
> EL05 is not hardware-verified on this release.

> **1.2.7 / 1.2.17 change the IMU/encoder `timestamp` timebase** (DWT/250, wrapping every
> 17.18 s → TIM2 1 MHz, wrapping every 71 min 35 s). This SDK handles both; older host
> software that unwraps with the 17.18 s period will produce wrong times. Upgrade host
> software together with the firmware. Protocol: tc-gu-01 `docs/PROTOCOL.md` V2.9.

## Flashing

```bash
# 1. What is attached, and which role is it?
python -c "from xense.taccap import scan_grippers
for g in scan_grippers(): print(g.side, g.role, g.firmware_sn)"

# 2. Flash by role. The script finds the image in this directory.
python python/examples/ota_update.py slave left      # or: master right / --all

# 3. Power-cycle (see below).

# 4. Confirm the version that actually landed.
python python/examples/follower_status.py left
```

The transfer takes about a second; the MCU reboots and re-enumerates in 1–3 s.
The image is written to the inactive flash bank and activated only after a
CRC check, so a failed transfer leaves the running image intact. No SWD probe
is needed.

> [!WARNING]
> **Pick the image by role, not by side.** The role is the last character of
> the firmware SN (`m` = master/leader, `s` = slave/follower). Flashing the
> wrong role's image bricks the MCU and needs an SWD probe to recover.

To verify an image file before flashing:

```bash
python -c "from xense.taccap import crc32_iso_hdlc
print(hex(crc32_iso_hdlc(open('firmware/tc-gu-01-master-1.3.5.bin','rb').read())))"
# -> 0x033affda
```

### Power-cycle after every flash

The post-flash reboot is a soft reset that does not restart the USB-serial
bridge; the device then looks healthy while quietly dropping status frames.

- **Follower:** unplug the **24 V** power cable, wait ~2 s, plug it back. USB
  can stay connected — unplugging only USB does *not* reset a follower.
- **Leader:** unplug and replug its USB cable.

`gripper.device.heartbeat().uptime_ms` restarting near 0 confirms it worked.

## Follower motor setup

A follower carries a RobStride motor, either an **EL05** or an **RS00**. These
settings are stored in the follower's flash and normally done once at the
factory; after changing any of them, cut 24 V for ~2 s.

**Motor model.** Since firmware 1.2.10 the follower detects the model itself the
first time a new motor boots. Check it with `g.motor.get_model()`. If the SDK
warns that the model is the compile-time default, set it once:

```python
g.motor.set_model(1)                         # 0 = EL05, 1 = RS00
g.motor.set_startup_limit_torque(14.0)       # RS00 upgraded from firmware <= 1.2.8 only
```

**RS00 handedness.** The RS00 gear train is mirror-mounted, so left and right
followers open in opposite directions: left (odd SN) stores flags `0x0003`
(Reverse 1), right (even SN) `0x0001` (Reverse 0). Firmware 1.2.15+ sets this
from the SN during auto-calibration. `FollowerGripper` warns on open when the
stored direction disagrees with the side; `t.expected_open_reverse(model_id,
side)` gives the correct value, and `g.set_gripper_config()` writes it.

**RS00 CAN ID.** RS00 followers need motor CAN ID **17 (left) / 18 (right)**,
not the factory default 127 — with 127, force-position control cannot close a
left-hand gripper fully. Set it with `g.motor.set_can_id()`;
`t.expected_motor_can_id(model_id, side)` gives the correct value, and
`FollowerGripper` warns on open when it disagrees. EL05 is not affected.

### Motor firmware

The motor runs its own firmware, separate from the gripper MCU.

| Motor | Required firmware |
| --- | --- |
| EL05 | ≥ 1.0.5.0.4 |
| RS00 | ≥ 0.0.3.32 |

Older motor firmware produces wrong velocity feedback (EL05) or motion jitter
(RS00). Read the version with `g.motor.motor_version()`. The motor answers it
only under its private protocol; with follower 1.2.14+ a version stored in flash
is returned under MIT as well — record it after each motor update with
`g.motor.set_motor_fw_version("0.0.3.32")`.

**Updating the motor over the gripper's USB-C** (follower firmware ≥ 1.2.8; the
motor stays mounted):

```bash
python python/examples/motor_ota_update.py left                      # image from this directory
python python/examples/motor_ota_update.py rs00-0.0.3.32.bin left    # or name one
```

Without an image the script takes the one the manifest lists for the motor
model recorded on the gripper, and checks its CRC32. Run the same command
twice, cutting 24 V for ~2 s after each: the first run switches the motor to its
private protocol, the second flashes it and switches it back to MIT. Flash the
gripper firmware first — a gripper OTA switches the motor back to MIT. The
script refuses an image whose model does not match the model recorded on the
gripper (RobStride's own OTA does not check). Full procedure:
[docs/MOTOR_OTA.md](../docs/MOTOR_OTA.md).

No RS00 image ships yet. To add a motor image, keep the vendor's file name
(`<MODEL>_<version>.bin` or `<model>-<version>.bin`; the script reads model and
version from it) and add a `motors.<MODEL>` entry with `file`, `version`,
`size_bytes` and `crc32` to `manifest.json`.

## Building from source

See [docs/FIRMWARE.md](../docs/FIRMWARE.md) (requires access to the firmware
repository).
