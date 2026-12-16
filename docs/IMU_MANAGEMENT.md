# IMU maintenance for the native development firmware

Use a single connection and stop other streams first. On a follower, the motor must already be idle and disabled. No routine here performs an enable, disable or home operation. Older firmware may reject the extension. Treat that as unavailable and do not automatically fall back to a legacy save.

## Saving a verified device record

Keep +Z vertical, hold the fixture stationary and obtain operator confirmation before committing. Back up the current record if it exists. The caller should retain the original ticket across a timeout.

```python
from xense.taccap.imu_calibration import Calibration, AG, ALL, export_calibration, import_calibration

api = Calibration(gripper.imu)
before = api.read()
if before.flags & 1:
    export_calibration(before, before.uid + ".json")
ticket = api.prepare(before, AG)
api.static(ticket)
candidate = api.verify(ticket)
# On rejection or cancellation call api.abort(ticket) before committing.
if operator_confirmed:
    api.commit(ticket, confirmed=True)
    after = api.read()
    assert api.query_commit(ticket, after) == "committed"
    assert after.saved == candidate.active == after.active
else:
    api.abort(ticket)
```

After a lost response, read status and call query_commit. A matching last transaction, UID, role and revision is evidence of commitment. Compare the saved record before accepting it. Pending candidates expire after 60 seconds. Unknown means stop and reconcile, including after reconnection. Do not repeat a write on timeout. After a cold power cycle read the device again, compare the saved record and live chip trim, then run independent holdout tests.

Use prepare(state, ALL) and stage(ticket, import_calibration(state, path)) for a full restore. File checksums detect damage and are not authentication. Only import a trusted file for the same assembled unit. The backup covers the current IMU record. The one-time factory baseline stays on the device. Provisioning with provision_factory(ticket, confirmed_uid=state.uid) is a manufacturing operation after independent acceptance. UID confirmation prevents mistakes but provides no access control. Never commission an unknown unit from a field tool. restore_factory stages that baseline. reset stages original chip trims, identity field and/or clears the profile according to selected groups. Both require verify and commit.

## Groups, units and streams

Group bits 1, 2 and 4 select chip trim, magnetic correction and model. Model flags 1, 2, 4 and 8 select boot profile, accel, gyro and temperature. SI bias vectors use device XYZ accel in m/s² followed by gyro in rad/s. Slopes are per °C at the midpoint of the measured interval. Each row-major matrix acts on the bias-subtracted vector. Changing hardware offsets alone invalidates residuals. Hard iron uses device µT and soft iron is a dimensionless row-major matrix. The structural magnetic flag includes identity and cannot prove a field calibration. Check the local field independently before enabling magnetic correction.

Use imu_live.capture for one signed observation at a time. Provide independent training and test sets to imu_precision.fit_precision. Faces and turns use rows [signed axis ±1..3, positive magnitude, measured X, Y, Z]. Use 9.80665 m/s² for faces and measured radians for turns. Temperature windows are [ax, ay, az, wx, wy, wz, °C]. Keep the same profile and trim throughout. Each fitted model replaces all previous residuals. Use group 4 with dataclasses.replace(state.saved, model=model). Stage, verify and confirm as above.

A saved boot setting takes effect on restart. Start a requested native interval explicitly. Use read_config(generation) for actual register values. V3 retains raw counts and timestamps. read_corrected() returns a separate latest sample with applied_mask. The monitor applies the equivalent correction once to V3, never to that snapshot. A stale or out-of-domain temperature invalidates full compensation. No correction is extrapolated. Magnetic yaw is relative to the initial accepted field. The C++ interface in taccap/components/imu_attitude.hpp takes SI V3 samples and optional timestamped ImuReadback observations. Supply corrected SI fields in a copy when using calibrated residuals.

The development firmware migrates legacy storage on its first save. V1 firmware cannot reliably consume V2 storage. Check the physical partition layout and recovery process on a separate bench unit before rollout. Do not downgrade a commissioned device without an independent recovery plan.

## Calibration checks before a write

- Collect fresh V3 face, indexed-turn and thermal observations. Use
  `fit_precision(..., strict_holdout=True)` to reject exact reuse of training
  rows in each corresponding validation set. Keep independent source logs.
  Row comparisons cannot establish physical independence.
- For a temporary zero-rate estimate and independent magnetic sweeps see
  [IMU fusion](IMU_FUSION.md). The temporary bias belongs to one interval.
  Do not save it as hardware trim. After separate physical acceptance, the
  magnetic candidate fields match the arguments to
  `api.stage_mag(ticket, cal.hard_iron_ut, cal.soft_iron_row_major)`.
  Use a MAG ticket on the same verified assembly, check identity, read back,
  explicitly confirm, then recheck after power cycling.
- If a device rejects calibration management or corrected readback, keep the
  host-only path. An older device's save reply cannot replace verification of
  the persisted values. Do not infer capability from the marketing version.
