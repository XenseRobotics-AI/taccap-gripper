# 原生 V3 温漂补偿与相对航向

可选模块 xense.taccap.imu_fusion 需要 NumPy。原生采集与保存的 V3 原码不变。先按 NATIVE_IMU.md 建立独占、已验证配置的 V3 采集，确认本机序列号唯一。未写正式序列号时应由工位分配独立、可追踪的设备资产号。

固件加陀标定应在停流、+Z 向上且静止时使用。单次调用 calibrate_accel_gyro 会启动并保存。需要额外复测时，改用 begin_accel_gyro，独立复测通过后调用 save_accel_gyro，主动放弃用 cancel_accel_gyro。超时结果未知，禁止自动重复保存。主从爪取消回滚和 60 秒候选超时依赖配套固件。

## 训练和重新加载

在同一次连续采集中，独立确认静止后截取至少三个温度平台作为 training，两段另外的静置平台作为 validation。每段至少 1.5 秒且至少 150 帧，使用完整连续的 ImuSampleV3，不用抽帧数据。训练跨度至少 8 °C，包含距两端至少 2 °C 的中间点。验证跨度覆盖训练跨度的一半以上。建议验证段取反向温程，检查滞回。每轴训练和验证段的平均残差上限为 0.03 °/s。单次静置无法辨识温漂系数。

```python
from xense.taccap.imu_fusion import GyroModel, Attitude

trace = imu.native_trace(generation)
model = GyroModel.fit(asset_id, trace, training, validation, confirmed_stationary=True)
model.save(model_path)
```

每次开流重新读 trace，逐台匹配设备、主从角色、构建号、六个偏移字、量程和滤波分频参数。模型保存于主机，替换文件前同步落盘。模型不跨设备套用，不在温区外推，原始传感器数据不被改写。

```python
trace = imu.native_trace(generation)
model = GyroModel.load(model_path, asset_id, trace)
pose = Attitude(asset_id, trace, model=model, field_ut=verified_local_field_ut)
rotation = pose.feed(sample, snapshot)
print(pose.mode, pose.reason, pose.thermal)
```

## 数据约定

- 首帧静止建立重力参考。rotation 为设备坐标到 Z 向上参考系的旋转矩阵。航向相对首段合格磁场，未做真北校正。无温漂模型可传 model=None，此时不扣残余零偏。无可靠磁标定、轴向或本地磁场强度依据时应传 field_ut=None。
- 在 SDK 分发回调之外读取 imu.read_config(generation)。把已补偿的 ImuReadback 暂存，交给 sample.mcu_timestamp_us 首次达到 snapshot.sample_us 的那一帧，其余帧传 None。不要把 read_mag_batch 的未补偿数据或 V3 缓存字段直接作为快照。仅用 MCU 观测时间，无法抵消传感器内部转换延迟。
- 每条有效快照最多修正一次。五次连续合格且相邻不超过 30 ms 才使用磁观测。初始水平角稳定在 3° 内，之后创新上限 20°，场强容差 15%，水平分量不少于总场强 20%。水平磁场和倾角异常、DOR、溢出、时间异常会阻止本次修正。磁场只修正航向，最大 2 °/s。mode 表示当前帧实际参与更新的通道，只有接纳新磁观测的帧显示 9axis。持续干扰或缓慢变化的同强度磁场仍需独立验证。
- 时钟异常、重启、丢帧、饱和、量程或温区不符时停止使用该段结果。重新确认会话、配置与静止姿态后另起一段。不要在采样回调里做文件写入、命令请求、拟合和绘图。
