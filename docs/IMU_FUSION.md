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

## 可选的平移干扰保护

快速平移会改变加速度方向，模长仍可能接近 1 g。已静置初始化后，可以让姿态估计按当前陀螺角速度和 MCU 时间间隔预测重力方向，再和实测方向比较。此策略只影响主机姿态反馈，保留六轴原始值和补偿输出。默认不传策略时仍使用原有固定增益。

```python
from xense.taccap.imu_fusion import Attitude, GravityPolicy

pose = Attitude(asset_id, trace, gravity_policy=GravityPolicy())
rotation = pose.feed(sample)
print(pose.gravity_weight, pose.gravity_residual_deg, pose.gravity_reason)
```

C++ 使用 `ImuAttitude filter(session, generation, 0, ImuAttitude::GravityPolicy{});`，第三项 0 表示关闭磁场融合。通过 `filter.gravity_status()` 读取 `weight`、`residual_deg` 和 `reason`。使用新版头文件时重新编译调用方。Python 的 `imu_live.monitor` 也接受 `gravity_policy`，同时启用 `RestTracking.diagnostics` 时会收到上述三个 Python 字段，原有 emit 参数不变。

| 参数 | 默认值 | 行为 |
| --- | --- | --- |
| `gain` | 2 s⁻¹ | 比例反馈增益，允许大于 0 且不超过 30 |
| `full_deg`、`reject_deg` | 1°、2.5° | 方向残差在此区间从全权重线性降到零 |
| 模长偏差 | 3% 至 5% | 相对 9.80665 m/s² 的偏差在此区间线性降权，与方向权重取较小值 |
| `recovery_s` | 0.25 s | 立即降权，恢复速度最多为每秒 1 / recovery_s |

权重为零时仅积分陀螺，低于 1 时暂停磁航向更新并重新累计可信场。时间不连续时重置状态。未计算方向残差时 Python 返回 None，C++ 返回空 optional。阈值是工程初值，需按工况验证。静止时传感器偏差和振动也可能触发保护。首帧必须确实静止，持续小加速度、陀螺漂移和倾角误差仍可能混淆。若长时间拒绝且重力参考已偏离，须在已知静止状态重新初始化。

## 数据约定

- 首帧静止建立重力参考。rotation 为设备坐标到 Z 向上参考系的旋转矩阵。航向相对首段合格磁场，未做真北校正。未传 model、residual 或 stationary_bias 时不扣残余零偏。无可靠磁标定、轴向或本地磁场强度依据时应传 field_ut=None。
- 在 SDK 分发回调之外读取 imu.read_config(generation)。把已补偿的 ImuReadback 暂存，交给 sample.mcu_timestamp_us 首次达到 snapshot.sample_us 的那一帧，其余帧传 None。不要把 read_mag_batch 的未补偿数据或 V3 缓存字段直接作为快照。仅用 MCU 观测时间，无法抵消传感器内部转换延迟。
- 每条有效快照最多修正一次。五次连续合格且相邻不超过 30 ms 才使用磁观测。初始水平角稳定在 3° 内，之后创新上限 20°，场强容差 15%，水平分量不少于总场强 20%。水平磁场和倾角异常、DOR、溢出、时间异常会阻止本次修正。磁场只修正航向，最大 2 °/s。mode 表示当前帧实际参与更新的通道，只有接纳新磁观测的帧显示 9axis。持续干扰或缓慢变化的同强度磁场仍需独立验证。
- 时钟异常、重启、丢帧、饱和、量程或温区不符时停止使用该段结果。重新确认会话、配置与静止姿态后另起一段。不要在采样回调里做文件写入、命令请求、拟合和绘图。

## 同一开流内的静置零偏与姿态输出

在没有多温区模型或设备端标定管理命令的设备上，可用一段独立确认的静置数据估计本次开流的三轴角速度偏置。夹具必须锁紧，使用同一次开流的连续原始 V3 样本，首末时刻跨度至少 15 秒。低速匀转和静置零偏无法仅凭陀螺区分。只有现场或独立传感器已确认静止时，才允许将 confirmed_stationary 设为 True。

```python
from xense.taccap.imu_fusion import Attitude, SessionGyroBias

bias = SessionGyroBias.fit(
    asset_id, trace, stationary_rows, confirmed_stationary=fixture_locked
)
pose = Attitude(asset_id, trace, stationary_bias=bias)
for row in subsequent_rows:  # 从训练段末样本的下一条开始
    rotation = pose.feed(row)
    corrected_w = pose.corrected_gyro    # 机体系 rad/s
    q = pose.quaternion_wxyz             # 机体到局部世界，标量在前
    roll, pitch, yaw = pose.rpy_deg      # ZYX，度，航向相对初始参考
    acceleration = pose.linear_accel_world_mps2
```

bias 保留设备与配置标识、会话、代次、首末 MCU 时刻、末序号、样本数、温度和偏置。请一并记录这些信息。开流后保持固定偏置，不在运动中学习。禁止与 model 或 residual 叠加。检测到温差超过 1 °C、数据断续或开流代次变化时停止使用，需在新静置段重新估计。没有设备端写入。该估计仅用于短期相对运动，长期温漂、地球自转和安装误差需单独评估。

以上三个姿态派生属性也适用于原有 Attitude 实例。四元数标量非负，跨越 180° 做插值时需自行保持符号连续。俯仰达到 ±90° 时取横滚为零。线加速度为姿态旋转后的比力减去世界系正 Z 方向的 9.80665 m/s²，受姿态和标定误差影响。原始 IMU CSV 仍按机体系保留重力，禁止用这些派生值覆盖原始数据。

## 静置独立复测

在独立确认夹具持续锁紧时，紧接训练段再采至少 30 秒，不丢帧、不重用训练样本。用复测段平均重力确定投影轴，按 MCU 时间对角速度做梯形积分。估计值保持不变。复测通过数据有效性检查仍需按实际应用要求评价误差。

```python
import math

report = bias.validate(asset_id, trace, validation_rows,
                       confirmed_stationary=fixture_locked)
print(report["duration_s"], report["residual_radps"])
print(math.degrees(report["vertical_raw_rad"]),
      math.degrees(report["vertical_net_rad"]),
      math.degrees(report["vertical_peak_rad"]))
```

两段均检查六轴有效位、序号、采样间隔、静置扰动和温度。训练或复测期间，加速度偏离本段均值达到 0.05 g，或角速度偏离达到 1.5 °/s 时整段拒用。使用固定零偏时不做在线归零。选用其他姿态算法时也要区分原始测量和派生估计。

若要让后续姿态只使用通过误差门槛的零偏，复测段取到首个达到 30 秒的样本为止。以下数值是工程筛查示例，不代表产品精度。两个阈值都要满足。失败时保留原始记录与 `validate` 的诊断结果。禁止重新挑选窗口或把未通过的估计交给姿态算法。

```python
checked, report = bias.qualify(
    asset_id, trace, validation_rows, confirmed_stationary=fixture_locked,
    max_net_deg=0.030, max_peak_deg=0.050,
)
pose = Attitude(asset_id, trace, stationary_bias=checked)
pose.feed(first_sample_after_validation)
```

复测不会参与估计。合格对象保留训练的原始偏置、条数和时间范围，并且只允许从复测末尾的下一条开始。对同一开流做任何重启或重配后，都要重新取样。

## 磁场标定与干扰

使用 `NineAxisStream(on_mag=...)` 接收的独立 MagSample 序列。由调用者确认两次完整扫姿都来自同一台设备、同一次开流，训练后再采复测。固定安装、开度、电流工况与周围铁磁物体，远离变化磁场，先用独立参考获得当地场强。缓慢绕三个轴转动，覆盖各轴正负方向。不要把六轴回调中的缓存磁场、静置样本或设备已补偿的场值送入拟合。

```python
from xense.taccap.imu_magnetic import MagneticCalibration
from xense.taccap.imu_fusion import Attitude

cal = MagneticCalibration.fit(
    asset_id, trace, training_mag, validation_mag,
    field_ut=reference_ut, confirmed_clean=verified_environment
)
print(cal.validation_rms_ut, cal.validation_peak_ut)
# 用原始计数做一次校正，保留原始事件
corrected_ut = cal.correct_counts(mag_sample.raw)
# 传入 ImuReadback 时仅使用其中的 mag_raw，不能再传 field_ut
pose = Attitude(asset_id, trace, magnetic_calibration=cal)
```

Python 椭球拟合要求至少 240 个训练观测和 120 个后续复测观测。逐条检查状态、计数、时序、序号和角度覆盖，禁止截掉异常段后复用同一次扫姿。硬铁量为设备坐标的 µT，软铁为对称正定行优先矩阵。工程筛查要求训练、复测的场强残差 RMS 分别不超过参考场强 3%，峰值不超过 10%。未经独立姿态和环境验证，不能据此签发航向精度。拟合无法确定安装旋转，模型不会自动写入设备。

Python 和 C++ 在观测时刻对齐姿态，在局部世界系与最近 100 ms 的已接纳磁场逐一比较，最多保留 32 个观测。首次锁定前也检查场强与竖直分量的一致性。水平角跳变超过 5°、竖直分量占比变化超过 0.06 或场强跳变超过参考值的 8% 时拒绝磁修正。干扰不能重置可信参考，恢复需连续 5 次合格新观测。持续干扰时保持六轴或陀螺模式。长时间失去磁场后若漂移已经超过恢复门限，应在独立确认环境恢复后重新初始化。绝对方向未知、缓慢变化以及首次锁定前就存在的恒定干扰无法仅靠本判断排除。

## 将合格磁场拟合结果用于设备标定

需要使用已验证的芯片标定。以 `state.uid` 为 `asset_id` 做拟合，留存开流时的 `trace`。停止数据流后重新读取设备状态。拟合和生成记录均不会写入设备。

```python
from xense.taccap.imu_calibration import Calibration, MAG

api = Calibration(gripper.imu)
state = api.read()
expected = cal.device_record(state, trace)
```

归档行如带有会话或代次，也会逐条核对。原生 MagSample 没有这两个字段，采集方应确保两段输入来自同一次开流。设备记录要求 UID、角色、会话、开流代次、芯片偏移和配置匹配，并检查复测残差与浮点量化后的矩阵增益。获取独立的环境和姿态复测证据之后，再按[标定管理](IMU_MANAGEMENT.md)单独选择 MAG 组，使用同一份 `expected` 暂存、验证并显式提交。写入设备后只对原始计数应用一次校正。禁止对已经校正的快照重复补偿。

## 单轴重叠 Allan 方差与随机误差

使用 [AllanTools 的重叠定义](https://allantools.readthedocs.io/en/latest/functions.html)和 [Kalibr 的连续时间模型](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model)。传入等间隔近似成立的连续静置段，单位为 m/s² 或 rad/s。先核查序号回绕、时间间隔、原始计数饱和、配置和封口。按样本跨度计算实际频率，禁止把不同会话、跳号或剔除异常后的片段拼起来。

```python
import numpy as np
from xense.taccap.imu_noise import overlapping_allan, fit_noise

rate = (len(t_us) - 1) * 1e6 / (int(t_us[-1]) - int(t_us[0]))
points = overlapping_allan(gx_radps, rate, np.geomspace(1 / rate, 128, 80))
white = fit_noise([p for p in points if 0.02 <= p.tau_s <= 0.2], kind="white")
walk = fit_noise([p for p in points if 16 <= p.tau_s <= 128], kind="walk")
```

示例时间带需要按滤波带宽和记录长度复核。每个平均时间取整到 m 个样本。方差为相邻两个 m 点均值之差的平方平均值除以二，滑步为一个样本。每点有 N−2m+1 个重叠对，不能据此计算独立置信区间。拟合至少要求 5 点、约四倍跨度、各点不少于 20 个不重叠块。双对数斜率偏离目标超过 0.1 或自然对数残差 RMS 超过 0.08 时，coefficient 为 None。输入支持不足会抛出 ValueError。

白噪声在斜率 −1/2 区间按 σ(τ)√τ 估计，偏置随机游走在 +1/2 区间按 σ(τ)√(3/τ) 估计。整段与独立分段分别检查。无稳定斜率时不得用零值、曲线最低点或滤波器调参值代填。静置下的估计只适用于对应设备、量程、带宽和环境。

## 动态零偏与静置证据

可选的 Python 主机端算法，参考 [OpenVINS 静止约束](https://docs.openvins.com/update-zerovelocity.html)和 [VQF 的静置偏置估计及磁干扰拒绝](https://vqf.readthedocs.io/en/latest/ref_cpp_params.html)。算法按轴维护方差，未实现完整导航滤波器。低速匀转与偏置可能产生相同的读数，默认只用外部明确确认的静置段更新。仅凭加速度模长接近重力无法确认静止。

```python
from xense.taccap.imu_bias import DynamicGyroBias
from xense.taccap.imu_fusion import Attitude, SessionGyroBias

seed = SessionGyroBias.fit(asset_id, trace, first_15s, confirmed_stationary=fixture_locked)
checked, audit = seed.qualify(
    asset_id, trace, next_30s, confirmed_stationary=fixture_locked,
    max_net_deg=0.03, max_peak_deg=0.05,
)
tracker = DynamicGyroBias(
    asset_id, trace, checked, density=noise_xyz, process_noise=prior_xyz
)
pose = Attitude(asset_id, trace, dynamic_bias=tracker)
for row, verified_rest in subsequent_rows:
    rotation = pose.feed(row, confirmed_stationary=verified_rest)
    log(row.seq, pose.corrected_gyro, tracker.bias_radps, tracker.sigma_radps,
        tracker.reason, tracker.innovation_squared, tracker.updates, tracker.rejections)
```

- density 是三轴白噪声密度，单位 rad/s/√Hz。process_noise 为三轴偏置过程噪声假设，单位 rad/s²/√Hz。两个向量均需显式给出且每项大于零。记录模型来源与调参版本，估计标准差只在该模型下成立。
- 每个时间步按 P ← P + q²Δt 预测。外部确认模式下连续确认满一秒才处理一个不重叠窗口。检查加速度、角速度、温度及残差。观测方差取密度平方除以时长和样本均值经验方差中的较大者。三轴归一化创新平方和大于 11.345 时拒绝。更新仅影响后续样本，不回填、不锁零或重置角度。
- 外部确认时使用快速估计。退出静置或拒绝更新时使用最近连续 15 至 30 个合格秒块的均值。合格历史不足时保留之前的稳定估计，首次为 seed。切换不会降低方差。
- 同一个样本只能送给 tracker.feed 或关联的 Attitude.feed 一次。未经独立复测的 seed 只用于六轴诊断。磁场联合使用必须另过静置复测和磁场准入。实时静置辅助与完全禁止学习的结果分开报告。

### 自主静止检测与恢复

先独立确认至少 15 秒静置，使用原生 V3 样本初始化。即使打开自主检测，启动时仍需确认静置。只在设备和应用允许静止假设时开启。

```python
tracker = DynamicGyroBias(
    asset_id, trace, seed, density=noise_xyz, process_noise=prior_xyz,
    auto_rest=True, calibration=validated_model,   # 无温补模型时传 None
)
pose = Attitude(asset_id, trace, dynamic_bias=tracker)
for row, motion_known in stream:
    rotation = pose.feed(row, confirmed_stationary=False if motion_known else None)
    audit(row.seq, pose.corrected_gyro, tracker.status())
```

| confirmed_stationary | 默认 | auto_rest=True |
| --- | --- | --- |
| True | 外部确认并通过一秒窗口质量检查后更新 | 同左 |
| False | 禁止更新并清空未完成窗口 | 同左，优先于任何自主判断 |
| None 或省略 | 禁止更新 | 使用自主静止检测 |

需要优先保留极慢转起步角速度时，在 `DynamicGyroBias(..., auto_rest=True, stable_only=True)` 或 `RestTracking(..., stable_only=True)` 开启仅确认模式。此选项阻止自主临时值进入输出，保留已确认的静止更新、降级和恢复机制。代价是静止时跟踪零偏更慢。外部明确传入 True 仍走人工确认路径。默认值 False 兼顾静置跟踪和运动响应。两种模式都不保证无参考条件下的航向精度。

- 自主模式按至少 200 ms 的非重叠块检查六轴方差、峰值、重力模长和温度。紧接可信初始静置或至少 15 个连续合格秒块时先观察 3 块，中断后先观察 6 块。旋转判据以稳定后备值为基准，同时检查最近两块相对前段的突变、6 块方向变化和 15 块绕重力轴的趋势。持续旋转有独立的进入和退出门限。
- 候选观测和确认分开核验。出现起转嫌疑时记录禁止确认的截止时刻，后续即使均值回到静止范围也不能采纳这些旧块。中断后前 5 块中投影残差超过 0.015 °/s 的观测及更早的候选均不得确认。恢复自主跟踪前，方向均值超过 0.022 °/s 时暂停补偿，低于 0.010 °/s 才解除这一限制。确认时还要单独检查候选自身的重力轴投影，超过 0.055 °/s 时拒绝。
- 对两个相邻且不重叠的 15 块窗口比较有符号的投影均值。若当前残差超过 0.022 °/s，且相邻均值同向增加超过 0.030 °/s，冻结稳定值更新。前 3.2 秒内另有短窗起转证据时也撤销临时补偿。方向过零或两个窗口的同向均值均低于 0.010 °/s 才解除趋势保护。持续转动检测还有一条快速退出路径，若已有上述趋势，最近 6 块每块残差绝对值均低于 0.015 °/s 时还要求有符号均值的绝对值低于 0.005 °/s。所有这些门限属于 SDK 的判断策略。
- 快速补偿取上一候选块，只影响后续输出。遇到运动拒绝、外部禁学或降级时撤销临时值，回到稳定后备值。已返回的角速度不会被追溯改写。正常噪声水平下，候选块须经过后续 14 个合格块的方向复核，约延迟 2.8 秒。极低噪声下使用 3 或 6 块并单独拦截一致旋转。稳定分量以 6 秒时间常数限制增益，按实际增益和观测延迟传播方差。降级后恢复使用单独的静置证据累计。6 块绕重力轴残差超过 0.025 °/s 时清零恢复时长与累积均值。若残差未超过 0.030 °/s，仅保留滑窗用于下一次运动否决判断。被拒绝的块不参与恢复估计，恢复成功即清空滑窗。
- 陀螺任一轴标准差超过 0.22 °/s 的块一律不学习。自主模式根据设备各轴已确认的噪声估计允许有限暂停，逐轴上限为噪声估计的 1.6 倍，限定在 0.22～0.26 °/s。仅在均值、重力方向和旋转检查也通过时保留已有证据。每 10 块最多暂停 2 块且不能连续。暂停不计入静置时长，超限、冲击、明显转动或外部否决会清空候选与恢复证据。
- 持续拒绝时，另查 50 块有效数据。仅当积分预期倾转与稳定重力明显矛盾、偏移集中在远离重力的单个传感器轴、两半区间均值一致且残差受限时，才按单轴偏移假设重建局部基准。总位移仍以原始种子为界，重建本身不降低不确定度。reanchors 记录次数。这是受约束的估计，无法识别任意运动或绕重力轴的纯零偏变化。
- 低速匀转可能满足静止判据。应用若知道正在运动，包括极慢转动，应显式传 False。自动模式不用于验证禁学漂移。禁止将角度锁零或用修正值覆盖原始记录。

### 不确定度与温补

| quality | 含义及处理 |
| --- | --- |
| tracking / coasting | 使用静置更新值 / 保持稳定估计 |
| warning | 任一轴模型标准差达到 0.04 °/s |
| degraded | 超过 0.05 °/s 后停止快速估计和预测，保留温度有效的稳定后备值，暂停磁融合。通过静止检查后累计至少 3 秒合格观测才可恢复，中途拒绝或外部禁止会清空恢复进度 |
| invalid | 时间断序、重启、身份或配置变化、真实输入无效等仍报错。需重新初始化 |

以初始标准差 0.01 °/s、过程噪声 8e-5 rad/s²/√Hz 为例，仅预测约 114.23 秒即超过上限。该时长由方差传播决定。strict=True 保留不确定度越限即报错的行为。status() 中 applied_quality 和 applied_radps 对应本帧，quality、bias_radps、sigma_radps 对应更新后的状态，另含时间、原因和累计计数。降级帧不能作为合格航向使用。

calibration 只接受与当前设备匹配的 GyroModel 或已核验的 imu_calibration.Model。后者由调用者保证来源和设备绑定，SDK 核对分频、量程与滤波。仅传入芯片修调后的原始 SI 样本。先在种子温度下转换种子，再对每帧按实际温度应用模型一次，动态滤波仅估计残差。Attitude 会同时使用校正后的加速度。不得叠加其他扣偏、预测器或 MCU 已补偿输出。模型拒绝温区外推。

无陀螺温补时，默认外部确认模式仍在偏离种子温度超过 1 °C 时报错。非严格自主模式对温度使用 1 秒低通，滤后偏差超过 1 °C 或单帧偏差超过 1.5 °C 时降级并停用动态扣偏，回到允许范围后重新积累静止证据。

### 区分观测、确认和实际补偿

`status()` 增加以下只读诊断项，时间沿用当前会话的 MCU 微秒。原始 V3 字段、外部静止确认和显式禁学接口保持不变。

| 字段 | 用途 |
| --- | --- |
| last_observation_us / updates | 最近一次已采纳观测的块末时刻和更新计数。初值来自种子。对照起转时间时以观测时刻为准，更新可能晚于采样 |
| candidate_blocks / last_candidate_us | 当前候选块数和最近一次临时补偿引用的块末时刻。首次使用前时刻为空 |
| stable_only | 是否禁止自主临时补偿 |
| provisional / provisional_updates / rollbacks | 下一帧是否使用临时值、累计应用次数和撤销次数。结合 applied_radps 检查起转瞬态 |
| noise_pauses / recovery_evidence_s | 累计暂停块数和降级期间已计入的合格秒数 |
| recovery_start_us / recovery_end_us | 降级后允许学习的首个样本与重新获得跟踪的样本时刻。完成后保留本轮结果，下次降级时清空。降级期间切换学习模式会重新开始记录 |
| recovery_interruptions / recovery_last_reject_us / recovery_last_reason | 本轮恢复期间拒绝次数、最后一次拒绝时刻及原因。仅暂停噪声块不计入拒绝 |
| recovery_first_disturbance_us | 首次触发原始运动、温度或离散度硬门限的时间。方向不确定和统计创新拒绝不会据此豁免超时 |
| gyro_scatter_radps / last_gain | 各轴噪声估计和上次已采纳更新的增益。sigma_radps 描述后备估计的不确定度，不包含临时补偿误差 |

静止末段的候选值可能在转动开始后才确认。排查误学习时要同时记录块末时刻、更新时刻和 reanchors。即使后备值没有学到运动，临时补偿仍可能削弱最初几秒的转角。已知即将转动时，最迟从首个运动样本起传入 `confirmed_stationary=False`，直到确认停稳。六轴本身无法保证区分微小恒定航向角速度和同方向零偏。

### 复核降级恢复时间

在每次解除禁学后保存同一轮的状态快照，最迟在下次切换模式或再次降级之前保存。未恢复也要在试次结束时记录。若实验规定释放时刻，以同一会话的 MCU 微秒为准，避免首个回调的调度延迟被扣除。

```python
from xense.taccap.imu_bias import assess_recovery

state = tracker.status()
if state["recovery_start_us"] is not None:
    result = assess_recovery(state, release_us=scheduled_release_us)
    # elapsed_us includes all rejections. after_reject_us is diagnostic only.
    passed = result["outcome"] == "recovered"
```

缺省从允许学习的首个样本起算，期限为 5,000,000 µs，可用 `timeout_us` 指定。无有效起点时不能判通过。达到不确定度上限而暂停学习是保护行为。降级的时刻随初始方差和过程噪声而变，114 秒只适用于特定配置。

| outcome | 试次处理 |
| --- | --- |
| recovered | 在期限内恢复，仍须核验全段输入和静置质量 |
| disturbed | 期限内观测到输入受扰，单列复测。总耗时越限时 timed_out 仍为真 |
| pending | 试次尚未覆盖期限且未恢复 |
| timeout / late | 越限未恢复或越限后恢复。期限后才出现的扰动不改变超时结论 |

该判据仅适用于降级后的恢复。正常停转后的 coasting 表示尚未重新接受静置更新，应另查跟踪状态和观测时刻。会话内零偏及诊断字段仅保留在主机内存，无需标定写入或固件管理扩展。

### 上电后的临时零偏和逐样本输出

同一台 IMU 每次上电的剩余零偏可能不同。已有硬件标定继续生效。需要补偿时，在每次开流后新建一个 Python `GyroCompensator`，给它本次开流的设备标识、原生 trace 和按序收到的原始 V3 样本。两台设备分开建实例。它只在内存中工作，不访问 Flash。设备重启、重新开流、配置变更、序号缺口或无效样本后都要丢弃旧实例。16 位序号正常回绕允许通过。V3 行本身没有开流代号，调用者必须在流边界换实例。

```python
from xense.taccap.imu_compensation import GyroCompensator

tracker = GyroCompensator(
    asset_id, trace, density=noise_xyz, process_noise=prior_xyz, stable_only=True
)
for row in raw_v3_rows:
    save_raw(row)
    result = tracker.feed(row, confirmed_stationary=rest_decision(row))
    if result.quality in ("tracking", "coasting"):
        save_derived(row.mcu_timestamp_us, row.seq, result.gyro_radps, result.quality)
    else:
        record_quality(row.mcu_timestamp_us, result.quality, tracker.status())
```

`rest_decision` 依据夹具、动作计划等独立证据返回 Python 布尔值或 `None`，按样本时间判断。不能用刚测到的低角速度本身证明静止。

| 输入 | 建立基准前 | 运行中 |
| --- | --- | --- |
| `True` | 累积连续 15 秒外部确认的静止样本 | 允许经质量检查的显式更新 |
| `False` | 清空未完成的静止段 | 立即禁止学习，退出临时估计，保留可信的稳定补偿 |
| `None` | 缺少证据，清空未完成段 | 启用自主检测。极低速匀速绕重力轴转动可能被吸收 |

- 静止段必须通过加速度、角速度、温度和采样间隔检查。有效数据中的扰动使本段作废，后续重新确认静止才能重试。时间、数据、会话或配置错误直接使实例失效。
- `result.raw` 保留原对象。建立基准的最后一行仍是 `initializing`，派生量为 `None`。下一行起返回 `accel_mps2`、`gyro_radps` 和本行实际减掉的残余零偏 `applied_radps`。若传入已核验的标定模型，先在模型修正后的坐标和单位下处理残差，不能再次扣除模型零偏。
- `status()` 中 `session`、`generation`、`seed_start_us`、`seed_end_us` 和 `seed_radps` 用于追溯。用 `startup_interruptions` 区分授权中断，用 `startup_rejections` 区分静止质量拒绝。`ready` 只表示已建立基准，是否采信本行由 `result.quality` 决定。不要按更新后的估计回改历史行。
- 未配陀螺温补时，超温进入 `degraded`，不减去已失效的残余零偏。在新温区连续取得 15 秒明确静止且质量合格的样本后，下一行才使用新基准。失去确认、质量不合格或温度回到原范围都会清空候选。保留原始种子，另记 `temperature_reference_c`、`temperature_rest_us`、`temperature_refits`。这条路径不外推已有温补模型，不改变直接构造 `DynamicGyroBias` 的默认行为。温区重建和常温下的 5 秒不确定度恢复应分开统计。
- 对慢转敏感时使用 `stable_only=True`，并在已知运动开始前到停稳前始终传 `False`。该选项禁止使用临时估计，仍允许自主确认的更新。没有独立静止信息时，不能承诺任意微小的匀速转动都可辨认。

### 分离运动积分与静置预览

`GyroCompensator.feed_dual` 每条 V3 只推进一次状态。不要将同一条数据再交给 `feed`。启动需要连续 15 秒外部确认静置。开流代次改变时重新建立估计器，无需写入设备。

```python
tracker = GyroCompensator(asset_id, trace, density=noise_xyz, process_noise=prior_xyz)
for row in raw_v3_rows:
    save_raw(row)
    motion, preview = tracker.feed_dual(row, confirmed_stationary=rest_decision(row))
    if motion.gyro_radps is not None:
        consume_motion(motion)  # 按 quality 处理降级及温度越界
        display_preview(preview)
```

- `motion` 不应用自主临时估计，适合运动输入。`preview` 沿用 `feed` 的静置预览，可能吸收低速转动。设置 `stable_only=True` 会同时禁止两路的临时校正。
- 可信的独立静止约束传 True，已知运动或无法确认且需要禁止学习时传 False，完成启动后可传 None 进入自主模式。自动判静无法保证区分所有绕重力轴匀速慢转与同方向零偏变化。需要保护微小角速度时，优先用运动控制器的状态在起步前禁止学习。
- 自主模式在两个方向一致的短块上对照局部波动，发现慢转阶跃时撤回临时值。长窗均值超限或相邻独立窗口发生变化时，禁止窗口内旧候选在停转后被采纳。`slow_turn_guard` 和 `veto_through_us` 分别记录短窗保护与最近被排除的观测边界。临时估计不参与运动判别、增益或协方差更新。

### 保留九轴原始回调并独立输出补偿结果

```python
from xense.taccap import NineAxisStream
from xense.taccap.imu_live import RestTracking

config = RestTracking(
    noise_xyz, prior_xyz, confirmed_initial_rest=False,
    stationary=rest_decision, stable_only=True, startup_timeout_s=45,
    startup_diagnostics=record_startup, diagnostics=record_status,
)
with NineAxisStream(
    gripper, on_imu=save_raw, on_mag=save_mag,
    tracking=config, on_compensated=save_result,
) as stream:
    stream.wait(60)
if stream.fusion_error is not None:
    raise stream.fusion_error
```

`tracking` 和 `on_compensated` 配套使用，与自定义 `on_fusion` 互斥。此入口使用设备 SN 和原生 trace，不读取管理模型，不依赖标定管理命令。需要指定额外标定模型时，使用前述逐样本接口。开启九轴采集仍需固件支持独立磁场历史。派生结果走独立工作线程，按序与 V3 一一对应。回调应尽快返回。发生异常、超时或积压溢出时，检查 `fusion_error`，不能把不完整的派生记录当成成功。原始回调和磁场回调继续按原方式工作。

`RestTracking` 的 `confirmed_initial_rest=True` 仅授权第一个静止段。即使在启动期间，`stationary` 返回 `False` 也会撤销这次授权。受扰后必须由回调逐条返回 `True` 重新确认。未提供回调时首次静止质量失败会停止补偿。设置为 `False` 时必须提供回调。默认从第一行起按 MCU 时钟限时 45 秒，重新尝试不延长总期限。原有 `diagnostics` 仅接收运行状态，初始化进度由可选的 `startup_diagnostics` 单独报告。短流可能在超时前结束，必须确认收到实际可用的派生样本。

### 现场诊断与原始采集隔离

```python
from xense.taccap.imu_live import RestTracking, monitor

options = RestTracking(
    noise_xyz, prior_xyz, confirmed_initial_rest=fixture_locked,
    diagnostics=record_status, stationary=rest_decision,  # 回调返回 True、False 或 None
)
monitor(gripper, cancel, emit, tracking=options)
```

默认读取已保存的有效配置。旧版具备原生 V3、完整 trace 和配置开流接口，但缺少标定管理命令时，显式传入 legacy_v3=(asset_id, profile, divisor)。仅支持六轴诊断，不回退通信错误、不写 Flash、不接收磁航向。前 15 秒用于种子，随后按原有 emit 参数输出。跟踪模式与此旧版入口均禁止磁场融合。采集与标定写入仍走原有严格验证路径。

需要独立落盘时，可在 NineAxisStream 原有 on_imu 或 on_mag 之外传入 on_fusion。它在独立线程按顺序收到同一批只读 V3 样本。处理器须有界返回。异常或队列满时停用该消费者，通过 fusion_error 报告，原始回调、传输错误和封口校验仍按原逻辑处理。fusion_capacity 默认为 4096 条。离开上下文后同时核查 finish 和 fusion_error。

## 磁场标定可信度与运行时隔离

推荐向 Attitude 或 imu_live.monitor 传入 magnetic_calibration，使用同一设备、构建、量程和芯片偏移下通过两次独立扫姿的 MagneticCalibration.fit 原对象。训练与复测至少各含 120 和 60 个不同的三轴计数。复测中至少一半为训练未出现过的不同计数。覆盖、场强残差、状态、时序和身份检查均要通过。模型只用于未扣偏的 mag_raw。参数复制或修改后须重新验证，内存中的验证记录用于防误用，不提供数字签名。设备写入另有同一会话和代次要求。

旧版 field_ut 入口保留给调用方已独立验证的设备补偿和本地场强。实时监控还会检查保存与运行参数一致、无候选事务、磁矩阵对称及增益范围。低层 Python 和 C++ 入口没有工装或设备存储信息，不能自行证明外部参考有效。没有证据时省略磁场参数，保留六轴输出。

两种语言在 100 ms 检查之外，保留约 2 秒的观测历史，最多 512 个样本。从比较航向中扣除观测时刻已施加的磁航向修正，避免磁场缓慢旋转时自身反馈掩盖变化。相对历史起点超过 3°，或相对初始竖直占比变化超过 0.06、场强变化超过参考值的 8% 时停止磁修正。相同时间戳上的错误状态也中断连续合格计数，失效观测不得重复接纳。恢复仍需 5 个新观测。观测时刻取 MCU 读数时间。恒定错误场、足够慢的变化和独立方向参考缺失仍可能影响航向。

## 停止静置学习后的短期预测（Python，实验功能）

默认沿用 DynamicGyroBias 的稳定均值。停止静置学习时，真实绕重力方向的慢转和随时间变化的陀螺零偏都会出现在陀螺输出中。仅凭重力方向无法区分二者。不要将低角速度判据用作外部静置信号，也不要在运动时把航向强制归零。

可以在采集线程外建模，按设备、固件、硬件修调值、分频和滤波配置隔离数据。先核对 V3 会话、采样连续性、量程、饱和及温度，再从经独立确认的静置区间生成至少 1800 个连续、不重叠的 1 秒均值。每行时间取块末 MCU 微秒，gyro_means 为 N×3 的 rad/s，temperature_means 为 N 个摄氏度值。禁止插补缺失段。标定数据必须早于应用区间，跨启动先后顺序由采集端核验。

```python
from xense.taccap.imu_prediction import GyroForecast
from xense.taccap.imu_bias import DynamicGyroBias

forecast = GyroForecast.fit(
    asset_id, training_trace, time_us=block_end_us, gyro_radps=gyro_means,
    temperature_c=temperature_means, confirmed_stationary=verified_training,
)
tracker = DynamicGyroBias(
    asset_id, trace, seed, density=density_xyz, process_noise=process_xyz,
    forecast=forecast,
)
for sample, rest_confirmed in stream:
    corrected = tracker.feed(sample, confirmed_stationary=rest_confirmed)
```

- 每轴用 1 到 240 秒的半均方增量拟合非负方差分量。第一项为秒均值的非相关方差，后四项为 2、15、120、900 秒相关时间的指数协方差。五项的单位均为 (rad/s)²。相关时间是模型基函数，不能将拟合结果直接填入 Kalibr 随机游走字段。
- 训练段温差上限为 1 °C。初始化温度偏离训练均值超过 1 °C 时拒绝模型。运行中超过模型温区则撤回预测，超过会话初值温区或序列中断时需重新初始化。不确定度越限时按上节策略降级，严格模式报错。
- 退出静置时需要至少 29 个连续合格秒块。取最近 29 块，只有首段紧接约 15 秒的未复测种子时才加入其均值。系数预先求解且和为 1。退出后不再用新角速度更新预测。预测逐秒变化，30 秒后保持最后一个估计。新静置观测仍需外部确认。学习不充分时保留原均值策略。
- forecast_enabled 表示已配置预测器，predicting 表示处于预测时域。bias_radps 表示当前估计，motion_bias_radps 表示稳定后备值。sigma_radps 描述滤波器内部的零偏不确定度。forecast.sigma_angle_rad 和 sigma_without_seed_rad 分别为含种子和仅用最近秒块时的 30 秒各轴积分误差模型标准差，单位 rad。需用另一段数据复核覆盖率，不能当作精度保证。
- 预测器只用于六轴分析。Attitude 禁止其与磁航向同时启用。每次对照都应保留原始 V3、默认算法、未参与训练的复测区间和所有拒绝原因，分别报告净漂移、峰值、失败窗口和真实慢转保留情况。

## 使用独立航向参考

imu_heading.ReferencedHeading 单独输出局部航向。使用已对齐的外部转台编码器或独立视觉姿态，并把观测时间映射到同一 MCU 时钟。单独的时间锚点、同一 IMU 推出的 VIO 航向、未经验证的磁航向均不能提供独立真值。调用方负责外参、时钟映射、姿态质量和独立性。仅在连续、无欧拉角奇异点、初始对齐误差不超过 1° 的局部坐标系使用。

```python
from xense.taccap.imu_heading import ReferencedHeading, YawReference

aid = ReferencedHeading(asset_id, trace, source_id=encoder_id)
for t_us, yaw_rad, obs in aligned_stream:
    ref = None
    if obs is not None:
        ref = YawReference(
            asset_id, trace.session, trace.generation, encoder_id,
            obs.mcu_us, obs.yaw_rad, obs.sigma_rad, obs.independent, obs.valid,
        )
    assisted_yaw = aid.update(trace, t_us, yaw_rad, reference=ref)
    consume(assisted_yaw, aid.locked, aid.reason)
```

基准航向间隔上限 20 ms。仅接纳时延不超过 50 ms、时标递增、声明标准差在 (0, 0.1°] 的合格观测。在观测时刻用最短弧插值对齐。连续 3 个一致观测后，每次只施加差值的 25%，单次最多 0.05°。拒收或失联超过 200 ms 时解除锁定，保持已施加的角度偏置，后续角度仍随基准航向变化。重新锁定仍需连续验证。基准流或坐标系重置时必须重建实例。该输出不回写陀螺、姿态或传感器标定。

## 双爪磁场专项复测

每只爪单独完成 MagneticCalibration.fit 的训练与独立复测。另采三组扫姿，每组至少 120 条连续原始磁场记录并覆盖正负三轴。每条提供同一设备坐标系、同一时基的独立参考向量，单位 µT。参考由已知磁场与独立姿态计算。切换工况时保持量程、滤波、设备和外参可追溯。参考观测值不能由本次待测磁场生成。

```python
from xense.taccap.imu_magnetic import FieldSweep, MagneticSurvey

stages = {
    name: FieldSweep(asset_id, run.trace, run.rows, run.reference_us, run.reference_ut)
    for name, run in recordings.items()
}
survey = MagneticSurvey.evaluate(
    asset_id, trace, calibration, reference_id=fixture_id,
    independent_reference=verified_reference, stages=stages,
)
pose = Attitude(asset_id, trace, magnetic_survey=survey)
```

三组分别为独立传感器环境 standalone、装配后 assembled、工作供电状态 powered。必须核对动作与实际电流状态，尤其是从爪的电机工况。每次更换安装或用电状态都需重新核验。检查时标差不超过 1 ms，防止重用标定或其他工况的记录。每组均要求模长误差 RMS ≤ 参考场强的 3%、峰值 ≤ 10%，方向误差 RMS ≤ 2°、峰值 ≤ 5°。这些是专项筛查阈值。survey.checks 记录每组时间范围、偏差向量和残差。任一工况不合格均不能通过 magnetic_survey 入口启用磁反馈。

imu_live.monitor 也接受 magnetic_survey。它与 field_ut 或 magnetic_calibration 互斥。原有入口为兼容保留，未提供专项复测证据时不得将其输出标为通过专项验收。默认六轴可继续运行。专项复测不写硬件参数。


### 精度验收时拒绝降级数据

使用动态零偏时，可给 `RestTracking` 或直接构造的 `Attitude` 传入
`reject_degraded_bias=True`。当本帧实际使用的零偏质量为 `degraded`，
`Attitude` 在积分前中止并复位姿态，实时监测退出，需重新开流并确认静置。
`NineAxisStream` 停止派生回调，错误见 `fusion_error`，原始采集独立继续。
已丢失的姿态区间不可跨段拼接。默认关闭以保留原有的降级跟踪及温度恢复行为。
直接调用 `GyroCompensator.feed` 时仍需逐帧检查返回值的 `quality`，
不能用更新后的 `status()["quality"]` 代替本帧质量。

### 禁学后的重捕获

显式禁止学习时，自动估计器不更新零偏和观测置信度。它可以在内存中保留
有限长度的陀螺、重力方向及温度统计，用于解禁后的假设检验。预判只看历史
是否支持缓慢变化，或是否存在与重力方向变化不相符的单轴横向阶跃。
仅有绕重力轴的变化不能启用这两条恢复路径。

解禁后须重新收集 20 个连续合格的约 200 ms 块，比较前后半段、温度、
重力方向及与历史趋势的差异。单轴路径只估计有横向证据的分量，保留
其余分量。候选不参与当前行输出，任何拒绝都会清空候选。新一轮禁学
或改变采集模式会作废尚未提交的证据。默认路径在提交前还会检查整段
证据的有符号航向残差。超时仍按原定解禁时刻计算，调用方可使用
`assess_recovery(status, release_us=release_us)` 复核。

`status()` 中的 `drift_check_active` 表示正在核验历史假设，`fresh_blocks`
为当前新证据块数，`drift_recoveries` 为通过该路径恢复的累计次数。
不确定度增长时间取决于初始方差和过程噪声，114 秒只是一个特定配置的结果。
方向不明时可继续降级，不能靠重置计时或强制确认静止解除保护。

### 录制数据的慢转检查与静置积分复核（实验性）

适用场景是回放或离线质量检查。输入须来自连续的同一代 V3 记录，
中间段建议取 30 秒，前后各保留至少 10 秒相邻原始数据。先完成独立确认的
静止初始化。按时间顺序把每行送进估计器一次，前后文仅供检查。
`motion_veto` 有返回原因时，整段禁止学习。返回 None 时仍由估计器自主判断。
外部运动信息始终具有否决权。不要将检测结果用作外部确认静止的 True。

```python
from xense.taccap.imu_integration import motion_veto, review_motion

# before、rows、after 是可重复迭代的原始记录列表。
# tracker 已处理 before，尚未处理 rows 和 after。
reason = motion_veto(rows, trace, before=before, after=after)
veto = known_motion or reason is not None
outputs = [
    tracker.feed_dual(row, confirmed_stationary=False if veto else None)
    for row in rows
]
audit = review_motion(
    outputs, trace, before=before, after=after, allow_rest_correction=not veto
)
```

跨边界比较相邻 10 秒的有符号角速度，检查单向阶跃与往返变化。
`review_motion` 使用 `motion` 分支及微秒时标，输出沿平均重力轴的相对积分
`motion_rad`，单位 rad。它另外检查加速度、温度、陀螺波动、持续角速度
和区间内的方向变化。只有显式允许且所有检查通过时，`reason` 为
`rest hypothesis`，此时 `reviewed_rad` 利用每个约 0.5 秒块相邻块的均值估计
残差，排除当前块。其他情况保留原积分。失序、饱和、跨会话或数据无效会报错。
复核不会回写估计器、六轴 CSV 或设备标定，也不会修改已经返回的运动角速度。

该方法需要未来数据。慢转在全部前后文内保持匀速、被零偏抵消或低于噪声时，
六轴信号仍可能无法辨认，静置假设可能滤除真实低频运动。请同时保留原积分、
复核值和原因。不要把这个复核结果用作实时控制输入、绝对航向或运动精度证明。
