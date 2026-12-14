# 主爪和从爪的原生六轴 FIFO 采集

本开发分支基于 SDK 0.5.2。需要配套固件支持 0x1A v1、V2 采样时标和轮询交换。请用分支源码重新构建 C++ 调用程序或 Python 扩展。原发行版和随包固件不包含本扩展。按协议探测能力，缺少支持会报错，不自动升级或退回定频。

## 全量程与兼容性

| 调用 | 当前开发固件 | 较旧固件 |
| --- | --- | --- |
| `start_native_imu_v3` + `imu.on_data_v3` | 两爪均要求原生 V3，从爪另需 0x5D 版本 2 | 能力不足时明确失败 |
| `start_native_imu` + `imu.on_data` | 优先 V3，回调中的六轴物理量由原始计数换算 | 旧原生固件可用 V2，缺少原生接口时失败 |
| `imu.read_once_v3` | 单次读取 0x19 | 仅支持该命令的设备可用，不能据此判断原生开流能力 |
| `imu.read_once`、`start_streaming`、`start_exchange` | 保留既有单读、定频与 V1/V2 格式 | 保留既有协商逻辑 |

两爪先确认 0x1A 状态和启动会话，再发 0x1A 子操作 2，代次为 0。两字节小端位图中的 0x0040 表示原生 V3，0x0020 表示 V2。兼容模式仅在明确支持 V2 或旧原生固件返回 InvalidParam 时选择 V2。超时、畸形响应、传感器读错或流中格式、量程变化均不得触发降级。

V3 载荷为 58 字节。前 44 字节与 V2 相同，C++ 的 `raw` 字段仍是旧定点前缀。使用 `accel_mps2` 和 `gyro_radps` 读取物理量。额外字段 `accel_raw`、`gyro_raw` 已按设备轴排列。量程码 `accel_fs`、`gyro_fs` 为 0 至 3，分别对应 ±2/4/8/16 g 和 ±250/500/1000/2000 °/s。每轴计数乘满量程再除以 32768。加速度再乘 9.80665，角速度再乘 π/180。`saturation_mask` 低三位对应加速度 XYZ，接着三位对应角速度 XYZ。该标记提示原始计数到达端点，旧前缀触顶不影响 V3 值。

## 频率选择

`start_streaming` 和 `start_exchange` 仍请求固定的输出频率。在高频模式下，固件可以从更密的 FIFO 记录中选样。要按硬件实际产出逐条交付，验收时使用 `start_native_imu_v3(divisor=1)`。加速度和角速度共用一条六轴记录，保留重力分量。固件调整硬件分频及低通滤波，稳定后每条有效记录均进入发布流程。

| 分频因子 | 名义频率 | 用途 |
| --- | --- | --- |
| 1（接口默认） | 1125 Hz | 最高吞吐量压力测试 |
| 5 | 225 Hz | 接近原 200 Hz 场景，留出速率余量 |
| 10 | 112.5 Hz | 接近 100 Hz 且降低串口负载 |
| 11 | 约 102.27 Hz | 最低档，需留意实际时钟偏差 |

可选整数 1 至 11。1125 / divisor 仅为估算，按每段 `measured_hz` 统计实际频率。V2 报文保留原有定点精度和陀螺仪每轴约 ±327.67 °/s 的表示范围。磁力计和温度沿用最近值。

## Python 最小检查

`g` 为已连接、未开流的 `LeaderGripper` 或 `FollowerGripper`。示例只做短时检查，主爪默认同时读 100 Hz 编码器，从爪默认同时读 100 Hz 电机状态。分别传 `encoder_hz=0` 或 `motor_hz=0` 可只采 IMU。两爪均需独立订阅和核对。

```python
import time


def check_native_imu(g):
    samples = []
    sub = g.imu.on_data_v3(samples.append)
    try:
        started = g.start_native_imu_v3(divisor=1)
        try:
            time.sleep(5)
            done = g.finish_native_imu(timeout_ms=2000)
        except BaseException:
            g.stop_streaming()
            raise
    finally:
        g.imu.off(sub)

    if not (
        started.generation == done.generation
        and done.ready and done.sealed and not done.fault
        and len(samples) == done.published == done.valid_records
        and len(samples) > 1
        and samples[0].mcu_timestamp_us == done.first_us
        and samples[-1].mcu_timestamp_us == done.last_us
        and not any(s.saturation_mask for s in samples)
        and done.measured_hz >= 100
    ):
        raise RuntimeError("Incomplete or slow IMU interval")
    return samples, done
```

C++ 两种夹爪类使用同名方法，用 `g.imu().on_data_v3(...)` 订阅，`done.measured_hz()` 取实际速率。串行调用启停和查询，避免从接收回调调用阻塞接口。更换模式前先结束当前采集。`stop_streaming()` 用于放弃本段。

## 完整性与数据落盘

1. 先注册回调，再开流。开始方法等到固件就绪并收到首样才返回，预热期间的排除数见 `warmup`。双爪均就绪后再开始视频，末帧已获两路 IMU 覆盖后再结束采集。
2. 长测时回调只入队，写盘线程负责落盘并报告任何积压、写失败及丢弃。运行中用 `native_imu_status()` 查快照，`fifo_overflows` 是 `read_errors` 中的芯片溢出次数。`queue_drops` 统计固件 IMU 队列丢弃，主爪混合交换队列丢弃另见交换统计。就绪后出现采集异常会置 `fault`。
3. `finish_native_imu()` 按本次开流代次封口，继续接收已接纳批次，核对设备会话、序号回绕、时间递增、首尾、计数及队列丢弃，再停止交换和数据流。超时或不一致会抛异常，整段拒收。`timeout_ms` 是排空等待预算，串口命令重试和停流另计。
4. SDK 校验截至接收分发。应用需排空写盘队列，复核 CSV 数据行数、首尾和逐条序号。`on_data` 回调异常不会传回调用线程。记录原始 `seq`、`mcu_timestamp_us`、`boot_session_id` 作为独立核查依据。使用采样时标映射到视频和世界锚点共用的 UTC 纳秒，保留 `accel_mps2` 和 `gyro_radps`，不按视频帧率重采样。
5. 发布前用目标硬件实测分频 1、5、10、11，双爪与双摄并发至少 90 分钟，记录频率、间隔分布、完整计数、漂移和视频覆盖。注入断链、过载和复位，确认失效段被拒收。虚拟串口和寄存器模型仅覆盖软件行为。

## 高频交换与诊断

原生模式仍使用硬件分频。主爪每秒默认轮询 200 次，从爪 500 次。普通定频请求保留选样语义。不要用 `start_exchange(imu_hz=1125)` 替代 `start_native_imu(divisor=1)` 来验收原始采样。

从爪高频开流前，SDK 发一条不带目标、也不取遥测的 0x5D V2 请求。有效 V2 响应启用每包最多 6 条和队列反馈。IMU V1/V2 流仅在显式拒绝版本的 InvalidParam 时启用旧版 3 条上限。IMU V3 流禁止回退到旧交换版本。异常握手、超时或不支持原生 0x1A 时明确失败。低频普通模式保留 V1。V2 版本独立于 IMU 数据格式，旧固件和开发镜像可能具有相同版本号。

- 成功交换跨过下一周期时只安排一个当前请求，失败后等一个周期。半双工按等待先后交接，同序号重试继续独占原通信轮次。
- 从爪 V2 在下一周期前发现积压时，可发起最多两次附加读取。自常规请求起超过 4 ms 不再发起补读，已在途应答仍等到结束或超时。补读也检查新控制目标。没有积压时不会凑满 6 条才发送。
- 非到期电机状态可省略。变化的故障或停止快照可提前送达。仅确认过的相同告警可被省略，下一次正常状态仍按设定频率请求。
- 单包上限只是容量约束。实际需检查持续吞吐和队列水位，无法通过无限期停读的验收。超限后保留故障和丢弃记录，拒收该段。

在运行期间及封口前取最后一次快照。原有 `exchange_stats()` 保持可用。诊断单独返回，停止后清零。

```python
d = g.exchange_diagnostics()
print(d.protocol_version, d.telemetry_hz, d.imu_per_reply)
print(d.pending, d.max_pending, d.queue_high_water, d.continuation_exchanges)
print(d.rtt_p50_us, d.rtt_p95_us, d.rtt_p99_us, d.max_rtt_us)
print(d.overruns, d.max_start_late_us, d.max_interval_us, d.max_prepare_us)
print(d.motor_omitted, d.motor_alerts)
```

`telemetry_hz` 统计首末有效遥测应答之间的完成率。RTT 分位数取最近 1024 次有效遥测，最大值覆盖本次会话。直方图第 k 项统计携带 k 条 IMU 的应答。主爪记录区共 504 字节，每条有 2 字节前缀。只含 IMU 时，V3 每条 58 字节，最多 8 条，V2 每条 44 字节，最多 10 条，旧 28 字节格式最多 16 条。附加编码器等记录时可用空间相应减少。pending 表示剩余条数，主爪包含混合记录。从爪 V2 才报告队列峰值和 MCU 处理耗时，其他模式相应字段为 0。MCU 处理耗时不含串口传输。overruns 统计常规轮询跨过下一截止时刻的次数，电机控制超期另取从爪 `g.motor.control_stats().deadline_miss_count` 的起止差。

台架复验应分别记录空载、双摄并发和主机负载变化。保留每秒诊断、原始序号、MCU 时标和视频帧时标。对比不同协议时固定设备、采样档和摄像头设置。长测至少 90 分钟，要求 FIFO、交换、SDK 和文件各层计数一致，无缺号、重复、倒退、未覆盖帧或新增控制超期。超限停读的单独故障注入必须触发拒收。
