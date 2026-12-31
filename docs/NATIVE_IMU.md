# 主爪和从爪的原生六轴 FIFO 采集

SDK 0.5.4+dev2 兼容正式固件 1.3.5 和送测固件 1.3.5+dev1 至 dev3（回读 1.3.5.1 至 1.3.5.3）。原生采集要求 0x1A v1、V2 采样时标和轮询交换。缺少支持会报错，不自动升级或退回定频。

<a id="v213"></a>
## V2.13 开发协议接入

正式固件 1.3.5.0 沿用 V2.12。V2.13 是开发协议文档版本，IMU 数据格式仍按 V1 / V2 / V3 选择。主从爪在连接时通过 `0x6B 01 0A` 读取能力。接入时按角色与所需位判断，避免将整个能力字与某个构建绑定。

| 能力位 | SDK 0.5.4+dev2 行为 | 缺少时的处理 |
| --- | --- | --- |
| 10 | V3 按 `(valid_flag >> 8) & 0x3f` 读取饱和掩码，零值也有效。`0x61` 读取零基偏移 39，`0x6C` 的判定依据为换轴前计数 | 保留旧固件端点判定，取反轴 +32767 有歧义 |
| 11 | `imu.read_base_mount()` 查询 `01 0E`，与 `imu.read_mount()` 的光学外参分开 | 正式版 1.3.5 无本体外参时返回 Python `None` 或 C++ `nullopt`。通信或格式错误仍报错 |
| 12 | 从爪可用 `motor.control_diagnostics(age)` 读取 `0x5F`，MIT 失能需核实新反馈及末目标处置 | 正式版 1.3.5 保留失能 ACK 路径，无法据此证明电机已停 |
| 13 | 从爪需同时有位 12，才可使用 PRIVATE 的新状态帧确认停机。仅有位 13 时拒绝该能力组合 | 仅有位 12 时，失能应答后用空载荷 `0x52` 检查模式。仅 MIT 继续确认，PRIVATE 报告已发失能但无法确认 |

位 13 扩展确认范围，不切换电机协议。1.3.4.12 的兼容路径见下表。dev3 主爪合并与独立上报均过滤 V1/V2 中的 V3 专用位。回放 dev1/dev2 的 `0x14` 合并包时，只解释旧 IMU 有效标志的低四位。

## 外参和从爪停机兼容性

| 固件 | `imu.read_mount()` 光学外参 | `imu.read_base_mount()` 本体外参 | 从爪停机 |
| --- | --- | --- | --- |
| 1.3.3 正式版 | 无 | 无 | 沿用原流程 |
| 1.3.4.12 开发版 | 无 | 01 0B，schema 1 | 仅 MIT 支持 0x5F 确认 |
| 1.3.5 正式版 | 01 0B，schema 2 | 无 | 沿用原流程 |
| 1.3.5.1、1.3.5.2 送测版 | 01 0B，schema 2 | 01 0E，schema 1 | 位 12 仅支持 MIT 确认 |
| 1.3.5.3 送测版 | 01 0B，schema 2 | 01 0E，schema 1 | 位 12 和 13 同时置位，MIT 与 PRIVATE 均可用 0x5F 确认 |

旧开发版处于 PRIVATE 时，SDK 提交失能后报告无法确认。确认流程、异常与验证步骤见[停机复核](IMU_MOTOR_TESTING.md)。

外参查询使用 `0x6B`。光学外参给出相机光学原点在 IMU 下的位置和 `q_imu_from_optical`，本体外参给出 IMU 原点在 Base 下的位置和 `q_base_from_imu`。位置单位为米，四元数顺序 xyzw。两项均为只读名义值，SDK 不再次旋转数据。固件不支持时返回 None 或 nullopt，身份冲突、格式错误或超时仍报错。能力位 11 表示支持独立本体外参查询。SDK 默认随包镜像仍为 1.3.5。

## 全量程与兼容性

| 调用 | 当前开发固件 | 较旧固件 |
| --- | --- | --- |
| `start_native_imu_v3` + `imu.on_data_v3` | 两爪均要求原生 V3，从爪另需 0x5D 版本 2 | 能力不足时明确失败 |
| `start_native_imu` + `imu.on_data` | 优先 V3，回调中的六轴物理量由原始计数换算 | 旧原生固件可用 V2，缺少原生接口时失败 |
| `imu.read_once_v3` | 单次读取 0x19 | 仅支持该命令的设备可用，不能据此判断原生开流能力 |
| `imu.read_once`、`start_streaming`、`start_exchange` | 保留既有单读、定频与 V1/V2 格式 | 保留既有协商逻辑 |

两爪先确认 0x1A 状态和启动会话，再发 0x1A 子操作 2，代次为 0。两字节小端位图中的 0x0040 表示原生 V3，0x0020 表示 V2。兼容模式仅在明确支持 V2 或旧原生固件返回 InvalidParam 时选择 V2。超时、畸形响应、传感器读错或流中格式、量程变化均不得触发降级。

V3 载荷为 58 字节。前 44 字节与 V2 同布局，V3 可多出饱和标志位，C++ 的 `raw` 字段仍是旧定点前缀。使用 `accel_mps2` 和 `gyro_radps` 读取物理量。额外字段 `accel_raw`、`gyro_raw` 已按设备轴排列。量程码 `accel_fs`、`gyro_fs` 为 0 至 3，分别对应 ±2/4/8/16 g 和 ±250/500/1000/2000 °/s。每轴计数乘满量程再除以 32768。加速度再乘 9.80665，角速度再乘 π/180。`saturation_mask` 低三位对应加速度 XYZ，接着三位对应角速度 XYZ。旧前缀触顶不影响 V3 值。

主、从爪连接时通过 `0x6B 01 0A` 查询能力，单次读取和订阅共用结果，无需手动调用 `imu.capabilities()`。1.3.3 等早期固件跳过查询。

- 能力位 10 置位时，采用 `valid_flag` 的位 8–13，包括全零。芯片读数 −32767 取反后为 +32767，零掩码表示没有饱和。
- 正式版 1.3.5 未声明该位，掩码为零时沿用端点判断。若加速度 X 和角速度 X 都为 +32767，旧规则得到 `0x09`。仅凭这两个计数无法还原芯片是否实际饱和。
- 离线静态解码没有连接信息。C++ 已确认记录设备支持能力位 10 时可传 `IMU::decode_v3(data, size, true)`。

## 频率选择

`start_streaming` 和 `start_exchange` 仍请求固定的输出频率。在高频模式下，固件可以从更密的 FIFO 记录中选样。要按硬件实际产出逐条交付，验收时使用 `start_native_imu_v3(divisor=1)`。加速度和角速度共用一条六轴记录，保留重力分量。固件调整硬件分频及低通滤波。固件 1.3.5（`eb15173`）起，原生 V3 逐条发布芯片的每个样本，`timestamp_us` 是该样本自己的采样时间，与 `TIME_SESSION.time_us` 共用同一 MCU 微秒时基。帧率跟随芯片实际 ODR（实测约 1120–1136 Hz），不插值、不重复；相邻时标约等于芯片样本间隔（`divisor=1` 约 0.79–0.99 ms），不再按 1125/divisor 精确限频。相邻发射帧间隔超出名义周期 0.5 至 2.1 倍按故障处理。已发射帧的序号连续、时标严格递增且唯一。`valid_records` 等于发布的有效原始样本数。（1.3.4.11–1.3.4.13 及旧版 1.3.5 `db5465d` 按 MCU 1125/divisor 网格出帧，相邻间隔可为两个周期，已撤回。）

| 分频因子 | 名义频率 | 用途 |
| --- | --- | --- |
| 1（接口默认） | 1125 Hz | 最高吞吐量压力测试 |
| 5 | 225 Hz | 接近原 200 Hz 场景，留出速率余量 |
| 10 | 112.5 Hz | 接近 100 Hz 且降低串口负载 |
| 11 | 约 102.27 Hz | 最低档，需留意实际时钟偏差 |

可选整数 1 至 11。原生 V3 的分频后标称频率为 1125 / divisor，实际发射频率跟随芯片 ODR，按每段 `measured_hz` 统计。V2 报文保留原有定点精度和陀螺仪每轴约 ±327.67 °/s 的表示范围。磁力计和温度沿用最近值；磁力计独立按标称 100 Hz 更新，不能按六轴帧重复填充。

### 按目标频率选择

Python `t.resolve_imu_rate(hz, mode)` 和 C++ `xense::taccap::resolve_imu_rate`（`<taccap/components/imu_rate.hpp>`）共用一套选择逻辑。要求有限数值，范围 1 至 1125 Hz。默认严格原生。先订阅采集回调，再启动。编码器或电机反馈的默认值仍为 100 Hz。

| 模式 | 行为 | 200 / 400 / 500 / 1000 Hz 的结果 |
| --- | --- | --- |
| `native` | 仅接受 1125/D，D=1…11 | 四个请求都明确报错，225 等原生档可直接启动 |
| `at_least` | 选择标称频率不低于目标的最低原生档 | D5 / D2 / D2 / D1，标称 225 / 562.5 / 562.5 / 1125 Hz |
| `fixed` | 兼容交换模式，整数 Hz，divisor 为 0 | 请求原频率，可能选样，不承诺原始全量 |

```python
import xense.taccap as t

plan = t.resolve_imu_rate(200, "at_least")
profile = t.ImuProfile(8, 2000, 3, 3)
plan, status = t.start_imu_rate(g, 200, "at_least", profile=profile)
# 采集期间逐条保存 V3 数据。停止时核对实际频率、封口和序号。
finish = g.finish_native_imu()
diag = g.imu.repeat_trace(finish.generation)  # 仅支持子操作 12 的固件
```

`native` 和 `at_least` 要求原生 V3，配置不兼容时失败。实际速率受时钟误差影响，`at_least` 只保证档位选择。固定输出使用 `plan, _ = t.start_imu_rate(g, 400, "fixed")`，不接受自定义 profile，结束用 `g.stop_streaming()`。以上选择只作用于六轴，独立磁场历史保持标称 100 Hz。

### 同值告警与故障来源

可选的 `IMU.repeat_trace(generation)` 返回 64 字节只读诊断。旧固件不支持时显式查询报 ProtocolError，不影响旧 V3 开流。采集脚本配置 `require_repeat_trace: true` 需要严格模式，在封口和复读时核对代次、会话、档位和含预热的记录数。启动及运行故障时尽力保存诊断，不能将缺失快照当作无错。

同值超过 20% 只记告警。reason 为 1 时记录数与待配边沿冲突，2 表示持续成对重复，3 表示长时间冻结。保护触发仍拒收本段。磁场分页保留聚合 `fault`，并提供 `fault_flags`。位 0x04 对应原生流异常，0x08 对应磁场历史异常，两位可同时出现。仅看到分页失败无法判断磁力计硬件损坏。

## 配置单次 V3 采集

主从爪共用 C++ 和 Python 的 `ImuProfile`。下例中 `g` 为已连接且未开流的设备。完整记录时先订阅 V3 回调。同步查询放在采集控制线程，不要在回调内查询。

```python
import time
from xense.taccap import ImuProfile

settings = ImuProfile(accel_g=4, gyro_dps=500, accel_dlpf=2, gyro_dlpf=3)
settings.validate(divisor=1)
if not g.imu.supports_profile():
    raise RuntimeError("Firmware lacks configurable V3")
start = g.start_configured_imu_v3(settings, divisor=1)
try:
    time.sleep(1)
    state = g.imu.read_config(start.generation)
    print(state.profile.accel_g, state.profile.gyro_dps,
          state.profile.accel_dlpf, state.profile.gyro_dlpf)
    if state.mag_valid:
        print(state.mag_raw, state.mag_uT, state.sample_us - state.mag_us)
    done = g.finish_native_imu()
except BaseException:
    g.stop_streaming()
    raise
```

| 参数 | 允许值 | 默认值 |
| --- | --- | --- |
| accel_g | 2、4、8、16，各表示双向满量程 g | 8 |
| gyro_dps | 250、500、1000、2000，各表示双向满量程 °/s | 2000 |
| accel_dlpf | 码 0–7 对应标称带宽 246、246、111.4、50.4、23.9、11.5、5.7、473 Hz | −1 自动 |
| gyro_dlpf | 码 0–7 对应标称带宽 196.6、151.8、119.5、51.2、23.9、11.6、5.7、361.4 Hz | −1 自动 |

自动档随分频 1、2–3、4–8、9–11 分别选择码 0、2、3、4。显式带宽须小于标称输出率的一半，分频大于 1 时陀螺仪只能选 1–6。滤波器不旁路。窄带滤波会改变延迟，调整后请复核相机时间偏移。

配置只在本次原生采集生效，停流恢复原设置，不写 Flash。旧入口、旧帧和七列 CSV 保持原样。新入口先探测能力，缺少支持时直接报错。开流和封口时按会话、代次、分频、量程及实际滤波码核对。可在下一次开流或重启前回读已封口采集的快照。回读使用配置时逐寄存器核验的结果，不重新访问 SPI。

磁力计量程固定。旧帧磁场仍受 int16 × 0.01 µT 限制。新快照提供设备坐标系补偿前 `mag_raw`（0.15 µT/计数）与补偿后浮点 `mag_uT`。`mag_status` 位 0、1、3 分别为 DRDY、DOR、HOFL。无有效观测或最近读取溢出时 `mag_valid` 为假。磁场会保持上次有效值，比较 `mag_us` 去重，用 `sample_us - mag_us` 检查年龄。时标为 MCU 读到磁场的时刻。快照不保证逐条交付磁转换，不代表磁场与六轴同步。

双腕脚本可在配置顶层加入 `"imu_profile": {"accel_g": 4, "gyro_dps": 500, "accel_dlpf": 2, "gyro_dlpf": 3}`。两台设备各自验证首尾配置，约每秒记录一次诊断和磁场，拒绝全段没有磁场时标更新的采集。省略该键即走原来的 V3 流程。实机请覆盖各档与停流恢复，再测双 1080p30 静置短测和长测。静置仅验证数据通路，满量程、噪声、带宽和延迟精度需额外参考设备验证。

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

## 可追溯的双腕采集

C++ 使用 `g.imu().native_trace(generation)`，Python 使用 `g.imu.native_trace(generation)`。可选 0x1A 子操作 3 独立查询 132 字节诊断。generation 为零可在开流前核对角色及 40 位构建标识。封口并成功停止后用本段代次再读一次，与 session、真实分频、量程、偏置、队列和时间诊断交叉核对。旧固件不支持该查询时单独报错，旧 API 与 V3 采样报文不变。不要只通过相同的版本字符串识别镜像。

Linux 采集入口为 `scripts/imu_trace/capture.py`。先编译同目录下的 frames.c 为 frames，使用本次构建的 Python 扩展。传入 JSON 配置，顶层包含完整的 firmware_commit 和 sdk_commit，master 与 slave 各含 sn、port、video、camera_serial，使用固定设备路径。省略 --output 只做设备预检。指定新目录 --output 后按 --divisor 和 --seconds 采集，默认最高档 30 秒。--stationary 启用静态初筛，要求重力模长均值偏差不超过 2%，角速度均值向量模长不超过 0.01 rad/s。--images 另存按 V4L2 序号命名的 MJPEG 图像及校验值，适用于短时联合标定输入。未加此参数只留帧时标，无法回放 VIO。相机数据须与对应夹爪刚性固定。

1. `from xense.taccap import imu_recording as rec`。每爪使用一个 rec.ImuWriter，先订阅 on_data_v3，再调用 start_native_imu_v3。回调只入有界队列。先停相机，覆盖末帧后 finish_native_imu，再取消订阅并关闭 writer。写入失败拒收。捕获目录保留原始序号、展开的段内索引、设备轴计数、量程、温度最近值、有效标记、MCU 采样时间及主机到达时间。
2. 每个设备用 rec.probe_clock 在采集前、中、后记录多组主机单调时间往返区间、MCU 微秒及会话。视频期间约每 3 秒采一组，最后一秒不另加组。流中每组先测 3 次，若最短 RTT 仍超过 400 µs，则错开时间追加最多 4 组各 3 次探测，启动追加探测的时间预算为 25 ms。保留全部请求和响应时刻，按同一组处理。命令错误直接报告，不放宽 1 ms 校时核验。每组取最低 RTT 的请求中点，按相邻对时点分段换算 MCU 时间。主、从爪独立换算，再与帧和世界锚点共用一个 UTC 偏移。详见下方的时钟质量检查。
3. rec.export_wrist(source, destination, capture) 流式复核原始计数对应的 SI 值、采样率、队列、首尾、序号回绕及两爪对全部视频时标的覆盖，复读 CSV 后一次发布到新目录。质量文件单列 DRDY 迟到、漏边沿及时间模型修正，需结合动态参考复核。原始目录及其派生目录一并保留，失败段不可补行发布。
4. 缺省按 master 和 slave 输出。需要左右格式时传 bindings，分别以 master 和 slave 为键，每项包含 serial、camera_serial、side（left 或 right）及实测 T_cam_imu（IMU 到相机，平移单位米，齐次 4×4 矩阵），另传下节的一种世界锚点时间。检查两侧唯一性、设备序列号、时钟锁定、偏置匹配、右手旋转和齐次矩阵后输出 imu_umi_left.csv、imu_umi_right.csv 和 metadata.json。只输出腕部范围，不生成头部数据或虚构外参。
5. 客户 CSV 固定 time_ns,ax,ay,az,gx,gy,gz。加速度含重力，角速度为 rad/s。使用真实时间戳积分。按设备和滤波配置实测噪声密度、偏置随机游走，按相机组合标定内外参与时间偏移。向 Kalibr、OpenVINS 或 VINS-Fusion 转换时检查轴定义、外参方向和时间偏移符号。不要把本表列顺序直接当成 EuRoC 的角速度在前格式。

运行 scripts/imu_trace/check_offline.py 可验证合成双爪数据。该测试不连接设备，不能代替最高档并发长测及动态标定。

### 世界锚点与左右腕导出

`export_wrist` 和 `reexport_wrist` 在传入左右绑定时必须指定一个真实锚点事件。两种输入互斥，均为整数纳秒。SDK 只转换事件时间，不建立世界坐标系或估计位姿。

| Python 参数 | 回放命令参数 | 数据来源与处理 |
|---|---|---|
| `world_anchor_mono_ns` | `--world-anchor-mono-ns` | 事件发生时采集主机同一次启动的 `time.monotonic_ns()`，与视频帧使用同一个 `host_offset_ns` 转成 UTC |
| `world_anchor_utc_ns` | `--world-anchor-utc-ns` | 已在本段统一 UTC 时间轴上的事件，保留原值。减去本段偏移仅用于校验所属时间窗 |

离线导出不访问设备。准备与本次采集对应的 `bindings.json`，将真实的单调时钟事件值填入环境变量 `ANCHOR_MONO_NS`。输出目录必须尚不存在。

```bash
python scripts/imu_trace/capture.py --replay "$RECORDING" --output "$NEW_OUTPUT" \
  --bindings bindings.json --world-anchor-mono-ns "$ANCHOR_MONO_NS"
```

如果事件已经转换到本段 UTC 时间轴，改用 `--world-anchor-utc-ns "$ANCHOR_UTC_NS"`。Python 可用 `rec.reexport_wrist(source, destination, bindings=bindings, world_anchor_utc_ns=anchor_utc_ns)`。不要在导出时重新取当前时间，也不要默认用视频首帧代替锚点。诊断模式 `--verify-shared-rate` 禁止左右绑定和锚点。

- 有效主机校时点至少两个，读窗与偏移跨度各不超过 1 ms。带锚点导出还要求这些点包围锚点和双腕完整 IMU 时间段，相邻有效点间隔沿用设备校时上限 15 秒。允许锚点早于视频第 0 帧。缺失证据时停止导出，不截断、不补点。
- MCU 微秒、`CLOCK_MONOTONIC_RAW` 和其他机器的时钟要先转换到上述时间轴。时间窗能拒绝越界或明显错用的值。若两个时间域数值恰好重叠，仅凭整数无法证明事件来源，调用方仍需验证时钟与事件对应关系。
- `metadata.json` 中 `world_anchor.time_ns` 是最终 UTC。用 `anchor_clock` 回查输入域、原值和单调时间，用 `host_clock` 回查偏移、有效区间、最大间隔及接受和剔除数量。每个 `imu` 条目同时记录设备角色、视频时标文件、IMU 和校时文件。
- 严格模式的左右导出还要求传输、交换和从爪控制诊断。保留原始目录中的 `derived`，SDK 会核对初次采集记录与质量报告的校验值，再比对六轴、视频时标和已记录磁场的原始文件摘要。没有初次导出的记录标记为 `checked_against_bench=false`。已声明保存图像的记录逐帧核对原目录 JPEG 与清单，输出目录不复制图像。仅有帧时标时无法进行图像回放。

### 逐腕 VIO 标定与 Kalibr IMU 文件

默认导出仍只需原有绑定。要同时输出两份 Kalibr IMU 文件，在 `bindings.json` 的 master、slave 各增加一个 `vio` 对象，保留外层 `T_cam_imu` 和真实世界锚点。命令行及 Python 使用相同检查。每份对象只包含以下字段。

| 字段 | 来源与单位 |
| --- | --- |
| `serial`、`camera_serial`、`calibration_id` | 从本次标定记录读取的两台设备序列号与非空记录编号。序列号必须和外层绑定及采集一致 |
| `profile` | 用于测定噪声的配置，完整给出整数 accel_g、gyro_dps、accel_dlpf、gyro_dlpf、divisor，须匹配采集回读 |
| `rostopic` | 各腕独立的绝对话题名，例如 /umi/left/imu。每段以英文字母或下划线起始，可含数字 |
| `timeshift_cam_imu` | 相机与该 IMU 联合标定的有符号秒数，按 [Kalibr 定义](https://github.com/ethz-asl/kalibr/wiki/Yaml-formats) 使用 t_imu = t_cam + timeshift_cam_imu |
| `accelerometer_noise_density`、`gyroscope_noise_density` | 连续时间白噪声密度，单位分别为 (m/s²)/√Hz、(rad/s)/√Hz |
| `accelerometer_random_walk`、`gyroscope_random_walk` | 偏置驱动白噪声密度，单位分别为 (m/s³)/√Hz、(rad/s²)/√Hz |

四个噪声参数均为有限正标量，需按设备和配置实测并复核。导出器只验证输入一致性和覆盖范围。不要用手册典型值、逐帧标准差或另一台设备的拟合值填充。SDK 会从对应腕部的 UTC 样本计算 `update_rate`，与噪声参数、话题名一起写入 `imu_umi_left.yaml`、`imu_umi_right.yaml`，计入 SHA256SUMS。

`metadata.json` 的每只腕部包含 `vio_calibration`、`kalibr_imu_file`、`T_cam_imu`、`timeshift_cam_imu`、`timeshift_convention` 和 `timeshift_applied=false`。导出器仅用时移检查对应 IMU 是否仍覆盖首尾帧。原始 UTC 时间、视频时标及世界锚点保持不变。下游按约定应用一次时移，并另行准备相机内参与 camchain 文件。缺一侧、配置错配、话题重复、数值无效或时移越界都会终止整次发布。

### 主机调频与时间映射

在提供 `CLOCK_MONOTONIC_RAW` 的系统上，采集脚本在起止和循环内（约每 250 ms）读取主机时钟，不增加串口请求。`host_raw_clock` 每项保存单调时钟中点、RAW 时间、读取窗口宽度，单位均为 ns。两爪各自用低 RTT 探测把 MCU 时间映射到 RAW，再通过共用的主机探测映射回视频使用的 MONOTONIC，最后加上同一个 UTC 偏移。RAW 自身没有 Unix 纪元，不直接写入客户 CSV。只有时间坐标经过插值。

- 单次 RAW 读取窗口大于 100 μs 时立即重读主机时钟，每个校时点最多尝试 3 次，不重读 IMU 或增加串口请求。超限尝试按 `[目标索引, MONOTONIC 中点, RAW 时间, 窗口宽度]` 写入 `host_raw_retries`（索引从 0 开始，时间单位 ns），不参与插值。连续 3 次超限即报错。复读同时检查重试记录的顺序与时间连续性，报告在 `validation_detail` 中给出重读次数与最大拒收窗口。
- 用于映射的 `host_raw_clock` 仍独立校验。任一保留窗口大于 100 μs、时钟倒退、相邻探测相隔超过 1.5 s、无法包围校时点或两时钟增量差超过 600 ppm 加读取余量时拒收。标记需要 RAW 的记录丢失该列时拒收。无此时钟的平台和早期采集默认沿用 MONOTONIC 校验。
- `quality.json` 记录 `validation_basis` 和 `validation_detail`。原始 MONOTONIC 指标仍用于对比。带 RAW 的记录在 MCU 到 RAW 的插值域执行下述三项 1 ms 校验，查看 `validated_residual_max_ns`、`validated_directional_max_ns` 和 `validated_step_with_margin_max_ns`。用 `clock_*.csv` 的 `host_raw_ns` 和 `capture.json` 的主机探测复现第二段时间转换。相机仍使用驱动时标，未测物理曝光偏差。

### 旧记录的双爪诊断

没有 RAW 参考且两侧单向预测均超限时，可显式运行下列命令。默认导出仍按原门限拒收。

```sh
python scripts/imu_trace/capture.py --replay /data/legacy --output /data/diagnosis --verify-shared-rate
```

诊断先核对设备、会话、原始留点误差和阶跃含 RTT 余量。每爪必须只有一个符合条件的连续速率转折。转折前后各取五点，每侧跨度至少 20 秒，拟合偏差最多 100 μs，两条直线交于相邻探测间隔内部的 10% 至 90%。两爪速率变化需同向、幅度各不超过 500 ppm、相差不超过 20 ppm，转折时刻相差不超过 2 秒。用另一爪估计的连续调频量复核本爪全部探测，三项检查仍执行 1 ms 限制。仅校验时扣除该项，导出保持原始分段对时点和六轴值。

结果限定为 `legacy_bench_diagnostic_only`，禁止绑定左右、外参或世界锚点。两爪可能受到相同干扰，交叉复核不能替代独立时钟证据。带 RAW 的记录不能启用此模式。

### 时钟质量检查与离线重导出

设备时钟相对主机的速率可能随时间变化。导出时只在相邻对时点内用整数比例换算每条记录的采样时间，四舍五入到纳秒。原始 MCU 时间、序号、六轴值和样本数保持不变。禁止外推样本、补行和强行递增。协议、设备交换频率和 V3 原始记录格式保持兼容。

- 每台设备至少需要三组有效对时点。单组最低 RTT 超过 5 ms 则剔除，首尾组必须保留。相邻有效点默认最多相隔 15 秒。采样区间必须在有效点范围内，主机和 MCU 时间严格递增，会话不变。每段斜率必须在 990 到 1010 ns/μs 之间。主机 UTC 偏移跨度超过 1 ms 时整段拒收。
- 逐个留出对时点，内部点由前后邻点预测，首尾点仅在校验时使用同侧两点预测。有足够数据时，再分别用前、后三个点做单侧线性预测。任一误差超过 1 ms 时拒收。留点误差衡量对时中点的一致性，不能代表绝对 UTC 或曝光同步精度。
- 为识别持续跳变，另取每个边界左右各最多四个对时点。只用各侧内部相邻斜率的中位数消除局部漂移，比较两侧相位中位数。跳变量绝对值加两侧各自 RTT 中位数的一半，超过 1 ms 时拒收。高延迟下即使时钟稳定，也可能因证据不足而拒收。两次探测之间出现又消失的跳变可能无法观测。
- `quality.json` 中 `clock.residual_*_ns` 为留点误差，`directional_max_ns` 为双向预测的最大误差，`step_with_margin_max_ns` 为计入 RTT 余量后的最大跳变指标。`max_bracket_violation_ns` 记录留点误差超出该点半个 RTT 的最大量，仅用于诊断。阈值均为内部筛查条件。
- `metadata.json` 的 `sdk_commit` 始终表示原始采集版本，`exporter_sha256` 标识本次重导出的 Python 实现。按每台设备的 `clock_file` 读取对时表，`group` 从零开始对应 `capture.json` 的 pre、during 各组和 post。每行包含 MCU 微秒、主机单调纳秒、RTT、误差和从上一点至该点的速率偏差。无对应区间或预测所需点数不足的列留空。`scale`、`shift_ns` 和 `ppm` 仅概括首尾关系，重建时间必须使用分段对时表和 `host_offset_ns`。

在加载本次 SDK 的环境中，对已封口的原始目录执行以下命令。命令不会访问设备。输出目录必须尚不存在，父目录需已存在。

```sh
python scripts/imu_trace/capture.py --replay /data/soak --output /data/replayed
(cd /data/replayed && sha256sum -c SHA256SUMS)
```

输入需包含 `capture.json`、双腕 `raw_*.csv` 和 `frames_*.csv`。台架命令还检查控制超期、量程、时长和帧数。启用图像保存的记录还需保留原图及 `images_*.sha256`。重导出沿用记录中的设置，不能叠加采集参数。SDK 接口 `rec.reexport_wrist(source, destination)` 运行与 `export_wrist` 相同的双腕数据校验，可传入实测绑定和世界锚点。现场台架验收使用上述命令，以包含台架附加检查。未封口、手动中止或校验失败的记录不能生成合格数据。

## 双爪严格验收

在 scripts/imu_trace/capture.py 的 JSON 配置顶层加入 `"strict_imu": true`。两台设备均须使用带 TIM1 捕获和 0x1A/7 诊断的固件。原有 require_tim1 和 require_pair_trace 仍仅要求主爪，三项默认关闭。普通 V3 客户端不会自动发送新命令。严格模式不降级到 EXTI 或用软件时标补缺。

1. 启动时核对每爪的设备会话、代次、READY 和 TIM1 来源。采集中读取原生状态、捕获、配对和巡检快照，失败时尽量保存诊断。
2. 封口后核对同一代次和会话的三份证据。要求时钟已锁定、无时间替代、无配对和硬件错误、无配置或边沿故障、至少一轮完整寄存器巡检。quality.json 保留每爪证据，metadata.json 记录 strict_imu 及各自的时间来源。只按固件提交号无法区分同一提交的不同编译选项。
3. `g.imu.guard_trace(generation)` 查询 48 字节版本 1 快照。source 为 1 表示 TIM1，0 表示 EXTI。每 17 次成功比对完成一轮。config_fault 时保留 bank、reg、expected、actual 和 fault_us。edge_faults 统计持续多余的 DRDY 边沿。查询旧代次、旧固件或畸形响应会报错。
4. 兼容模式复读带模型计数与预热数的旧段时，发现漏沿或边沿数与原始记录（含预热）不符仍拒绝；1.3.5（`eb15173`）起发布帧数与原始有效记录数相等。两种模式均检查六轴相邻时标的间隔在名义周期的 0.5 至 2.1 倍内。严格模式无法代替相机外参和曝光同步标定。

## 兼容模式的主爪 TIM1 验证

在 scripts/imu_trace/capture.py 的配置顶层设置 require_tim1 为 true，firmware_commit 填主爪完整提交号。从爪保留旧版时用 slave_commit 单独指定从爪完整提交号。未指定 slave_commit 时沿用双爪同一提交号的检查。普通采集默认不请求新增诊断。预检只能核对提交和角色，同一提交的编译选项要在原生流启动后验证。

主爪 g.imu.capture_trace(generation) 读取可选的 0x1A/4。旧固件不支持时抛出 ProtocolError，不会返回全零。诊断与 58 字节 V3 样本、0x5E V1 和从爪 0x5D V2 独立。启用 require_tim1 时，启动后、定期和封口后均读取硬件快照。在 capture.json、传感器日志和 quality.json 保存统计，metadata.json 按设备记录构建号和已验证的 TIM1_CH1 时间来源。

硬件模式核对代次、会话、封口状态、一次启动、零硬件错误、零模型替代时间戳，要求 paired 等于原始有效 FIFO 记录数加预热数，且不低于发布帧数加预热数（1.3.5 `eb15173` 起二者相等）；另核对 FIFO、发布、接收和复读数量。边沿可能比已配对记录超前一小批。max_age_us 表示软件取走捕获值的延迟。DRDY 迟到、估计漏沿或时钟边界修正非零时，严格验证拒收。旧模式仍按原规则记录时钟告警。数据就绪时间不等于相机曝光时刻，绝对误差仍需外部测量。

### 可选的配对诊断

新版 TIM1 主从爪支持只读的 `imu.pair_trace(generation)`。0x1A/5 返回与原生批次同时冻结的 104 字节现场。默认采集保持兼容，旧固件不支持时显式查询会报错。配置 `require_tim1=true` 和 `require_pair_trace=true` 时，要求同一代次、会话和封口状态，waits 与 recovered 相等，first_error、各类配对错误与 gap_slots 全为零。短暂等待只推迟取数，不改写硬件时间戳。

first_error 的值 1 至 6 依次表示间隔过短或逆序、过长、边沿晚于 COUNT、边沿多、边沿少、持续无数据。现场包含前后候选边沿、COUNT 时间、DMA 消费位置和 CCR。late 与时钟模型的 drdy_late 分开解释。失败后可调用 `imu_recording.inspect_partial(path, divisor=1)` 逐行读取原始 CSV，报告时序异常及估计空缺时隙，仅用于诊断，不会生成验收数据或恢复缺失样本。

## 九轴统一入口与磁场 UTC 导出

一台已连接、空闲的主爪或从爪对应一个读取器。分频 1 下六轴标称 1125 Hz，磁力计标称 100 Hz。两路各自保留原生索引和 MCU 微秒时标。V3 的 `mag_uT` 仍表示兼容快照。独立磁场事件来自 `0x6A` 历史，每个索引只交付一次，即使相邻读数完全相同。没有历史能力的设备可继续使用原 V3 接口，申请九轴读取时会在开流前收到错误。

### Python 回调

```python
import xense.taccap as t

# g 是保持连接的 LeaderGripper 或 FollowerGripper。
ag, fields = [], []
with t.NineAxisStream(g, on_imu=ag.append, on_mag=fields.append,
                      divisor=1, mag_period_ms=100) as stream:
    stream.wait(5)
assert len(ag) == stream.finish.published
print(stream.start.session, ag[0].mcu_timestamp_us)
print(fields[0].index, fields[0].time_us, fields[0].raw, fields[0].uT)
```

- 回调至少提供一个。`on_imu` 接收 `ImuSampleV3`，`on_mag` 接收 `MagSample`。两者都在同一 SDK 工作线程串行执行，分别按各自时标递增，不保证跨传感器的回调到达顺序。仅订阅磁场时仍使用六轴会话进行核对。
- `mag_period_ms` 控制主机取页间隔（10–200 ms，默认 100 ms），单次可能连续收到多个观测。设置 `profile` 可使用已有的量程和滤波配置，`companion_hz` 控制伴随反馈。回调只做短时入队，长测应使用有界队列和独立写线程。不要在回调内等待、操作采集会话或关闭设备。
- 每个上下文只用一次。`wait(seconds)` 或 `check()` 可提前发现异常。退出会尝试封口、读尾页并等待工作线程结束，回调异常也会传给调用者。只有成功退出才使用 `finish`。发生错误时丢弃本段的验收结果，保留原始记录用于诊断。

### C++ 读取

```cpp
#include <taccap/components/nine_axis.hpp>
#include <chrono>
#include <thread>

template<class Gripper>
void read_for_five_seconds(Gripper& g) {
    using namespace xense::taccap;
    NineAxisReader reader(g);
    auto on_imu = [](const ImuSampleV3& s) { /* copy s into a queue */ };
    auto on_mag = [](const MagSample& m) { /* copy m into a queue */ };
    // 在应用线程内重复 poll，结束时单独处理最后一批。
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < end) {
        reader.poll().dispatch(on_imu, on_mag);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    reader.finish().dispatch(on_imu, on_mag);
}
```

应用应频繁调用 `poll()`，例如每 2 ms 一次。每批含 `imu` 和 `magnetic` 两个数组。`dispatch` 在调用线程执行，回调参数的引用仅在批次存活期间有效。单线程独占读取器，设备须晚于读取器关闭。六轴待取队列上限为 4096 条，磁场历史由设备保留 256 条。溢出、时间倒退、错代、磁场停更或尾页不完整会报错。显式 `finish()` 接收尾部，`close()` 和析构仅做清理。

### 导出两个独立的时间序列

回调给出设备时间。需要 UTC 时，用双腕记录器保存校时探测、原始数据与封口证据。两种采集入口独占同一设备，不能并用。双腕配置启用 `"require_mag_history": true`，采集或复读时追加 `--export-mag`。已有完整记录可离线执行以下命令，输出目录须为新目录。

```bash
python scripts/imu_trace/capture.py --replay /path/to/recording --output /path/to/export --export-mag
```

Python 可调用 `imu_recording.reexport_wrist(source, destination, export_mag=True)`。台架导出与原始目录内的磁场文件同名，列定义不同，须分目录保留。

| 导出文件（每爪各一份） | 表头 | 物理含义 |
| --- | --- | --- |
| `imu_master.csv`、`imu_slave.csv` | `time_ns,ax,ay,az,gx,gy,gz` | 原七列六轴，含重力，m/s²、rad/s |
| `mag_master.csv`、`mag_slave.csv` | `time_ns,mx,my,mz` | 设备轴，补偿前磁场，每计数 0.15 µT |

两路使用本爪同一组时钟探测和全段统一的 Unix UTC 偏移。核对时钟覆盖、严格递增、观测数、发布数和原始哈希后一起发布。磁场不插值、不向前填充。`metadata.json` 的 `imu.<标签>.magnetometer` 写入单位、时标来源、会话、代次和原始文件来源。`quality.json` 保存输出频率、最大间隔和校验值。MCU 观测时刻不具备磁转换时刻或相机曝光时刻的硬同步精度。

绑定真实腕侧、外参和世界锚点后，额外文件名为 `mag_umi_left.csv`、`mag_umi_right.csv`。磁场 CSV 是 SDK 扩展，默认关闭。缺少独立历史、超出时钟覆盖、旧记录诊断模式 `--verify-shared-rate` 或原始数据与已存验收记录不一致时拒绝该导出。原始六轴与旧导出格式仍可单独使用。

## 独立磁场观测与验收

严格模式下再显式设置 `"require_mag_history": true` 可同时验收磁场历史。mag_ambiguous 非零会导致磁场验收失败。封口边界按已确认的观测定义，未完成的请求记入 excluded_pending，不追加样本。默认的 time_source 为 mcu_observation。实验固件 mag_fifo=1 时为 fifo_slot，指磁场数据所在的六轴 FIFO 槽。二者均无法直接给出磁转换时刻。实验布局需要逐板验证。单独检查六轴时仍保存巡检中的磁场诊断。

两种角色共用可选的 `0x6A` 能力。原 IMU V3 样本、两种交换包和 `read_config` 快照保持原有大小。旧固件返回不支持时仍可使用原接口。只有要求独立磁场历史的采集才需拒绝旧固件。请在应用线程调用，避免在传输回调中执行同步命令。

```python
# g 是已连接的夹爪。开始前检查 g.imu.supports_mag_history()。
# start 是 start_native_imu_v3 或 start_configured_imu_v3 的返回值。
cursor = 0
page = g.imu.read_mag_batch(start.generation, start.session, cursor)
if page.fault or page.dropped:
    raise RuntimeError("磁场历史不连续")
for m in page.samples:
    print(m.index, m.time_us, m.raw, m.uT, m.status)
cursor = page.next_cursor
```

- 每条记录只对应一次已确认的磁场观测。相同的三轴值可以来自两次真实转换。索引从 0 开始，每段重置。原始值已转到设备轴，`uT` 按每计数 0.15 µT 换算，保留补偿前的值。`read_config().mag_uT` 沿用固件补偿后的定义。
- 默认模式的 `time_us` 为 MCU 确认观测的时间。磁场采集独立于六轴，不能将磁场按六轴频率复制或把观测时间当成 ADC 转换时间、UTC 纳秒或相机曝光时间。快照的 `mag_valid` 表示存在可用缓存，`mag_fresh()` 和批次的 `fresh()` 默认使用 30 ms 年龄限制。
- 每页最多 24 条。若 `next_cursor < published` 则立即接着读取。可重读最近 256 条，100 Hz 时约 2.56 秒。按 100–200 ms 间隔轮询并预留调度余量。`dropped` 是本次请求游标已落后于历史起点的记录数，DOR 是传感器状态告警，二者分开统计。上层应在本次采集内核验前后页的时间、代次和会话。
- `finish_native_imu()` 后继续读取到 `sealed` 且 `next_cursor == published`。在下一次启动前完成。封口固定已完成的观测，不会强制结束正在进行的芯片读取。分频 1–3 时 `slv0_ctrl == 0x89` 表示正在等待读取完成。零缺号只能证明已发布记录的连续性。

在双腕采集脚本的 JSON 配置顶层增加 `"require_mag_history": true` 可启用双爪逐条记录。默认关闭。脚本在采集期间主动取页，封口后读尾部，保存 `mag_master.csv`、`mag_slave.csv` 及独立诊断信息。CSV 按会话、代次、索引、MCU 微秒、三轴原始计数、状态排列。仅在要求磁场历史时启用额外验收。六轴交付 CSV 仍为原七列。

本项目的静置台架目标为 95–105 Hz、正常工况零 DOR/HOFL/总线异常/不完整读取、已确认观测与发布及复读总数一致、每次接纳轮询的磁场年龄 P99 ≤20 ms、最大年龄及相邻观测间隔 ≤30 ms。P99 通过统计超过 20 ms 的比例是否 ≤1% 判断。复读还会检查首尾覆盖、严格递增及重复索引。这些为内部工程门限，无法单独证明每次物理转换都被捕获。先做各档短测和双腕 300 秒并发，确认六轴、通信、控制周期及磁场诊断后再做 90 分钟实机验证。

### 启动资格检查与双相机预热

以下三个 JSON 布尔开关仅适用于 `strict_imu` 台架，旧配置和历史记录默认关闭。主从爪的 V3 和交换包格式保持不变。

| 开关 | 检查内容 |
| --- | --- |
| `require_ag_startup` | 双爪读取 `g.imu.ag_startup(generation)`（0x1A 操作 10）。要求启动、首样、预热计数、会话、代次与封口一致。仅允许 READY 前因 FIFO 持续字节错位（6）、首边沿与 FIFO 解除复位重叠（9）或速率异常（16）进行有限恢复。核验首末原因、尝试次数和恢复耗时，只有一次恢复时原因必须相同。READY 后禁止重启拼接。保存 `initial_ag_startup`、`before_video` 和 `ag_startup`，并在开相机前、采集中、封口后检查。旧固件缺少操作 10 时，开启此项会拒收。 |
| `require_frame_gate` | 使用随本版重编的 frames。双路各自记录 `warm_角色.csv`，需连续 30 个有效间隔（16–50 ms）后才允许共用未来的主机单调时钟起点。两路等待上限 6 秒。就绪后异常直接失败。正式段按驱动时间取左闭右开区间，复读校验帧号、时钟、间隔、帧数、两端覆盖。相机分辨率及帧率仍为 1080p30。 |
| `strict_mag_gaps` | 同时要求 `require_mag_history`。离线复读也拒收超过 `max(18000, 2000 × divisor)` µs 的磁场间隔。分频 10、11 为两个轮询时隙预留余量。报告 `gap_limit_us`、`suspect_gaps`。 |

六轴分频 1 至 11 的预热目标是 `ceil(128 / divisor)`。最多 4 次尝试，固件启动预算 2100 ms，V3 主机等待上限 3 秒。READY 之前丢弃的尝试由独立快照记录。已就绪段内的读错、队列丢弃、采样时钟异常或重启仍会使整段失败。原始时钟探测在等待启动期间持续运行。正式段没有补点、插值或按视频帧率重采样。相机预热保留完整诊断，只用于软件时间窗，不代表曝光硬同步。上述阈值是台架筛查条件，仍需用实机验证。

### 磁场读取调度与双腕对照

`MagWriter.poll(imu)` 在每次调用中至多读一页，返回未读记录数、实时调用次数、最大调用间隔和页前最大积压。双腕脚本在首个有效页后为每爪单独运行一个读取线程，按 100 ms 目标周期调度，发现积压立即追读至本次快照上界。另一爪仍在开流时也会读取。每爪先停止并等待自己的线程退出，再对该爪封口。不要在传感器回调中阻塞取页。封口时调用 `drain(imu, sealed=True)` 读取全部尾页。生产计数及异常累计值不得回退，封口后分页期间计数必须固定。实时调度间隔与 MCU 观测间隔分别统计。

磁场启动失败时，SDK 使用 MCU 的 `failed_us - start_us` 报告耗时。尚未建立清理基准时报告 `clear`，已有基准时报告 `first observation`。原因码、DOR 事件和解除次数以原始快照为准。原因 7 可以表示 50 ms 到期或用尽隔离次数，不能直接推断丢样数量。运行期发生 DOR 即使自行恢复仍拒收严格磁场记录。

在 `strict_imu`、`require_mag_history` 均为 true 的配置中，可选填 `"mag_path": "shadow"`（A）或 `"mag_path": "fifo"`（B）。新版 A 组 D1–D11 都采用路径 1。平时读 ST1，就绪后读完整窗口并等待清除。D4–D11 在没有新六轴样本的周期也处理磁场请求，磁场行数与六轴行数无需相等。旧 A 组 D4–D11 连续读（路径 2）仍可复读。SDK 按启动、事务、封口中的实际路径和代次核验，路径 1 的状态窗口不得把旧 ST2 标记为有效，路径 2 必须有完整窗口证据。同一段内不得切换路径。B 要求专用实验固件。两组保持双 TIM1 和 V3。切换到 B 组还会改变部分档位的读取调度，无法单独归因于 FIFO。先比较同一滤波档的启动记录，再比较各分频、长尾延迟、六轴连续性及从爪控制周期。固件提交号相同也需核验实际路径。

- 可在上述配置中显式加入 `"require_mag_startup": true`。此时在启动相机前分别查询两爪 `imu.mag_startup(generation)`（可选的 `0x1A` 操作 9），核对路径、会话和代次，等到首条有效观测且读到可发布的磁场历史。未开启此选项的 V3 采集及旧数据复读不依赖操作 9。显式请求时若固件不支持，拒收并保留错误，不静默降级。
- `state` 取 1 清理、2 等新观测、3 已接纳、4 本代启动失败。MCU 从预读结束起要求在 50 ms 内接纳，期间最多退回清理三次。SDK 的状态轮询和等待首条历史分别设 500 ms、250 ms 主机等待预算，单条命令有独立超时。六轴 READY 不能替代磁场就绪。
- `initial_mag_startup`、`mag_startup` 分别是开启与封口快照，失败时尽量保存 `failure_mag_startup`。核对 `ready_us` 与操作 8 的 `first_sample_us`，检查启动证据未被改写。启动期 `dor_polls` 为命中次数，`dor_events` 为连续异常段数，须全部恢复。运行期 `live_events` 非零即使随后恢复也不能通过磁场验收。通过后在 quality.json 与 metadata.json 中保留诊断。
- 新版 A 组可在要求启动证据时加上 `"require_mag_io": true`。此时通过 `imu.mag_io(generation)` 查询 0x1A 操作 11，记录 `initial_mag_io`、`mag_io` 或尽力保留 `failure_mag_io`。默认关闭，原有 V3 客户端和历史档案不要求此操作。启用后，老版本不支持时明确失败。
- 首错的 `step` 为 1 模式、2 受控重配、3 预读、4 首样或 5 运行。详因 `detail` 为 1 身份、2 完成确认、3 总线、4 模式冲突、5 重配未生效、6 DOR、7 HOFL、8 重复疑点、9 空档、10 清除未确认、11 请求超时、12 启动超时、13 重试耗尽。0 表示没有锁存错误。valid 的低五位从低到高分别标记 DI、交叉模式、ST1、ST2 和模式验证。用 event_us 与 begin_us 之差定位预读前失败，旧版操作 9 的 0 µs 无法证明总线错误。
- 运行期间只读 SLV0 影子。封口时核对启动证据未变，accepted 与观测、发布和原始磁场 CSV 行数一致。full_reads、empty_reads 包含预热。未上报的物理转换不能单靠这些软件计数证明。磁场时标仍为 MCU 观测时间。
- 静置诊断命令为 `python scripts/imu_trace/diagnose.py devices.json 结果目录`。使用同版 SDK 和上述 A 组严格配置，仅依次打开主爪、从爪串口，分别跑 D4、D5、D3、D4，每段 6 秒。任一设备失败时保留原始记录和可读故障页，继续检查另一台。整个命令只要有一台失败就返回非零。Ctrl+C 停止后续测试。该诊断不替代双路相机联测、完整短测和长测。
- 单独测六轴可显式指定 `"six_axis_only": true`，需 strict_imu 开启且 require_mag_history 关闭。仍核对六轴、配置、身份和所选路径，仅跳过对磁场更新的要求。该结果不能作为磁场验收证据。
- 新接口 `imu.mag_trace(generation)` 对应 `0x1A` 操作 8。未指定 mag_path 的脚本不发送该查询，可复读旧记录。显式要求该证据时，老固件不支持、路径不符、换代或封口不一致都会拒收。
- `initial_mag_trace` 和 `mag_trace` 保存启动与封口快照。启动状态并集可能包含已隔离的 DOR。运行期 DOR、HOFL、总线错误、读取歧义和启动隔离失败仍会使磁场验收失败。比较 `window_us - previous_us` 和 `window_us - request_us` 时需确认对应时刻非零。前者为观测窗口，后者为请求耗时。
- 首次故障码依次为 1 DOR、2 HOFL、3 辅助总线、4 疑似重复、5 积压或跨窗、6 超时或未确认、7 启动隔离失败。首次窗口故障单独保留。磁场时间仍为 MCU 观测或 FIFO 槽时刻，无法从连续索引推断不可见的芯片内部转换。

### Leader full-rate bench diagnostic

For the IMU-only 1125 Hz V3 test, call `start_fast_poll_imu_v3(profile)` on the leader.
This requests 500 host exchanges per second with no encoder. The sensor divisor is 1.
Normal starts retain 200 exchanges per second. Always call `finish_native_imu()` and
discard a failed interval. A shorter reply can reduce missed slots on EXTI hardware,
but the poll rate cannot guarantee edge capture. A fault response now includes
the matching native trace when available. DRDY events count raw valid FIFO records plus warmup,
while valid records count published samples; since firmware 1.3.5 (`eb15173`) every raw record
is published once, so the two agree up to the warmup count. Check missed slots and that DRDY
events are not below valid records plus warmup.

### 主爪只读轮询的单次重试

主爪半双工 0x5E 只读轮询分别限制等总线与发出后等应答的时间，避免争用消耗首批响应的等待时间。原生 IMU 轮询的应答等待下限为 15 ms，普通轮询仍为 5 ms。这一调整不改变轮询频率。
生产工具为避免重复提交标定，连接时设置 max_retries=0。可显式传入
retry_leader_exchange=True，只在主爪半双工 0x5E SameSeq 请求超时时
允许重发一次同序号请求，重发期间保留总线使用权。默认关闭，已有非零重试次数
保持不变。其他命令包括标定、Flash 和 OTA 沿用原策略。仅适用于支持缓存
上一条响应的配套固件。设备计数、时间与连续性校验继续执行，未恢复的区间拒收。
C++ 调用方需使用配套头文件重新编译。

### 从爪 0x5D V2 只读遥测

从爪在发送应答后提交该批 IMU 数据。若主机错过应答，直接申请下一批会留下缺口。
半双工 SameSeq 纯遥测请求分别限制等总线和等应答的时间。以 500 Hz 轮询为例，
等总线最多 15 ms，写出后另有 15 ms 等应答。没有取得总线时未发请求，不会消耗该批样本。

配套固件支持上一帧应答缓存时，可在 FollowerGripper 构造时传入
`max_retries=0, retry_follower_telemetry=True`。C++ 在 Config 中设置同名字段。
该选项默认关闭。开启后只给无运动目标的 V2 遥测读取增加一次同序号、同内容重试。
重试期间保持总线独占。已有非零重试次数、带目标交换、能力探测、使能与标定命令的重试策略不变。
重试仍失败时继续报告超时，采集结束需检查 `finish_native_imu()`。C++ 使用配套头文件重新编译。
