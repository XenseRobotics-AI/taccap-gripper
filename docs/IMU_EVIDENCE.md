# 原生 IMU 配置与标定证据 v1

SDK 0.5.4+dev2 支持正式固件 1.3.5 与送测固件 1.3.5.1 至 1.3.5.3。新能力的最低条件是固件能够成功返回 v1 描述符，功能位与实际帧版本一致。仅有版本号、V3 或 0x6B 标定管理都不足以证明支持新快照。详见[功能对照](IMU_COMPARISON.md)、[标定事务](IMU_MANAGEMENT.md)和[采集与时钟](NATIVE_IMU.md)。

## 迁移与只读协商

| 设备 | 旧应用 | 新应用 |
|---|---|---|
| 旧版无描述符 | 按已有 V1/V2/V3 协商 | 0x01、0x02 拒绝描述符时返回 nullopt 或 None。沿用实际支持的接口，无数据时报告缺失 |
| 已有 0x6B v1 与 0x6C 空请求 | 继续使用状态 455 B 与快照 56 B | 可继续读取旧快照。不得拼接为同一采样时刻的配对 |
| 新描述符 v1 | 无需改变协议或增加轮询 | 先读取能力，再按需取配对快照，或复算连续 V3。超时、忙、畸形响应均报错 |

C++ 使用 `g.imu()`，Python 使用 `g.imu`。同名的 `capabilities()`、`read_mount()` 和 `read_paired()` 返回 ImuCapabilities、ImuMount 和 ImuPaired。离线可用 `IMU.decode_capabilities`、`IMU.decode_mount` 与 `IMU.decode_paired`。查询各发一次。`read_mount()` 在旧固件无此查询时返回空；只接受 schema 2（IMU→optical），拒绝 schema 1 旧 B→S 语义。仅主爪明确协商的 0x5E 只读交换可选同序号重放。任何标定提交失联，先核实原事务号、修订号和实际记录。旧设备禁止自动改走保存路径。

### 载荷定义

多字节整数和 float32 均为小端。偏移从零开始。

| 请求 | 偏移 | 回应 |
|---|---:|---|
| 0x6B，01 0A | 0–3 | u8 版本 1、角色 1 主 2 从、V3 长度 58、捕获方式 1 TIM1_DMA 或 0 其他 |
| 同上 | 4–7 | u32 features，位 0 至 7 依次为原生 V3、配置、磁历史、标定事务、独立标陀、校正快照、配对快照、实验磁 FIFO；位 8 本体轴，位 9 名义安装外参查询，位 10 芯片饱和掩码，位 11 本体外参，位 12 从爪诊断与 MIT 停机确认，位 13 扩展至 PRIVATE |
| 同上 | 8–15 | u8 加计量程位图、陀螺量程位图、分频档数 11、每包上限主 8 从 6。u16 六轴基频 1125、磁场标称频率 100，单位 Hz |
| 同上 | 16–39 | 加计和陀螺各 11 个 u8，D−1 为下标，bit n 表示可用低通码 n。末尾 2 字节零 |
| 0x6B，01 0B | 0–7 | u8 schema 2（1 为旧 B→S 语义，仅由 read_base_mount 识别）、角色 1 主 2 从、侧别 1 左 2 右、本体轴标记 1、模型版本 0/4/2、名义值标记 1 |
| 同上 | 8–19 | 3 个 float32：optical 原点在 IMU/本体坐标系下的位置，米 |
| 同上 | 20–35 | 4 个 float32：optical 相对 IMU 的四元数 xyzw，固定 Rz(−90°) = (0, 0, −0.70710678, 0.70710678) |
| 0x6B，01 0E | 0–35 | schema 1，与上方布局相同。位置为 IMU 原点在 Base 下的坐标（米），四元数 xyzw 为 (0, 0, 0, 1) |
| 0x6C，空或 01 | 0–55 | u64 MCU µs、u64 会话、6 个 SI 值与温度共 7 个 float32、u16 序号、u16 有效位、u8 补偿位、u8 饱和位、6 字节零。空请求在此结束 |
| 0x6C，仅 01 | 56–79 | i16 加速度及角速度各三轴、u32 标定修订号、u8 版本 1、原因、加计与陀螺量程码、分频、3 字节零 |

量程码 0–3 分别对应 ±2/4/8/16 g 和 ±250/500/1000/2000 °/s。有效位 0–3 对应加计、陀螺、磁场、温度，饱和位 0–5 对应 ax 到 gz。原生分频 D 为 1–11，0 表示非原生。0x6C 快照超过 100 ms 会被拒绝。原因 0 已补偿，1 无残差模型，2 标定中，3 存储不可用，4 档位不符，5 温度无效，6 温度越界。2、3 的版本零无效。原因非零时禁止将 SI 原值当作校正结果。补偿位值 2、4、8 依次表示加计、陀螺、温度。磁场须独立读取 0x6A，不能按六轴重复填充。

## 连续复算

使用 `start_configured_imu_v3` 选择与模型相符的档位。SDK 公开参数默认 ±8 g、±2000 °/s、两路滤波 -1 自动。自动值按 D1、D2–3、D4–8、D9–11 分别映射到 0、2、3、4。启动配置由保存记录的模型位 1 指定。运行档位须查看同一代次的 `read_config` 和 `native_trace`。只变更本段采集的档位不会触发保存。分别记录原生标称 1125/D、主机请求轮询率、实际交换统计及封口测得的样本率。

1. 在停流且独占的连接上，C++ 用 `get_calibration()`，Python 用 `imu_evidence.read_state(imu)` 留存原始状态。先订阅 V3，再开流并缓存首批样本。回调只入队，取诊断、复算及落盘均在其他线程。必须保留前后缓冲段。
2. 从 `native_trace(generation)`、`guard_trace`、`mag_trace` 获取同代证据。`describe_stream` 绑定角色、会话、捕获和磁场路径并输出故障计数。路径 1 为门控、2 连续、3 实验 FIFO。描述符无权代替寄存器巡检，任何配置故障均须隔离。另按磁历史游标核验 DOR、HOFL、总线错误、未读量和年龄。六轴封口本身不能证明磁场合格。
3. C++ 引入 `<taccap/components/imu_evidence.hpp>`，以 `ImuEvidence(before, trace)` 创建单消费者对象。Python 用 `Interval(before, trace, requested=profile, poll_hz=rate)`。两者的 `feed(sample, generation)` 都只接收原始 V3，应用已保存且匹配硬件 trim、档位的残差一次。未标定时保留普通 V3，不能建立校正证明。每代必须新建实例并隔离队列，代次来自开流上下文，58 B 内没有该字段。
4. 由同一个原始样本生成计数、SI、校正 SI。MCU 采样时间单位为 µs，主机单调接收秒仅供诊断。离线没有主机接收时刻时返回空。可选 `feed(..., pair=imu_snapshot)` 只接受同一会话、完整时标、序号、量程、分频、版本、掩码和原始计数均匹配的快照。按快照原始温度复算以消除 V3 的 0.01 °C 量化差异，温差上限 0.01001 °C，SI 数值一致性采用绝对 5e-5 或相对 1e-6 的计算容差。禁止把每次最新读数强配给回调。连续路径无须逐帧轮询 0x6C，主机复算只证明主机处理。
5. 停流封口、排空回调后重读状态，调用 `finish(sealed_status, after)`。接受 65535 到 0 的正常回绕，拒绝跨会话、跨代次、倒时、间隔异常、缺号、饱和、温度越界、封口计数不符或标定变化。拒绝后通过 Python `status()` 或 C++ `failure()` 保存原因、原始帧和诊断，禁止跨段积分。原始时钟到 UTC 的映射须另核验，不能当作曝光同步。

Python 可选传入 `tracking=dict(density=..., process_noise=...)`，单位沿用 GyroCompensator。连续确认静止 15 s 才能建立会话估计。未明确传入 `confirmed_stationary=True` 时禁止学习。运行时与静态复算分别从原始样本开始。tracking 和 coasting 提供运行时角速度，后者冻结学习并保留真实运动。初始化、警告或失效时该列为空，结合 status 的原因、偏置不确定度、温跨与恢复次数判断。运行期状态不回写设备，不保证无外部参考时能区分任意慢转与恒定偏置。

### 可复算文件

`export_report(path, before, trace, noise=...)` 输出 `umi.imu.evidence/1`，UTF-8 JSON 同时是 YAML 1.2 的 JSON 子集，拒绝覆盖。`verify_report` 用同一状态与 trace 复算，摘要只检错。报告与写入备份分离，恢复用 `import_calibration(state, path, trace=target_trace)` 核对设备和目标档位，仍需显式验收事务。UID 及实机记录不得随公开样例提交。

矩阵为设备右手系行优先，原始计数已含芯片 trim。使用 M(x−b−kΔT)，温度参考取有效区间中点。外部 Mx−b 输入必须明确给出约定并对偏置与温度斜率分别解线性方程，参见 `convert_affine`。缺失的噪声、重力方向和温度模型为空。可选 noise 的键为 uid、role、revision、profile、source 及 accelerometer_noise_density、accelerometer_random_walk、gyroscope_noise_density、gyroscope_random_walk。四项均为正有限数，密度按 SI/√Hz，偏置随机游走按 SI/s/√Hz。不得按产品标称值填充。

### 固定样例与验收

[合成向量](../scripts/imu_trace/evidence_v1.json) 的 cases 列出旧固件、正常回绕、未标定、档位错配、温度越界、磁干扰、重启、存储异常、饱和和慢转的预期。执行以下离线命令。前两项使用当前 SDK 的本地构建，后两项只连接固件宿主模拟程序或读取日志。

```bash
./build/cpp/tests/taccap_unit_tests --gtest_filter='ImuEvidence.*'
python -m pytest -q python/tests/test_imu_evidence.py
python scripts/check_imu_persistence.py "$host_dir"
python scripts/imu_trace/check_evidence.py "$firmware_host_log"
```

host_dir 由固件 tools/slave_imu_test/build_rpc.sh 生成。firmware_host_log 为固件 tools/slave_imu_test/run.sh 标准输出，其中两爪 C 发布器各生成 8 份向量。存储异常样例用于检查拒绝策略。真正的逐写入单元中断由固件宿主 Flash 模型注入。

`check_evidence.py` 默认按主从两份完整能力响应共同识别，逐字节检查每爪 7 条配对快照。验收指定版本时加 `--profile` 固定预期。未知组合、混用角色、快照变化均应失败。

| 选项 | 对应固件 | 主爪 / 从爪 features | 首个样本加速度计数 |
| --- | --- | --- | --- |
| `legacy` | 历史设备轴样例 | 0x007F / 0x007F | (0, 0, 4096) |
| `release` | 1.3.5.0 | 0x037F / 0x037F | (−4096, 0, 0) |
| `dev` | 1.3.5.1、1.3.5.2 | 0x0F7F / 0x1F7F | (−4096, 0, 0) |
| `private` | 1.3.5.3 | 0x0F7F / 0x3F7F | (−4096, 0, 0) |
