# UMI IMU 用户功能对照与缺口

对照日期为 2026-12-17。本表按功能和量纲对齐。相同的十六进制数在两种协议中没有对应关系。

- H 表按[维特 CAN 协议](https://drive.google.com/file/d/1EGCtnW-aSQodRYznDRYMNFOHmXUjHKps/view)与 HWT905-CAN 寄存器索引逐地址交叉核对，访问列是参考端定义。
- O 表按 [Orbbec EGO 类型](https://github.com/orbbec/OrbbecSDK_v2-EGO/blob/main/include/libobsensor/h/ObTypes.h)及[流配置](https://github.com/orbbec/OrbbecSDK_v2-EGO/blob/main/include/libobsensor/hpp/StreamProfile.hpp)核对。枚举是候选集合。各档是否可用须从对应实机枚举或录制元数据读取。
- 参考端状态统一为**仅文档声明**。本轮 UMI 新接口为**已实现待验证**，证据为离线测试。表中“部分”只覆盖写出的子功能，“待实现”和“硬件受限”禁止宣布达标。“已实测”保留给绑定构建、校准、工况及原始记录的实机报告。本候选无此证据。旧构建的长测不能替代本轮。

## UMI 合同索引

各行按索引继承下表的入口、默认值、权限、错误及测试。主从通用。主爪 0x5E V1 每包至多 8 条，从爪 0x5D V2 至多 6 条。原生六轴帧均为 58 B。两路不可用身份互换标定。持久写须停流独占，从爪电机已禁用，显式确认。不提供任意地址寄存器读写或 Flash 写入口。

| 索引 | 命令、访问、存储、单位与默认 | C++ / Python 路径 | 离线证据 |
|---|---|---|---|
| I | 0x02、04、6B、1A 只读，板上身份和固件，UID 96 bit，无默认身份 | IMU::get_calibration、native_trace、capabilities / Calibration.read、imu.native_trace、imu.capabilities | 旧版协商、test_imu_evidence |
| P | 0x60/61、1A 会话配置读写 RAM，另经 6B 的模型位 1 持久化。默认 ImuProfile 为 ±8 g、±2000 °/s、双自动滤波 | 两端 start_configured_imu_v3、read_config、ImuProfile.validate | test_imu_high_rate、test_imu_evidence |
| R | 0x19、1A 只读，内存队列有封口。原生接口默认 D1。计数 int16，温度 °C，加速度含重力 m/s²，角速度 rad/s | 两端 read_once_v3、on_data_v3、native_imu_status | test_imu_high_rate、test_imu_recording |
| C | 0x6B 读写，候选留 RAM，验证提交后才进入双槽。无可信记录时不得假定已校正 | IMU::calibration_transaction / Calibration.prepare、stage、verify、commit_verified、abort | check_imu_persistence、test_imu_persistence |
| G | 0x6B 动作 9、独占组 8，任意静止姿态标陀。持久化权限同 C | ImuAction::StaticGyro / Calibration.static_gyro | 双角色模拟复位、过期、丢应答、保留加计和磁场 |
| B | 0x6C 快照或 V3 主机复算，只读，残差、温度模型默认缺失。主机运行偏置仅会话内存 | IMU::read_paired、ImuEvidence / imu.read_paired、Interval、GyroCompensator | test_imu_evidence、test_imu_compensation、test_imu_tracking |
| M | 0x6A 游标历史只读 RAM，约 100 Hz 标称，µT 与 int16。硬软铁经 C 另存。无有效场时禁用航向更新 | 两端 read_mag_batch / 另有 Calibration.stage_mag、MagPump | test_imu_magnetic、test_imu_recording |
| F | 主机计算，输入 R 和可选 M，默认无可靠绝对北向。状态留 RAM | ImuAttitude 的 wxyz / Attitude.quaternion_wxyz、mode | test_imu_fusion、test_imu_heading |
| T | 0x16、1A、V3，MCU µs 只读，UTC ns 由主机映射；0x6B 01 0B 只读模型名义 IMU→optical 外参，实测外参和锚点默认缺失 | ImuSampleV3、native_trace、IMU::read_mount / imu_recording.export_wrist | test_imu_time、test_imu_recording、test_imu_mount |
| — | 无对应控制，默认、存储及原生错误码均不适用 | 无 | 列入硬件或接口缺口 |

错误使用十六进制。I/P/R/C/G/B/M/T 通用 01 未知命令、02 参数、03 长度、04 CRC、05 超时、20 传感器离线、30 忙。C/G 另查 40 序号、50 升级中、60 未标定及事务回读。能力查询仅将 01/02 解释为缺失。B 的 0–6 原因与协议错误分开。F、T 及主机校验失败查异常和降级状态。无对应控制时不要发探测写。

## H 表 · 67 个地址

| 地址 | 参考符号 | 访问 | 参考含义、范围或默认 | UMI 索引 | 覆盖与差别 |
|---|---|---|---|---|---|
| 0x00 | SAVE | R/W | 保存与恢复 | C | 已实现待验证，区分临时验证、提交和基线恢复 |
| 0x01 | CALSW | R/W | 标定选择 | C/G/M | 部分，区分独立标陀、加陀与磁场。姿态置零另做 |
| 0x02 | RSW | R/W | 输出掩码，默认 0x001E | P/R/M | 部分，按流订阅。尚无任意字段掩码 |
| 0x03 | RRATE | R/W | 单次或 0.2 至 200 Hz 离散，默认 10 Hz | P/R | 部分，单次和原生 D1–11，不能将定频回调标为原生 |
| 0x04 | BAUD | R/W | CAN 位率，默认 500 kbit/s | — | 硬件受限，UMI 使用串行命令 |
| 0x05 | AXOFFSET | R/W | 加计零偏寄存器 | C/B | 已实现待验证，分开给出芯片偏移字及设备系 SI 残差 |
| 0x06 | AYOFFSET | R/W | 加计零偏寄存器 | C/B | 已实现待验证，分开给出芯片偏移字及设备系 SI 残差 |
| 0x07 | AZOFFSET | R/W | 加计零偏寄存器 | C/B | 已实现待验证，分开给出芯片偏移字及设备系 SI 残差 |
| 0x08 | GXOFFSET | R/W | 角速度零偏寄存器 | G/B | 已实现待验证，标定字与会话残差分离 |
| 0x09 | GYOFFSET | R/W | 角速度零偏寄存器 | G/B | 已实现待验证，标定字与会话残差分离 |
| 0x0A | GZOFFSET | R/W | 角速度零偏寄存器 | G/B | 已实现待验证，标定字与会话残差分离 |
| 0x0B | HXOFFSET | R/W | 磁偏移寄存器 | M/C | 已实现待验证，硬铁参数按 µT |
| 0x0C | HYOFFSET | R/W | 磁偏移寄存器 | M/C | 已实现待验证，硬铁参数按 µT |
| 0x0D | HZOFFSET | R/W | 磁偏移寄存器 | M/C | 已实现待验证，硬铁参数按 µT |
| 0x1A | IICADDR | R/W | 总线地址 | — | 硬件受限，不开放内部 I²C 地址写入 |
| 0x1C | MAGRANGX | R/W | 磁校准范围 | M/C | 部分，3×3 软铁模型与硬铁向量。无同义范围寄存器 |
| 0x1D | MAGRANGY | R/W | 磁校准范围 | M/C | 部分，3×3 软铁模型与硬铁向量。无同义范围寄存器 |
| 0x1E | MAGRANGZ | R/W | 磁校准范围 | M/C | 部分，3×3 软铁模型与硬铁向量。无同义范围寄存器 |
| 0x1F | BANDWIDTH | R/W | 5/10/20/42/98/188/256 Hz，默认 20 | P | 部分，见低通硬件清单 |
| 0x20 | GYRORANGE | R/W | 该协议版本为固定 ±2000 °/s | P | 已实现待验证，UMI 四档 |
| 0x21 | ACCRANGE | R/W | 该协议版本为固定 ±16 g | P | 已实现待验证，UMI 四档 |
| 0x23 | ORIENT | R/W | 水平或竖装，默认水平 | F | 部分，固定右手设备轴。独立安装方向配置待实现 |
| 0x24 | AXIS6 | R/W | 6/9 轴，默认 9 轴 | F | 部分，主机融合与磁异常退回，MCU 独立姿态未提供 |
| 0x25 | FILTK | R/W | 滤波系数 1–10000，默认 30 | F | 部分，重力权重有独立语义，禁止套用系数 |
| 0x27 | READADDR | R/W | 指定待读地址 | I/P | 部分，仅支持类型化读回 |
| 0x2A | ACCFILT | R/W | 加计系数 1–10000，默认 500 | P/F | 部分，低通与融合增益各自定义 |
| 0x2E | VERSION | R | 版本字 | I | 已实现待验证，记录语义版本和构建标识 |
| 0x30 | YYMM | R/W | 日历与毫秒 | T | 部分，只读 MCU 单调时钟，无设备日历写入 |
| 0x31 | DDHH | R/W | 日历与毫秒 | T | 部分，只读 MCU 单调时钟，无设备日历写入 |
| 0x32 | MMSS | R/W | 日历与毫秒 | T | 部分，只读 MCU 单调时钟，无设备日历写入 |
| 0x33 | MS | R/W | 日历与毫秒 | T | 部分，只读 MCU 单调时钟，无设备日历写入 |
| 0x34 | AX | R | 加速度，g | R/B | 已实现待验证，乘 9.80665 转 SI |
| 0x35 | AY | R | 加速度，g | R/B | 已实现待验证，乘 9.80665 转 SI |
| 0x36 | AZ | R | 加速度，g | R/B | 已实现待验证，乘 9.80665 转 SI |
| 0x37 | GX | R | 角速度，°/s | R/B | 已实现待验证，乘 π/180 转 SI |
| 0x38 | GY | R | 角速度，°/s | R/B | 已实现待验证，乘 π/180 转 SI |
| 0x39 | GZ | R | 角速度，°/s | R/B | 已实现待验证，乘 π/180 转 SI |
| 0x3A | HX | R | 磁场计数 | M | 已实现待验证，独立速率及 MCU 观测时间 |
| 0x3B | HY | R | 磁场计数 | M | 已实现待验证，独立速率及 MCU 观测时间 |
| 0x3C | HZ | R | 磁场计数 | M | 已实现待验证，独立速率及 MCU 观测时间 |
| 0x3D | Roll | R | 欧拉角，° | F | 部分，优先 WXYZ，角序、置零及两语言统一接口待实现 |
| 0x3E | Pitch | R | 欧拉角，° | F | 部分，优先 WXYZ，角序、置零及两语言统一接口待实现 |
| 0x3F | Yaw | R | 欧拉角，° | F | 部分，优先 WXYZ，角序、置零及两语言统一接口待实现 |
| 0x40 | TEMP | R | 板载温度，°C | R/B | 已实现待验证，温度有效期与补偿范围分开 |
| 0x45 | PressureL | R | 气压与高度，低高字 | — | 硬件受限，夹爪 IMU 没有气压计 |
| 0x46 | PressureH | R | 气压与高度，低高字 | — | 硬件受限，夹爪 IMU 没有气压计 |
| 0x47 | HeightL | R | 气压与高度，低高字 | — | 硬件受限，夹爪 IMU 没有气压计 |
| 0x48 | HeightH | R | 气压与高度，低高字 | — | 硬件受限，夹爪 IMU 没有气压计 |
| 0x51 | q0 | R | 姿态四元数分量 | F | 已实现待验证，主机单位四元数 WXYZ |
| 0x52 | q1 | R | 姿态四元数分量 | F | 已实现待验证，主机单位四元数 WXYZ |
| 0x53 | q2 | R | 姿态四元数分量 | F | 已实现待验证，主机单位四元数 WXYZ |
| 0x54 | q3 | R | 姿态四元数分量 | F | 已实现待验证，主机单位四元数 WXYZ |
| 0x61 | GYROCALITHR | R/W | 静止阈值，0.001 °/s 每码 | B | 部分，显式静止确认，独立可写阈值待实现 |
| 0x63 | GYROCALTIME | R/W | 自动标陀时长 | B/G | 部分，主机初始化需确认静止 15 s，不能替代持久标定 |
| 0x68 | TRIGTIME | R/W | 触发时间 | T | 待实现，外部曝光触发未接入 |
| 0x69 | KEY | R/W | 写入解锁 | C | 部分，身份、会话、修订号及确认防误写，无密钥鉴权 |
| 0x6A | WERROR | R | 角速度变化诊断 | B | 部分，创新与不确定度诊断，定义不同 |
| 0x6E | WZTIME | R/W | 连续静止时长，默认 500 ms | B | 部分，时间窗实现不同，未开放该寄存器 |
| 0x6F | WZSTATIC | R/W | 积分门槛，默认 0.3 °/s | B | 部分，不用死区强行清零慢转 |
| 0x79 | XREFROLL | R | 参考倾角 | F | 待实现，尚无同义独立参考角寄存器 |
| 0x7A | YREFPITCH | R | 参考倾角 | F | 待实现，尚无同义独立参考角寄存器 |
| 0x7F | NUMBERID1 | R | 设备标识分段 | I | 已实现待验证，使用 UID 和角色，保留完整身份 |
| 0x80 | NUMBERID2 | R | 设备标识分段 | I | 已实现待验证，使用 UID 和角色，保留完整身份 |
| 0x81 | NUMBERID3 | R | 设备标识分段 | I | 已实现待验证，使用 UID 和角色，保留完整身份 |
| 0x82 | NUMBERID4 | R | 设备标识分段 | I | 已实现待验证，使用 UID 和角色，保留完整身份 |
| 0x83 | NUMBERID5 | R | 设备标识分段 | I | 已实现待验证，使用 UID 和角色，保留完整身份 |
| 0x84 | NUMBERID6 | R | 设备标识分段 | I | 已实现待验证，使用 UID 和角色，保留完整身份 |

## O 表 · EGO 类型及流接口

参考流配置按实际 profile 只读，头文件中的未知枚举和未提供参数均按未知处理。下列单位及默认行为取自 UMI。外部输入先核对坐标系、量纲和公式。

| EGO 入口或字段 | UMI 索引与输出 | 差距和验证 |
|---|---|---|
| AccelStreamProfile.getFullScaleRange | P，±2/4/8/16 g | 已实现待验证。枚举另列 3/6/12/24 g |
| GyroStreamProfile.getFullScaleRange | P，±250/500/1000/2000 °/s | 已实现待验证。另列 16/31/62/125/400/800 °/s |
| MagStreamProfile.getFullScaleRange | M，固定 AK09916 | 硬件受限，不提供 4/8/12/16 G 可切换量程 |
| 加计与陀螺 getSampleRate | P/R，同记录同分频 | 部分，原生率须实测。EGO 公共枚举不能作为 EGO 真机速率 |
| 磁场 getSampleRate | M，100 Hz 标称 | 部分，独立历史，时间取自 MCU 观测 |
| MagEncoderStreamProfile.getSampleRate 及 OBMagEncoderFrameData | — | 硬件受限，位置编码器和地磁测量不能互换 |
| OBAccelValue.x/y/z | R/B，含重力，单位 m/s² | 已实现待验证，保留原始三轴 i16 |
| OBGyroValue.x/y/z | R/B，rad/s | 已实现待验证，保留原始三轴 i16 |
| OBMagValue.x/y/z | M，µT | 已实现待验证，磁干扰时保留原始拒绝原因 |
| 加计与陀螺 getIntrinsic | C/B，get_calibration、calibration_report | 部分，硬件 trim、持久记录、主机报告分层，未提供二进制同构结构体 |
| 两种内参 noiseDensity | B，noise 中分传感器的 SI/√Hz | 部分，未测即空。外部注释指向运行零偏不稳定性，未经定义核实不直接转换 |
| 两种内参 randomWalk | B，SI/s/√Hz | 部分，注明偏置过程定义和数据来源，须按设备和档位实测 |
| 两种内参 referenceTemp | C，°C，温区中点 | 已实现待验证，温跨至少 8 °C 才允许温补模型 |
| 两种内参 bias[3] | C/B，设备系三轴 SI | 已实现待验证，M(x−b) 和 Mx−b 见转换示例 |
| 加计 gravity[3] | R/F，原始含重力，主机估计 | 部分，未独立标定的重力方向留空 |
| 两种内参 scaleMisalignment[9] | C/B，行优先 3×3 | 已实现待验证，需六面及已知角度验证非正交项 |
| 两种内参 tempSlope[9] | C/B，每传感器 3 个偏置斜率，SI/°C | 部分，不能无损容纳一般 3×3 温变矩阵，禁止静默截断 |
| 流间刚体变换 | T，相机标定另传，外参缺失时不填单位阵 | 部分，待独立验证方向和安装重复性 |
| 时间域和多设备同步 | T，分别标识 MCU µs、主机单调秒、UTC ns | 部分，软件映射不证明曝光同步，缺少相机触发线路 |
| 录制与复现 | R/M/T，原始 V3、磁历史、时钟样本、主机导出 | 部分，跨设备应核对轴系、外参和时间偏移。独立 EGO 文件回放属于联合验收 |

## 硬件清单和实机验收

- 量程差异如上表。加计与陀螺各自物理量程之外的信号不能靠乘系数恢复。地磁计量程固定，16 bit 输出范围不代表线性工作范围，须检查 HOFL 及 DOR。
- UMI 加计低通 0–7 标称 −3 dB 带宽依次为 246、246、111.4、50.4、23.9、11.5、5.7、473 Hz。陀螺为 196.6、151.8、119.5、51.2、23.9、11.6、5.7、361.4 Hz。每一档按能力位和分频校验。不能把接近的带宽视为相同的群延迟。
- EGO 通用采样率枚举包括 1.5625、3.125、6.25、12.5、25、50、100、200、400、500、800 Hz 和 1、2、4、8、16、32 kHz。UMI 六轴 1125/D Hz，D 为 1–11，缺少完全相同档位时分别报告原生带宽和公共分析频带，不插值伪造输出率。
- 现场先做同档、同温、同姿态三轮，每轮稳定 15 s 后观察 60 s。按公共 100 ms 窗口报告各轴均值、标准差、跨轮极差、重力轴积分、姿态误差、异常率和延迟。保留全速原始数据。使用独立真值并记录参考不确定度，不以参考产品精度代替验收线。
- 六面、角度往返、温箱、多板、夹爪电机干扰、真实掉电、曝光偏移都需专项验证。单姿态和离线故障注入不能据以放行。
