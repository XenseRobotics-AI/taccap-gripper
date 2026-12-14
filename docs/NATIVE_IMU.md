# 主爪和从爪的原生六轴 FIFO 采集

本开发分支基于 SDK 0.5.2。需要配套固件支持 0x1A v1、V2 采样时标和轮询交换。请用分支源码重新构建 C++ 调用程序或 Python 扩展。原发行版和随包固件不包含本扩展。按协议探测能力，缺少支持会报错，不自动升级或退回定频。

## 频率选择

`start_streaming` 和 `start_exchange` 仍请求固定的输出频率。在高频模式下，固件可以从更密的 FIFO 记录中选样。要按硬件实际产出逐条交付，显式使用 `start_native_imu(divisor=5)`。加速度和角速度共用一条六轴记录，保留重力分量。固件调整硬件分频及低通滤波，稳定后每条有效记录均进入发布流程。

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
    sub = g.imu.on_data(samples.append)
    try:
        started = g.start_native_imu(divisor=5)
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
        and done.measured_hz >= 100
    ):
        raise RuntimeError("Incomplete or slow IMU interval")
    return samples, done
```

C++ 两种夹爪类使用同名方法，用 `g.imu().on_data(...)` 订阅，`done.measured_hz()` 取实际速率。串行调用启停和查询，避免从接收回调调用阻塞接口。更换模式前先结束当前采集。`stop_streaming()` 用于放弃本段。

## 完整性与数据落盘

1. 先注册回调，再开流。开始方法等到固件就绪并收到首样才返回，预热期间的排除数见 `warmup`。双爪均就绪后再开始视频，末帧已获两路 IMU 覆盖后再结束采集。
2. 长测时回调只入队，写盘线程负责落盘并报告任何积压、写失败及丢弃。运行中用 `native_imu_status()` 查快照，`fifo_overflows` 是 `read_errors` 中的芯片溢出次数。`queue_drops` 统计固件 IMU 队列丢弃，主爪混合交换队列丢弃另见交换统计。就绪后出现采集异常会置 `fault`。
3. `finish_native_imu()` 按本次开流代次封口，继续接收已接纳批次，核对设备会话、序号回绕、时间递增、首尾、计数及队列丢弃，再停止交换和数据流。超时或不一致会抛异常，整段拒收。`timeout_ms` 是排空等待预算，串口命令重试和停流另计。
4. SDK 校验截至接收分发。应用需排空写盘队列，复核 CSV 数据行数、首尾和逐条序号。`on_data` 回调异常不会传回调用线程。记录原始 `seq`、`mcu_timestamp_us`、`boot_session_id` 作为独立核查依据。使用采样时标映射到视频和世界锚点共用的 UTC 纳秒，保留 `accel_mps2` 和 `gyro_radps`，不按视频帧率重采样。
5. 发布前用目标硬件实测分频 1、5、10、11，双爪与双摄并发至少 90 分钟，记录频率、间隔分布、完整计数、漂移和视频覆盖。注入断链、过载和复位，确认失效段被拒收。虚拟串口和寄存器模型仅覆盖软件行为。
