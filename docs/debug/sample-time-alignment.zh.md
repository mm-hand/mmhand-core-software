# MMHand 采样时间对齐

上位机与 P4 使用协议 **v12**，S3 也需更新。用 P4 启动后的单调微秒 `sample_p4_us` 比较同一只手的角度、舵机和触觉。与同一台电脑上的其他数据流对齐时用 `sample_host_monotonic_us`。需要日历时间时用 `sample_host_unix_us`。各端只换算时间，不调整系统时钟。

## 双 USB 只读检查

桌面端打开 **Settings → Diagnostics → Sample clocks**，查看 CAN、USB 对时状态及 RTT，核对各路最新采样时间和触觉来源。无新数据时先查设备在线状态、有效位图和对应时钟。也可退出桌面端并关闭串口监视器及 OpenOCD，在仓库根目录运行下面两条命令。COM45 和 COM21 分别是 P4 和 S3 的示例端口，按枚举结果替换。

```powershell
.\.venv\Scripts\python.exe -B -m serial.tools.list_ports -v
.\.venv\Scripts\python.exe -B tools/debug/sample_time_probe.py --port COM45 --s3-port COM21 --seconds 12 --record .debug/timing
```

脚本只向 P4 发校时请求，不握手、不发控制心跳或运动指令。省略 `--s3-port` 可单看 P4，省略 `--record` 只打印 JSON。录制目录见 `recording`。

1. 对比 `requests` 和 `replies`，查看 `usb_rtt_us`、`raw_can_best_rtt_us` 以及 `streams` 各路帧数、带时间的帧数和 `checks`。初次建立映射前允许缺列。
2. 对照 `status` 和 `abs_requested_fresh_timeout_hex` 检查舵机在线数及请求、完整应答、超时掩码。即使总线无有效回包，也可能有轮次时间。
3. 在 `tactile` 中先确认 `common_scans` 大于零，再核对 `different_payloads` 和 `absolute_p4_delta_us`。没有共同批次时无法验证双路一致性。另查全量重组的 `crc_errors`、`dropped` 和 `mismatched`。

## 原始采样边界

| 数据 | 软件记录的时刻 | 使用限制 |
|---|---|---|
| 21 路磁编 raw 和映射角 | S3 发起对应 AS5047P 命令批次的起点。读回的是前一批命令的回复，保留前一批的时刻 | 五组共用起点。S3 约 2 ms 扫描，CAN 约 4 ms 取最新批次。USB 和控制循环可跳过或重复使用同一批次 |
| 触觉 | S3 每轮扫描 15 个模块前记录一次，摘要与全量共享 | 名义周期 33 ms，各模块依次读取，不能据此推断各测点同时采样 |
| 舵机 | P4 记录启动反馈轮次、各 UART 完成或超时的轮询时刻、轮次结束 | 同轮询可共用时刻。无法据此确定舵机内部采样或 UART 最后一字节到达时刻 |

这些时间用于记录和分析。P4 继续用本地接收时间判断传感器新鲜度和安全超时。包尾 `p4_time_ms` 是原有接收、映射、发布或控制周期毫秒时间，按包类型解释，跨回绕取 32 位模差。`host_time` 是上位机收到数据的时间，同一次读取的多帧可相同。两者都不能替代缺失的采样时间。

## 两段对时

**S3 → P4**　磁编 CAN `0x105` 末 6 字节带大端 S3 微秒，`0x106` 用原 CRC16 校验 42 字节角度，另用扩展 CRC16 校验角度、时间和序号。缺失或损坏的时间扩展不影响原校验通过的角度。CAN 帧表见[系统概览](current-system-overview.zh.md)。

收到带时间的新鲜磁编数据后，P4 约每 251 ms 发送 `0x107`，S3 用 `0x108` 回显序号和应答时刻。用 P4 收发中点减 S3 应答时刻得到偏移。丢弃错序、异常时间和 RTT 超过 6 ms 的应答，取最近四次中 1.5 s 内 RTT 最低者。S3 磁编时间倒退或断链后重新估计。P4 拒绝换算到未来或落后当前超过 50 ms 的样本，保留原始时间。

`0x109` 让 S3 直连复用该估计。四个大端 16 位字段依次为请求序号、本次 S3 响应换算到 P4 后与请求发送时刻之差（有符号 µs）、最佳 RTT（µs）和估计年龄（ms）。S3 只接受 20 ms 内匹配的更新，沿用原估计有效期。检测到 P4 时钟回退或跳变后清除旧映射。

**P4 → 上位机**　桌面端约每 0.5 s 发送 `0xE3` 和大端 uint32 序号，不续期控制租约。`0x22` 回包为 `>IQQ`，含序号和 P4 收发时刻 p2、p3，无毫秒尾戳。以上位机单调微秒 h1、h4 表示发送和接收，则

```text
USB RTT = (h4 - h1) - (p3 - p2)
上位机单调微秒 = P4 采样微秒 + (h1 + h4 - p2 - p3) / 2
```

按接收时的 Unix 与单调时钟差换算日历时间。拒绝序号不符、处理时长异常或总耗时超过 50 ms 的探测，取最近八次中 3 s 内 RTT 最低者。重连、P4 时间回退或时钟偏差突变超过 100 ms 时重建映射。两段 RTT 反映链路质量，单向排队不对称会引入误差。微秒是记录单位，不能据此承诺微秒级精度。缺失的采样时刻在线上记 0，CSV 留空。

## USB 时间字段

`FE LEN TYPE PAYLOAD FF` 的完整长度为 `LEN + 2`。下表给出完整帧字节数。时间字段紧跟业务数据，P4 表中各包随后还有大端 uint32 毫秒尾戳，S3 直连无此尾戳。

| 端口和类型 | 业务数据 | 附加时间格式 | 完整字节 |
|---|---|---|---|
| P4 0x0B / 0x01 | 原始磁编 / 映射角，各 42 字节 | `>QQI` | 70 |
| P4 0x03 / 0x05 | 27 路原生 ABS / 遥测，各路 4 / 8 字节 | `>IQQ4HBBB` | 147 / 255 |
| S3 / P4 0x0A | 摘要序号、45 字节力、2 字节有效位图 | `>QQI` | 72 / 76 |
| S3 0x0E / P4 0x0F | T2 全量分片 | `>QQI` | S3 252 或 249，P4 256 或 253 |

`>QQI` 依次为 S3 原始微秒、换算后的 P4 微秒和所用 CAN RTT 微秒。未对齐时后两项为 0。

**舵机**　`>IQQ4HBBB` 共 31 字节，依次为 uint32 轮次、uint64 轮次开始和结束微秒、BUS0–3 各一个 uint16 时间差、请求/新鲜/超时三个字节位图。`sample_p4_us` 取轮次结束时间。各总线完成时刻等于结束时间减该总线时间差，0xFFFF 表示缺失或超出范围，超出本轮的结果也应丢弃。位 n 对应 BUS n。按当前路由取对应总线，检查已请求、回复完整、未超时和电机在线。两种包按轮次关联，避免按行号配对。

**触觉**　S3 在 CAN 摘要前发送 `0x249`，用同一序号和覆盖摘要、位图、序号、时间的 CRC16 低字节绑定采样时刻。P4 在 80 ms 内重组摘要。有效位 `finger × 3 + slot` 中，手指从小指到拇指编号 0–4，三个槽位各有 52、25、25 个测点。位图表示对应摘要读取成功，零力仍可能有效，位图不能独立证明全量测点有效。

全量共 510 个三轴测点，1530 字节拆为 6×219 + 216。每片 9 字节头含 `T2`、全量序号、摘要序号、片号、片数、片长及小端整批 CRC16。重组要求序号和时间三元组一致，检查总长和 CRC，超时 0.5 s 丢弃。全量 CAN 默认关闭，通常从 S3 USB 读取。两路最近 250 ms 内须有同序号、同 S3 时间、同摘要和位图的批次，且 P4 估计差不超过 10 ms，直连数据才能复用当前 P4 的上位机映射。

**控制 trace**　`0xEE` 首字节 bit1 订阅，次字节指定分频。按同一控制序号关联 `0x18` 基础帧、详情帧和 `0x1D` 分量帧。基础帧的 `>QQIQ` 依次记录编码器 S3、编码器 P4、CAN RTT 和舵机反馈轮次结束微秒，尾戳仍为控制周期毫秒。

## 录制与核对

| CSV | 如何关联 |
|---|---|
| `02_joint_feedback.csv` | 订阅控制 trace 后按 `control_trace_sequence` 查 `encoder_s3_us`、`encoder_p4_us`、`servo_p4_us` 及各自的上位机 Unix 微秒 |
| `03_motor_feedback.csv` | `packet_type` 为 3 或 5，按 `servo_cycle` 关联。查 `cycle_start_p4_us`、`bus0_p4_us` 到 `bus3_p4_us` 及 `bus_requested_mask`、`bus_fresh_mask`、`bus_timeout_mask` |
| `04_tactile_summary.csv` | 用 `source` 区分 p4 和 s3，按 `sample_s3_us`、`tactile_summary_seq` 对照 `summary_valid_mask` |
| `05_tactile_full.csv` | 桌面端需勾选全量录制。通过重组校验后每测点一行，同一来源每批 510 行共享采样时间 |
| `08_raw_frames.csv` | 按 `source`、`packet_type`、`payload_hex` 复查原包和适用的采样字段 |
| `09_angle_samples.csv` | 在桌面端 **Save Data Scope** 勾选 **09_angle_samples**，只读脚本录制时自动启用。用 `packet_type` 区分原始值 11 和映射角 1，用 `valid_mask` 筛选通道 |

只读脚本记录 03、04、05、08、09，不订阅 02。分析时保留 `can_rtt_us` 和 `usb_rtt_us`，按同一设备启动会话分段，先检查时间和业务有效性，再按采样时刻配对。

## 断点核对

按 [JTAG 指南](esp32-jtag-debugging.md)使用 `tools/debug/gdb_batch.py`。S3 查看 `TactileTask.cpp` 中 `alignTactile` 后的 `data.sampleUs`、`sampleP4Us` 和 `rttUs`。P4 查看 `S3CanRxService.cpp` 入队前的 `rxBuffer.sampleTime` 和 `ServoBusService.cpp` 发布的 `runtime.completedFeedback`。

重新构建后重刷同目录 BIN 并使用配套 ELF。OpenOCD 独占 USB，期间关闭串口工具和采集脚本。S3 使用硬件断点，最多两个。手动调试在 detach 或复位前先 `delete` 全部断点。暂停会改变时序，恢复后待校时重新稳定再测 RTT。
