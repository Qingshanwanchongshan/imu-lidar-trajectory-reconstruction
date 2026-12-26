# H30 惯性数据协议与采集依据

本文记录 2026 年 10 月 26 日验证所用的 Wheeltec / Yesense H-30 USB 串口协议、单位与时间含义。
资料为 Seeed 官方项目组织分发的 Wheeltec 原手册、YESENSE 协议及原厂示例；下载文件未作为程序运行。

## 资料与版本

- [H30 中文用户手册](D:/IIRE/reference/H30/WHEELTEC%20H30%20Series%20Inertial%20Navigation%20User%20Manual（Chinese）.pdf)：V2.0，2024 年 5 月 22 日，23 页。
- [YESENSE 通信协议](D:/IIRE/reference/H30/4.YESENSE%20Communication%20Protocol%20Document（English）.pdf)：文内 V2.3，2023 年 10 月 21 日，20 页。
- [原厂 Python 解码例](D:/IIRE/reference/H30/Yesense_Decode.py)：标有 Yesense Technical Support Team，2022 年。
- [原厂 ROS2 示例包](D:/IIRE/reference/H30/yesense_ros2.zip)：用于交叉核对四元数顺序与单位，没有安装或执行。
- [来源与 SHA256 清单](D:/IIRE/reference/H30/sources.json)固定仓库快照 `1983d788604d8b4b9a8b6714eef37387721b4662`。
- 原始分发入口：[Seeed-Projects/WHEELTEC-H30-IMU](https://github.com/Seeed-Projects/WHEELTEC-H30-IMU)。页码均指 PDF 页序。

## 接收参数

当前 Windows 枚举到 `USB-Enhanced-SERIAL CH9102 (COM5)`。COM 号是本次识别结果，重新插接后可能变化。
采用 460800 bps、8 数据位、无奇偶校验、1 停止位，无流控，DTR 与 RTS 关闭。
H30 中文手册第 9 页的连接步骤、原厂 Python 例和 ROS 启动配置均使用 460800 bps。
手册第 6、7 页却写 406800 bps，第 14 页支持波特率表含 460800 而不含 406800；保留这一文档冲突，不据此更改设备。
8N1 与未改动的原厂串口示例默认参数一致；本次已在该设置下读到连续校验有效帧，支持当前接收设置正确。
本次只打开接收端口、读取并保存字节，没有发送设备配置、校准、重置或存储写入命令。

## 帧结构与校验

协议第 4 页规定多字节数值使用小端。输出帧结构如下：

```text
59 53 | TID uint16LE | LEN uint8 | payload LEN bytes | CK1 uint8 | CK2 uint8
```

总帧长为 `LEN + 7` 字节。协议给定 TID 范围 1–60000，LEN 范围 0–255。
payload 由若干 `DATA_ID uint8 | LEN uint8 | DATA` 组合。字段长度与剩余 payload 必须吻合。
协议第 9 页规定校验覆盖 TID 首字节到 payload 末字节，即整帧偏移 2 开始的 `LEN + 3` 字节。

```text
CK1 = 0; CK2 = 0
for each byte b:
    CK1 = (CK1 + b) mod 256
    CK2 = (CK2 + CK1) mod 256
```

保留两字节校验原值、帧号和 raw 文件偏移，便于从原始字节独立复算。
录制可能从帧中间开始或在帧中间结束；这些边界字节应保留并单独报告，不能自动计为校验错误或传输丢包。
序号回绕、设备重启、失帧和本机接收异常需要分别判断，不能把每个序号跳变直接当作丢包率。

## 字段与单位

| DATA ID | 长度 | 数据解释 | 输出单位 |
| --- | --- | --- | --- |
| 0x01 | 2 | int16LE × 0.01 | ℃ |
| 0x10 | 12 | x、y、z 各 int32LE × 1e-6 | m/s² |
| 0x20 | 12 | x、y、z 各 int32LE × 1e-6 | °/s |
| 0x40 | 12 | pitch、roll、yaw 各 int32LE × 1e-6 | ° |
| 0x41 | 16 | q0、q1、q2、q3 各 int32LE × 1e-6 | 无量纲 |
| 0x51 | 4 | 采样时间，uint32LE | μs |
| 0x52 | 4 | 数据就绪时间，uint32LE | μs |

字段长度和缩放依据通信协议第 4–7 页。角速度转为 SI 单位时，应再乘 `π/180` 得到 rad/s。
0x40 的顺序是 pitch、roll、yaw，不能按常见的 roll、pitch、yaw 顺序直接读取。
ROS2 包 `yesense_std_ros2/src/yesense_node.cpp` 第 344–347 行明确映射 `x=q1,y=q2,z=q3,w=q0`，因此 q0 是四元数标量 w。
H30 中文手册第 11 页定义载体坐标为前左上 FLU、地理坐标为东北天 ENU；实际安装轴向还需与设备外观和固定方式核对。
设备惯性输出可能已经过内部出厂误差补偿；这里的“原始数据”是未经过本项目离线修正的设备输出和串口原始字节，并非未经处理的芯片 ADC 读数。
静止加速度输出需保留约 1g 的比力，不能把整段三轴均值直接当作加速度计零偏；本次静止样本用于实测检查这一点。

## 本次时间记录的边界

首次约 10 秒样本检出 1999 个完整校验有效帧，字段为 0x10、0x20、0x40、0x41，未检出 0x51 或 0x52。
这是当前输出配置的实测结果，不能据此声称设备永远没有采样时间或所有出厂配置都不输出该字段。
缺失设备采样时间时应保留空值，不能用 TID、标称频率或主机接收时间冒充设备时间。
接收脚本在每次串口 `Read` 返回后、磁盘写入前记录 Windows QPC；同一接收块中的多帧可能共享该块的时间。
QPC 原始整数计数和频率同时保存，纳秒列用十进制算术换算，避免浮点数截断长计数。
接收时刻包含 USB、串口缓冲、线程调度及传输延迟，不等于每帧的采样时刻，也不能单独证明与雷达同步。
若后续实际启用 0x51/0x52，其 32 位微秒计数的数值宽度约覆盖 71.58 分钟；如何识别回绕与设备重启仍需实测证据。
H30 中文手册第 4、6 页明确列出同步输入能力和 SYNC 引脚；是否用于本项目，以及与 XT-M60 是否共享时钟，均尚未验证。
