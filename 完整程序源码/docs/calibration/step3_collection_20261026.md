# Step 3 联合采集与时间关联

统一控制入口为 [capture_sync.py](D:/IIRE/tools/capture_sync.py)，Windows 可运行 [capture_sync.cmd](D:/IIRE/capture_sync.cmd)。实际设备为 H-30／COM5／460800 和 XT-M60／192.168.0.101，当前处理器为 Windows 笔记本。用户已确认两传感器固定在一起，活动范围约 2×5 m；盒内嵌入式处理器要求仍须另行验收。

## 接收与对齐实现

控制程序负责启动、停止、异常检查及统一实验编号。H-30 独立接收进程避免厂家 SDK 持有 Python GIL 时阻塞串口读取；XT SDK 帧回调在入口记录 QPC，拷贝帧后交给有界磁盘队列。队列溢出、串口断开、回调异常、启动无数据或运行中超过 2 秒无新数据均报告失败，并保留已有证据。

两进程直接调用同一台电脑的 `QueryPerformanceCounter` 和 `QueryPerformanceFrequency`，整数计算 `ticks * 1000000000 // frequency`。控制器保存子进程实验编号、机器名、频率和父进程启动前后 QPC 包围证据；不是各自归零再拼接。QPC 用于同一系统内的间隔计时，独立于 UTC，依据 [Microsoft 官方说明](https://learn.microsoft.com/en-us/windows/win32/sysinfo/acquiring-high-resolution-time-stamps)。

IMU 时间参考点是串口 Read 返回后、写盘前；雷达时间参考点是厂家 SDK Python 帧回调入口，已经包含 UDP 重组及 SDK 处理延迟。因此结果标记为 `host_receive_time_only`，不宣称设备采样同步、硬件触发或 PTP 已验证，未估计传输延迟或采样同步精度。

H-30 当前无采样时间字段，`t_device_ns` 留空。同块多帧保留相同接收时间，不插值、不加 1 ns。雷达的设备秒、纳秒、时钟类型和状态分别保存，不与 IMU 设备时钟混减。

关联器 [align_sensors.py](D:/IIRE/tools/align_sensors.py) 对每个雷达帧输出最近 IMU 的同刻分组、有符号接收时间差、前后包围组，以及 `(上一雷达帧接收时刻, 当前接收时刻]` 中的全部有效六轴 IMU 样本索引。没有包围、包含无效 IMU 或跨越大间隙时保留诊断证据并标记不可用。默认 20 ms 是接收间隙工程检查值，不是厂家精度规格。

## 运行

厂家 Windows 二进制要求 64 位 Python 3.12；依赖 NumPy。已保存 pyserial 3.5 wheel，运行时直接读取该本地 wheel。厂家 SDK 固定在 `vendor/xtsdk_py/`，来源、commit、哈希及原文声明保留在 [sources.json](D:/IIRE/vendor/xtsdk_py/sources.json)；API 与数据单位依据 [厂家 SDK](https://github.com/XT-Toffuture/xtsdk_py)。本采集器清除可选 SDK 主机滤波，使用 Camera 坐标（Z 前、X 左、Y 上），不加载 GUI 的滤波配置，不发送设备参数持久化命令。设备端已有设置读回保存到 session.json。

```powershell
.\capture_sync.cmd --duration 20 --output-dir data\new_probe
.\capture_sync.cmd --duration 220 --guided-motion --output-dir data\new_motion
```

输出目录必须为新目录，不覆盖原始数据。`--guided-motion` 输出静止 10 秒、短距离往返 100 秒、原地左右转动 100 秒、静止 10 秒的指令时间；指令本身不证明操作者已完成运动。若需提前停止，在另一终端创建控制文件，使程序正常结束和保存：

```powershell
New-Item -ItemType File data\new_motion\control_stop.request
```

文件结构：

```text
session.json                  # 硬件读回、进程时钟证据、错误、运动指令
raw/imu/imu_raw.bin            # 未修改的接收字节
raw/imu/receive_chunks.csv     # 字节偏移、QPC tick、接收 ns
raw/imu/capture.json           # SHA256、端口、计时与采集状态
raw/lidar/00000000.xbin        # SDK 重组原始帧，v3 Xbin；不含原 UDP 分片头
pointclouds/00000000.pcd       # 160×60 组织 XYZI，float32，XYZ 米
ranges/00000000.npz            # 处理后/原始距离 mm、幅度、有效掩码
imu/decoded.csv               # 逐帧六轴等数据与原始字节映射
imu/imu_index.csv              # 原始序号及接收/设备时间
imu/validation.json           # 校验、序号、缺字段、时间统计
lidar_index.csv               # 原始帧号、设备时钟字段、文件映射
aligned/associations.csv       # 点云帧与 IMU 分组/区间关联
aligned/quality.json           # 覆盖率、频率、接收间隙与失败原因
sdk_events.json、sdk_logs/     # SDK 事件和日志
```

NPZ 的无效距离码原样保留，必须使用 `valid_range`，不能把无效码视为远处回波。XYZ 为 Camera 坐标中的米；测距标定尚未完成，采集器不套用未验证的测距比例，也不伪造 IMU–雷达外参。

单独重做关联时使用新输出目录：

```powershell
py -3.12 tools\align_sensors.py --imu data\run\imu\decoded.csv --lidar data\run\lidar_index.csv --clock-id 填写session中原始host_clock_id --output-dir data\run\aligned_again
```

旧 `audit_timestamps.py` 保持严格递增规则，不适合直接审查本采集器保留的同块重复 IMU 时间。

## 已完成的短录验证

[probe04 质量报告](D:/IIRE/data/20261026_step3_probe04/aligned/quality.json)：共同覆盖 19.9900525 秒；5297 个有效 IMU 帧（含 SDK 初始化前及结束后数据），接收覆盖频率 200.0074 Hz；201 个雷达帧，10.0050 Hz。两路序号无异常，IMU 校验通过，磁盘队列无溢出。201/201 雷达帧有有效关联；共同覆盖内 IMU 最大接收间隙 15.2223 ms，最近 IMU 接收差 P95 2.3364 ms、最大 4.8851 ms。这些是接收时间指标，不是硬件同步精度。

probe01/02 保留原始失败结果：单进程线程接收受 SDK 影响，最大共同 IMU 接收间隙分别为 21.4264/20.2925 ms；没有通过放大阈值掩盖。probe03 暴露 Windows 状态文件替换冲突，随后接收和控制两端均容忍短暂心跳访问冲突，原始数据写入不依赖心跳成功。

motion01 是用户表示尚未准备好后停止的准备记录，不作为正式运动数据；motion02 因重连收到初始化前无点云帧而失败，适配器已增加启动阶段帧门控；motion03 因控制端心跳访问冲突提前结束，保留部分数据和错误。正式实验以之后完整采集并核验的记录为准。

## 正式联合运动记录：motion04

正式目录为 [20261026_step3_motion04](D:/IIRE/data/20261026_step3_motion04)，采集时间为北京时间 **2026-10-26 21:07:07 至 21:10:54**（含初始化与保存）。

| 检查项 | 实测结果 |
| --- | --- |
| 共同接收时间覆盖 | 219.9943614 秒 |
| IMU | 45,305 个校验有效六轴帧，含前后扩展段；200.0058 Hz |
| 雷达 | 2,201 帧；10.0003 Hz；每帧 160×60 点云及测距数组 |
| 有效关联 | 2,201 / 2,201，100% |
| 共同区间最大 IMU 接收间隙 | 16.3333 ms，未超过预设 20 ms |
| 最近 IMU 接收时间差 | 平均 1.0978 ms，P95 2.2946 ms，最大 3.7736 ms |
| IMU 帧校验 / TLV | 无校验失败候选，无错误 TLV |
| 序号检查 | 两路均无意外跳变；IMU 正常经历一次 60000→1 回绕 |
| 磁盘接收队列 | 无溢出，最大深度 1 |
| 软件测试 | 149 项通过；合成测试仅验证程序 |

[接收质量报告](D:/IIRE/data/20261026_step3_motion04/aligned/quality.json)、[帧与 IMU 关联](D:/IIRE/data/20261026_step3_motion04/aligned/associations.csv)、[IMU 校验报告](D:/IIRE/data/20261026_step3_motion04/imu/validation.json)和 [会话记录](D:/IIRE/data/20261026_step3_motion04/session.json)保留完整依据。接收差的毫秒统计不是两传感器采样同步精度。

用户确认“两段均完成，基本连续运动”，对应约 100 秒短距离往返与约 100 秒左右转动，见 [操作者确认](D:/IIRE/data/20261026_step3_motion04/operator_motion_confirmation.json)。约 200 秒有效运动是操作者报告，不是独立参考系统测量；运动区间边界在 session.json 中标明为控制器指令时间，不冒充精确动作起止。结束静止提示发送晚于主记录结束，另补录了 [10 秒静止参考](D:/IIRE/data/20261026_step3_static_end01)，包含 101 帧雷达并通过关联；两份记录不拼接成无间断数据。

[文件核查报告](D:/IIRE/data/20261026_step3_motion04/file_integrity.json)记录全部 2,201 组 Xbin、PCD、NPZ 的 SHA256，并核对 IMU 原始 SHA256。首、中、末三帧回读均为 160×60，XYZ 米与径向距离毫米数值一致，保留原无效点与距离码。这是文件、形状和单位一致性验证，不是测距精度验证；本次未完成厂家 GUI 回放验收。

软件入口、接收进程、原厂适配器、关联器等最终版本哈希保存于 [processing_sources.json](D:/IIRE/data/20261026_step3_motion04/processing_sources.json)。若需重复文件核查，选择新输出文件：

```powershell
py -3.12 tools\verify_sync_capture.py --capture-dir data\20261026_step3_motion04 --output data\20261026_step3_motion04\file_integrity_again.json
```

## 行人动态目标

用户补充本次雷达视野内有行人经过，已写入 [scene_annotations.json](D:/IIRE/data/20261026_step3_motion04/scene_annotations.json)。人数、精确经过时段、包围框与轨迹未知，均保留为空；当前是操作者场景标注，没有宣称算法已检测或跟踪行人。

后续配准/定位应在补偿传感器自身运动后识别动态点，并屏蔽或降低其配准权重；如需移动目标轨迹，另行输出。Step 3 保留完整环境点云，未删除行人点，不把未知动态点强行归为静态地图，也不因此否定已通过的时间关联。

本次已完成统一控制采集、原始数据保存及主机接收时间关联。硬件采样同步、设备时钟映射、传输延迟标定、精确外参和完整课程实验验收仍与本项结果区分记录。
