# 26-27智能交互机器人-轨迹重构

IMU 与激光雷达室内定位课程大作业。GitHub 仓库采用精简保存方案：上传代码、文档、配置、阶段标定结果与少量真实样例；完整实验数据和厂家软件保留在本地。数据范围、依赖恢复方法见 [仓库内容说明](docs/guides/repository.md)，完整文档分类导航见 [文档总索引](docs/README.md)。

- **最新测评与默认配置**：[2026-12-06 全链路标定、旋转外参精标与 14 套 GLIM 方案演进测评总报告](docs/trials/extrinsic_calibration_and_ablation_20261206.md)（已将 `WT-1b + 完整 R_cal` 设为默认配置）
- **阶段现状参考**：[2026-11-30 项目当前情况与时间戳对齐验证总结](docs/progress/status_20261130.md)
- **历史阶段汇报**：[2026-11-19 进度报告与实验素材](docs/progress/2026-11-19/README.md)

本项目按照 `reference/` 中的课程题目，完成设备集成、传感器标定、同步采集与时间对齐，再开展融合定位与轨迹重构。

## 当前进度（截至 2026-11-30）

| 项目 | 已知情况 | 后续工作与限制 |
| --- | --- | --- |
| 硬件 | H-30 与 XT-M60 已完成联合采集；已完成 V1/V2 3D 打印支架设计 | 3D 支架实物装配、一体化盒内照片和嵌入式处理器方案 |
| Step 1 硬件集成 | XT-M60（Car 模式）与 H-30（COM5 / 460800 / 8N1）稳定连续采集与无错解码 | 接线与盒体照片、同盒刚性固定及处理器方案 |
| Step 2 传感器标定 | IMU 正负 X/Y/Z 六面标定已完成；LiDAR 使用厂家原始输出，不套用历史人工测距比例；坐标轴已完成实测统一 | H-30 六面标定参数闭环接入 `sender.py`；装支架后精标旋转/平移外参 |
| Step 3 同步采集与时间对齐 | `step3_motion04` 共同覆盖 219.99 s；2026-11-29/30 完成 A/B 组设备时钟下包络去抖与 `+95 ms` 偏移标定，已在回放入口落地并通过 B 组 GLIM 三组对照（稳定段旋转预测误差降 50% 至 `0.913°`） | XT-M60 无硬件触发引脚，采用软件同步；平移/速度预测（`trans`/`vel`）仍受粗外参与加速度计未闭环拖累，实时 `live` 模式待接入滑窗去抖 |
| 离线融合试跑 | `step3_motion04` 已通过 GLIM CPU 离线解算（2170 个位姿、216.9 s），详见 [离线试跑说明](docs/trials/offline_glim_trial.md) | 历史试跑使用临时标定，存在约 3.14 m 高度变化，尚未验收定位精度 |
| 在线定位入口 | Windows → TCP → WSL ROS 2 → GLIM CPU 前端、`/iire/path` 与本地网页实时轨迹；支持 `bridge-replay` 与 `live`，已修复 Windows + WSL `stdin` 死锁；详见 [在线运行说明](tools/live/README.md) 与 [启动命令说明](docs/guides/启动命令与参数说明.md) | 默认关闭局部子图与全局回环；吞吐与定位精度分别验证 |
| 三维点云与历史时间轴 | 支持 10 cm 体素全程累计点云、轨迹叠加与历史时间轴拖动回看；见 [点云试跑记录](docs/trials/online_pointcloud_trial_20261110.md)、[时间轴记录](docs/trials/live_timeline_20261110.md) 与 [全程点云记录](docs/trials/full_cloud_20261116.md) | 当前仅验收显示与吞吐；需在刚性支架行走数据上完成定量精度验收 |

**IMU 六面标定、坐标轴实测统一、设备时钟重建与 `+95 ms` 偏移回放对照已完成；LiDAR 暂使用厂家原始输出。** Step 3 的联合采集与主机接收时间关联见 [记录与结果](docs/calibration/step3_collection_20261026.md)。硬件层面核查确认 XT-M60 无外部同步触发引脚，当前采用软件设备时钟重建与运动标定方案，详见 [2026-11-30 项目现状总结](docs/progress/status_20261130.md)。

首次检查时，Windows 有线网卡为 `Disconnected`，串口仅有蓝牙 COM3/COM4；后续已恢复以太网 100 Mbps，并出现 CH9102 串口 COM5。2026 年 10 月 26 日已验证 XT-M60 在 `192.168.0.101` 输出数据，上位机为 `Connected-Stream`、10 fps。

雷达启动请使用 [start_lidar.cmd](start_lidar.cmd)，它固定正确工作目录并避免重复启动（避免回退到错误地址 `192.168.2.101`）。详细证据见 [雷达排查记录](docs/calibration/lidar_troubleshooting_20261026.md)。

H-30 验证记录见 [H-30 验证记录](docs/calibration/h30_validation_20261026.md)，协议细节见 [H-30 协议说明](docs/guides/h30_protocol.md)。

IMU 标定最新进度：正负 X、正负 Y、正负 Z 六面标定已完成，后续处理应使用六面标定结果。仓库中的 [标定阶段记录](docs/calibration/imu_calibration_progress_20261026.md) 及 Z 两面初估保留此前实验过程。

LiDAR 当前方案：暂使用厂家原始输出，不应用历史人工测距拟合得到的约 `1.08523` 比例因子。历史实验过程见 [雷达标定阶段记录](docs/calibration/lidar_calibration_progress_20261026.md)。

## 常用执行入口

1. 先按 [操作手册](docs/guides/step1_3_runbook.md) 完成设备连通、刚性固定与坐标轴核对。
2. 在 PowerShell 中运行只读诊断：

   ```powershell
   powershell -NoProfile -File .\tools\check_environment.ps1
   ```

3. 联合采集：`capture_sync.cmd --duration 220 --guided-motion`（自动保存原始数据、点云、测距及接收时间关联，详见 [Step 3 说明](docs/calibration/step3_collection_20261026.md)）。
4. 在线/桥接回放：`run_realtime.cmd bridge-replay`（支持 `--timestamp-mode device_rebuilt --imu-time-offset-ms 95` 启用设备时钟重建与时间偏移补偿，以及 `--imu-csv` 指定外部解码 IMU 文件；详见 [启动命令与参数说明](docs/guides/启动命令与参数说明.md)）。

离线 Python 工具兼容 Python 3.10+ 标准库，命令和 CSV 格式见 [工具说明](docs/guides/tools.md)。

## 外参与坐标轴配置

采集与在线融合已按 [2026-11-27 坐标轴实测报告](docs/calibration/lidar_imu_axis_validation_20261127.md) 统一到装置右手系（**`+X` 前、`+Y` 左、`+Z` 上**）：

- **安装姿态要求**：XT-M60 光窗朝前、航空插头靠下；H30 印字面朝上、`+X` 箭头朝雷达光窗。
- **采集与自动换轴**：`tools/xt_m60.py` 显式使用 **Car 模式**采集并原样落盘（磁盘原始 `.xbin`/`.pcd` 不改写）；`tools/live/sender.py`（覆盖 `live` 与 `bridge-replay`）在送入融合前自动对雷达点云做一次 `(x, y, -z)` 转换，与 H30 轴向对齐。
- **修改平移/旋转外参**：编辑 [config/glim_cpu/config_sensors.json](config/glim_cpu/config_sensors.json) 中的 `sensors.T_lidar_imu`（`run_realtime.cmd` 默认读取该目录配置）：

```json
"T_lidar_imu": [
  0.0,  // tx (m): IMU 相对雷达原点的 +X（向前为正，向后为负）
  0.0,  // ty (m): IMU 相对雷达原点的 +Y（向左为正，向右为负）
  0.0,  // tz (m): IMU 相对雷达原点的 +Z（向上为正，向下为负）
  0.0,  // qx
  0.0,  // qy
  0.0,  // qz
  1.0   // qw（单位四元数，表示两传感器轴向已对齐）
]
```

- **胶带临时固定**：按上述姿态固定后，用尺子测量**从雷达光窗中心指向 H30 机身中心**的 `(ΔX前, ΔY左, ΔZ上)`（单位：米），填入 `T_lidar_imu` 前三个数，后四个数保持 `[0.0, 0.0, 0.0, 1.0]`。
- **3D 打印支架（V1 / V2）CAD 参考初值**：`[-0.0315, 0.0, 0.055, 0.0, 0.0, 0.0, 1.0]`（H30 位于雷达光窗面后方 `31.5 mm`、左右居中 `0 mm`、中心约高于雷达机身中点 `55.0 mm`）。
- **2026-12-06 实测精标默认外参（已生效于 `config/glim_cpu/config_sensors.json`）**：`[-0.0315, 0.0, 0.055, 0.002778218353, 0.016049699646, -0.027055135257, 0.999501229764]`（Roll `+0.269°` / Pitch `+1.847°` / Yaw `-3.097°`，配合 H30 实测 Allan 噪声与六面标定 [`config/calibration/h30_six_face_20261206.json`](config/calibration/h30_six_face_20261206.json)；旧经验噪声基线备份于 `config/glim_cpu_legacy_noise/`）。
- **时间偏移**：[config/glim_cpu/config_ros.json](config/glim_cpu/config_ros.json) 中的 `glim_ros.imu_time_offset` 当前默认为 `0.0`（秒）；回放时由 `run_realtime.cmd bridge-replay --timestamp-mode device_rebuilt --imu-time-offset-ms 95` 统一在发送端补偿（避免双端重复叠加）。

## 数据保存

每次实验新建 `data/<日期_实验编号>/`，保留原始文件、两路时间索引、设备配置、标定参数和操作记录。不要把生成的演示数据作为实测数据提交。

建议目录：

```text
data/20261026_run01/
  raw/imu/                  # H-30 原始字节或厂家无损导出
  raw/lidar/                # Xbin 等原始录制文件
  pointclouds/              # 逐帧点云，保留与原始帧的对应关系
  imu_index.csv             # seq,t_host_ns,t_device_ns
  lidar_index.csv           # seq,t_host_ns,t_device_ns
  session.json              # 使用 config/session.template.json 填写实测信息
  calibration/              # 标定输入、输出、独立验证数据
  evidence/                 # 接线、固定、轴向、靶面、运动路线及软件状态
```

时间索引是后续驱动适配器必须在真实接收点写出的记录，不能由文件修改时间、文件名、标称帧率或事后启动时刻推造。

## 作业材料与适用范围

- `reference/大作业题目-IMU+雷达定位(1).docx`：Step 1–6、同盒刚体集成、嵌入式处理器、至少三分钟有效运动和至少两种运动模式。
- `reference/作业要求.pptx`：代码与文档各占大作业评分的 50%，提交 README、资源、实验报告与带注释源代码；报告需覆盖问题、系统、实验和总结。
- `reference/XT-M60产品手册-202510.pdf`：M60 参数、接口、坐标与协议说明。
- `reference/上位机操作使用说明-V1.4.pdf`：软件操作、录制与回放。
- `reference/芯探激光雷达使用注意事项_V1.pdf`、`reference/芯探雷达-常见问题列表.pdf`：安装和环境影响；后者主要面向 XT240/S240，不能直接套用其精度到 M60。
- `reference/不同FOV覆盖区域计算-芯探科技.xlsx`：平面覆盖范围计算示例，其列出的 FOV 组合不等于 M60 的实际视场。

题目推荐的二维毫米波面阵雷达与现有 Flash 激光雷达属于不同传感器类型。这里按实际 XT-M60 实施，报告中应说明设备与题目推荐方案的区别；课程是否接受该硬件需以教学方要求为准。笔记本台架采集也不能直接视为同盒嵌入式集成完成。
