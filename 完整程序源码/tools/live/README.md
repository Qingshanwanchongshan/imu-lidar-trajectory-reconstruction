# GLIM 在线定位与轨迹显示

常用命令、全部参数默认值及本机示例见 [启动命令与参数说明](../../docs/guides/启动命令与参数说明.md)（2026-11-17 核对）。

已在本机实现 Windows 数据发送 → TCP → WSL ROS 2 → GLIM CPU 融合里程计 → `/iire/path` → 本地网页。默认使用原生 GLIM。可通过 `--ablation-group 15` 至 `22` 运行[退化降权、地面软约束与法向均衡采样实验](fusion/README.md)。

## 直接运行

在仓库根目录打开 PowerShell：

```powershell
# 走设备采集使用的 Windows/TCP 入口，按原始间隔回放完整记录（默认模式）
.\run_realtime.cmd bridge-replay

# 实际连接 H-30 和 M60，运行 60 秒
.\run_realtime.cmd live --seconds 60 --imu-port COM5 --lidar-ip 192.168.0.101
```

启动后打开终端打印的 `VIEWER_URL`。每次运行默认在仓库内新建 `results/live_<时间>_<模式>`，不覆盖旧结果；`live` 真机模式采集到的原始传感器数据默认存放在仓库内 `data/<时间>_live`（可用 `--raw-data-dir` 覆盖），二者及 `tmp/` 中间产物均默认被 `.gitignore` 忽略。`--seconds 20` 可做短测，`--seconds 0` 表示完整回放或持续采集。原生 bag 短测按播放进程的墙钟时间限时；桥接短测按原始接收时间跨度限时，两者帧数可能不同。

`replay` 原生模拟时钟回放当前仅用于排查：2026-11-10 点云全量试跑中，后半段出现公里级数值发散，输入完整但轨迹质量未通过。逐条回查 45,305 个 IMU 六轴值与源 CSV 完全相同，原因尚未确定；不能将该运行作为正常地图展示。默认入口改为独立验收的 `bridge-replay`，不把两种模式的质量结论混用。

页面现在同时显示三维点云、轨迹和高度图。拖动点云旋转，滚轮缩放，Shift 拖动平移；可切换累积点云、当前帧和轨迹，或一键俯视。累积点云按高度着色，当前帧为青色，轨迹为橙色。点云预览每秒更新一次，GLIM 和路径话题仍按各自频率运行。

时间轴支持拖动、播放/暂停和“跟随最新”。选择历史时刻会同步切换该时刻保存的累积点云、当前帧点云、轨迹前缀、当前位置及高度图，不显示未来轨迹；后台采集与解算继续运行。点击“跟随最新”返回最新画面。时间以第一条有效融合位姿为原点，点云历史约每秒一个快照。

`live` 设备采集与 `bridge-replay` 共用这套显示、历史记录链路；设备连接后运行前述 `live` 命令，即可边采边看，初始化完成后显示配准点云。真机联调尚未完成，当前演示仍使用实测记录回放。

默认保留最近 300 个点云快照（约 5 分钟），避免长期采集使显示历史无限增长；使用 `--history-limit 600` 等参数可扩大范围。原始采集文件与全量轨迹 CSV 仍保留。旧版本结果没有点云历史，升级页面后只能显示旧结果的最后一帧；重新运行会自动保存可拖动历史。

点云使用 `/glim_ros/aligned_points_corrected`：GLIM 已经按优化后的位姿变换至统一坐标；点云处理在独立 ROS 进程执行。当前关闭全局建图，GLIM 此话题的 `map` Header 与前端 `odom` 使用相同数值坐标，网页再减去与轨迹完全一致的起点平移。若将来开启全局回环，需要相应更新地图与轨迹的坐标变换及历史点云，不能沿用这个前提。

自 2026-11-16 起，默认 `--cloud-mode full`：按 10 cm 体素合并重复空间点，保留从第一帧有效融合点云到所选时刻的全部已观测体素，不再淘汰旧区域。浏览器不再限制 8 万个地图点，“适应视野”按全体点的边界取景。单帧预览仍最多 6000 点；GLIM 本身的预处理仍保留，因此“全程累计”不表示逐点显示每个原始雷达回波。

如需原先的容量限制，使用 `--cloud-mode rolling`，地图最多 8 万个体素点。全程累计模式的内存与历史文件体积会随地图增长；历史快照数量仍由 `--history-limit` 控制，淘汰旧快照不会删除最新全程地图中的早期区域。原始采集文件不受影响，定位误差和动态物体痕迹仍会保留。

旧运行生成的滚动快照不会自动变成完整地图。可用原始记录和已有位姿另建一份完整点云历史（不重跑定位、不修改源结果）：

```powershell
python -B tools/live/rebuild_full_history.py --source "已有桥接结果目录" --output "不存在的新结果目录" --capture "原始采集目录"
```

该工具将有效原始点云按 `T_world_imu @ inverse(T_lidar_imu)` 变换，按整数接收时间与已有位姿关联，跳过没有位姿的初始化帧，并保存全程体素地图。界面明确标注“原始点云按已保存估计位姿重建”。它不能修复原有定位误差。

结束后网页服务随进程退出；轨迹 PNG 和独立交互 HTML 已保存在结果目录。重新打开状态页：

```powershell
.\run_realtime.cmd serve --output "D:\资料\作业\智能机器人\轨迹结果\live_bridge_full_20261110_01"
```

按 `Ctrl+C` 停止。也可以从另一个终端发送停止请求，等待程序保存并退出：

```powershell
.\run_realtime.cmd stop --output "正在运行的结果目录绝对路径"
```

同一 ROS domain 同时只运行一个解算实例；当前使用 domain 61、回环地址 TCP 9876。网页也只监听 `127.0.0.1`。

## 已准备的本机环境

- WSL 发行版 `Ubuntu`，`bwrap`；官方 GLIM CPU / ROS 2 Humble 镜像根目录 `/var/tmp/iire-glim-rootfs-c94b84fe0eb2`。运行时将根目录、源码、配置、原始 bag 只读挂载，结果单独可写；网络用于本机 DDS/TCP。
- 默认配置取自仓库 `config/glim_cpu`，bag 默认优先仓库内 `tmp/offline_glim/experiment/rosbag2_host_receive`（不存在时回退工作区同路径）；可用 `--config`、`--bag`、`--rootfs`、`--distro` 更换。
- Windows 传感器端需要 64 位 Python 3.12、NumPy、pyserial 3.5、芯探原版 SDK。优先使用本机已准备的 Python 3.12；更换环境时通过 `--sensor-python "Python 3.12 的 python.exe 路径"` 指定。NumPy 等现有依赖位于仓库 `tmp/offline_deps`；pyserial wheel 可直接加载。
- SDK 固定版本及 SHA256 来自 `vendor/xtsdk_py/sources.json`。缺文件时运行 `python tools/live/restore_sdk.py` 恢复，保留厂家原始说明，不改变其许可状态。采集前自动检查依赖；依赖齐全不表示设备已经连接。

## 输出和实现

| 文件 / 话题 | 含义 |
| --- | --- |
| `/iire/imu`、`/iire/points` | SI 单位 IMU、XYZI 米制点云 |
| `/glim_ros/odom_corrected` | 每帧配准优化后的 IMU 参考点位姿，`odom` 坐标系 |
| `/iire/path` | 10 Hz 发布 `nav_msgs/Path`；最多保留最近 5000 个位姿 |
| `online_trajectory.csv` | 每个在线位姿、原始 ROS 时间和接收单调时钟、延迟统计，全量保留 |
| `online_trajectory.txt` | TUM 格式轨迹，可用于现有绘图工具 |
| `status.json`、`summary.json` | 运行状态、输入数量、输出频率和耗时；长时间运行统计最近 10000 次输出 |
| `input_verification.json` | 最终输入计数核对；短 bag 测试不核对完整 bag 数量 |
| `figures/` | XY、3D、高度图及离线 `trajectory.html` |
| `cloud_status.json`、`cloud.bin` | 点云状态与带版本号的 XYZ float32 二进制快照，网页本地读取 |
| `history.json`、`history/` | 时间轴索引和不可变点云历史快照；按保留上限淘汰最早的显示快照 |
| `cloud_display.ply` | 结束时保存的同一份抽稀点云，支持 PLY 的工具可打开；此前生成的旧运行可能只有二进制快照 |
| `acquisition/` | 桥接发送记录 `sent_packets.bin`、发送统计 `sender_summary.json`（`live` 模式下原始 IMU 字节、块接收时间和雷达 Xbin/PCD/NPZ、索引默认保存在仓库 `data/<时间>_live/`，`sender_summary.json` 与 `session.json` 会记录其路径） |
| `config/`、`code/`、日志 | 本次使用的 GLIM 配置、ROS 桥接源码副本、求解与发送日志 |

GLIM 的 `/odom` 在优化前发布，因此本实现订阅 `/odom_corrected`。不把预测输出的提前发布时间用作融合耗时。首段约 3 秒点云用于初始化；第一帧点云之前还保留了约 4.9 秒 IMU。

原生 bag 模式先暂停播放，等待 DDS 发现端点再开始；Windows 桥接也等待 GLIM 和监控节点均订阅后才允许发送。IMU 和雷达分进程采集，避免厂家 SDK 的 GIL 占用阻塞串口；采用有界队列，溢出会报告失败。点云原始文件保存与网络发送分开执行。

TCP 帧保留传感器序号和整数主机接收时间。ROS 桥接使用首包到达建立共同时间原点，保留原始间隔和重复时间。原始整数字段仍保存在发送记录中。该映射未校准传输延迟，也没有建立硬件采样同步。

网页显示的“解算耗时”使用同一 ROS 进程的单调时钟，计算点云输入回调到优化位姿回调的时间，不含采集、曝光、USB/SDK 和 Windows→WSL 的传输。CSV 另保存 ROS 当前时间减位姿时间的延迟；原生 bag 使用模拟时钟，桥接使用首包映射时钟，两者不能直接当成完整传感器端到端延迟。GLIM 的浮点秒转换有亚微秒舍入，输入关联容差为 1 微秒；统计同时报告成功关联数量。

当前关闭额外局部建图和全局回环模块，使用前端自身的局部关键帧地图约束。该配置目标为在线路径输出；累计漂移仍可能存在。

## 参数有效范围

默认配置位于仓库 `config/glim_cpu/`：采集端已切到 Car 模式，发送端在送入融合前统一做一次 `(x, y, -z)` 转为与 H30 一致的右手系（`+X` 前、`+Y` 左、`+Z` 上）；`config_sensors.json` 中 `T_lidar_imu` 旋转初值为单位四元数 `[0, 0, 0, 1]`，平移外参 `[tx, ty, tz]`（IMU 相对雷达原点的前/左/上偏移，单位米，3D 打印支架参考值 `[-0.0315, 0.0, 0.055]`）需按实际安装手动填入；`config_ros.json` 中 `imu_time_offset` 默认为 `0.0`。没有擅自套用旧实验分段或强制轨迹闭合/压平高度。M60 按 Flash 整帧模型设置 `global_shutter_lidar=true`。若重新安装传感器，必须重新核实刚性固定、外参和时间模型。当前没有独立真值，实时吞吐通过不代表定位精度已经通过。

## 软件检查

```powershell
python -B -m unittest discover -s tools/live/protocol -v
python -B -m unittest discover -s tools/live -v
python -B -m unittest discover -s tools/live/cloud -v
node --test tools/live/timeline/test_state.cjs
python -B -m unittest discover -s tools/tests
```

协议回归覆盖短读、截断、非法长度、非有限数值及整数时间保留；增量解码回归覆盖跨块、批量重复接收时间、序号回绕、校验损坏后的恢复与缺字段拒绝。它们使用合成字节夹具，不是设备精度验证。

协议实现委派任务 `de92218e-5f81-434a-8fd0-845f87b41598`：执行 `succeeded`，受保护的 5 项验证通过；主模型检查实际源码并独立重跑后审查 `accepted`。其他集成和验证由主模型完成。

点云模块委派任务 `82995ca5-e00a-4b87-9cf2-7ac8fb0fe367` 因额外生成未授权缓存文件，执行状态为 `failed`、外层验证 `skipped`、审查 `rejected`。主模型随后检查保留源码，修正实际 ROS uint8 数组支持与快照复制，独立运行 7 项回归并接入实测数据验证；未将失败的委派标记为成功。

时间选择模块委派任务 `b9ea28f6-105f-4ad4-8d95-f6752930a0c3` 的外层 Windows 验证命令在 bash 中解析失败（退出 127），执行状态 `failed`、验证 `failed`、审查 `rejected`。文件范围正确；主模型检查源码并通过 PowerShell 独立运行全部 7 项 Node 测试，然后负责集成。失败的外层验证未被标记为通过。
