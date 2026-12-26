# AGENTS.md — 轨迹重构代码仓库

> 适用范围：`D:\资料\作业\智能机器人\26-27-intelligent-interactive-robot-trajectory-reconstruction`  
> 最后梳理：2026-12-13

本仓库是“26-27 智能交互机器人-轨迹重构”课程大作业的核心工程代码库，负责 **WHEELTEC H30 IMU** 与 **芯探 XT-M60 固态 Flash 激光雷达** 的同步采集、协议解码、六面/Allan/旋转外参标定、设备时间重建、离线/在线 GLIM CPU 融合、实验性前端/回环叠加模块、离线位姿图审计及本地三维网页可视化。

- **GitHub 精简保存策略**：仓库仅追踪代码、测试、配置模板、标定结果 JSON、文档与实验汇总图表/CSV；完整原始采集数据（`data/`）、大体积运行输出（`results/`）、中间构建/实验产物（`tmp/`）及厂家二进制动态库均由 `.gitignore` 排除（详见 [`docs/guides/repository.md`](docs/guides/repository.md)）。
- **上级工作区**：课程作业与结题汇报材料、3D 打印支架 CAD、历史交付包和编排规则（`../GEMINI.md`）位于上级目录 `../`（见 `../AGENTS.md`）。

---

## 一、项目现状与 Git 工作区状态（截至 2026-12-13）

### 1. 已完成的技术里程碑
- **硬件集成与采集链路**：XT-M60（`192.168.0.101`，~10 Hz，Car 模式）与 H30（460800 bps / 8N1，~200 Hz）稳定同步采集；已修复 M60 退出隔离并支持 `--recover-lidar-tail` 离线恢复未索引雷达尾帧（如主楼 3 尾部 16 帧）。
- **坐标轴核对与全链路标定闭环（11/27 ~ 12/06）**：
  - 坐标约定：H30 为 `(+X前, +Y左, +Z上)`；XT-M60（航空插头朝下，Car 模式）原样落盘为 `(+X前, +Y左, -Z上)`，送入融合前由 `tools/live/sender.py` 统一调用 `car_connector_down_to_rig()` 做一次 `(x, y, -z)` 反射变换。LiDAR 保持原厂测距输出，**禁止**套用早期手工测距比例因子。
  - 标定资产已入库 `config/calibration/`：H30 六面标定（`h30_six_face_20261206.json`）、10 分钟 Overlapping Allan 噪声报告（`h30_allan_20261206.json`）、60 秒三轴手眼旋转外参精标（`r_lidar_imu_20261206.json`，算法见 `tools/calibrate_extrinsic_rot.py`）。
  - 定型默认配置 **`10. WT-1b + 完整 R_cal`** 已写入 [`config/glim_cpu/config_sensors.json`](config/glim_cpu/config_sensors.json)（`T_lidar_imu = [-0.0315, 0.0, 0.055, 0.002778218353, 0.016049699646, -0.027055135257, 0.999501229764]`，原经验噪声备份于 `config/glim_cpu_legacy_noise/`）。在 12/05 三条 3D 支架室内闭环（B1 39.5 m / B2 53.1 m / B3 71.5 m）的 14 套演进对比中，全局 3D 闭合差由 `1.077 m` 降至 `0.250 m`（−76.8%），`|ΔZ|` 降至 `0.129 m`（−85.5%），`IMU prediction is not good` 告警清零（见 [`docs/trials/extrinsic_calibration_and_ablation_20261206.md`](docs/trials/extrinsic_calibration_and_ablation_20261206.md)）。
- **在线融合与三维网页可视化**：`Windows 采集/回放 → TCP (127.0.0.1:9876) → WSL Ubuntu (bwrap) ROS 2 Humble → GLIM CPU → /iire/path → 本地网页` 全链路稳定 ~10 Hz；支持 `--cloud-mode full`（10 cm 体素全程累计）、历史时间轴拖动与新版仪表盘 UI（已移除 GLIM 品牌字样）。默认回放模式为 `bridge-replay`。
- **83 次三因素受控消融（12/12 ~ 12/13）**：在 `tools/live/fusion/` 实现隔离式动态库构建叠加（不修改只读 WSL rootfs），支持 `--ablation-group 15..22`（A 方向降权 / B 地面软约束 / C 法向均衡采样）、`--controlled-replay`（单线程网格采样 + 整数秒时间平移，固定种子跨次高度极差降至 `2×10⁻¹⁰ m`）与 `--fusion-seed`。16 号单开 A 将前端中段高度起伏由 `0.537 m` 降至 `0.329 m`（−38.7%），但原版后端下全局 XY 增至 `0.249 m`（见 [`docs/trials/ablation_20261213/README.md`](docs/trials/ablation_20261213/README.md)）。
- **A 模块改版、后端回环修复与非对称门控（12/13 最新）**：
  - 离线审计工具 `tools/offline/audit_pose_graph.sh` 核查 303 条边，定位全局 XY 退化三大根因：保存前未等待异步回环线程（27/27 次丢末子图回环）、1 m 单向内点率门控（`min_inliear_fraction = 0.35`）在长走廊放行 72.3% 低重叠伪边、iSAM2 增量线性化残留。
  - 实现 `--a-mode {legacy,vertical,selective}`、`--loop-policy {original,drain,verified,refined}` 与 `--loop-gate {asymmetric,strict}`（`verified`/`refined` 默认 `asymmetric`：20 cm 完整点云覆盖率 `max ≥ 0.40` 且 `min ≥ 0.15`；`strict` 为 `min ≥ 0.35`）。
  - 在 B1–B3 上，`refined (asymmetric)` 将 15 号全局 XY/3D 压至 **`0.083 / 0.129 m`**（−56% / −55%），16 号原版 A 压至 **`0.112 / 0.136 m`**（且全局中段高度起伏 `0.340 m` 全场最低）；在未调参主楼 3 上将 3D 压至 `0.655 / 0.645 m`，但 XY/Zpp 仍有权衡。`vertical` / `selective` 均未超越原版 A 前端高度稳定性；离线 Hessian 可观性/各向异性软约束审计因窄视场下主楼 3 弱方向含 Z 轴导致垂向失控已证伪未合入（详见 [`docs/trials/fusion_a_20261213/README.md`](docs/trials/fusion_a_20261213/README.md)）。

### 2. 尚未解决的限制
- **独立盲测与中途真值**：现有 B1–B3 仅有起终点复位且已有调参历史，主楼 3 缺少精确起终点复位与中途检查点；待按 [`docs/guides/blind_checkpoint_capture_runbook.md`](docs/guides/blind_checkpoint_capture_runbook.md) 补采带中途检查点与 ≥ 3 分钟时长的新闭环路线进行冻结盲测。
- **默认配置保持保守**：未指定实验选项时仍走原版镜像与 15 号基线设置；待独立盲测通过后再决定是否将 `refined (asymmetric)` 合入默认导出链路。
- **`live` 时间重建与真机连续验收**：实时 `live` 模式仍用主机接收时间（未接入在线滑窗设备时间重建）；同记录纯 IMU vs 融合对比、3 分钟真机连续在线验收与嵌入式板端部署尚待完成。

### 3. 当前 Git 工作区状态
- 分支：`main`（与 `origin/main` 同步，最新主提交 `39d618e`）。
- 自动化测试：Python 3.12 全套 **211 项单元测试** + C++ **562 项合成断言**均已通过。
- 提交前务必确认变更清单，**切勿误提交 `data/`、`results/`、`tmp/` 下的本地大文件**。

---

## 二、目录结构与核心文件

### 根目录入口
- `README.md`：项目总说明、当前进度与执行入口。
- `start_lidar.cmd`：启动 XT-Toffuture 上位机（固定工作目录，避免回退至错误 IP `192.168.2.101`）。
- `capture_sync.cmd`：两路传感器同步采集入口，封装 `tools/capture_sync.py`。
- `run_realtime.cmd`：在线定位、桥接回放与历史结果网页服务入口，封装 `tools/live/run_realtime.py`。

### `tools/` — 核心工具与程序
- **采集、解码、标定与校验（顶层）**：
  - `xt_m60.py`：XT-M60 原厂 SDK Python 封装与隔离退出采集。
  - `capture_sync.py` / `verify_sync_capture.py`：同步联合采集与采集结果核验。
  - `decode_h30.py` / `capture_h30.ps1` / `imu_receiver.py`：H30 串口原始帧采集与协议解码。
  - `align_sensors.py` / `audit_timestamps.py`：接收时间对齐与时间戳质量审计。
  - `calibrate.py` / `prepare_imu_calibration.py` / `apply_imu_calibration.py` / `calibrate_extrinsic_rot.py`：H30 六面标定与三轴手眼旋转外参精标。
  - `check_environment.ps1`：Windows 网卡、串口、Python 只读环境诊断。
- **`tools/live/` — 在线定位、桥接、实验模块与网页三维可视化**：
  - `run_realtime.py` / `fusion_runtime.py`：总控入口与实验叠加管理（支持 `--ablation-group`、`--fusion-modules`、`--a-mode`、`--loop-policy`、`--loop-gate`、`--controlled-replay`、`--fusion-seed`、`--recover-lidar-tail`）。
  - `sender.py`：Windows 侧实时采集或桥接回放的 TCP 发送端（支持 `--timestamp-mode device_rebuilt`、`--imu-time-offset-ms`、`--imu-calibration`、`--min-intensity`）。
  - `ros_runtime.py` / `runtime.sh`：WSL ROS 2 桥接节点、`/iire/path` 发布、位姿记录与耗时统计。
  - `cloud_runtime.py` / `cloud/voxel_map.py` / `rebuild_full_history.py`：点云体素累计（`full` / `rolling`）与离线全程重建。
  - `fusion/`：隔离式 C++ 实验叠加源码（`adaptive.cpp`、`floor.cpp`、`sampling.cpp`、`loop_drain.py`、`overlap.hpp`、`refine.hpp`、`fusion.hpp`、`build.py`、`build.sh`、`test.cpp`、`README.md`）。
  - `protocol/stream.py`：Windows ↔ WSL TCP 二进制帧协议。
  - `timeline/` 与 `viewer.html` / `cloud_viewer.js` / `timeline_viewer.js`：本地交互式三维点云、轨迹、高度图与时间轴前端。
  - `restore_sdk.py`：按 `vendor/xtsdk_py/sources.json` 校验并恢复原厂 SDK 动态库。
  - 单元测试：`test_fusion_runtime.py`、`test_sender.py`、`test_full_rebuild.py`、`cloud/test_*.py`、`protocol/test_stream.py`、`timeline/test_state.cjs`。
- **`tools/offline/` — 离线绘图与位姿图审计**：
  - `plot_trajectory.py` / `test_plot_trajectory.py`：离线轨迹与高度图导出。
  - `audit_pose_graph.cpp` / `audit_pose_graph.sh` / `loop_support.cpp` / `loop_support.hpp`：GLIM CPU 原生位姿图逐边、末子图候选与批量 LM 离线审计工具。
- **`tools/tests/` — 顶层工具单元测试**（含 `test_calibrate_extrinsic_rot.py` 等，共 160 项测试）。

### 其他目录
- `config/`：`session.template.json`、`calibration/`（六面、Allan 与 `R_cal` 标定结果 JSON）、`glim_cpu/`（定型默认 GLIM CPU 配置，位姿图基线门控参数在 `config_global_mapping_pose_graph.json`）、`glim_cpu_legacy_noise/`（旧经验噪声备份）。
- `docs/`（总索引见 [`docs/README.md`](docs/README.md)）：
  - `docs/guides/`：`blind_checkpoint_capture_runbook.md`（盲测检查点采集手册）、`repository.md`、`tools.md`、`step1_3_runbook.md`、`h30_protocol.md`、`启动命令与参数说明.md`。
  - `docs/trials/`：`fusion_a_20261213/README.md`（A 模块改版与后端回环/门控排查）、`ablation_20261213/README.md`（83 次三因素消融）、`extrinsic_calibration_and_ablation_20261206.md`（14 套演进与外参精标）、`glim_ablation_20261206.md`、`bracket_indoor_loop_summary_20261205.md` 等。
  - `docs/design/`、`docs/calibration/`、`docs/progress/`：设计方案、早期标定记录与阶段汇总。
- `data/`、`results/`、`tmp/`、`xtlog/`：本地数据、运行产物、构建缓存（`tmp/fusion_native/`）与日志，由 `.gitignore` 忽略。
- `vendor/`、`reference/`、`XT-Toffuture-V2.11.6/`：原厂 SDK 包装、参考资料与上位机配置。

---

## 三、常用命令与运行环境

### 环境前提
- **Python 3.12（64-bit，推荐 Anaconda `D:\develop\anaconda3\python.exe`）**：包含 NumPy、SciPy、Matplotlib、pyserial 且匹配原厂 XT SDK 与 `tmp/offline_deps`（注意系统默认 `python` 若为 3.13 会缺少 `scipy` 及 `cp312` 扩展）。缺 SDK 库时运行 `python tools/live/restore_sdk.py`。
- **在线/离线 GLIM**：WSL `Ubuntu` + `bwrap` + 只读 ROS 2 Humble / GLIM CPU rootfs（默认 `/var/tmp/iire-glim-rootfs-c94b84fe0eb2`）。

### 常用命令（在仓库根目录 PowerShell 执行）
```powershell
# 1. 环境只读诊断
powershell -NoProfile -File .\tools\check_environment.ps1

# 2. 联合同步采集（使用 Python 3.12，设足 --duration 让程序自然结束）
& "D:\develop\anaconda3\python.exe" -u tools\capture_sync.py --duration 200 --imu-port COM5 --lidar-ip 192.168.0.101 --output-dir "data\202612XX_blind_loop1"

# 3. 受控 1x 桥接回放（16 号原版 A + refined 非对称门控示例）
& "D:\develop\anaconda3\python.exe" -u tools\live\run_realtime.py bridge-replay --capture "data\20261205_室内闭环测试3" --ablation-group 16 --a-mode legacy --loop-policy refined --loop-gate asymmetric --controlled-replay --fusion-seed 5490

# 4. 打开已有结果交互式三维网页
.\run_realtime.cmd serve --output "results\20261213_gate_b3_16_refined"

# 5. 运行全仓库 Python 单元测试（211 项，Python 3.12）
foreach ($d in 'tools/tests','tools/live','tools/live/cloud','tools/live/protocol','tools/offline') { & "D:\develop\anaconda3\python.exe" -m unittest discover -s $d -p "test_*.py" }

# 6. 离线审计 GLIM 原生位姿图（在 WSL 仓库根目录运行）
# bash tools/offline/audit_pose_graph.sh results/<实验>/<单次>/native_dump > tmp/pose_graph_audit/out.csv
```

---

## 四、Agent 开发与操作注意事项

1. **时间戳语义不可伪造**：`imu_index.csv` / `lidar_index.csv` 必须来自真实接收点记录，禁止用文件修改时间或标称帧率推造；USB 批量读取允许多个 IMU 帧共享相同主机接收时间。
2. **坐标变换只做一次**：保留原始采集文件不动；在点云读入处按记录模式（Car: `(x, y, -z)`，Camera 航空插头靠下: `(z, x, -y)`）只转换一次，再套用精标刚体外参 `T_lidar_imu`。
3. **禁止并发冲突**：在线解算固定使用 ROS domain `61` 与 `127.0.0.1:9876`，同一时刻只允许运行一个实例；停止运行可使用 `Ctrl+C` 或 `.\run_realtime.cmd stop --output "<结果目录>"`。
4. **不覆盖历史结果**：在线/回放结果输出至 `results/` 下新建目录，临时实验脚本与中间文件置于 `tmp/<日期>_<主题>/`；严禁修改只读 WSL rootfs。
5. **诚实标注验证边界**：吞吐/可视化/闭合差通过不等于全程绝对定位精度通过；在文档或汇报中必须区分“有调参历史的闭合测试”与“带中途检查点的独立盲测验收”。
