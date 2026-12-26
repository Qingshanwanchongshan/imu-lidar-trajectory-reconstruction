# GLIM CPU 融合实验模块

对应[三因素消融设计与排期](../../../docs/design/ablation_20261212/README.md)。在仓库根目录运行。所有实验串行，共用 ROS domain 61。省略实验选项即走原镜像和原参数。

## 启动

```powershell
# 同一段支架 3，分别跑基线与全开组。移除 --seconds 36 即回放完整记录。
.\run_realtime.cmd bridge-replay --capture "data\20261205_室内闭环测试3" --ablation-group 15 --seconds 36
.\run_realtime.cmd bridge-replay --capture "data\20261205_室内闭环测试3" --ablation-group 22 --seconds 36

# 自定义参数时，只开 A 和 C
.\run_realtime.cmd bridge-replay --capture "data\20261205_室内闭环测试1" --fusion-modules AC --timestamp-mode device_rebuilt --imu-time-offset-ms 95 --min-intensity 5 --imu-calibration config\calibration\h30_six_face_20261206.json --enable-global-mapping
```

| 组号 | 15 | 16 | 17 | 18 | 19 | 20 | 21 | 22 |
|---|---|---|---|---|---|---|---|---|
| 模块 | 全关 | A | B | C | AB | AC | BC | ABC |

- `--ablation-group` 仅用于默认配置的 bridge-replay。自动设定设备时间重建、IMU +95 ms、强度 5、六面文件和全局建图，覆盖对应命令行值。15 号与其他组共用同一实验库，三个模块均关闭。主楼 3 压力测试另加 `--recover-lidar-tail`。主楼 1、2 不在本轮排期内。
- `--fusion-modules` 与组号互斥，允许 bridge-replay 和 live，自行指定标定、门控等参数。live 仍使用主机接收时间，尚未验证真机。模块需要 CPU GICP，C 依赖原随机网格采样器。
- `--fusion-seed` 默认为 5489，控制预处理、局部地图采样和新增模块的随机序列。同轮所有组取相同种子，跨轮可用 5489、5490、5491。ROS 调度和其他线程仍可导致不同结果。

## 2026-12-13 新增对照选项

[完整对照及局限](../../../docs/trials/fusion_a_20261213/README.md)。原 15–22 号含义不变。新对照需连同模式、后端策略和种子一起记录。以下示例使用完整长走廊数据，输出至新的结果目录。

~~~powershell
.\run_realtime.cmd bridge-replay --capture "data\20261205_室内闭环测试3" --ablation-group 16 --a-mode selective --loop-policy refined --controlled-replay --fusion-seed 5490
~~~

- `--controlled-replay` 只用于编号回放。仅网格随机采样固定为 1 线程。两种传感器按相同的整数秒平移到 ROS 时间轴，延迟按首包实际到达时刻修正。保留原始间隔和相位，不改采集文件。未指定时仍按原方式映射时间并行采样。该选项不能消除异步回环顺序差异。
- `--a-mode legacy` 为原版。`vertical` 仅削弱重力方向的平移权重。将世界竖直单位向量变换至当前 IMU 局部坐标，以其在六个特征方向投影的平方对 `max(0, 1 − r/0.006)` 加权求和得到不足量 D，其中 r 为特征值相对最大特征值的比值。权重损失为 `clip((D−0.10)/0.90, 0, 0.65)`。`selective` 保留六维方向，r ≤ 0.003 时倍率为 0.35，r ≥ 0.0045 时倍率为 1，中间用三次平滑插值。新模式必须启用 A。`fusion_A.csv` 的 `up_gain` 为竖直平移方向的信息倍率。
- `--loop-policy original` 为原版。其他选项只用于默认 CPU 位姿图配置的编号回放，按下表逐级增加处理。`verified`/`refined` 另支持 `--loop-gate {asymmetric,strict}`（默认 `asymmetric`：双向 20 cm 覆盖率满足 `max ≥ 0.40` 且 `min ≥ 0.15`，兼顾大小子图不对称重叠并保留双向底线；`strict` 保留旧版强对称 `min ≥ 0.35` 以便复现）。保存时等待超时或精调失败会在 `fusion_summary.json` 中记为失败。后台队列仍沿用 GLIM 的容量限制，等待无法找回已被上游丢弃的候选。

| 回环策略 | 新增处理 | 诊断文件 |
|---|---|---|
| `drain` | 最终保存前向检测线程提交完成标记，等它处理完已入队和线程内部缓存的候选，再收取结果，最长等 60 秒 | `loop_wait.csv` |
| `verified` | 原 GICP 检查通过后，对子图完整点云按拟合变换做双向 20 cm 最近邻检查，按 `--loop-gate`（默认 `asymmetric`：`max ≥ 40%` 且 `min ≥ 15%`；`strict`：两向各 ≥ 35%）判定是否接纳 | `loop_overlap.csv` |
| `refined` | 对接纳的位姿图使用 LM 批量精调，保留原鲁棒核，以首个子图的当前位姿固定坐标系。只更新导出的全局结果，不反馈给在线里程计 | `loop_refinement.csv`、`native_dump/values_isam.bin` |

精调保留原始增量解 `values_isam.bin`，导出的 `values.bin`、`traj_imu.txt` 和各子图世界原点对应精调后的状态。没有施加起终点重合约束。`odom_imu.txt` 保留原前端位姿。完整审计工具在 WSL 的仓库根目录运行，结果写入新文件。

~~~bash
mkdir -p tmp/pose_graph_audit
set -o noclobber
bash tools/offline/audit_pose_graph.sh results/20261213_controlled83/F051/native_dump > tmp/pose_graph_audit/F051.csv
~~~

审计工具针对本项目 CPU 位姿图参数，读取可信本地的原生图、位姿与各子图点云。候选复算假设相邻子图里程累计 ≥5 m、当前距离 ≤5 m、末子图最多 10000 点、GICP 对应点上限 1 m、内点率 ≥35%。更换参数或后端后不宜直接套用。批量重算和逐边剔除仅用于诊断，详见报告。

## 构建与隔离

首次启用时，[启动适配器](../fusion_runtime.py)调用 WSL Ubuntu 的 [build.sh](build.sh)。[build.py](build.py)在只读 rootfs 中校验 GLIM 2262aafa2369 的前端源文件和按需启用的位姿图源文件，复用镜像的编译参数和其他目标文件，在临时目录生成插入调用后的源文件。链接及 [C++ 合成检查](test.cpp)通过才会缓存至仓库 `tmp/fusion_native/<build_key>/`。实验库复制到每次结果的 `code/libglim.so`，仅在对应 bwrap 进程内挂载。不会重写 WSL 安装文件。

当前构建依赖本机镜像中的完整 GLIM 工作区、GTSAM、gtsam_points、CMake 构建产物和 C++17 编译器。缓存键包含源码、发行版名、rootfs 路径、采样控制、回环策略和门控模式。在原路径原地更换镜像后须清理对应构建缓存或改用新 rootfs 路径。

## 实际算法

**A · [方向降权](adaptive.cpp)**　原 CPU 前端先完成单帧到局部地图的 GICP，再把相对位姿和绝对位姿两项交给固定滞后平滑器。对收敛位置的纯匹配项重新线性化，按 Pose3 的旋转、平移局部坐标分解 6×6 Hessian，特征长度取 1 m。信息倍率为 `clip(λᵢ / λmax / 0.01, 0.2, 1)`。对两项原始 1000 倍单位信息阵使用同一方向权重，梯度和 Hessian 由 GTSAM 一起白化。无效矩阵回退原权重。不会改动 GICP 内部迭代、地图插入姿态或 IMU 噪声。连续降权只告警，不强制重置。

**B · [地面一致性](floor.cpp)**　通过 GLIM 的 keep_raw_points 取得 C 之前的输入，独立进行距离过滤和外参变换。沿预测重力方向向下超过 0.6 m 的候选参与 96 次 RANSAC。初筛法向偏差 ≤10°，残差 <3 cm，至少 80 个内点。最小二乘细化后限制 ≤5°，双轴跨度均 ≥0.5 m，检查下方是否还有大量点。连续 3 帧通过后对平面质心的世界高度施加单个 Huber 软因子（σ=6 cm，阈值 1.5）。参考值来自本段第一帧预测的平面高度。缺测、时间间隔超过 0.25 s 或高度突变超过 15 cm 时解除关联，重新预热。桌面与地面仍可能混淆，缓坡也可能通过门控。该实现不提供楼层语义或全程绝对高度。

**C · [法向均衡采样](sampling.cpp)**　保留原始随机网格采样的 K 个点作为起始集。在完整云上并行做 12 近邻协方差分析，使用最近 0.5 s 内可用的前端重力方向，初始化或过期时用外参换算的名义向上方向。按 20°、70° 两个边界分组，三类各预留最多 15% 的 K。仅从超额组或无效类替换，剩余名额保留原采样结果。若 K 已覆盖整帧，不计算法向、不替换，分类计数记零。点数守恒发生在距离过滤和统计去噪之前。输出点数可能随后变化。

## 核查结果

- `session.json` 记录实际预设、种子和库哈希。`input_verification.json` 核对发送与 ROS 监听计数。结束后 `fusion_summary.json` 汇总模块参与帧数、连续降权、采样替换、预算异常、输入包 SHA-256 与告警。通过检查只代表处理链与日志符合预期。
- `fusion_A.csv` 列出六个归一化特征值、最弱方向和连续触发数。`fusion_B.csv` 记录候选状态、内点、倾角及预测残差。A、B 从首个位姿之后开始记录。`fusion_C.csv` 与 `fusion_filtered.csv` 记录每帧采样前后分类、耗时、姿态时延及最终保留量。
- 正式试验按排期逐次运行。短回放的时长从第一条传感器消息算起，包含雷达启动前的 IMU 和约 3 秒初始化。单次短回放不能评价闭合精度。

## 2026-12-13 短回放验证

支架 3 开头 36 s，种子 5489。最终构建两次回放的实验库和已发送输入包分别做 SHA-256 比对，均一致。两次均完成全局图保存和输入核对。前端与全局轨迹各有 282 行，数值有限、时间递增，无重复或倒退里程计，无 IMU 预测不佳告警。输出频率均约 10 Hz。

| 组号 | 雷达 / IMU | 位姿 | 端到端 P50 / P95（ms） | ROS 处理 P50（ms） |
|---|---:|---:|---:|---:|
| 15 | 312 / 7,200 | 282 | 33.50 / 45.32 | 15.50 |
| 22 | 312 / 7,200 | 282 | 36.40 / 55.65 | 21.23 |

- A 的 281 个匹配帧均有降权。分别有 26、205、50 帧对 1、2、3 个方向降权。未出现无效矩阵。0.01 分界在该片段下触发频繁，应使用独立标定场景再判断选择性，未按本次结果改动阈值。
- B 添加了 160 次平面因子。C 在 312 帧中改变了 81 帧，累计替换 3,705 个样本，采样预算偏差为零，单帧耗时中位数 4.03 ms。并行与串行在合成检查中选点顺序一致。
- 本次端到端 P95 增加约 22.8%，高于预设的 10% 目标。两组仅各跑一次短片段，不能作为三条路线的正式筛选结论。后续已完成[83 次受控回放](../../../docs/trials/ablation_20261213/README.md)，仍待真机精度验收。

本机结果为仓库 `results/20261213_check_15/` 和 `results/20261213_check_22/`。它们不占用正式排期的运行编号。
