# 文档总索引（`docs/`）

本目录按主题将项目文档划分为 5 个子目录，方便按需查阅：

## 1. 阶段进度与当前状态（`progress/`）
- [2026-12-13 A 模块优化与后端回环排查报告](trials/fusion_a_20261213/README.md)（**最新实验进展**）
- [2026-11-30 项目当前情况与时间戳对齐验证总结](progress/status_20261130.md)
- [2026-11-19 阶段进度报告与实验素材](progress/2026-11-19/README.md)

## 2. 使用指南与规范手册（`guides/`）
- [带中途检查点的室内闭环盲测路线采集手册](guides/blind_checkpoint_capture_runbook.md)（**新路线补采与真值打卡指南**）
- [仓库内容与依赖恢复说明](guides/repository.md)
- [启动命令与参数说明](guides/启动命令与参数说明.md)
- [Step 1–3 硬件集成与采集操作手册](guides/step1_3_runbook.md)
- [离线工具与 CSV 格式说明](guides/tools.md)
- [WHEELTEC H-30 串口协议说明](guides/h30_protocol.md)

## 3. 传感器验证、标定与同步（`calibration/`）
- [2026-11-27 激光雷达与 IMU 坐标轴实测报告](calibration/lidar_imu_axis_validation_20261127.md)
- [2026-10-26 Step 3 联合同步采集记录](calibration/step3_collection_20261026.md)
- [2026-10-26 H-30 IMU 验证记录](calibration/h30_validation_20261026.md)
- [2026-10-26 IMU 标定阶段记录](calibration/imu_calibration_progress_20261026.md)
- [2026-10-26 XT-M60 雷达排查记录](calibration/lidar_troubleshooting_20261026.md)
- [2026-10-26 雷达测距检查与标定阶段记录](calibration/lidar_calibration_progress_20261026.md)

## 4. 技术选型、算法分析与改进方案（`design/`）
- [2026-12-12 三因素消融实验设计与排期](design/ablation_20261212/README.md)（15–22 号，支架三路线正式比较，主楼 3 单列）
- [2026-12-12 融合方案复核与下一轮消融设计](design/fusion_review_20261212.md)（10 号方案、主楼回放差异与高度约束）
- [2026-11-28 融合算法分析、开源借鉴与改进方案](design/fusion_algorithm_analysis_and_roadmap_20261128.md)
- [2026-10-26 后端开源项目选型调研](design/backend_project_survey_20261026.md)

## 5. 离线/在线试跑与可视化记录（`trials/`）
- [2026-12-13 A 模块优化与回环排查](trials/fusion_a_20261213/README.md)（方向降权、回环线程和位姿图复算）
- [2026-12-13 三因素融合消融实验报告](trials/ablation_20261213/README.md)（83 次有效回放，保留 15 号基线，优先复查 16 号水平闭合）
- [2026-12-06 XT-M60 + H30 全链路标定、旋转外参精标与 14 套 GLIM 方案演进测评总报告](trials/extrinsic_calibration_and_ablation_20261206.md)（**最新定型默认配置，含全部 14 套演进轨迹图**）
- [2026-12-06 GLIM 单变量改进、联合方案与 WT-1 标定消融串行评测总报告](trials/glim_ablation_20261206.md)（前期 8 套消融归档）
- [2026-12-05 支架室内闭环测试数据整理、融合效果与问题总结](trials/bracket_indoor_loop_summary_20261205.md)
- [2026-12-04 无支架试采数据融合效果汇总与复核索引](trials/bracketless_fusion_summary_20261204.md)
- [2026-11-16 全程 10 cm 体素点云重建记录](trials/full_cloud_20261116.md)
- [2026-11-10 在线历史时间轴试跑记录](trials/live_timeline_20261110.md)
- [2026-11-10 在线三维点云试跑记录](trials/online_pointcloud_trial_20261110.md)
- [2026-11-10 在线 GLIM 试跑记录](trials/online_glim_trial_20261110.md)
- [离线 GLIM 试跑记录](trials/offline_glim_trial.md)
