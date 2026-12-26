# 11 月 16 日联合采集回放材料

三组材料按原始采集编号归档。GLIM 桥接回放采用临时外参和时间偏移。截图显示对应回放最后一次保存的累计点云，并叠加该时刻的估计轨迹。

| 采集编号 | 雷达帧 / IMU 样本 | 位姿 / 时长 | 图件 |
| --- | --- | --- | --- |
| [`20261116_212748_sync_e46b58f7`](20261116_212748_sync_e46b58f7/) | 1,680 / 34,602 | 1,649 / 164.95 s | [俯视](20261116_212748_sync_e46b58f7/figures/trajectory_xy.png) · [三维](20261116_212748_sync_e46b58f7/figures/trajectory_3d.png) · [高度](20261116_212748_sync_e46b58f7/figures/height_time.png) · [点云](20261116_212748_sync_e46b58f7/figures/pointcloud_view.png) |
| [`20261116_213628_sync_f3a7c239`](20261116_213628_sync_f3a7c239/) | 1,722 / 35,436 | 1,691 / 169.09 s | [俯视](20261116_213628_sync_f3a7c239/figures/trajectory_xy.png) · [三维](20261116_213628_sync_f3a7c239/figures/trajectory_3d.png) · [高度](20261116_213628_sync_f3a7c239/figures/height_time.png) · [点云](20261116_213628_sync_f3a7c239/figures/pointcloud_view.png) |
| [`20261116_222251_sync_fec9eb63`](20261116_222251_sync_fec9eb63/) | 1,189 / 24,959 | 1,157 / 115.82 s | [俯视](20261116_222251_sync_fec9eb63/figures/trajectory_xy.png) · [三维](20261116_222251_sync_fec9eb63/figures/trajectory_3d.png) · [高度](20261116_222251_sync_fec9eb63/figures/height_time.png) · [点云](20261116_222251_sync_fec9eb63/figures/pointcloud_view.png) |

- **212748。** 最终点云含 478,219 个体素代表点，点云记录比轨迹早 4.94 秒结束。[点云状态](20261116_212748_sync_e46b58f7/cloud_status.json) · [位姿统计](20261116_212748_sync_e46b58f7/summary.json)
- **213628。** 最终点云含 405,882 个体素代表点，点云记录比轨迹早 4.79 秒结束。[点云状态](20261116_213628_sync_f3a7c239/cloud_status.json) · [位姿统计](20261116_213628_sync_f3a7c239/summary.json)
- **222251。** 最终点云含 249,211 个体素代表点，点云与轨迹末帧时间一致。原始 IMU 校验记录了一次帧计数跳变，原因待核实。[点云状态](20261116_222251_sync_fec9eb63/cloud_status.json) · [IMU 校验](20261116_222251_sync_fec9eb63/capture/imu/validation.json)

每组还附有 `cloud_display.ply`、完整的估计轨迹 CSV 和 TUM 文本、时钟映射、运行统计、输入计数核查及 GLIM 日志。下载 `figures/trajectory.html` 后可在浏览器中离线查看三维轨迹。

`capture/` 内包括全量 IMU 解码 CSV、IMU 和雷达索引、按主机接收时间生成的关联表及质量记录。索引中引用的逐帧 PCD、Xbin、NPZ 和 IMU 原始字节文件保存在实验电脑。三组回放的输入计数已核对，定位精度仍待独立验收。
