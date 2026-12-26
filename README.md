# IMU 与面阵激光雷达的室内融合定位与轨迹重构

本项目使用 MEMS IMU 和面阵激光雷达进行室内二维定位，利用闭环采集实验对比轨迹解算结果。

- [完整程序源码及运行说明](完整程序源码/README.md)
- [实验报告](基于IMU与面阵激光雷达的室内融合定位与轨迹重构_实验报告.pdf)
- 下载 [轨迹重构演示文档](轨迹重构演示文档.html) 后在浏览器打开。
- [解算轨迹视频](解算轨迹视频) · [更多解算结果](更多解算结果) · [硬件支架与配图素材](硬件支架与配图素材)

## 实验数据

[下载原始传感器数据](https://github.com/Qingshanwanchongshan/imu-lidar-trajectory-reconstruction/releases/tag/data-v1)

数据按四次采集实验独立打包。第 1、3 组分别有 11、16 个独立 ZIP，请下载所选组的全部分包，逐个解压到同一项目根目录并合并同名文件夹。第 2、4 组各下载一个 ZIP 即可。

| 压缩包 | 采集场景 |
| --- | --- |
| sensor-data-1-part01.zip 至 part11.zip | 12 月 5 日室内闭环测试 1 |
| sensor-data-2.zip | 12 月 5 日室内闭环测试 2 |
| sensor-data-3-part01.zip 至 part16.zip | 12 月 5 日室内闭环测试 3 |
| sensor-data-4.zip | 12 月 8 日主楼室内闭环测试 3 |
