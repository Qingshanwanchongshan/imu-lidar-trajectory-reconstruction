# IMU–XT-M60 融合定位项目选型

检索与源码核对日期：2026-10-26。

本记录回答“下一步后端解算有哪些可复用或参考的项目”。依据当前仓库中的文档、实测样例，以及候选项目官方 README、配置和部分源码作出判断；没有安装候选系统，也没有在本实验完整数据上运行定位算法。下文的适配难度和优先级是工程判断，不是精度排名。

## 选型结论

- **优先验证完整系统：GLIM。** 它支持范围传感器与 IMU 融合，明确提供整帧/全局快门 LiDAR 模式，适合作为当前 Flash 点云的首个候选。
- **紧耦合算法与后续嵌入式参考：FAST-LIO2。** 可复用 IMU 状态传播、迭代误差状态滤波、点到平面约束和局部地图。源码已有整帧 XYZI 的 MARSIM 处理分支，可作为 Flash 适配参考。
- **自行实现、便于课程解释：高翔《自动驾驶中的 SLAM》配套代码 + small_gicp。** 前者提供惯导、ESKF、松耦合/紧耦合示例；后者提供现有 Python 数据链容易调用的配准组件。两者需要集成为本项目的解算器，不是现成的组合软件。
- **辅助参考：LIO-SAM 学习因子图与回环；LI-Init 研究外参和时间偏移初始化。** 两者均不应被当作当前数据的直接即插即用入口。

## 当前数据对选型的约束

| 项目 | 本地证据与影响 |
| --- | --- |
| 传感器 | H-30 IMU + XT-M60 Flash 激光雷达。按实际 3D 激光点云筛选 LIO；不是毫米波多普勒雷达里程计。 |
| 数据量与频率 | 完整记录的质量报告记载共同覆盖约 219.99 s、45,305 个有效 IMU 帧和 2,201 帧点云；IMU 约 200 Hz、LiDAR 约 10 Hz。IMU 总数包含共同覆盖之外的前后扩展段。 |
| 点云 | 实测 PCD 为 160×60 的组织点云，字段为 `x y z intensity`，XYZ 单位为米。没有逐点时间，也没有激光束 `ring` 字段；图像行索引不能直接等同于机械雷达的束号语义。 |
| IMU | 样例含 m/s² 加速度、rad/s 与 deg/s 两种角速度列，以及设备输出的欧拉角/四元数。接入 LIO 优先使用经核实的六轴原始量及正确单位；四元数不能直接视为位置观测。 |
| 时间 | 当前为 `host_receive_time_only`；IMU 没有设备采样时间，存在同一接收时刻的多帧。接收关联通过不等于采样同步通过。 |
| 外参 | README 记录两设备已经固定在一起，但 LiDAR–IMU 外参仍需核实。LiDAR 输出约定为 Z 前、X 左、Y 上。 |
| 标定 | 最新 README 明确 IMU 六面标定已完成，旧阶段文档仍保留“只完成 Z 两面”的历史描述。本副本未找到最终六面参数文件，接入时须取得最终参数，不应据旧文档安排重复标定。LiDAR 按最新决定使用厂家原始输出，不应用历史约 1.08523 的人工测距比例。 |
| 动态场景 | 场景注释记录有行人经过，但没有逐帧标签或经过时段。不能把所有点都当作稳定地图，也不能声称已经实现行人检测。 |
| 本副本范围 | 指定目录内的正式记录目录主要保存报告和清单；可读取的实测点云、连续解码样例位于 `data/samples/step3_motion04/`，只含最早 10 帧 LiDAR 及对应 IMU。完整原始记录不在此副本中。 |

依据：[项目现状](../README.md)、[联合采集说明](../calibration/step3_collection_20261026.md)、[质量报告](../progress/2026-11-19/assets/data_20261026/20261026_step3_motion04/aligned/quality.json)、[场景注释](../progress/2026-11-19/assets/data_20261026/20261026_step3_motion04/scene_annotations.json)（原始点云样例保留于本地 `data/`）。

## 候选项目与复用位置

### 1. GLIM：优先做完整系统验证

项目：[koide3/glim](https://github.com/koide3/glim)；ROS 2 接口：[koide3/glim_ros2](https://github.com/koide3/glim_ros2)。

官方说明支持机械旋转、非重复扫描、固态 LiDAR 和 RGB-D 等范围传感器，使用点云配准约束与因子图实现定位、建图。提供 CPU 与 GPU 的 LiDAR–IMU 里程计模块；GPU 不是使用 CPU 模块的必要条件。核心仓库为 MIT 许可，依赖许可另按各自项目查看。

**适合本项目的直接证据：** [config_sensors.json](https://github.com/koide3/glim/blob/master/config/config_sensors.json) 中有 `global_shutter_lidar`，其说明是将逐点相对时间置零并关闭逐点去畸变，同时 `ring_field` 可留空。这比依赖旋转扫描时序的默认处理链更接近现有整帧 XYZI 输入。

但 Flash 型号名称本身不足以证明每点完全同时曝光。应结合 M60 的 HDR/积分设置、厂家时序说明和帧时间含义核实整帧近似；在此之前，把该模式视为明确记录的建模假设，并用转动段检查误差。

可先阅读：

- [IMU 预积分](https://github.com/koide3/glim/blob/master/src/glim/common/imu_integration.cpp)。
- [CPU 里程计配置](https://github.com/koide3/glim/blob/master/config/config_odometry_cpu.json)：GICP/VGICP、滑窗、IMU 偏置等选项。
- [ROS 2 数据入口](https://github.com/koide3/glim_ros2/blob/master/src/glim_ros/glim_ros.cpp)。

**接入工作：** 将 PCD 和 IMU CSV 转为同一时间轴上的 `PointCloud2`、`sensor_msgs/Imu` 或 rosbag2；配置坐标、外参、噪声和整帧模式。官方部署主要面向 Ubuntu 22.04/24.04，可选 CPU 路线；当前 Windows 环境宜先将采集与离线解算分开验证，不假定需要重写现有采集器。

来源：[官方介绍](https://github.com/koide3/glim)、[参数说明](https://koide3.github.io/glim/parameters.html)、[安装说明](https://koide3.github.io/glim/installation.html)。

### 2. FAST-LIO2：紧耦合 LIO 的核心参考

项目：[hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO)。FAST-LIO2 位于这一仓库中。

核心方法是 IMU 传播 + 迭代误差状态滤波 + 原始点云到地图的几何约束，不要求沿用 LOAM 的边缘/平面特征提取。官方支持多种扫描方式、外置 IMU，并给出 ARM 平台使用说明。仓库为 GPLv2 许可。

最值得复用或阅读的部分：

- [IMU_Processing.hpp](https://github.com/hku-mars/FAST_LIO/blob/main/src/IMU_Processing.hpp)：重力/零偏初始化、IMU 传播、点云去畸变。
- [laserMapping.cpp](https://github.com/hku-mars/FAST_LIO/blob/main/src/laserMapping.cpp)：数据关联、局部地图、点到平面残差及滤波更新。
- [preprocess.cpp](https://github.com/hku-mars/FAST_LIO/blob/main/src/preprocess.cpp)：各类点云输入的转换。
- [IKFoM](https://github.com/hku-mars/IKFoM)：流形上的迭代卡尔曼滤波工具箱，适合进一步研究滤波器实现。

**针对现有数据的关键发现：** `Preprocess::sim_handler` 接收普通 XYZI，将逐点时间偏移置零；同步与 IMU 处理代码对 `MARSIM` 另有分支，以帧时间处理并跳过逐点去畸变。因此可以参考这个已有路径定义 M60 的整帧输入模式，不必伪造旋转雷达的点时间。

这仍是源码适配线索，不代表仓库已经支持 M60。需要核实帧时刻语义、有效点过滤、外参、初始化、重复接收时间和跨帧 IMU 边界；不要直接把 M60 宣称为 MARSIM 仿真传感器。普通 Velodyne 缺时间分支会按方位角推导扫描时序，不适合直接套在 Flash 图像点云上。

**定位：** 如果希望紧扣“IMU 姿态更新、航位推算、雷达环境约束修正”进行算法实现和后续移植，它是很好的主参考；当前完整系统验证可与 GLIM 并列准备，但不能声称改 topic 名即可运行。

来源：[官方 README](https://github.com/hku-mars/FAST_LIO)、[FAST-LIO2 论文](https://arxiv.org/abs/2107.06829)、上述源码、[许可证](https://github.com/hku-mars/FAST_LIO/blob/main/LICENSE)。

### 3. 高翔《自动驾驶中的 SLAM》配套代码：课程实现最便于拆解

项目：[gaoxiang12/slam_in_autonomous_driving](https://github.com/gaoxiang12/slam_in_autonomous_driving)。

该项目将惯导、误差状态滤波、配准、松耦合 LIO、紧耦合 LIO 和图优化按章节组织，适合把每个环节写入课程报告，并做分模块实验。

建议重点阅读：

| 模块 | 源码入口 | 对应本项目工作 |
| --- | --- | --- |
| 惯导积分 | [src/ch3/imu_integration.h](https://github.com/gaoxiang12/slam_in_autonomous_driving/blob/master/src/ch3/imu_integration.h) | 姿态、速度和位置递推；建立纯 IMU 对照。 |
| 静态初始化 | [src/ch3/static_imu_init.cc](https://github.com/gaoxiang12/slam_in_autonomous_driving/blob/master/src/ch3/static_imu_init.cc) | 初始重力、陀螺仪零偏与噪声估计。 |
| ESKF | [src/ch3/eskf.hpp](https://github.com/gaoxiang12/slam_in_autonomous_driving/blob/master/src/ch3/eskf.hpp) | `Predict` 与 `ObserveSE3`；姿态、速度、位置、偏置等状态更新。 |
| 松耦合 LIO | [src/ch7/loosely_coupled_lio/loosely_lio.cc](https://github.com/gaoxiang12/slam_in_autonomous_driving/blob/master/src/ch7/loosely_coupled_lio/loosely_lio.cc) | 用惯导预测配准初值，再用点云里程计位姿校正 ESKF。 |
| 紧耦合 LIO | [src/ch8/lio-iekf/lio_iekf.cc](https://github.com/gaoxiang12/slam_in_autonomous_driving/blob/master/src/ch8/lio-iekf/lio_iekf.cc) | 将点云残差和雅可比直接纳入迭代滤波。 |

**适配判断：** 先参考第 3 章和第 7 章形成可解释的基线，再研究第 8 章。现有示例中的消息同步、逐点去畸变、NDT/体素参数和固定观测噪声仍需按本实验改写或验证，不能原样搬来作为 M60 的精度保证。代码为 C++，原工程主要使用 Ubuntu/ROS；抽取算法或移植到 Python 是额外工程工作。

截至本次查看，仓库根目录未见独立 LICENSE 文件；README 公开了配套代码，但不应自行将其标注为 MIT/BSD/GPL。直接复制发布前应进一步核实适用许可；目前可优先用于算法阅读和参考。

来源：[官方 readme](https://github.com/gaoxiang12/slam_in_autonomous_driving/blob/master/readme.md)及上述源码。

### 4. small_gicp：当前 Python 数据链可复用的配准组件

项目：[koide3/small_gicp](https://github.com/koide3/small_gicp)。

提供 ICP、点到平面 ICP、GICP、VGICP 等配准算法，有 C++ 接口和 Python 绑定，官方列出 Linux、Windows、macOS 的 Python 使用方式，采用 MIT 许可。可以从现有 PCD 读出有效 XYZ，以下一帧到局部地图的配准作为雷达约束，不必为了配准而补造 `ring` 或逐点时间。

**适用方式：** 用它建立 LiDAR-only 配准对照，再研究用 IMU 预测提供初值、将配准结果作为 ESKF 观测。它本身不负责惯导传播、偏置估计、时间关联、回环或动态目标跟踪；“small_gicp + ESKF”需要自行集成。

用预测位姿初始化的配准结果与惯导之间可能有相关性，松耦合基线应记录这一近似，不能把配准优化 Hessian 简单当作已标定的独立位姿协方差。

来源：[官方 README 与 Python 示例](https://github.com/koide3/small_gicp#usage-python-basic_registrationpy)。

### 5. LIO-SAM：用于因子图、IMU 预积分和回环参考

项目：[TixiaoShan/LIO-SAM](https://github.com/TixiaoShan/LIO-SAM)。采用 BSD 3-Clause 许可。

它将 LiDAR 里程计、IMU 预积分、回环和可选 GPS 约束组织到因子图中，适合研究长程一致性、回环前后的轨迹变化和后端优化。

**当前不优先整套接入的原因：** 原版 README 对点时间、`ring` 和 IMU 姿态输入有具体要求，主要处理机械雷达，并说明固态适配测试有限。H-30 虽输出姿态，仍需核实坐标和定义；当前更直接的障碍是 M60 点云格式和扫描模型。不能将 160×60 图像按名称配置为“60 线机械雷达”就认为适配完成。

可参考 [imuPreintegration.cpp](https://github.com/TixiaoShan/LIO-SAM/blob/master/src/imuPreintegration.cpp) 和 [mapOptmization.cpp](https://github.com/TixiaoShan/LIO-SAM/blob/master/src/mapOptmization.cpp)，待局部 LIO 稳定后再考虑加入回环优化。

来源：[官方数据准备要求](https://github.com/TixiaoShan/LIO-SAM#prepare-lidar-data)、[许可证](https://github.com/TixiaoShan/LIO-SAM/blob/master/LICENSE)。

### 6. LI-Init：外参与时间偏移的辅助项目

项目：[hku-mars/LiDAR_IMU_Init](https://github.com/hku-mars/LiDAR_IMU_Init)。官方说明可估计 LiDAR–IMU 时间偏移、外参、重力和 IMU 偏置，并与 FAST-LIO2 衔接；采用 GPLv2 许可。

它对应本项目尚需核实的外参和时间问题，但也需要点云适配和足够的运动激励。当前记录主要为短距离往返与左右转动，不能预先保证能识别全部外参自由度。软件估计一个时间偏移，也不能消除任意串口/网络接收抖动或证明硬件同步已经完成。

**定位：** 完成基础点云里程计后用于辅助标定与交叉验证；是否需要补采多轴运动，应根据可观性和实际估计结果判断。

来源：[官方说明及运行条件](https://github.com/hku-mars/LiDAR_IMU_Init)。

## 暂不优先：Point-LIO

[hku-mars/Point-LIO](https://github.com/hku-mars/Point-LIO) 针对逐点处理、高频输出、激烈运动及 IMU 饱和等问题有特点。官方明确指出逐点时间对其处理机制很重要。现有 10 Hz 整帧 Flash 数据没有逐点采样时间，其优势不容易直接发挥，因此不列为第一版的主路线。这不是算法性能差的判断。

## 下一步验证应解决什么

1. **取得输入全量与最终参数。** 确认完整 PCD/NPZ、连续 IMU CSV 与最终六面标定文件的位置，保留原始数据；先核实坐标和外参方向。
2. **验证时间模型。** 保留主机接收时刻的真实语义，处理重复 IMU 接收时间；如另建采样时间估计，单独存储模型与误差，不能修改原始时间或靠每帧加 1 ns 掩盖批量接收。纯常数时间偏移模型也需用运动段验证。
3. **核实整帧近似。** 确认 M60 曝光/HDR 与帧时间定义，再决定 GLIM 的全局快门模式或 FAST-LIO 的整帧适配方式。不要按图像行列虚构机械扫描时序。
4. **先做可比较的解算。** 至少比较纯 IMU、纯 LiDAR、融合三条轨迹；按真实静止/往返/转动区间检查漂移、配准失败和偏置变化。真实静止证据可用于零速更新，不能仅凭指令时间把正在手持运动的数据设为静止。
5. **检查环境约束是否充分。** 若视野主要是一面平墙，沿墙平移及绕法线旋转等方向可能缺乏几何约束；换算法不能凭空补足。检查多平面/角点、视野重叠和动态点的影响；在自身运动补偿后屏蔽或降权可疑动态点。
6. **区分结果与精度。** 没有真值时，可报告静止漂移、复访一致性、点云残差和配准有效率，但它们不能直接替代定位绝对精度。若操作者没有确认回到同一点，不把起终点差称为真实闭环误差；算法强制闭环后的重合也不是独立精度证明。

建议先用 **GLIM 验证现有数据能否形成稳定融合轨迹**，同时以 **高翔代码 + small_gicp** 作为课程实现的参考，待基础结果明确后再决定是否投入 FAST-LIO2 的专用适配。以上顺序是依据当前数据条件给出的建议，尚待本实验数据验证。
