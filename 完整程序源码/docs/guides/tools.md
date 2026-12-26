# 标定与时间戳工具使用说明

项目已有 H-30 只读串口采集与离线解码工具，以及标定和时间戳审查工具。现已增加 `capture_sync.cmd`、`capture_sync.py`、`imu_receiver.py`、`xt_m60.py` 和 `align_sensors.py`，通过原厂 SDK 联合采集并按共同 Windows QPC 接收时间关联，详见 [Step 3 采集说明](../calibration/step3_collection_20261026.md)。软件关联不等于硬件采样同步。新联合采集入口要求 Windows 64 位 Python 3.12 和 NumPy；下述原有离线标准库工具仍兼容 Python 3.10 以上。

以下命令在 `D:\IIRE` 运行，使用 Python 3.10 或以上。输出目录需先建立；已有输出默认保护，确认需要替换时才添加 `--force`。

## 电脑设备识别

```powershell
powershell -NoProfile -File .\tools\check_environment.ps1
```

报告保存到 `data/diagnostics/`，包括串口、物理网卡、IPv4、USB 设备和相关进程。该命令只读取设备状态并保存 JSON，不打开串口、不设置 IP、不发送传感器命令、不修改防火墙。蓝牙串口出现不代表 IMU 已连接。

## IMU 六面标定

先完成下文的 H-30 采集与解码。解码 CSV 保留接收块时间，同块多帧会重复，不能未经处理直接作为本标定命令要求的严格递增 `t_s`；六面采集还须记录面标签、去除换面段，并明确样本时间或透明记录选样方法。

CSV 表头：

```csv
face,t_s,ax_m_s2,ay_m_s2,az_m_s2,gx_rad_s,gy_rad_s,gz_rad_s
```

- `face` 只允许 `+x,-x,+y,-y,+z,-z`。它描述静止时**比力的方向**，例如 `+x` 表示该姿态应测得 x 轴约 `+g`。应先核对厂家轴定义与比力正负约定，再贴标签。
- 加速度单位为 m/s²，角速度为 rad/s。若原始值以 g、°/s 或整数计数表示，必须按厂家协议显式换算，保留换算记录。数据本身无法可靠识别错误单位。
- `t_s` 为秒，每个面的静态段内严格递增，可从各段零点起算。去除换面动作、放置后尚未稳定的片段，不能用低通滤波隐藏运动。
- 每面至少 20 个样本、跨度至少 1 秒是程序的最低输入检查。现场建议每面保持 20–30 秒，并留独立验证数据；建议时长不是课程硬指标。
- 输入必须是保留重力的原始加速度或比力，不能使用厂家已扣除重力的线加速度输出。

```powershell
python .\tools\calibrate.py imu-six-face --input .\data\run01\calibration\imu_six_face.csv --output .\data\run01\calibration\imu_fit.json
```

默认重力大小为标准重力 `9.80665 m/s²`，可通过 `--gravity` 指定已知当地值。模型为：

```text
measured_i = scale_i * specific_force_i + bias_i
specific_force_i = (measured_i - bias_i) / scale_i
angular_rate_i = measured_gyro_i - gyro_bias_i
```

校正后静止加速度模长仍约为 g。工具估计加速度计每轴偏置和比例、静态陀螺仪零偏；不估计轴间不正交、温漂、陀螺仪比例、外参或时间偏移。静态均值不能证明陀螺仪比例准确，需已知转角/转台参考实验。

程序用每面向量标准差检查稳定性，默认加速度为 `0.15 m/s²`、角速度为 `0.01 rad/s`，校正后均值方向误差上限为 `0.15g`，还检查面间陀螺仪均值差。这些是初始工程筛查值，不是 H-30 精度规格或老师的验收阈值。低波动不能单独证明设备静止。

JSON 的 `offline_fit_passed` 仅表示拟合及输入检查通过。请用未参与拟合的数据验证校正前后误差，不能据此填写“Step 2 完成”。

## 雷达距离标定

CSV 表头：

```csv
target_m,measured_m
```

两列均为从同一约定原点到靶面的**法向距离**，单位米。建议使用固定材质的平面靶，中心 ROI 接近正入射，记录目标平面法线、雷达输出坐标与测距基准。卷尺到外壳的距离不能未经原点偏移修正直接作为真值。单点斜距需投影到相同法向后才能比较。

```powershell
python .\tools\calibrate.py lidar-range --input .\data\run01\calibration\lidar_range.csv --output .\data\run01\calibration\lidar_fit.json
```

程序最少需要两个不同真值距离。现场建议至少三个拟合距离，每处多帧重复，并额外保留独立验证距离。输入模型和校正公式：

```text
measured_m = scale * target_m + bias_m
corrected_m = (measured_m - bias_m) / scale
```

输出包含拟合数据上的校正前后 RMSE 和已标定距离区间；RMSE 不代表独立精度。更换材质、角度、曝光、滤波或环境后要重新验证。该模型只描述本实验的法向距离，不能把偏置分别从所有 XYZ 坐标减去，也不能未经验证作为全部离轴光线的径向误差校正。

## 仅有短尺时：雷达局部位移标定

本轮现场条件和摆放方法见 [阶段记录](../calibration/lidar_calibration_progress_20261026.md)。绝对墙距或光学原点未知时，不要将外壳到墙的估算值填入 `target_m`。使用相对位移工具：

```csv
displacement_m,measured_m,run_id,source_pcd,roi_note
```

`displacement_m` 为从初始位置沿墙法线**远离墙**的有符号位移，初始为 0；`measured_m` 为同一墙面 ROI 的逐帧法向距离，单位米。其余列用于保留人工来源记录。至少需要 3 个位移组（含 0），每组至少 2 帧；这是工具最低检查，正式实验需更多稳定帧和独立验证。

```powershell
python .\tools\calibrate_lidar_relative.py --input .\data\20261026_lidar_calibration_01\calibration\relative_range.csv --output .\data\20261026_lidar_calibration_01\calibration\relative_fit.json
```

模型为 `measured_m = scale * displacement_m + baseline_measured_intercept_m`；只用 `measured_distance_change / scale` 校正相对变化。截距包含未知初始距离及偏移，**不是绝对测距偏置**。报告给出各位置帧间样本标准差及相对零位组均值的位移误差，状态 `relative_scale_fit_only` 不代表测距标定完成。15 cm 尺只能支持该局部位移区间的实验，不能验证全量程准确度。

另采的验证 CSV 至少有 2 个位移组（含 0），每组至少 2 帧。添加 `--validation-input` 可评估独立摆放的数据；验证以自己的零位组均值为基线，只使用拟合 `scale`，不重估比例或使用拟合截距：

```powershell
python .\tools\calibrate_lidar_relative.py --input .\data\20261026_lidar_calibration_01\calibration\relative_range.csv --validation-input .\data\20261026_lidar_calibration_01\calibration\relative_holdout.csv --independent-capture-declared --output .\data\20261026_lidar_calibration_01\calibration\relative_fit_with_validation.json
```

独立采集标志仅记录操作者声明，工具始终保留 `independence_not_verified`，验证状态为 `evaluated`，不设默认验收阈值。初始墙距可与拟合采集不同，但墙面、单位、ROI、姿态和配置等条件仍应一致并记录。

## PCD 墙面法向距离提取

`analyze_lidar_plane.py` 读取 ASCII 或小端 binary PCD，支持本次实际导出的 `x y z intensity` float32、160×60 组织点云；压缩 PCD 需先由厂家工具导出为支持的格式。XYZ 单位必须另行核实后显式给出，文件头不证明单位。以下示例仅适用于已核实为米的点云：

```powershell
python .\tools\analyze_lidar_plane.py --input .\data\run01\pointclouds\frame0001.pcd --xyz-unit m --roi 60 20 100 40 --output .\data\run01\calibration\frame0001_plane.json
```

ROI 使用 PCD 行优先存储的像素索引，`u0 v0 u1 v1` 为半开区间；不能未经核对把镜像显示坐标当成存储索引。工具仅排除非有限 XYZ 和全零 XYZ，使用其余全部选中点进行 TLS 平面拟合，不自动删除离群点。输出 `normal_distance_m`、朝向靶面的法线、有效率、平面残差 RMS 和退化检查。需人工确认 ROI 确为同一墙面，避免把多个物体合并拟合。

一次可在 `--input` 后列出多个 PCD，输出各帧及距离样本标准差；该标准差只有在同一固定姿态时才可用于讨论重复性。可显式设置 `--max-plane-rms-m` 做工程筛查；无阈值不判定靶面质量。退出码 0 表示计算完成，1 表示工程筛查超差且已保存报告，2 表示输入/计算/输出错误。中心无有效点时不会制造距离值或跳过失败帧。

## 已知绝对真值时：独立测距验证

`validate_lidar_range.py` 只接受 `calibrate.py lidar-range` 的结果和另采的 `target_m,measured_m` CSV，不接受上述相对位移模型。

```powershell
python .\tools\validate_lidar_range.py --fit .\data\run01\calibration\lidar_fit.json --input .\data\run01\calibration\lidar_holdout.csv --output .\data\run01\calibration\lidar_validation.json --independent-capture-declared --independence-note "填写独立采集编号与记录"
```

工具不重新拟合，报告校正前后的偏差、RMSE、最大绝对误差、分组帧间标准差，以及外推或与拟合真值距离重叠的提示。不同路径或操作者声明不能证明数据独立；需保留原始文件和采集记录。未给阈值时仅输出 `evaluated`，不宣布通过；可显式添加 `--max-abs-error-m` 设置工程验收阈值，不能冒充厂家指标。退出码 0 为评估完成且未超出指定阈值，1 为已写报告但超差，2 为输入/输出错误。

## 主机接收时间审查

IMU 与雷达分别保存一个 CSV，表头相同：

```csv
seq,t_host_ns,t_device_ns
```

- `seq` 是原始帧/采样序号；如果设备没有序号，记录适配器生成的接收序号，并在实验记录说明。后者不能检出传输途中丢包。
- `t_host_ns` 必须是在真实接收点读取的共同主机单调时钟，十进制整数纳秒。不能使用 Excel 浮点数存储，不能用文件修改时间替代。
- 同一设备每个索引记录对应什么数据单元必须明确，例如完整雷达帧而非 UDP 分片；需要保存到实际文件/帧的映射。`seq`、文件路径和原始帧号的关系写入配套映射文件。
- `t_device_ns` 在没有可靠设备时间时留空。只有设备协议明确单位并完成精确整数换算，才填入该字段；保留原始计数、单位及换算方法。两个设备同为纳秒，也不代表具有共同零点。
- 优先由同一个采集程序为两路数据打接收时间。若分进程记录，必须核实同一时钟 API、计数原点和频率，记录开机/实验标识。命令行 `--clock-id` 只是操作者声明，程序不能验证该声明。

```powershell
python .\tools\audit_timestamps.py --imu .\data\run01\imu_index.csv --lidar .\data\run01\lidar_index.csv --clock-id HOST_BOOT_SESSION_ID --output .\data\run01\receive_time_audit.json
```

可选 `--max-imu-gap-ms 20`，用于检查雷达时刻两侧 IMU 接收样本之间的间隙；20 ms 只是示例，应根据实测 IMU 频率和下游需求选定。

输出检查两路索引的递增性、重复和倒退、接收间隔、共同覆盖时长、每个雷达接收时刻的 IMU 包围情况和最近接收时间差。序号异常可能由回绕或重启引起，不能自动等同于丢包率。

退出码 `0` 表示本工具检查通过，`1` 表示审查失败且已保存报告，`2` 表示输入/写出错误。短于 180 秒的完整索引也可能返回 `0`，需另外检查 `common_coverage_at_least_180_s` 字段。即使该字段为 true，也只证明时间覆盖，**不证明有 180 秒有效运动或至少两种运动模式**。

报告固定保留 `synchronization_level=host_receive_time_only`，硬件同步和设备时钟对齐为未验证。接收时间差包含串口缓存、网络、驱动和调度延迟，不能作为传感器真实同步精度。完成 Step 3 还需设备采样时间映射/硬件同步证据或经过验证的软件时间偏移与漂移模型。

## 运行软件检查

```powershell
python -m unittest discover -s tools/tests -v
```

测试输入均在临时目录生成，包含已知误差的合成样本，仅验证计算和异常输入处理。它们不是实物标定、硬件采集或课程实验结果。

## H-30 只读采集与离线解码

先通过设备管理器或只读诊断确认当前 COM 号。以下示例为本次验证的 COM5；运行时不要让另一个串口软件同时占用它。

```powershell
powershell -NoProfile -File .\tools\capture_h30.ps1 -Port COM5 -BaudRate 460800 -DurationSeconds 20 -OutputDirectory .\data\h30_run02
python .\tools\decode_h30.py --capture-dir .\data\h30_run02 --output-dir .\data\h30_run02\decoded
```

两条命令的输出目录均需尚不存在。`-Condition stationary_user_confirmed` 仅在操作者已经确认整个采集期间静止时使用；省略则记录为未指定工况。`capture_h30.ps1` 保存 `imu_raw.bin`、`receive_chunks.csv` 和 `capture.json`，不发送串口 payload，不重置或修改设备存储参数。开始和结束可能落在一帧中间；采集失败时也会尽量保留已有原始字节和错误信息。

解码工具先检查原始文件 SHA256、块索引完整性与 QPC 时间换算，再验证 Yesense 帧校验和 TLV 长度，生成 `decoded.csv`、`imu_index.csv`、`validation.json`。原始角速度 °/s 与转换后的 rad/s 同时保存；加速度保留重力，欧拉字段按 pitch、roll、yaw 解析，四元数同时提供 q0..q3 与 qw/qx/qy/qz。

当前设备输出不含 0x51 采样时间或 0x52 数据就绪时间，`t_device_ns` 因而留空。每帧的 `t_host_ns` 使用其最后一个字节所在接收块的读取完成时刻，同块多帧的重复时间如实保留，不人工插值。这批索引不能通过旧 `audit_timestamps.py` 的严格递增检查；新 `align_sensors.py` 可显式处理非递减真实接收时间和同刻分组，已用于联合实测。设备采样时钟对齐仍未实现，不能用每帧递增 1 ns 掩盖批量接收。

解码命令退出码 `0` 表示本工具检查通过，`1` 表示已生成带失败原因的报告，`2` 表示输入/输出错误。输入检查通过不等于完成标定、轴向验证或两路同步。
