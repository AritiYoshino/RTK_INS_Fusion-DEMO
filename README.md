# GNSS/INS ROS 2 命令行仿真

这是第一版可运行原型：使用仓库内的 GINS 数据集回放 IMU 和 GNSS，在 C++ ROS 2 节点中运行 15 状态误差状态卡尔曼滤波器（ESKF），输出组合导航轨迹，并与真值对比。

## 数据集来源

本项目使用的 GNSS/INS 数据集来源于 [i2Nav-WHU/awesome-gins-datasets](https://github.com/i2Nav-WHU/awesome-gins-datasets)。数据集介绍、相关论文及建议致谢方式见 [`data/README.md`](data/README.md)。

## 代码模块

```text
src/gnss_ins_sim/
├── include/gnss_ins_sim/
│   ├── fusion/algorithms/ # 算法选择、策略接口和工厂
│   ├── navigation/       # 捷联机械编排、估计器、地理坐标工具
│   ├── data/             # 数据集读取接口
│   └── replay/            # 回放节点接口
└── src/
    ├── fusion/
    │   ├── algorithms/   # ESKF 核心及各 GNSS 更新算法实现
    │   └── fusion_node.cpp
    ├── navigation/       # 惯导传播和估计器门面
    ├── replay/           # CSV 回放与 ROS 发布
    └── data/             # IMU/GNSS/真值文件解析
```

## 环境与编译

当前工作区按 ROS 2 Jazzy、Ubuntu 24.04 和 Eigen 3 配置：

```bash
source /opt/ros/jazzy/setup.bash
cd /home/lrasm/RTK-VINS_Fusion
colcon build --symlink-install --packages-select gnss_ins_sim --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
```

## 启动并在 RViz 查看轨迹

在有图形桌面的终端执行：

```bash
source /opt/ros/jazzy/setup.bash
cd /home/lrasm/RTK-VINS_Fusion
source install/setup.bash
ros2 launch gnss_ins_sim visualize.launch.py
```

这条命令会启动数据回放和 RViz。预设视图中红线是 ESKF 估计轨迹，绿线是真值；两条 Path 话题使用 `map` 坐标系。想先快速看一段，可以限制仿真时长：

```bash
ros2 launch gnss_ins_sim visualize.launch.py duration_sec:=30 playback_rate:=20
```

也可以分开启动：先运行 `ros2 launch gnss_ins_sim replay.launch.py`，再在另一个终端执行 `rviz2 -d $(ros2 pkg prefix gnss_ins_sim)/share/gnss_ins_sim/config/gnss_ins_sim.rviz`。如果 RViz 显示 `Fixed Frame [map] does not exist`，确认回放节点也已启动，并且 RViz 的 Fixed Frame 设为 `map`。

## 启动回放

默认使用 `data/ADIS16460/ADIS16460/ADIS16460.txt`、`data/GNSS RTK/GNSS_RTK.pos` 和对应的 `truth.nav`。默认回放速度为 20 倍，处理完整数据大约需要 80 秒；处理完后节点继续运行，方便查看 ROS 图和参数。

```bash
ros2 launch gnss_ins_sim replay.launch.py
```

先跑一小段数据：

```bash
ros2 launch gnss_ins_sim replay.launch.py duration_sec:=30 playback_rate:=20
```

也可以在另一个终端启动后观察：

```bash
source /opt/ros/jazzy/setup.bash
source /home/lrasm/RTK-VINS_Fusion/install/setup.bash
ros2 topic list
ros2 topic echo /ins/odometry
ros2 topic hz /imu/data_raw
```

数据回放结束后按 `Ctrl+C` 退出。仿真结果默认保存到工作区的 `output/gnss_ins.csv`。

## VS Code IntelliSense

工作区的 `.vscode/settings.json` 已配置 C/C++ 扩展读取 colcon 生成的编译数据库，并补充 ROS 2 Jazzy、Eigen 和包内头文件路径。首次编译或更改 CMake 配置后运行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select gnss_ins_sim --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

如果 VS Code 仍显示旧诊断，执行一次 **Developer: Reload Window**，让 IntelliSense 重新载入编译数据库。

## ROS 命令行参数

常用参数可直接写在 `ros2 launch` 命令后：

```bash
ros2 launch gnss_ins_sim replay.launch.py \
  imu_file:=/path/to/imu.txt \
  gnss_file:=/path/to/gnss.pos \
  truth_file:=/path/to/truth.nav \
  output_csv:=/path/to/result.csv \
  start_offset_sec:=100 \
  duration_sec:=60 \
  playback_rate:=10
```

参数说明：

- `imu_file`、`gnss_file`、`truth_file`：空值时使用 `data_dir` 下的 ADIS16460 示例数据；真值文件可以设为空字符串。
- `playback_rate`：仿真时间相对墙钟时间的倍率。设为 `0` 时尽可能快地处理数据；运行中可以通过 `ros2 param set /gnss_ins_replay playback_rate 5.0` 调整。
- `start_offset_sec`、`duration_sec`：从 IMU 文件开头跳过的秒数和仿真时长；时长为 `0` 表示回放到文件结束。
- `initial_attitude_from_truth`：默认从真值文件读取初始姿态和速度，便于验证算法；设为 `false` 后使用 `initial_roll_deg`、`initial_pitch_deg`、`initial_yaw_deg`。
- `lever_arm_x/y/z`：GNSS 天线相对 IMU 的 FRD 杆臂，单位米。默认值对应 ADIS16460。切换 IMU 数据时应一并换成 `data/README.md` 中对应的杆臂。
- `shutdown_on_completion`：默认 `false`，回放结束后保留节点；设为 `true` 时回放完成后退出。
- `accel_noise_density`、`gyro_noise_density`、`accel_bias_random_walk`、`gyro_bias_random_walk`：ESKF 的过程噪声参数，单位分别按加速度、角速度及其偏置随机游走设置。

也可以直接查看或调整运行参数：

```bash
ros2 param list /gnss_ins_replay
ros2 param get /gnss_ins_replay playback_rate
ros2 param set /gnss_ins_replay playback_rate 2.0
```

## ROS 话题

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | 由数据集增量换算得到的角速度和比力，转换为 ROS FLU 机体系 |
| `/gnss/fix` | `sensor_msgs/msg/NavSatFix` | GNSS 经纬高和文件中的位置标准差 |
| `/ins/odometry` | `nav_msgs/msg/Odometry` | ESKF 组合导航结果，`map` 使用 ENU，`base_link` 使用 FLU |
| `/ins/truth` | `nav_msgs/msg/Odometry` | 当前真值位姿，转换到相同的局部 ENU 坐标 |
| `/ins/path` | `nav_msgs/msg/Path` | ESKF 估计轨迹，默认每 200 个 IMU 样本追加并发布一次 |
| `/ins/truth_path` | `nav_msgs/msg/Path` | 对应的真值轨迹 |

## 当前模型范围

滤波状态包含位置、速度、姿态、加速度计零偏和陀螺仪零偏。IMU 在 NED/FRD 下进行捷联惯导递推，GNSS 位置更新使用天线杆臂，并由 WGS-84 经纬高转换到初始局部 NED 坐标。结果 CSV 包含估计经纬高、真值经纬高和逐样本位置误差。

这版用于跑通数据、ROS 话题、参数和算法主链路。当前未建模地球自转、科氏力、GNSS 失锁/粗差，也未加入异常值门限和 GNSS 速度更新；如果后续要做严谨性能评估，再逐步补齐这些模型和测试场景。

## 从 rosbag 实时运行融合

四个 rosbag 位于 `output/rosbags/`，每个包包含 `/imu/data_raw`、`/gnss/fix` 和 `/ins/truth`。要让融合节点订阅 bag 中的 IMU 和 GNSS，先打开终端启动融合节点与 RViz：

```bash
source /opt/ros/jazzy/setup.bash
cd /home/lrasm/RTK-VINS_Fusion
source install/setup.bash
ros2 launch gnss_ins_sim bag_fusion.launch.py
```

等 RViz 打开后，在另一个终端以原速播放第一个包：

```bash
source /opt/ros/jazzy/setup.bash
ros2 bag play /home/lrasm/RTK-VINS_Fusion/output/rosbags/adis16460 --clock -r 1
```

融合节点订阅 `/imu/data_raw` 和 `/gnss/fix`，发布 `/ins/odometry`（map 下的 ENU 坐标）、`/ins/fix`（估计经纬高）和 `/ins/path`（RViz 轨迹）。查看估计经纬高：

```bash
ros2 topic echo /ins/fix
```

查看 map 下的位置坐标：

```bash
ros2 topic echo /ins/odometry --field pose.pose.position
```

也可以用一条命令打开一个 GNOME Terminal 窗口，并在不同标签页显示融合、坐标、频率、节点话题和 rosbag：

```bash
./scripts/start_bag_fusion.sh
```

启动参数集中在 [`src/gnss_ins_sim/config/start_bag_fusion.yaml`](src/gnss_ins_sim/config/start_bag_fusion.yaml)：

- `sensor_index`: 选择传感器数据包，`0`=ADIS16460、`1`=ADIS16465、`2`=ICM20602、`3`=i300。
- `fusion_method`: 融合算法编号：`0`=EKF（默认）、`1`=IEKF、`2`=抗差/自适应 EKF、`3`=互补滤波、`4`=UKF GNSS 更新、`5`=CKF GNSS 更新、`6`=STKF（强跟踪 EKF）。bag 融合和 CSV 回放都读取此 YAML 设置。UKF/CKF 使用 sigma 点处理 GNSS 非线性观测，IMU 误差协方差仍由 ESKF 传播。
- `gnss_fusion_enabled`: 设为 `false` 可关闭 GNSS 位置校正；第一条 GNSS 仍用于设置局部坐标原点，因此轨迹能以本地 ENU 表示并观察 IMU 漂移。
- `gnss_fusion_rate_hz`: GNSS 校正最高频率，设为 `0` 表示使用 bag 中的每条 GNSS 数据。
- `playback_rate`: rosbag 播放倍率，默认 `1.0`。
- `sensors`: 每种 IMU 对应的杆臂和初始姿态。
- `fusion`: IMU 噪声、轨迹发布间隔和 ROS 话题名称。

改完 YAML 后再次运行脚本即可应用。`/ins/truth` 仅用于离线对照，不参与融合更新。
