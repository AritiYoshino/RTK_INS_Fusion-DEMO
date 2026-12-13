# GNSS/INS ROS 2 命令行仿真

项目通过同一个 C++17 融合引擎处理 ROS 2 话题与文本文件回放。引擎使用 15 维惯导误差状态，支持松耦合、原始观测紧耦合和滑动窗口优化。ROS 2 节点负责接收传感器数据并发布组合导航轨迹。

## 数据集来源

本机 rosbag 清单、话题和上游数据集来源见 [`data/README.md`](data/README.md)。rosbag 文件保存在本地 `data/` 目录，不提交到 Git。

## 代码模块

| 模块 | 路径（相对 `src/gnss_ins_sim/`） | 职责 |
| --- | --- | --- |
| `navigation_core` | `src/navigation/` | 捷联机械编排和地理坐标转换 |
| `gnss_core` | `src/gnss/` | 星历计算、观测模型、单点定位和相位跟踪 |
| `gnss_ins_core` | `src/fusion/`、`src/synchronization/`、`src/navigation/gnss_ins_estimator.cpp` | 同步、初始化、传播、观测筛选、修正调度和各算法后端 |
| 数据与 ROS 适配 | `src/adapters/`、`src/data/`、`src/ros/` | UrbanNav JSON、文本文件、rosbag 预读、参数及消息转换 |
| 节点入口 | `src/fusion/fusion_node.cpp`、`src/replay/` | 订阅与发布、文件回放时钟、既有 CSV 输出 |
| 启动配置 | `gnss_ins_config/`、`launch/` | 解析 YAML、校验参数和构建启动命令 |

三个核心库只依赖 C++17 和 Eigen。新数据源可直接向 [`FusionEngine`](src/gnss_ins_sim/include/gnss_ins_sim/fusion/fusion_engine.hpp) 提交传感器数据。模块接口和算法扩展位置见[包内文档](src/gnss_ins_sim/README.md)。

## 环境与编译

当前工作区按 ROS 2 Jazzy、Ubuntu 24.04 和 Eigen 3 配置：

```bash
source /opt/ros/jazzy/setup.bash
cd /home/lrasm/RTK-INS_Fusion
colcon build --symlink-install --packages-select gnss_ins_sim --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
colcon test --packages-select gnss_ins_sim --return-code-on-test-failure
colcon test-result --verbose
```

只开发核心算法时，在工作区根目录使用 CMake 3.20 及以上版本、Eigen 3 和 GoogleTest 即可。该构建无需 ROS 2、JsonCpp 或本地数据集。

```bash
cmake -S src/gnss_ins_sim -B build/core -DGNSS_INS_WITH_ROS=OFF
cmake --build build/core --parallel 4
ctest --test-dir build/core --output-on-failure
```

## 配置与启动

`./scripts/start_bag_fusion.sh` 默认读取 [`config/dataset_selector.yaml`](config/dataset_selector.yaml)。`dataset_index` 取 `0` 选择 Awesome GINS，取 `1` 选择 UrbanNav。脚本可直接接收配置文件路径。`--print-config` 仅需要 Python 3 和 PyYAML，能在启动前检查算法、实际话题和 bag 路径。

```bash
./scripts/start_bag_fusion.sh --print-config
./scripts/start_bag_fusion.sh --print-config config/urbannav_config.yaml
./scripts/start_bag_fusion.sh config/awesome_config.yaml
```

两个数据集配置都继承 [`config/defaults.yaml`](config/defaults.yaml)。`extends` 相对于当前 YAML 解析，嵌套字典逐项覆盖。输入话题优先使用所选 `sensors` 条目，其次取 `fusion`。算法可填原有整数编号或名称，名称忽略大小写。可在 `config/` 下新建一个只含差异的配置文件。

```yaml
extends: urbannav_config.yaml
run_index: 1
sensor_index: 1
tight_coupling_method: rtk_tdcp
tight_fusion_method: robust_adaptive_ekf
fusion:
  reorder_window_s: 0.25
```

桌面脚本会启动 GNOME Terminal、RViz 和播放器。单独运行 `bag_fusion.launch.py` 默认使用 Awesome GINS，需在另一个终端自行播放 bag。`config_file` 接收已安装的配置文件名或绝对路径。无桌面时可从工作区根目录启动融合节点并关闭 RViz。

```bash
ros2 launch gnss_ins_sim bag_fusion.launch.py config_file:="$PWD/config/dataset_selector.yaml" rviz:=false
```

### 时间同步与输出

- RViz 中红线为融合轨迹，绿线为真值轨迹，绿色箭头表示当前真值位姿。开启 RViz 时，独立显示节点从 `/ins/truth` 抽取约 5 Hz 的位姿并发布 `/ins/truth_path`。UrbanNav 的参考轨迹和融合轨迹各自保留原有局部坐标原点，图上的间距不能直接当作绝对定位误差。
- 话题模式默认缓存约 **0.25 秒的 IMU 数据时间**，用这段输出延迟容纳乱序消息。引擎按 GNSS 量测时刻分段传播 IMU，输出保留原 IMU 时间戳。已处理时刻及之前的迟到消息会被丢弃并计数。IMU 停止后，节点等待 `max(1 秒, 2 × reorder_window_s)` 的墙钟时间，再输出剩余状态。
- `fusion.buffer_capacity` 默认各容纳 4096 条 IMU 和 GNSS。溢出时提前处理最早的 IMU，GNSS 保留时间最近的待处理观测。节点对迟到、重复、无效、溢出和超过 `imu_gap_warning_s`（默认 0.1 秒）的 IMU 间隔给出累计告警。
- `reorder_window_s: 0.0` 适用于有序输入。文件回放会先提交截至 `t` 的全部 GNSS，再提交时刻 `t` 的 IMU。手动调用引擎时也须遵循此顺序。
- `/ins/odometry` 的 `pose` 在 `map`（ENU），`twist.linear` 在 `base_link`（FLU），相应协方差使用相同坐标系。读取旧版速度输出的下游程序需检查坐标转换。`path_max_points` 默认将每条节点发布的轨迹限制为最近 20000 点，既有 bag 内容不变。

## 使用 Awesome GINS rosbag

四个本地 rosbag 位于 `data/Awesome GINS Dataset/`。先在一个终端启动融合节点和 RViz：

```bash
source /opt/ros/jazzy/setup.bash
cd /home/lrasm/RTK-INS_Fusion
source install/setup.bash
ros2 launch gnss_ins_sim bag_fusion.launch.py
```

在另一个终端播放数据，例如 ADIS16460：

```bash
source /opt/ros/jazzy/setup.bash
ros2 bag play /home/lrasm/RTK-INS_Fusion/data/Awesome\ GINS\ Dataset/adis16460 --clock -r 1
```

融合节点订阅 `/imu/data_raw` 和 `/gnss/fix`，发布 `/ins/odometry`、`/ins/fix` 和 `/ins/path`。`/ins/truth` 随 rosbag 回放，只用于对照。修改 [`config/awesome_config.yaml`](config/awesome_config.yaml) 中的 `sensor_index` 和 `fusion_method` 可切换传感器与松耦合算法。

## 使用 UrbanNav 紧耦合

在 `config/urbannav_config.yaml` 中用 `run_index` 选择 Odaiba 或 Shinjuku，`sensor_index` 选择 Trimble 或 u-blox。使用带 `_flu` 后缀的 rosbag，从工作区根目录启动：

```bash
./scripts/start_bag_fusion.sh config/urbannav_config.yaml
```

节点先从 bag 读取 GPS 广播星历和时间基准，脚本播放时跳过星历话题。初始化至少需要 4 颗有效 GPS 卫星，使用伪距估计位置、多普勒估计速度。低速时使用路线配置中的近似初始航向，运动时可由速度方向初始化。之后按观测时间融合，同一类型至少有 2 颗可用卫星即可做星间差分更新。`/ins/truth` 不参与融合。

在 [`config/urbannav_config.yaml`](config/urbannav_config.yaml) 顶层独立选择观测模型 `tight_coupling_method` 和算法 `tight_fusion_method`。默认是 `2`（RTK/INS）和 `0`（ESKF），两项共有 40 种组合。`fusion_method` 仅用于松耦合。下面的例子启用 RTK + TDCP 和抗差自适应滤波，按移动站原始频率尝试修正：

```yaml
tight_coupling_method: 3
tight_fusion_method: 7
gnss_fusion_enabled: true
gnss_fusion_rate_hz: 0.0
```

| `tight_coupling_method` | 使用的观测 |
| --- | --- |
| 0 | 移动站伪距和多普勒 |
| 1 | 在 0 的基础上加入同一连续跟踪弧段的历元间相位差分（TDCP） |
| 2 | 同步基站与移动站的双差伪距、双差相位及移动站多普勒 |
| 3 | 同步时联合使用 RTK 和 TDCP；基站间隙仍可用移动站 TDCP |

模式 3 不是把同一份载波相位独立更新两次。RTK 和 TDCP 共享当前移动站相位误差，下一历元保留相位、模糊度和惯导之间的互协方差。首次更新或周跳后，新弧段需要先积累一个有效历元才可做 TDCP。无同步基站且无连续相位时回退到伪距和多普勒。

| `tight_fusion_method` | 算法 | 实现要点 |
| --- | --- | --- |
| 0 | ESKF | 误差状态 EKF，Joseph 协方差更新 |
| 1 | IEKF | 在同一个先验上重新线性化卫星几何与杆臂，最多 5 次 |
| 2 | Robust EKF | 在公共粗差筛选后，对条件标准化新息做 Huber 降权 |
| 3 | Adaptive EKF | 分组自适应调节伪距、多普勒、双差相位和 TDCP 的量测噪声 |
| 4 | UKF | 无迹采样传播 IMU 状态并计算非线性观测 |
| 5 | CKF | 球面径向容积点传播和量测更新 |
| 6 | STKF | 根据归一化新息能量对可观测的位置和速度方向施加有界渐消 |
| 7 | Robust Adaptive EKF | 组合分组自适应和 Huber 降权 |
| 8 | InEKF | SE₂(3) 左不变误差传播、群指数注入和协方差重置 |
| 9 | FGO | 最近 5 个有效更新历元的联合高斯–牛顿优化；固定线性化的 IMU 误差转移，重线性化 GNSS 因子，边缘化最旧历元。只发布当前状态，不回写已发布轨迹 |

`gnss_fusion_rate_hz` 是按数据时间计算的修正频率上限。`1.0`、`0.5`、`0.2`、`0.1` 分别对应至少间隔 1、2、5、10 秒；缺测或粗差剔除可能延长间隔。`0.0` 表示不限频；要观察纯惯导漂移，请设 `gnss_fusion_enabled: false`，此时 GNSS 仅用于初始化。改完 YAML 重启脚本即可。对比时保持路线、接收机和 `playback_rate` 一致。

启动窗口的「GNSS 原始输入」显示接收机话题频率；「GNSS 实际修正」只在滤波器更新后输出。也可以运行 `ros2 topic echo /ins/gnss_update --field data`，查看修正间隔 `dt`、本次使用的模式、各类观测数及水平位置改变量 `horizontal_step`。`algorithm` 标记实际算法，`iterations` 是量测求解迭代次数，FGO 另报 `window`。`rtk`、`tdcp` 分别计数两组相位观测，`phase` 是两者之和，并非去重后的卫星数。改变量不是对真值的误差。1 倍速下 `/ins/odometry` 和 `/ins/fix` 仍跟随 50 Hz IMU，`/ins/path` 约为 5 Hz。

模式 2、3 从 bag 预载 1 Hz 基站数据，按 GPS 时间匹配移动站。默认 `base_position_ecef_m: null` 用基站伪距估算静态坐标，只做浮点解（`RTK_FLOAT`）。缺少可用载波时可退到双差伪距（`DD_CODE`），没有同步基站时模式 2 回退到移动站伪距和多普勒（`CODE_DOPPLER`）。模式 3 的联合修正可显示 `RTK_FLOAT+TDCP` 或 `RTK_FIX+TDCP`。因此不限频时，Trimble 10 Hz 或 u-blox 5 Hz 输入不等于同频 RTK。要尝试整数固定，需填写实测基站天线 ECEF 坐标（米）并设置 `rtk_fix_enabled: true`；只有通过锁定、整数候选和修正量检验才会报 `RTK_FIX`。整数固定仅通过合成测试，尚未在这些实测包上验证。

## VS Code IntelliSense

工作区的 `.vscode/settings.json` 已配置 C/C++ 扩展读取 colcon 生成的编译数据库，并补充 ROS 2 Jazzy、Eigen 和包内头文件路径。首次编译或更改 CMake 配置后运行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select gnss_ins_sim --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

如果 VS Code 仍显示旧诊断，执行一次 **Developer: Reload Window**，让 IntelliSense 重新载入编译数据库。

## Awesome GINS rosbag 话题

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | 由数据集增量换算得到的角速度和比力，转换为 ROS FLU 机体系 |
| `/gnss/fix` | `sensor_msgs/msg/NavSatFix` | GNSS 经纬高和文件中的位置标准差 |
| `/ins/odometry` | `nav_msgs/msg/Odometry` | 组合导航结果，`map` 使用 ENU，`base_link` 使用 FLU |
| `/ins/fix` | `sensor_msgs/msg/NavSatFix` | 组合导航经纬高和位置协方差 |
| `/ins/gnss_update` | `std_msgs/msg/String` | 实际修正事件，话题名可由 `fusion.update_topic` 修改 |
| `/ins/truth` | `nav_msgs/msg/Odometry` | 当前真值位姿，转换到相同的局部 ENU 坐标 |
| `/ins/path` | `nav_msgs/msg/Path` | 估计轨迹，Awesome 话题模式默认每 10 个 IMU 输出采点，每 100 个发布一次 |
| `/ins/truth_path` | `nav_msgs/msg/Path` | 对应的真值轨迹 |

## 当前模型范围

惯导误差状态包含位置、速度、姿态、加速度计零偏和陀螺仪零偏。Awesome GINS 使用 `/gnss/fix` 做松耦合位置更新。UrbanNav 可结合 GPS L1 伪距、多普勒和载波相位，按模式保留上一历元相位信息、估计浮点模糊度或联合使用两者。L2 仅辅助周跳检测，尚未使用非 GPS 星座。UrbanNav 初始姿态是近似值，天线杆臂默认设为零，实际使用需按设备标定。城市遮挡和多路径仍可能导致漂移。

UrbanNav 的 rosbag 和原始观测话题说明见 [`data/README.md`](data/README.md)。当前惯导传播尚未加入地球自转和科氏力补偿。历史文本文件回放入口 `replay.launch.py` 仍可用于用户自备文件。
