# 本机 rosbag 数据集

数据包保存在本机 `data/` 下，不纳入 Git。仓库已移除之前的原始 GINS 文本数据和地图文件；`output/rosbags/` 中的副本也已清理。

## Awesome GINS Dataset

路径：`data/Awesome GINS Dataset/`

| rosbag | 内容 | 时长 |
| --- | --- | ---: |
| `adis16460` | `/imu/data_raw`、`/gnss/fix`、`/ins/truth` | 1617 s |
| `adis16465` | `/imu/data_raw`、`/gnss/fix`、`/ins/truth` | 1617 s |
| `icm20602` | `/imu/data_raw`、`/gnss/fix`、`/ins/truth` | 1617 s |
| `i300` | `/imu/data_raw`、`/gnss/fix`、`/ins/truth` | 1617 s |

数据来源： [i2Nav-WHU/awesome-gins-datasets](https://github.com/i2Nav-WHU/awesome-gins-datasets)。这些 bag 中的 GNSS 是已解算位置，适用于当前松耦合融合节点。

## UrbanNav Tokyo

路径：`data/UrbanNav Dataset/`

| rosbag | 时长 | 消息数 |
| --- | ---: | ---: |
| `odaiba_flu` | 1241 s | 109,525 |
| `shinjuku_flu` | 2095 s | 174,274 |

来源：[IPNL-POLYU/UrbanNavDataset](https://github.com/IPNL-POLYU/UrbanNavDataset)。转换保留了数据中的 IMU、参考轨迹、rover Trimble/u-blox 原始观测、基站 Trimble 原始观测，以及广播星历。

| 话题 | ROS 类型 | 内容 |
| --- | --- | --- |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | 比力和角速度，单位 m/s²、rad/s；由数据集 FRD 转为 ROS FLU（Y、Z 取反） |
| `/ins/truth` | `nav_msgs/msg/Odometry` | 由参考轨迹转换的局部 ENU 位置和姿态 |
| `/gnss/raw_observations/ublox` | `std_msgs/msg/String` | u-blox RINEX 每个历元的 JSON 观测 |
| `/gnss/raw_observations/trimble` | `std_msgs/msg/String` | Trimble rover RINEX 每个历元的 JSON 观测 |
| `/gnss/base_observations/trimble` | `std_msgs/msg/String` | Trimble 基站 RINEX 每个历元的 JSON 观测 |
| `/gnss/broadcast_ephemeris` | `std_msgs/msg/String` | 基站导航文件中的 RINEX 广播星历记录；在 rosbag 起始时发布，供消费者建立星历缓存 |

原始观测 JSON 保留各卫星的观测类型及 `value`、`lli`、`ssi` 字段，包括伪距、载波相位、多普勒和信号强度。新转换的观测另含与 IMU 时间戳同基准的 `bag_time`（秒）。已有的 `_flu` 包不用重新转换：启动脚本会将 bag 路径传给节点，由节点预载星历并从首条 rover 记录确定 GPS 时间与 bag 时间的偏移。此转换不包含压缩包内独立的 LiDAR ROS 1 bag。

UrbanNav 转换脚本为 `scripts/convert_urbannav_to_rosbag.py`。重新转换时需先从上游下载 Tokyo 数据包，解压 CSV、OBS 和 NAV 文件（不必解压 `lidar.bag`），然后运行：

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/convert_urbannav_to_rosbag.py /path/to/Tokyo_Data --output 'data/UrbanNav Dataset'
```

转换需要 ROS 2 Jazzy 自带的 `rosbag2_py`、`rclpy` 和标准消息包。数据包较大，`.db3` 文件及下载的原始数据由 `data/.gitignore` 排除，不要提交到 Git。

## 融合配置

- `config/awesome_config.yaml`：选择 Awesome GINS 的 IMU 记录，配置松耦合 GNSS 更新和滤波参数。
- `config/urbannav_config.yaml`：`run_index` 选择 Odaiba/Shinjuku，`sensor_index` 选择 Trimble/u-blox，`coupling_mode` 预设为 `tight`。

使用 `./scripts/start_bag_fusion.sh config/urbannav_config.yaml` 运行紧耦合。`tight_coupling_method` 可选 `0`（GPS L1 伪距和多普勒）、`1`（加入历元间载波相位差分）、`2`（基站双差 RTK，默认）或 `3`（RTK + TDCP）。`tight_fusion_method` 单独选择融合算法（0–9，默认 0=ESKF）。请使用 `_flu` 包，避免将旧版 FRD 数据当作 FLU 再次翻转。UrbanNav bag 没有已解算的 `/gnss/fix`，不能直接改成 `loose`。

移动站 Trimble 和 u-blox 的原始频率分别为 10 Hz 和 5 Hz，基站为 1 Hz。RTK 模式预载基站观测，按 GPS 时间在 5 ms 内匹配。未配置实测基站坐标时，从基站伪距估算静态坐标，仅使用浮点解。两套配置都用 `gnss_fusion_rate_hz` 限制滤波修正频率，不改变 bag 的原始输入；低频实验和 `/ins/gnss_update` 说明见[使用 UrbanNav 紧耦合](../README.md#使用-urbannav-紧耦合)。
