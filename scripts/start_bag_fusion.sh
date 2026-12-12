#!/usr/bin/env bash
set -eo pipefail

ROS_SETUP=/opt/ros/jazzy/setup.bash
SCRIPT_PATH="$(readlink -f "${BASH_SOURCE[0]}")"
SCRIPT_DIR="$(dirname "$SCRIPT_PATH")"
ROOT="$(dirname "$SCRIPT_DIR")"
DEFAULT_CONFIG="$ROOT/src/gnss_ins_sim/config/start_bag_fusion.yaml"

# Wait for the fusion publisher before subscribing, then stream every update.
if [[ "${1:-}" == "--echo" ]]; then
  topic="${2:?topic required}"
  field="${3:-}"
  source "$ROS_SETUP"
  source "$ROOT/install/setup.bash"
  echo "等待话题发布者: $topic"
  deadline=$((SECONDS + 120))
  until ros2 topic list -t 2>/dev/null | grep -Fq -- "$topic ["; do
    if (( SECONDS >= deadline )); then
      echo "等待话题 $topic 超时；请检查融合节点和 rosbag 播放标签。" >&2
      exit 1
    fi
    sleep 1
  done
  echo "开始实时监听: $topic${field:+ (字段: $field)}"
  if [[ -n "$field" ]]; then
    ros2 topic echo "$topic" --field "$field"
  else
    ros2 topic echo "$topic"
  fi
  exit $?
fi

if [[ "${1:-}" == "--bootstrap" ]]; then
  CONFIG="${2:-$DEFAULT_CONFIG}"
else
  CONFIG="${1:-$DEFAULT_CONFIG}"
fi
CONFIG="$(readlink -f "$CONFIG")"
if [[ ! -f "$CONFIG" ]]; then
  echo "找不到配置文件: $CONFIG" >&2
  exit 1
fi
if [[ ! -f "$ROS_SETUP" || ! -f "$ROOT/install/setup.bash" ]]; then
  echo "ROS 或工作区尚未 source/build：$ROOT" >&2
  exit 1
fi

# Read and validate the small user-editable YAML file. The ordered values are
# plain scalars, so they can safely be consumed by Bash without eval.
if ! CONFIG_VALUES="$(python3 - "$CONFIG" <<'PY'
import re
import sys
import yaml

config_path = sys.argv[1]
with open(config_path, encoding="utf-8") as stream:
    config = yaml.safe_load(stream)
if not isinstance(config, dict):
    raise SystemExit("配置文件根节点必须是 YAML mapping")

sensor_index = config.get("sensor_index")
if isinstance(sensor_index, bool) or not isinstance(sensor_index, int) or sensor_index not in range(4):
    raise SystemExit("sensor_index 必须是 0、1、2 或 3")
sensors = config.get("sensors", {})
profile = sensors.get(sensor_index)
if not isinstance(profile, dict):
    raise SystemExit(f"sensors 中没有编号 {sensor_index} 的传感器配置")

def vector(value, key):
    if not isinstance(value, list) or len(value) != 3:
        raise SystemExit(f"{key} 必须包含 3 个数值")
    return [float(item) for item in value]

fusion = config.get("fusion", {})
if not isinstance(fusion, dict):
    raise SystemExit("fusion 必须是 YAML mapping")

def scalar(key, default):
    value = fusion.get(key, default)
    if isinstance(value, (dict, list)):
        raise SystemExit(f"fusion.{key} 必须是标量")
    return str(value)

bag = str(profile.get("bag", ""))
if not re.fullmatch(r"[A-Za-z0-9_-]+", bag):
    raise SystemExit("所选传感器的 bag 名称无效")
name = str(profile.get("name", bag))
lever = vector(profile.get("lever_arm"), "lever_arm")
rpy = vector(profile.get("initial_rpy_deg"), "initial_rpy_deg")
playback = float(config.get("playback_rate", 1.0))
gnss_enabled = config.get("gnss_fusion_enabled", True)
if not isinstance(gnss_enabled, bool):
    raise SystemExit("gnss_fusion_enabled 必须是 true 或 false")
gnss_rate = float(config.get("gnss_fusion_rate_hz", 1.0))
if playback <= 0 or gnss_rate < 0:
    raise SystemExit("playback_rate 必须大于 0，gnss_fusion_rate_hz 不能小于 0")

method = config.get("fusion_method", 0)
if isinstance(method, bool) or not isinstance(method, int) or method not in range(7):
    raise SystemExit("fusion_method 必须是 0(EKF)、1(IEKF)、2(抗差/自适应EKF)、3(互补滤波)、4(UKF)、5(CKF) 或 6(STKF)")

values = [
    str(sensor_index), bag, name, str(playback), str(method), str(gnss_enabled).lower(), str(gnss_rate),
    *(str(v) for v in lever), *(str(v) for v in rpy),
    scalar("accel_noise_density", 0.02), scalar("gyro_noise_density", 0.002),
    scalar("accel_bias_random_walk", 0.0002), scalar("gyro_bias_random_walk", 0.00002),
    scalar("path_publish_stride", 100), scalar("path_point_stride", 10),
    scalar("imu_topic", "/imu/data_raw"), scalar("gnss_topic", "/gnss/fix"),
    scalar("odometry_topic", "/ins/odometry"), scalar("fused_fix_topic", "/ins/fix"),
    scalar("path_topic", "/ins/path"),
]
for value in values:
    if "\n" in value or "\r" in value:
        raise SystemExit("配置值不能包含换行符")
    print(value)
PY
)"; then
  echo "读取配置失败: $CONFIG" >&2
  exit 1
fi
mapfile -t CFG <<< "$CONFIG_VALUES"
if (( ${#CFG[@]} != 24 )); then
  echo "配置解析字段数量错误，请检查 YAML 配置。" >&2
  exit 1
fi
SENSOR_INDEX="${CFG[0]}"
DATASET="${CFG[1]}"
SENSOR_NAME="${CFG[2]}"
PLAYBACK_RATE="${CFG[3]}"
FUSION_METHOD="${CFG[4]}"
GNSS_ENABLED="${CFG[5]}"
GNSS_RATE="${CFG[6]}"
LEVER_X="${CFG[7]}"; LEVER_Y="${CFG[8]}"; LEVER_Z="${CFG[9]}"
ROLL="${CFG[10]}"; PITCH="${CFG[11]}"; YAW="${CFG[12]}"
ACCEL_NOISE="${CFG[13]}"; GYRO_NOISE="${CFG[14]}"
ACCEL_BIAS_RW="${CFG[15]}"; GYRO_BIAS_RW="${CFG[16]}"
PATH_STRIDE="${CFG[17]}"; PATH_POINT_STRIDE="${CFG[18]}"
IMU_TOPIC="${CFG[19]}"; GNSS_TOPIC="${CFG[20]}"
ODOMETRY_TOPIC="${CFG[21]}"; FIX_TOPIC="${CFG[22]}"; PATH_TOPIC="${CFG[23]}"
BAG="$ROOT/output/rosbags/$DATASET"
if [[ ! -d "$BAG" ]]; then
  echo "找不到 rosbag: $BAG" >&2
  exit 1
fi
if ! command -v gnome-terminal >/dev/null 2>&1; then
  echo "找不到 gnome-terminal；请在 Ubuntu 图形桌面终端运行此脚本。" >&2
  exit 1
fi

source "$ROS_SETUP"
source "$ROOT/install/setup.bash"
if ros2 node list 2>/dev/null | grep -qx '/gnss_ins_fusion'; then
  echo "检测到 /gnss_ins_fusion 已在运行。请先停止旧的融合/RViz，再运行此脚本。" >&2
  exit 1
fi

hold='rc=$?; echo; echo "命令已退出 (status=$rc)。按 Enter 保持/关闭此标签。"; read -r _'
base="source '$ROS_SETUP'; source '$ROOT/install/setup.bash'; cd '$ROOT'; "
fusion_cmd="$base ros2 launch gnss_ins_sim bag_fusion.launch.py lever_arm_x:=$LEVER_X lever_arm_y:=$LEVER_Y lever_arm_z:=$LEVER_Z initial_roll_deg:=$ROLL initial_pitch_deg:=$PITCH initial_yaw_deg:=$YAW accel_noise_density:=$ACCEL_NOISE gyro_noise_density:=$GYRO_NOISE accel_bias_random_walk:=$ACCEL_BIAS_RW gyro_bias_random_walk:=$GYRO_BIAS_RW path_publish_stride:=$PATH_STRIDE path_point_stride:=$PATH_POINT_STRIDE fusion_method:=$FUSION_METHOD gnss_fusion_enabled:=$GNSS_ENABLED gnss_fusion_rate_hz:=$GNSS_RATE imu_topic:=$IMU_TOPIC gnss_topic:=$GNSS_TOPIC odometry_topic:=$ODOMETRY_TOPIC fused_fix_topic:=$FIX_TOPIC path_topic:=$PATH_TOPIC; $hold"

if [[ "${1:-}" == "--bootstrap" ]]; then
  open_tab() {
    local title="$1"
    local command="$2"
    gnome-terminal --tab --title="$title" -- bash -lc "$command"
  }

  # Run tab creation from inside the first terminal so every tab belongs to
  # the same GNOME Terminal window.
  open_tab "融合经纬高 | $FIX_TOPIC" "$base '$SCRIPT_PATH' --echo '$FIX_TOPIC'; $hold"
  open_tab "融合 ENU | $ODOMETRY_TOPIC" "$base '$SCRIPT_PATH' --echo '$ODOMETRY_TOPIC' pose.pose.position; $hold"
  open_tab "IMU 频率 | $IMU_TOPIC" "$base ros2 topic hz '$IMU_TOPIC'; $hold"
  open_tab "GNSS 频率 | $GNSS_TOPIC" "$base ros2 topic hz '$GNSS_TOPIC'; $hold"
  open_tab "ROS 节点与话题状态" "$base watch -n 1 'clear; echo === Nodes ===; ros2 node list; echo; echo === Topics ===; ros2 topic list'; $hold"

  bag_cmd="$base echo '等待融合节点和 RViz 就绪...'; deadline=\$((SECONDS+120)); until ros2 node list 2>/dev/null | grep -qx '/gnss_ins_fusion' && ros2 node list 2>/dev/null | grep -qx '/rviz2' && ros2 topic list 2>/dev/null | grep -qx '$ODOMETRY_TOPIC'; do if (( SECONDS >= deadline )); then echo '等待超时，请检查融合/RViz 标签。'; $hold; exit 1; fi; sleep 1; done; sleep 2; echo '传感器编号 $SENSOR_INDEX ($SENSOR_NAME)，开始以 $PLAYBACK_RATE 倍速播放 $DATASET'; ros2 bag play '$BAG' --clock -r '$PLAYBACK_RATE'; $hold"
  open_tab "Rosbag 播放 | 传感器 $SENSOR_INDEX | ${PLAYBACK_RATE}x" "$bag_cmd"

  exec bash -lc "$fusion_cmd"
fi

gnome-terminal --window --title="GNSS INS | $SENSOR_INDEX $SENSOR_NAME" -- bash -lc "'$SCRIPT_PATH' --bootstrap '$CONFIG'"
echo "已在一个 GNOME Terminal 窗口中启动传感器编号 $SENSOR_INDEX ($SENSOR_NAME)。参数配置：$CONFIG"
