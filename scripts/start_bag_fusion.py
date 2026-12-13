#!/usr/bin/env python3
"""Desktop-only orchestration. Configuration resolution lives in gnss_ins_config."""

import argparse
from pathlib import Path
import shutil
import subprocess
import sys
import time

import yaml

from gnss_ins_config.loader import resolve_config

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = str(ROOT / 'scripts/start_bag_fusion.sh')


def ros_list(kind):
    result = subprocess.run(['ros2', kind, 'list'], capture_output=True, text=True, timeout=15)
    return set(result.stdout.splitlines())


def wait_until(ready, label):
    deadline = time.monotonic() + 120
    while not ready():
        if time.monotonic() > deadline:
            raise RuntimeError(f'等待 {label} 超时，请检查融合节点和 rosbag 播放状态。')
        time.sleep(1)


def terminal(option, title, *command):
    # Keep YAML and paths as individual arguments, never interpolate into Bash source.
    hold = '"$@"; rc=$?; echo "命令已退出 (status=$rc)。按 Enter 关闭标签。"; read -r _; exit "$rc"'
    subprocess.run(['gnome-terminal', option, '--title', title, '--', 'bash', '-c', hold,
                    'tab', *command], check=True, cwd=ROOT)


def play(run):
    p = run.parameters
    print('等待融合节点和 RViz 就绪...', flush=True)
    wait_until(lambda: {'/gnss_ins_fusion', '/rviz2'} <= ros_list('node') and
               p['odometry_topic'] in ros_list('topic'), '融合节点和 RViz')
    time.sleep(2)
    command = ['ros2', 'bag', 'play', str(run.bag), '--clock', '-r', str(run.playback_rate)]
    if p['coupling_mode'] == 'tight':
        command += ['--delay', '1', '--exclude-topics', p['ephemeris_topic']]
    subprocess.run(command, cwd=ROOT, check=True)


def bootstrap(run):
    p = run.parameters
    tight = p['coupling_mode'] == 'tight'
    gnss = p['rover_observation_topic' if tight else 'gnss_topic']
    for label, topic, field in [('融合经纬高', p['fused_fix_topic'], ''),
                                ('融合 ENU', p['odometry_topic'], 'pose.pose.position'),
                                ('GNSS 实际修正', p['update_topic'], 'data')]:
        terminal('--tab', f'{label} | {topic}', SCRIPT, '--echo', topic, field)
    for label, topic in [('IMU 频率', p['imu_topic']), ('GNSS 原始输入', gnss)]:
        terminal('--tab', f'{label} | {topic}', 'ros2', 'topic', 'hz', topic)
    terminal('--tab', 'ROS 节点与话题状态', 'watch', '-n', '1', 'ros2 node list; ros2 topic list')
    terminal('--tab', f'Rosbag | {run.playback_rate}x', SCRIPT, '--play', str(run.profile))
    command = ['ros2', 'launch', 'gnss_ins_sim', 'bag_fusion.launch.py', f'config_file:={run.profile}']
    if tight:
        command.append(f'bag_path:={run.bag}')
    subprocess.run(command, cwd=ROOT, check=True)


def main():
    parser = argparse.ArgumentParser(description='启动 GNSS/INS 融合与 rosbag 回放')
    parser.add_argument('config', nargs='?', default=ROOT / 'config/dataset_selector.yaml')
    parser.add_argument('--print-config', action='store_true', help='显示生效配置，不启动 ROS 或桌面')
    parser.add_argument('--bootstrap', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--play', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--echo', nargs=2, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.echo:
        topic, field = args.echo
        wait_until(lambda: topic in ros_list('topic'), topic)
        subprocess.run(['ros2', 'topic', 'echo', topic] + (['--field', field] if field else []), check=True)
        return
    run = resolve_config(args.config, workspace=ROOT)
    if args.print_config:
        print(yaml.safe_dump({'profile': str(run.profile), 'bag': str(run.bag), 'label': run.label,
                              'playback_rate': run.playback_rate, 'parameters': run.parameters},
                             allow_unicode=True, sort_keys=False), end='')
        return
    if not run.bag.is_dir():
        raise RuntimeError(f'找不到 rosbag: {run.bag}')
    if args.play:
        play(run)
    elif args.bootstrap:
        bootstrap(run)
    else:
        if not shutil.which('gnome-terminal'):
            raise RuntimeError('需要 GNOME Terminal；无桌面时请使用 ros2 launch 并设置 rviz:=false')
        if '/gnss_ins_fusion' in ros_list('node'):
            raise RuntimeError('已有 /gnss_ins_fusion 节点运行中，请先停止。')
        terminal('--window', f'GNSS INS | {run.label}', SCRIPT, '--bootstrap', str(run.profile))
        print(f'已启动 {run.bag.name} ({run.label})，参数配置：{run.profile}')


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError, yaml.YAMLError) as error:
        sys.exit(str(error))
