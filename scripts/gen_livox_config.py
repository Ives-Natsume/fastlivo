#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
按 robots/<robot>.yaml 的 network 段，重写 livox_ros_driver2 的雷达驱动配置：
MID-360 用 MID360_config.json，MID-360S 用 MID360s_config.json。

为什么需要：驱动只认 `$(find livox_ros_driver2)/config/` 下对应型号 JSON 里的
host_net_info，与本包的 robots yaml 是两处真相。网段/网卡一换，驱动会绑到不存在的
IP 上，但不会报错，只是收不到任何 UDP 包 —— 这是换机器时最难查的坑之一。

用法:
  ./scripts/set_robot.sh lattepanda_a      # 先指定机器人（唯一方式）
  ./scripts/gen_livox_config.py            # 读 .fastlivo_robot
  ./scripts/gen_livox_config.py --dry-run
  ./scripts/gen_livox_config.py --config /path/MID360_config.json
"""

import argparse
import json
import os
import shutil
import subprocess
import sys

try:
    import yaml
except ImportError:
    sys.exit("需要 python3-yaml: sudo apt install python3-yaml")


def rospack(pkg):
    try:
        return subprocess.check_output(["rospack", "find", pkg],
                                       text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        return ""


def read_robot():
    """从工作区根目录的 .fastlivo_robot 读取机器人名（唯一配置来源）。"""
    ws = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    pointer = os.path.join(ws, ".fastlivo_robot")
    if not os.path.isfile(pointer):
        sys.exit("未指定机器人配置：先运行 ./scripts/set_robot.sh <robot>")
    with open(pointer) as f:
        robot = f.read().strip()
    if not robot:
        sys.exit("错误: %s 为空；请重新运行 ./scripts/set_robot.sh" % pointer)
    return robot


def main():
    ap = argparse.ArgumentParser(description="按 robot yaml 重写 MID360/MID360s_config.json")
    # 保留一个隐藏位置参数，用于给旧用法一个明确错误
    ap.add_argument("robot", nargs="?", help=argparse.SUPPRESS)
    ap.add_argument("--config", default=None, help="默认按 sensors.lidar 选择 MID360/MID360s_config.json")
    ap.add_argument("--bringup-dir", default=None, help="默认 $(rospack find fastlivo_bringup)")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    if args.robot is not None:
        sys.exit("robot 参数已移除；请用 ./scripts/set_robot.sh 指定，然后直接运行本脚本")

    robot = read_robot()
    print("robot: %s" % robot)

    bringup = args.bringup_dir or rospack("fastlivo_bringup")
    if not bringup:
        sys.exit("找不到 fastlivo_bringup（先 source 本工作区 devel/setup.bash）")
    robot_yaml = os.path.join(bringup, "config", "robots", robot + ".yaml")
    if not os.path.isfile(robot_yaml):
        sys.exit("配置不存在: %s" % robot_yaml)

    cfg = yaml.safe_load(open(robot_yaml)) or {}
    net = cfg.get("network") or {}
    host_ip = net.get("host_ip")
    lidar_ip = net.get("lidar_ip")
    if not host_ip or not lidar_ip:
        sys.exit("%s 的 network.host_ip / network.lidar_ip 不完整" % robot_yaml)

    lidar_model = (cfg.get("sensors") or {}).get("lidar", "mid360")
    if lidar_model == "mid360s":
        config_name = "MID360s_config.json"
    elif lidar_model == "mid360":
        config_name = "MID360_config.json"
    else:
        sys.exit("不支持的 sensors.lidar=%s（当前支持 mid360 / mid360s）" % lidar_model)
    print("lidar: %s (%s)" % (lidar_model, config_name))

    path = args.config or os.path.join(
        rospack("livox_ros_driver2") or "", "config", config_name)
    if not os.path.isfile(path):
        sys.exit("找不到 %s: %s" % (config_name, path))

    data = json.load(open(path))
    changed = []

    if lidar_model == "mid360s":
        # MID360s_config.json: "Mid360s" + host_net_info 是列表，字段名是 host_ip
        mid = data.setdefault("Mid360s", {})
        hosts = mid.setdefault("host_net_info", [])
        if not hosts:
            hosts.append({})
        host = hosts[0]
        if host.get("host_ip") != host_ip:
            changed.append("host_net_info[0].host_ip: %s -> %s"
                           % (host.get("host_ip"), host_ip))
            host["host_ip"] = host_ip
    else:
        mid = data.setdefault("MID360", {})
        host = mid.setdefault("host_net_info", {})
        for key in ("cmd_data_ip", "push_msg_ip", "point_data_ip", "imu_data_ip"):
            if host.get(key) != host_ip:
                changed.append("host_net_info.%s: %s -> %s" % (key, host.get(key), host_ip))
                host[key] = host_ip

    lidars = data.get("lidar_configs") or []
    if lidars and lidars[0].get("ip") != lidar_ip:
        changed.append("lidar_configs[0].ip: %s -> %s" % (lidars[0].get("ip"), lidar_ip))
        lidars[0]["ip"] = lidar_ip

    if not changed:
        print("已是目标值，无需修改: %s" % path)
        return 0

    print("目标文件: %s" % path)
    for c in changed:
        print("  " + c)

    if args.dry_run:
        print("(--dry-run，未写入)")
        return 0

    shutil.copy2(path, path + ".bak")
    with open(path, "w") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
        f.write("\n")
    print("已写入（原文件备份为 %s.bak）" % os.path.basename(path))
    print("注意：这是 livox_ros_driver2 包内的文件，升级/重装驱动后需要重新执行。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
