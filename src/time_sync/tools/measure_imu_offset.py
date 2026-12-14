#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""测量 /livox/imu 与 /imu/data 的时间戳差，给出 FAST-LIVO2 的 imu_time_offset。

背景：
  - /livox/imu 在同步板 LOCAL 时基下是雷达硬件时间；
  - Xsens 驱动 time_option=1 输出主机时间（SampleTimeFine 累加）；
  - FAST-LIVO2 里 IMU 时间戳执行 stamp = msg.stamp - imu_time_offset，
    所以要把 Xsens 换到雷达时基，应填 imu_time_offset = -mean(stamp_livox - stamp_xsens)。

用法（两路 IMU 已经在跑，例如 run_livo.sh 启动后另开一个终端）：
  source /opt/ros/noetic/setup.bash
  python3 measure_imu_offset.py 10
  # 输出示例:
  #   stamp_livox - stamp_xsens = -0.8662 s (std 0.0004, n=2000)
  #   => imu_time_offset = +0.8662
  # 然后:
  IMU_TIME_OFFSET=0.8662 ./src/time_sync/scripts/run_livo.sh

注意：这个差值是「板子时间 - 主机时间」与 Xsens USB 传输延迟的合成；
      每次会话重新测，不要跨会话复用。
"""

import sys

import numpy as np
import rospy
from sensor_msgs.msg import Imu

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0

lidar_t = []
xsens_t = []


def cb_lidar(msg):
    lidar_t.append(msg.header.stamp.to_sec())


def cb_xsens(msg):
    xsens_t.append(msg.header.stamp.to_sec())


rospy.init_node("measure_imu_offset", anonymous=True)
rospy.Subscriber("/livox/imu", Imu, cb_lidar, queue_size=2000)
rospy.Subscriber("/imu/data", Imu, cb_xsens, queue_size=2000)

t0 = rospy.Time.now().to_sec()
while len(lidar_t) < 20 or len(xsens_t) < 20:
    if rospy.Time.now().to_sec() - t0 > 10:
        print("MISSING: /livox/imu=%d /imu/data=%d" % (len(lidar_t), len(xsens_t)))
        sys.exit(1)
    rospy.sleep(0.05)

# 丢掉启动瞬间，等两路稳定
n0l, n0x = len(lidar_t), len(xsens_t)
rospy.sleep(DUR)
lt = np.array(lidar_t[n0l:], dtype=float)
xt = np.array(xsens_t[n0x:], dtype=float)
if len(lt) < 20 or len(xt) < 20:
    print("数据不足: livox=%d xsens=%d" % (len(lt), len(xt)))
    sys.exit(1)

# 两路采样不同步；用均值差即可，长时间均值会抵消 200Hz 相位差
diff = lt.mean() - xt.mean()

print("stamp_livox - stamp_xsens = %+.6f s (n=%d/%d)" % (diff, len(lt), len(xt)))
print("=> imu_time_offset = %+.6f  (填 -diff)" % (-diff))
print("   建议命令: IMU_TIME_OFFSET=%.6f ./src/time_sync/scripts/run_livo.sh" % (-diff))
