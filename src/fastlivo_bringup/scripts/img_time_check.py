#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
图像时间戳健康检查 —— 量出「相机时钟 ↔ 主机时钟」的残余偏差与漂移。

背景：D455 关闭 global_time_enabled 后，时间戳处于 HARDWARE_CLOCK 域，
      驱动只是把它近似映射到主机时间。FAST-LIVO2 里 img_time_offset 只补偿了
      「同步板 ↔ 主机」的 Δ，相机这一段的偏差一直没有被测量过。

本脚本订阅图像话题，统计 (header.stamp - 收到时刻) 的分布与线性漂移，
并与启动时用的 img_time_offset 对比，给出残差。

用法:
  rosrun fastlivo_bringup img_time_check.py                       # 10s
  rosrun fastlivo_bringup img_time_check.py --seconds 30
  rosrun fastlivo_bringup img_time_check.py --image-topic /camera/color/image_raw

  注意 --expect-offset 是「期望的 (stamp - now)」，正常为 0；
  不要把 Δ（板子−本机，约 0.14）传进来。

判读:
  mean_offset  即 (header.stamp - 收到时刻)。正常应接近 0：驱动把相机时钟近似映射到了主机时间。
               若稳定偏离几十 ms，说明相机时钟域与主机之间有固定基差，应把该偏差
               一并计入 img_time_offset（此时 img_time_offset ≈ Δ + mean_offset）。
  drift_ppm    真实漂移率；>500ppm 意味着 10 分钟累积 > 0.3s，长跑必须重测 Δ。
  residual     实测 mean_offset 与 --expect-offset 的差；默认 expect=0，
               即「相机时间戳是否真的贴近主机时间」。
"""

import argparse
import sys
import time

import rospy
from sensor_msgs.msg import Image


def main():
    ap = argparse.ArgumentParser(description="D455 图像时间戳偏移/漂移检查")
    ap.add_argument("--image-topic", default="/camera/color/image_raw")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--expect-offset", type=float, default=0.0,
                    help="期望的 (stamp-now)，正常为 0；用于算残差")
    ap.add_argument("--warn-std", type=float, default=0.010,
                    help="抖动超过该值(秒)给告警，默认 10ms")
    args = ap.parse_args()

    rospy.init_node("img_time_check", anonymous=True, disable_signals=True)
    samples = []   # (host_time, offset)

    def cb(msg):
        now = time.time()
        samples.append((now, msg.header.stamp.toSec() - now))

    rospy.Subscriber(args.image_topic, Image, cb, queue_size=1, buff_size=2 ** 24)
    print("订阅 %s，采样 %.1fs ..." % (args.image_topic, args.seconds))
    rospy.sleep(args.seconds)

    n = len(samples)
    if n < 5:
        print("错误: 只收到 %d 帧，检查话题/驱动" % n, file=sys.stderr)
        return 1

    offs = [o for _, o in samples]
    mean = sum(offs) / n
    var = sum((o - mean) ** 2 for o in offs) / n
    std = var ** 0.5
    t0 = samples[0][0]
    span = samples[-1][0] - t0

    # 线性回归 slope（offset 随时间漂移），ppm
    ts = [t - t0 for t, _ in samples]
    mt = sum(ts) / n
    mo = mean
    num = sum((t - mt) * (o - mo) for (t, _), o in zip(samples, offs))
    den = sum((t - mt) ** 2 for t in ts)
    slope = num / den if den > 0 else 0.0
    drift_ppm = slope * 1e6

    dt = [samples[i + 1][0] - samples[i][0] for i in range(n - 1)]
    dt.sort()
    rate = (n - 1) / span if span > 0 else 0.0

    print("---------------------------------------------------------------")
    print("帧数            : %d (%.1f Hz, 跨度 %.2fs)" % (n, rate, span))
    print("帧间隔 中位/最大: %.1f / %.1f ms" % (dt[len(dt) // 2] * 1e3, dt[-1] * 1e3))
    print("stamp-now 均值  : %+.4f s" % mean)
    print("stamp-now 抖动  : %.2f ms (std)" % (std * 1e3))
    print("漂移            : %+.1f ppm  (10 分钟累积 %+.0f ms)"
          % (drift_ppm, drift_ppm * 600 / 1000.0))
    print("最差采样        : min %+.4f s / max %+.4f s" % (min(offs), max(offs)))

    rc = 0
    residual = mean - args.expect_offset
    print("相对 expect=%+.4f 的残差: %+.4f s" % (args.expect_offset, residual))
    if abs(residual) > 0.030:
        print("  ⚠ 残差 > 30ms，超过一帧(33ms)的 90%%：相机时钟与主机有固定基差，")
        print("    应把它并入 img_time_offset（≈ Δ + %.4f），否则图像/雷达会错配" % residual)
        rc = 1
    if std > args.warn_std:
        print("  ⚠ 抖动 %.1f ms > %.1f ms：相机流不稳或 CPU 抢占，VIO 会掉帧"
              % (std * 1e3, args.warn_std * 1e3))
        rc = 1
    if abs(drift_ppm) > 500:
        print("  ⚠ 漂移 %.0f ppm：长跑必须中途重测 Δ" % drift_ppm)
        rc = 1
    if rc == 0:
        print("结论: 时间戳链路正常")
    return rc


if __name__ == "__main__":
    sys.exit(main())
