#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
TimeSyncV2 (南京妙玄) 同步板控制脚本 —— 无 GNSS 的 LOCAL 时基模式。

功能:
  status    查询板子当前状态 (TIME/IO/CAMERA/RADAR/LINK/CONFIG)
  start     停止所有输出 -> 设置 LOCAL 时间(对齐本机) -> 启动 MID360 PPS/RMC -> 启动相机触发
  stop      停止相机 / 雷达 / LINK 输出
  measure   测量板子本地时间与本机时间的固定偏差 delta (秒), 供 img_time_offset 使用
  raw       直接发送一条命令 (调试用)

依赖: 仅 Python3 标准库 (termios/select), 不需要 pyserial。

常用:
  python3 time_sync_board.py status
  python3 time_sync_board.py start
  python3 time_sync_board.py measure
  python3 time_sync_board.py stop

注意:
  * 板子 LEVEL 拨杆必须恰好打开 1V8 (D455 同步口为 1.8V 逻辑), 不能是 3V3。
  * TIMEMODE 的秒值在板内 PPS 边沿生效, 因此板子时间与本机时间会残留 0~1s 的固定偏差,
    每次会话用 measure 测一次, 折算进 FAST-LIVO2 的 time_offset/img_time_offset。
  * 修改时间模式前必须先停掉所有输出 (DISABLE / RADARARM 0 / LINKARM 0)。
"""

import argparse
import fcntl
import glob
import json
import os
import re
import select
import struct
import subprocess
import sys
import termios
import time

QUERY_CMDS = {
    "TIME", "IO", "CAMERA", "RADAR", "LINK", "SERIAL", "STATUS",
    "CAPTURE", "CONFIG", "HELP", "RMCOUT", "ROUTING",
}


class BoardError(RuntimeError):
    pass


def find_port(explicit=None):
    if explicit:
        if not os.path.exists(explicit):
            raise BoardError("串口不存在: %s" % explicit)
        return explicit
    unmatched = []
    for dev in sorted(glob.glob("/dev/ttyACM*")):
        try:
            out = subprocess.check_output(
                ["udevadm", "info", "-q", "property", "-n", dev],
                text=True, stderr=subprocess.DEVNULL, timeout=2)
        except Exception:
            out = ""
        if "Time_Sync_V2" in out or "Time Sync V2" in out:
            return dev
        unmatched.append(dev)
    # 只在系统里恰好有一个 CDC 设备时才回落到它（并明确告警）。
    # 有多个可疑设备时拒绝猜测，避免把 TIMEMODE/CAMCFG 发给别的 CDC 设备。
    if len(unmatched) == 1:
        print("警告: %s 的 udev 信息里没有 Time_Sync_V2，按唯一 CDC 设备使用；"
              "如果这不是同步板，请用 --port 指定" % unmatched[0], file=sys.stderr)
        return unmatched[0]
    if unmatched:
        raise BoardError("检测到多个 /dev/ttyACM* 但都不像同步板: %s，请用 --port 指定"
                         % ", ".join(unmatched))
    raise BoardError("未找到同步板串口 (/dev/ttyACM*)")


def parse_kv(line):
    """把 'TIME a=1 b=2' 解析成 {'a':'1','b':'2'}"""
    out = {}
    for tok in line.split()[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def as_int(kv, key, default=None):
    try:
        return int(kv[key], 0)
    except (KeyError, ValueError):
        return default


def as_float(kv, key, default=None):
    try:
        return float(kv[key])
    except (KeyError, ValueError):
        return default


class Board(object):
    def __init__(self, port, timeout=1.5, verbose=False):
        self.port = port
        self.timeout = timeout
        self.verbose = verbose
        self.fd = None
        self.open()

    # ---------- low level ----------
    def open(self):
        self.fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0                                   # iflag
        attrs[1] = 0                                   # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0                                   # lflag
        attrs[4] = attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        try:
            fcntl.ioctl(self.fd, termios.TIOCMBIS, struct.pack("I", 0x002))  # DTR on
        except Exception:
            pass
        time.sleep(0.1)
        self._drain()

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            finally:
                self.fd = None

    def _drain(self):
        try:
            while True:
                if not os.read(self.fd, 65536):
                    break
        except BlockingIOError:
            pass
        except OSError:
            pass

    def cmd(self, command, timeout=None):
        """发送一条命令, 返回 (响应行, 原始文本)"""
        timeout = timeout or self.timeout
        tokens = command.split()
        is_query = len(tokens) == 1 and tokens[0].upper() in QUERY_CMDS
        prefixes = [tokens[0].upper()] if is_query else ["OK", "ERR"]

        self._drain()
        try:
            os.write(self.fd, (command + "\r\n").encode("ascii"))
        except OSError as exc:
            raise BoardError("串口写入失败: %s" % exc)

        deadline = time.monotonic() + timeout
        buf = b""
        matched = None
        while time.monotonic() < deadline:
            r, _, _ = select.select([self.fd], [], [], 0.005)
            if not r:
                continue
            try:
                data = os.read(self.fd, 65536)
            except BlockingIOError:
                continue
            except OSError as exc:
                raise BoardError("串口读取失败: %s" % exc)
            if not data:
                continue
            buf += data
            text = buf.decode("utf-8", "replace").replace("\r", "\n")
            # 最后一段可能还没收到换行, 不能当作完整行, 否则长回包会被截断误匹配
            complete_lines = text.split("\n")[:-1]
            for raw in complete_lines:
                line = raw.strip()
                if not line:
                    continue
                for p in prefixes:
                    if line == p or line.startswith(p + " ") or line.startswith(p + ":"):
                        matched = line
                if matched:
                    break
            if matched:
                self._drain()
                break
        text = buf.decode("utf-8", "replace").strip()
        if matched is None:
            raise BoardError("命令超时: %r (收到: %r)" % (command, text))
        return matched, text

    def query(self, command, timeout=None):
        line, _ = self.cmd(command, timeout=timeout)
        if not line.upper().startswith(command.split()[0].upper()):
            raise BoardError("查询 %s 返回异常: %s" % (command, line))
        return parse_kv(line)

    def set(self, command, timeout=None):
        line, _ = self.cmd(command, timeout=timeout)
        if line.upper().startswith("ERR"):
            raise BoardError("%s 被拒绝: %s" % (command, line))
        return line

    # ---------- high level ----------
    def time_status(self):
        return self.query("TIME")

    def is_local_time(self):
        t = self.time_status()
        return t.get("mode") == "LOCAL" and t.get("time_valid") == "1"

    def stop_all(self):
        self.set("DISABLE")
        self.set("RADARARM 0")
        self.set("LINKARM 0")

    def save(self, timeout=5.0):
        """请求保存配置并等待 state=SAVED"""
        self.set("SAVE")
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            cfg = self.query("CONFIG")
            if cfg.get("state") == "SAVED":
                return cfg
            time.sleep(0.3)
        raise BoardError("配置保存超时: %s" % cfg)

    def set_local_time(self, wait=2.0):
        """把板子本地日历设置到本机时间附近 (整秒, PPS 边沿生效)"""
        if not self.is_local_time():
            self.set_local_time_mode()
        target = int(time.time()) + 1
        self.set("TIMEMODE LOCAL %d" % target)
        time.sleep(wait)
        t = self.time_status()
        if t.get("mode") != "LOCAL" or t.get("time_valid") != "1":
            raise BoardError("切换 LOCAL 时间后状态异常: %s" % t)
        now = as_int(t, "time_now")
        if now is None:
            raise BoardError("TIME 未返回 time_now")
        print("  [time] mode=LOCAL time_valid=1 time_now=%d (本机 %d, 差 %+d s)"
              % (now, int(time.time()), now - int(time.time())))
        return t

    def set_local_time_mode(self):
        self.set("TIMEMODE LOCAL")
        time.sleep(0.3)

    def start_radar(self, wait=3.0):
        self.set("RADAR MID360")
        self.set("RADARARM 1")
        time.sleep(wait)
        r = self.query("RADAR")
        if r.get("profile") != "MID360" or r.get("active") != "1":
            raise BoardError("雷达同步未启动: %s" % r)
        c0 = (as_int(r, "pps_count", 0), as_int(r, "rmc_count", 0))
        time.sleep(1.2)
        r = self.query("RADAR")
        c1 = (as_int(r, "pps_count", 0), as_int(r, "rmc_count", 0))
        if c1[0] <= c0[0] or c1[1] <= c0[1]:
            raise BoardError("PPS/RMC 计数未增长: %s -> %s" % (c0, c1))
        print("  [radar] profile=MID360 active=1 pps+%d rmc+%d (1.2s)"
              % (c1[0] - c0[0], c1[1] - c0[1]))
        return c1

    def configure_camera(self, channel=1, hz=30.0, phase_us=0.0, width_us=100.0):
        freq_mhz = int(round(hz * 1000.0))
        phase_ns = int(round(phase_us * 1000.0))
        width_ns = int(round(width_us * 1000.0))
        self.set("CAMCFG %d %d %d %d" % (channel, freq_mhz, phase_ns, width_ns))
        self.set("CAMENABLE %d 1" % channel)
        time.sleep(0.3)
        c = self.query("CAMERA")
        if not (as_int(c, "enabled", 0) & (1 << (channel - 1))):
            raise BoardError("相机通道 %d 未使能: %s" % (channel, c))
        if c.get("engine") != "ACTIVE":
            raise BoardError("相机触发引擎未运行: %s" % c)
        return c

    def level_info(self):
        io = self.query("IO")
        f1 = as_int(io, "force1v8", 0)
        f3 = as_int(io, "force3v3", 0)
        if f1 and not f3:
            return "1.8V (OK for D455)"
        if f3 and not f1:
            return "3.3V (!! D455 需要 1.8V, 请检查拨杆)"
        return "OFF/CONFLICT (force1v8=%d force3v3=%d)" % (f1, f3)


def measure_delta(board, seconds=6.0, poll=0.006):
    """
    测量 板子时间 - 本机时间 的固定偏差 delta(秒)。
    原理: 轮询 TIME, 检测 time_now 跳变(板内 PPS 边沿), 取前后两次采样的中点作为边沿时刻。
    返回 (delta, std, samples)
    """
    if not board.is_local_time():
        raise BoardError("当前不是 LOCAL 有效时间, 先执行 start")
    samples = []
    last_val = None
    last_host = None
    deadline = time.monotonic() + seconds
    count = 0
    while time.monotonic() < deadline:
        t0 = time.time()
        line, _ = board.cmd("TIME", timeout=0.4)
        host = 0.5 * (t0 + time.time())
        kv = parse_kv(line)
        val = as_int(kv, "time_now")
        count += 1
        if val is not None and last_val is not None and val == last_val + 1:
            edge_host = 0.5 * (last_host + host)
            delta = val - edge_host          # 边沿处板子时间 = val (整秒)
            samples.append(delta)
        last_val = val
        last_host = host
        time.sleep(poll)
    if not samples:
        raise BoardError("未捕捉到秒跳变, 请重试 (查询 %d 次)" % count)
    mean = sum(samples) / len(samples)
    var = sum((s - mean) ** 2 for s in samples) / len(samples)
    return mean, var ** 0.5, samples


# ---------------------------------------------------------------- commands
def cmd_status(board, args):
    print("port: %s" % board.port)
    for name in ("TIME", "IO", "CAMERA", "RADAR", "LINK", "CONFIG"):
        line, _ = board.cmd(name)
        print("%-7s %s" % (name, line))

    t = board.query("TIME")
    c = board.query("CAMERA")
    r = board.query("RADAR")
    print("\n摘要:")
    print("  时间: mode=%s time_valid=%s time_now=%s (本机 %d)"
          % (t.get("mode"), t.get("time_valid"), t.get("time_now"), int(time.time())))
    print("  电平: %s" % board.level_info())
    print("  相机: ch1=%s ch2=%s ch3=%s ch4=%s enabled=0x%x engine=%s"
          % (c.get("ch1"), c.get("ch2"), c.get("ch3"), c.get("ch4"),
             as_int(c, "enabled", 0), c.get("engine")))
    print("  雷达: profile=%s active=%s pps=%s rmc=%s"
          % (r.get("profile"), r.get("active"), r.get("pps_count"), r.get("rmc_count")))

    if t.get("mode") == "LOCAL" and t.get("time_valid") == "1":
        try:
            delta, std, samples = measure_delta(board, seconds=args.measure_seconds)
            print("  偏差: delta(板-机) = %+.4f s  (std %.4f, n=%d)"
                  % (delta, std, len(samples)))
            print("        -> img_time_offset 基准 ≈ %+.4f s  (还需减去相机触发->时间戳的延迟)"
                  % delta)
        except BoardError as exc:
            print("  偏差: 测量失败 (%s)" % exc)
    else:
        print("  偏差: 当前非 LOCAL 有效时间, 无法测量")


def cmd_start(board, args):
    # 先查电平：D455 的外部同步口是 1.8V 逻辑，3.3V 会打坏相机口
    level = board.level_info()
    if level.startswith("3.3V"):
        raise BoardError(
            "LEVEL 拨杆当前为 3.3V (%s)，D455 同步口只接受 1.8V，已拒绝启动。"
            "请把 LEVEL 改成 1V8 后重试" % level)
    print("[0/4] 电平: %s" % level)

    print("[1/4] 停止所有输出")
    board.stop_all()

    print("[2/4] 设置 LOCAL 时基")
    if not board.is_local_time():
        board.set_local_time_mode()
    board.set_local_time()

    if args.radar:
        print("[3/4] 启动 MID-360 PPS/RMC")
        board.start_radar()
    else:
        print("[3/4] 跳过雷达")

    if args.camera:
        print("[4/4] 启动相机触发 (CAM%d %.3fHz, %gus 高电平)"
              % (args.channel, args.hz, args.width_us))
        level = board.level_info()
        print("  电平: %s" % level)
        c = board.configure_camera(args.channel, args.hz, args.phase_us, args.width_us)
        print("  CAM%d=%s enabled=0x%x engine=%s"
              % (args.channel, c.get("ch%d" % args.channel),
                 as_int(c, "enabled", 0), c.get("engine")))
    else:
        print("[4/4] 跳过相机")

    board.save()
    print("\n完成。当前状态:")
    cmd_status(board, args)


def cmd_stop(board, args):
    board.stop_all()
    time.sleep(0.3)
    c = board.query("CAMERA")
    r = board.query("RADAR")
    l = board.query("LINK")
    print("相机 enabled=0x%x engine=%s | 雷达 active=%s | LINK active=%s"
          % (as_int(c, "enabled", 0), c.get("engine"),
             r.get("active"), l.get("active")))
    ok = (as_int(c, "enabled", 0) == 0 and r.get("active") == "0")
    board.save()
    print("OK" if ok else "警告: 仍有输出未关闭, 请复查")
    return 0 if ok else 1


def cmd_measure(board, args):
    if not board.is_local_time():
        raise BoardError("当前不是 LOCAL 有效时间, 先执行 start")
    delta, std, samples = measure_delta(board, seconds=args.seconds)
    print("delta(板-机) = %+.4f s, std=%.4f s, samples=%d" % (delta, std, len(samples)))
    print("samples:", " ".join("%+.4f" % s for s in samples))
    print("建议: img_time_offset —— RGB 走外部触发时填 delta-触发→接收延迟；"
          "RGB 自由运行(本项目)时直接填 delta = %+.4f s" % delta)
    if args.json:
        print(json.dumps({"delta": delta, "std": std, "samples": samples}))


def main():
    ap = argparse.ArgumentParser(description="TimeSyncV2 同步板控制 (LOCAL 时基)")
    ap.add_argument("--port", default=None, help="串口, 默认自动识别 (Time_Sync_V2)")
    ap.add_argument("--verbose", action="store_true")
    sub = ap.add_subparsers(dest="command")

    p = sub.add_parser("status", help="查询状态")
    p.add_argument("--measure-seconds", type=float, default=4.0)
    p.set_defaults(func=cmd_status)

    p = sub.add_parser("start", help="LOCAL 时基 + 雷达 + 相机触发")
    p.add_argument("--no-radar", dest="radar", action="store_false")
    p.add_argument("--no-camera", dest="camera", action="store_false")
    p.add_argument("--channel", type=int, default=1, choices=(1, 2, 3, 4))
    p.add_argument("--hz", type=float, default=30.0)
    p.add_argument("--phase-us", type=float, default=0.0)
    p.add_argument("--width-us", type=float, default=100.0)
    p.add_argument("--measure-seconds", type=float, default=4.0)
    p.set_defaults(func=cmd_start)

    p = sub.add_parser("stop", help="停止相机/雷达/LINK 输出")
    p.set_defaults(func=cmd_stop)

    p = sub.add_parser("measure", help="测量板子-本机固定偏差")
    p.add_argument("--seconds", type=float, default=6.0)
    p.add_argument("--json", action="store_true")
    p.set_defaults(func=cmd_measure)

    p = sub.add_parser("raw", help="发送一条原始命令")
    p.add_argument("line")
    p.set_defaults(func=lambda b, a: print(b.cmd(a.line)[1]))

    args = ap.parse_args()
    if not getattr(args, "func", None):
        ap.print_help()
        return 2

    try:
        port = find_port(args.port)
    except BoardError as exc:
        print("错误: %s" % exc, file=sys.stderr)
        return 2

    board = Board(port, verbose=args.verbose)
    try:
        print("# TimeSyncV2 @ %s" % board.port)
        rc = args.func(board, args)
        return rc or 0
    except BoardError as exc:
        print("错误: %s" % exc, file=sys.stderr)
        return 1
    finally:
        board.close()


if __name__ == "__main__":
    sys.exit(main())
