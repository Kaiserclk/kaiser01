#!/usr/bin/env python3
"""
四向运动方向自检: 前进 / 后退 / 左平移 / 右平移 / 左转 / 右转

做法: 车辆必须【架空】。每个方向只给一个很短的脉冲(默认 0.5 s),
      然后等车"滑行"停下来再取样, 用里程计读数判定方向是否和指令一致。

判据(符号约定见 docs/08, 09-第 7.3 节):
  前进 vx>0   -> Δx > 0
  后退 vx<0   -> Δx < 0
  左移 vy>0   -> Δy > 0
  右移 vy<0   -> Δy < 0
  左转 wz>0   -> Δyaw > 0 (逆时针, 右手 +z)
  右转 wz<0   -> Δyaw < 0

用法:
    python3 tools/motion_check.py                 # 全部 6 项, 200 mm/s / 600 mrad/s
    python3 tools/motion_check.py --speed 150 --pulse 0.4
    python3 tools/motion_check.py --only forward,left

注意两点(实测踩到的):
  * 每开新连接先跑一次"预热-前进": 新连接后的第一条 SET_VELOCITY 之后紧接的
    RESET_ODOM 会被固件的"通信恢复清零里程计"吃掉, 不预热的话往返项也会判成"未动"。
  * 转向默认 600 mrad/s 是"能确认方向"的最低档(实测 Δyaw 280~340 mrad/0.4s);
    想转得更明显就加 --wz 800。wz 很小(≤300)时四轮等速反向的合力太小,
    打不赢轮子起动死区, 架空空转几乎不动。
"""
import argparse
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from host import Board  # noqa: E402

TESTS = [
    # 名称,        vx,  vy,  wz,   检查的轴, 期望符号
    ("前进 forward",  1,   0,   0,   "x",   +1),
    ("后退 backward", -1,  0,   0,   "x",   -1),
    ("左移 left",     0,   1,   0,   "y",   +1),
    ("右移 right",    0,  -1,   0,   "y",   -1),
    ("左转 ccw",      0,   0,   1,   "yaw", +1),
    ("右转 cw",       0,   0,  -1,   "yaw", -1),
]

AXIS_NAME = {
    "x": ("Δx(mm)", "vx"),
    "y": ("Δy(mm)", "vy"),
    "yaw": ("Δyaw(mrad)", "wz"),
}

# 认为"确实动了"的最小量(mm / mrad), 只用来区分噪声
MIN_MOVE = {"x": 5, "y": 5, "yaw": 10}

# 先只走这一项就能验出串口符号问题: 只测 前进
WARMUP = TESTS[0]


def motion(b, vx, vy, wz, pulse):
    """下发一次运动指令并保持保活 pulse 秒, 返回这段时间内采到的峰值和末次读数。"""
    b.velocity(0, 0, 0)
    b.reset_odom()
    time.sleep(0.2)
    b.enable(True, 1000)
    b.velocity(vx, vy, wz)
    peak = (0, 0, 0)
    last = {"x_mm": 0, "y_mm": 0, "yaw_mrad": 0}
    t_end = time.time() + pulse
    while time.time() < t_end:
        o = b.odom()
        last = o
        peak = (max(peak[0], abs(o["vx"])), max(peak[1], abs(o["vy"])),
                max(peak[2], abs(o["wz"])))
        b.enable(True, 1000)          # 1 s 通信保活
        time.sleep(0.04)
    b.velocity(0, 0, 0)
    return peak, last


def run_one(b, wcmd, pulse):
    """wcmd = 最终下发的 (vx mm/s, vy mm/s, wz mrad/s), 已经在调用方算好绝对值。"""
    peak, last = motion(b, *wcmd, pulse)
    time.sleep(0.4)
    o = b.odom()
    delta = {"x": o["x_mm"], "y": o["y_mm"], "yaw": o["yaw_mrad"]}
    return delta, peak, o


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--speed", type=int, default=200, help="平移/前后速度 mm/s")
    ap.add_argument("--wz", type=int, default=600, help="转向角速度 mrad/s")
    ap.add_argument("--pulse", type=float, default=0.5, help="每个方向的驱动脉冲时长 s")
    ap.add_argument("--settle", type=float, default=0.6, help="停止后等待惯性滑行的时间 s")
    ap.add_argument("--only", default="", help="逗号分隔: forward,backward,left,right,ccw,cw")
    args = ap.parse_args()

    want = [s.strip().lower() for s in args.only.split(",") if s.strip()]
    tests = [t for t in TESTS if not want or t[0].split()[1].lower() in want]
    if not tests:
        print("--only 没有匹配到任何项")
        return 2

    b = Board(args.port)
    try:
        b.clear_fault()
        b.enable(False)
        b.velocity(0, 0, 0)
        print("\n=== 四向运动自检 (车辆必须架空!) ===")
        print(f"平移/前后 {args.speed} mm/s, 转向 {args.wz} mrad/s, 每项脉冲 {args.pulse}s\n", flush=True)

        rows = []

        def one(name, sx, sy, sz, axis, want_sign, prefix="  "):
            # 转向项用绝对角速度 --wz(mrad/s), 平移/前后项乘 --speed(mm/s)
            wcmd = (0, 0, sz * args.wz) if sz else (sx * args.speed, sy * args.speed, 0)
            delta_all, peak, odom = run_one(b, wcmd, args.pulse)
            delta = delta_all[axis]
            label, _ = AXIS_NAME[axis]
            moved = abs(delta) >= MIN_MOVE[axis]
            ok = moved and (delta * want_sign > 0)
            verdict = "OK  " if ok else ("反向!" if moved else "未动?")
            print(f"{prefix}{name:14s} {label:>12s} = {delta:+7d}   "
                  f"峰值 |v|=({peak[0]:4d},{peak[1]:4d},{peak[2]:5d})  -> {verdict}",
                  flush=True)
            b.velocity(0, 0, 0)
            time.sleep(0.36)
            return (name, label, delta, peak, verdict, ok)

        try:
            # 预热: 每开一个新的 Board 连接, 第一条 SET_VELOCITY 之后的第一次
            # RESET_ODOM 会被固件的"通信恢复清零里程计"吃掉, 这里先空跑一次
            motion(b, 0, 0, 0, 0.2)
            time.sleep(0.4)

            wname, wsx, wsy, wsz, wax, wsign = WARMUP
            rows.append(one("预热-" + wname.split()[0], wsx, wsy, wsz, wax, wsign))

            for name, sx, sy, sz, axis, want_sign in tests:
                rows.append(one(name, sx, sy, sz, axis, want_sign))
        except KeyboardInterrupt:
            print("\n用户中断")
        finally:
            try:
                b.velocity(0, 0, 0)
                b.enable(False)
            except Exception:
                pass

        print("\n---- 汇总 ----")
        bad = [r for r in rows if not r[5]]
        for r in rows:
            print(f"  {'✓' if r[5] else '✗'} {r[0]:16s} {r[1]}={r[2]:+d}")
        if not bad:
            print(f"\n全部 {len(rows)} 项方向正确")
            return 0
        print(f"\n{len(bad)} 项异常: " + ", ".join(r[0] for r in bad))
        return 1
    finally:
        b.close()


if __name__ == "__main__":
    sys.exit(main())