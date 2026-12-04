#!/usr/bin/env python3
"""
RRC V1.1 电机 / 编码器排查工具

两个子命令, 用来把"电机不转"和"编码器没读数"分开:

  hand   被动检测: 不驱动电机, 只读编码器。你用手逐个转轮子, 看哪个有读数。
         有读数 = 编码器 + 引脚 + 定时器 都好; 没读数 = 编码器链路有问题。

  drive  主动检测: 依次给每个电机一个小占空比(开环), 同时读编码器。
         - 轮子转 + 有读数  -> OK
         - 轮子转 + 无读数  -> 编码器/线束问题
         - 轮子不转          -> PWM/驱动/电机电源问题

用法(车辆必须架空!):
    python3 tools/motor_probe.py hand
    python3 tools/motor_probe.py drive --duty 150 --secs 1.2
    python3 tools/motor_probe.py drive --only 1,2          # 只测 M1 M2
"""
import argparse
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from host import Board, find_board_port, STATUS_TEXT  # noqa: E402

# 实测转动阈值(mm/s), 低于此值认为"没转"
MOVE_MM_S = 20

NAMES = ["M1", "M2", "M3", "M4"]


def fmt(vals, peaks=None):
    cols = []
    for i, v in enumerate(vals):
        p = f"/{peaks[i]:+5.0f}" if peaks is not None else ""
        cols.append(f"{NAMES[i]} {v:+5.0f}{p:>7s}")
    return "  ".join(cols)


def cmd_hand(b, secs, out=None):
    print("\n=== 被动编码器检测(不驱动电机) ===")
    print("请用手慢慢转动每个轮子(约半圈即可), 每个轮子转 1-2 秒。")
    print("先按 M1 -> M2 -> M3 -> M4 的顺序, 方便我们对应位置。")
    print("Ctrl-C 结束。\n")

    peaks = [0.0] * 4
    t0 = time.time()
    t_end = t0 + secs if secs > 0 else float("inf")
    last_print = 0.0
    last_dump = 0.0
    try:
        while time.time() < t_end:
            v = b.wheel_speed()["wheel_mm_s"]
            for i in range(4):
                if abs(v[i]) > abs(peaks[i]):
                    peaks[i] = float(v[i])
            now = time.time()
            if now - last_print > 0.1:
                last_print = now
                sys.stdout.write("\r" + fmt(v, peaks) + "   ")
                sys.stdout.flush()
            if out and now - last_dump > 0.5:
                last_dump = now
                try:
                    with open(out, "w") as f:
                        import json
                        json.dump({"t": round(now - t0, 2), "inst": v,
                                   "peaks": peaks}, f)
                except OSError:
                    pass
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass

    print("\n")
    print("---- 被动检测结果 ----")
    bad = []
    for i in range(4):
        ok = abs(peaks[i]) >= 5.0
        print(f"  {NAMES[i]}: 峰值 {peaks[i]:+8.1f} mm/s   {'有读数 ✓' if ok else '无读数 ✗'}")
        if not ok:
            bad.append(NAMES[i])
    if bad:
        print(f"\n  {', '.join(bad)} 没有编码器读数 -> 检查该电机编码器线束(XOR/编码器口)")
    else:
        print("\n  四路编码器全部有读数, 问题只在电机驱动侧。")
    return 0


def cmd_drive(b, duty, secs, only, wait_enter):
    ids = only if only else [0, 1, 2, 3]
    print(f"\n=== 主动驱动检测  占空比 {duty/10:.1f}%  每个 {secs:.1f}s ===")
    print("车辆必须架空! 车轮会转。\n")

    b.clear_fault()
    res = {}
    peaks = [0.0] * 4

    for idx in ids:
        if wait_enter:
            input(f"按回车驱动 {NAMES[idx]} ...")
        # 每次只驱动一个, 其余强制 0
        d = [0, 0, 0, 0]
        d[idx] = int(duty)
        st = b.enable(True, 5000)
        st2 = b.wheel_duty(*d)
        if st2 != "OK":
            print(f"  {NAMES[idx]} 下发失败: {st2}")
            b.enable(False)
            continue

        peak = 0.0
        t_end = time.time() + secs
        while time.time() < t_end:
            v = b.wheel_speed()["wheel_mm_s"]   # 同时充当保活帧
            if abs(v[idx]) > abs(peak):
                peak = float(v[idx])
            if abs(v[idx]) > abs(peaks[idx]):
                peaks[idx] = float(v[idx])
            time.sleep(0.03)

        b.wheel_duty(0, 0, 0, 0)
        b.enable(False)
        res[idx] = peak
        print(f"  {NAMES[idx]}: 占空比 {duty/10:+.1f}%  ->  编码器峰值 {peak:+8.1f} mm/s"
              f"   {'转动 ✓' if abs(peak) >= MOVE_MM_S else '无读数 ✗'}")
        time.sleep(0.3)

    print("\n---- 主动检测汇总 ----")
    moved, silent, dead = [], [], []
    for idx in ids:
        v = res.get(idx, 0.0)
        if abs(v) >= MOVE_MM_S:
            moved.append(f"{NAMES[idx]}({v:+.0f})")
        else:
            silent.append(NAMES[idx])
    print(f"  有编码器读数: {', '.join(moved) if moved else '无'}")
    if silent:
        print(f"  无编码器读数: {', '.join(silent)}")
        print("  ↳ 若你看到轮子其实转了, 就是编码器问题; 若没转, 是 PWM/电源问题。")
    return 0



def cmd_threshold(b, step=40, top=480, dwell=0.5, only=None):
    """逐级提高占空比, 找到每个电机能起动的最小占空比(静摩擦死区)。"""
    ids = only if only else [0, 1, 2, 3]
    print(f"\n=== 起动死区测量  步进 {step/10:.0f}%  每级 {dwell:.1f}s ===")
    print("车辆必须架空!\n")
    b.clear_fault()
    out = {}
    for idx in ids:
        start = None
        b.enable(True, 10000)
        for d in range(step, top + 1, step):
            duty = [0, 0, 0, 0]
            duty[idx] = d
            b.wheel_duty(*duty)
            peak = 0.0
            t_end = time.time() + dwell
            while time.time() < t_end:
                v = b.wheel_speed()["wheel_mm_s"]
                if abs(v[idx]) > abs(peak):
                    peak = float(v[idx])
                time.sleep(0.02)
            if abs(peak) >= MOVE_MM_S:
                start = d
                break
        b.wheel_duty(0, 0, 0, 0)
        b.enable(False)
        out[idx] = start
        print(f"  {NAMES[idx]}: 起动占空比 {('%d (%+.0f%%)' % (start, start/10)) if start else '在 %d 内未起动' % top}"
              f"   峰值 {peak:+7.1f} mm/s")
        time.sleep(0.3)

    print("\n---- 汇总 ----")
    for idx in ids:
        s = out.get(idx)
        print(f"  {NAMES[idx]}: {('需要 >= ' + str(s/10) + '% 才能起动') if s else '未起动'}")
    return 0



def cmd_curve(b, duties, dwell=0.6, only=None):
    """扫描占空比 -> 实测转速, 用于标定前馈和死区。"""
    ids = only if only else [0, 1, 2, 3]
    print(f"\n=== 占空比-转速曲线  {[d/10 for d in duties]}%  每点 {dwell:.1f}s ===")
    b.clear_fault()
    table = {}
    for idx in ids:
        row = []
        b.enable(True, 20000)
        for d in duties:
            duty = [0, 0, 0, 0]
            duty[idx] = d
            b.wheel_duty(*duty)
            time.sleep(0.25)
            acc = []
            t_end = time.time() + dwell
            while time.time() < t_end:
                v = b.wheel_speed()["wheel_mm_s"]
                acc.append(v[idx])
                time.sleep(0.02)
            row.append(sum(acc) / len(acc) if acc else 0.0)
        b.wheel_duty(0, 0, 0, 0)
        b.enable(False)
        table[idx] = row
        print(f"  {NAMES[idx]}: " + "  ".join(f"{d/10:.0f}%:{v:+7.0f}" for d, v in zip(duties, row)))
        time.sleep(0.3)

    print("\n---- 线性拟合(mm/s 每 1% 占空比) ----")
    for idx in ids:
        pts = [(d / 10.0, v) for d, v in zip(duties, table[idx]) if abs(v) > MOVE_MM_S]
        if len(pts) < 2:
            print(f"  {NAMES[idx]}: 数据不足")
            continue
        n = len(pts)
        sx = sum(x for x, _ in pts); sy = sum(y for _, y in pts)
        sxx = sum(x * x for x, _ in pts); sxy = sum(x * y for x, y in pts)
        k = (n * sxy - sx * sy) / (n * sxx - sx * sx)
        c = (sy - k * sx) / n
        print(f"  {NAMES[idx]}: {k:+8.1f} mm/s 每 1%   截距 {c:+7.0f} mm/s")
    return 0



def cmd_dir(b, duty=250, secs=3.5, rounds=1, delay=0.0):
    """逐个电机正转, 用蜂鸣器报编号(M1 响 1 声 ... M4 响 4 声), 方便肉眼确认转向。

    每一轮: 响 N 声(M<N>) -> 低音长鸣(马上要转) -> 转 secs 秒 -> 停 2 秒。
    rounds > 1 时重复多轮, 方便人晚一点开始看也能看到完整的一轮。
    """
    print(f"\n=== 转向确认  共 {rounds} 轮 ===")
    print("节奏: 响 N 声 = M<N>, 接着低音长鸣 = 马上转, 然后该轮子转 %.1f 秒。" % secs)
    print("看轮子最上面往车头还是往车尾动。\n", flush=True)
    if delay > 0:
        print(f"倒计时 {delay:.0f} 秒后开始(可以先站好位置看轮子)...", flush=True)
        time.sleep(delay)
    b.clear_fault()
    for r in range(rounds):
        if rounds > 1:
            print(f"---- 第 {r+1}/{rounds} 轮 ----", flush=True)
        for idx in range(4):
            b.buzzer(2400, 120)
            time.sleep(0.35)
            for _ in range(idx):
                b.buzzer(2400, 120)
                time.sleep(0.35)
            time.sleep(0.8)
            b.buzzer(1000, 300)          # 低音 = 马上开始转
            time.sleep(0.45)

            b.enable(True, 10000)
            duty_v = [0, 0, 0, 0]
            duty_v[idx] = duty
            b.wheel_duty(*duty_v)
            peak = 0.0
            t_end = time.time() + secs
            while time.time() < t_end:
                v = b.wheel_speed()["wheel_mm_s"]
                if abs(v[idx]) > abs(peak):
                    peak = float(v[idx])
                time.sleep(0.03)
            b.wheel_duty(0, 0, 0, 0)
            b.enable(False)
            print(f"  M{idx+1} ({idx+1} 声) 转完: {duty/10:.0f}% -> {peak:+.0f} mm/s", flush=True)
            time.sleep(2.0)
    b.buzzer(1800, 700)
    print("\n全部完成。", flush=True)
    return 0


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)

    p1 = sub.add_parser("hand", help="被动: 手转轮子看编码器")
    p1.add_argument("--port", default=None)
    p1.add_argument("--secs", type=float, default=0, help="0 = 直到 Ctrl-C")
    p1.add_argument("--out", default=None, help="实时结果写到 JSON 文件")

    p2 = sub.add_parser("drive", help="主动: 依次驱动每个电机")
    p2.add_argument("--port", default=None)
    p2.add_argument("--duty", type=int, default=150, help="千分比, 150 = 15%%")
    p2.add_argument("--secs", type=float, default=1.2)
    p2.add_argument("--only", default="", help="如 1,2 表示只测 M1 M2 (从 1 开始编号)")
    p2.add_argument("--wait", action="store_true", help="每个电机前等回车")

    p3 = sub.add_parser("threshold", help="测每个电机的起动占空比")
    p3.add_argument("--port", default=None)
    p3.add_argument("--step", type=int, default=40)
    p3.add_argument("--top", type=int, default=480)
    p3.add_argument("--dwell", type=float, default=0.5)

    p4 = sub.add_parser("curve", help="扫占空比-转速曲线")
    p4.add_argument("--port", default=None)
    p4.add_argument("--duties", default="100,150,200,250,300,400,500")

    p5 = sub.add_parser("dir", help="蜂鸣器报编号, 逐个正转确认方向")
    p5.add_argument("--port", default=None)
    p5.add_argument("--duty", type=int, default=250)
    p5.add_argument("--rounds", type=int, default=1)
    p5.add_argument("--delay", type=float, default=0.0)

    args = ap.parse_args()
    port = args.port or find_board_port()
    if not port:
        print("找不到控制板串口")
        return 1
    b = Board(port)
    print(f"板子: {port}  固件 {b.ping()['fw']}")
    try:
        if args.cmd == "dir":
            return cmd_dir(b, args.duty, rounds=args.rounds, delay=args.delay)
        if args.cmd == "curve":
            return cmd_curve(b, [int(x) for x in args.duties.split(",")])
        if args.cmd == "threshold":
            return cmd_threshold(b, args.step, args.top, args.dwell)
        if args.cmd == "hand":
            return cmd_hand(b, args.secs, args.out)
        only = [int(x) - 1 for x in args.only.split(",") if x.strip()] if args.only else []
        return cmd_drive(b, args.duty, args.secs, only, args.wait)
    finally:
        try:
            b.wheel_duty(0, 0, 0, 0)
            b.enable(False)
        except Exception:
            pass
        b.close()


if __name__ == "__main__":
    sys.exit(main())