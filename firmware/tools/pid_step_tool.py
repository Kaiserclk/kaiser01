#!/usr/bin/env python3
"""
PID 阶跃测试与整定工具(四轮架空)

三个子命令:

  step    阶跃测试: 给若干目标速度, 记录响应, 报告 超调/稳态误差/上升时间/RMS。
          可选把 4 轮速度一起打印, 用来判断"是速度环的问题还是单个轮子的问题"。
              python3 tools/pid_step_tool.py step --targets 100,200,300,400
              python3 tools/pid_step_tool.py step --targets 200 --kp 0.4 --ki 0.005 --wheels

  sweep   批量试多组 PID, 自动排名(超调/稳态/跟踪误差加权), 不写 Flash。
              python3 tools/pid_step_tool.py sweep
              python3 tools/pid_step_tool.py sweep --candidates 0.3:0.0035,0.4:0.005

  curve   占空比-转速曲线(开环, 只驱动 M1), 用来标定前馈和起动死区。
              python3 tools/pid_step_tool.py curve

原理与注意:
  * 用 0x23 SET_PID 在线改 PID(掉电恢复默认), 0x70 带 8 s 通信超时避免误停;
  * 速度取 0x31 GET_ODOM 里的 vx(固件 200 Hz 正解), 比轮询 0x20 更干净;
  * 每段阶跃前先给 0 保持 0.8 s, 阶跃保持 1.4 s, 稳态取最后 0.35 s;
  * 结束时一定会把 PID 恢复成进程序时的值, 并把电机停掉。
"""
import argparse
import json
import math
import struct
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from host import Board  # noqa: E402

MSG_SET_PID = 0x23
MSG_GET_PID = 0x24
MSG_SET_VELOCITY = 0x30
MSG_GET_ODOM = 0x31
MSG_SET_WHEEL_DUTY = 0x22
MSG_MOTOR_ENABLE = 0x70
MSG_CLEAR_FAULT = 0x72

CANDIDATES = [(0.30, 0.0035), (0.30, 0.0035), (0.40, 0.005), (0.45, 0.006),
              (0.50, 0.008), (0.60, 0.010)]


# ---------------------------------------------------------------- 通信封装
def set_pid(b, kp, ki, kd=0.0):
    return b.request(MSG_SET_PID, struct.pack("<3f", kp, ki, kd))[0]


def get_pid(b):
    _st, pl = b.request(MSG_GET_PID)
    return struct.unpack_from("<3f", pl, 0)


def cmd_vx(b, vx):
    return b.request(MSG_SET_VELOCITY, struct.pack("<3h", int(vx), 0, 0))[0]


def odom_vx(b):
    _st, pl = b.request(MSG_GET_ODOM)
    vx, _vy, _wz = struct.unpack_from("<3h", pl, 12)
    return float(vx)


def wheel_speeds(b):
    return list(b.wheel_speed()["wheel_mm_s"])


# ---------------------------------------------------------------- 阶跃
def step(b, target, pre=0.8, hold=1.5, rate_hz=100.0, wheels=False):
    cmd_vx(b, 0)
    t_end = time.time() + pre
    while time.time() < t_end:
        odom_vx(b)                                  # 兼作保活
        time.sleep(1.0 / rate_hz)
    t0 = time.time()
    samples, wh = [], []
    t_end = t0 + hold
    while time.time() < t_end:
        cmd_vx(b, target)
        samples.append((time.time() - t0, odom_vx(b)))
        if wheels:
            wh.append((time.time() - t0, wheel_speeds(b)))
        time.sleep(1.0 / rate_hz)
    cmd_vx(b, 0)
    time.sleep(0.2)
    return samples, wh


def analyze(samples, target, band=0.05, quant=15.0):
    steady = [v for t, v in samples if t >= samples[-1][0] - 0.35]
    ss = sum(steady) / len(steady) if steady else 0.0
    ess = abs(ss - target) / abs(target) * 100.0
    peak = max((v for _, v in samples), default=0) if target > 0 else min(
        (v for _, v in samples), default=0)
    over = max(0.0, (peak - target) / abs(target) * 100.0)
    t10 = t90 = None
    for t, v in samples:
        r = v / target
        if t10 is None and r >= 0.1:
            t10 = t
        if t90 is None and r >= 0.9:
            t90 = t
            break
    tr = t90 - t10 if (t10 is not None and t90 is not None) else None
    settle = None
    run = None
    for t, v in samples:
        if abs(v - target) <= abs(target) * band + quant:
            if run is None:
                run = t
        else:
            run = None
    if run is not None:
        settle = run
    rms = math.sqrt(sum((v - target) ** 2 for _, v in samples) / len(samples))
    return dict(ss=ss, ess=ess, over=over, tr=tr, settle=settle, rms=rms)


def fmt(m, target):
    return (f"{target:4d}: 实测 {m['ss']:6.1f}  稳态误差 {m['ess']:5.1f}%  "
            f"超调 {m['over']:5.1f}%  上升 {(m['tr'] if m['tr'] is not None else -1):.2f}s  "
            f"调节 {(m['settle'] if m['settle'] is not None else -1):.2f}s  RMS {m['rms']:5.1f}")


# ---------------------------------------------------------------- 结果输出
def report_wheels(wh):
    """四轮速度的均值/标准差, 判断是环的问题还是轮子的问题"""
    if not wh:
        return
    n = len(wh)
    cols = [[w[i] for _, w in wh] for i in range(4)]
    mean = [sum(c) / n for c in cols]
    std = [math.sqrt(sum((x - m) ** 2 for x in c) / n) for c, m in zip(cols, mean)]
    print("       四轮均值 " + "  ".join(f"{m:+7.1f}" for m in mean))
    print("       四轮波动 " + "  ".join(f"{s:7.1f}" for s in std))
    spread = max(mean) - min(mean)
    print(f"       轮间差 {spread:.1f} mm/s")
    return mean, std


def curve(b, duties):
    print(f"\n=== 占空比-转速曲线(M1) 每点 0.7 s ===")
    b.request(MSG_CLEAR_FAULT)
    b.enable(True, 8000)
    rows = []
    for d in duties:
        b.request(MSG_SET_WHEEL_DUTY, struct.pack("<4h", d, 0, 0, 0))
        time.sleep(0.25)
        acc = []
        t_end = time.time() + 0.7
        while time.time() < t_end:
            acc.append(wheel_speeds(b)[0])
            time.sleep(0.02)
        s = sum(acc) / len(acc)
        b.request(MSG_SET_WHEEL_DUTY, struct.pack("<4h", 0, 0, 0, 0))
        time.sleep(0.2)
        rows.append((d / 10.0, s))
        print(f"  {d/10:5.1f}%  ->  {s:+7.1f} mm/s")
    b.clear_fault()
    b.enable(False)
    pts = [(x, y) for x, y in rows if abs(y) > 20]
    if len(pts) >= 2:
        n = len(pts)
        sx = sum(x for x, _ in pts); sy = sum(y for _, y in pts)
        sxx = sum(x * x for x, _ in pts); sxy = sum(x * y for x, y in pts)
        k = (n * sxy - sx * sy) / (n * sxx - sx * sx)
        c = (sy - k * sx) / n
        print(f"\n拟合: {k:+.1f} mm/s 每 1% 占空比, 截距 {c:+.0f} mm/s")
        print(f"前馈 1.0 隐含满速: 约 {k * 100 + c:.0f} mm/s")
        start = next((x for x, y in rows if abs(y) > 20), None)
        print(f"起动死区: 约 {start:.1f}%")
    return rows


def sweep(b, candidates, targets, repeats):
    pid0 = get_pid(b)
    print(f"当前 PID kp={pid0[0]:.4f} ki={pid0[1]:.5f} kd={pid0[2]:.4f}")
    out = []
    try:
        for kp, ki in candidates:
            set_pid(b, kp, ki)
            cases = []
            for tgt in targets:
                for _ in range(repeats):
                    samples, _wh = step(b, tgt)
                    m = analyze(samples, tgt)
                    m["target"] = tgt
                    cases.append(m)
            n = len(cases)
            avg = lambda k: sum(c[k] for c in cases if c[k] is not None) / n  # noqa: E731
            worst_over = max(c["over"] for c in cases)
            worst_ess = max(c["ess"] for c in cases)
            rms = avg("rms")
            # 评分: 优先压超调(用户体感最明显), 其次稳态和跟踪误差
            score = worst_over * 2.0 + worst_ess * 3.0 + rms * 0.5 + avg("tr") * 20.0
            row = dict(kp=kp, ki=ki, over=worst_over, ess=worst_ess, rms=rms,
                       tr=avg("tr"), score=score, cases=cases)
            out.append(row)
            print(f"\n--- kp={kp:.2f} ki={ki:.5f} ---")
            for c in cases:
                print("   " + fmt(c, c["target"]))
            print(f"   最差超调 {worst_over:5.1f}%  最差稳态 {worst_ess:5.1f}%  "
                  f"平均 RMS {rms:5.1f}  综合分 {score:6.1f}")
        out.sort(key=lambda r: r["score"])
        print("\n===== 排名(分越低越好) =====")
        for r in out:
            print(f"  kp={r['kp']:.2f} ki={r['ki']:.5f}  超调 {r['over']:5.1f}%  "
                  f"稳态 {r['ess']:5.1f}%  RMS {r['rms']:5.1f}  tr {r['tr']:.2f}s  "
                  f"分 {r['score']:6.1f}")
        json.dump(out, open("/tmp/pid_sweep.json", "w"), indent=2)
        print("明细: /tmp/pid_sweep.json")
    finally:
        set_pid(b, pid0[0], pid0[1], pid0[2])
        b.request(MSG_SET_VELOCITY, struct.pack("<3h", 0, 0, 0))
        print("已恢复默认 PID")


def main():
    ap = argparse.ArgumentParser(description="PID 阶跃测试/整定(四轮架空)")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("step")
    p.add_argument("--targets", default="100,200,300,400", help="mm/s")
    p.add_argument("--repeats", type=int, default=1)
    p.add_argument("--kp", type=float, default=None)
    p.add_argument("--ki", type=float, default=None)
    p.add_argument("--wheels", action="store_true", help="同时打印四轮速度")

    p2 = sub.add_parser("sweep")
    p2.add_argument("--candidates", default=None, help="kp:ki,kp:ki,...")
    p2.add_argument("--targets", default="100,200,400")
    p2.add_argument("--repeats", type=int, default=1)

    p3 = sub.add_parser("curve")
    p3.add_argument("--duties", default="80,150,250,350,500,650,800")

    a = ap.parse_args()
    b = Board()
    try:
        pid0 = get_pid(b)
        if a.cmd == "curve":
            curve(b, [int(x) for x in a.duties.split(",")])
            return
        b.request(MSG_CLEAR_FAULT)
        b.enable(True, 8000)
        if a.cmd == "step":
            targets = [int(x) for x in a.targets.split(",")]
            if a.kp is not None or a.ki is not None:
                kp = a.kp if a.kp is not None else pid0[0]
                ki = a.ki if a.ki is not None else pid0[1]
                set_pid(b, kp, ki)
                print(f"临时 PID kp={kp:.3f} ki={ki:.5f}")
            for tgt in targets:
                for _ in range(a.repeats):
                    samples, wh = step(b, tgt, wheels=a.wheels)
                    print(fmt(analyze(samples, tgt), tgt))
                    if a.wheels:
                        report_wheels(wh)
                time.sleep(0.2)
        else:
            cands = CANDIDATES if a.candidates is None else [
                (float(x.split(":")[0]), float(x.split(":")[1]))
                for x in a.candidates.split(",")]
            targets = [int(x) for x in a.targets.split(",")]
            sweep(b, cands, targets, a.repeats)
    finally:
        try:
            set_pid(b, pid0[0], pid0[1], pid0[2])
            b.request(MSG_SET_VELOCITY, struct.pack("<3h", 0, 0, 0))
            b.clear_fault()
            b.enable(False)
        except Exception:  # noqa: BLE001
            pass
        b.close()


if __name__ == "__main__":
    main()