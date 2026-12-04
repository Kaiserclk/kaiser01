#!/usr/bin/env python3
"""
电机速度环整定工具

用法(车辆必须架空!): 
    python3 tools/pid_tune.py curve              # 占空比-转速曲线 -> 前馈/死区
    python3 tools/pid_tune.py tune               # 在线试 PID(候选表), 汇总失败工况, 不改固件
    python3 tools/pid_tune.py tune --fwd 400 --mesh 2500 --guard 6000
    python3 tools/pid_tune.py bench --kp 0.30 --ki 0.0035   # 只测一组

原理:
  * 0x23 SET_PID 在线改 PID(不写 Flash), 0x70 下发较长的通信超时避免误停;
  * 0x30 给车体速度(前进), 用 0x31 GET_ODOM 读固件正解出的 vx 作为"实测速度";
    固件 200 Hz 正解, 比上位机轮询 0x20 干净;
  * 指标: 超调 overshoot%、稳态误差 ess%、上升时间 tr、调节时间 ts、RMS 跟踪误差;
  * 每一段测完都恢复 PID 默认值, 程序退出时也会恢复。
"""
import argparse
import json
import math
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from host import Board  # noqa: E402

MM_PER_MPS = 1000.0


# ---------------------------------------------------------------- 基础封装
def set_pid(b, kp, ki, kd):
    import struct
    st, _ = b.request(0x23, struct.pack("<3f", kp, ki, kd))
    return st


def get_pid(b):
    import struct
    st, pl = b.request(0x24)
    return struct.unpack_from("<3f", pl, 0)


def enable(b, timeout_ms=8000):
    return b.enable(True, timeout_ms)


def cmd_vx(b, vx_mm_s):
    import struct
    st, _ = b.request(0x30, struct.pack("<3h", int(vx_mm_s), 0, 0))
    return st


def odom_vx(b):
    import struct
    st, pl = b.request(0x31)
    vx, vy, wz = struct.unpack_from("<3h", pl, 12)
    return float(vx)


def wheel_mm_s(b):
    return list(b.wheel_speed()["wheel_mm_s"])


# ---------------------------------------------------------------- 阶跃测试
def step_response(b, target, pre=0.8, hold=1.4, rate_hz=100.0, with_wheels=False):
    """清零 -> 0 保持 pre 秒 -> 阶跃到 target 保持 hold 秒 -> 0。
    返回 (t, v) 时间序列(秒 / mm/s) 和轮速序列(可选)。"""
    dt = 1.0 / rate_hz
    cmd_vx(b, 0)
    time.sleep(pre * 0.6)
    t0 = time.time()
    samples = []
    wheels = []
    phase_end = t0 + pre
    while time.time() < phase_end:
        odom_vx(b)                              # 兼作保活帧
        time.sleep(dt)
    t_step = time.time()
    phase_end = t_step + hold
    while time.time() < phase_end:
        cmd_vx(b, target)
        samples.append((time.time() - t_step, odom_vx(b)))
        if with_wheels:
            wheels.append(wheel_mm_s(b))
        time.sleep(dt)
    cmd_vx(b, 0)
    time.sleep(0.25)
    return samples, wheels


def metrics(samples, target, settle_band=0.05):
    """从阶跃后的 (t, v) 序列算指标。target 可以为负。"""
    if not samples:
        return None
    t_end = samples[-1][0]
    steady = [v for t, v in samples if t >= t_end - 0.35]
    ss = sum(steady) / len(steady) if steady else 0.0
    err = ss - target
    ess = abs(err) / abs(target) * 100.0 if target else 0.0
    # 超调: 相对目标(按符号)
    if target > 0:
        peak = max(v for _, v in samples)
    else:
        peak = min(v for _, v in samples)
    overshoot = (peak - target) / abs(target) * 100.0
    if overshoot < 0:
        overshoot = 0.0
    # 上升时间: 第一次达到 10% -> 90%
    t10 = t90 = None
    for t, v in samples:
        r = v / target if target else 0.0
        if t10 is None and r >= 0.1:
            t10 = t
        if t90 is None and r >= 0.9:
            t90 = t
            break
    tr = (t90 - t10) if (t10 is not None and t90 is not None) else None
    # 调节时间: 最后一次离开 ±5% 带之后
    band = abs(target) * settle_band
    in_band_since = None
    ts = None
    for t, v in samples:
        if abs(v - target) <= band + 15.0:      # +15 mm/s 量化余量
            if in_band_since is None:
                in_band_since = t
        else:
            in_band_since = None
    if in_band_since is not None:
        ts = in_band_since
    # RMS 跟踪误差(阶跃之后全部点)
    rms = math.sqrt(sum((v - target) ** 2 for _, v in samples) / len(samples))
    return dict(ss=ss, err=err, ess=ess, overshoot=overshoot, tr=tr, ts=ts, rms=rms)


def evaluate(b, kp, ki, kd, targets, repeats=1, with_wheels=False):
    """跑一组 PID 在多个目标速度下的阶跃, 返回汇总结果。"""
    set_pid(b, kp, ki, kd)
    enable(b)
    cases = []
    for sp in targets:
        for rep in range(repeats):
            samples, wheels = step_response(b, sp, with_wheels=with_wheels)
            m = metrics(samples, sp)
            if m is None:
                continue
            m["target"] = sp
            m["rep"] = rep
            cases.append(m)
    cmd_vx(b, 0)
    return cases


def summarize(cases, kp, ki, kd):
    valid = [c for c in cases if c["tr"] is not None]
    if not valid:
        valid = cases
    def mean(key):
        vals = [c[key] for c in valid if c[key] is not None]
        return sum(vals) / len(vals) if vals else float("nan")
    worst_ess = max((abs(c["ess"]) for c in valid), default=float("nan"))
    worst_over = max((c["overshoot"] for c in valid), default=float("nan"))
    worst_rms = max((c["rms"] for c in valid), default=float("nan"))
    # 综合分: 越小的 RMS + 超调 越好; 超调权重高一点
    score = mean("rms") + 2.0 * worst_over
    return dict(kp=kp, ki=ki, kd=kd, n=len(valid),
                tr=mean("tr"), ts=mean("ts"), ess=mean("ess"), rms=mean("rms"),
                worst_ess=worst_ess, worst_over=worst_over, worst_rms=worst_rms,
                score=score)


# ---------------------------------------------------------------- curve
def cmd_curve(b, duties, dwell=0.7):
    print(f"\n=== 占空比-转速曲线  {[d/10 for d in duties]}%  每点 {dwell:.1f}s ===")
    b.clear_fault()
    enable(b, 20000)
    rows = []
    for d in duties:
        duty = [0, 0, 0, 0]
        duty[0] = d                       # 只驱动 M1(左前), 避免四轮互相拖
        b.wheel_duty(*duty)
        time.sleep(0.25)
        acc = []
        t_end = time.time() + dwell
        while time.time() < t_end:
            v = wheel_mm_s(b)
            acc.append(v[0])
            time.sleep(0.02)
        s = sum(acc) / len(acc) if acc else 0.0
        b.wheel_duty(0, 0, 0, 0)
        time.sleep(0.2)
        rows.append((d / 10.0, s))
        print(f"  {d/10:5.1f}%  ->  {s:+7.1f} mm/s  ({s/7.75:5.1f}% 折算)")
    b.clear_fault()
    b.enable(False)
    pts = [(x, y) for x, y in rows if abs(y) > 20]
    if len(pts) >= 2:
        n = len(pts)
        sx = sum(x for x, _ in pts); sy = sum(y for _, y in pts)
        sxx = sum(x * x for x, _ in pts); sxy = sum(x * y for x, y in pts)
        k = (n * sxy - sx * sy) / (n * sxx - sx * sx)
        c = (sy - k * sx) / n
        print(f"\n线性拟合: {k:+.1f} mm/s 每 1% 占空比, 截距 {c:+.0f} mm/s")
        start = next((x for x, y in rows if abs(y) > 20), None)
        print(f"起动死区: 约 {start:.1f}% (第一次明显转动的占空比)")
    return rows


# ---------------------------------------------------------------- tune
DEFAULT_CANDIDATES = [
    (0.30, 0.0035, 0.0),   # 当前
    (0.20, 0.0060, 0.0),
    (0.40, 0.0050, 0.0),
    (0.20, 0.0200, 0.0),
    (0.40, 0.0200, 0.0),
    (0.60, 0.0200, 0.0),
]
DEFAULT_TARGETS = [100, 200, 400]


def cmd_tune(args):
    b = Board()
    try:
        kp0, ki0, kd0 = get_pid(b)
        print(f"当前 PID: kp={kp0:.4f} ki={ki0:.5f} kd={kd0:.4f}")
        set_pid(b, kp0, ki0, kd0)        # 记录默认值, 退出时恢复
        cands = DEFAULT_CANDIDATES
        if args.fwd is not None:
            cands = [(round(args.fwd / DEFAULT_TARGETS[0], 3),
                      round((args.mesh - args.fwd) / (DEFAULT_TARGETS[0] * 5), 5), 0.0)]
            print(f"手工前馈/积分: 前馈 = target/{args.fwd}, ki = {cands[0][1]}")
        results = []
        for kp, ki, kd in cands:
            print(f"\n--- 试 PID kp={kp:.3f} ki={ki:.5f} ---")
            cases = evaluate(b, kp, ki, kd, DEFAULT_TARGETS, repeats=args.repeats)
            s = summarize(cases, kp, ki, kd)
            for c in cases:
                print(f"   {c['target']:4d}: ss={c['ss']:6.1f} ess={c['ess']:5.1f}% "
                      f"overshoot={c['overshoot']:5.1f}% tr={(c['tr'] or -1):.2f}s "
                      f"rms={c['rms']:5.1f}")
            print(f"   => tr={s['tr']:.2f}s ts={(s['ts'] or -1):.2f}s ess={s['ess']:.1f}% "
                  f"最差超调={s['worst_over']:.1f}% 最差RMS={s['worst_rms']:.1f} score={s['score']:.1f}")
            results.append(dict(summary=s, cases=cases))
        results.sort(key=lambda r: r["summary"]["score"])
        print("\n===== 排名(score 越小越好) =====")
        for r in results:
            s = r["summary"]
            print(f"  kp={s['kp']:.3f} ki={s['ki']:.5f} kd={s['kd']:.4f}  "
                  f"tr={s['tr']:.2f}s ess={s['ess']:.1f}% over={s['worst_over']:.1f}% rms={s['rms']:.1f}")
        json.dump(results, open("/tmp/pid_tune.json", "w"), indent=2)
        print("\n完整数据: /tmp/pid_tune.json")
        best = results[0]["summary"]
        print(f"建议写进 config.h: MOTOR_PID_KP {best['kp']:.3f}  "
              f"MOTOR_PID_KI {best['ki']:.5f}  MOTOR_PID_KD {best['kd']:.4f}")
        if args.commit_pid:
            set_pid(b, best["kp"], best["ki"], best["kd"])
            print("已把最优 PID 写入固件(易失, 断电恢复默认)")
        else:
            set_pid(b, kp0, ki0, kd0)
            print("已恢复固件默认 PID")
        b.velocity(0, 0, 0)
        b.clear_fault()
    finally:
        try:
            b.velocity(0, 0, 0)
            b.enable(False)
        except Exception:  # noqa: BLE001
            pass
        b.close()


def cmd_bench(args):
    b = Board()
    try:
        kp0, ki0, kd0 = get_pid(b)
        targets = [int(x) for x in args.targets.split(",")]
        cases = evaluate(b, args.kp, args.ki, args.kd, targets, repeats=args.repeats,
                         with_wheels=args.wheels)
        for c in cases:
            print(f"{c['target']:4d}: ss={c['ss']:7.1f} err={c['err']:+6.1f} "
                  f"ess={c['ess']:5.1f}% over={c['overshoot']:5.1f}% "
                  f"tr={(c['tr'] or -1):.3f}s ts={(c['ts'] or -1):.3f}s rms={c['rms']:6.1f}")
        set_pid(b, kp0, ki0, kd0)
        b.velocity(0, 0, 0)
        b.clear_fault()
    finally:
        try:
            b.velocity(0, 0, 0)
            b.enable(False)
        except Exception:  # noqa: BLE001
            pass
        b.close()


def main():
    ap = argparse.ArgumentParser(description="电机速度环整定")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p1 = sub.add_parser("curve", help="占空比-转速曲线(只驱动 M1)")
    p1.add_argument("--duties", default="80,100,150,200,250,300,400,500,600,700,800,900")

    p2 = sub.add_parser("tune", help="试多组 PID, 选出最优")
    p2.add_argument("--repeats", type=int, default=1)
    p2.add_argument("--fwd", type=float, default=None, help="目标 mm/s 对应满占空比(前馈)")
    p2.add_argument("--mesh", type=float, default=2500, help="前馈+积分 总和(手工模式)")
    p2.add_argument("--commit-pid", action="store_true")

    p3 = sub.add_parser("bench", help="只测一组 PID")
    p3.add_argument("--kp", type=float, required=True)
    p3.add_argument("--ki", type=float, default=0.0)
    p3.add_argument("--kd", type=float, default=0.0)
    p3.add_argument("--targets", default="100,200,400")
    p3.add_argument("--repeats", type=int, default=1)
    p3.add_argument("--wheels", action="store_true", help="同时打印四轮速度")

    args = ap.parse_args()
    if args.cmd == "curve":
        b = Board()
        try:
            cmd_curve(b, [int(x) for x in args.duties.split(",")])
        finally:
            try:
                b.enable(False)
            except Exception:  # noqa: BLE001
                pass
            b.close()
    elif args.cmd == "tune":
        cmd_tune(args)
    else:
        cmd_bench(args)


if __name__ == "__main__":
    main()