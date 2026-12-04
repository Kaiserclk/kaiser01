#!/usr/bin/env python3
"""
验证 cmd 7(预设) + 广播 cmd 11(启动) 的同步启动效果。

流程:
  1. 上扭矩, 把 0x83 关节流开到 200 Hz;
  2. 选 2 个关节, 各转一个小角度(默认 3°), T=1000 ms;
  3. 只发 cmd 7 预设, 等 0.6 s, 确认关节**没有动**;
  4. 发广播 cmd 11 启动, 用 0x83 记录; 算两个关节第一次变化的时刻差(启动偏斜);
  5. 用 0x41(cmd 1 逐条)做同样的动作, 算基线偏斜;
  6. 回到原位, 关流, 打印结论。

⚠️ 会动机械臂。先清场、能随时断电; 默认需要 --yes 才执行。
"""
import argparse
import os
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from host import (  # noqa: E402
    Board, MSG_ARM_STREAM, MSG_ARM_STREAM_CFG, MSG_ARM_TORQUE,
    MSG_SERVO_SET_MULTI, STATUS_TEXT,
)


def parse_joints(s):
    return [int(x) for x in s.split(",") if x.strip() != ""]


def drain(b, seconds=0.2):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        b._pump()


def record(b, seconds):
    """返回 [(t, msg_id, payload)]，t 是收到/解析到该帧的 monotonic 时刻。"""
    end = time.monotonic() + seconds
    out = []
    while time.monotonic() < end:
        frames = b._pump()
        if frames:
            t = time.monotonic()
            for mid, _seq, pl in frames:
                out.append((t, mid, pl))
    return out


def parse_arm_stream(frames):
    series = {}
    for t, mid, pl in frames:
        if mid != MSG_ARM_STREAM or len(pl) < 1:
            continue
        n = pl[0]
        for i in range(n):
            off = 1 + i * 3
            if off + 3 > len(pl):
                break
            j = pl[off]
            deg = struct.unpack_from("<h", pl, off + 1)[0] / 10.0
            series.setdefault(j, []).append((t, deg))
    return series


def first_change(series, baseline, threshold):
    for t, deg in series:
        if abs(deg - baseline) > threshold:
            return t
    return None


def arrival_time(series, target, tol, hold=3):
    for i in range(max(0, len(series) - hold)):
        if all(abs(series[k][1] - target) <= tol for k in range(i, i + hold)):
            return series[i][0]
    return None


def raw_from_deg(c, deg):
    if c["deg_max"] == c["deg_min"]:
        return c["raw_min"]
    raw = c["raw_min"] + (deg - c["deg_min"]) * (c["raw_max"] - c["raw_min"]) \
        / (c["deg_max"] - c["deg_min"])
    lo, hi = sorted((c["raw_min"], c["raw_max"]))
    return int(round(max(lo, min(hi, raw))))


def get_state(b):
    b.arm_read(0xFF)
    time.sleep(0.20)
    st = b.arm_get(0xFF)
    cfg = b.arm_get_config()
    cur = {j["joint"]: j for j in st.get("joints", [])}
    cfgs = {j["joint"]: j for j in cfg.get("joints", [])}
    return cur, cfgs


def main():
    ap = argparse.ArgumentParser(description="cmd7+广播cmd11 同步启动测试")
    ap.add_argument("--port", default=None)
    ap.add_argument("--joints", default="0,1", help="要测试的关节号, 逗号分隔")
    ap.add_argument("--delta", type=float, default=3.0, help="每个关节转多少度")
    ap.add_argument("--time", type=int, default=1000, help="插补时间 ms")
    ap.add_argument("--stream-hz", type=int, default=200)
    ap.add_argument("--yes", action="store_true", help="确认现场安全, 真正执行")
    args = ap.parse_args()

    if args.time < 300:
        print("为了安全, --time 至少 300 ms")
        return 2

    b = Board(args.port)
    try:
        print("上扭矩 ...", b.arm_torque(True))
        print("关节流 %d Hz ..." % args.stream_hz, b.arm_stream(args.stream_hz))
        print("后台扫描关闭 ...", b.arm_scan(0))
        time.sleep(0.2)
        drain(b, 0.3)

        cur, cfgs = get_state(b)
        sel = parse_joints(args.joints)
        for j in sel:
            if j not in cur or j not in cfgs:
                print("关节 %d 不存在" % j)
                return 2
            if not cur[j].get("configured"):
                print("关节 %d 未配置" % j)
                return 2

        plan = []          # [(joint, orig_deg, target_deg)]
        for j in sel:
            c = cfgs[j]
            lo, hi = sorted((c["deg_min"], c["deg_max"]))
            if hi - lo < 2.0 * args.delta + 1.0:
                print("关节 %d 量程太小: %.1f..%.1f" % (j, lo, hi))
                return 2
            d = cur[j]["deg"]
            center = (lo + hi) / 2.0
            direction = 1.0 if d <= center else -1.0
            tgt = d + direction * args.delta
            if not (lo + 0.5 <= tgt <= hi - 0.5):
                tgt = d - direction * args.delta
            if abs(tgt - d) < 1.0:
                print("关节 %d 无法产生足够位移" % j)
                return 2
            plan.append((j, d, tgt))

        print("\n计划:")
        for j, d, tgt in plan:
            print("  关节 %d: %.1f° -> %.1f° (Δ%.1f°), T=%d ms"
                  % (j, d, tgt, tgt - d, args.time))

        if not args.yes:
            print("\n未加 --yes, 只打印计划, 不动机械臂。")
            return 0

        # 所有已配置关节都预设一遍: 选中的去目标, 其它保持当前位置。
        # 这样广播 START 不会触发上一次残留的预设。
        items = []
        for j, c in cfgs.items():
            tgt = next((p[2] for p in plan if p[0] == j), None)
            if tgt is None:
                tgt = cur[j]["deg"] if j in cur else c["deg_min"]
            items.append((j, tgt, args.time))

        print("\n[1] 只发 cmd 7 预设 ...")
        st, tm = b.arm_sync_preset(items)
        print("    preset:", st, "T=", tm)
        if st != "OK":
            print("预设失败, 中止")
            return 1
        print("    等 0.6 s, 确认舵机不动 ...")
        time.sleep(0.6)
        after, _ = get_state(b)
        max_move = 0.0
        for j, d, _tgt in plan:
            moved = abs(after[j]["deg"] - d)
            max_move = max(max_move, moved)
            print("    关节 %d: %.1f° -> %.1f° (动了 %.2f°)"
                  % (j, d, after[j]["deg"], moved))
        preset_ok = max_move <= 0.6
        print("    预设不动:", "PASS" if preset_ok else "FAIL")

        print("\n[2] 广播 cmd 11 启动 ...")
        drain(b, 0.1)
        t0 = time.monotonic()
        st = b.arm_sync_start()
        print("    start:", st)
        frames = record(b, args.time / 1000.0 + 0.8)
        series = parse_arm_stream(frames)
        sync_first = {}
        sync_arr = {}
        for j, d, tgt in plan:
            s = series.get(j, [])
            sync_first[j] = first_change(s, d, 0.4)
            sync_arr[j] = arrival_time(s, tgt, 0.5)
            print("    关节 %d: 首变=%s 到位=%s (t0+%.3fs / t0+%.3fs)"
                  % (j,
                     "无" if sync_first[j] is None else "%.3fs" % (sync_first[j] - t0),
                     "无" if sync_arr[j] is None else "%.3fs" % (sync_arr[j] - t0),
                     -1 if sync_first[j] is None else sync_first[j] - t0,
                     -1 if sync_arr[j] is None else sync_arr[j] - t0))
        if any(v is None for v in sync_first.values()):
            print("    有 joints 没动, 中止")
            return 1
        sync_skew = max(sync_first.values()) - min(sync_first.values())
        print("    同步启动偏斜: %.3f s" % sync_skew)

        # 回原位
        speed = max(abs(tgt - d) for _j, d, tgt in plan) / (args.time / 1000.0)
        print("\n[3] 回原位 ...", b.arm_move([(j, d) for j, d, _tgt in plan],
                                           speed_dps=max(1.0, speed)))
        time.sleep(args.time / 1000.0 + 0.6)

        # 基线: 同样的目标, 用 0x41 -> cmd 1 逐条发
        print("\n[4] 基线: 0x41 逐条 cmd 1 ...")
        payload = struct.pack("<B", len(plan))
        for j, _d, tgt in plan:
            payload += struct.pack("<BhH", cfgs[j]["servo_id"],
                                   raw_from_deg(cfgs[j], tgt), args.time)
        drain(b, 0.1)
        t1 = time.monotonic()
        st, _ = b.request(MSG_SERVO_SET_MULTI, payload)
        print("    cmd1 multi:", STATUS_TEXT.get(st, st))
        frames = record(b, args.time / 1000.0 + 0.8)
        series = parse_arm_stream(frames)
        base_first = {}
        for j, d, tgt in plan:
            s = series.get(j, [])
            base_first[j] = first_change(s, d, 0.4)
            print("    关节 %d: 首变=%s" % (j,
                  "无" if base_first[j] is None else "%.3fs" % (base_first[j] - t1)))
        if any(v is None for v in base_first.values()):
            print("    有 joints 没动")
            base_skew = None
        else:
            base_skew = max(base_first.values()) - min(base_first.values())
            print("    基线偏斜: %.3f s" % base_skew)

        # 回原位 + 清掉可能的预设
        b.arm_move([(j, d) for j, d, _tgt in plan], speed_dps=max(1.0, speed))
        time.sleep(args.time / 1000.0 + 0.6)
        b.arm_sync_stop()

        print("\n===== 结论 =====")
        print("预设不动: %s (最大 %.2f°)" % ("PASS" if preset_ok else "FAIL", max_move))
        print("同步偏斜: %.3f s" % sync_skew)
        print("基线偏斜: %s" % ("N/A" if base_skew is None else "%.3f s" % base_skew))
        print("注: 这个偏斜来自 0x83 缓存(10 Hz) + 关节机械响应, 不代表总线同步精度。")
        # 判定只看“预设不动 + 每个关节都动”, 不用微秒级阈值; 真正的总线偏斜
        # 要抓总线/测电流才能测, 见 docs/16 §7.8。
        ok = preset_ok and all(v is not None for v in sync_first.values())
        print("总体:", "PASS" if ok else "FAIL")
        return 0 if ok else 1
    finally:
        try:
            b.arm_scan(10)
        except Exception:
            pass
        try:
            b.arm_stream(50)
        except Exception:
            pass
        b.close()


if __name__ == "__main__":
    sys.exit(main())