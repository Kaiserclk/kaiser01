#!/usr/bin/env python3
"""
阶跃响应采样器: 把 0x30 阶跃和按时间对齐的 0x20 轮速一起记录, 用于离线分析/画图。

用法(四轮架空):
    python3 tools/pid_bench.py --targets 100,200,400 [--kp 0.3 --ki 0.0035] [--plot]
输出: /tmp/pid_bench_<target>_<kp>_<ki>.csv
      t_ms, vx_mm_s, m1..m4_mm_s   (t 以阶跃时刻为 0)

为什么单独放一个工具:
  * 固件没有"电机当前 duty / 目标"的查询接口, 闭环内部量拿不到, 只能看输出;
  * 0x20 每轮都要一次请求-应答, 延迟 1~2 ms, 用它和 0x30 的下发时刻对齐,
    就能得到四轮各自的上升/超调, 而不只是 4 轮平均值;
  * 采样率受串口往返限制, 实测约 200~300 Hz(每轮 2 个请求), 够看 200 Hz 环的包络。
"""
import argparse
import csv
import struct
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from host import Board  # noqa: E402

SET_PID, GET_ODOM, SET_VEL, GET_WHEEL = 0x23, 0x31, 0x30, 0x21


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--targets", default="100,200,400")
    ap.add_argument("--kp", type=float, default=None)
    ap.add_argument("--ki", type=float, default=None)
    ap.add_argument("--hold", type=float, default=1.5)
    ap.add_argument("--pre", type=float, default=0.8)
    ap.add_argument("--plot", action="store_true")
    a = ap.parse_args()

    b = Board()
    pid0 = struct.unpack_from("<3f", b.request(0x24)[1])
    try:
        if a.kp is not None or a.ki is not None:
            kp = a.kp if a.kp is not None else pid0[0]
            ki = a.ki if a.ki is not None else pid0[1]
            b.request(SET_PID, struct.pack("<3f", kp, ki, 0.0))
            print(f"临时 PID kp={kp:.3f} ki={ki:.5f}")
        b.clear_fault()
        b.enable(True, 8000)

        for tgt in [int(x) for x in a.targets.split(",")]:
            b.request(SET_VEL, struct.pack("<3h", 0, 0, 0))
            t_end = time.time() + a.pre
            while time.time() < t_end:
                b.request(GET_WHEEL)
                time.sleep(0.005)

            t0 = time.time()
            b.request(SET_VEL, struct.pack("<3h", tgt, 0, 0))   # 阶跃
            rows = []
            t_end = t0 + a.hold
            while time.time() < t_end:
                now = time.time()
                vx, _vy, _wz = struct.unpack_from("<3h", b.request(GET_ODOM)[1], 12)
                w = struct.unpack_from("<4h", b.request(GET_WHEEL)[1], 0)
                rows.append([(now - t0) * 1000.0, vx, *w])
            b.request(SET_VEL, struct.pack("<3h", 0, 0, 0))

            kp, ki = struct.unpack_from("<3f", b.request(0x24)[1])[:2]
            path = f"/tmp/pid_bench_{tgt}_{kp:.2f}_{ki:.5f}.csv"
            with open(path, "w", newline="") as f:
                wr = csv.writer(f)
                wr.writerow(["t_ms", "vx", "m1", "m2", "m3", "m4"])
                wr.writerows(rows)
            print(f"target {tgt:4d}: {len(rows)} 点 ({len(rows)/a.hold:.0f} Hz) -> {path}")
            # 快速汇总: 每轮超调
            for i, name in enumerate(["M1", "M2", "M3", "M4"]):
                vals = [r[2 + i] for r in rows if r[0] > 200]
                if vals:
                    pk = max(vals)
                    ss = sum(vals[-20:]) / len(vals[-20:])
                    print(f"   {name}: 稳态 {ss:6.1f}  峰值 {pk:6.1f}  超调 {(pk - ss) / max(abs(ss), 1) * 100:5.1f}%")

            if a.plot:
                try:
                    import matplotlib
                    matplotlib.use("Agg")
                    import matplotlib.pyplot as plt
                    ts = [r[0] for r in rows]
                    plt.figure(figsize=(9, 4))
                    plt.plot(ts, [r[1] for r in rows], label="vx (odom)", lw=2)
                    for i, name in enumerate(["M1", "M2", "M3", "M4"]):
                        plt.plot(ts, [r[2 + i] for r in rows], label=name, lw=1)
                    plt.axhline(tgt, ls=":", c="k")
                    plt.xlabel("ms")
                    plt.ylabel("mm/s")
                    plt.title(f"step to {tgt} mm/s")
                    plt.legend()
                    out = path.replace(".csv", ".png")
                    plt.savefig(out, dpi=110, bbox_inches="tight")
                    print(f"   图: {out}")
                except ImportError:
                    print("   (没装 matplotlib, 跳过画图)")

        b.request(SET_VEL, struct.pack("<3h", 0, 0, 0))
        b.clear_fault()
    finally:
        try:
            b.request(SET_PID, struct.pack("<3f", pid0[0], pid0[1], pid0[2]))
            b.request(SET_VEL, struct.pack("<3h", 0, 0, 0))
            b.enable(False)
            print(f"已恢复 PID kp={pid0[0]:.3f} ki={pid0[1]:.5f}")
        finally:
            b.close()


if __name__ == "__main__":
    main()