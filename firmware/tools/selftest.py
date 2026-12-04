#!/usr/bin/env python3
"""
RRC 控制板上电自检

依次检查: 通信 -> 电池 -> IMU -> 里程计 -> 总线舵机 -> 安全保护
不驱动电机(除非加 --motor，会短暂让轮子低速转一下，注意车辆架空!)

用法:
    python3 tools/selftest.py --port /dev/ttyACM0
    python3 tools/selftest.py --port /dev/ttyACM0 --motor
"""
import argparse
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from host import Board, decode_flags, STATUS_TEXT, find_board_port  # noqa: E402

OK = "\033[32m ✓ \033[0m"
NG = "\033[31m ✗ \033[0m"
WARN = "\033[33m ! \033[0m"

results = []


def check(name, fn, hint=""):
    try:
        ok, detail = fn()
    except Exception as e:
        ok, detail = False, str(e)
    results.append((name, ok, detail))
    print(f"{OK if ok else NG}{name:24s} {detail}")
    if not ok and hint:
        print(f"      ↳ {hint}")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--baud", type=int, default=1000000)
    ap.add_argument("--motor", action="store_true", help="执行电机微动测试(车辆必须架空)")
    args = ap.parse_args()

    port = args.port or find_board_port()
    if not port:
        print("找不到控制板串口")
        return 1
    print(f"\n=== RRC 控制板自检  {port} @ {args.baud} ===\n")
    b = Board(port, args.baud)

    # 1 通信
    check("通信 PING", lambda: (True, f"固件 {b.ping()['fw']} / 硬件 {b.ping()['hw']}"),
          "检查串口接线(UART2 口)和波特率 1 Mbps")

    # 2 电池
    def batt():
        r = b.battery()
        mv = r["vin_mv"]
        ok = 9000 < mv < 13500
        return ok, f"{mv} mV ({mv/1000:.2f} V), 电量 {r['percent']}%"
    check("电池电压", batt, "检查电池是否接入、分压电阻")

    # 3 状态位
    def status():
        s = b.status()
        return True, f"{s['vin_mv']} mV, " + "/".join(s["flags_text"])
    check("状态位", status)

    # 4 IMU(四元数)
    def imu():
        r = b.imu_quat()
        if r["status"] != "OK":
            return False, f"状态 {r['status']}"
        w, x, y, z = r["q"]
        n = (w * w + x * x + y * y + z * z) ** 0.5
        az = r["accel_g"][2]
        ok = abs(n - 1.0) < 0.05 and 0.7 < abs(az) < 1.4
        return ok, (f"source={r['source']} |q|={n:.4f} "
                    f"q=({w:+.3f},{x:+.3f},{y:+.3f},{z:+.3f}) az={az:.2f}g")
    check("IMU MPU6050(DMP)", imu, "I2C2/PB10/PB11，地址 0x68")

    # 5 里程计
    def odom():
        b.reset_odom()
        time.sleep(0.1)
        o = b.odom()
        return o["x_mm"] == 0 and o["y_mm"] == 0, f"x={o['x_mm']} y={o['y_mm']} yaw={o['yaw_mrad']}"
    check("里程计清零", odom)

    # 6 总线舵机
    def servos():
        found = []
        for sid in range(0, 21):
            try:
                st, rid, what, val = b.servo_read(sid, 1, timeout=0.25)
                if st == "OK" and 4000 < val < 13000:
                    pos = b.servo_read(sid, 0, timeout=0.25)[3]
                    found.append(f"ID{sid}({pos})")
            except Exception:
                pass
        return len(found) > 0, (f"发现 {len(found)} 个: " + " ".join(found)) if found else "没有舵机应答"
    check("总线舵机", servos, "检查舵机电源、PC6/PC7、PE7/PE8")

    # 7 安全保护
    def safety():
        b.clear_fault()
        b.enable(True, 500)
        s1 = b.status()
        en1 = bool(s1["flags"] & 0x01)
        time.sleep(0.8)
        s2 = b.status()
        en2 = bool(s2["flags"] & 0x01)
        b.clear_fault()
        return (en1 and not en2), f"使能={en1}, 0.8s 无指令后自动停车={not en2}"
    check("安全超时停车", safety, "通信超时保护")

    # 8 屏幕/蜂鸣器
    def ui():
        b.lcd_page(1)
        time.sleep(0.3)
        b.lcd_page(0)
        b.buzzer(2500, 120)
        s = b.status()
        ok = bool(s["flags"] & (1 << 10))
        return ok, "LCD 已初始化；蜂鸣器已发 2.5 kHz/120 ms，请用耳朵确认"
    check("LCD + 蜂鸣器", ui)

    # 9 电机(可选)
    if args.motor:
        def motor():
            b.clear_fault()
            b.enable(True, 3000)
            base = b.wheel_speed()["wheel_mm_s"]
            # 30% 占空比: 实测 M1/M2/M3 起动死区约 8%, M4 约 20%,
            # 早先用 6% 会让三路电机根本起不来, 误判成"编码器坏"。
            b.wheel_duty(300, 300, 300, 300)
            time.sleep(1.0)
            peak = [0] * 4
            for _ in range(10):
                v = b.wheel_speed()["wheel_mm_s"]
                for i in range(4):
                    if abs(v[i]) > abs(peak[i]):
                        peak[i] = v[i]
                time.sleep(0.03)
            b.wheel_duty(0, 0, 0, 0)
            b.enable(False)
            still = [i + 1 for i in range(4) if abs(peak[i]) < 20]
            moved = not still
            txt = " ".join(f"M{i+1}={peak[i]:+.0f}" for i in range(4))
            return moved, (f"静止 {list(base)} -> 转动 {txt}" if moved
                           else f"M{still} 无读数, 其余 {txt}")

        print("\n注意: 四个轮子将同时以 30% 占空比转动约 1.3 s (车辆必须架空!)")
        time.sleep(1.0)
        check("电机 + 编码器", motor, "检查电机电源、使能开关 PD3")
    else:
        print(f"{WARN}{'电机测试':24s} 已跳过(加 --motor 执行, 请先架空车辆)")
        results.append(("电机 + 编码器", None, "跳过"))

    b.close()

    print("\n---------------- 汇总 ----------------")
    pass_n = sum(1 for _, ok, _ in results if ok is True)
    fail_n = sum(1 for _, ok, _ in results if ok is False)
    skip_n = sum(1 for _, ok, _ in results if ok is None)
    print(f"通过 {pass_n} / 失败 {fail_n} / 跳过 {skip_n}")
    if fail_n == 0:
        print("\033[32m全部通过\033[0m")
        return 0
    print("\033[31m有项目未通过, 见上面的 ↳ 提示\033[0m")
    return 1


if __name__ == "__main__":
    sys.exit(main())