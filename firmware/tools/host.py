#!/usr/bin/env python3
"""
RRC 控制板上位机调试工具 (Python 版协议实现 + 命令行)

用法示例:
    python3 tools/host.py --port /dev/ttyACM0 ping
    python3 tools/host.py --port /dev/ttyACM0 status
    python3 tools/host.py --port /dev/ttyACM0 battery
    python3 tools/host.py --port /dev/ttyACM0 imu
    python3 tools/host.py --port /dev/ttyACM0 odom
    python3 tools/host.py --port /dev/ttyACM0 enable 1
    python3 tools/host.py --port /dev/ttyACM0 velocity --vx 100 --vy 0 --wz 0
    python3 tools/host.py --port /dev/ttyACM0 wheel --m1 100 --m2 100 --m3 100 --m4 100
    python3 tools/host.py --port /dev/ttyACM0 servo --id 1 --pos 500 --time 1000
    python3 tools/host.py --port /dev/ttyACM0 servo-read --id 1
    python3 tools/host.py --port /dev/ttyACM0 buzzer --freq 2000 --ms 200
    python3 tools/host.py --port /dev/ttyACM0 listen --seconds 5

也可以当模块用:
    from host import Board
    b = Board('/dev/ttyACM0')
    print(b.ping())
"""
import argparse
import os
import struct
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("需要 pyserial: pip install pyserial")
    sys.exit(1)

# 板载 USB 转串口芯片 (CH9102) 的 VID:PID
BOARD_USB_IDS = [(0x1A86, 0x55D4), (0x1A86, 0x7523), (0x10C4, 0xEA60), (0x0403, 0x6001)]


def find_board_port():
    """自动找到控制板的串口。

    注意: DAPLink 探针自带一个 CDC 串口, 而且每次烧录后 USB 重新枚举,
    ttyACM0/ttyACM1 的编号会互换。所以不能写死 ttyACM0, 必须按 VID:PID 找。
    """
    if os.path.exists('/dev/rrc_uart'):
        return '/dev/rrc_uart'
    for vid, pid in BOARD_USB_IDS:
        for p in list_ports.comports():
            if p.vid == vid and p.pid == pid:
                return p.device
    return None

SOF1 = 0xA5
SOF2 = 0x5A

# ---------------- 消息号 ----------------
MSG_PING = 0x01
MSG_GET_INFO = 0x02
MSG_SET_STREAM = 0x03
MSG_GET_DEBUG = 0x04
MSG_GET_TASKS = 0x05
MSG_GET_STATUS = 0x10
MSG_GET_BATTERY = 0x11
MSG_SET_LED = 0x12
MSG_SET_WHEEL_SPEED = 0x20
MSG_GET_WHEEL_SPEED = 0x21
MSG_SET_WHEEL_DUTY = 0x22
MSG_SET_PID = 0x23
MSG_GET_PID = 0x24
MSG_SET_VELOCITY = 0x30
MSG_GET_ODOM = 0x31
MSG_RESET_ODOM = 0x32
MSG_SERVO_SET = 0x40
MSG_SERVO_SET_MULTI = 0x41
MSG_SERVO_READ = 0x42
MSG_SERVO_TORQUE = 0x44
MSG_ARM_MOVE = 0x45
MSG_ARM_GET = 0x46
MSG_ARM_CONFIG = 0x47
MSG_ARM_READ = 0x48
MSG_ARM_STREAM_CFG = 0x49
MSG_ARM_TORQUE = 0x4A
MSG_ARM_DEFAULTS = 0x4B
MSG_ARM_SCAN = 0x4C
MSG_ARM_CFG_STATUS = 0x4D
MSG_ARM_GET_CONFIG = 0x4E
MSG_ARM_SYNC = 0x4F

MSG_IMU_QUAT = 0x85
MSG_IMU_DIAG = 0x86
MSG_IMU_RAWPKT = 0x87
MSG_I2C_SCAN = 0x88

MSG_IMU_CALIBRATE = 0x51
MSG_BUZZER = 0x60
MSG_LCD_PAGE = 0x62
MSG_MOTOR_ENABLE = 0x70
MSG_EMERGENCY_STOP = 0x71
MSG_CLEAR_FAULT = 0x72

MSG_IMU_STREAM = 0x80
MSG_ODOM_STREAM = 0x81
MSG_STATUS_STREAM = 0x82
MSG_ARM_STREAM = 0x83
MSG_WHEEL_STREAM = 0x84

STATUS_TEXT = {
    0: "OK", 1: "UNKNOWN_MSG", 2: "BAD_LENGTH", 3: "BAD_PARAM",
    4: "MOTOR_DISABLED", 5: "TIMEOUT", 6: "BUSY", 7: "NOT_READY",
    8: "CRC", 9: "INTERNAL",
}

FLAG_MOTOR_ENABLED = 1 << 0
FLAG_MOTOR_FAULT = 1 << 1
FLAG_BATT_LOW = 1 << 2
FLAG_BATT_CRITICAL = 1 << 3
FLAG_IMU_OK = 1 << 4
FLAG_IMU_CALIBRATED = 1 << 5
FLAG_SERVO_BUSY = 1 << 6
FLAG_HW_EN_SWITCH = 1 << 7
FLAG_COMM_TIMEOUT = 1 << 8
FLAG_EMERGENCY = 1 << 9
FLAG_LCD_OK = 1 << 10


def crc16_ccitt(data: bytes, init: int = 0xFFFF) -> int:
    crc = init
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def encode(msg_id: int, seq: int, payload: bytes = b"") -> bytes:
    body = bytes([msg_id, seq]) + struct.pack("<H", len(payload)) + payload
    return bytes([SOF1, SOF2]) + body + struct.pack("<H", crc16_ccitt(body))


class Parser:
    def __init__(self):
        self.buf = bytearray()
        self.crc_err = 0

    def feed(self, data: bytes):
        self.buf.extend(data)
        out = []
        while True:
            i = self.buf.find(bytes([SOF1, SOF2]))
            if i < 0:
                # 保留最后一个字节, 可能是 SOF1
                if len(self.buf) > 1:
                    del self.buf[:-1]
                break
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < 6:
                break
            msg_id, seq, ln = struct.unpack_from("<BBH", self.buf, 2)
            if len(self.buf) < 6 + ln + 2:
                break
            payload = bytes(self.buf[6:6 + ln])
            crc_rx = struct.unpack_from("<H", self.buf, 6 + ln)[0]
            crc_calc = crc16_ccitt(bytes(self.buf[2:6 + ln]))
            del self.buf[:6 + ln + 2]
            if crc_rx != crc_calc:
                self.crc_err += 1
                continue
            out.append((msg_id, seq, payload))
        return out


class Board:
    def __init__(self, port=None, baud=1000000, timeout=0.02):
        port = port or find_board_port()
        if not port:
            raise RuntimeError("找不到控制板串口(1a86:55d4), 检查 USB 线是否插在 UART2 口")
        self.port = port
        self.ser = serial.Serial(port, baud, timeout=timeout)
        self.parser = Parser()
        self.seq = 0
        self.streams = []
        time.sleep(0.1)
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    def _pump(self):
        """把串口里现有的数据全部读出来并解析(不等待凑满 size)"""
        n = self.ser.in_waiting
        if n:
            return self.parser.feed(self.ser.read(n))
        d = self.ser.read(1)          # 阻塞 <= timeout
        return self.parser.feed(d) if d else []

    def _next_seq(self):
        self.seq = (self.seq + 1) & 0xFF
        return self.seq

    def send(self, msg_id, payload=b""):
        self.ser.write(encode(msg_id, self._next_seq(), payload))

    def request(self, msg_id, payload=b"", timeout=0.5, retries=1):
        """发一条命令并等应答。超时重发 retries 次(串口偶发丢帧时不用改代码重跑)。"""
        last = None
        for attempt in range(retries + 1):
            try:
                return self._request_once(msg_id, payload, timeout)
            except TimeoutError as e:
                last = e
        raise last

    def _request_once(self, msg_id, payload=b"", timeout=0.5):
        # 丢掉积压的流式帧, 只等这次的应答(否则旧帧会占满缓冲)
        pending = self.ser.in_waiting
        if pending:
            self.ser.read(pending)
            self.parser.buf.clear()
        seq = self._next_seq()
        self.ser.write(encode(msg_id, seq, payload))
        deadline = time.time() + timeout
        while time.time() < deadline:
            for mid, mseq, pl in self._pump():
                if mid == msg_id and mseq == seq:
                    return pl[0], pl[1:]
        raise TimeoutError(f"消息 0x{msg_id:02X} 无应答")

    def read_frames(self, seconds=1.0):
        """读取一段时间内的所有帧"""
        end = time.time() + seconds
        frames = []
        while time.time() < end:
            frames.extend(self._pump())
        return frames

    # ---------------- 具体命令 ----------------
    def ping(self):
        st, pl = self.request(MSG_PING)
        fw, = struct.unpack_from("<H", pl, 0)
        hw = pl[2]
        return {"status": STATUS_TEXT.get(st, st), "fw": f"{fw >> 8}.{fw & 0xFF}", "hw": hex(hw)}

    def info(self):
        st, pl = self.request(MSG_GET_INFO)
        fw, = struct.unpack_from("<H", pl, 0)
        hw = pl[2]
        name = pl[3:11].split(b"\x00")[0].decode(errors="replace")
        return {"status": STATUS_TEXT.get(st, st), "name": name,
                "fw": f"{fw >> 8}.{fw & 0xFF}", "hw": hex(hw)}

    def tasks(self):
        st, pl = self.request(MSG_GET_TASKS)
        if st != 0 or not pl:
            return {"status": STATUS_TEXT.get(st, st)}
        n = pl[0]
        out = []
        for i in range(n):
            base = 1 + i * 11
            name = pl[base:base + 8].split(b"\x00")[0].decode(errors="replace")
            free_words = struct.unpack_from("<H", pl, base + 8)[0]
            state = pl[base + 10]
            out.append({"task": name, "stack_free_words": free_words, "state": state})
        return {"status": "OK", "tasks": out}

    def status(self):
        st, pl = self.request(MSG_GET_STATUS)
        vin, = struct.unpack_from("<H", pl, 0)
        flags, = struct.unpack_from("<I", pl, 2)
        imu = pl[6]
        return {"status": STATUS_TEXT.get(st, st), "vin_mv": vin,
                "flags": flags, "flags_text": decode_flags(flags), "imu_ok": bool(imu)}

    def battery(self):
        st, pl = self.request(MSG_GET_BATTERY)
        vin, = struct.unpack_from("<H", pl, 0)
        pct = pl[2]
        return {"status": STATUS_TEXT.get(st, st), "vin_mv": vin, "percent": pct}

    def imu_quat(self):
        st, pl = self.request(MSG_IMU_QUAT)
        if st != 0 or len(pl) < 41:
            return {"status": STATUS_TEXT.get(st, st)}
        src = pl[0]
        q = struct.unpack_from("<4f", pl, 1)
        a = struct.unpack_from("<3f", pl, 17)
        g = struct.unpack_from("<3f", pl, 29)
        return {"status": "OK", "source": "DMP" if src else "filter",
                "q": q, "accel_g": a, "gyro_dps": g}

    def imu_diag(self):
        st, pl = self.request(MSG_IMU_DIAG)
        if st != 0 or len(pl) < 11:
            return {"status": STATUS_TEXT.get(st, st)}
        out = {"status": "OK", "dmp_ok": bool(pl[0]),
               "bad_norm": struct.unpack_from("<I", pl, 1)[0],
               "packets": struct.unpack_from("<H", pl, 5)[0],
               "fifo_err": struct.unpack_from("<H", pl, 7)[0],
               "i2c_err": struct.unpack_from("<H", pl, 9)[0]}
        if len(pl) >= 28:
            out["order"] = "xyzw" if pl[11] else "wxyz"
            out["samples"] = struct.unpack_from("<I", pl, 12)[0]
            out["score"] = tuple(round(v, 1) for v in struct.unpack_from("<2f", pl, 16))
            out["gravity_dot"] = round(struct.unpack_from("<f", pl, 24)[0], 3)
        return out

    def imu_raw_packet(self):
        st, pl = self.request(MSG_IMU_RAWPKT)
        if st != 0 or len(pl) < 43:
            return {"status": STATUS_TEXT.get(st, st)}
        ok = pl[0]
        pkt = pl[1:43]
        q = struct.unpack(">4i", pkt[0:16])
        gyro = struct.unpack_from(">3h", pkt, 16)
        accel = struct.unpack_from(">3h", pkt, 28)
        return {"status": "OK", "ok": bool(ok), "raw": pkt.hex(),
                "q_q30": q, "gyro_raw": gyro, "accel_raw": accel,
                "q_float": [v / 2**30 for v in q]}

    def i2c_scan(self):
        st, pl = self.request(MSG_I2C_SCAN)
        if st != 0 or len(pl) < 7:
            return {"status": STATUS_TEXT.get(st, st)}
        who = pl[0]
        err = struct.unpack_from("<I", pl, 1)[0]
        n = pl[5]
        addrs = [hex(a) for a in pl[6:6 + n]]
        return {"status": "OK", "whoami": hex(who), "mpu_i2c_err": err,
                "ack_count": n, "addrs": addrs}

    def odom(self):
        st, pl = self.request(MSG_GET_ODOM)
        x, y, yaw, vx, vy, wz = struct.unpack_from("<iii hhh", pl, 0)
        return {"status": STATUS_TEXT.get(st, st), "x_mm": x, "y_mm": y,
                "yaw_mrad": yaw, "vx": vx, "vy": vy, "wz": wz}

    def wheel_speed(self):
        st, pl = self.request(MSG_GET_WHEEL_SPEED)
        v = struct.unpack_from("<4h", pl, 0)
        return {"status": STATUS_TEXT.get(st, st), "wheel_mm_s": v}

    def wheel_speed_set(self, m1, m2, m3, m4):
        st, _ = self.request(MSG_SET_WHEEL_SPEED, struct.pack("<4h", m1, m2, m3, m4))
        return STATUS_TEXT.get(st, st)

    def wheel_duty(self, m1, m2, m3, m4):
        st, _ = self.request(MSG_SET_WHEEL_DUTY, struct.pack("<4h", m1, m2, m3, m4))
        return STATUS_TEXT.get(st, st)

    def velocity(self, vx, vy, wz):
        st, _ = self.request(MSG_SET_VELOCITY, struct.pack("<3h", vx, vy, wz))
        return STATUS_TEXT.get(st, st)

    def enable(self, on=True, timeout_ms=1000):
        st, _ = self.request(MSG_MOTOR_ENABLE, struct.pack("<BH", 1 if on else 0, timeout_ms))
        return STATUS_TEXT.get(st, st)

    def estop(self):
        st, _ = self.request(MSG_EMERGENCY_STOP)
        return STATUS_TEXT.get(st, st)

    def clear_fault(self):
        st, _ = self.request(MSG_CLEAR_FAULT)
        return STATUS_TEXT.get(st, st)

    def reset_odom(self):
        st, _ = self.request(MSG_RESET_ODOM)
        return STATUS_TEXT.get(st, st)

    def servo_set(self, sid, pos, t_ms):
        st, _ = self.request(MSG_SERVO_SET, struct.pack("<BhH", sid, pos, t_ms))
        return STATUS_TEXT.get(st, st)

    def servo_read(self, sid, what=0, timeout=0.5):
        seq = self._next_seq()
        self.ser.write(encode(MSG_SERVO_READ, seq, struct.pack("<BB", sid, what)))
        deadline = time.time() + timeout
        while time.time() < deadline:
            for mid, s, pl in self._pump():
                if mid == MSG_SERVO_READ and s == seq:
                    st = pl[0]
                    val = struct.unpack_from("<h", pl, 3)[0]
                    return STATUS_TEXT.get(st, st), pl[1], pl[2], val
        raise TimeoutError("舵机无应答")

    def servo_torque(self, sid, on):
        st, _ = self.request(MSG_SERVO_TORQUE, struct.pack("<BB", sid, 1 if on else 0))
        return STATUS_TEXT.get(st, st)

    # ---------------- 机械臂关节层 ----------------
    def arm_move(self, joints, speed_dps=60.0):
        """joints: [(joint_idx, deg), ...]，同步插补。
        返回 {'status':..., 'time_ms':...}"""
        n = len(joints)
        payload = struct.pack("<B", n)
        for j, deg in joints:
            payload += struct.pack("<BhH", j, int(round(deg * 10)),
                                   int(round(speed_dps * 10)))
        st, pl = self.request(MSG_ARM_MOVE, payload)
        out = {"status": STATUS_TEXT.get(st, st)}
        if st == 0 and len(pl) >= 2:
            out["time_ms"] = struct.unpack_from("<H", pl, 0)[0]
        return out

    # ---------------- 同步启动调试(cmd 7 / 广播 cmd 11) ----------------
    def arm_sync_preset(self, items):
        """items: [(joint, deg, time_ms)] —— cmd 7 只预设, 不动作。
        返回 (status, 最大 time_ms)。"""
        payload = struct.pack("<BB", 0, len(items))
        for j, deg, t in items:
            payload += struct.pack("<BhH", j, int(round(deg * 10)), int(t))
        st, pl = self.request(MSG_ARM_SYNC, payload)
        tm = struct.unpack_from("<H", pl, 0)[0] if len(pl) >= 2 else None
        return STATUS_TEXT.get(st, st), tm

    def arm_sync_start(self, sid=None):
        """不带 sid = 广播 254; 带 sid = 只启动该舵机(调试)"""
        payload = struct.pack("<B", 1) if sid is None else struct.pack("<BB", 1, sid)
        st, _ = self.request(MSG_ARM_SYNC, payload)
        return STATUS_TEXT.get(st, st)

    def arm_sync_stop(self):
        st, _ = self.request(MSG_ARM_SYNC, struct.pack("<B", 2))
        return STATUS_TEXT.get(st, st)

    def arm_sync_status(self):
        st, pl = self.request(MSG_ARM_SYNC, struct.pack("<B", 3))
        if st != 0 or len(pl) < 2:
            return {"status": STATUS_TEXT.get(st, st)}
        return {"status": "OK", "busy": bool(pl[0]), "space": pl[1]}

    def arm_get_config(self):
        st, pl = self.request(MSG_ARM_GET_CONFIG)
        out = {"status": STATUS_TEXT.get(st, st), "joints": []}
        if st != 0 or len(pl) < 1:
            return out
        n = pl[0]
        for i in range(n):
            j, sid, rmin, rmax, dmin10, dmax10 = struct.unpack_from(
                "<BBhhhh", pl, 1 + i * 10)
            out["joints"].append({
                "joint": j, "servo_id": sid,
                "raw_min": rmin, "raw_max": rmax,
                "deg_min": dmin10 / 10.0, "deg_max": dmax10 / 10.0,
            })
        return out

    def arm_get(self, joint=0xFF):
        st, pl = self.request(MSG_ARM_GET, struct.pack("<B", joint))
        out = {"status": STATUS_TEXT.get(st, st), "joints": []}
        if st != 0 or len(pl) < 1:
            return out
        n = pl[0]
        for i in range(n):
            j, deg10, raw, flags = struct.unpack_from("<BhhB", pl, 1 + i * 6)
            out["joints"].append({
                "joint": j, "deg": deg10 / 10.0, "raw": raw,
                "act_valid": bool(flags & 0x01),
                "configured": not (flags & 0x02),
            })
        return out

    def arm_config(self, joint, servo_id, raw_min, raw_max, deg_min, deg_max):
        st, _ = self.request(MSG_ARM_CONFIG, struct.pack(
            "<BBhhhh", joint, servo_id, raw_min, raw_max,
            int(round(deg_min * 10)), int(round(deg_max * 10))))
        return STATUS_TEXT.get(st, st)

    def arm_read(self, joint=0xFF):
        st, _ = self.request(MSG_ARM_READ, struct.pack("<B", joint))
        return STATUS_TEXT.get(st, st)

    def arm_defaults(self):
        st, _ = self.request(MSG_ARM_DEFAULTS, timeout=2.0)
        return STATUS_TEXT.get(st, st)

    def arm_scan(self, hz):
        st, _ = self.request(MSG_ARM_SCAN, struct.pack("<B", hz))
        return STATUS_TEXT.get(st, st)

    def arm_cfg_status(self):
        st, pl = self.request(MSG_ARM_CFG_STATUS)
        if st != 0 or len(pl) < 4:
            return {"status": STATUS_TEXT.get(st, st)}
        return {"status": "OK", "save_pending": bool(pl[0]),
                "last_save_rc": struct.unpack_from("<b", pl, 1)[0],
                "scan_hz": pl[2], "joint_count": pl[3]}

    def wheel_state(self, seconds=0.5):
        """收集 0x84 轮速/计数帧"""
        out = []
        t0 = time.time()
        while time.time() - t0 < seconds:
            for mid, seq, pl in self.read_frames(0.05):
                if mid == MSG_WHEEL_STREAM and len(pl) >= 32:
                    up, boot, rst, fl = struct.unpack_from("<IHBB", pl, 0)
                    ticks = struct.unpack_from("<4i", pl, 8)
                    mm = struct.unpack_from("<4h", pl, 24)
                    out.append({"uptime_ms": up, "boot_id": boot, "reset_cause": rst,
                                "flags": fl, "ticks": ticks, "mm_s": mm})
        return out

    def arm_torque(self, on=True):
        st, _ = self.request(MSG_ARM_TORQUE, struct.pack("<B", 1 if on else 0))
        return STATUS_TEXT.get(st, st)

    def arm_stream(self, hz):
        st, _ = self.request(MSG_ARM_STREAM_CFG, struct.pack("<B", hz))
        return STATUS_TEXT.get(st, st)

    def buzzer(self, freq, ms):
        st, _ = self.request(MSG_BUZZER, struct.pack("<HH", freq, ms))
        return STATUS_TEXT.get(st, st)

    def lcd_page(self, page):
        st, _ = self.request(MSG_LCD_PAGE, struct.pack("<B", page))
        return STATUS_TEXT.get(st, st)

    def calibrate(self):
        st, _ = self.request(MSG_IMU_CALIBRATE)
        return STATUS_TEXT.get(st, st)

    def set_stream(self, imu_hz, odom_hz, status_hz,
                   wheel_hz=None, arm_hz=None, scan_hz=None):
        payload = struct.pack("<BBB", imu_hz, odom_hz, status_hz)
        if wheel_hz is not None:
            payload += struct.pack("<B", wheel_hz)
            if arm_hz is not None:
                payload += struct.pack("<B", arm_hz)
                if scan_hz is not None:
                    payload += struct.pack("<B", scan_hz)
        st, _ = self.request(MSG_SET_STREAM, payload)
        return STATUS_TEXT.get(st, st)

    def get_pid(self):
        st, pl = self.request(MSG_GET_PID)
        return struct.unpack_from("<3f", pl, 0)

    def set_pid(self, kp, ki, kd):
        st, _ = self.request(MSG_SET_PID, struct.pack("<3f", kp, ki, kd))
        return STATUS_TEXT.get(st, st)


def decode_flags(f: int):
    names = [
        (FLAG_MOTOR_ENABLED, "电机使能"), (FLAG_MOTOR_FAULT, "电机故障"),
        (FLAG_BATT_LOW, "低压"), (FLAG_BATT_CRITICAL, "严重低压"),
        (FLAG_IMU_OK, "IMU就绪"), (FLAG_IMU_CALIBRATED, "IMU已校准"),
        (FLAG_SERVO_BUSY, "舵机忙"), (FLAG_HW_EN_SWITCH, "使能开关闭合"),
        (FLAG_COMM_TIMEOUT, "通信超时"), (FLAG_EMERGENCY, "急停"),
        (FLAG_LCD_OK, "LCD就绪"),
    ]
    return [n for b, n in names if f & b] or ["(无)"]


def main():
    ap = argparse.ArgumentParser(description="RRC 控制板调试工具")
    ap.add_argument("--port", default=None, help="默认自动查找 /dev/rrc_uart")
    ap.add_argument("--baud", type=int, default=1000000)
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("ping")
    sub.add_parser("info")
    sub.add_parser("status")
    sub.add_parser("tasks")
    sub.add_parser("battery")
    sub.add_parser("imu-quat")
    sub.add_parser("imu-diag")
    sub.add_parser("imu-raw")
    sub.add_parser("i2c-scan")
    sub.add_parser("odom")
    sub.add_parser("wheel")
    sub.add_parser("estop")
    sub.add_parser("clear")
    sub.add_parser("reset-odom")
    sub.add_parser("calibrate")
    p = sub.add_parser("pid")
    p.add_argument("--set", nargs=3, type=float, metavar=("KP", "KI", "KD"),
                   help="在线改 PID(不写 Flash), 不给就打印当前值")

    p = sub.add_parser("enable")
    p.add_argument("on", type=int, nargs="?", default=1)

    p = sub.add_parser("velocity")
    p.add_argument("--vx", type=int, default=0)
    p.add_argument("--vy", type=int, default=0)
    p.add_argument("--wz", type=int, default=0)

    p = sub.add_parser("wheel-set")
    for i in range(1, 5):
        p.add_argument(f"--m{i}", type=int, default=0)

    p = sub.add_parser("duty")
    for i in range(1, 5):
        p.add_argument(f"--m{i}", type=int, default=0)

    p = sub.add_parser("servo")
    p.add_argument("--id", type=int, required=True)
    p.add_argument("--pos", type=int, required=True)
    p.add_argument("--time", type=int, default=1000)

    sub.add_parser("servo-scan")
    p = sub.add_parser("servo-read")
    p.add_argument("--id", type=int, required=True)
    p.add_argument("--what", type=int, default=0)

    p = sub.add_parser("arm", help="读所有关节角度")
    p.add_argument("--joint", type=int, default=0xFF)

    p = sub.add_parser("arm-move", help="按角度驱动关节(同步插补)")
    p.add_argument("--speed", type=float, default=60.0, help="度/秒")
    for i in range(8):
        p.add_argument(f"--j{i}", type=float, default=None, help=f"关节 {i} 目标角度")

    p = sub.add_parser("arm-config", help="改关节配置(舵机ID/量程/限位)")
    p.add_argument("--joint", type=int, required=True)
    p.add_argument("--id", type=int, required=True)
    p.add_argument("--raw-min", type=int, default=0)
    p.add_argument("--raw-max", type=int, default=1000)
    p.add_argument("--deg-min", type=float, default=0.0)
    p.add_argument("--deg-max", type=float, default=240.0)

    p = sub.add_parser("arm-read", help="向舵机主动回读实际位置")
    p.add_argument("--joint", type=int, default=0xFF)

    p = sub.add_parser("wheel-state", help="看 0x84 轮速+累计计数")
    p.add_argument("--seconds", type=float, default=0.5)

    sub.add_parser("arm-defaults", help="恢复出厂标定并写 Flash")
    sub.add_parser("arm-cfg", help="看标定存储状态")

    p = sub.add_parser("arm-scan", help="后台回读扫描频率")
    p.add_argument("--hz", type=int, default=10)

    p = sub.add_parser("arm-torque", help="全部关节上/掉扭矩")
    p.add_argument("--on", type=int, default=1)

    p = sub.add_parser("arm-stream", help="机械臂角度流式上报频率")
    p.add_argument("--hz", type=int, default=10)

    p = sub.add_parser("buzzer")
    p.add_argument("--freq", type=int, default=2000)
    p.add_argument("--ms", type=int, default=200)

    p = sub.add_parser("page")
    p.add_argument("page", type=int)

    p = sub.add_parser("stream")
    p.add_argument("--imu", type=int, default=100)
    p.add_argument("--odom", type=int, default=50)
    p.add_argument("--status", type=int, default=10)
    p.add_argument("--wheel", type=int, default=None, help="0x84 轮速+计数流 Hz")
    p.add_argument("--arm", type=int, default=None, help="0x83 关节角流 Hz")
    p.add_argument("--scan", type=int, default=None, help="关节后台回读扫描 Hz")

    p = sub.add_parser("listen")
    p.add_argument("--seconds", type=float, default=5.0)

    args = ap.parse_args()

    port = args.port or find_board_port()
    if not port:
        print("找不到控制板串口(1a86:55d4)。请确认 USB 线插在板子的 UART2 口上。")
        return 1
    b = Board(port, args.baud)
    try:
        if args.cmd == "ping":
            print(b.ping())
        elif args.cmd == "info":
            print(b.info())
        elif args.cmd == "status":
            print(b.status())
        elif args.cmd == "tasks":
            r = b.tasks()
            for t in r.get("tasks", []):
                print(f"  {t['task']:>6s}  剩余栈 {t['stack_free_words']:4d} 字  "
                      f"({t['stack_free_words'] * 4:4d} B)  状态={t['state']}")
            if "status" in r and r["status"] != "OK":
                print(r)
        elif args.cmd == "battery":
            print(b.battery())
        elif args.cmd == "imu-quat":
            r = b.imu_quat()
            if "q" in r:
                w, x, y, z = r["q"]
                import math
                roll = math.degrees(math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)))
                pitch = math.degrees(math.asin(max(-1, min(1, 2*(w*y-z*x)))))
                yaw = math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))
                print(f"  来源={r['source']}  q=({w:+.4f},{x:+.4f},{y:+.4f},{z:+.4f})  |q|={math.sqrt(w*w+x*x+y*y+z*z):.4f}")
                print(f"  等效欧拉: roll={roll:+.1f} pitch={pitch:+.1f} yaw={yaw:+.1f} (deg)")
                print(f"  accel={tuple(round(v,3) for v in r['accel_g'])} g   gyro={tuple(round(v,2) for v in r['gyro_dps'])} deg/s")
            else:
                print(r)
        elif args.cmd == "imu-diag":
            print(b.imu_diag())
        elif args.cmd == "imu-raw":
            print(b.imu_raw_packet())
        elif args.cmd == "i2c-scan":
            print(b.i2c_scan())
        elif args.cmd == "odom":
            print(b.odom())
        elif args.cmd == "wheel":
            print(b.wheel_speed())
        elif args.cmd == "wheel-set":
            print(b.wheel_speed_set(args.m1, args.m2, args.m3, args.m4))
        elif args.cmd == "duty":
            print(b.wheel_duty(args.m1, args.m2, args.m3, args.m4))
        elif args.cmd == "velocity":
            print(b.velocity(args.vx, args.vy, args.wz))
        elif args.cmd == "enable":
            print(b.enable(bool(args.on)))
        elif args.cmd == "estop":
            print(b.estop())
        elif args.cmd == "clear":
            print(b.clear_fault())
        elif args.cmd == "reset-odom":
            print(b.reset_odom())
        elif args.cmd == "calibrate":
            print(b.calibrate())
        elif args.cmd == "pid":
            if args.set:
                kp, ki, kd = args.set
                print(b.set_pid(kp, ki, kd), f"-> kp={kp} ki={ki} kd={kd}")
            else:
                print(b.get_pid())
        elif args.cmd == "servo":
            print(b.servo_set(args.id, args.pos, args.time))
        elif args.cmd == "servo-scan":
            found = []
            for sid in range(0, 32):
                try:
                    st, rid, what, val = b.servo_read(sid, 1, timeout=0.25)
                    if st == "OK" and 4000 < val < 13000:
                        pos = b.servo_read(sid, 0, timeout=0.25)[3]
                        found.append(sid)
                        print(f"  ID {sid:3d}  位置 {pos:4d}  电压 {val:5d} mV")
                except TimeoutError:
                    pass
            print(f"共发现 {len(found)} 个: {found}" if found else "没有舵机应答")
        elif args.cmd == "servo-read":
            print(b.servo_read(args.id, args.what))
        elif args.cmd == "arm":
            for j in b.arm_get(args.joint)["joints"]:
                print(f"  关节{j['joint']}: {j['deg']:7.1f}°  raw={j['raw']:4d}  "
                      f"{'回读有效' if j['act_valid'] else '仅指令值'}")
        elif args.cmd == "arm-move":
            joints = [(i, getattr(args, f"j{i}")) for i in range(8)
                      if getattr(args, f"j{i}") is not None]
            if not joints:
                print("至少要给一个 --jN")
                return 2
            print(b.arm_move(joints, args.speed))
        elif args.cmd == "arm-config":
            print(b.arm_config(args.joint, args.id, args.raw_min, args.raw_max,
                               args.deg_min, args.deg_max))
        elif args.cmd == "arm-read":
            print(b.arm_read(args.joint))
        elif args.cmd == "wheel-state":
            frames = b.wheel_state(args.seconds)
            if not frames:
                print("没收到 0x84 帧(检查 0x03/0x84 频率)")
            else:
                f = frames[-1]
                print(f"  uptime={f['uptime_ms']} ms  boot_id={f['boot_id']}  "
                      f"reset_cause={f['reset_cause']}  flags=0x{f['flags']:02X}")
                print(f"  ticks = {f['ticks']}")
                print(f"  mm/s  = {f['mm_s']}")
                if len(frames) > 1:
                    print(f"  收到 {len(frames)} 帧, "
                          f"{(frames[-1]['uptime_ms'] - frames[0]['uptime_ms'])} ms 内")
        elif args.cmd == "arm-defaults":
            print(b.arm_defaults())
        elif args.cmd == "arm-cfg":
            print(b.arm_cfg_status())
        elif args.cmd == "arm-scan":
            print(b.arm_scan(args.hz))
        elif args.cmd == "arm-torque":
            print(b.arm_torque(bool(args.on)))
        elif args.cmd == "arm-stream":
            print(b.arm_stream(args.hz))
        elif args.cmd == "buzzer":
            print(b.buzzer(args.freq, args.ms))
        elif args.cmd == "page":
            print(b.lcd_page(args.page))
        elif args.cmd == "stream":
            print(b.set_stream(args.imu, args.odom, args.status,
                               args.wheel, args.arm, args.scan))
        elif args.cmd == "listen":
            print(f"监听 {args.seconds}s ...")
            t0 = time.time()
            counts = {}
            while time.time() - t0 < args.seconds:
                for mid, seq, pl in b.read_frames(0.3):
                    counts[mid] = counts.get(mid, 0) + 1
                    if mid == MSG_IMU_STREAM:
                        qw, qx, qy, qz, ax, ay, az, gx, gy, gz = struct.unpack("<10f", pl)
                        print(f"IMU  q=({qw:+.3f},{qx:+.3f},{qy:+.3f},{qz:+.3f}) "
                              f"a=({ax:+5.2f},{ay:+5.2f},{az:+5.2f}) m/s2 "
                              f"w=({gx:+6.3f},{gy:+6.3f},{gz:+6.3f}) rad/s")
                    elif mid == MSG_ODOM_STREAM:
                        x, y, yaw, vx, vy, wz = struct.unpack_from("<iii hhh", pl)
                        wheels = struct.unpack_from("<4h", pl, 18)
                        print(f"ODOM x={x:6d} y={y:6d} yaw={yaw:6d} v=({vx},{vy},{wz}) w={wheels}")
                    elif mid == MSG_WHEEL_STREAM:
                        pass      # 100 Hz 太吵, 只统计不打印(需要细节用 wheel-state)
                    elif mid == MSG_ARM_STREAM:
                        n = pl[0]
                        degs = []
                        for i in range(n):
                            j, deg10 = struct.unpack_from("<Bh", pl, 1 + i * 3)
                            degs.append(deg10 / 10.0)
                        prev = globals().get("_last_arm")
                        if prev is None or any(abs(a - b) > 0.5 for a, b in zip(degs, prev)):
                            print("ARM  " + "  ".join(f"J{i}={d:.1f}" for i, d in enumerate(degs)))
                        globals()["_last_arm"] = degs
                    elif mid == MSG_STATUS_STREAM:
                        vin = struct.unpack_from("<H", pl)[0]
                        fl = struct.unpack_from("<I", pl, 2)[0]
                        print(f"STATUS vin={vin}mV flags={decode_flags(fl)}")
            print("帧统计:", {hex(k): v for k, v in counts.items()})
    finally:
        b.close()


if __name__ == "__main__":
    main()