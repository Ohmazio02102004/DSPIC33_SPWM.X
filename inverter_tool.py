#!/usr/bin/env python3
"""Công cụ PC cho inverter dsPIC33EP128MC504 (Modbus RTU qua UART).

Chế độ:
  python3 inverter_tool.py                      # giao diện đồ họa (Tkinter)
  python3 inverter_tool.py --cli --port COM3    # dòng lệnh, in dữ liệu mỗi giây
  python3 inverter_tool.py --sim                # giao diện, thiết bị mô phỏng (không cần phần cứng)
  python3 inverter_tool.py --cli --sim --duration 20

Cần: Python 3.8+, pyserial (chỉ khi nối thiết bị thật):  pip install pyserial
Bản đồ thanh ghi: xem README.md mục 8 và comment đầu mục Modbus trong main.c.
"""
import argparse
import csv
import math
import queue
import random
import sys
import threading
import time

# ----------------------------------------------------------------------------
# Bản đồ thanh ghi (phải khớp main.c)
# ----------------------------------------------------------------------------
REG_STATE, REG_FAULT, REG_M, REG_VFB, REG_IFB, REG_TFB, REG_TEMP = range(7)
REG_FREQ, REG_VFB_TARGET, REG_IFB_TRIP, REG_KP, REG_KI, REG_SS_MS = range(7, 13)
REG_CMD, REG_UPTIME_LO, REG_UPTIME_HI, REG_RETRY, REG_FW, REG_UNLOCK = range(13, 19)
N_REGS = 19
UNLOCK_KEY = 0xA55A
CMD_START, CMD_STOP, CMD_CLEAR = 1, 2, 3

STATE_NAMES = {0: "BOOT", 1: "IDLE", 2: "PRECHARGE", 3: "SOFTSTART", 4: "RUN", 5: "FAULT"}
FAULT_NAMES = {0: "Không lỗi", 2: "Quá dòng", 3: "Quá áp", 4: "Thấp áp",
               5: "Quá nhiệt", 6: "Tự kiểm tra comparator"}
EXC_NAMES = {1: "hàm không hỗ trợ", 2: "địa chỉ không hợp lệ", 3: "giá trị không hợp lệ",
             4: "bị khóa / lỗi thiết bị"}
ADC_FULL = 4095
VREF = 3.3
MB_MAX_FRAME = 72  # khớp MB_MAX_FRAME trong modbus_core.h


class ModbusError(Exception):
    pass


class ModbusException(ModbusError):
    def __init__(self, code):
        super().__init__("Ngoại lệ Modbus %d: %s" % (code, EXC_NAMES.get(code, "?")))
        self.code = code


class ModbusTimeout(ModbusError):
    pass


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def with_crc(body: bytes) -> bytes:
    c = crc16(body)
    return body + bytes([c & 0xFF, c >> 8])


# ----------------------------------------------------------------------------
# Truyền tải: cổng nối tiếp thật hoặc thiết bị mô phỏng
# ----------------------------------------------------------------------------
class SerialTransport:
    def __init__(self, port, baud, timeout=0.3):
        try:
            import serial  # pyserial  # pyright: ignore[reportMissingModuleSource]
        except ImportError:
            raise ModbusError("Thiếu pyserial: pip install pyserial")
        self.ser = serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1, timeout=timeout)

    def exchange(self, request: bytes, expected_len_fn):
        """Gửi khung, đọc phản hồi. expected_len_fn(header3) -> tổng số byte phải đọc."""
        self.ser.reset_input_buffer()
        self.ser.write(request)
        head = self.ser.read(3)
        if len(head) < 3:
            raise ModbusTimeout("Không có phản hồi")
        total = expected_len_fn(head)
        rest = self.ser.read(total - 3)
        data = head + rest
        if len(data) < total:
            raise ModbusTimeout("Phản hồi bị cắt ngắn")
        return data

    def close(self):
        self.ser.close()


class Master:
    """Master Modbus RTU tối giản: 0x03, 0x06, 0x10."""

    def __init__(self, transport, addr=1):
        self.t = transport
        self.addr = addr

    @staticmethod
    def _len_fn_factory(fc, qty=0):
        def fn(head):
            if head[1] & 0x80:
                return 5                       # addr, fc|0x80, code, crc(2)
            if fc in (3, 4):
                total = 5 + head[2]            # addr, fc, bytecount, data, crc(2)
                if total > MB_MAX_FRAME:
                    raise ModbusError("Độ dài phản hồi bất thường (%d)" % total)
                return total
            return 8                           # echo FC06/FC16
        return fn

    def _txrx(self, body: bytes, fc: int) -> bytes:
        data = self.t.exchange(with_crc(body), self._len_fn_factory(fc))
        if crc16(data[:-2]) != (data[-2] | (data[-1] << 8)):
            raise ModbusError("Sai CRC phản hồi")
        if data[0] != self.addr:
            raise ModbusError("Phản hồi từ địa chỉ khác (%d)" % data[0])
        if data[1] == (fc | 0x80):
            raise ModbusException(data[2])
        if data[1] != fc:
            raise ModbusError("Mã hàm phản hồi sai")
        return data

    def read_regs(self, start, count, fc=3):
        body = bytes([self.addr, fc, start >> 8, start & 0xFF, count >> 8, count & 0xFF])
        d = self._txrx(body, fc)
        if d[2] != count * 2:
            raise ModbusError("Số byte phản hồi sai")
        return [(d[3 + 2 * i] << 8) | d[4 + 2 * i] for i in range(count)]

    def write_reg(self, addr, value):
        body = bytes([self.addr, 6, addr >> 8, addr & 0xFF, (value >> 8) & 0xFF, value & 0xFF])
        self._txrx(body, 6)

    def write_regs(self, start, values):
        n = len(values)
        body = bytes([self.addr, 0x10, start >> 8, start & 0xFF, n >> 8, n & 0xFF, 2 * n])
        for v in values:
            body += bytes([(v >> 8) & 0xFF, v & 0xFF])
        self._txrx(body, 0x10)

    def close(self):
        self.t.close()


# ----------------------------------------------------------------------------
# Thiết bị mô phỏng: máy trạng thái giống firmware + mô hình đơn giản
# ----------------------------------------------------------------------------
class SimDevice:
    """Mô phỏng gần đúng hành vi firmware để thử giao diện khi chưa có phần cứng.
    Không phải mô hình vật lý chính xác của inverter."""

    def __init__(self, addr=1):
        self.addr = addr
        self.lock = threading.Lock()
        self.t0 = time.monotonic()
        self.regs = [0] * N_REGS
        self.state = 0
        self.t_state = self.t0
        self.m = 0.0                          # 0..0.95
        self.fault = 0
        self.retry = 0
        self.load = 0.25                      # 0..2.0
        self.temp = 28.0
        self.remote_en = True
        self.unlock_until = 0.0
        self.cfg = {"freq": 50, "vfb": 1861, "ifb_trip": 806, "kp": 4, "ki": 4, "ss_ms": 1500}
        self.vfb = 0.0
        self.ifb = 5.0
        self._last_step = self.t0
        self.k = 2326.0                       # mức ADC cho m = 1,0 khi không tải

    # ---- điều khiển môi trường giả lập (thread-safe)
    def set_load(self, load_ratio: float):
        with self.lock:
            self.load = max(0.0, min(2.0, float(load_ratio)))

    def set_temp(self, temp_c: float):
        with self.lock:
            self.temp = max(0.0, min(120.0, float(temp_c)))

    def trigger_hw_fault(self):
        with self.lock:
            self.fault = 6                    # lỗi phần cứng comparator (không tự retry)
            self.state = 5                    # FAULT
            self.m = 0.0
            self.t_state = time.monotonic()

    # ---- mô phỏng thời gian
    def _enter(self, st):
        self.state = st
        self.t_state = time.monotonic()
        if st == 3:
            self.m = 0.0
        if st == 1:
            self.m = 0.0

    def _step(self):
        now = time.monotonic()
        dt = now - self._last_step
        if dt < 0.01:
            return
        self._last_step = now
        tgt = self.cfg["vfb"]
        sag = max(0.5, 1.0 - 0.08 * self.load)
        if self.state in (3, 4):
            self.vfb += ((self.k * self.m * sag) - self.vfb) * min(1.0, dt / 0.05)
            self.ifb = 5 + 600 * self.load * (self.m / 0.8) + random.uniform(-4, 4)
        else:
            self.vfb += (0 - self.vfb) * min(1.0, dt / 0.3)
            self.ifb = 5 + random.uniform(-3, 3)
        self.temp += ((28 + 40 * self.load * (self.m / 0.8 if self.m else 0)) - self.temp) * dt / 60.0

        el = now - self.t_state
        if not self.remote_en and self.state in (2, 3, 4):
            self._enter(1)
        if self.state == 0 and el >= 0.5:
            self._enter(2 if self.remote_en else 1)
        elif self.state == 1 and self.remote_en:
            self._enter(2)
        elif self.state == 2 and el >= 0.02:
            self._enter(3)
        elif self.state == 3:
            step = 0.95 * dt / (self.cfg["ss_ms"] / 1000.0)
            self.m = min(0.95, self.m + step)
            if self.vfb >= tgt * 0.97:
                self._enter(4)
            elif self.m >= 0.95 and el > self.cfg["ss_ms"] / 1000.0 + 0.5:
                self._fault(4)
        elif self.state == 4:
            e = tgt - self.vfb
            self.m = max(0.0, min(0.95, self.m + (self.cfg["ki"] * e / 4.0) * dt / 0.05 / 32767.0))
            if self.ifb > self.cfg["ifb_trip"]:
                self._fault(2)
            if self.temp > 85:
                self._fault(5)
            if el > 60:
                self.retry = 0
        elif self.state == 5:
            if self.fault != 6 and self.remote_en and el >= 5.0 and self.retry <= 5 and self.temp < 70:
                self.fault = 0
                self._enter(2)

    def _fault(self, code):
        self.fault = code
        self.retry += 1
        self._enter(5)
        self.m = 0.0

    # ---- thanh ghi
    def _read(self, a):
        now = time.monotonic()
        up = int(now - self.t0)
        table = {
            REG_STATE: self.state, REG_FAULT: self.fault, REG_M: int(self.m * 32767),
            REG_VFB: int(self.vfb), REG_IFB: int(self.ifb), REG_TFB: int(1500 + self.temp * 3),
            REG_TEMP: int(self.temp * 10) & 0xFFFF, REG_FREQ: self.cfg["freq"],
            REG_VFB_TARGET: self.cfg["vfb"], REG_IFB_TRIP: self.cfg["ifb_trip"],
            REG_KP: self.cfg["kp"], REG_KI: self.cfg["ki"], REG_SS_MS: self.cfg["ss_ms"],
            REG_CMD: 1 if self.remote_en else 0,
            REG_UPTIME_LO: up & 0xFFFF, REG_UPTIME_HI: up >> 16, REG_RETRY: self.retry,
            REG_FW: 0x0102,
            REG_UNLOCK: max(0, int(math.ceil(self.unlock_until - now))),
        }
        return table.get(a)

    def _write(self, a, v):
        now = time.monotonic()
        unlocked = now < self.unlock_until
        if a == REG_FREQ:
            if self.state not in (1, 5):       # chỉ cho đổi tần số khi IDLE hoặc FAULT
                return 4
            if v not in (50, 60):
                return 3
            self.cfg["freq"] = v
        elif a == REG_VFB_TARGET:
            if not unlocked:
                return 4
            if not 500 <= v <= 2500:
                return 3
            self.cfg["vfb"] = v
        elif a == REG_IFB_TRIP:
            if not unlocked:
                return 4
            if not 100 <= v <= 1000:
                return 3
            self.cfg["ifb_trip"] = v
        elif a in (REG_KP, REG_KI):
            if v > 64:
                return 3
            self.cfg["kp" if a == REG_KP else "ki"] = v
        elif a == REG_SS_MS:
            if not 100 <= v <= 10000:
                return 3
            self.cfg["ss_ms"] = v
        elif a == REG_CMD:
            if v == CMD_START:
                self.remote_en = True
            elif v == CMD_STOP:
                self.remote_en = False
            elif v == CMD_CLEAR:
                if self.state == 5 and self.fault != 6:
                    self.retry = 0
                    self.t_state = now - 5.0
            else:
                return 3
        elif a == REG_UNLOCK:
            if v != UNLOCK_KEY:
                return 3
            self.unlock_until = now + 30.0
        else:
            return 2
        return 0

    # ---- giao thức (viết độc lập với lõi C, chỉ để mô phỏng)
    def handle(self, frame: bytes) -> bytes:
        with self.lock:
            self._step()
            if len(frame) < 4 or frame[0] not in (self.addr, 0):
                return b""
            if crc16(frame[:-2]) != (frame[-2] | (frame[-1] << 8)):
                return b""
            a, fc = frame[0], frame[1]

            def exc(code):
                return with_crc(bytes([a, fc | 0x80, code]))

            if fc in (3, 4) and len(frame) == 8:
                start = (frame[2] << 8) | frame[3]
                qty = (frame[4] << 8) | frame[5]
                if not 1 <= qty <= 32:
                    return exc(3)
                out = bytes([a, fc, qty * 2])
                for i in range(qty):
                    v = self._read(start + i)
                    if v is None:
                        return exc(2)
                    out += bytes([v >> 8, v & 0xFF])
                return with_crc(out)
            if fc == 6 and len(frame) == 8:
                r = self._write((frame[2] << 8) | frame[3], (frame[4] << 8) | frame[5])
                return exc(r) if r else with_crc(frame[:6])
            if fc == 0x10 and len(frame) >= 9:
                start = (frame[2] << 8) | frame[3]
                qty = (frame[4] << 8) | frame[5]
                if not 1 <= qty <= 16 or frame[6] != 2 * qty or len(frame) != 9 + 2 * qty:
                    return exc(3)
                for i in range(qty):
                    v = (frame[7 + 2 * i] << 8) | frame[8 + 2 * i]
                    r = self._write(start + i, v)
                    if r:
                        return exc(r)
                return with_crc(frame[:6])
            return exc(1)


class SimTransport:
    def __init__(self, dev: SimDevice):
        self.dev = dev

    def exchange(self, request, expected_len_fn):
        resp = self.dev.handle(request)
        if not resp:
            raise ModbusTimeout("Không có phản hồi (mô phỏng)")
        return resp

    def close(self):
        pass


# ----------------------------------------------------------------------------
# Tầng ứng dụng: đọc/ghi dữ liệu có ý nghĩa
# ----------------------------------------------------------------------------
class Telemetry:
    FIELDS = ("t", "state", "fault", "m_pct", "vfb", "vfb_v", "ifb", "ifb_v",
              "temp_c", "freq", "vfb_target", "ifb_trip", "kp", "ki", "ss_ms",
              "enabled", "uptime_s", "retry", "fw", "unlock_s")

    def __init__(self, regs, t):
        s16 = lambda v: v - 65536 if v >= 32768 else v
        self.t = t
        self.state = regs[REG_STATE]
        self.fault = regs[REG_FAULT]
        self.m_pct = regs[REG_M] * 100.0 / 32767.0
        self.vfb = regs[REG_VFB]
        self.vfb_v = regs[REG_VFB] * VREF / ADC_FULL
        self.ifb = regs[REG_IFB]
        self.ifb_v = regs[REG_IFB] * VREF / ADC_FULL
        raw_t = s16(regs[REG_TEMP])
        self.temp_c = None if raw_t <= -900 else raw_t / 10.0
        self.freq = regs[REG_FREQ]
        self.vfb_target = regs[REG_VFB_TARGET]
        self.ifb_trip = regs[REG_IFB_TRIP]
        self.kp, self.ki = regs[REG_KP], regs[REG_KI]
        self.ss_ms = regs[REG_SS_MS]
        self.enabled = bool(regs[REG_CMD])
        self.uptime_s = regs[REG_UPTIME_LO] | (regs[REG_UPTIME_HI] << 16)
        self.retry = regs[REG_RETRY]
        self.fw = regs[REG_FW]
        self.unlock_s = regs[REG_UNLOCK]

    @property
    def state_name(self):
        return STATE_NAMES.get(self.state, "?%d" % self.state)

    @property
    def fault_name(self):
        return FAULT_NAMES.get(self.fault, "?%d" % self.fault)

    def row(self):
        return [getattr(self, f) for f in self.FIELDS]


class Device:
    """Gói Master với các thao tác của dự án."""

    def __init__(self, master):
        self.m = master

    def poll(self):
        return Telemetry(self.m.read_regs(0, N_REGS), time.time())

    def command(self, cmd):
        self.m.write_reg(REG_CMD, cmd)

    def unlock(self):
        self.m.write_reg(REG_UNLOCK, UNLOCK_KEY)

    def set_param(self, reg, value):
        self.m.write_reg(reg, int(value))

    def close(self):
        self.m.close()


def open_device(args):
    if args.sim:
        dev = SimDevice(args.addr)
        return Device(Master(SimTransport(dev), args.addr)), dev
    if not args.port:
        raise ModbusError("Thiếu --port (hoặc dùng --sim)")
    return Device(Master(SerialTransport(args.port, args.baud), args.addr)), None


# ----------------------------------------------------------------------------
# Chế độ dòng lệnh
# ----------------------------------------------------------------------------
def run_cli(args):
    dev, _ = open_device(args)
    csv_f = open(args.csv, "w", newline="") if args.csv else None
    writer = csv.writer(csv_f) if csv_f else None
    if writer:
        csv_f.write("sep=,\n")
        writer.writerow(Telemetry.FIELDS)

    if args.start:
        dev.command(CMD_START)
    if args.stop:
        dev.command(CMD_STOP)
    if args.clear:
        dev.command(CMD_CLEAR)
    for reg, name in ((REG_FREQ, "freq"), (REG_KP, "kp"), (REG_KI, "ki"), (REG_SS_MS, "ss_ms")):
        v = getattr(args, name)
        if v is not None:
            dev.set_param(reg, v)
    if args.vfb_target is not None or args.ifb_trip is not None:
        dev.unlock()
        if args.vfb_target is not None:
            dev.set_param(REG_VFB_TARGET, args.vfb_target)
        if args.ifb_trip is not None:
            dev.set_param(REG_IFB_TRIP, args.ifb_trip)

    t_end = time.time() + args.duration if args.duration else None
    try:
        while True:
            try:
                t = dev.poll()
                print("%-9s %-24s m=%5.1f%%  VFB=%4d (%.2f V)  IFB=%4d (%.2f V)  T=%s  f=%d Hz  retry=%d" % (
                    t.state_name, t.fault_name, t.m_pct, t.vfb, t.vfb_v, t.ifb, t.ifb_v,
                    "—" if t.temp_c is None else "%.1f C" % t.temp_c, t.freq, t.retry))
                if writer:
                    writer.writerow(t.row())
            except ModbusError as e:
                print("Lỗi:", e)
            if t_end and time.time() >= t_end:
                break
            time.sleep(args.interval)
    except KeyboardInterrupt:
        pass
    finally:
        dev.close()
        if csv_f:
            csv_f.close()


# ----------------------------------------------------------------------------
# Giao diện đồ họa
# ----------------------------------------------------------------------------
class Worker(threading.Thread):
    """Luồng giao tiếp: thăm dò định kỳ và thực hiện lệnh từ hàng đợi."""

    def __init__(self, dev, period=0.25):
        super().__init__(daemon=True)
        self.dev = dev
        self.period = period
        self.cmds = queue.Queue()
        self.out = queue.Queue()
        self.running = True

    def submit(self, fn, *a):
        self.cmds.put((fn, a))

    def run(self):
        next_poll = 0.0
        while self.running:
            try:
                fn, a = self.cmds.get(timeout=0.02)
                try:
                    fn(*a)
                    self.out.put(("ok", "Đã thực hiện"))
                except ModbusError as e:
                    self.out.put(("err", str(e)))
            except queue.Empty:
                pass
            if time.time() >= next_poll:
                next_poll = time.time() + self.period
                try:
                    self.out.put(("tele", self.dev.poll()))
                except ModbusError as e:
                    self.out.put(("err", str(e)))

    def stop(self):
        self.running = False


def run_gui(args):
    import tkinter as tk
    from tkinter import ttk, filedialog, messagebox

    class App:
        HISTORY = 480                          # số mẫu hiển thị (~2 phút ở 0,25 s)

        def __init__(self, root):
            self.root = root
            root.title("Inverter dsPIC33EP - Giám sát và điều khiển Modbus")
            self.worker = None
            self.sim = None
            self.hist = []
            self.last_tele = None              # lưu bản ghi gần nhất để so sánh khi bấm Áp dụng
            self.err_until = 0.0               # giữ thông báo lỗi không bị tele ghi đè ngay
            self.csv_f = None
            self.csv_w = None
            self.vars = {}
            self._build()
            if args.sim:
                self.sim_var.set(True)
                self.connect()
            root.protocol("WM_DELETE_WINDOW", self.close)
            root.after(100, self.pump)

        # ---- dựng giao diện
        def _build(self):
            top = ttk.Frame(self.root, padding=6)
            top.pack(fill="x")
            ttk.Label(top, text="Cổng:").pack(side="left")
            self.port_var = tk.StringVar(value=args.port or "")
            self.port_cb = ttk.Combobox(top, textvariable=self.port_var, width=14, values=self._ports())
            self.port_cb.pack(side="left", padx=2)
            ttk.Label(top, text="Baud:").pack(side="left")
            self.baud_var = tk.StringVar(value=str(args.baud))
            ttk.Entry(top, textvariable=self.baud_var, width=8).pack(side="left", padx=2)
            ttk.Label(top, text="Địa chỉ:").pack(side="left")
            self.addr_var = tk.StringVar(value=str(args.addr))
            ttk.Entry(top, textvariable=self.addr_var, width=4).pack(side="left", padx=2)
            self.sim_var = tk.BooleanVar(value=False)
            ttk.Checkbutton(top, text="Mô phỏng", variable=self.sim_var).pack(side="left", padx=6)
            self.btn_conn = ttk.Button(top, text="Kết nối", command=self.toggle)
            self.btn_conn.pack(side="left", padx=4)
            self.log_var = tk.BooleanVar(value=False)
            ttk.Checkbutton(top, text="Ghi CSV", variable=self.log_var, command=self.toggle_log).pack(side="left", padx=6)

            body = ttk.Frame(self.root, padding=6)
            body.pack(fill="both", expand=True)

            left = ttk.LabelFrame(body, text="Trạng thái", padding=6)
            left.grid(row=0, column=0, sticky="nsew", padx=4, pady=4)
            for i, (key, label) in enumerate([
                    ("state", "Trạng thái"), ("fault", "Lỗi"), ("m", "Hệ số điều chế"),
                    ("vfb", "VFB"), ("ifb", "IFB"), ("temp", "Nhiệt độ"), ("freq", "Tần số"),
                    ("uptime", "Thời gian chạy"), ("retry", "Số lần thử lại"), ("fw", "Firmware")]):
                ttk.Label(left, text=label + ":").grid(row=i, column=0, sticky="w")
                v = tk.StringVar(value="—")
                self.vars[key] = v
                lbl = ttk.Label(left, textvariable=v, width=26)
                lbl.grid(row=i, column=1, sticky="w", padx=6)
                if key in ("state", "fault"):
                    self.vars[key + "_lbl"] = lbl

            ctl = ttk.LabelFrame(body, text="Điều khiển", padding=6)
            ctl.grid(row=1, column=0, sticky="nsew", padx=4, pady=4)
            for text, cmd in (("Chạy", CMD_START), ("Dừng", CMD_STOP), ("Xóa lỗi", CMD_CLEAR)):
                ttk.Button(ctl, text=text, command=lambda c=cmd: self.send(self.dev_cmd, c)).pack(side="left", padx=4)

            par = ttk.LabelFrame(body, text="Tham số", padding=6)
            par.grid(row=2, column=0, sticky="nsew", padx=4, pady=4)
            self.entries = {}
            rows = [("Tần số (50/60)", REG_FREQ, False), ("Mục tiêu VFB (ADC)", REG_VFB_TARGET, True),
                    ("Ngưỡng IFB (ADC)", REG_IFB_TRIP, True), ("PI Kp", REG_KP, False),
                    ("PI Ki", REG_KI, False), ("Soft-start (ms)", REG_SS_MS, False)]
            for i, (label, reg, protected) in enumerate(rows):
                ttk.Label(par, text=label + (" *" if protected else "")).grid(row=i, column=0, sticky="w")
                e = ttk.Entry(par, width=8)
                e.grid(row=i, column=1, padx=6, pady=1)
                self.entries[reg] = e
            ttk.Button(par, text="Áp dụng", command=self.apply).grid(row=len(rows), column=0, pady=4)
            ttk.Button(par, text="Mở khóa (*) 30 s", command=lambda: self.send(self.dev_unlock)).grid(row=len(rows), column=1, pady=4)
            ttk.Label(par, text="* cần mở khóa; tham số chỉ nằm trong RAM",
                      foreground="#666").grid(row=len(rows) + 1, column=0, columnspan=2, sticky="w")

            # ---- Khung điều khiển mô phỏng môi trường
            sim_box = ttk.LabelFrame(body, text="Giả lập môi trường (Sim)", padding=6)
            sim_box.grid(row=3, column=0, sticky="nsew", padx=4, pady=4)

            self.load_lbl = ttk.Label(sim_box, text="Tải giả lập: 25%")
            self.load_lbl.pack(anchor="w")
            self.load_var = tk.DoubleVar(value=25.0)
            self.load_scale = ttk.Scale(
                sim_box, from_=0, to=150, variable=self.load_var,
                command=self._on_sim_load
            )
            self.load_scale.pack(fill="x", pady=(0, 6))

            self.temp_lbl = ttk.Label(sim_box, text="Ép nhiệt độ: 28 °C")
            self.temp_lbl.pack(anchor="w")
            self.temp_var = tk.DoubleVar(value=28.0)
            self.temp_scale = ttk.Scale(
                sim_box, from_=25, to=100, variable=self.temp_var,
                command=self._on_sim_temp
            )
            self.temp_scale.pack(fill="x", pady=(0, 6))

            self.btn_sim_fault = ttk.Button(
                sim_box, text="Giả lập lỗi quá dòng phần cứng (Fault 6)",
                command=self._on_sim_fault
            )
            self.btn_sim_fault.pack(fill="x")
            self._set_sim_controls(False)

            right = ttk.Frame(body)
            right.grid(row=0, column=1, rowspan=4, sticky="nsew", padx=4, pady=4)
            body.columnconfigure(1, weight=1)
            body.rowconfigure(0, weight=1)
            self.c1 = tk.Canvas(right, width=520, height=230, bg="white", highlightthickness=1,
                                highlightbackground="#bbb")
            self.c1.pack(fill="both", expand=True, pady=(0, 6))
            self.c2 = tk.Canvas(right, width=520, height=150, bg="white", highlightthickness=1,
                                highlightbackground="#bbb")
            self.c2.pack(fill="both", expand=True)

            self.status = tk.StringVar(value="Chưa kết nối")
            ttk.Label(self.root, textvariable=self.status, relief="sunken", anchor="w").pack(fill="x")

        def _set_sim_controls(self, enabled: bool):
            st = "normal" if enabled else "disabled"
            self.load_scale.config(state=st)
            self.temp_scale.config(state=st)
            self.btn_sim_fault.config(state=st)

        def _on_sim_load(self, val):
            pct = float(val)
            self.load_lbl.config(text="Tải giả lập: %.0f%%" % pct)
            if self.sim is not None:
                self.sim.set_load(pct / 100.0)

        def _on_sim_temp(self, val):
            t = float(val)
            self.temp_lbl.config(text="Ép nhiệt độ: %.0f °C" % t)
            if self.sim is not None:
                self.sim.set_temp(t)

        def _on_sim_fault(self):
            if self.sim is not None:
                self.sim.trigger_hw_fault()

        @staticmethod
        def _ports():
            try:
                from serial.tools import list_ports  # pyright: ignore[reportMissingModuleSource]
                return [p.device for p in list_ports.comports()]
            except Exception:
                return []

        # ---- kết nối
        def toggle(self):
            if self.worker:
                self.disconnect()
            else:
                self.connect()

        def connect(self):
            class A:  # đối tượng tham số giả cho open_device
                pass
            a = A()
            a.sim = self.sim_var.get()
            a.port = self.port_var.get().strip()
            try:
                a.baud = int(self.baud_var.get())
                a.addr = int(self.addr_var.get())
                dev, sim = open_device(a)
            except Exception as e:
                messagebox.showerror("Không kết nối được", str(e))
                return
            self.dev, self.sim = dev, sim
            self.last_tele = None
            self._set_sim_controls(sim is not None)
            if sim is not None:
                sim.set_load(self.load_var.get() / 100.0)
                sim.set_temp(self.temp_var.get())
            self.worker = Worker(dev)
            self.worker.start()
            self.btn_conn.config(text="Ngắt kết nối")
            self.status.set("Đang kết nối (mô phỏng)..." if a.sim else "Đang kết nối %s..." % a.port)

        def disconnect(self):
            if self.worker:
                self.worker.stop()
                self.worker.join(timeout=1.0)
                self.worker = None
                try:
                    self.dev.close()
                except Exception:
                    pass
            self.sim = None
            self.last_tele = None
            self._set_sim_controls(False)
            self.btn_conn.config(text="Kết nối")
            self.status.set("Đã ngắt kết nối")

        def close(self):
            self.disconnect()
            if self.csv_f:
                self.csv_f.close()
            self.root.destroy()

        # ---- lệnh
        def send(self, fn, *a):
            if not self.worker:
                self.status.set("Chưa kết nối")
                return
            self.worker.submit(fn, *a)

        def dev_cmd(self, c):
            self.dev.command(c)

        def dev_unlock(self):
            self.dev.unlock()

        def apply(self):
            if not self.worker:
                self.status.set("Chưa kết nối")
                return
            cur = {}
            if self.last_tele:
                t = self.last_tele
                cur = {
                    REG_FREQ: t.freq, REG_VFB_TARGET: t.vfb_target,
                    REG_IFB_TRIP: t.ifb_trip, REG_KP: t.kp,
                    REG_KI: t.ki, REG_SS_MS: t.ss_ms,
                }
            sent = 0
            for reg, e in self.entries.items():
                txt = e.get().strip()
                if not txt:
                    continue
                try:
                    val = int(txt)
                except ValueError:
                    self.err_until = time.monotonic() + 4.0
                    self.status.set("Giá trị không phải số nguyên: %s" % txt)
                    return
                if reg in cur and val == cur[reg]:
                    continue                   # bỏ qua thanh ghi không đổi để tránh lỗi khóa (4)
                self.worker.submit(self.dev.set_param, reg, val)
                sent += 1
            if sent == 0:
                self.err_until = time.monotonic() + 2.0
                self.status.set("Không có tham số nào thay đổi")

        def toggle_log(self):
            if self.log_var.get():
                path = filedialog.asksaveasfilename(defaultextension=".csv",
                                                    filetypes=[("CSV", "*.csv")])
                if not path:
                    self.log_var.set(False)
                    return
                self.csv_f = open(path, "w", newline="")
                self.csv_f.write("sep=,\n")
                self.csv_w = csv.writer(self.csv_f)
                self.csv_w.writerow(Telemetry.FIELDS)
            elif self.csv_f:
                self.csv_f.close()
                self.csv_f = self.csv_w = None

        # ---- nhận dữ liệu
        def pump(self):
            if self.worker:
                try:
                    while True:
                        kind, payload = self.worker.out.get_nowait()
                        if kind == "tele":
                            self.update(payload)
                        elif kind == "err":
                            self.err_until = time.monotonic() + 4.0
                            self.status.set("Lỗi: " + payload)
                        else:
                            self.err_until = time.monotonic() + 2.0
                            self.status.set(payload)
                except queue.Empty:
                    pass
            self.root.after(100, self.pump)

        def update(self, t):
            self.last_tele = t
            v = self.vars
            v["state"].set(t.state_name)
            v["fault"].set(t.fault_name)
            v["m"].set("%.1f %%" % t.m_pct)
            v["vfb"].set("%d  (%.2f V)" % (t.vfb, t.vfb_v))
            v["ifb"].set("%d  (%.2f V)" % (t.ifb, t.ifb_v))
            v["temp"].set("—" if t.temp_c is None else "%.1f °C" % t.temp_c)
            v["freq"].set("%d Hz" % t.freq)
            v["uptime"].set("%d s" % t.uptime_s)
            v["retry"].set(str(t.retry))
            v["fw"].set("%d.%02d" % (t.fw >> 8, t.fw & 0xFF))
            colors = {"RUN": "#1a7f37", "FAULT": "#c62828"}
            v["state_lbl"].config(foreground=colors.get(t.state_name, "#000"))
            v["fault_lbl"].config(foreground="#c62828" if t.fault else "#000")
            for reg, val in ((REG_FREQ, t.freq), (REG_VFB_TARGET, t.vfb_target),
                             (REG_IFB_TRIP, t.ifb_trip), (REG_KP, t.kp), (REG_KI, t.ki),
                             (REG_SS_MS, t.ss_ms)):
                e = self.entries[reg]
                if self.root.focus_get() is not e and not e.get():
                    e.insert(0, str(val))
            if time.monotonic() >= self.err_until:
                self.status.set("Kết nối tốt" + ("" if not t.unlock_s else " — đã mở khóa còn %d s" % t.unlock_s))
            self.hist.append(t)
            self.hist = self.hist[-self.HISTORY:]
            if self.csv_w:
                self.csv_w.writerow(t.row())
            self.draw()

        # ---- vẽ đồ thị
        def draw(self):
            self._plot(self.c1, "VFB và IFB (mức ADC, 0..4095)",
                       [("VFB", "#1565c0", lambda t: t.vfb), ("IFB", "#ef6c00", lambda t: t.ifb)],
                       0, ADC_FULL)
            self._plot(self.c2, "Nhiệt độ (°C)",
                       [("Nhiệt độ", "#6a1b9a", lambda t: t.temp_c)], 0, 100)

        def _plot(self, c, title, series, lo, hi):
            c.delete("all")
            w = max(c.winfo_width(), 200)
            h = max(c.winfo_height(), 100)
            ml, mr, mt, mb = 44, 10, 20, 16
            c.create_text(ml, 8, text=title, anchor="w", fill="#333")
            for k in range(5):
                y = mt + (h - mt - mb) * k / 4
                c.create_line(ml, y, w - mr, y, fill="#e0e0e0")
                c.create_text(ml - 4, y, text="%g" % (hi - (hi - lo) * k / 4), anchor="e", fill="#777")
            n = len(self.hist)
            if n < 2:
                return
            for si, (name, color, fn) in enumerate(series):
                pts = []
                for i, t in enumerate(self.hist):
                    val = fn(t)
                    if val is None:
                        continue
                    x = ml + (w - ml - mr) * i / (self.HISTORY - 1)
                    y = mt + (h - mt - mb) * (1 - (min(max(val, lo), hi) - lo) / (hi - lo))
                    pts += [x, y]
                if len(pts) >= 4:
                    c.create_line(*pts, fill=color, width=2)
                c.create_text(w - mr - 6, mt + 10 + 14 * si, text=name, anchor="e", fill=color)

    root = tk.Tk()
    App(root)
    root.mainloop()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="cổng nối tiếp, ví dụ COM3 hoặc /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--addr", type=int, default=1, help="địa chỉ Modbus của thiết bị")
    ap.add_argument("--sim", action="store_true", help="dùng thiết bị mô phỏng")
    ap.add_argument("--cli", action="store_true", help="chạy dòng lệnh, không mở giao diện")
    ap.add_argument("--interval", type=float, default=1.0, help="chu kỳ in (giây), chế độ CLI")
    ap.add_argument("--duration", type=float, default=0, help="thời gian chạy (giây), 0 = đến khi Ctrl+C")
    ap.add_argument("--csv", help="ghi dữ liệu ra file CSV (chế độ CLI)")
    ap.add_argument("--start", action="store_true")
    ap.add_argument("--stop", action="store_true")
    ap.add_argument("--clear", action="store_true", help="xóa lỗi")
    ap.add_argument("--freq", type=int)
    ap.add_argument("--kp", type=int)
    ap.add_argument("--ki", type=int)
    ap.add_argument("--ss-ms", dest="ss_ms", type=int)
    ap.add_argument("--vfb-target", dest="vfb_target", type=int, help="tự mở khóa trước khi ghi")
    ap.add_argument("--ifb-trip", dest="ifb_trip", type=int, help="tự mở khóa trước khi ghi")
    args = ap.parse_args()

    try:
        if args.cli:
            run_cli(args)
        else:
            run_gui(args)
    except ModbusError as e:
        print("Lỗi:", e)
        sys.exit(1)


if __name__ == "__main__":
    main()
