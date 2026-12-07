#!/usr/bin/env python3
"""Công cụ PC cho inverter dsPIC33EP128MC504 (Modbus RTU qua UART + mô phỏng SIL + đồ thị Matplotlib).

Chế độ:
  python3 inverter_tool-v3.py                      # giao diện đồ họa (Tkinter + Matplotlib)
  python3 inverter_tool-v3.py --cli --port COM3    # dòng lệnh, in dữ liệu mỗi giây
  python3 inverter_tool-v3.py --sim                # giao diện, thiết bị mô phỏng (không cần phần cứng)
  python3 inverter_tool-v3.py --cli --sim --duration 20
  python3 inverter_tool-v3.py --sil                # chạy kịch bản mô phỏng SIL 20 kHz (8s) + đồ thị matplotlib
  python3 inverter_tool-v3.py --sil --duration 8 --csv sil_out.csv --no-plot

Cài đặt thư viện:
  pip install matplotlib pyserial
"""
import argparse
import csv
import math
import queue
import random
import sys
import threading
import time

try:
    import matplotlib
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
    from matplotlib.figure import Figure
    HAS_MATPLOTLIB = True
except ImportError:
    matplotlib = None
    plt = None
    FigureCanvasTkAgg = None
    NavigationToolbar2Tk = None
    Figure = None
    HAS_MATPLOTLIB = False

# ----------------------------------------------------------------------------
# Bản đồ thanh ghi (phải khớp main.c)
# ----------------------------------------------------------------------------
REG_STATE, REG_FAULT, REG_M, REG_VFB, REG_IFB, REG_TFB, REG_TEMP = range(7)
REG_FREQ, REG_VFB_TARGET, REG_IFB_TRIP, REG_KP, REG_KI, REG_SS_MS = range(7, 13)
REG_CMD, REG_UPTIME_LO, REG_UPTIME_HI, REG_RETRY, REG_FW, REG_UNLOCK = range(13, 19)
N_REGS = 19
UNLOCK_KEY = 0xA55A
CMD_START, CMD_STOP, CMD_CLEAR = 1, 2, 3

ST_BOOT, ST_IDLE, ST_PRECHARGE, ST_SOFTSTART, ST_RUN, ST_FAULT = range(6)
FAULT_NONE = 0
FAULT_OC = 2        # Quá dòng
FAULT_OV = 3        # Quá áp
FAULT_UV = 4        # Thấp áp
FAULT_OT = 5        # Quá nhiệt
FAULT_COMP = 6      # Tự kiểm tra comparator (lỗi phần cứng, không tự retry)

STATE_NAMES = {
    ST_BOOT: "BOOT",
    ST_IDLE: "IDLE",
    ST_PRECHARGE: "PRECHARGE",
    ST_SOFTSTART: "SOFTSTART",
    ST_RUN: "RUN",
    ST_FAULT: "FAULT",
}
FAULT_NAMES = {
    FAULT_NONE: "Không lỗi",
    FAULT_OC: "Quá dòng",
    FAULT_OV: "Quá áp",
    FAULT_UV: "Thấp áp",
    FAULT_OT: "Quá nhiệt",
    FAULT_COMP: "Tự kiểm tra comparator",
}
EXC_NAMES = {
    1: "hàm không hỗ trợ",
    2: "địa chỉ không hợp lệ",
    3: "giá trị không hợp lệ",
    4: "bị khóa / lỗi thiết bị",
}
ADC_FULL = 4095
VREF = 3.3
MB_MAX_FRAME = 72  # khớp MB_MAX_FRAME trong modbus_core.h

# Thông số mặc định cho mô phỏng SIL (khớp main.c)
SIL_FS = 20000          # Tần số ISR: 20 kHz (50 us)
SIL_DT = 1.0 / SIL_FS
SIL_MOD_MAX = 32767     # Hệ số điều chế Q15 (0..32767)
SIL_PI_SHIFT = 2        # Dịch phải trong bộ điều khiển PI gia số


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
# Lõi mô phỏng SIL (Software-in-the-Loop) bám sát thuật toán firmware main.c
# ----------------------------------------------------------------------------
class InverterSIL:
    """Mô phỏng SIL tần số ISR 20 kHz + vòng điều khiển 10 ms (PI gia số Q15).

    Dùng chung cho cả chế độ chạy kịch bản offline (--sil) và làm mô hình vật lý
    cho thiết bị mô phỏng Modbus (SimDevice).
    Tham số `load_ratio`: tỉ lệ tải 0.0 (không tải) .. 1.0 (100% tải định mức) .. 2.0 (200% tải).
    """

    def __init__(
        self,
        freq=50,
        vfb_target=1861,
        ifb_trip=806,
        kp=12,
        ki=8,
        ss_ms=1500,
        pi_shift=SIL_PI_SHIFT,
        remote_en=True,
    ):
        self.freq = int(freq)
        self.vfb_target = int(vfb_target)
        self.ifb_trip = int(ifb_trip)
        self.kp = int(kp)
        self.ki = int(ki)
        self.ss_ms = int(ss_ms)
        self.pi_shift = int(pi_shift)
        self.remote_en = bool(remote_en)

        self.state = ST_BOOT
        self.state_timer_ms = 0.0
        self.retry_cnt = 0
        self.fault_code = FAULT_NONE

        # Biến điều chế & PI gia số Q15
        self.phase = 0.0
        self.mod_index = 0.0        # 0.0 .. 1.0
        self.pi_out = 0
        self.prev_err = 0

        # Lọc ADC nửa chu kỳ & bảo vệ quá dòng tức thời
        self.vfb_acc = 0.0
        self.vfb_cnt = 0
        self.vfb_avg = 0
        self.ifb_peak = 0.0
        self.ifb_avg = 5.0
        self.oc_cnt = 0

        # Trạng thái mạch lực ảo (Plant bậc 1, hằng số thời gian LC + biến áp ~15 ms)
        self.v_out_rms = 0.0
        self.temp_c = 28.0

    @property
    def vfb_ov(self):
        return int(self.vfb_target * 1.25)

    @property
    def vfb_uv(self):
        return int(self.vfb_target * 0.60)

    def change_state(self, new_st):
        self.state = new_st
        self.state_timer_ms = 0.0
        if new_st in (ST_IDLE, ST_PRECHARGE, ST_FAULT):
            self.mod_index = 0.0
            self.pi_out = 0
            self.prev_err = 0

    def trigger_fault(self, code):
        self.fault_code = code
        self.mod_index = 0.0
        self.pi_out = 0
        if code != FAULT_COMP:
            self.retry_cnt += 1
        self.change_state(ST_FAULT)

    def step_20khz(self, load_ratio=0.25, inject_oc=False):
        """Một bước ISR 50 us (20 kHz): DDS sin, mạch lực ảo, lọc OC 3 mẫu, tích lũy VFB."""
        lr = max(0.0, float(load_ratio))
        # 1. DDS tạo sóng sin theo tần số cấu hình (50/60 Hz)
        self.phase = (self.phase + 2.0 * math.pi * self.freq * SIL_DT) % (2.0 * math.pi)
        sin_val = math.sin(self.phase)
        abs_sin = abs(sin_val)

        # 2. Mô hình mạch lực ảo (đáp ứng quán tính LC + biến áp ~15 ms)
        #    Không tải (lr=0): V_out = m * 270 V; sụt áp tuyến tính ~15% tại 100% tải (lr=1.0)
        pwm_active = self.state in (ST_SOFTSTART, ST_RUN)
        sag = max(0.45, 1.0 - 0.15 * lr)
        v_target_plant = (self.mod_index * 270.0 * sag) if pwm_active else 0.0
        self.v_out_rms += (v_target_plant - self.v_out_rms) * (SIL_DT / 0.015)

        # Quy đổi ra giá trị ADC giả lập (220 Vrms -> vfb_target ADC)
        vfb_inst = abs_sin * (self.v_out_rms / 220.0) * self.vfb_target * (math.pi / 2.0)

        # Dòng điện tức thời: không tải ~5 ADC, tỷ lệ thuận với tỉ lệ tải & điện áp đầu ra
        if inject_oc:
            ifb_inst = max(900.0, self.ifb_trip + 100.0)
        elif pwm_active:
            ifb_inst = 5.0 + abs_sin * 600.0 * lr * (self.v_out_rms / 220.0)
        else:
            ifb_inst = 5.0

        if ifb_inst > self.ifb_peak:
            self.ifb_peak = ifb_inst

        # 3. Bảo vệ quá dòng tức thời (lọc 3 mẫu liên tiếp)
        if ifb_inst > self.ifb_trip:
            self.oc_cnt += 1
            if self.oc_cnt >= 3 and self.state != ST_FAULT:
                self.trigger_fault(FAULT_OC)
        else:
            self.oc_cnt = 0

        # 4. Tích lũy VFB nửa chu kỳ (~10 ms = 200 mẫu ở 50 Hz)
        half_cycle_samples = max(1, int(round(SIL_FS / (2.0 * self.freq))))
        self.vfb_acc += vfb_inst
        self.vfb_cnt += 1
        if self.vfb_cnt >= half_cycle_samples:
            self.vfb_avg = int(self.vfb_acc / self.vfb_cnt)
            self.vfb_acc = 0.0
            self.vfb_cnt = 0

    def step_10ms(self, load_ratio=0.25):
        """Tác vụ 10 ms: máy trạng thái, kiểm tra OV/UV/OT và bộ điều khiển PI gia số."""
        self.state_timer_ms += 10.0

        # Cập nhật nhiệt độ mô phỏng bậc 1 và giá trị dòng đỉnh nửa chu kỳ
        lr = max(0.0, float(load_ratio))
        t_eq = 28.0 + 40.0 * lr * (self.mod_index / 0.85 if self.mod_index > 0 else 0.0)
        self.temp_c += (t_eq - self.temp_c) * (0.01 / 60.0)
        self.ifb_avg = self.ifb_peak if self.ifb_peak > 0 else 5.0
        self.ifb_peak = 0.0

        if not self.remote_en and self.state in (ST_PRECHARGE, ST_SOFTSTART, ST_RUN):
            self.change_state(ST_IDLE)
            return

        if self.state == ST_BOOT:
            self.mod_index = 0.0
            if self.state_timer_ms >= 500.0:
                self.change_state(ST_PRECHARGE if self.remote_en else ST_IDLE)

        elif self.state == ST_IDLE:
            self.mod_index = 0.0
            if self.remote_en:
                self.change_state(ST_PRECHARGE)

        elif self.state == ST_PRECHARGE:
            if self.state_timer_ms >= 20.0:
                self.change_state(ST_SOFTSTART)

        elif self.state == ST_SOFTSTART:
            # Tăng tuyến tính trong ss_ms (mặc định 1500 ms) lên 0.85
            ss_ms = max(100.0, float(self.ss_ms))
            self.mod_index = min(0.85, (self.state_timer_ms / ss_ms) * 0.85)
            if self.state_timer_ms >= ss_ms:
                self.pi_out = int(self.mod_index * SIL_MOD_MAX)
                self.prev_err = 0
                self.change_state(ST_RUN)

        elif self.state == ST_RUN:
            # Kiểm tra OV / UV / OT
            if self.vfb_avg > self.vfb_ov:
                self.trigger_fault(FAULT_OV)
                return
            if self.vfb_avg < self.vfb_uv:
                self.trigger_fault(FAULT_UV)
                return
            if self.temp_c > 85.0:
                self.trigger_fault(FAULT_OT)
                return

            # Bộ điều khiển PI gia số (task_vfb_pi)
            err = self.vfb_target - self.vfb_avg
            delta_u = ((self.kp * (err - self.prev_err)) + (self.ki * err)) >> self.pi_shift
            self.pi_out = max(0, min(SIL_MOD_MAX, self.pi_out + delta_u))
            self.prev_err = err
            self.mod_index = self.pi_out / float(SIL_MOD_MAX)

            # Chạy ổn định > 60 s thì đặt lại bộ đếm retry
            if self.state_timer_ms > 60000.0:
                self.retry_cnt = 0

        elif self.state == ST_FAULT:
            self.mod_index = 0.0
            if (
                self.fault_code != FAULT_COMP
                and self.remote_en
                and self.retry_cnt <= 5
                and self.state_timer_ms >= 5000.0
                and self.temp_c < 70.0
            ):
                self.fault_code = FAULT_NONE
                self.change_state(ST_PRECHARGE)

    def advance_ms(self, dt_ms, load_ratio=0.25, inject_oc=False):
        """Tiến mô phỏng theo khoảng thời gian thực dt_ms (dùng cho SimDevice)."""
        n_10ms = int(dt_ms // 10.0)
        if n_10ms <= 0:
            return 0.0
        n_10ms = min(n_10ms, 150)
        for _ in range(n_10ms):
            for _ in range(200):
                self.step_20khz(load_ratio=load_ratio, inject_oc=inject_oc)
            self.step_10ms(load_ratio=load_ratio)
            inject_oc = False
        return n_10ms * 10.0


def run_sil_scenario(
    duration=8.0,
    base_load=0.25,
    freq=50,
    vfb_target=1861,
    ifb_trip=806,
    kp=12,
    ki=8,
    ss_ms=1500,
    csv_path=None,
    show_plot=True,
):
    """Chạy kịch bản mô phỏng SIL 20 kHz:
    - t = 0.0 s .. 3.0 s: chạy ở tải nền `base_load` (mặc định 25%)
    - t = 3.0 s .. 4.5 s: tăng tải đột ngột lên >= 115% (gây sụt áp)
    - t = 4.5 s .. 4.501 s: tiêm lỗi quá dòng tức thời (1 ms)
    """
    sim = InverterSIL(
        freq=freq,
        vfb_target=vfb_target,
        ifb_trip=ifb_trip,
        kp=kp,
        ki=ki,
        ss_ms=ss_ms,
        remote_en=True,
    )
    steps = int(duration * SIL_FS)
    log_t, log_vrms, log_mod, log_st, log_fault, log_vfb, log_ifb = [], [], [], [], [], [], []
    step_load = max(1.15, float(base_load) + 0.30)

    csv_f = open(csv_path, "w", newline="") if csv_path else None
    writer = csv.writer(csv_f) if csv_f else None
    if writer:
        csv_f.write("sep=,\n")
        writer.writerow(("t_s", "load_pct", "v_out_rms", "vfb_avg", "ifb_avg", "mod_index", "state", "state_name", "fault", "fault_name"))

    try:
        for i in range(steps):
            t = i * SIL_DT
            load = step_load if (3.0 <= t < 4.5) else float(base_load)
            inject_oc = 4.5 <= t < 4.501

            sim.step_20khz(load_ratio=load, inject_oc=inject_oc)
            if i % 200 == 0:  # Mỗi 10 ms
                sim.step_10ms(load_ratio=load)
                log_t.append(t)
                log_vrms.append(sim.v_out_rms)
                log_mod.append(sim.mod_index)
                log_st.append(sim.state)
                log_fault.append(sim.fault_code)
                log_vfb.append(sim.vfb_avg)
                log_ifb.append(sim.ifb_avg)
                if writer:
                    writer.writerow((
                        round(t, 4),
                        round(load * 100.0, 1),
                        round(sim.v_out_rms, 3),
                        sim.vfb_avg,
                        round(sim.ifb_avg, 1),
                        round(sim.mod_index, 5),
                        sim.state,
                        STATE_NAMES.get(sim.state, "?"),
                        sim.fault_code,
                        FAULT_NAMES.get(sim.fault_code, "?"),
                    ))
    finally:
        if csv_f:
            csv_f.close()

    print(
        "Hoàn tất SIL %.1f s (%d mẫu 10 ms) | Tải nền: %.0f%% | Trạng thái cuối: %s | Lỗi: %s | V_out=%.1f V | m=%.3f"
        % (
            duration,
            len(log_t),
            base_load * 100.0,
            STATE_NAMES.get(sim.state, "?"),
            FAULT_NAMES.get(sim.fault_code, "?"),
            sim.v_out_rms,
            sim.mod_index,
        )
    )

    if show_plot:
        if not HAS_MATPLOTLIB:
            raise ModbusError("Thiếu matplotlib để vẽ đồ thị SIL: pip install matplotlib (hoặc dùng --no-plot)")

        fig, (ax1, ax2, ax3) = plt.subplots(3, 1, sharex=True, figsize=(10, 7))
        ax1.plot(log_t, log_vrms, label="V_out RMS (V)", color="tab:blue")
        ax1.axhline(220.0, color="gray", linestyle="--", label="Target 220V")
        ax1.set_ylabel("Điện áp (V)")
        ax1.legend()
        ax1.grid(True)

        ax2.plot(log_t, log_mod, label="Modulation Index", color="tab:orange")
        ax2.set_ylabel("Hệ số điều chế")
        ax2.legend()
        ax2.grid(True)

        ax3.step(
            log_t,
            log_st,
            where="post",
            label="State (0:BOOT, 1:IDLE, 2:PRE, 3:SS, 4:RUN, 5:FAULT)",
            color="tab:red",
        )
        ax3.set_ylabel("Trạng thái")
        ax3.set_xlabel("Thời gian (s)")
        ax3.set_yticks(list(STATE_NAMES.keys()))
        ax3.set_yticklabels([STATE_NAMES[k] for k in STATE_NAMES])
        ax3.legend()
        ax3.grid(True)

        fig.suptitle("Mô phỏng SIL Inverter dsPIC33EP (20 kHz ISR + 10 ms PI gia số)")
        plt.tight_layout()
        plt.show()

    return log_t, log_vrms, log_mod, log_st


# ----------------------------------------------------------------------------
# Truyền tải: cổng nối tiếp thật hoặc thiết bị mô phỏng
# ----------------------------------------------------------------------------
class SerialTransport:
    def __init__(self, port, baud, timeout=0.3):
        try:
            import serial  # pyserial  # pyright: ignore[reportMissingModuleSource]
        except ImportError:
            raise ModbusError("Thiếu pyserial: pip install pyserial")
        try:
            self.ser = serial.Serial(port, baud, bytesize=8, parity="N", stopbits=1, timeout=timeout)
        except OSError as e:
            raise ModbusError("Không mở được cổng %s: %s" % (port, e)) from e

    def exchange(self, request: bytes, expected_len_fn):
        """Gửi khung, đọc phản hồi. expected_len_fn(header3) -> tổng số byte phải đọc."""
        try:
            self.ser.reset_input_buffer()
            self.ser.write(request)
            head = self.ser.read(3)
            if len(head) < 3:
                raise ModbusTimeout("Không có phản hồi")
            total = expected_len_fn(head)
            rest = self.ser.read(total - 3)
        except OSError as e:
            raise ModbusError("Lỗi cổng nối tiếp: %s" % e) from e
        data = head + rest
        if len(data) < total:
            raise ModbusTimeout("Phản hồi bị cắt ngắn")
        return data

    def close(self):
        try:
            self.ser.close()
        except OSError:
            pass


class Master:
    """Master Modbus RTU tối giản: 0x03, 0x06, 0x10."""

    def __init__(self, transport, addr=1, read_retries=2):
        self.t = transport
        self.addr = addr
        self.read_retries = max(0, int(read_retries))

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
        last_err = None
        for attempt in range(self.read_retries + 1):
            try:
                d = self._txrx(body, fc)
                if d[2] != count * 2:
                    raise ModbusError("Số byte phản hồi sai")
                return [(d[3 + 2 * i] << 8) | d[4 + 2 * i] for i in range(count)]
            except ModbusException:
                raise                          # thiết bị đã phản hồi ngoại lệ hợp lệ, không thử lại
            except ModbusError as e:
                last_err = e
                if attempt < self.read_retries:
                    time.sleep(0.02)
        raise last_err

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
# Thiết bị mô phỏng Modbus: bọc lõi InverterSIL để giao tiếp qua giao thức Modbus
# ----------------------------------------------------------------------------
class SimDevice:
    """Thiết bị Modbus mô phỏng sử dụng lõi vật lý & PI gia số InverterSIL."""

    def __init__(self, addr=1):
        self.addr = addr
        self.lock = threading.Lock()
        self.t0 = time.monotonic()
        self._last_step = self.t0
        self._rem_ms = 0.0
        self.load = 0.25                      # tỉ lệ tải 0.0 (0%) .. 2.0 (200%)
        self.unlock_until = 0.0
        self.sil = InverterSIL(
            freq=50, vfb_target=1861, ifb_trip=806, kp=12, ki=8, ss_ms=1500, remote_en=True
        )

    # ---- điều khiển môi trường giả lập (thread-safe)
    def set_load(self, load_ratio: float):
        with self.lock:
            self.load = max(0.0, min(2.0, float(load_ratio)))

    def set_temp(self, temp_c: float):
        with self.lock:
            self.sil.temp_c = max(0.0, min(120.0, float(temp_c)))

    def trigger_hw_fault(self):
        with self.lock:
            self.sil.trigger_fault(FAULT_COMP)

    # ---- mô phỏng thời gian
    def _step(self):
        now = time.monotonic()
        dt_ms = (now - self._last_step) * 1000.0 + self._rem_ms
        if dt_ms < 10.0:
            return
        self._last_step = now
        advanced = self.sil.advance_ms(dt_ms, load_ratio=self.load, inject_oc=False)
        self._rem_ms = max(0.0, min(9.99, dt_ms - advanced))

    # ---- thanh ghi
    def _read(self, a):
        now = time.monotonic()
        up = int(now - self.t0)
        s = self.sil
        ifb_val = max(0, int(s.ifb_avg + random.uniform(-3, 3)))
        table = {
            REG_STATE: s.state,
            REG_FAULT: s.fault_code,
            REG_M: int(s.mod_index * SIL_MOD_MAX),
            REG_VFB: int(s.vfb_avg),
            REG_IFB: ifb_val,
            REG_TFB: int(1500 + s.temp_c * 3),
            REG_TEMP: int(s.temp_c * 10) & 0xFFFF,
            REG_FREQ: s.freq,
            REG_VFB_TARGET: s.vfb_target,
            REG_IFB_TRIP: s.ifb_trip,
            REG_KP: s.kp,
            REG_KI: s.ki,
            REG_SS_MS: s.ss_ms,
            REG_CMD: 1 if s.remote_en else 0,
            REG_UPTIME_LO: up & 0xFFFF,
            REG_UPTIME_HI: up >> 16,
            REG_RETRY: s.retry_cnt,
            REG_FW: 0x0102,
            REG_UNLOCK: max(0, int(math.ceil(self.unlock_until - now))),
        }
        return table.get(a)

    def _write(self, a, v):
        now = time.monotonic()
        unlocked = now < self.unlock_until
        s = self.sil
        if a == REG_FREQ:
            if s.state not in (ST_IDLE, ST_FAULT):  # chỉ cho đổi tần số khi IDLE hoặc FAULT
                return 4
            if v not in (50, 60):
                return 3
            s.freq = v
        elif a == REG_VFB_TARGET:
            if not unlocked:
                return 4
            if not 500 <= v <= 2500:
                return 3
            s.vfb_target = v
        elif a == REG_IFB_TRIP:
            if not unlocked:
                return 4
            if not 100 <= v <= 1000:
                return 3
            s.ifb_trip = v
        elif a in (REG_KP, REG_KI):
            if v > 64:
                return 3
            if a == REG_KP:
                s.kp = v
            else:
                s.ki = v
        elif a == REG_SS_MS:
            if not 100 <= v <= 10000:
                return 3
            s.ss_ms = v
        elif a == REG_CMD:
            if v == CMD_START:
                s.remote_en = True
            elif v == CMD_STOP:
                s.remote_en = False
            elif v == CMD_CLEAR:
                if s.state == ST_FAULT and s.fault_code != FAULT_COMP:
                    s.retry_cnt = 0
                    s.state_timer_ms = 5000.0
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
                # Sao lưu để đảm bảo tính nguyên tử (rollback nếu có lỗi giữa chừng)
                s = self.sil
                snap = (
                    s.freq, s.vfb_target, s.ifb_trip, s.kp, s.ki, s.ss_ms,
                    s.remote_en, s.retry_cnt, s.state_timer_ms, self.unlock_until,
                )
                for i in range(qty):
                    v = (frame[7 + 2 * i] << 8) | frame[8 + 2 * i]
                    r = self._write(start + i, v)
                    if r:
                        (
                            s.freq, s.vfb_target, s.ifb_trip, s.kp, s.ki, s.ss_ms,
                            s.remote_en, s.retry_cnt, s.state_timer_ms, self.unlock_until,
                        ) = snap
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
    FIELDS = (
        "t", "state", "fault", "m_pct", "vfb", "vfb_v", "ifb", "ifb_v",
        "temp_c", "freq", "vfb_target", "ifb_trip", "kp", "ki", "ss_ms",
        "enabled", "uptime_s", "retry", "fw", "unlock_s",
    )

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


def open_device(sim: bool, port: str, baud: int, addr: int):
    if sim:
        dev = SimDevice(addr)
        return Device(Master(SimTransport(dev), addr)), dev
    if not port:
        raise ModbusError("Thiếu --port (hoặc dùng --sim)")
    return Device(Master(SerialTransport(port, baud), addr)), None


# ----------------------------------------------------------------------------
# Chế độ dòng lệnh
# ----------------------------------------------------------------------------
def run_cli(args):
    dev, sim = open_device(args.sim, args.port, args.baud, args.addr)
    if sim is not None and args.load is not None:
        sim.set_load(args.load / 100.0)
    csv_f = open(args.csv, "w", newline="") if args.csv else None
    writer = csv.writer(csv_f) if csv_f else None
    if writer:
        csv_f.write("sep=,\n")
        writer.writerow(Telemetry.FIELDS)
        csv_f.flush()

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

    t_end = time.monotonic() + args.duration if args.duration else None
    try:
        while True:
            try:
                t = dev.poll()
                print("%-9s %-24s m=%5.1f%%  VFB=%4d (%.2f V)  IFB=%4d (%.2f V)  T=%s  f=%d Hz  retry=%d" % (
                    t.state_name, t.fault_name, t.m_pct, t.vfb, t.vfb_v, t.ifb, t.ifb_v,
                    "—" if t.temp_c is None else "%.1f C" % t.temp_c, t.freq, t.retry))
                if writer:
                    writer.writerow(t.row())
                    csv_f.flush()
            except ModbusError as e:
                print("Lỗi:", e)
            if t_end and time.monotonic() >= t_end:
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
            now = time.monotonic()
            if now >= next_poll:
                next_poll = now + self.period
                try:
                    self.out.put(("tele", self.dev.poll()))
                except ModbusError as e:
                    self.out.put(("err", str(e)))

    def stop(self):
        self.running = False


def run_gui(args):
    import tkinter as tk
    from tkinter import ttk, filedialog, messagebox

    if HAS_MATPLOTLIB:
        matplotlib.use("TkAgg")

    class App:
        HISTORY = 480                          # số mẫu hiển thị (~2 phút ở 0,25 s)

        def __init__(self, root):
            self.root = root
            root.title("Inverter dsPIC33EP - Giám sát và điều khiển Modbus")
            self.worker = None
            self.dev = None
            self.sim = None
            self.hist = []
            self.last_tele = None              # lưu bản ghi gần nhất để so sánh khi bấm Áp dụng
            self.err_until = 0.0               # giữ thông báo lỗi không bị tele ghi đè ngay
            self.csv_f = None
            self.csv_w = None
            self.vars = {}
            self._build()
            if args.load is not None:
                pct = max(0.0, min(150.0, float(args.load)))
                self.load_var.set(pct)
                self.load_lbl.config(text="Tải giả lập: %.0f%%" % pct)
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
            self.port_cb = ttk.Combobox(
                top, textvariable=self.port_var, width=14, values=self._ports(),
                postcommand=lambda: self.port_cb.config(values=self._ports())
            )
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
            ttk.Button(top, text="Kịch bản SIL (8s)", command=self._on_run_sil).pack(side="right", padx=4)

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
            btn_row = ttk.Frame(par)
            btn_row.grid(row=len(rows), column=0, columnspan=2, pady=4, sticky="w")
            ttk.Button(btn_row, text="Áp dụng", command=self.apply).pack(side="left", padx=(0, 4))
            ttk.Button(btn_row, text="Đọc lại", command=self.sync_entries).pack(side="left", padx=(0, 4))
            ttk.Button(btn_row, text="Mở khóa (*) 30 s",
                       command=lambda: self.send(self.dev_unlock)).pack(side="left")
            ttk.Label(par, text="* cần mở khóa; tham số chỉ nằm trong RAM",
                      foreground="#666").grid(row=len(rows) + 1, column=0, columnspan=2, sticky="w")

            # ---- Khung điều khiển mô phỏng môi trường
            sim_box = ttk.LabelFrame(body, text="Giả lập môi trường (Sim SIL)", padding=6)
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
                sim_box, text="Lỗi phần cứng (Fault 6)",
                command=self._on_sim_fault
            )
            self.btn_sim_fault.pack(fill="x")
            self._set_sim_controls(False)

            right = ttk.Frame(body)
            right.grid(row=0, column=1, rowspan=4, sticky="nsew", padx=4, pady=4)
            body.columnconfigure(1, weight=1)
            body.rowconfigure(0, weight=1)

            if HAS_MATPLOTLIB:
                self.fig = Figure(figsize=(6.4, 4.4), dpi=100)
                self.ax1 = self.fig.add_subplot(211)
                self.ax2 = self.fig.add_subplot(212, sharex=self.ax1)
                self.fig.subplots_adjust(left=0.11, right=0.97, top=0.93, bottom=0.11, hspace=0.32)

                (self.ln_vfb,) = self.ax1.plot([], [], color="#1565c0", lw=1.6, label="VFB")
                (self.ln_ifb,) = self.ax1.plot([], [], color="#ef6c00", lw=1.6, label="IFB")
                self.ax1.set_title("VFB và IFB (mức ADC, 0..4095)", fontsize=10, loc="left")
                self.ax1.set_ylim(0, ADC_FULL)
                self.ax1.set_xlim(0, self.HISTORY - 1)
                self.ax1.grid(True, linestyle="--", alpha=0.45)
                self.ax1.legend(loc="upper right", fontsize=8)

                (self.ln_temp,) = self.ax2.plot([], [], color="#6a1b9a", lw=1.6, label="Nhiệt độ (°C)")
                self.ax2.set_title("Nhiệt độ (°C)", fontsize=10, loc="left")
                self.ax2.set_ylim(0, 100)
                self.ax2.set_xlim(0, self.HISTORY - 1)
                self.ax2.set_xlabel("Mẫu (0,25 s / mẫu)", fontsize=9)
                self.ax2.grid(True, linestyle="--", alpha=0.45)
                self.ax2.legend(loc="upper right", fontsize=8)

                self.mpl_canvas = FigureCanvasTkAgg(self.fig, master=right)
                self.mpl_canvas.get_tk_widget().pack(fill="both", expand=True)
                self.mpl_toolbar = NavigationToolbar2Tk(self.mpl_canvas, right, pack_toolbar=False)
                self.mpl_toolbar.update()
                self.mpl_toolbar.pack(fill="x")
            else:
                self.c1 = tk.Canvas(right, width=520, height=230, bg="white", highlightthickness=1,
                                    highlightbackground="#bbb")
                self.c1.pack(fill="both", expand=True, pady=(0, 6))
                self.c2 = tk.Canvas(right, width=520, height=150, bg="white", highlightthickness=1,
                                    highlightbackground="#bbb")
                self.c2.pack(fill="both", expand=True)

            self.status = tk.StringVar(value="Chưa kết nối" + ("" if HAS_MATPLOTLIB else " (chưa cài matplotlib)"))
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

        def _on_run_sil(self):
            def _read_int(reg, default):
                txt = self.entries[reg].get().strip()
                try:
                    return int(txt) if txt else default
                except ValueError:
                    return default

            try:
                run_sil_scenario(
                    duration=8.0,
                    base_load=self.load_var.get() / 100.0,
                    freq=_read_int(REG_FREQ, 50),
                    vfb_target=_read_int(REG_VFB_TARGET, 1861),
                    ifb_trip=_read_int(REG_IFB_TRIP, 806),
                    kp=_read_int(REG_KP, 12),
                    ki=_read_int(REG_KI, 8),
                    ss_ms=_read_int(REG_SS_MS, 1500),
                    show_plot=True,
                )
            except Exception as e:
                messagebox.showerror("Lỗi chạy kịch bản SIL", str(e))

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
            sim_mode = self.sim_var.get()
            port = self.port_var.get().strip()
            try:
                baud = int(self.baud_var.get())
                addr = int(self.addr_var.get())
                dev, sim = open_device(sim_mode, port, baud, addr)
            except Exception as e:
                messagebox.showerror("Không kết nối được", str(e))
                return
            self.dev, self.sim = dev, sim
            self.last_tele = None
            self.hist.clear()
            self._clear_entries()
            self._set_sim_controls(sim is not None)
            if sim is not None:
                sim.set_load(self.load_var.get() / 100.0)
                sim.set_temp(self.temp_var.get())
            self.worker = Worker(dev)
            self.worker.start()
            self.btn_conn.config(text="Ngắt kết nối")
            self.status.set("Đang kết nối (mô phỏng SIL)..." if sim_mode else "Đang kết nối %s..." % port)

        def disconnect(self):
            if self.worker:
                self.worker.stop()
                self.worker.join(timeout=1.0)
                self.worker = None
                try:
                    self.dev.close()
                except Exception:
                    pass
            self.dev = None
            self.sim = None
            self.last_tele = None
            self.hist.clear()
            self._clear_entries()
            self.draw()
            self._set_sim_controls(False)
            self.btn_conn.config(text="Kết nối")
            self.status.set("Đã ngắt kết nối")

        def _clear_entries(self):
            for e in self.entries.values():
                e.delete(0, "end")

        def sync_entries(self):
            if not self.last_tele:
                self.err_until = time.monotonic() + 2.0
                self.status.set("Chưa có dữ liệu từ thiết bị")
                return
            t = self.last_tele
            for reg, val in ((REG_FREQ, t.freq), (REG_VFB_TARGET, t.vfb_target),
                             (REG_IFB_TRIP, t.ifb_trip), (REG_KP, t.kp), (REG_KI, t.ki),
                             (REG_SS_MS, t.ss_ms)):
                e = self.entries[reg]
                e.delete(0, "end")
                e.insert(0, str(val))
            self.err_until = time.monotonic() + 2.0
            self.status.set("Đã đồng bộ tham số từ thiết bị")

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
                self.csv_f.flush()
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
                self.csv_f.flush()
            self.draw()

        # ---- vẽ đồ thị (Matplotlib nhúng trực tiếp vào Tkinter, dự phòng tk.Canvas)
        def draw(self):
            if HAS_MATPLOTLIB:
                xs = list(range(len(self.hist)))
                self.ln_vfb.set_data(xs, [t.vfb for t in self.hist])
                self.ln_ifb.set_data(xs, [t.ifb for t in self.hist])
                tx = [i for i, t in enumerate(self.hist) if t.temp_c is not None]
                ty = [t.temp_c for t in self.hist if t.temp_c is not None]
                self.ln_temp.set_data(tx, ty)
                self.mpl_canvas.draw_idle()
                return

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
    ap.add_argument("--sim", action="store_true", help="dùng thiết bị mô phỏng Modbus (lõi SIL)")
    ap.add_argument("--sil", action="store_true", help="chạy kịch bản mô phỏng SIL 20 kHz offline")
    ap.add_argument("--load", type=float, default=None, help="mức tải giả lập ban đầu (%%, ví dụ 0..150)")
    ap.add_argument("--no-plot", action="store_true", help="không mở đồ thị matplotlib khi chạy --sil")
    ap.add_argument("--cli", action="store_true", help="chạy dòng lệnh, không mở giao diện")
    ap.add_argument("--interval", type=float, default=1.0, help="chu kỳ in (giây), chế độ CLI")
    ap.add_argument("--duration", type=float, default=0, help="thời gian chạy (giây), 0 = mặc định (8s với --sil, vô hạn với --cli)")
    ap.add_argument("--csv", help="ghi dữ liệu ra file CSV (chế độ --cli hoặc --sil)")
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
        if args.sil:
            run_sil_scenario(
                duration=args.duration if args.duration > 0 else 8.0,
                base_load=(args.load / 100.0) if args.load is not None else 0.25,
                freq=args.freq if args.freq is not None else 50,
                vfb_target=args.vfb_target if args.vfb_target is not None else 1861,
                ifb_trip=args.ifb_trip if args.ifb_trip is not None else 806,
                kp=args.kp if args.kp is not None else 12,
                ki=args.ki if args.ki is not None else 8,
                ss_ms=args.ss_ms if args.ss_ms is not None else 1500,
                csv_path=args.csv,
                show_plot=not args.no_plot,
            )
        elif args.cli:
            run_cli(args)
        else:
            run_gui(args)
    except ModbusError as e:
        print("Lỗi:", e)
        sys.exit(1)


if __name__ == "__main__":
    main()