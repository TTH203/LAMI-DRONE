"""
sysmon.py - [V3 FPS DIAG] Theo dõi nhiệt độ CPU và cờ giảm xung (throttle) của Raspberry Pi.

Pi 4 tự giảm xung khi CPU >= 80-85 °C hoặc khi nguồn yếu (undervoltage) -> FPS tụt dù code không đổi.
Đọc mỗi 2 s trong luồng riêng (không làm chậm vòng xử lý). Trên máy không phải Pi thì trả về NaN / -1.
"""
import math
import subprocess
import threading
import time

THROTTLE_BITS = {0: "nguồn yếu (undervoltage)", 1: "đang khóa tần số ARM", 2: "đang giảm xung (throttled)",
                 3: "chạm giới hạn nhiệt mềm"}


def _read_temp():
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            return int(f.read().strip()) / 1000.0
    except (OSError, ValueError):
        return math.nan


def _read_throttled():
    try:
        with open("/sys/devices/platform/soc/soc:firmware/get_throttled") as f:
            return int(f.read().strip(), 16)
    except (OSError, ValueError):
        pass
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                             timeout=2, text=True).stdout
        return int(out.strip().split("=")[1], 16)
    except Exception:
        return -1


def describe_throttled(v):
    if v is None or v < 0:
        return "không rõ"
    now = [txt for b, txt in THROTTLE_BITS.items() if v & (1 << b)]
    past = [txt for b, txt in THROTTLE_BITS.items() if v & (1 << (b + 16))]
    if not now and not past:
        return "bình thường"
    s = ("ĐANG: " + ", ".join(now)) if now else ""
    if past:
        s += ("; " if s else "") + "đã từng: " + ", ".join(past)
    return s


class SysMonitor(threading.Thread):
    def __init__(self, period_s=2.0):
        super().__init__(daemon=True, name="sysmon")
        self.period = period_s
        self.temp_c = math.nan
        self.throttled = -1
        self.running = True
        self._warned = set()

    def run(self):
        while self.running:
            self.temp_c = _read_temp()
            self.throttled = _read_throttled()
            if math.isfinite(self.temp_c) and self.temp_c >= 80 and "hot" not in self._warned:
                self._warned.add("hot")
                print(f"[SysMon] CẢNH BÁO: CPU {self.temp_c:.0f} °C -> Pi sẽ giảm xung, FPS tụt. Gắn tản nhiệt / quạt")
            if self.throttled > 0 and (self.throttled & 0xF) and "thr" not in self._warned:
                self._warned.add("thr")
                print(f"[SysMon] CẢNH BÁO: Pi {describe_throttled(self.throttled)} -> FPS sẽ tụt")
            time.sleep(self.period)

    def stop(self):
        self.running = False
