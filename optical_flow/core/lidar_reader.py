import os
import sys
import time
import math
import threading
import random
# === [TASK 2 ADDED]: Thêm deque để làm bộ nhớ đệm lưu mẫu LiDAR theo mốc thời gian ===
from collections import deque


# === [TASK 1 KEEP]: Giải mã gói tin 9-byte TF-Mini / TF-Luna ===
class TFParser:
    def __init__(self):
        self.buffer = bytearray()
        self.n_bad_checksum = 0

    def feed(self, chunk):
        frames = []
        self.buffer.extend(chunk)
        while len(self.buffer) >= 9:
            if self.buffer[0] != 0x59 or self.buffer[1] != 0x59:
                del self.buffer[0]
                continue

            frame_bytes = self.buffer[:9]
            chk = sum(frame_bytes[:8]) & 0xFF
            if chk != frame_bytes[8]:
                self.n_bad_checksum += 1
                del self.buffer[0]
                continue

            dist_cm = frame_bytes[2] | (frame_bytes[3] << 8)
            strength = frame_bytes[4] | (frame_bytes[5] << 8)
            temp_raw = frame_bytes[6] | (frame_bytes[7] << 8)
            temp_c = (temp_raw / 8.0) - 256.0

            status = "ok" if dist_cm != 65535 and 100 <= strength != 65535 else "weak"
            frames.append({
                "dist_m": dist_cm / 100.0,
                "strength": strength,
                "temp_c": temp_c,
                "status": status,
                "valid": status == "ok"
            })
            del self.buffer[:9]
        return frames


# === [LIDAR FIX]: Danh sách cổng Serial thường gặp, dùng khi port: "auto" hoặc cổng cấu hình không có dữ liệu ===
def candidate_ports(preferred=None, last_active=None, exclude=()):
    cands = []
    if last_active:
        cands.append(str(last_active))
    if preferred and str(preferred).lower() != "auto":
        cands.append(str(preferred))
    if sys.platform.startswith("win"):
        try:
            from serial.tools import list_ports
            cands += [p.device for p in list_ports.comports()]
        except Exception:
            pass
    else:
        # GPIO UART trên Raspberry Pi trước, rồi đến USB-UART
        # [PIXHAWK FIX] Thêm UART phụ của Pi 4 (dtoverlay=uart2..5 -> /dev/ttyAMA1..5)
        linux = ["/dev/serial0", "/dev/ttyAMA0", "/dev/ttyAMA1", "/dev/ttyAMA2", "/dev/ttyAMA3",
                 "/dev/ttyAMA4", "/dev/ttyAMA5", "/dev/ttyS0", "/dev/ttyAMA10",
                 "/dev/ttyUSB0", "/dev/ttyUSB1", "/dev/ttyACM0", "/dev/ttyACM1"]
        cands += [p for p in linux if os.path.exists(p)]
    # === [LIDAR FIX 2]: Bỏ qua UART của Bluetooth trên Pi (/dev/serial1) - mở nó gây xung đột ===
    bt = os.path.realpath("/dev/serial1") if os.path.exists("/dev/serial1") else None
    if bt:
        cands = [p for p in cands if os.path.realpath(p) != bt or p == preferred]
    # === [PIXHAWK FIX]: Không bao giờ dò LiDAR trên cổng của Pixhawk (sẽ lấy mất dữ liệu MAVLink) ===
    if exclude:
        ex = {os.path.realpath(e) if not sys.platform.startswith("win") else e.upper() for e in exclude}
        cands = [p for p in cands
                 if (os.path.realpath(p) if not sys.platform.startswith("win") else p.upper()) not in ex]
    seen, out = set(), []
    for p in cands:
        key = os.path.realpath(p) if not sys.platform.startswith("win") else p.upper()
        if key not in seen:
            seen.add(key)
            out.append(p)
    return out


# === [LIDAR FIX 2]: Phát hiện serial console (getty) đang chiếm cùng cổng UART trên Pi ===
def diagnose_port_conflict(port):
    """Trả về danh sách cảnh báo nếu có tiến trình khác / console Linux dùng chung cổng."""
    if not sys.platform.startswith("linux"):
        return []
    warns = []
    real = os.path.realpath(port)
    names = {os.path.basename(port), os.path.basename(real)}
    try:
        cmdline = open("/proc/cmdline").read()
        for tok in cmdline.split():
            if tok.startswith("console="):
                dev = tok[len("console="):].split(",")[0]
                devreal = os.path.basename(os.path.realpath("/dev/" + dev))
                if dev in names or devreal in names:
                    warns.append(f"Kernel console đang dùng {dev} ({tok}). Tắt: sudo raspi-config -> "
                                 f"Interface Options -> Serial Port -> login shell: No, hardware: Yes")
    except Exception:
        pass
    me = os.getpid()
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) == me:
            continue
        try:
            for fd in os.listdir(f"/proc/{pid}/fd"):
                try:
                    if os.readlink(f"/proc/{pid}/fd/{fd}") == real:
                        cmd = open(f"/proc/{pid}/cmdline").read().replace("\0", " ").strip()
                        warns.append(f"Tiến trình PID {pid} đang mở {real}: {cmd[:80]}")
                        if "mavlink-router" in cmd:
                            warns.append("mavlink-router (cách C) đang giữ cổng này. Dùng nối trực tiếp thì tắt nó: "
                                         "sudo systemctl disable --now mavlink-router ; "
                                         "hoặc giữ router và đặt attitude.connection: \"udp:0.0.0.0:14551\"")
                        break
                except OSError:
                    pass
        except (PermissionError, FileNotFoundError):
            # Không đọc được fd của tiến trình root (vd getty) -> kiểm tra theo tên lệnh
            try:
                cmd = open(f"/proc/{pid}/cmdline").read().replace("\0", " ")
                if "getty" in cmd and any(n in cmd for n in names):
                    warns.append(f"serial-getty (PID {pid}) đang chiếm {real}. Tắt: "
                                 f"sudo systemctl disable --now serial-getty@{os.path.basename(real)}.service")
            except Exception:
                pass
    return warns


class LidarReader(threading.Thread):
    # === [TASK 2 MODIFIED]: Bổ sung serial_delay_ms, max_data_age_ms, buffer_size ===
    # === [TASK 3 MODIFIED]: Bổ sung min_dist_m, max_dist_m ===
    def __init__(self, port="auto", baudrate=115200, mock=True, default_alt=1.5,
                 serial_delay_ms=2.0, max_data_age_ms=50.0, buffer_size=100,
                 min_dist_m=0.1, max_dist_m=10.0, offset_m=0.0, scale=1.0, median_n=5,
                 exclude_ports=()):
        super().__init__(daemon=True)
        self.port = port
        self.baudrate = baudrate
        self.mock = mock
        self.default_alt = default_alt

        # === [TASK 2 ADDED]: Tham số thời gian & hàng đợi đệm ===
        self.serial_delay_sec = serial_delay_ms / 1000.0
        self.max_data_age_sec = max_data_age_ms / 1000.0
        # === [TASK 3 ADDED]: Tham số khoảng cách an toàn ===
        self.min_dist_m = min_dist_m
        self.max_dist_m = max_dist_m
        # === [CALIB]: Hiệu chỉnh khoảng cách thật: z = scale * z_đo + offset_m ===
        self.offset_m = float(offset_m)
        self.scale = float(scale)
        # === [FILTER]: Số mẫu gần nhất (theo thời gian) dùng để lấy median, chống nhiễu & gai ===
        self.median_n = max(1, int(median_n))
        # === [PIXHAWK FIX]: Các cổng thuộc thiết bị khác (Pixhawk) -> không dò ===
        self.exclude_ports = [str(p) for p in exclude_ports if p]

        self.running = False
        self.parser = TFParser()
        self.history = deque(maxlen=buffer_size)
        self.lock = threading.Lock()

        # === [LIDAR FIX]: Trạng thái kết nối để báo lỗi rõ ràng thay vì chỉ "NO_DATA" ===
        self.state = "MOCK" if mock else "CONNECTING"
        self.last_error = ""
        self.active_port = None
        self.t_last_weak = None
        self.n_valid = 0
        self.n_weak = 0
        self.n_read_errors = 0
        self.n_reconnects = 0
        # Thời gian truyền 1 byte (8N1 = 10 bit)
        self.byte_time = 10.0 / float(baudrate)

    # === [TASK 2 ADDED]: Hàm tính mốc t_sample = t_read - serial_delay ===
    # === [CALIB]: Áp dụng hệ số hiệu chỉnh cho số đo LiDAR thật ===
    def calibrate(self, raw_m):
        return self.scale * raw_m + self.offset_m

    def _add_sample(self, dist_m, t_read):
        t_sample = t_read - self.serial_delay_sec
        with self.lock:
            self.history.append((t_sample, dist_m))

    # === [LIDAR FIX]: Mở cổng + dò thử xem có gói 0x59 0x59 không ===
    def _try_open(self, serial_mod, port, probe_sec=1.0):
        try:
            try:
                # exclusive=True: chặn chương trình khác (vd main.py thứ 2, test_lidar.py) mở cùng cổng
                ser = serial_mod.Serial(port, self.baudrate, timeout=0.02, exclusive=True)
            except (TypeError, ValueError):
                ser = serial_mod.Serial(port, self.baudrate, timeout=0.02)
        except Exception as e:
            msg = str(e)
            hint = ""
            if "ermission" in msg or "Access is denied" in msg:
                hint = " -> Linux: sudo usermod -aG dialout $USER; Windows: đóng chương trình khác đang dùng cổng"
            self.last_error = f"{port}: {msg}{hint}"
            return None
        probe = TFParser()
        t0 = time.monotonic()
        got = 0
        try:
            ser.reset_input_buffer()
            while time.monotonic() - t0 < probe_sec:
                try:
                    got += len(probe.feed(ser.read(64)))
                except Exception:
                    # [LIDAR FIX 2] Lỗi "readiness ... no data" thoáng qua -> bỏ qua, đọc tiếp
                    time.sleep(0.005)
                    continue
                if got >= 3:
                    return ser
        except Exception as e:
            self.last_error = f"{port}: {e}"
            try:
                ser.close()
            except Exception:
                pass
            return None
        self.last_error = (f"{port}: mở được nhưng không thấy gói TF (0x59 0x59) "
                           f"[{probe.n_bad_checksum} lỗi checksum -> sai baudrate?]")
        ser.close()
        return None

    def _connect(self, serial_mod):
        ports = candidate_ports(self.port, self.active_port, self.exclude_ports)
        if not ports and self.exclude_ports:
            self.last_error = (f"Không còn cổng nào để dò LiDAR (đã bỏ qua cổng Pixhawk {self.exclude_ports}). "
                               f"LiDAR và Pixhawk phải nối vào 2 UART khác nhau.")
            return None
        if not ports:
            self.last_error = "Không tìm thấy cổng Serial nào"
            return None
        for p in ports:
            ser = self._try_open(serial_mod, p)
            if ser is not None:
                self.active_port = p
                print(f"[LiDAR] Đã kết nối {p} @ {self.baudrate}")
                for w in diagnose_port_conflict(p):
                    print(f"[LiDAR CẢNH BÁO] {w}")
                return ser
            print(f"[LiDAR] {self.last_error}")
        return None

    def run(self):
        self.running = True
        if self.mock:
            while self.running:
                t_read = time.monotonic()
                dist = self.default_alt + random.uniform(-0.01, 0.01)
                # === [TASK 2 MODIFIED]: Lưu vào bộ nhớ đệm thay vì gán đơn ===
                self._add_sample(dist, t_read)
                time.sleep(0.01)
            return

        try:
            import serial
        except ImportError:
            self.state = "NO_PYSERIAL"
            self.last_error = "Chưa cài pyserial: pip install pyserial"
            print(f"[LiDAR LỖI] {self.last_error}")
            return

        # === [LIDAR FIX]: Vòng lặp tự kết nối lại, không chết luồng khi lỗi ===
        while self.running:
            self.state = "CONNECTING"
            try:
                ser = self._connect(serial)
            except Exception as e:
                self.last_error = str(e)
                ser = None
            if ser is None:
                self.state = "PORT_ERROR"
                time.sleep(2.0)
                continue

            self.state = "CONNECTED"
            self.parser = TFParser()
            err_times = deque(maxlen=64)
            t_last_frame = time.monotonic()
            warned_conflict = False
            try:
                while self.running:
                    # Đọc ngay những byte đã có (không chờ đủ 64 byte) -> mốc thời gian chính xác
                    try:
                        n = ser.in_waiting
                        data = ser.read(n if n > 0 else 9)
                    except serial.SerialException as e:
                        # === [LIDAR FIX 2]: Lỗi "readiness but returned no data" -> KHÔNG chết luồng.
                        # Chỉ kết nối lại khi lỗi dồn dập (> 30 lần / giây).
                        now = time.monotonic()
                        self.n_read_errors += 1
                        err_times.append(now)
                        if not warned_conflict:
                            warned_conflict = True
                            print(f"[LiDAR CẢNH BÁO] {e}")
                            for w in diagnose_port_conflict(self.active_port) or [
                                    "Có thể serial console / chương trình khác đang đọc chung cổng UART."]:
                                print(f"[LiDAR CẢNH BÁO] {w}")
                        if sum(1 for t in err_times if now - t < 1.0) > 30:
                            raise
                        time.sleep(0.002)
                        continue
                    t_read = time.monotonic()
                    if not data:
                        # === [LIDAR FIX 2]: Watchdog - 2 s không có gói nào -> mở lại cổng ===
                        if t_read - t_last_frame > 2.0:
                            raise IOError("không nhận được gói nào trong 2 s")
                        continue
                    frames = self.parser.feed(data)
                    if frames:
                        t_last_frame = t_read
                    elif t_read - t_last_frame > 2.0:
                        raise IOError("có byte nhưng không có gói hợp lệ trong 2 s (nhiễu / sai baud)")
                    n_fr = len(frames)
                    for i, f in enumerate(frames):
                        # Lùi mốc thời gian theo số byte đến SAU gói này
                        bytes_after = len(self.parser.buffer) + 9 * (n_fr - 1 - i)
                        t_f = t_read - bytes_after * self.byte_time
                        if f["valid"]:
                            self.n_valid += 1
                            self._add_sample(self.calibrate(f["dist_m"]), t_f)
                        else:
                            self.n_weak += 1
                            self.t_last_weak = t_f
            except Exception as e:
                self.last_error = f"{self.active_port}: {e}"
                self.n_reconnects += 1
                self.state = "CONNECTING"
                print(f"[LiDAR] Mất kết nối ({e}), đang kết nối lại...")
            finally:
                try:
                    ser.close()
                except Exception:
                    pass
            time.sleep(0.5)

    # === [TASK 2 ADDED]: Hàm đồng bộ mẫu LiDAR khớp mốc thời gian ảnh t_target ===
    # === [TASK 3 MODIFIED]: Bổ sung kiểm tra LIDAR_OUT_OF_BOUNDS & LIDAR_DATA_TOO_OLD ===
    # === [LIDAR FIX]: Không trả default_alt khi không có dữ liệu thật (trả NaN), phân biệt nguyên nhân lỗi ===
    def get_synced_distance(self, t_target):
        with self.lock:
            if not self.history:
                if self.state == "NO_PYSERIAL":
                    return math.nan, 0.0, False, "LIDAR_NO_PYSERIAL"
                if self.state in ("PORT_ERROR", "CONNECTING"):
                    return math.nan, 0.0, False, "LIDAR_PORT_ERROR"
                if self.t_last_weak is not None:
                    return math.nan, 0.0, False, "LIDAR_WEAK_SIGNAL"
                return math.nan, 0.0, False, "LIDAR_NO_DATA"

            hist = list(self.history)

        # === [FILTER]: Median của N mẫu gần thời điểm chụp ảnh nhất (chỉ lấy mẫu còn "tươi") ===
        # 100 Hz, N=5 -> cửa sổ ~±25 ms quanh khung hình: loại gai đơn lẻ mà không làm trễ số đo
        near = sorted(hist, key=lambda x: abs(x[0] - t_target))[:self.median_n]
        t_sample = near[0][0]
        data_age_ms = (t_target - t_sample) * 1000.0
        fresh = sorted(d for (t, d) in near if abs(t - t_target) <= self.max_data_age_sec)
        if fresh:
            k = len(fresh)
            dist_m = fresh[k // 2] if k % 2 else 0.5 * (fresh[k // 2 - 1] + fresh[k // 2])
        else:
            dist_m = near[0][1]

        if abs(data_age_ms) > self.max_data_age_sec * 1000.0 and self.state in ("CONNECTING", "PORT_ERROR"):
            return dist_m, data_age_ms, False, "LIDAR_RECONNECTING"

        # Mẫu hợp lệ gần nhất đã quá cũ nhưng gói yếu vẫn về -> tín hiệu yếu
        if (abs(data_age_ms) > self.max_data_age_sec * 1000.0 and self.t_last_weak is not None
                and self.t_last_weak > t_sample):
            return dist_m, data_age_ms, False, "LIDAR_WEAK_SIGNAL"

        # === [TASK 3 ADDED]: Kiểm tra vượt ngưỡng độ cao an toàn ===
        if dist_m < self.min_dist_m or dist_m > self.max_dist_m:
            return dist_m, data_age_ms, False, "LIDAR_OUT_OF_BOUNDS"

        # === [TASK 3 ADDED]: Kiểm tra độ trễ tuổi dữ liệu ===
        if abs(data_age_ms) > (self.max_data_age_sec * 1000.0):
            return dist_m, data_age_ms, False, "LIDAR_DATA_TOO_OLD"

        return dist_m, data_age_ms, True, "NONE"

    def stop(self):
        self.running = False


# ==============================================================================
# === [LIDAR->PIXHAWK]: LiDAR cắm vào Pixhawk (vd. TELEM1, RNGFND1_TYPE = 20/27) ===
# Pi KHÔNG đọc UART LiDAR nữa; Pixhawk đọc LiDAR rồi gửi gói DISTANCE_SENSOR (msg 132)
# qua TELEM2 -> AttitudeReader nhận -> đưa vào đây. Giữ nguyên giao diện LidarReader
# (get_synced_distance, lọc median, hiệu chỉnh scale/offset, giới hạn min/max).
# ==============================================================================
class PixhawkLidarReader(LidarReader):
    STALE_S = 1.0          # > 1 s không có gói DISTANCE_SENSOR -> coi như mất dữ liệu

    def __init__(self, att_reader, orientation=25, delay_ms=15.0, max_data_age_ms=100.0, buffer_size=100,
                 min_dist_m=0.1, max_dist_m=10.0, offset_m=0.0, scale=1.0, median_n=5,
                 mock=False, default_alt=1.5):
        super().__init__(port="pixhawk", baudrate=115200, mock=mock, default_alt=default_alt,
                         serial_delay_ms=delay_ms, max_data_age_ms=max_data_age_ms, buffer_size=buffer_size,
                         min_dist_m=min_dist_m, max_dist_m=max_dist_m, offset_m=offset_m, scale=scale,
                         median_n=median_n)
        self.att = att_reader
        self.orientation = None if orientation is None else int(orientation)
        self.active_port = f"Pixhawk ({getattr(att_reader, 'connection', '?')})"
        self.t_last_rx = None
        self.n_wrong_orient = 0
        self.last_orient = None
        self._announced = False
        # === [LIDAR RX STATS]: Đo nhịp gói DISTANCE_SENSOR thực tế đến Pi (chẩn đoán dữ liệu cũ) ===
        self._rx_prev = None
        self._rx_n = 0
        self._rx_gaps = []                    # khoảng cách giữa 2 gói (ms) trong cửa sổ thống kê
        self._t_stat = time.monotonic()
        self.rx_hz = 0.0
        self.rx_gap_max_ms = 0.0
        if not mock:
            att_reader.add_distance_listener(self._on_distance)

    # Gọi từ luồng AttitudeReader cho mỗi gói DISTANCE_SENSOR của Pixhawk
    def _on_distance(self, t_local, dist_m, min_m, max_m, orientation, quality):
        self.last_orient = orientation
        if self.orientation is not None and orientation != self.orientation:
            self.n_wrong_orient += 1          # cảm biến khác (vd. tránh vật cản ngang) -> bỏ qua
            return
        self.t_last_rx = time.monotonic()
        with self.lock:
            if self._rx_prev is not None:
                self._rx_gaps.append((t_local - self._rx_prev) * 1000.0)
            self._rx_prev = t_local
            self._rx_n += 1
        if not self._announced:
            self._announced = True
            print(f"[LiDAR] Đang nhận độ cao LiDAR từ {self.active_port}: {dist_m:.2f} m "
                  f"(Pixhawk min {min_m:.2f} m / max {max_m:.2f} m)")
        if quality == 1:                      # MAVLink: signal_quality 1 = tín hiệu không hợp lệ
            self.n_weak += 1
            self.t_last_weak = t_local
            return
        self.n_valid += 1
        self._add_sample(self.calibrate(dist_m), t_local)

    def _stale(self):
        return self.t_last_rx is None or time.monotonic() - self.t_last_rx > self.STALE_S

    def run(self):
        if self.mock:
            return super().run()
        self.running = True
        cur, since, printed = None, time.monotonic(), None
        while self.running:
            now = time.monotonic()
            if not self.att.connected:
                state = "NO_PIXHAWK"
            elif self._stale():
                state = "PIXHAWK_NO_DATA"
            else:
                state = "CONNECTED"
            if state != cur:
                cur, since = state, now
            self.state = state
            # Chỉ báo lỗi khi trạng thái kéo dài > 3 s (lúc khởi động cần vài giây để Pixhawk bắt đầu gửi)
            if state != "CONNECTED" and printed != state and now - since > 3.0:
                if state == "NO_PIXHAWK":
                    self.last_error = "Chưa kết nối Pixhawk (kiểm tra attitude.connection / dây TELEM2)"
                elif self.n_wrong_orient and self.last_orient is not None:
                    self.last_error = (f"Pixhawk gửi DISTANCE_SENSOR hướng {self.last_orient}, không phải "
                                       f"{self.orientation} -> đặt RNGFND1_ORIENT = 25 (hướng xuống)")
                else:
                    self.last_error = ("Pixhawk không gửi độ cao LiDAR: kiểm tra dây LiDAR -> TELEM1, "
                                       "SERIAL1_PROTOCOL = 9, SERIAL1_BAUD = 115, RNGFND1_TYPE = 20/27; "
                                       "Mission Planner tab Status: rangefinder1 phải có số")
                print(f"[LiDAR] {self.last_error}")
                printed = state
            elif state == "CONNECTED" and printed is not None:
                print("[LiDAR] Có lại dữ liệu LiDAR từ Pixhawk")
                printed = None
            # === [LIDAR RX STATS]: 10 s in 1 lần: tần số gói và các khoảng trống dài ===
            if now - self._t_stat >= 10.0:
                with self.lock:
                    gaps, n = self._rx_gaps, self._rx_n
                    self._rx_gaps, self._rx_n = [], 0
                span = now - self._t_stat
                self._t_stat = now
                self.rx_hz = n / span
                self.rx_gap_max_ms = max(gaps) if gaps else 0.0
                if n:
                    lim = self.max_data_age_sec * 1000.0
                    n_long = sum(1 for g in gaps if g > lim)
                    print(f"[LiDAR RX] DISTANCE_SENSOR {self.rx_hz:.1f} Hz | khoảng trống > {lim:.0f} ms: "
                          f"{n_long} lần/{span:.0f} s | dài nhất {self.rx_gap_max_ms:.0f} ms")
            time.sleep(0.2)

    def get_synced_distance(self, t_target):
        if not self.mock and self._stale():
            if not self.att.connected:
                return math.nan, 0.0, False, "LIDAR_NO_PIXHAWK"
            return math.nan, 0.0, False, "LIDAR_PIXHAWK_NO_DATA"
        return super().get_synced_distance(t_target)
