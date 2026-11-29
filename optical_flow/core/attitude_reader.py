"""
attitude_reader.py - Đọc góc nghiêng (roll, pitch) từ Pixhawk qua MAVLink để bù nghiêng cho LiDAR.

Không cần pymavlink: tự giải mã gói ATTITUDE (msg id 30) MAVLink v1/v2.
Kết nối:
  "/dev/ttyACM0"          Pixhawk cắm USB
  "/dev/ttyAMA0"          Pixhawk nối UART (TELEM) - baudrate thường 57600 hoặc 921600
  "udp:0.0.0.0:14550"     Nhận MAVLink qua UDP (từ mavlink-router / MAVProxy / pixhawk_logger forward)

Bù nghiêng: LiDAR gắn vuông góc thân drone đo đường xiên d.
  Độ cao thật h = d * cos(roll) * cos(pitch)
"""
import math
import socket
import struct
import threading
import time
from collections import deque

MSG_ATTITUDE = 30
MSG_COMMAND_ACK = 77
MSG_DISTANCE_SENSOR = 132
# ATTITUDE, HEARTBEAT, COMMAND_LONG, ACK, DISTANCE_SENSOR
# === [V3 PARAM CHECK]: Đọc tham số & thông báo PreArm của Pixhawk để tự phát hiện cấu hình sai ===
MSG_PARAM_REQUEST_READ = 20
MSG_PARAM_VALUE = 22
MSG_STATUSTEXT = 253
CRC_EXTRA = {MSG_ATTITUDE: 39, 0: 50, 76: 152, MSG_COMMAND_ACK: 143, MSG_DISTANCE_SENSOR: 85,
             MSG_PARAM_REQUEST_READ: 214, MSG_PARAM_VALUE: 220, MSG_STATUSTEXT: 83}
# Tham số Pi tự kiểm tra (đọc định kỳ). Giá trị cần có để khóa vị trí X-Y hoạt động.
CHECK_PARAMS = ("VISO_TYPE", "EK3_SRC1_POSXY", "EK3_SRC1_VELXY", "FLOW_TYPE", "ARMING_CHECK")
MAV_CMD_SET_MESSAGE_INTERVAL = 511


def x25_crc(data, crc=0xFFFF):
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


class MavParser:
    """Tách gói MAVLink v1 (0xFE) / v2 (0xFD); trả về (msgid, sysid, compid, payload) đã kiểm CRC."""

    def __init__(self, wanted=(MSG_ATTITUDE, 0)):
        self.buf = bytearray()
        self.wanted = set(wanted)
        self.n_bad_crc = 0

    def feed(self, data):
        self.buf.extend(data)
        out = []
        while True:
            # tìm byte bắt đầu
            i_fd = self.buf.find(b"\xfd")
            i_fe = self.buf.find(b"\xfe")
            starts = [i for i in (i_fd, i_fe) if i >= 0]
            if not starts:
                self.buf.clear()
                return out
            i = min(starts)
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < 2:
                return out
            plen = self.buf[1]
            if self.buf[0] == 0xFD:
                if len(self.buf) < 3:
                    return out
                if self.buf[2] & 0xFE:
                    # incompat_flags chỉ có thể là 0 hoặc 1 -> đây là byte bắt đầu giả, bỏ ngay
                    del self.buf[0]
                    continue
                if len(self.buf) < 10:
                    return out
                sig = 13 if (self.buf[2] & 0x01) else 0
                total = 10 + plen + 2 + sig
                if len(self.buf) < total:
                    return out
                msgid = self.buf[7] | (self.buf[8] << 8) | (self.buf[9] << 16)
                sysid, compid = self.buf[5], self.buf[6]
                hdr_end = 10
            else:
                total = 6 + plen + 2
                if len(self.buf) < total:
                    return out
                msgid = self.buf[5]
                sysid, compid = self.buf[3], self.buf[4]
                hdr_end = 6
            if msgid in self.wanted and msgid in CRC_EXTRA:
                crc = x25_crc(self.buf[1:hdr_end + plen])
                crc = x25_crc(bytes([CRC_EXTRA[msgid]]), crc)
                got = self.buf[hdr_end + plen] | (self.buf[hdr_end + plen + 1] << 8)
                if crc == got:
                    out.append((msgid, sysid, compid, bytes(self.buf[hdr_end:hdr_end + plen])))
                    del self.buf[:total]
                else:
                    self.n_bad_crc += 1
                    del self.buf[0]   # có thể là byte 0xFD/0xFE nằm trong dữ liệu -> trượt 1 byte
            else:
                # Không kiểm được CRC (msg không cần) -> chỉ trượt 1 byte, tránh nuốt nhầm gói thật
                # nếu byte bắt đầu này là 0xFD/0xFE giả nằm trong dữ liệu
                del self.buf[0]


def build_param_request(target_sys, target_comp, name, seq=0, sysid=254, compid=191):
    payload = struct.pack("<hBB16s", -1, target_sys, target_comp, name.encode()[:16])
    hdr = bytes([0xFD, len(payload), 0, 0, seq & 0xFF, sysid, compid, MSG_PARAM_REQUEST_READ, 0, 0])
    crc = x25_crc(hdr[1:] + payload)
    crc = x25_crc(bytes([CRC_EXTRA[MSG_PARAM_REQUEST_READ]]), crc)
    return hdr + payload + struct.pack("<H", crc)


def build_command_long(target_sys, target_comp, command, params, seq=0, sysid=254, compid=191):
    p = list(params) + [0.0] * (7 - len(params))
    payload = struct.pack("<7fHBBB", *p, command, target_sys, target_comp, 0)
    hdr = bytes([0xFD, len(payload), 0, 0, seq & 0xFF, sysid, compid, 76, 0, 0])
    crc = x25_crc(hdr[1:] + payload)
    crc = x25_crc(bytes([CRC_EXTRA[76]]), crc)
    return hdr + payload + struct.pack("<H", crc)


class AttitudeReader(threading.Thread):
    def __init__(self, connection="/dev/ttyACM0", baudrate=57600, rate_hz=50, buffer_size=200,
                 distance_rate_hz=0):
        super().__init__(daemon=True)
        # === [LIDAR->PIXHAWK]: LiDAR cắm vào Pixhawk -> xin Pixhawk gửi DISTANCE_SENSOR về Pi (Hz, 0 = không xin) ===
        self.distance_rate_hz = float(distance_rate_hz)
        self._dist_listeners = []
        self.n_dist = 0
        self.connection = str(connection)
        self.baudrate = baudrate
        self.rate_hz = rate_hz
        # === [TASK 1]: Lưu thêm rollspeed_rad_s, pitchspeed_rad_s vào hàng đợi thái độ ===
        self.history = deque(maxlen=buffer_size)   # (t_mono, roll_rad, pitch_rad, rollspeed_rad_s, pitchspeed_rad_s)
        # === [XY LOCK]: Lưu thêm góc YAW (hướng mũi theo EKF Pixhawk) để quay quãng đường thân -> khung NED ===
        self.yaw_history = deque(maxlen=buffer_size)  # (t_mono, yaw_rad)
        self.lock = threading.Lock()
        self.running = False
        self.state = "CONNECTING"
        self.last_error = ""
        self.n_msgs = 0
        self.target = None   # (sysid, compid) của Pixhawk
        # === [MAV OUT]: Cho phép module khác GỬI gói MAVLink qua cùng cổng (1 cổng chỉ mở được 1 lần) ===
        self._wr = None
        self._wr_lock = threading.Lock()
        self.n_sent = 0
        self.n_send_err = 0
        # === [PIPELINE]: Xác nhận chiều Pi -> Pixhawk (Pixhawk trả COMMAND_ACK cho lệnh của Pi) ===
        self.tx_confirmed = False
        self.t_last_ack = None
        self.last_ack = None          # (command, result)
        self.att_hz = 0.0             # tần số ATTITUDE thực (theo đồng hồ Pixhawk)
        self._t_att_prev = None
        # === [ATT TIME FIX]: Quy đổi đồng hồ Pixhawk (time_boot_ms) -> đồng hồ Pi.
        # Pi bận thì đọc cổng theo CỤM; gắn mốc "lúc đọc" cho cả cụm làm góc nghiêng bị coi là cũ.
        # offset = min(t_nhận - t_pixhawk) trong 10 s gần nhất (độ trễ truyền nhỏ nhất).
        self._off_win = deque()
        self._last_tb = None
        self.att_age_ms = math.nan    # tuổi góc nghiêng tại khung hình gần nhất (để chẩn đoán)
        # === [PIXHAWK CHECK]: Theo dõi HEARTBEAT để biết Pixhawk còn kết nối hay không ===
        self.t_last_hb = None
        self.hb_info = None      # (loại máy bay, firmware, armed, chế độ)
        # === [V3 PARAM CHECK] ===
        self.params = {}                       # tên -> giá trị đọc được từ Pixhawk
        self.param_tries = {}                  # tên -> số lần đã hỏi
        self.statustexts = deque(maxlen=12)    # (t_mono, severity, text) do Pixhawk gửi (PreArm, EKF...)
        self.n_hb = 0
        self._was_connected = False

    # ---------- transport ----------
    def _open(self):
        if self.connection.startswith("udp:"):
            _, host, port = self.connection.split(":")
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            # [UDP FIX] Không dùng SO_REUSEADDR: cổng đã bị Mission Planner chiếm -> báo lỗi rõ ràng
            sock.bind((host, int(port)))
            sock.settimeout(0.1)
            self._peer = None

            def rd():
                try:
                    data, addr = sock.recvfrom(4096)
                    self._peer = addr
                    return data
                except socket.timeout:
                    return b""

            def wr(b):
                if self._peer:
                    sock.sendto(b, self._peer)
            return rd, wr, sock.close
        import serial
        # === [SINGLE OWNER]: exclusive=True -> chương trình thứ 2 (main.py chạy tay khi dịch vụ đang chạy,
        # check_pixhawk.py...) KHÔNG mở chung được cổng. 2 chương trình cùng đọc 1 UART sẽ chia nhau từng byte
        # -> cả hai đều hỏng gói MAVLink -> báo "CHUA KET NOI" dù dây vẫn tốt. ===
        try:
            ser = serial.Serial(self.connection, self.baudrate, timeout=0.05, exclusive=True)
        except (TypeError, ValueError):
            ser = serial.Serial(self.connection, self.baudrate, timeout=0.05)
        except serial.SerialException as e:
            if "lock" in str(e).lower() or "busy" in str(e).lower():
                raise serial.SerialException(
                    f"{self.connection} đang bị chương trình khác giữ (main.py thứ 2 / dịch vụ uav-optical-flow / "
                    f"check_pixhawk.py). Xem: pgrep -af main.py ; dừng dịch vụ: sudo systemctl stop uav-optical-flow")
            raise

        def rd():
            try:
                n = ser.in_waiting
                return ser.read(n if n > 0 else 1)
            except serial.SerialException:
                return b""
        return rd, ser.write, ser.close

    def send(self, data):
        """Gửi bytes tới Pixhawk (an toàn đa luồng). Trả về False nếu chưa kết nối."""
        wr = self._wr
        if wr is None:
            return False
        try:
            with self._wr_lock:
                wr(data)
            self.n_sent += 1
            return True
        except Exception:
            self.n_send_err += 1
            return False

    def _to_local_time(self, tb_ms, now):
        """Đổi time_boot_ms của Pixhawk sang time.monotonic() của Pi."""
        if tb_ms == 0:
            return now
        tb = tb_ms / 1000.0
        if self._last_tb is not None and tb < self._last_tb - 1.0:
            self._off_win.clear()                      # Pixhawk khởi động lại
        self._last_tb = tb
        self._off_win.append((now, now - tb))
        while self._off_win and now - self._off_win[0][0] > 10.0:
            self._off_win.popleft()
        off = min(o for _, o in self._off_win)
        return tb + off

    def add_distance_listener(self, cb):
        """cb(t_local, dist_m, min_m, max_m, orientation, signal_quality) - gọi mỗi gói DISTANCE_SENSOR của Pixhawk."""
        self._dist_listeners.append(cb)

    def _on_distance_sensor(self, pl, now):
        pl = pl + b"\x00" * max(0, 39 - len(pl))          # MAVLink v2 cắt byte 0 ở cuối
        tb_ms, min_cm, max_cm, cur_cm, _typ, _sid, orient, _cov = struct.unpack_from("<IHHHBBBB", pl)
        quality = pl[38]
        t_s = self._to_local_time(tb_ms, now)
        self.n_dist += 1
        for cb in list(self._dist_listeners):
            try:
                cb(t_s, cur_cm / 100.0, min_cm / 100.0, max_cm / 100.0, orient, quality)
            except Exception as e:
                print(f"[Attitude] Lỗi xử lý DISTANCE_SENSOR: {e}")

    def send_ok_ratio(self):
        total = self.n_sent + self.n_send_err
        return self.n_sent / total if total else 0.0

    def _request_rate(self, wr, seq):
        if not self.target:
            return
        reqs = [(MSG_ATTITUDE, self.rate_hz)]
        if self.distance_rate_hz > 0:
            reqs.append((MSG_DISTANCE_SENSOR, self.distance_rate_hz))
        for i, (msg, hz) in enumerate(reqs):
            interval_us = int(1e6 / max(1.0, float(hz)))
            try:
                self.send(build_command_long(self.target[0], self.target[1], MAV_CMD_SET_MESSAGE_INTERVAL,
                                             [float(msg), float(interval_us)], seq=seq * 2 + i,
                                             sysid=self.target[0], compid=191))
            except Exception:
                pass

    def run(self):
        self.running = True
        while self.running:
            try:
                rd, wr, close = self._open()
                self._wr = wr
            except ImportError:
                self.state = "NO_PYSERIAL"
                self.last_error = "Chưa cài pyserial"
                print("[Attitude] Chưa cài pyserial: pip install pyserial")
                return
            except Exception as e:
                self.state = "PORT_ERROR"
                if str(e) != self.last_error:
                    print(f"[Attitude] Không mở được {self.connection}: {e}")
                self.last_error = str(e)
                time.sleep(2.0)
                continue

            print(f"[Attitude] Đang nghe MAVLink trên {self.connection}")
            self.state = "WAITING"
            parser = MavParser(wanted=(MSG_ATTITUDE, 0, MSG_COMMAND_ACK, MSG_DISTANCE_SENSOR,
                                       MSG_PARAM_VALUE, MSG_STATUSTEXT))
            t_last_param = 0.0
            t_last_msg = time.monotonic()
            t_last_req = 0.0
            seq = 0
            # === [DIAG]: Đếm byte / gói nhận được để biết vì sao chưa kết nối ===
            diag_t0 = time.monotonic()
            diag_bytes = 0
            diag_pkts = 0
            diag_src = set()
            try:
                while self.running:
                    data = rd()
                    now = time.monotonic()
                    if data:
                        diag_bytes += len(data)
                    if not self._was_connected and now - diag_t0 >= 10.0:
                        if diag_bytes == 0:
                            why = ("KHÔNG nhận được byte nào -> kiểm tra: Pixhawk đã có nguồn chưa, dây TX/RX TELEM2 "
                                   "(TX Pi -> RX Pixhawk, chung GND), SERIAL2_PROTOCOL = 2")
                        elif diag_pkts == 0:
                            why = (f"nhận {diag_bytes} byte nhưng không có gói MAVLink hợp lệ -> sai baudrate "
                                   f"({self.baudrate} phải khớp SERIAL2_BAUD) hoặc có chương trình khác đọc chung cổng")
                        else:
                            why = (f"có {diag_pkts} gói MAVLink nhưng không có HEARTBEAT của autopilot (compid 1); "
                                   f"nguồn gói: {sorted(diag_src)[:6]}")
                        print(f"[Pixhawk] Chưa kết nối sau 10 s trên {self.connection}: {why}")
                        diag_t0, diag_bytes, diag_pkts, diag_src = now, 0, 0, set()
                    if data:
                        for msgid, sysid, compid, pl in parser.feed(data):
                            diag_pkts += 1
                            if len(diag_src) < 20:
                                diag_src.add((sysid, compid))
                            if msgid == 0 and compid == 1:
                                hb = struct.unpack_from("<IBBBBB", pl + b"\x00" * max(0, 9 - len(pl)))
                                if hb[2] != 8:   # autopilot thật (8 = không phải autopilot)
                                    if self.target is None:
                                        self.target = (sysid, compid)
                                    self.t_last_hb = now
                                    self.n_hb += 1
                                    self.hb_info = _decode_heartbeat(hb)
                                    if not self._was_connected:
                                        self._was_connected = True
                                        t, ap, armed, mode = self.hb_info
                                        print(f"[Pixhawk] ĐÃ KẾT NỐI qua {self.connection}: {t}, {ap}, "
                                              f"{'ARMED' if armed else 'DISARMED'}, chế độ {mode} (sysid {sysid})")
                            if msgid == MSG_COMMAND_ACK:
                                cmd, res = struct.unpack_from("<HB", pl + b"\x00" * max(0, 3 - len(pl)))
                                if cmd == MAV_CMD_SET_MESSAGE_INTERVAL:
                                    if not self.tx_confirmed:
                                        print(f"[Pixhawk] Pi -> Pixhawk OK: Pixhawk đã trả lời lệnh của Pi "
                                              f"(SET_MESSAGE_INTERVAL: {'ACCEPTED' if res == 0 else 'kết quả ' + str(res)})")
                                    self.tx_confirmed = True
                                    self.t_last_ack = now
                                    self.last_ack = (cmd, res)
                            # === [LIDAR->PIXHAWK]: Độ cao LiDAR do Pixhawk gửi (compid 1 = autopilot;
                            # bỏ qua gói DISTANCE_SENSOR do chính Pi gửi, compid 191) ===
                            if (msgid == MSG_DISTANCE_SENSOR and compid == 1
                                    and (self.target is None or sysid == self.target[0])):
                                self._on_distance_sensor(pl, now)
                            # === [V3 PARAM CHECK]: tham số & thông báo của Pixhawk (compid 1) ===
                            if msgid == MSG_PARAM_VALUE and compid == 1:
                                pv = pl + b"\x00" * max(0, 25 - len(pl))
                                val = struct.unpack_from("<f", pv)[0]
                                name = pv[8:24].split(b"\x00")[0].decode("ascii", "replace")
                                if name in CHECK_PARAMS:
                                    self.params[name] = val
                            if msgid == MSG_STATUSTEXT and compid == 1:
                                txt = (pl[1:51] if len(pl) > 1 else b"").split(b"\x00")[0].decode("utf-8", "replace")
                                if txt:
                                    self.statustexts.append((now, pl[0] if pl else 6, txt))
                                    if txt.startswith(("PreArm", "Arm:", "EKF", "AHRS", "VisOdom", "Crash")):
                                        print(f"[Pixhawk] {txt}")
                            if msgid == MSG_ATTITUDE:
                                # [MAV OUT FIX] Mất HEARTBEAT vẫn biết sysid Pixhawk từ gói ATTITUDE (compid 1)
                                if self.target is None and compid == 1:
                                    self.target = (sysid, compid)
                                pl = pl + b"\x00" * (28 - len(pl))   # v2 cắt bớt byte 0 ở cuối
                                # === [TASK 1]: Giải mã đầy đủ góc nghiêng (roll, pitch) & vận tốc góc (rollspeed, pitchspeed) ===
                                tb_ms, roll, pitch, _yaw, rollspeed, pitchspeed, _yawspeed = struct.unpack_from(
                                    "<Iffffff", pl
                                )
                                t_s = self._to_local_time(tb_ms, now)
                                with self.lock:
                                    self.history.append((t_s, roll, pitch, rollspeed, pitchspeed))
                                    self.yaw_history.append((t_s, _yaw))
                                    n1 = sum(1 for h in self.history if h[0] > t_s - 1.0)
                                self.att_hz = float(n1)
                                self.n_msgs += 1
                                t_last_msg = now
                                self.state = "OK"
                    # Xin Pixhawk gửi ATTITUDE ở rate_hz (lặp lại mỗi 5 s cho chắc)
                    if self.target and now - t_last_req > 5.0:
                        self._request_rate(wr, seq)
                        seq += 1
                        t_last_req = now
                    # === [V3 PARAM CHECK]: hỏi các tham số cần kiểm tra (mỗi 3 s, tối đa 5 lần / tham số;
                    # sau khi đã có đủ thì hỏi lại mỗi 30 s để phát hiện bạn vừa sửa trên Mission Planner) ===
                    if self.target and self._was_connected:
                        missing = [n for n in CHECK_PARAMS if n not in self.params and self.param_tries.get(n, 0) < 5]
                        period = 3.0 if missing else 30.0
                        if now - t_last_param > period:
                            t_last_param = now
                            for k, n in enumerate(missing or CHECK_PARAMS):
                                self.param_tries[n] = self.param_tries.get(n, 0) + 1
                                self.send(build_param_request(self.target[0], self.target[1], n, seq=k,
                                                              sysid=self.target[0], compid=191))
                    if self._was_connected and self.t_last_hb is not None and now - self.t_last_hb > 3.0:
                        self._was_connected = False
                        print(f"[Pixhawk] MẤT KẾT NỐI: 3 s không nhận HEARTBEAT trên {self.connection}")
                    if now - t_last_msg > 3.0 and self.state == "OK":
                        self.state = "WAITING"
                        print("[Attitude] 3 s không nhận ATTITUDE từ Pixhawk")
            except Exception as e:
                self.last_error = str(e)
                print(f"[Attitude] Lỗi kết nối ({e}), thử lại...")
            finally:
                self._wr = None
                try:
                    close()
                except Exception:
                    pass
            time.sleep(1.0)

    @property
    def connected(self):
        return self.t_last_hb is not None and (time.monotonic() - self.t_last_hb) < 3.0

    def status_text(self):
        """Chuỗi trạng thái ngắn cho HUD / log."""
        if self.state in ("PORT_ERROR", "NO_PYSERIAL"):
            return f"Pixhawk: LOI CONG {self.connection}"
        if not self.connected:
            return f"Pixhawk: CHUA KET NOI ({self.connection})"
        t, ap, armed, mode = self.hb_info
        return f"Pixhawk: OK {ap} {'ARMED' if armed else 'DISARMED'} {mode}"

    # === [TASK 1]: Nội suy cả góc nghiêng (roll, pitch) lẫn vận tốc góc gyro (rollspeed, pitchspeed) tại t_target ===
    def get_attitude_and_rates(self, t_target, max_age_s=0.1):
        """Trả về (roll_rad, pitch_rad, rollspeed_rad_s, pitchspeed_rad_s, valid). Nội suy tuyến tính giữa 2 mẫu kẹp."""
        with self.lock:
            hist = list(self.history)
        if not hist:
            return 0.0, 0.0, 0.0, 0.0, False
        before = [h for h in hist if h[0] <= t_target]
        after = [h for h in hist if h[0] > t_target]
        if before and after:
            t0, r0, p0, rs0, ps0 = before[-1]
            t1, r1, p1, rs1, ps1 = after[0]
            a = (t_target - t0) / (t1 - t0) if t1 > t0 else 0.0
            roll = r0 + a * (r1 - r0)
            pitch = p0 + a * (p1 - p0)
            rollspeed = rs0 + a * (rs1 - rs0)
            pitchspeed = ps0 + a * (ps1 - ps0)
            age = min(t_target - t0, t1 - t_target)
        else:
            t0, roll, pitch, rollspeed, pitchspeed = (before[-1] if before else after[0])
            age = abs(t_target - t0)
        self.att_age_ms = age * 1000.0
        return roll, pitch, rollspeed, pitchspeed, age <= max_age_s

    # === [XY LOCK]: Yaw nội suy tại t_target (xử lý quấn góc ±pi). Trả về (yaw_rad, valid) ===
    def get_yaw(self, t_target, max_age_s=0.1):
        with self.lock:
            hist = list(self.yaw_history)
        if not hist:
            return 0.0, False
        before = [h for h in hist if h[0] <= t_target]
        after = [h for h in hist if h[0] > t_target]
        if before and after:
            t0, y0 = before[-1]
            t1, y1 = after[0]
            a = (t_target - t0) / (t1 - t0) if t1 > t0 else 0.0
            dy = math.atan2(math.sin(y1 - y0), math.cos(y1 - y0))
            yaw = y0 + a * dy
            age = min(t_target - t0, t1 - t_target)
        else:
            t0, yaw = (before[-1] if before else after[0])
            age = abs(t_target - t0)
        yaw = math.atan2(math.sin(yaw), math.cos(yaw))
        return yaw, age <= max_age_s

    # === [XY LOCK]: Trạng thái ARM / chế độ bay từ HEARTBEAT của Pixhawk ===
    @property
    def armed(self):
        return bool(self.connected and self.hb_info is not None and self.hb_info[2])

    # === [V3 PARAM CHECK]: Danh sách lỗi cấu hình Pixhawk khiến khóa vị trí X-Y không hoạt động ===
    def config_problems(self):
        if not self.connected:
            return []
        p, probs = self.params, []
        got_any = any(n in p for n in CHECK_PARAMS)
        if "VISO_TYPE" in p:
            if int(p["VISO_TYPE"]) != 1:
                probs.append(f"VISO_TYPE = {p['VISO_TYPE']:g} (cần 1) -> Pixhawk BỎ QUA vị trí Pi gửi. Đặt 1 rồi REBOOT Pixhawk")
        elif got_any and self.param_tries.get("VISO_TYPE", 0) >= 5:
            probs.append("Pixhawk không có tham số VISO_TYPE -> firmware thiếu Visual Odometry, "
                         "cần nạp firmware có VISO (custom.ardupilot.org)")
        if "EK3_SRC1_POSXY" in p and int(p["EK3_SRC1_POSXY"]) != 6:
            probs.append(f"EK3_SRC1_POSXY = {p['EK3_SRC1_POSXY']:g} (cần 6) -> EKF không lấy vị trí từ Pi")
        if "EK3_SRC1_VELXY" in p and int(p["EK3_SRC1_VELXY"]) not in (5, 6):
            probs.append(f"EK3_SRC1_VELXY = {p['EK3_SRC1_VELXY']:g} (cần 5 hoặc 6)")
        if "FLOW_TYPE" in p and int(p["FLOW_TYPE"]) != 5 and int(p.get("EK3_SRC1_VELXY", 5)) == 5:
            probs.append(f"FLOW_TYPE = {p['FLOW_TYPE']:g} (cần 5 = MAVLink) -> Pixhawk bỏ qua optical flow")
        if "ARMING_CHECK" in p and int(p["ARMING_CHECK"]) == 0:
            probs.append("ARMING_CHECK = 0: đã tắt kiểm tra trước khi bay -> lỗi cấu hình không bị chặn. Nên đặt 1")
        return probs

    def recent_statustext(self, max_age_s=60.0, prefixes=("PreArm", "Arm:", "EKF", "AHRS", "VisOdom")):
        now = time.monotonic()
        return [t for (tt, _sv, t) in list(self.statustexts) if now - tt <= max_age_s and t.startswith(prefixes)]

    @property
    def flight_mode(self):
        return self.hb_info[3] if (self.connected and self.hb_info is not None) else "?"

    def get_attitude(self, t_target, max_age_s=0.1):
        """Trả về (roll_rad, pitch_rad, valid). Giữ tương thích ngược với các module khác."""
        roll, pitch, _, _, valid = self.get_attitude_and_rates(t_target, max_age_s=max_age_s)
        return roll, pitch, valid


_MAV_TYPE = {1: "Fixed wing", 2: "Quad", 3: "Coaxial", 4: "Heli", 10: "Rover", 13: "Hexa", 14: "Octo",
             15: "Tri", 29: "Dodeca"}
_COPTER_MODES = {0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL",
                 7: "CIRCLE", 9: "LAND", 16: "POSHOLD", 17: "BRAKE", 20: "GUIDED_NOGPS", 21: "SMART_RTL",
                 22: "FLOWHOLD"}


def _decode_heartbeat(hb):
    custom, vtype, ap, base, _state, _ver = hb
    ap_name = {3: "ArduPilot", 12: "PX4"}.get(ap, f"AP{ap}")
    mode = _COPTER_MODES.get(custom, str(custom)) if ap == 3 else str(custom)
    return _MAV_TYPE.get(vtype, f"type{vtype}"), ap_name, bool(base & 0x80), mode


def tilt_compensate(d_m, roll_rad, pitch_rad):
    """Độ cao thẳng đứng từ khoảng cách xiên của LiDAR gắn hướng xuống theo trục thân."""
    return d_m * math.cos(roll_rad) * math.cos(pitch_rad)