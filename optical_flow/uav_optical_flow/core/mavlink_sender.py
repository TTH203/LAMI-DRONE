"""
mavlink_sender.py - Gửi kết quả optical flow / LiDAR từ Pi vào Pixhawk qua MAVLink,
để Pixhawk chuyển tiếp lên Mission Planner (USB hoặc radio telemetry).

Gói gửi đi (Pi xưng là "máy tính đồng hành": sysid = sysid Pixhawk, compid = 191):
  HEARTBEAT          1 Hz   - để Pixhawk/Mission Planner nhận biết Pi
  NAMED_VALUE_FLOAT  rate_hz - OF_X, OF_Y, OF_Z (cm), OF_VX, OF_VY (m/s), OF_QUAL, OF_FPS, OF_OK
                              -> Mission Planner: tab Quick (double-click chọn giá trị) / MAVLink Inspector
                              -> CHỈ ĐỂ HIỂN THỊ, không ảnh hưởng điều khiển bay
  DISTANCE_SENSOR    distance_rate_hz - khoảng cách LiDAR (cm). Pixhawk chỉ DÙNG khi RNGFND1_TYPE = 10 (MAVLink)
                              -> Mission Planner: rangefinder1 / sonarrange
  STATUSTEXT         khi có sự kiện (mất/có lại tracking, lỗi LiDAR) -> tab Messages + HUD

Tọa độ dùng cùng quy ước với cửa sổ 3D: X phải, Y tiến, Z cao (cm).
"""
import math
import struct
import time

from core.attitude_reader import x25_crc

MSG_HEARTBEAT = 0
MSG_OPTICAL_FLOW = 100
MSG_DISTANCE_SENSOR = 132
MSG_NAMED_VALUE_FLOAT = 251
MSG_STATUSTEXT = 253
# === [XY LOCK]: Gói gửi vị trí XY cho EKF3 Pixhawk (ExternalNav, VISO_TYPE = 1) ===
MSG_SET_GPS_GLOBAL_ORIGIN = 48
MSG_VISION_POSITION_ESTIMATE = 102
MSG_VISION_SPEED_ESTIMATE = 103
# CRC_EXTRA tính từ định nghĩa message (đã đối chiếu: HEARTBEAT=50, ATTITUDE=39, COMMAND_LONG=152;
# [XY LOCK] tự tính lại theo thuật toán MAVLink: SET_GPS_GLOBAL_ORIGIN=41, VISION_POSITION_ESTIMATE=158,
# VISION_SPEED_ESTIMATE=208)
CRC_EXTRA_OUT = {MSG_HEARTBEAT: 50, MSG_DISTANCE_SENSOR: 85, MSG_NAMED_VALUE_FLOAT: 170, MSG_STATUSTEXT: 83,
                 MSG_OPTICAL_FLOW: 175, MSG_SET_GPS_GLOBAL_ORIGIN: 41, MSG_VISION_POSITION_ESTIMATE: 158,
                 MSG_VISION_SPEED_ESTIMATE: 208}

MAV_TYPE_ONBOARD_CONTROLLER = 18
MAV_AUTOPILOT_INVALID = 8
MAV_STATE_ACTIVE = 4
MAV_DISTANCE_SENSOR_LASER = 0
MAV_SENSOR_ROTATION_PITCH_270 = 25          # hướng xuống
SEV_WARNING, SEV_NOTICE, SEV_INFO = 4, 5, 6


class MavlinkSender:
    def __init__(self, link, cfg, lidar_min_m=0.1, lidar_max_m=10.0):
        """link: đối tượng có .send(bytes), .target, .connected (AttitudeReader)."""
        self.link = link
        self.enabled = bool(cfg.get("enabled", True))
        self.compid = int(cfg.get("compid", 191))           # MAV_COMP_ID_ONBOARD_COMPUTER
        self.named_values = bool(cfg.get("named_values", True))
        self.rate_hz = float(cfg.get("rate_hz", 5))
        self.distance_sensor = bool(cfg.get("distance_sensor", True))
        self.dist_rate_hz = float(cfg.get("distance_rate_hz", 20))
        self.statustext = bool(cfg.get("statustext", True))
        # === [OPT FLOW]: Gửi OPTICAL_FLOW để Pixhawk (FLOW_TYPE = 5) nhận Pi là cảm biến optical flow ===
        # -> Mission Planner tab Status: opt_m_x, opt_m_y, opt_qua (và opt_x, opt_y)
        self.optical_flow = bool(cfg.get("optical_flow", True))
        self.flow_scale = float(cfg.get("flow_scale", 1.0))      # nhân thêm nếu cần hiệu chỉnh
        self.flow_swap_xy = bool(cfg.get("flow_swap_xy", False))  # camera gắn xoay 90 độ
        self.flow_flip_x = bool(cfg.get("flow_flip_x", False))
        self.flow_flip_y = bool(cfg.get("flow_flip_y", False))
        self._t_of_prev = None
        self._carry_x = 0.0
        self._carry_y = 0.0
        self.last_flow_rate = (0.0, 0.0)
        self.min_cm = max(1, int(round(lidar_min_m * 100)))
        self.max_cm = int(round(lidar_max_m * 100))
        self.seq = 0
        self.t0 = time.monotonic()
        self.t_hb = self.t_nv = self.t_ds = 0.0
        self.t_last_text = {}
        self.last_ok = None
        self._pending = None
        self._t_pending = 0.0
        self.n_packets = 0

    # ------------------------------------------------------------ đóng gói
    def _sysid(self):
        return self.link.target[0] if self.link.target else 1

    def _packet(self, msgid, payload):
        payload = payload.rstrip(b"\x00") or b"\x00"         # MAVLink2: cắt byte 0 ở cuối
        hdr = bytes([0xFD, len(payload), 0, 0, self.seq & 0xFF, self._sysid(), self.compid,
                     msgid & 0xFF, (msgid >> 8) & 0xFF, (msgid >> 16) & 0xFF])
        crc = x25_crc(bytes([CRC_EXTRA_OUT[msgid]]), x25_crc(hdr[1:] + payload))
        self.seq += 1
        return hdr + payload + struct.pack("<H", crc)

    def _ms(self):
        return int((time.monotonic() - self.t0) * 1000) & 0xFFFFFFFF

    def _send(self, msgid, payload):
        if self.link.send(self._packet(msgid, payload)):
            self.n_packets += 1

    def heartbeat(self):
        self._send(MSG_HEARTBEAT, struct.pack("<IBBBBB", 0, MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID,
                                              0, MAV_STATE_ACTIVE, 3))

    def named_float(self, name, value):
        if value is None or not math.isfinite(value):
            return
        self._send(MSG_NAMED_VALUE_FLOAT, struct.pack("<If10s", self._ms(), float(value), name.encode()[:10]))

    def distance(self, dist_m, quality_pct=100):
        cm = int(round(dist_m * 100))
        cm = max(0, min(65535, cm))
        payload = struct.pack("<IHHHBBBB", self._ms(), self.min_cm, self.max_cm, cm,
                              MAV_DISTANCE_SENSOR_LASER, 0, MAV_SENSOR_ROTATION_PITCH_270, 255)
        # trường mở rộng: horizontal_fov, vertical_fov, quaternion[4], signal_quality (0 = không rõ, 1..100)
        payload += struct.pack("<ff4fB", 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, max(1, min(100, int(quality_pct))))
        self._send(MSG_DISTANCE_SENSOR, payload)

    def flow(self, du_px, dv_px, dt, fx, fy, quality01, ground_m=math.nan, vx=0.0, vy=0.0):
        """Gửi OPTICAL_FLOW cho 1 khung hình.

        du_px, dv_px: dịch chuyển của khung cảnh trên ảnh (pixel/khung, CHƯA bù xoay - Pixhawk tự bù bằng gyro).
        Tốc độ góc dòng quang (rad/s) = du / (fx * dt). Quy ước (camera nhìn xuống, mép trên ảnh = mũi drone):
          roll phải (+X)  -> khung cảnh trôi sang phải ảnh (+du) -> flow_rate_x > 0
          ngóc mũi (+Y)   -> khung cảnh trôi xuống dưới ảnh (+dv) -> flow_rate_y > 0
        Driver MAVLink của ArduPilot tính: flowRate = flow_x * dt (dt = khoảng cách giữa 2 gói đến Pixhawk)
          -> flow_x = rate / dt_gửi. Phần lẻ khi làm tròn int16 được cộng dồn sang gói sau (không lệch trung bình).
        Trường mở rộng flow_rate_x/y (rad/s, đúng chuẩn MAVLink) cũng được điền.
        """
        if not self.optical_flow or dt <= 0 or fx <= 0 or fy <= 0:
            return
        rx = du_px / (fx * dt)
        ry = dv_px / (fy * dt)
        if self.flow_swap_xy:
            rx, ry = ry, rx
        if self.flow_flip_x:
            rx = -rx
        if self.flow_flip_y:
            ry = -ry
        rx *= self.flow_scale
        ry *= self.flow_scale
        self.last_flow_rate = (rx, ry)

        now = time.monotonic()
        dt_send = (now - self._t_of_prev) if self._t_of_prev is not None else dt
        self._t_of_prev = now
        dt_send = min(max(dt_send, 0.005), 0.5)
        vxs = rx / dt_send + self._carry_x
        vys = ry / dt_send + self._carry_y
        fxi = int(round(max(-32767, min(32767, vxs))))
        fyi = int(round(max(-32767, min(32767, vys))))
        self._carry_x = max(-1.0, min(1.0, vxs - fxi))
        self._carry_y = max(-1.0, min(1.0, vys - fyi))

        q = int(round(max(0.0, min(1.0, quality01)) * 255))
        gd = float(ground_m) if (ground_m is not None and math.isfinite(ground_m)) else -1.0
        payload = struct.pack("<QfffhhBB", int(now * 1e6), float(vx), float(vy), gd, fxi, fyi, 0, q)
        payload += struct.pack("<ff", rx, ry)                       # trường mở rộng flow_rate_x/y (rad/s)
        self._send(MSG_OPTICAL_FLOW, payload)

    # ------------------------------------------------------------ [XY LOCK]
    def vision_position(self, t_usec, x_n, y_e, z_d, roll, pitch, yaw, reset_counter=0):
        """VISION_POSITION_ESTIMATE (msg 102): vị trí khung NED cục bộ (m) + góc thái độ (rad).
        covariance[0] = NaN -> ArduPilot dùng tham số VISO_POS_M_NSE làm độ nhiễu vị trí."""
        if not self.enabled or self.link.target is None:
            return
        payload = struct.pack("<Qffffff", int(t_usec) & 0xFFFFFFFFFFFFFFFF, float(x_n), float(y_e), float(z_d),
                              float(roll), float(pitch), float(yaw))
        cov = [math.nan] + [0.0] * 20
        payload += struct.pack("<21fB", *cov, int(reset_counter) & 0xFF)
        self._send(MSG_VISION_POSITION_ESTIMATE, payload)

    def vision_speed(self, t_usec, vn, ve, vd, reset_counter=0):
        """VISION_SPEED_ESTIMATE (msg 103): vận tốc khung NED (m/s). Chỉ cần khi EK3_SRC1_VELXY = 6."""
        if not self.enabled or self.link.target is None:
            return
        payload = struct.pack("<Qfff", int(t_usec) & 0xFFFFFFFFFFFFFFFF, float(vn), float(ve), float(vd))
        cov = [math.nan] + [0.0] * 8
        payload += struct.pack("<9fB", *cov, int(reset_counter) & 0xFF)
        self._send(MSG_VISION_SPEED_ESTIMATE, payload)

    def set_gps_global_origin(self, lat_deg, lon_deg, alt_m):
        """SET_GPS_GLOBAL_ORIGIN (msg 48): đặt gốc EKF khi không có GPS (bắt buộc cho ExternalNav)."""
        if not self.enabled or self.link.target is None:
            return
        payload = struct.pack("<iiiB", int(round(lat_deg * 1e7)), int(round(lon_deg * 1e7)),
                              int(round(alt_m * 1000.0)), self._sysid())
        payload += struct.pack("<Q", int(time.time() * 1e6))
        self._send(MSG_SET_GPS_GLOBAL_ORIGIN, payload)

    def text(self, msg, severity=SEV_INFO, key=None, min_interval_s=2.0):
        if not self.statustext:
            return
        key = key or msg
        now = time.monotonic()
        if now - self.t_last_text.get(key, -1e9) < min_interval_s:
            return
        self.t_last_text[key] = now
        self._send(MSG_STATUSTEXT, struct.pack("<B50s", severity, msg.encode()[:50]))

    # ------------------------------------------------------------ gọi mỗi khung
    def update(self, *, x_cm, y_cm, z_m, z_raw_m, vx, vy, quality, fps, valid, invalid_reason, lidar_valid,
               extra_named=None):
        if not self.enabled or self.link.target is None:
            return                                  # chưa thấy Pixhawk -> chưa biết sysid, chưa gửi
        now = time.monotonic()

        if now - self.t_hb >= 1.0:
            self.t_hb = now
            self.heartbeat()

        # LiDAR -> DISTANCE_SENSOR: gửi khoảng cách XIÊN (chưa bù nghiêng), Pixhawk tự bù bằng góc của nó
        if self.distance_sensor and lidar_valid and math.isfinite(z_raw_m) \
                and now - self.t_ds >= 1.0 / self.dist_rate_hz:
            self.t_ds = now
            self.distance(z_raw_m, quality_pct=100)

        if self.named_values and now - self.t_nv >= 1.0 / self.rate_hz:
            self.t_nv = now
            self.named_float("OF_X", x_cm)
            self.named_float("OF_Y", y_cm)
            if math.isfinite(z_m):
                self.named_float("OF_Z", z_m * 100.0)
            self.named_float("OF_VX", vx)
            self.named_float("OF_VY", vy)
            self.named_float("OF_QUAL", quality)
            self.named_float("OF_FPS", fps)
            self.named_float("OF_OK", 1.0 if valid else 0.0)
            if self.optical_flow:                       # tốc độ dòng quang Pi đã gửi (rad/s) - để so với opt_*
                self.named_float("OF_RX", self.last_flow_rate[0])
                self.named_float("OF_RY", self.last_flow_rate[1])
            # === [XY LOCK]: PL_N, PL_E (cm, vị trí gửi EKF so với điểm ARM), PL_ST (trạng thái khóa) ===
            for k, v in (extra_named or {}).items():
                self.named_float(k, v)

        # Thông báo khi trạng thái thay đổi (chống nhấp nháy: trạng thái mới phải giữ >= 0.5 s)
        if self.last_ok is None:
            self.text("OF: Pi optical flow dang chay", SEV_INFO, key="start", min_interval_s=1e9)
            self.last_ok, self._pending, self._t_pending = valid, valid, now
            return
        if valid != self._pending:
            self._pending, self._t_pending = valid, now
        if self._pending != self.last_ok and now - self._t_pending >= 0.5:
            self.last_ok = self._pending
            if self.last_ok:
                self.text("OF: tracking OK", SEV_INFO, key="ok", min_interval_s=3.0)
            else:
                self.text(f"OF: mat tracking ({invalid_reason})"[:50], SEV_WARNING, key="lost", min_interval_s=3.0)
