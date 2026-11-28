"""
position_lock.py - [XY LOCK] Khóa VỊ TRÍ X-Y (không chỉ vận tốc) cho drone bay bằng optical flow, đặc biệt lúc cất cánh.

Vì sao cần:
  Bản cũ chỉ gửi OPTICAL_FLOW (tốc độ góc dòng quang) -> EKF3 chỉ có nguồn VẬN TỐC (EK3_SRC1_VELXY = 5),
  không có nguồn VỊ TRÍ (EK3_SRC1_POSXY = 0). Vị trí do EKF tự tích phân vận tốc nên trôi dần.
  Tệ nhất là lúc cất cánh: LiDAR < RNGFND1_MIN (0.2 m) -> độ cao không hợp lệ -> Pi bỏ hết số đo
  (LIDAR_OUT_OF_BOUNDS) và EKF cũng không dùng được flow -> drone trôi tự do cho tới khi lên khỏi 0.2 m.

Cách khóa:
  1. Pi tự tích phân quãng đường X-Y từ optical flow (đã bù xoay gyro), quay sang khung NED bằng yaw của Pixhawk.
  2. Gốc (0, 0) = điểm drone đứng lúc ARM. Khi DISARM vị trí giữ cố định 0 (drone đứng yên trên đất).
  3. Pha cất cánh / sát đất (LiDAR < min_dist): không bỏ số đo nữa mà dùng độ cao kẹp ground_alt_m..min_dist
     để vẫn đo được trôi ngang; nếu ảnh không đo được thì coi vận tốc = 0 (đang sát đất).
  4. Gửi VISION_POSITION_ESTIMATE cho Pixhawk (EK3_SRC1_POSXY = 6, VISO_TYPE = 1) -> LOITER/POSHOLD
     giữ đúng điểm cất cánh thay vì chỉ triệt tiêu vận tốc.
  5. Trên cao mà mất tracking quá max_lost_s -> NGỪNG gửi vị trí (không nói dối EKF), EKF quay về
     dùng vận tốc optical flow như bản cũ.
"""
import math

# Mã trạng thái (gửi lên Mission Planner qua NAMED_VALUE_FLOAT "PL_ST")
ST_OFF, ST_NO_FC, ST_DISARMED, ST_GROUND, ST_AIR, ST_AIR_HOLD, ST_LOST = 0, 1, 2, 3, 4, 5, 6
ST_NAMES = {ST_OFF: "OFF", ST_NO_FC: "NO_PIXHAWK", ST_DISARMED: "DISARMED_HOLD", ST_GROUND: "GROUND_LOCK",
            ST_AIR: "AIR_TRACK", ST_AIR_HOLD: "AIR_HOLD", ST_LOST: "LOST"}


class XYPositionLock:
    def __init__(self, cfg, lidar_min_m=0.2, sign_right=-1.0, sign_fwd=1.0):
        cfg = cfg or {}
        self.enabled = bool(cfg.get("enabled", True))
        self.send_position = bool(cfg.get("send_vision_position", True))
        self.send_speed = bool(cfg.get("send_vision_speed", False))
        self.rate_hz = float(cfg.get("rate_hz", 30.0))
        self.ground_alt_m = float(cfg.get("ground_alt_m", 0.10))
        self.takeoff_alt_m = float(cfg.get("takeoff_alt_m", 0.30))
        self.zero_vel_on_ground = bool(cfg.get("zero_velocity_on_ground", True))
        self.reset_on_arm = bool(cfg.get("reset_on_arm", True))
        self.max_lost_s = float(cfg.get("max_lost_s", 0.5))
        self.max_speed = float(cfg.get("max_speed_m_s", 3.0))
        self.swap_xy = bool(cfg.get("swap_xy", False))
        self.set_origin = bool(cfg.get("set_ekf_origin", True))
        self.origin = (float(cfg.get("origin_lat", 21.0285)), float(cfg.get("origin_lon", 105.8542)),
                       float(cfg.get("origin_alt_m", 10.0)))
        self.lidar_min_m = float(lidar_min_m)
        # Dấu quy đổi dịch chuyển khung cảnh -> chuyển động drone (lấy theo display.trajectory_invert_x/y
        # đã được kiểm chứng trên cửa sổ quỹ đạo: phải = sx * disp_x, tiến = sy * disp_y)
        self.sign_right = float(cfg.get("sign_right", sign_right))
        self.sign_fwd = float(cfg.get("sign_fwd", sign_fwd))

        self.n = 0.0          # vị trí Bắc (m) so với điểm ARM
        self.e = 0.0          # vị trí Đông (m)
        self.vn = 0.0
        self.ve = 0.0
        self.z_d = 0.0        # NED: âm = trên mặt đất
        self.state = ST_OFF if not self.enabled else ST_NO_FC
        self.reset_counter = 0
        self._armed_prev = None
        self._t_last_good = None
        self._t_last_send = 0.0
        self._t_last_origin = -1e9
        self.n_origin_sent = 0
        self.sending = False
        self.paused = False   # [WEB CONTROL] nút tắt optical flow -> ngừng gửi vị trí cho Pixhawk

    def set_paused(self, paused):
        """Tắt/bật gửi vị trí từ trang web. Bật lại -> tăng reset_counter để EKF nhận mốc mới, không giật."""
        paused = bool(paused)
        if self.paused and not paused:
            self.reset_counter = (self.reset_counter + 1) & 0xFF
        self.paused = paused

    @property
    def state_name(self):
        return ST_NAMES.get(self.state, "?")

    def _reset(self):
        self.n = self.e = self.vn = self.ve = 0.0
        self.reset_counter = (self.reset_counter + 1) & 0xFF

    def effective_alt(self, z_m, z_raw_m, lidar_valid):
        """Độ cao dùng để đổi pixel -> mét. Trả về (z_eff, near_ground)."""
        if lidar_valid and math.isfinite(z_m):
            return z_m, z_m < self.takeoff_alt_m
        # LiDAR báo dưới ngưỡng min (sát đất, vd 0.10 m) -> vẫn dùng, kẹp trong [ground_alt_m, lidar_min]
        if z_raw_m is not None and math.isfinite(z_raw_m) and z_raw_m < self.lidar_min_m:
            return min(max(z_raw_m, self.ground_alt_m), self.lidar_min_m), True
        return math.nan, False

    def update(self, now, *, connected, armed, yaw, yaw_valid, flow_ok, du_px, dv_px, dt,
               z_m, z_raw_m, lidar_valid, fx, fy):
        """Gọi mỗi khung hình. flow_ok = ảnh OK + flow OK + không nghiêng quá giới hạn.
        du_px, dv_px: dịch chuyển khung cảnh ĐÃ bù xoay gyro (du_pi, dv_pi)."""
        if not self.enabled:
            self.state, self.sending = ST_OFF, False
            return
        if not connected:
            self.state, self.sending = ST_NO_FC, False
            self._armed_prev = None
            return

        # --- Chuyển trạng thái ARM / DISARM ---
        if self._armed_prev is not None and armed != self._armed_prev:
            if armed and self.reset_on_arm:
                self._reset()                    # gốc (0,0) = điểm đứng lúc ARM
            elif not armed:
                self._reset()                    # hạ cánh xong -> về 0, báo EKF reset
        self._armed_prev = armed

        z_eff, near_ground = self.effective_alt(z_m, z_raw_m, lidar_valid)
        if math.isfinite(z_eff):
            self.z_d = -z_eff

        if not armed:
            # Drone đứng trên đất: vị trí cố định tại gốc
            self.n = self.e = self.vn = self.ve = 0.0
            self.state = ST_DISARMED
            self._t_last_good = now
            self.sending = True
            return

        good = bool(flow_ok and yaw_valid and math.isfinite(z_eff) and dt > 0 and fx > 0 and fy > 0)
        if good:
            # Vận tốc khung cảnh trên ảnh (m/s) -> chuyển động drone theo trục thân (tiến, phải)
            vx_img = du_px * z_eff / (fx * dt)
            vy_img = dv_px * z_eff / (fy * dt)
            right = self.sign_right * vx_img
            fwd = self.sign_fwd * vy_img
            if self.swap_xy:
                right, fwd = fwd, right
            sp = math.hypot(right, fwd)
            if sp > self.max_speed:              # gai nhiễu -> bỏ khung này
                good = False
            else:
                c, s = math.cos(yaw), math.sin(yaw)
                self.vn = fwd * c - right * s
                self.ve = fwd * s + right * c
                self.n += self.vn * dt
                self.e += self.ve * dt
                self._t_last_good = now
                self.state = ST_GROUND if near_ground else ST_AIR
                self.sending = True
                return

        # --- Không đo được khung này ---
        self.vn = self.ve = 0.0
        if near_ground and self.zero_vel_on_ground:
            # Sát đất (đang cất / hạ cánh): coi như không trôi, giữ nguyên vị trí -> vẫn khóa
            self._t_last_good = now
            self.state = ST_GROUND
            self.sending = True
        elif self._t_last_good is not None and now - self._t_last_good <= self.max_lost_s:
            self.state = ST_AIR_HOLD             # mất ngắn: giữ vị trí cuối
            self.sending = True
        else:
            self.state = ST_LOST                 # mất lâu trên cao: ngừng gửi, để EKF tự xử lý
            self.sending = False

    def send(self, mav, now, t_capture_mono, roll, pitch, yaw, armed):
        """Gửi gói cho Pixhawk theo rate_hz (+ gốc EKF khi còn DISARM)."""
        if not self.enabled:
            return
        if self.set_origin and not armed and now - self._t_last_origin >= 3.0 and mav.link.target is not None:
            self._t_last_origin = now
            mav.set_gps_global_origin(*self.origin)
            self.n_origin_sent += 1
        if self.paused or not self.sending or now - self._t_last_send < 1.0 / max(1.0, self.rate_hz):
            return
        self._t_last_send = now
        t_usec = int(t_capture_mono * 1e6)
        if self.send_position:
            mav.vision_position(t_usec, self.n, self.e, self.z_d, roll, pitch, yaw, self.reset_counter)
        if self.send_speed:
            mav.vision_speed(t_usec, self.vn, self.ve, 0.0, self.reset_counter)
