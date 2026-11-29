"""
flight_log.py - [FLIGHT LOG] Chỉ ghi CSV trong lúc BAY, tự bắt đầu khi cất cánh, tự dừng khi hạ cánh.

  * Cất cánh: độ cao LiDAR (z_raw) cao hơn mức nền trên đất >= takeoff_delta_m, giữ liên tục takeoff_hold_s
    -> mở file MỚI  <dir>/<session>_NNNN_<ngày-giờ>_flow.csv  và ghi luôn pre_buffer_s giây ngay TRƯỚC lúc cất
       cánh (để thấy cả đoạn rời mặt đất).
  * Hạ cánh: z_raw < max(land_alt_m, mức nền + land_margin_m) giữ liên tục land_hold_s -> đóng file.
    (LiDAR TF-Luna đặt trên đất đọc 0.10-0.13 m nên ngưỡng tự nới theo mức nền đo được, nếu không
     điều kiện z < 0.10 m có thể không bao giờ xảy ra.)
  * Mỗi lần bay = 1 file. Mất LiDAR (NaN) giữa chừng vẫn ghi tiếp, không coi là hạ cánh.
  * mode: "always" = ghi suốt như bản cũ (1 file / lần chạy).
  * [V3] Dự phòng theo ARM: nếu Pi KHÔNG có số đo LiDAR (mất LiDAR, LIDAR_NO_PIXHAWK...) mà Pixhawk đang ARM
    quá arm_start_s giây -> vẫn mở file log; DISARM liên tục disarm_stop_s giây -> đóng file.
    Bản trước: mất LiDAR = không bao giờ thấy cất cánh = bay xong không có log (lần bay 26/11).
"""
import math
import os
import re
import time
from collections import deque

from core.logger import DataLogger


def _next_name(output_dir, base):
    os.makedirs(output_dir, exist_ok=True)
    pat = re.compile(rf"^{re.escape(base)}_(\d{{4,}})_.*_flow\.csv$")
    nums = [int(m.group(1)) for f in os.listdir(output_dir) if (m := pat.match(f))]
    n = (max(nums) + 1) if nums else 1
    return f"{base}_{n:04d}_{time.strftime('%Y%m%d-%H%M%S')}"


class FlightLogger:
    def __init__(self, cfg, output_dir, base_name, fixed_name=None, fps=30.0):
        cfg = cfg or {}
        self.mode = str(cfg.get("mode", "flight")).strip().lower()
        self.takeoff_delta = float(cfg.get("takeoff_delta_m", 0.05))
        self.takeoff_hold = float(cfg.get("takeoff_hold_s", 0.2))
        self.land_alt = float(cfg.get("land_alt_m", 0.10))
        self.land_margin = float(cfg.get("land_margin_m", 0.03))
        self.land_hold = float(cfg.get("land_hold_s", 1.0))
        self.pre_s = float(cfg.get("pre_buffer_s", 2.0))
        self.ground_default = float(cfg.get("ground_alt_m", 0.10))
        self.output_dir = output_dir
        self.base = base_name
        self.fixed_name = fixed_name
        self.pre = deque(maxlen=max(1, int(self.pre_s * max(fps, 1.0) * 1.5)))
        self.logger = None
        self.flying = False
        self.ground = None             # mức nền LiDAR trên đất (m)
        self._t_up = None
        self._t_down = None
        self.n_flights = 0
        self.last_path = None
        self.arm_fallback = bool(cfg.get("arm_fallback", True))
        self.arm_start_s = float(cfg.get("arm_start_s", 1.0))
        self.disarm_stop_s = float(cfg.get("disarm_stop_s", 3.0))
        self.no_lidar_s = float(cfg.get("no_lidar_s", 1.0))
        self._t_last_z = None
        self._t_armed = None
        self._t_disarmed = None
        self.start_reason = None
        if self.mode == "always":
            self._open()

    @property
    def csv_path(self):
        return self.logger.csv_path if self.logger is not None else self.last_path

    @property
    def recording(self):
        return self.logger is not None

    def land_threshold(self):
        g = self.ground if self.ground is not None else self.ground_default
        return max(self.land_alt, g + self.land_margin)

    def _open(self):
        name = self.fixed_name if (self.fixed_name and self.n_flights == 0) else _next_name(self.output_dir, self.base)
        if self.fixed_name and self.n_flights > 0:
            name = f"{self.fixed_name}_flight{self.n_flights + 1}"
        self.logger = DataLogger(output_dir=self.output_dir, name=name)
        self.last_path = self.logger.csv_path
        self.n_flights += 1

    def _close(self):
        if self.logger is not None:
            self.logger.close()
            self.logger = None

    def update(self, t, z_raw_m, armed=None):
        """Gọi mỗi khung trước log(). Trả về 'TAKEOFF' / 'LANDED' / None khi có sự kiện."""
        if self.mode == "always":
            return None
        z = z_raw_m if (z_raw_m is not None and math.isfinite(z_raw_m)) else None
        if z is not None:
            self._t_last_z = t
        lidar_ok = self._t_last_z is not None and t - self._t_last_z <= self.no_lidar_s
        if armed is True:
            self._t_armed = self._t_armed if self._t_armed is not None else t
            self._t_disarmed = None
        elif armed is False:
            self._t_disarmed = self._t_disarmed if self._t_disarmed is not None else t
            self._t_armed = None
        else:
            self._t_armed = self._t_disarmed = None
        if self.arm_fallback:
            if (not self.flying and not lidar_ok and self._t_armed is not None
                    and t - self._t_armed >= self.arm_start_s):
                self.flying = True
                self.start_reason = "ARM_NO_LIDAR"
                self._t_up = self._t_down = None
                self._open()
                for args, kw in self.pre:
                    self.logger.log(*args, **kw)
                self.pre.clear()
                return "TAKEOFF_ARM"
            if self.flying and self._t_disarmed is not None and t - self._t_disarmed >= self.disarm_stop_s:
                self.flying = False
                self._t_down = None
                self._close()
                return "LANDED_DISARM"
        if not self.flying:
            if z is not None:
                # Mức nền: bám theo số đo thấp khi đứng trên đất (lọc chậm, không bị kéo lên khi nhấc nhẹ)
                if self.ground is None:
                    self.ground = z
                elif z < self.ground + self.takeoff_delta:
                    self.ground = 0.95 * self.ground + 0.05 * z
            up = z is not None and z >= (self.ground if self.ground is not None else z) + self.takeoff_delta
            # [V3] Đang nối Pixhawk mà DISARM thì không thể là cất cánh (vd cầm tay nhấc lên) -> không mở log
            if armed is False:
                up = False
            if up:
                self._t_up = self._t_up if self._t_up is not None else t
                if t - self._t_up >= self.takeoff_hold:
                    self.flying = True
                    self.start_reason = "LIDAR"
                    self._t_up = self._t_down = None
                    self._open()
                    for args, kw in self.pre:          # ghi đoạn ngay trước lúc cất cánh
                        self.logger.log(*args, **kw)
                    self.pre.clear()
                    return "TAKEOFF"
            else:
                self._t_up = None
            return None
        # đang bay
        if z is not None and z < self.land_threshold():
            self._t_down = self._t_down if self._t_down is not None else t
            if t - self._t_down >= self.land_hold:
                self.flying = False
                self._t_down = None
                self._close()
                self.ground = z
                return "LANDED"
        else:
            self._t_down = None
        return None

    def log(self, *args, **kw):
        if self.logger is not None:
            self.logger.log(*args, **kw)
        else:
            self.pre.append((args, kw))

    def close(self):
        self._close()
