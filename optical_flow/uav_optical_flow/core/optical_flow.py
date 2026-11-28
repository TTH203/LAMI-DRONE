import cv2
import numpy as np


class OpticalFlowLK:
    def __init__(self, config):
        self.cfg = config
        self.win = (int(config["win_size"]), int(config["win_size"]))
        self.max_level = int(config["max_level"])
        self.criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 10, 0.03)
        self.prev_gray = None
        self.p0 = None
        self.frame_count = 0
        # === [TASK 3 ADDED]: Cờ yêu cầu dò lại điểm tức thì khi phát hiện sự cố ===
        self.force_reseed_flag = False

    # === [TASK 3 ADDED]: Hàm kích hoạt cờ dò lại điểm ngay ở khung hình tiếp theo ===
    def trigger_immediate_reseed(self):
        # === [V3 FPS FIX]: Giới hạn dò khẩn cấp tối đa 1 lần / emergency_reseed_frames khung.
        # Log 26/11: khi bám kém (LOW_INLIERS / LOW_QUALITY) bản cũ dò lại điểm MỖI khung -> FPS còn 8-13.
        gap = int(self.cfg.get("emergency_reseed_frames", 3))
        if self.frame_count - getattr(self, "_last_emergency", -10**9) < gap:
            return
        self._last_emergency = self.frame_count
        # [FPS FIX 3] Dò lại ngay trên khung vừa xử lý -> khung kế tiếp đã có điểm mới để tính flow
        if self.prev_gray is not None:
            self.p0 = self.detect_points(self.prev_gray)
            self.force_reseed_flag = False
        else:
            self.force_reseed_flag = True

    # === [TASK 1 KEEP]: Phát hiện điểm góc Shi-Tomasi ===
    def detect_points(self, gray):
        return cv2.goodFeaturesToTrack(
            gray,
            maxCorners=self.cfg["max_corners"],
            qualityLevel=self.cfg["quality_level"],
            minDistance=self.cfg["min_distance"],
            blockSize=7
        )

    # === [TASK 1 KEEP / TASK 3 MODIFIED / FPS FIX 3]: LK + trả về is_reseeded ===
    def track(self, frame_gray):
        # Chưa có khung trước hoặc mất hết điểm -> chỉ dò điểm, chưa tính được flow
        if self.prev_gray is None or self.p0 is None or len(self.p0) == 0:
            self.p0 = self.detect_points(frame_gray)
            self.prev_gray = frame_gray
            self.frame_count += 1
            self.force_reseed_flag = False
            return None, None, None, None, None, True

        p1, st, err = cv2.calcOpticalFlowPyrLK(
            self.prev_gray, frame_gray, self.p0, None,
            winSize=self.win, maxLevel=self.max_level, criteria=self.criteria
        )
        p0_back, st_b, _ = cv2.calcOpticalFlowPyrLK(
            frame_gray, self.prev_gray, p1, None,
            winSize=self.win, maxLevel=self.max_level, criteria=self.criteria
        )

        old_p0 = self.p0
        tracked = p1[st == 1].reshape(-1, 1, 2)

        # === [FPS FIX 3]: Dò lại điểm SAU khi đã tính flow cho khung này.
        # Bản cũ bỏ trắng khung hình mỗi lần dò lại (RESEEDING_POINTS) -> mất ~1/30 số khung + các lần dò khẩn cấp.
        need_reseed = (
            len(tracked) < self.cfg["min_features"] or
            (self.frame_count % self.cfg["reseed_interval"] == 0) or
            self.force_reseed_flag
        )
        if need_reseed:
            self.p0 = self.detect_points(frame_gray)
            self.force_reseed_flag = False
        else:
            self.p0 = tracked

        self.prev_gray = frame_gray
        self.frame_count += 1
        return old_p0, p1, p0_back, st, err, False


# === [TASK 2 ADDED]: Thuật toán Dense Optical Flow Farnebäck (chạy song song / thay thế LK) ===
class OpticalFlowFarneback:
    """
    Tính trường dòng quang dày đặc (Dense Optical Flow) bằng thuật toán Gunnar Farnebäck
    (cv2.calcOpticalFlowFarneback) và lấy mẫu theo lưới đều (grid_step) để tương thích
    trực tiếp với bộ lọc MAD, bù xoay Gyro, tính vận tốc vật lý và hiển thị HUD.
    """

    def __init__(self, config):
        self.cfg = config
        self.pyr_scale = float(config.get("fb_pyr_scale", 0.5))
        self.levels = int(config.get("fb_levels", 3))
        self.winsize = int(config.get("fb_winsize", 15))
        self.iterations = int(config.get("fb_iterations", 3))
        self.poly_n = int(config.get("fb_poly_n", 5))
        self.poly_sigma = float(config.get("fb_poly_sigma", 1.2))
        self.flags = int(config.get("fb_flags", 0))
        self.grid_step = max(4, int(config.get("fb_grid_step", 16)))
        scale = float(config.get("fb_scale", 0.5))
        self.scale = scale if (0.1 <= scale <= 1.0) else 1.0

        self.prev_gray = None
        self.frame_count = 0
        self._grid_cache = None     # Cache tọa độ lưới (shape, xs, ys, p0_full) để tránh tạo lại mỗi khung hình

    def trigger_immediate_reseed(self):
        # Farnebäck tính trên toàn bộ trường ảnh nên không cần dò lại điểm góc Shi-Tomasi
        pass

    def _prepare_gray(self, frame_gray):
        if self.scale < 0.999:
            new_w = max(16, int(round(frame_gray.shape[1] * self.scale)))
            new_h = max(16, int(round(frame_gray.shape[0] * self.scale)))
            return cv2.resize(frame_gray, (new_w, new_h), interpolation=cv2.INTER_AREA)
        return frame_gray

    def _get_sampling_grid(self, shape):
        if self._grid_cache is not None and self._grid_cache[0] == shape:
            return self._grid_cache[1], self._grid_cache[2], self._grid_cache[3]

        h, w = shape[:2]
        step_sub = max(2, int(round(self.grid_step * self.scale)))
        margin = max(1, step_sub // 2)
        ys = np.arange(margin, max(margin + 1, h - margin), step_sub, dtype=np.int32)
        xs = np.arange(margin, max(margin + 1, w - margin), step_sub, dtype=np.int32)
        gx, gy = np.meshgrid(xs, ys)
        gx_flat = gx.ravel()
        gy_flat = gy.ravel()

        inv_s = 1.0 / self.scale
        p0_full = np.stack([gx_flat * inv_s, gy_flat * inv_s], axis=-1).reshape(-1, 1, 2).astype(np.float32)
        self._grid_cache = (shape, gx_flat, gy_flat, p0_full)
        return gx_flat, gy_flat, p0_full

    def track(self, frame_gray):
        proc_gray = self._prepare_gray(frame_gray)

        # Khung hình đầu tiên: lưu ảnh mốc, chưa tính được dịch chuyển
        if self.prev_gray is None or self.prev_gray.shape != proc_gray.shape:
            self.prev_gray = proc_gray
            self.frame_count += 1
            return None, None, None, None, None, True

        flow = cv2.calcOpticalFlowFarneback(
            self.prev_gray,
            proc_gray,
            None,
            self.pyr_scale,
            self.levels,
            self.winsize,
            self.iterations,
            self.poly_n,
            self.poly_sigma,
            self.flags,
        )

        gx, gy, p0_full = self._get_sampling_grid(proc_gray.shape)
        inv_s = 1.0 / self.scale
        du_grid = flow[gy, gx, 0] * inv_s
        dv_grid = flow[gy, gx, 1] * inv_s

        disp = np.stack([du_grid, dv_grid], axis=-1).reshape(-1, 1, 2).astype(np.float32)
        p1_full = p0_full + disp
        st = np.ones((len(p0_full), 1), dtype=np.uint8)
        err = np.zeros((len(p0_full), 1), dtype=np.float32)

        self.prev_gray = proc_gray
        self.frame_count += 1
        return p0_full, p1_full, p0_full, st, err, False


# === [TASK 2 ADDED]: Hàm khởi tạo bộ bám Optical Flow theo tên thuật toán ("lk" hoặc "farneback") ===
def create_optical_flow_tracker(config, algo_override=None):
    algo = str(algo_override if algo_override is not None else config.get("algorithm", "lk")).strip().lower()
    if algo == "farneback":
        return OpticalFlowFarneback(config)
    return OpticalFlowLK(config)