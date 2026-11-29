"""
trajectory_view.py - Cửa sổ OpenCV hiển thị tọa độ & quỹ đạo camera trên 3 trục X, Y, Z (cm).

Quy ước (camera nhìn xuống, mép trên ảnh = phía trước drone):
  X dương = sang PHẢI, Y dương = TIẾN về phía trước  -> tính từ optical flow, gốc = lúc bắt đầu / nhấn 'r'
  Z        = ĐỘ CAO so với mặt đất (LiDAR, đã hiệu chỉnh + bù nghiêng), Z = 0 là mặt đất
disp_x_cm, disp_y_cm trong main.py là dịch chuyển của KHUNG CẢNH (ngược chiều camera),
nên X = -disp_x, Y = +disp_y. Gắn camera xoay khác -> đổi trajectory_invert_x / _y trong config.

Điều khiển góc nhìn: kéo chuột trái để xoay; phím a/d xoay ngang, w/s nghiêng, v đổi góc nhìn có sẵn.
"""
import copy
import math
import time
from collections import deque

import cv2
import numpy as np

VIEWS = [("3D", 35.0, 30.0), ("Tren xuong (XY)", 0.0, 90.0), ("Ngang (XZ)", 0.0, 0.0), ("Ngang (YZ)", -90.0, 0.0)]


def _nice_step(span, target_lines=6):
    raw = span / max(1, target_lines)
    p = 10 ** math.floor(math.log10(raw)) if raw > 0 else 1
    for m in (1, 2, 5, 10):
        if m * p >= raw:
            return m * p
    return 10 * p


def _fmt(v):
    return 0.0 if abs(v) < 0.05 else v      # tránh hiện "-0.0"


class TrajectoryView:
    def __init__(self, size=560, min_range_cm=20.0, invert_x=True, invert_y=False, max_points=20000,
                 z_history_s=20.0):
        self.size = int(size)
        self.min_range = float(min_range_cm)
        self.sx = -1.0 if invert_x else 1.0
        self.sy = -1.0 if invert_y else 1.0
        self.max_points = int(max_points)
        self.z_hist_s = float(z_history_s)
        self.view_idx = 0
        self.az = math.radians(VIEWS[0][1])
        self.el = math.radians(VIEWS[0][2])
        self._drag = None
        self.reset()

    # ------------------------------------------------------------------ dữ liệu
    def reset(self):
        self.x = self.y = 0.0
        self.z = math.nan
        self.trail = []
        self.valid = True
        self.z_valid = False
        self.path_len = 0.0
        self.z_series = deque()          # (t, z_cm)

    def clear_trail(self):
        self.trail = [(self.x, self.y, self.z)] if math.isfinite(self.z) else []
        self.path_len = 0.0

    def update(self, disp_x_cm, disp_y_cm, z_m, valid, z_valid=True):
        """Gọi mỗi khung: quãng đường tích lũy (cm) + độ cao LiDAR (m)."""
        x, y = self.sx * disp_x_cm, self.sy * disp_y_cm
        self.valid = bool(valid)
        self.z_valid = bool(z_valid) and z_m is not None and math.isfinite(z_m)
        if self.z_valid:
            self.z = z_m * 100.0
            now = time.monotonic()
            self.z_series.append((now, self.z))
            while self.z_series and now - self.z_series[0][0] > self.z_hist_s:
                self.z_series.popleft()
        self.x, self.y = x, y
        if not math.isfinite(self.z):
            return                        # chưa có độ cao -> chưa vẽ điểm 3D
        p = (x, y, self.z)
        if not self.trail:
            self.trail.append(p)
            return
        lx, ly, lz = self.trail[-1]
        step = math.sqrt((x - lx) ** 2 + (y - ly) ** 2 + (self.z - lz) ** 2)
        if step >= 0.3:
            self.trail.append(p)
            self.path_len += step
            if len(self.trail) > self.max_points:
                self.trail = self.trail[::2]

    # ------------------------------------------------------------------ điều khiển
    def attach(self, window_name):
        """Bật xoay góc nhìn bằng chuột (gọi sau khi đã cv2.namedWindow)."""
        try:
            cv2.setMouseCallback(window_name, self._on_mouse)
        except cv2.error:
            pass

    def _on_mouse(self, event, mx, my, flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN:
            self._drag = (mx, my, self.az, self.el)
        elif event == cv2.EVENT_MOUSEMOVE and self._drag is not None:
            x0, y0, az0, el0 = self._drag
            self.az = az0 + math.radians((mx - x0) * 0.5)
            self.el = min(math.radians(90), max(math.radians(-10), el0 + math.radians((my - y0) * 0.5)))
        elif event == cv2.EVENT_LBUTTONUP:
            self._drag = None

    def handle_key(self, key):
        """Trả về True nếu phím đã được dùng cho góc nhìn."""
        step = math.radians(10)
        if key == ord('a'):
            self.az -= step
        elif key == ord('d'):
            self.az += step
        elif key == ord('w'):
            self.el = min(math.radians(90), self.el + step)
        elif key == ord('s'):
            self.el = max(math.radians(-10), self.el - step)
        elif key == ord('v'):
            self.view_idx = (self.view_idx + 1) % len(VIEWS)
            _, az, el = VIEWS[self.view_idx]
            self.az, self.el = math.radians(az), math.radians(el)
        else:
            return False
        return True

    # === [V3 FPS FIX]: Bản sao để luồng vẽ web dùng mà không đụng dữ liệu vòng chính đang ghi ===
    def snapshot(self):
        snap = copy.copy(self)
        snap.trail = list(self.trail)
        snap.z_series = type(self.z_series)(self.z_series)
        return snap

    # ------------------------------------------------------------------ vẽ
    def _project(self, P, scale, center, zc):
        """Chiếu trực giao điểm 3D (N,3) cm -> pixel (N,2)."""
        P = np.asarray(P, np.float64).reshape(-1, 3)
        ca, sa = math.cos(self.az), math.sin(self.az)
        ce, se = math.cos(self.el), math.sin(self.el)
        x, y, z = P[:, 0], P[:, 1], P[:, 2] - zc
        x1 = x * ca - y * sa
        y1 = x * sa + y * ca
        up = z * ce + y1 * se
        u = center[0] + x1 * scale
        v = center[1] - up * scale
        return np.stack([u, v], 1).round().astype(np.int32)

    def render(self, z_m=None):
        S = self.size
        panel_h = 150
        img = np.full((S + panel_h, S, 3), 22, np.uint8)

        zc_now = self.z if math.isfinite(self.z) else 0.0
        pts = np.asarray(self.trail, np.float64).reshape(-1, 3)
        xy_max = float(np.abs(pts[:, :2]).max()) if len(pts) else 0.0
        xy_max = max(xy_max, abs(self.x), abs(self.y))
        z_max = float(pts[:, 2].max()) if len(pts) else max(zc_now, 0.0)
        R = max(self.min_range, xy_max * 1.15, z_max * 0.6)
        zc = z_max / 2.0                                   # giữa khoảng [0, z_max] nằm giữa màn hình
        # Lưới mặt đất (Z = 0): giới hạn lưới = bội số bước lưới, tỉ lệ tính theo giới hạn này (không tràn khung)
        step = _nice_step(2 * R)
        n = max(1, int(math.ceil(R / step - 1e-9)))
        lim = n * step
        scale = (S / 2 - 30) / max(lim, z_max * 0.55, 1e-6)
        center = (S // 2, S // 2)
        for i in range(-n, n + 1):
            v = i * step
            a, b = self._project([(v, -lim, 0), (v, lim, 0)], scale, center, zc)
            c, d = self._project([(-lim, v, 0), (lim, v, 0)], scale, center, zc)
            col = (55, 55, 55) if i else (90, 90, 90)
            cv2.line(img, tuple(a), tuple(b), col, 1, cv2.LINE_AA)
            cv2.line(img, tuple(c), tuple(d), col, 1, cv2.LINE_AA)

        # Trục X (đỏ), Y (xanh lá), Z (xanh dương) - màu BGR
        L = lim
        Lz = max(z_max * 1.1, step)
        o, ax, ay, az_ = self._project([(0, 0, 0), (L, 0, 0), (0, L, 0), (0, 0, Lz)], scale, center, zc)
        for end, col, name in ((ax, (60, 60, 255), "X phai"), (ay, (60, 220, 60), "Y tien"),
                               (az_, (255, 160, 60), "Z cao")):
            cv2.arrowedLine(img, tuple(o), tuple(end), col, 2, cv2.LINE_AA, tipLength=0.04)
            lx = int(min(max(end[0] + 5, 2), S - 62))      # giữ nhãn trong khung
            ly = int(min(max(end[1] - 5, 32), S - 6))
            cv2.putText(img, name, (lx, ly), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
        # Vạch chia trên trục Z
        zstep = _nice_step(Lz, 4)
        k = zstep
        while k <= Lz:
            p = self._project([(0, 0, k)], scale, center, zc)[0]
            cv2.line(img, (int(p[0]) - 4, int(p[1])), (int(p[0]) + 4, int(p[1])), (255, 160, 60), 1)
            cv2.putText(img, f"{k:g}", (int(p[0]) - 38, int(p[1]) + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                        (200, 150, 90), 1, cv2.LINE_AA)
            k += zstep

        # Bóng quỹ đạo trên mặt đất + quỹ đạo 3D
        if len(pts) > 1:
            shadow = pts.copy()
            shadow[:, 2] = 0
            cv2.polylines(img, [self._project(shadow, scale, center, zc)], False, (90, 90, 90), 1, cv2.LINE_AA)
            cv2.polylines(img, [self._project(pts, scale, center, zc)], False, (0, 200, 255), 2, cv2.LINE_AA)

        # Vị trí hiện tại + đường thả xuống đất
        if math.isfinite(self.z):
            cur, gnd = self._project([(self.x, self.y, self.z), (self.x, self.y, 0)], scale, center, zc)
            for t in np.linspace(0, 1, 16)[::2]:
                p1 = gnd + (cur - gnd) * t
                p2 = gnd + (cur - gnd) * min(1.0, t + 1 / 16)
                cv2.line(img, tuple(p1.astype(int)), tuple(p2.astype(int)), (180, 180, 180), 1)
            cv2.circle(img, tuple(gnd), 3, (180, 180, 180), -1)
            color = (0, 255, 0) if (self.valid and self.z_valid) else (0, 0, 255)
            cv2.circle(img, tuple(cur), 7, color, -1, cv2.LINE_AA)
            cv2.circle(img, tuple(cur), 9, (255, 255, 255), 1, cv2.LINE_AA)
        else:
            cv2.putText(img, "Chua co do cao LiDAR -> chua ve 3D", (20, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 0, 255), 2)

        cv2.putText(img, f"Goc nhin: {VIEWS[self.view_idx][0] if self._is_preset() else 'tu do'}  "
                         f"(keo chuot / a d w s / v)", (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (170, 170, 170), 1)
        cv2.putText(img, f"Luoi: {step:g} cm", (S - 110, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (170, 170, 170), 1)

        self._draw_panel(img, S, panel_h)
        return img

    def _is_preset(self):
        _, az, el = VIEWS[self.view_idx]
        return abs(math.radians(az) - self.az) < 1e-6 and abs(math.radians(el) - self.el) < 1e-6

    def _draw_panel(self, img, S, H):
        y0 = S
        cv2.rectangle(img, (0, y0), (S, y0 + H), (22, 22, 22), -1)   # che phần lưới 3D tràn xuống bảng
        cv2.line(img, (0, y0), (S, y0), (80, 80, 80), 1)
        z_txt = f"{self.z:6.1f}" if math.isfinite(self.z) else "  N/A "
        cols = [(f"X {_fmt(self.x):+7.1f}", (80, 80, 255)), (f"Y {_fmt(self.y):+7.1f}", (80, 230, 80)),
                (f"Z {z_txt}", (255, 170, 70))]
        for i, (t, c) in enumerate(cols):
            cv2.putText(img, t, (10 + i * (S // 3), y0 + 30), cv2.FONT_HERSHEY_SIMPLEX, 0.75, c, 2, cv2.LINE_AA)
        cv2.putText(img, "cm", (S - 30, y0 + 30), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)

        dist = math.hypot(self.x, self.y)
        status = "OK" if (self.valid and self.z_valid) else ("MAT TRACKING" if not self.valid else "Z KHONG HOP LE")
        cv2.putText(img, f"Cach goc (XY): {dist:.1f} cm | Da di (3D): {self.path_len:.1f} cm | {status}",
                    (10, y0 + 52), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                    (200, 200, 200) if status == "OK" else (0, 0, 255), 1, cv2.LINE_AA)

        # Biểu đồ Z theo thời gian
        gx0, gy0, gw, gh = 45, y0 + 64, S - 55, H - 82
        cv2.rectangle(img, (gx0, gy0), (gx0 + gw, gy0 + gh), (70, 70, 70), 1)
        cv2.putText(img, f"Z theo thoi gian ({self.z_hist_s:.0f} s)", (gx0 + 4, gy0 + 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (170, 170, 170), 1)
        if len(self.z_series) > 1:
            t = np.array([p[0] for p in self.z_series])
            z = np.array([p[1] for p in self.z_series])
            zmin, zmax = float(z.min()), float(z.max())
            pad = max(1.0, (zmax - zmin) * 0.15)
            zmin, zmax = zmin - pad, zmax + pad
            u = gx0 + (t - (t[-1] - self.z_hist_s)) / self.z_hist_s * gw
            v = gy0 + gh - (z - zmin) / (zmax - zmin) * gh
            cv2.polylines(img, [np.stack([u, v], 1).astype(np.int32)], False, (255, 170, 70), 1, cv2.LINE_AA)
            cv2.putText(img, f"{zmax:.0f}", (4, gy0 + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (170, 170, 170), 1)
            cv2.putText(img, f"{zmin:.0f}", (4, gy0 + gh), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (170, 170, 170), 1)
        cv2.putText(img, "Phim: r dat lai goc XY | c xoa vet | q thoat", (10, y0 + H - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (130, 130, 130), 1)
