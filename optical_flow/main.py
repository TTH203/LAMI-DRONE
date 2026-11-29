import os
import re
import sys
import time
import math
import signal
import argparse
import yaml
import cv2
import numpy as np

import inspect
import importlib.util
from core import camera_reader as _camera_reader


# === [FIX]: core/camera_reader.py trên Pi còn là bản cũ (chưa có Camera Module 3) -> lỗi
# "LiveSource.__init__() got an unexpected keyword argument 'picam'".
# Thường do chép nhầm camera_reader.py mới ra cạnh main.py thay vì vào thư mục core/.
# -> Tự dùng bản mới nếu tìm thấy cạnh main.py; nếu không thì báo rõ cách sửa. ===
def _supports_picam(mod):
    try:
        return "picam" in inspect.signature(mod.LiveSource.__init__).parameters
    except (AttributeError, TypeError, ValueError):
        return False


def _load_camera_reader():
    if _supports_picam(_camera_reader):
        return _camera_reader
    here = os.path.dirname(os.path.abspath(__file__))
    alt = os.path.join(here, "camera_reader.py")
    if os.path.isfile(alt):
        spec = importlib.util.spec_from_file_location("camera_reader_new", alt)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        if _supports_picam(mod):
            print("[Init] CẢNH BÁO: core/camera_reader.py là bản CŨ -> tạm dùng camera_reader.py cạnh main.py.\n"
                  f"       Sửa hẳn: mv {alt} {os.path.join(here, 'core', 'camera_reader.py')}")
            return mod
    print("[Init] LỖI: core/camera_reader.py là bản CŨ (không hỗ trợ Camera Module 3 / camera.picam).\n"
          "       Chép file camera_reader.py MỚI vào thư mục core/ (ghi đè file cũ) rồi chạy lại.\n"
          f"       File đang dùng: {_camera_reader.__file__}")
    sys.exit(1)


LiveSource = _load_camera_reader().LiveSource


# === [TASK 3 ADDED]: Nguồn đọc video offline chuẩn từng khung hình (không bỏ khung, tự dừng khi hết file) ===
class VideoFileSource:
    """
    Đọc tuần tự 100% khung hình từ file video (.mp4, .avi, .mkv...) theo đúng nhịp FPS gốc
    của video để chạy kiểm thử và benchmark offline, tự động báo eof=True khi hết video.
    """

    def __init__(self, video_path, width=640, height=360, fallback_fps=30.0):
        self.video_path = video_path
        self.width = int(width)
        self.height = int(height)
        self.cap = cv2.VideoCapture(video_path)
        if not self.cap.isOpened():
            raise RuntimeError(f"Không mở được file video offline: {video_path}")

        src_fps = float(self.cap.get(cv2.CAP_PROP_FPS))
        if not math.isfinite(src_fps) or src_fps <= 1.0 or src_fps > 240.0:
            src_fps = float(fallback_fps)
        self.fps = src_fps
        self.dt = 1.0 / max(1.0, self.fps)
        self.total_frames = int(self.cap.get(cv2.CAP_PROP_FRAME_COUNT))

        self.frame_idx = 0
        self.eof = False
        self.latency_compensated = True     # Mốc thời gian trích trực tiếp từ chỉ số khung hình video
        self.t0_mono = time.monotonic()
        self.t0_wall = time.time()
        self.last_info = {"t_mono": self.t0_mono, "t_wall": self.t0_wall, "frame_idx": 0}

    def read(self):
        if self.eof:
            return False, None
        ret, frame = self.cap.read()
        if not ret or frame is None:
            self.eof = True
            return False, None

        if self.width > 0 and self.height > 0 and (frame.shape[1] != self.width or frame.shape[0] != self.height):
            frame = cv2.resize(frame, (self.width, self.height), interpolation=cv2.INTER_AREA)

        t_mono = self.t0_mono + self.frame_idx * self.dt
        t_wall = self.t0_wall + self.frame_idx * self.dt
        self.last_info = {"t_mono": t_mono, "t_wall": t_wall, "frame_idx": self.frame_idx}
        self.frame_idx += 1
        return True, frame

    def release(self):
        if self.cap is not None:
            self.cap.release()


# === [TASK 2]: Import thêm OpticalFlowFarneback & create_optical_flow_tracker ===
from core.optical_flow import OpticalFlowLK, OpticalFlowFarneback, create_optical_flow_tracker
# === [TASK 1 - GYRO COMP / TASK 2]: Import thêm estimate_rotation_flow & filter_flow_dense ===
from core.flow_filter import (
    filter_flow,
    filter_flow_dense,
    compute_physical_velocity,
    check_frame_quality,
    compensate_rotation_flow,
    estimate_rotation_flow,
)
from core.lidar_reader import LidarReader, PixhawkLidarReader
from core.attitude_reader import AttitudeReader, tilt_compensate
from core.mavlink_sender import MavlinkSender
# === [XY LOCK]: Khóa vị trí X-Y (gửi VISION_POSITION_ESTIMATE cho EKF3), giữ điểm cất cánh ===
from core.position_lock import XYPositionLock
from core.logger import DataLogger, FlowVisualizer
# === [FLIGHT LOG]: Chỉ ghi CSV khi đang bay (cất cánh -> mở file, hạ cánh -> đóng) ===
from core.flight_log import FlightLogger
# === [WEB CONTROL]: Nút bật/tắt optical flow & tắt nguồn Pi trên trang web ===
from core.controls import RuntimeControls
# === [V3]: Vẽ web trong luồng riêng (giữ 30 FPS) + theo dõi nhiệt độ / giảm xung CPU ===
from core.ui_worker import UIWorker
from core.sysmon import SysMonitor, describe_throttled

VERSION = "uav_optical_flow_2_xylock v3 (26/11/2026)"

from core.trajectory_view import TrajectoryView
# === [WEB VIEW]: Xem liveview qua trình duyệt khi chạy nền (systemd / không màn hình) ===
try:
    from core.web_view import WebView
except Exception as _e:  # thiếu file core/web_view.py -> vẫn chạy bình thường
    WebView = None
    print(f"[WebView] Không tải được core/web_view.py ({_e}) -> tắt xem qua trình duyệt")


def parse_args():
    p = argparse.ArgumentParser(description="UAV Optical Flow + LiDAR + Pixhawk MAVLink System")
    p.add_argument("--config", default="config.yaml", help="Đường dẫn file cấu hình YAML")
    p.add_argument("--source", default=None, help="Ghi đè nguồn camera (vd: 0 hoặc đường dẫn video)")
    # === [TASK 2]: Cho phép chọn nhanh thuật toán LK hoặc Dense Farnebäck từ dòng lệnh ===
    p.add_argument("--algo", choices=["lk", "farneback"], default=None,
                   help="Ghi đè thuật toán Optical Flow: lk (Lucas-Kanade) hoặc farneback (Dense Farneback)")
    p.add_argument("--mock-lidar", action="store_true", help="Bật chế độ giả lập LiDAR để test trên máy tính")
    p.add_argument("--no-display", "--headless", dest="no_display", action="store_true",
                   help="Tắt toàn bộ cửa sổ hiển thị OpenCV (headless). Tự bật khi không có màn hình (DISPLAY).")
    p.add_argument("--output-dir", default=None, help="Ghi đè thư mục lưu file log CSV")
    p.add_argument("--name", default=None, help="Ghi đè tiền tố tên phiên đo CSV")
    return p.parse_args()


def load_config(path):
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


# === [AUTOSTART]: Không có màn hình (chạy bằng systemd lúc khởi động Pi) -> tự chuyển sang headless,
# tránh lỗi "cannot connect to X server" làm chương trình thoát ngay. ===
def has_display():
    if not sys.platform.startswith("linux"):
        return True
    return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))


# === [AUTOSTART]: Mỗi lần bật nguồn tạo file log MỚI (session_0001_..., session_0002_...) thay vì ghi đè.
# Có số thứ tự vì Pi không có pin đồng hồ: lúc chưa có mạng, giờ hệ thống có thể sai. ===
def next_session_name(output_dir, base):
    os.makedirs(output_dir, exist_ok=True)
    pat = re.compile(rf"^{re.escape(base)}_(\d{{4,}})_.*_flow\.csv$")
    nums = [int(m.group(1)) for f in os.listdir(output_dir) if (m := pat.match(f))]
    n = (max(nums) + 1) if nums else 1
    return f"{base}_{n:04d}_{time.strftime('%Y%m%d-%H%M%S')}"


# === [AUTOSTART]: systemd dừng dịch vụ bằng SIGTERM -> đổi thành KeyboardInterrupt để chạy khối finally
# (đóng camera, ghi nốt CSV) thay vì bị giết ngang. ===
def _on_sigterm(signum, frame):
    raise KeyboardInterrupt


# === [SINGLE INSTANCE]: Chỉ cho 1 main.py chạy. 2 bản (dịch vụ tự khởi động + chạy tay / bản desktop)
# cùng đọc UART Pixhawk sẽ làm cả hai mất kết nối Pixhawk. ===
_INSTANCE_LOCK = None


def acquire_single_instance(path="/tmp/uav_optical_flow.lock"):
    global _INSTANCE_LOCK
    try:
        import fcntl
    except ImportError:              # Windows: bỏ qua
        return True
    try:
        f = open(path, "a+")
    except OSError:                  # file khóa thuộc user khác -> không chặn
        return True
    try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        f.seek(0)
        other = f.read().strip()
        print(f"[Init] ĐANG CÓ main.py KHÁC CHẠY (PID {other or '?'}) -> thoát để không tranh cổng Pixhawk.")
        print("[Init]   Dịch vụ tự khởi động : sudo systemctl stop uav-optical-flow")
        print("[Init]   Bản tự chạy desktop  : pkill -f run_desktop.sh ; pkill -f main.py")
        return False
    f.seek(0)
    f.truncate()
    f.write(str(os.getpid()))
    f.flush()
    _INSTANCE_LOCK = f               # giữ file mở suốt chương trình
    return True


# === [WEB CONTROL]: Tắt nguồn Pi (dịch vụ chạy bằng user thường -> cần sudo không mật khẩu,
# install_autostart.sh tự thêm /etc/sudoers.d/uav-optical-flow) ===
def power_off():
    import subprocess
    try:
        os.sync()
    except AttributeError:
        pass
    cmds = (["systemctl", "--no-ask-password", "poweroff"], ["sudo", "-n", "/usr/bin/systemctl", "poweroff"],
            ["sudo", "-n", "/sbin/shutdown", "-h", "now"])
    for cmd in cmds:
        try:
            r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=10, text=True)
            if r.returncode == 0:
                print(f"[Main] Đang tắt nguồn Pi ({' '.join(cmd)})")
                return True
        except (OSError, subprocess.TimeoutExpired):
            continue
    print("[Main] KHÔNG tắt được nguồn Pi: thiếu quyền. Chạy lại: sudo bash install_autostart.sh")
    return False


def main():
    args = parse_args()
    print(f"[Init] PHIÊN BẢN: {VERSION}")
    if not acquire_single_instance():
        sys.exit(1)
    signal.signal(signal.SIGTERM, _on_sigterm)
    # === [TASK 3]: Chuyển sang đường dẫn tuyệt đối trước os.chdir() để --source video tương đối vẫn tìm đúng ===
    if args.source is not None and os.path.exists(args.source):
        args.source = os.path.abspath(args.source)
    # Chạy từ thư mục nào cũng được: đường dẫn tương đối trong config.yaml tính theo thư mục chứa main.py
    args.config = os.path.abspath(args.config)
    if args.output_dir:
        args.output_dir = os.path.abspath(args.output_dir)
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    cfg = load_config(args.config)

    cam_cfg = cfg.get("camera", {})
    of_cfg = cfg.get("optical_flow", {})
    lidar_cfg = cfg.get("lidar", {})
    att_cfg = cfg.get("attitude", {})
    mav_cfg = cfg.get("mavlink", {})
    disp_cfg = cfg.get("display", {})
    out_cfg = cfg.get("output", {})

    # 1. Quy đổi tiêu cự fx, fy theo tỷ lệ độ phân giải xử lý thực tế
    fx_raw = float(cam_cfg.get("fx", 1400.0))
    fy_raw = float(cam_cfg.get("fy", 1400.0))
    calib_w = float(cam_cfg.get("fx_calib_width", 1920))
    proc_w = float(cam_cfg.get("proc_width", cam_cfg.get("width", 640)))
    scale_f = (proc_w / calib_w) if calib_w > 0 else 1.0
    fx = fx_raw * scale_f
    fy = fy_raw * scale_f
    print(f"[Init] Tiêu cự quy đổi: fx={fx:.2f} px, fy={fy:.2f} px (tại chiều rộng {int(proc_w)} px)")

    # === [LIDAR->PIXHAWK]: lidar.source = "pixhawk": LiDAR cắm vào Pixhawk (TELEM1), Pi nhận độ cao qua
    # MAVLink DISTANCE_SENSOR trên đường TELEM2 sẵn có | "uart": LiDAR cắm thẳng vào UART của Pi ===
    lidar_mock = bool(args.mock_lidar or lidar_cfg.get("mock", False))
    lidar_source = str(lidar_cfg.get("source", "uart")).strip().lower()
    lidar_via_pixhawk = lidar_source == "pixhawk"

    # 2. Khởi chạy luồng đọc góc thái độ từ Pixhawk (MAVLink)
    att_enabled = bool(att_cfg.get("enabled", True))
    if lidar_via_pixhawk and not att_enabled and not lidar_mock:
        print("[Init] lidar.source = pixhawk cần kết nối Pixhawk -> tự bật attitude.enabled")
        att_enabled = True
    att_conn = str(att_cfg.get("connection", "/dev/ttyAMA0"))
    att_reader = AttitudeReader(
        connection=att_conn,
        baudrate=int(att_cfg.get("baudrate", 115200)),
        rate_hz=int(att_cfg.get("rate_hz", 50)),
        buffer_size=int(att_cfg.get("buffer_size", 200)),
        distance_rate_hz=float(lidar_cfg.get("pixhawk_rate_hz", 30)) if lidar_via_pixhawk else 0,
    )
    if att_enabled:
        att_reader.start()

    # 3. Khởi chạy luồng đọc LiDAR TF-Luna (loại trừ cổng UART của Pixhawk để tránh xung đột)
    exclude_ports = (att_conn,) if (att_enabled and not att_conn.startswith("udp:")) else ()
    if lidar_via_pixhawk:
        lidar = PixhawkLidarReader(
            att_reader,
            orientation=lidar_cfg.get("pixhawk_orientation", 25),
            delay_ms=float(lidar_cfg.get("pixhawk_delay_ms", 15.0)),
            max_data_age_ms=float(lidar_cfg.get("pixhawk_max_age_ms", 100.0)),
            buffer_size=int(lidar_cfg.get("buffer_size", 100)),
            min_dist_m=float(lidar_cfg.get("min_dist_m", 0.2)),
            max_dist_m=float(lidar_cfg.get("max_dist_m", 10.0)),
            offset_m=float(lidar_cfg.get("offset_m", 0.0)),
            scale=float(lidar_cfg.get("scale", 1.0)),
            median_n=int(lidar_cfg.get("median_n", 5)),
            mock=lidar_mock,
            default_alt=float(lidar_cfg.get("default_alt", 1.5)),
        )
        print("[Init] LiDAR: GIẢ LẬP (mock)" if lidar_mock else
              f"[Init] LiDAR: cắm vào Pixhawk -> nhận độ cao qua MAVLink (DISTANCE_SENSOR) trên {att_conn}")
    else:
        lidar = LidarReader(
            port=lidar_cfg.get("port", "auto"),
            baudrate=int(lidar_cfg.get("baudrate", 115200)),
            mock=lidar_mock,
            default_alt=float(lidar_cfg.get("default_alt", 1.5)),
            serial_delay_ms=float(lidar_cfg.get("serial_delay_ms", 2.0)),
            max_data_age_ms=float(lidar_cfg.get("max_data_age_ms", 50.0)),
            buffer_size=int(lidar_cfg.get("buffer_size", 100)),
            min_dist_m=float(lidar_cfg.get("min_dist_m", 0.2)),
            max_dist_m=float(lidar_cfg.get("max_dist_m", 10.0)),
            offset_m=float(lidar_cfg.get("offset_m", 0.0)),
            scale=float(lidar_cfg.get("scale", 1.0)),
            median_n=int(lidar_cfg.get("median_n", 5)),
            exclude_ports=exclude_ports,
        )
    lidar.start()

    # 4. Khởi tạo bộ gửi MAVLink hai chiều (Pi -> Pixhawk)
    if lidar_via_pixhawk and mav_cfg.get("distance_sensor", True):
        # Pixhawk đã tự đọc LiDAR -> Pi KHÔNG gửi DISTANCE_SENSOR nữa (tránh 2 nguồn độ cao chồng nhau)
        mav_cfg = dict(mav_cfg, distance_sensor=False)
    mav_out = MavlinkSender(
        att_reader,
        mav_cfg,
        lidar_min_m=float(lidar_cfg.get("min_dist_m", 0.2)),
        lidar_max_m=float(lidar_cfg.get("max_dist_m", 10.0)),
    )

    # === [TASK 3]: Bước 5 - Tự nhận diện nguồn đầu vào là file video offline hay camera trực tiếp ===
    cam_src = args.source if args.source is not None else str(cam_cfg.get("source", "0"))
    is_video_file = os.path.isfile(cam_src)
    if is_video_file:
        cam = VideoFileSource(
            video_path=cam_src,
            width=int(cam_cfg.get("width", 640)),
            height=int(cam_cfg.get("height", 360)),
            fallback_fps=float(cam_cfg.get("fps", 30)),
        )
        print(f"[Init] Chế độ VIDEO OFFLINE: {cam_src} ({cam.total_frames} frames @ {cam.fps:.2f} FPS)")
    else:
        cam = LiveSource(
            cam_src=cam_src,
            width=int(cam_cfg.get("width", 640)),
            height=int(cam_cfg.get("height", 360)),
            fps=int(cam_cfg.get("fps", 30)),
            fourcc=str(cam_cfg.get("fourcc", "MJPG")),
            v4l2_controls=cam_cfg.get("v4l2_controls"),
            exposure=cam_cfg.get("exposure", "auto"),
            picam=cam_cfg.get("picam"),
        )

    # === [TASK 2]: Khởi tạo tracker theo thuật toán được chọn ("lk" hoặc "farneback") ===
    of_algo = str(args.algo if args.algo is not None else of_cfg.get("algorithm", "lk")).strip().lower()
    if of_algo not in ("lk", "farneback"):
        print(f"[Init] CẢNH BÁO: thuật toán '{of_algo}' không hợp lệ -> chuyển về 'lk'")
        of_algo = "lk"
    tracker = create_optical_flow_tracker(of_cfg, algo_override=of_algo)
    print(f"[Init] Thuật toán Optical Flow: {'Dense Farneback' if of_algo == 'farneback' else 'Sparse Lucas-Kanade (LK)'}")

    output_dir = args.output_dir or out_cfg.get("dir", "output")
    session_base = out_cfg.get("session_name", "session")
    fl_cfg = dict(cfg.get("flight_log", {}) or {})
    if is_video_file:
        fl_cfg["mode"] = "always"          # video offline: không có cất/hạ cánh -> ghi suốt
    if str(fl_cfg.get("mode", "flight")).lower() == "always" and not args.name \
            and bool(out_cfg.get("new_file_each_run", True)):
        fixed = next_session_name(output_dir, session_base)
    else:
        fixed = args.name
    logger = FlightLogger(fl_cfg, output_dir, session_base, fixed_name=fixed,
                          fps=float(cam_cfg.get("fps", 30)))
    if logger.mode == "always":
        print(f"[Init] Đang ghi dữ liệu vào: {logger.csv_path}")
    else:
        print(f"[FlightLog] Chờ cất cánh: log tự BẮT ĐẦU khi LiDAR cao hơn mặt đất {logger.takeoff_delta * 100:.0f} cm, "
              f"tự DỪNG khi z < {logger.land_alt:.2f} m (hoặc mức nền + {logger.land_margin * 100:.0f} cm) "
              f"trong {logger.land_hold:.1f} s. Thư mục: {os.path.abspath(output_dir)}")

    # === [WEB CONTROL]: Trạng thái nút bấm trên trang web ===
    wc_cfg = dict(cfg.get("web_control", {}) or {})
    controls = RuntimeControls(wc_cfg) if bool(wc_cfg.get("enabled", True)) else None
    flow_on_prev = controls.flow_on if controls else True

    # 6. Cấu hình hiển thị HUD & Quỹ đạo 3D
    headless = bool(args.no_display)
    if not headless and not has_display():
        headless = True
        print("[Init] Không có màn hình (DISPLAY) -> không mở cửa sổ OpenCV (xem qua trình duyệt nếu bật web_view).")
    show_video = False if headless else bool(disp_cfg.get("show_video", True))
    show_traj = False if headless else bool(disp_cfg.get("show_trajectory", True))
    traj_invert_x = bool(disp_cfg.get("trajectory_invert_x", True))
    traj_invert_y = bool(disp_cfg.get("trajectory_invert_y", False))
    sx_traj = -1.0 if traj_invert_x else 1.0
    sy_traj = -1.0 if traj_invert_y else 1.0

    # === [XY LOCK]: Bộ khóa vị trí X-Y. Dấu trục lấy theo cửa sổ quỹ đạo (đã kiểm chứng): phải = sx*disp_x,
    # tiến = sy*disp_y. Cần Pixhawk (yaw + trạng thái ARM) nên tự tắt khi không bật attitude. ===
    pl_cfg = dict(cfg.get("position_lock", {}) or {})
    if not att_enabled:
        pl_cfg["enabled"] = False
    xy_lock = XYPositionLock(pl_cfg, lidar_min_m=float(lidar_cfg.get("min_dist_m", 0.2)),
                             sign_right=sx_traj, sign_fwd=sy_traj)
    if xy_lock.enabled:
        print(f"[XY LOCK] BẬT: gửi VISION_POSITION_ESTIMATE {xy_lock.rate_hz:.0f} Hz, gốc = điểm ARM, "
              f"sát đất < {xy_lock.takeoff_alt_m:.2f} m vẫn khóa (độ cao kẹp {xy_lock.ground_alt_m:.2f} m). "
              f"Pixhawk cần nạp pixhawk_xy_poslock.param")
    else:
        print("[XY LOCK] TẮT (position_lock.enabled = false) -> chỉ khóa vận tốc như bản cũ")

    # === [WEB VIEW]: Máy chủ MJPEG - mở http://<ip-pi>:8080 trên laptop/điện thoại cùng mạng ===
    web = None
    if WebView is not None and bool(disp_cfg.get("web_view", True)):
        web = WebView(port=int(disp_cfg.get("web_port", 8080)),
                      jpeg_quality=int(disp_cfg.get("web_jpeg_quality", 70)),
                      controls=controls)
        if web.ok:
            print("[WebView] Xem liveview trên trình duyệt: " + "  hoặc  ".join(web.urls()))
        else:
            print(f"[WebView] {web.error} -> tắt xem qua trình duyệt")
            web = None

    sysmon = SysMonitor()
    sysmon.start()

    traj_view = None
    if show_traj or web is not None:
        traj_view = TrajectoryView(
            size=int(disp_cfg.get("trajectory_size", 560)),
            min_range_cm=float(disp_cfg.get("trajectory_min_range_cm", 20.0)),
            invert_x=traj_invert_x,
            invert_y=traj_invert_y,
        )
    # === [V3 FPS FIX]: Luồng vẽ + nén JPEG cho trang web (vòng xử lý chính không phải chờ) ===
    ui_worker = None
    if web is not None:
        ui_worker = UIWorker(web, traj_view, FlowVisualizer.draw_hud)
        ui_worker.start()
    if show_traj:
        cv2.namedWindow("Toa do camera XYZ (cm)", cv2.WINDOW_AUTOSIZE)
        traj_view.attach("Toa do camera XYZ (cm)")

    # === [SYNC FIX]: Độ trễ trung bình từ lúc cảm biến chụp ảnh đến khi Pi giải mã xong khung hình (giây) ===
    # Camera CSI (Module 3) đã dùng mốc thời gian cảm biến -> không trừ thêm latency_ms
    cam_latency_s = 0.0 if getattr(cam, "latency_compensated", False) else float(cam_cfg.get("latency_ms", 20.0)) / 1000.0

    # === [TASK 1 - GYRO COMP]: Tham số bù dịch chuyển pixel do góc nghiêng Roll/Pitch cho tọa độ trên Pi ===
    tilt_comp_enabled = bool(att_cfg.get("tilt_comp", True))
    att_max_age_s = float(att_cfg.get("max_age_ms", 100.0)) / 1000.0
    max_tilt_deg = float(att_cfg.get("max_tilt_deg", 25.0))
    gyro_comp_pi = bool(att_cfg.get("gyro_comp_pi", True))
    gyro_mode = str(att_cfg.get("gyro_mode", "auto")).strip().lower()     # [TASK 1]: "auto" | "angle" | "rate"
    gyro_sign_x = float(att_cfg.get("gyro_sign_x", 1.0))                   # [TASK 1 FIX]: mặc định +1.0
    gyro_sign_y = float(att_cfg.get("gyro_sign_y", 1.0))
    prev_att = None  # Lưu (t_capture_mono, roll_rad, pitch_rad) của khung trước

    # === [FPS FIX - UI]: Tách tốc độ vẽ cửa sổ OpenCV khỏi vòng lặp xử lý Optical Flow ===
    ui_fps = float(disp_cfg.get("ui_fps", 10.0))
    ui_interval = 1.0 / max(1.0, ui_fps)
    t_last_ui = 0.0

    # Biến trạng thái tích lũy quỹ đạo & hiệu năng
    disp_x_cm = 0.0
    disp_y_cm = 0.0
    t_prev_mono = None
    proc_fps = 0.0
    t_last_stat = time.monotonic()

    t_last_nocam = 0.0
    t_last_cfgchk = 0.0
    try:
        while True:
            t_loop_start = time.monotonic()
            ret, frame = cam.read()
            t_after_read = time.monotonic()          # [V3 FPS DIAG]: mốc bắt đầu xử lý (không tính thời gian chờ camera)
            if not ret or frame is None:
                # === [TASK 3 ADDED]: Hết khung hình video offline (EOF) -> thoát vòng lặp & lưu log sạch ===
                if getattr(cam, "eof", False):
                    print(f"[Main] Đã xử lý xong toàn bộ {getattr(cam, 'frame_idx', 0)} khung hình của video offline.")
                    break

                # === [AUTOSTART]: Camera chưa sẵn sàng / bị rút -> vẫn giữ liên lạc với Pixhawk
                # (HEARTBEAT, độ cao LiDAR, OF_OK = 0, thông báo lỗi) để Mission Planner thấy Pi đang chạy. ===
                now = time.monotonic()
                z_raw_nc, _, lidar_ok_nc, _ = lidar.get_synced_distance(now)
                mav_out.update(
                    x_cm=sx_traj * disp_x_cm, y_cm=sy_traj * disp_y_cm,
                    z_m=math.nan, z_raw_m=z_raw_nc if lidar_ok_nc else math.nan,
                    vx=0.0, vy=0.0, quality=0.0, fps=0.0, valid=False,
                    invalid_reason="CAMERA_NO_FRAME", lidar_valid=lidar_ok_nc,
                )
                # === [XY LOCK]: Không có ảnh -> không đo được; trên cao quá max_lost_s sẽ tự ngừng gửi vị trí ===
                nc_conn = bool(att_enabled and att_reader.connected)
                nc_armed = att_reader.armed if nc_conn else False
                nc_yaw, nc_yaw_ok = att_reader.get_yaw(now, max_age_s=att_max_age_s) if nc_conn else (0.0, False)
                xy_lock.update(now, connected=nc_conn, armed=nc_armed, yaw=nc_yaw, yaw_valid=nc_yaw_ok,
                               flow_ok=False, du_px=0.0, dv_px=0.0, dt=0.0, z_m=math.nan, z_raw_m=z_raw_nc,
                               lidar_valid=False, fx=fx, fy=fy)
                xy_lock.set_paused(not (controls.flow_on if controls else True))
                xy_lock.send(mav_out, now, now, 0.0, 0.0, nc_yaw, nc_armed)
                # === [WEB CONTROL]: Không có camera vẫn cho xem trạng thái & tắt nguồn Pi ===
                if controls is not None:
                    controls.set_status(armed=nc_armed, flying=logger.flying,
                                        z=round(z_raw_nc, 2) if math.isfinite(z_raw_nc) else None,
                                        reason="CAMERA_NO_FRAME", xy=xy_lock.state_name,
                                        pixhawk=att_reader.status_text(),
                                        log=os.path.basename(logger.csv_path) if logger.recording else None)
                    if controls.shutdown_requested:
                        print("[WebControl] Yêu cầu TẮT NGUỒN Pi từ trang web -> thoát vòng lặp")
                        break
                time.sleep(0.01)
                if now - t_last_nocam >= 5.0:
                    t_last_nocam = now
                    print(f"[Status] Chưa nhận được khung hình camera {cam_src} | {att_reader.status_text()}")
                    mav_out.text("OF: khong co hinh tu camera", 4, key="nocam", min_interval_s=10.0)
                t_prev_mono = None
                continue

            t_wall = cam.last_info.get("t_wall", time.time())
            t_frame_mono = cam.last_info.get("t_mono", time.monotonic())

            if t_prev_mono is None:
                dt = 1.0 / max(1.0, float(getattr(cam, "fps", cam_cfg.get("fps", 30))))
            else:
                dt = max(1e-4, t_frame_mono - t_prev_mono)
                if not is_video_file:
                    inst_fps = 1.0 / dt
                    proc_fps = inst_fps if proc_fps == 0.0 else (0.9 * proc_fps + 0.1 * inst_fps)
            t_prev_mono = t_frame_mono

            # === [FPS FIX - BLUR]: Bỏ cv2.GaussianBlur(5x5) thừa vì PyrLK đã tạo tháp ảnh 3 tầng ===
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            # === [SYNC FIX]: Lùi mốc thời gian khung hình theo độ trễ camera trước khi đồng bộ LiDAR/Pixhawk ===
            t_capture_mono = t_frame_mono - cam_latency_s
            # === [TASK 3]: Khi chạy video offline nhanh/chậm hơn thời gian thực, đồng bộ LiDAR giả lập theo đồng hồ thật ===
            t_sensor_sync = time.monotonic() if (is_video_file and lidar_mock) else t_capture_mono

            # Bước 1: Kiểm tra độ sáng & chi tiết bề mặt khung hình (Fail-Safe)
            frame_ok, frame_reason = check_frame_quality(gray, of_cfg)

            # Bước 2: Theo dõi dòng quang (Lucas-Kanade tiến-lùi hoặc Dense Farnebäck)
            p0, p1, p0_back, st, err, is_reseeded = tracker.track(gray)

            # === [TASK 2]: Bước 3 - Lọc ngoại lai theo đúng thuật toán đang chạy ("farneback" vs "lk") ===
            if is_reseeded:
                p0_in = np.empty((0, 2))
                p1_in = np.empty((0, 2))
                du, dv, quality, flow_valid, flow_reason = 0.0, 0.0, 0.0, False, "RESEEDING_POINTS"
            elif of_algo == "farneback":
                p0_in, p1_in, du, dv, quality, flow_valid, flow_reason = filter_flow_dense(
                    p0, p1, of_cfg
                )
            else:
                p0_in, p1_in, du, dv, quality, flow_valid, flow_reason = filter_flow(
                    p0, p1, p0_back, st, err, of_cfg
                )

            # Tự động dò lại điểm ngay lập tức nếu ảnh đạt chuẩn nhưng bị rớt điểm tracking
            if frame_ok and not flow_valid and not is_reseeded:
                tracker.trigger_immediate_reseed()

            # === [TASK 1]: Bước 4 - Đọc góc nghiêng & vận tốc góc Pixhawk, kiểm tra giới hạn nghiêng an toàn ===
            if att_enabled:
                roll_rad, pitch_rad, rollspeed_rad, pitchspeed_rad, att_valid = att_reader.get_attitude_and_rates(
                    t_sensor_sync, max_age_s=att_max_age_s
                )
            else:
                roll_rad, pitch_rad, rollspeed_rad, pitchspeed_rad, att_valid = 0.0, 0.0, 0.0, 0.0, False

            tilt_valid = True
            tilt_reason = "NONE"
            if not tilt_comp_enabled:
                tilt_comp = "OFF"
            elif att_valid:
                tilt_comp = "ON"
                if abs(math.degrees(roll_rad)) > max_tilt_deg or abs(math.degrees(pitch_rad)) > max_tilt_deg:
                    tilt_valid = False
                    tilt_reason = "TILT_EXCEEDED"
            else:
                tilt_comp = "NO_DATA"

            # Bước 5: Đọc khoảng cách LiDAR đồng bộ & bù nghiêng độ cao Z
            z_raw_m, data_age_ms, lidar_valid, lidar_reason = lidar.get_synced_distance(t_sensor_sync)
            if lidar_valid:
                z_m = tilt_compensate(z_raw_m, roll_rad, pitch_rad) if tilt_comp == "ON" else z_raw_m
            else:
                z_m = math.nan

            # Bước 6: Hợp nhất trạng thái hợp lệ toàn hệ thống
            if not frame_ok:
                final_reason = frame_reason
            elif not flow_valid:
                final_reason = flow_reason
            elif not lidar_valid:
                final_reason = lidar_reason
            elif not tilt_valid:
                final_reason = tilt_reason
            else:
                final_reason = "NONE"

            total_valid = bool(frame_ok and flow_valid and lidar_valid and tilt_valid)

            # === [TASK 1 - GYRO COMP]: Trừ thành phần dịch chuyển điểm ảnh do nghiêng Roll/Pitch cho tọa độ trên Pi ===
            du_pi, dv_pi = du, dv
            du_rot, dv_rot = 0.0, 0.0
            if not gyro_comp_pi:
                gyro_comp_status = "OFF"
                prev_att = None
            elif not att_valid:
                gyro_comp_status = "NO_DATA"
                prev_att = None
            else:
                has_prev = prev_att is not None and 0.0 < (t_capture_mono - prev_att[0]) < 0.25
                if gyro_mode == "rate":
                    d_roll = rollspeed_rad * dt
                    d_pitch = pitchspeed_rad * dt
                    gyro_comp_status = "ON (RATE)"
                elif gyro_mode == "angle":
                    if has_prev:
                        d_roll = roll_rad - prev_att[1]
                        d_pitch = pitch_rad - prev_att[2]
                        gyro_comp_status = "ON (ANGLE)"
                    else:
                        d_roll, d_pitch = 0.0, 0.0
                        gyro_comp_status = "WAIT_PREV"
                else:  # "auto": ưu tiên sai phân góc EKF (không trôi tích phân), dự phòng bằng rate * dt
                    if has_prev:
                        d_roll = roll_rad - prev_att[1]
                        d_pitch = pitch_rad - prev_att[2]
                        gyro_comp_status = "ON (ANGLE)"
                    else:
                        d_roll = rollspeed_rad * dt
                        d_pitch = pitchspeed_rad * dt
                        gyro_comp_status = "ON (RATE_FB)"

                du_rot, dv_rot = estimate_rotation_flow(
                    d_roll, d_pitch, fx, fy, gyro_sign_x, gyro_sign_y
                )
                du_pi = float(du - du_rot)
                dv_pi = float(dv - dv_rot)
                prev_att = (t_capture_mono, roll_rad, pitch_rad)

            # Bước 7: Quy đổi vận tốc thực (m/s) & tích lũy quãng đường (cm) trên Pi
            if total_valid and dt > 0:
                vx, vy = compute_physical_velocity(du_pi, dv_pi, dt, z_m, fx, fy)
                disp_x_cm += vx * dt * 100.0
                disp_y_cm += vy * dt * 100.0
            else:
                vx, vy = 0.0, 0.0

            # === [XY LOCK]: Cập nhật & gửi vị trí X-Y cho EKF3 (kể cả pha sát đất lúc cất cánh,
            # khi LiDAR < min_dist mà bản cũ bỏ hết số đo) ===
            now_pl = time.monotonic()
            pl_connected = bool(att_enabled and att_reader.connected)
            pl_armed = att_reader.armed if pl_connected else False
            yaw_rad, yaw_valid = (att_reader.get_yaw(t_sensor_sync, max_age_s=att_max_age_s)
                                  if pl_connected else (0.0, False))
            xy_lock.update(
                now_pl, connected=pl_connected, armed=pl_armed, yaw=yaw_rad, yaw_valid=yaw_valid,
                flow_ok=bool(frame_ok and flow_valid and tilt_valid), du_px=du_pi, dv_px=dv_pi, dt=dt,
                z_m=z_m, z_raw_m=z_raw_m, lidar_valid=lidar_valid, fx=fx, fy=fy,
            )
            # === [WEB CONTROL]: Nút tắt optical flow -> ngừng gửi flow + vị trí XY cho Pixhawk ===
            flow_on = controls.flow_on if controls else True
            if flow_on != flow_on_prev:
                flow_on_prev = flow_on
                print(f"[WebControl] Optical flow -> {'BẬT' if flow_on else 'TẮT'}")
                mav_out.text("OF: BAT optical flow (web)" if flow_on else "OF: TAT optical flow (web)",
                             6 if flow_on else 4, key="flowtoggle", min_interval_s=0.0)
            xy_lock.set_paused(not flow_on)
            xy_lock.send(mav_out, now_pl, t_capture_mono, roll_rad, pitch_rad, yaw_rad, pl_armed)
            if xy_lock.state != getattr(xy_lock, "_last_printed", None):
                xy_lock._last_printed = xy_lock.state
                print(f"[XY LOCK] {xy_lock.state_name} | N={xy_lock.n * 100:+.1f} cm E={xy_lock.e * 100:+.1f} cm")
                if xy_lock.state_name in ("GROUND_LOCK", "AIR_TRACK", "LOST"):
                    mav_out.text(f"OF XY: {xy_lock.state_name}", 6 if xy_lock.state_name != "LOST" else 4,
                                 key="xylock", min_interval_s=1.0)

            # === [TASK 3]: Tính tốc độ xử lý CPU thực tế (FPS) khi chạy video offline ===
            if is_video_file:
                elapsed_proc = max(1e-5, time.monotonic() - t_loop_start)
                inst_fps = 1.0 / elapsed_proc
                proc_fps = inst_fps if proc_fps == 0.0 else (0.9 * proc_fps + 0.1 * inst_fps)

            # Bước 8: Gửi gói MAVLink sang Pixhawk (giữ du, dv thô để ArduPilot EKF3 tự trừ gyro)
            # [WEB CONTROL]: chỉ gửi khi nút optical flow đang BẬT
            if flow_on:
                mav_out.flow(
                    du if flow_valid else 0.0,
                    dv if flow_valid else 0.0,
                    dt,
                    fx,
                    fy,
                    quality if flow_valid else 0.0,
                    ground_m=z_raw_m if lidar_valid else math.nan,
                    vx=vx if total_valid else 0.0,
                    vy=vy if total_valid else 0.0,
                )
            mav_out.update(
                x_cm=sx_traj * disp_x_cm,
                y_cm=sy_traj * disp_y_cm,
                z_m=z_m,
                z_raw_m=z_raw_m,
                vx=vx,
                vy=vy,
                quality=quality if flow_valid else 0.0,
                fps=proc_fps,
                valid=total_valid,
                invalid_reason=final_reason,
                lidar_valid=lidar_valid,
                extra_named=({"PL_N": xy_lock.n * 100.0, "PL_E": xy_lock.e * 100.0,
                              "PL_ST": float(xy_lock.state)} if xy_lock.enabled else None),
            )

            # === [FLIGHT LOG]: Cất cánh (Z tăng) -> mở file log; hạ cánh (z < ngưỡng) -> đóng file ===
            fl_event = logger.update(t_frame_mono, z_raw_m, armed=(pl_armed if pl_connected else None))
            if fl_event == "TAKEOFF":
                print(f"[FlightLog] CẤT CÁNH (Z={z_raw_m:.2f} m) -> BẮT ĐẦU ghi: {logger.csv_path}")
                mav_out.text("OF: cat canh -> bat dau ghi log", 6, key="flog", min_interval_s=0.0)
            elif fl_event == "TAKEOFF_ARM":
                print(f"[FlightLog] ARM mà KHÔNG có LiDAR -> vẫn BẮT ĐẦU ghi (dự phòng): {logger.csv_path}")
                mav_out.text("OF: ARM, mat LiDAR -> van ghi log", 4, key="flog", min_interval_s=0.0)
            elif fl_event == "LANDED_DISARM":
                print(f"[FlightLog] DISARM -> DỪNG ghi, đã lưu: {logger.csv_path}")
                mav_out.text("OF: DISARM -> da luu log", 6, key="flog", min_interval_s=0.0)
            elif fl_event == "LANDED":
                print(f"[FlightLog] HẠ CÁNH (Z={z_raw_m:.2f} m) -> DỪNG ghi, đã lưu: {logger.csv_path}")
                mav_out.text("OF: ha canh -> da luu log", 6, key="flog", min_interval_s=0.0)

            # === [TASK 1 / TASK 2]: Bước 9 - Ghi log CSV (lưu kèm tên thuật toán algo) ===
            logger.log(
                t_wall,
                t_frame_mono,
                du_pi,
                dv_pi,
                vx,
                vy,
                disp_x_cm,
                disp_y_cm,
                z_m,
                data_age_ms,
                quality,
                total_valid,
                final_reason,
                len(p0_in),
                dt * 1000.0,
                z_raw_m=z_raw_m,
                roll_deg=math.degrees(roll_rad) if att_valid else math.nan,
                pitch_deg=math.degrees(pitch_rad) if att_valid else math.nan,
                tilt_comp=tilt_comp,
                du_raw=du,
                dv_raw=dv,
                du_rot=du_rot,
                dv_rot=dv_rot,
                rollspeed_dps=math.degrees(rollspeed_rad) if att_valid else math.nan,
                pitchspeed_dps=math.degrees(pitchspeed_rad) if att_valid else math.nan,
                gyro_comp=gyro_comp_status,
                algo=of_algo,                               # [TASK 2]: Ghi tên thuật toán vào CSV
                # === [XY LOCK]: Trạng thái khóa & vị trí NED gửi cho EKF ===
                pl_state=xy_lock.state_name,
                pl_n_cm=xy_lock.n * 100.0,
                pl_e_cm=xy_lock.e * 100.0,
                yaw_deg=math.degrees(yaw_rad) if yaw_valid else math.nan,
                armed=int(pl_armed),
                of_on=int(flow_on),
                # === [V3 FPS DIAG]: thời gian xử lý khung (ms), nhiệt độ CPU, cờ giảm xung ===
                proc_ms=(time.monotonic() - t_after_read) * 1000.0,
                cpu_temp_c=sysmon.temp_c,
                throttled=sysmon.throttled,
            )

            # === [V3 PARAM CHECK]: Cảnh báo cấu hình Pixhawk làm khóa vị trí X-Y không hoạt động ===
            if pl_connected and t_frame_mono - t_last_cfgchk >= 15.0:
                t_last_cfgchk = t_frame_mono
                cfg_probs = att_reader.config_problems()
                for msg in cfg_probs:
                    print(f"[Pixhawk CONFIG] {msg}")
                if cfg_probs:
                    mav_out.text("OF: Pixhawk sai cau hinh, xem trang web Pi", 4, key="cfgchk", min_interval_s=60.0)

            # === [WEB CONTROL]: Cập nhật trạng thái cho trang web; xử lý yêu cầu tắt nguồn ===
            if controls is not None:
                controls.set_status(
                    armed=pl_armed, flying=logger.flying,
                    z=round(z_raw_m, 2) if math.isfinite(z_raw_m) else None,
                    reason="VALID" if total_valid else final_reason,
                    xy=xy_lock.state_name, pixhawk=att_reader.status_text(),
                    log=os.path.basename(logger.csv_path) if logger.recording else None,
                    fps=round(proc_fps, 1), version=VERSION,
                    cpu=(f"{sysmon.temp_c:.0f} °C" if math.isfinite(sysmon.temp_c) else "-")
                        + " | " + describe_throttled(sysmon.throttled),
                    ui_ms=round(ui_worker.last_ms, 1) if ui_worker else None,
                    problems=att_reader.config_problems() if pl_connected else [],
                    prearm=att_reader.recent_statustext() if pl_connected else [],
                )
                if controls.shutdown_requested:
                    print("[WebControl] Yêu cầu TẮT NGUỒN Pi từ trang web -> lưu log, thoát vòng lặp")
                    mav_out.text("OF: Pi dang tat nguon", 4, key="poweroff", min_interval_s=0.0)
                    break

            # Bước 10: Cập nhật dữ liệu 3D & vẽ giao diện theo tần suất giới hạn ui_fps
            if traj_view is not None:
                traj_view.update(disp_x_cm, disp_y_cm, z_m, total_valid, z_valid=lidar_valid)

            # === [FPS FIX - UI]: Chỉ dựng đồ họa OpenCV và gọi imshow() ở tần số ui_fps (10 Hz) ===
            web_live = web is not None and web.has_clients
            if (show_video or show_traj or web_live) and (t_frame_mono - t_last_ui >= ui_interval):
                t_last_ui = t_frame_mono
                # === [V3 FPS FIX]: Gom tham số HUD 1 lần; trang web vẽ + nén trong luồng ui_worker (không chặn),
                # chỉ cửa sổ OpenCV trên màn hình gắn trực tiếp vào Pi mới vẽ tại đây (imshow bắt buộc ở luồng chính) ===
                hud_args = (np.array(p0_in, copy=True), np.array(p1_in, copy=True), du_pi, dv_pi, vx, vy,
                            disp_x_cm, disp_y_cm, z_m, data_age_ms, quality, total_valid, final_reason, proc_fps)
                hud_kwargs = dict(
                    z_raw=z_raw_m, roll=roll_rad, pitch=pitch_rad, tilt_status=tilt_comp,
                    pixhawk=(att_reader.status_text(), att_reader.connected),
                    gyro_status=gyro_comp_status,       # [TASK 1]: Hiển thị trạng thái bù xoay lên HUD
                    algo=of_algo,                       # [TASK 2]: Hiển thị thuật toán LK / Farnebäck lên HUD
                )
                if web_live and ui_worker is not None:
                    ui_worker.submit(frame, hud_args, hud_kwargs, z_m)
                if show_video:
                    vis = FlowVisualizer.draw_hud(frame, *hud_args, **hud_kwargs)
                    cv2.imshow("UAV Optical Flow System (Task 4)", vis)
                if traj_view is not None and show_traj:
                    cv2.imshow("Toa do camera XYZ (cm)", traj_view.render(z_m))

                key = (cv2.waitKey(1) & 0xFF) if (show_video or show_traj) else 255
                if key == ord("q"):
                    break
                elif key == ord("r"):
                    disp_x_cm = 0.0
                    disp_y_cm = 0.0
                    if traj_view is not None:
                        traj_view.reset()
                    print("[UI] Đã đặt lại gốc tọa độ XY về (0, 0)")
                elif key == ord("c"):
                    if traj_view is not None:
                        traj_view.clear_trail()
                elif traj_view is not None:
                    traj_view.handle_key(key)

            # In trạng thái tóm tắt mỗi 2 giây ra terminal (hữu ích khi chạy không màn hình trên Pi)
            if t_frame_mono - t_last_stat >= 2.0:
                t_last_stat = t_frame_mono
                z_str = f"{z_m:.2f}m" if math.isfinite(z_m) else "N/A"
                print(
                    f"[Status] [{of_algo.upper()}] FPS:{proc_fps:4.1f} | {'VALID' if total_valid else final_reason} | "
                    f"Z:{z_str} | Pos:({sx_traj * disp_x_cm:+.1f}, {sy_traj * disp_y_cm:+.1f})cm | "
                    f"Q:{quality:.2f} | {att_reader.status_text()} | "
                    f"XY:{xy_lock.state_name} N{xy_lock.n * 100:+.1f} E{xy_lock.e * 100:+.1f}cm"
                )

    except KeyboardInterrupt:
        print("\n[Main] Đã dừng chương trình bởi người dùng (Ctrl+C).")
    finally:
        cam.release()
        lidar.stop()
        att_reader.running = False
        logger.close()
        if ui_worker is not None:
            ui_worker.stop()
        sysmon.stop()
        if web is not None:
            web.close()
        if show_video or show_traj:
            cv2.destroyAllWindows()
        if logger.csv_path:
            print(f"[Main] Đã lưu xong dữ liệu tại: {logger.csv_path}")
        else:
            print("[Main] Chưa bay lần nào -> không tạo file log")
        if controls is not None and controls.shutdown_requested:
            power_off()


if __name__ == "__main__":
    main()