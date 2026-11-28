import sys
import time
import shutil
import subprocess
import queue
import threading
import cv2


def get_now_stamps():
    return time.time(), time.monotonic()


# === [FPS FIX]: Chọn backend camera phù hợp hệ điều hành ===
# Windows: DirectShow cho phép đặt MJPG + độ phân giải ổn định hơn MSMF.
# Linux / Raspberry Pi: V4L2.
def _open_capture(index):
    if sys.platform.startswith("win"):
        backends = [cv2.CAP_DSHOW, cv2.CAP_MSMF, cv2.CAP_ANY]
    elif sys.platform.startswith("linux"):
        backends = [cv2.CAP_V4L2, cv2.CAP_ANY]
    else:
        backends = [cv2.CAP_ANY]
    for be in backends:
        cap = cv2.VideoCapture(index, be)
        if cap.isOpened():
            return cap
        cap.release()
    return cv2.VideoCapture(index)


# === [FPS FIX 2/3]: Tắt chế độ "tự hạ FPS khi thiếu sáng" của webcam UVC trên Linux/Pi ===
# Phòng tối -> webcam tăng thời gian phơi sáng -> tự rơi xuống 15 fps.
# [FPS FIX 3] Đặt trực tiếp bằng ioctl VIDIOC_S_CTRL (không cần cài v4l-utils); v4l2-ctl chỉ là dự phòng.
VIDIOC_S_CTRL = 0xC008561C
V4L2_CID = {
    "auto_exposure": 0x009A0901,             # 1 = thủ công, 3 = tự động (aperture priority)
    "exposure_auto": 0x009A0901,
    "exposure_time_absolute": 0x009A0902,    # đơn vị 100 µs (150 = 15 ms)
    "exposure_absolute": 0x009A0902,
    "exposure_dynamic_framerate": 0x009A0903,  # 0 = KHÔNG được tự hạ FPS
    "exposure_auto_priority": 0x009A0903,
}


def _v4l2_set(dev, name, value):
    cid = V4L2_CID.get(name)
    if cid is not None:
        try:
            import os
            import fcntl
            import struct
            fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
            try:
                fcntl.ioctl(fd, VIDIOC_S_CTRL, struct.pack("Ii", cid, int(value)))
                return True
            finally:
                os.close(fd)
        except OSError:
            pass
    exe = shutil.which("v4l2-ctl")
    if exe:
        try:
            r = subprocess.run([exe, "-d", dev, f"--set-ctrl={name}={value}"],
                               capture_output=True, text=True, timeout=2)
            return r.returncode == 0
        except Exception:
            pass
    return False


def apply_v4l2_controls(index, controls):
    if not sys.platform.startswith("linux") or not controls:
        return
    dev = f"/dev/video{index}"
    done = set()
    for name, val in controls.items():
        cid = V4L2_CID.get(name, name)
        if cid in done:
            continue
        if _v4l2_set(dev, name, val):
            done.add(cid)
            print(f"[Camera] {dev}: {name}={val}")


class Grabber(threading.Thread):
    def __init__(self, cam_src="0", width=640, height=360, fps=30, fourcc="MJPG", v4l2_controls=None,
                 exposure="auto"):
        super().__init__(daemon=True)
        self.v4l2_controls = dict(v4l2_controls or {})
        # === [FPS FIX 3]: Phơi sáng thủ công (đơn vị 100 µs, phải < 333 để giữ 30 fps) ===
        self.exposure = exposure
        if sys.platform.startswith("linux") and str(exposure).lower() != "auto":
            self.v4l2_controls["auto_exposure"] = 1
            self.v4l2_controls["exposure_time_absolute"] = int(exposure)
        # === [FPS FIX 2]: Đo FPS thực tế camera trả về (tách khỏi FPS xử lý) ===
        self.cam_fps = 0.0
        self._t_last = None
        self.cam_src = cam_src
        self.running = False
        # === [FPS FIX]: Hàng đợi 1 phần tử -> luôn lấy khung hình MỚI NHẤT, không bị trễ dồn ===
        self.queue = queue.Queue(maxsize=1)
        self.is_live = str(cam_src).isdigit()
        self.width, self.height, self.fps, self.fourcc = width, height, fps, fourcc
        self.cap = self._open()

    def _open(self):
        if self.is_live:
            cap = _open_capture(int(self.cam_src))
            # === [FPS FIX]: Bật nén MJPG TRƯỚC khi đặt độ phân giải.
            # Không có MJPG, webcam USB ở 1920x1080 (YUYV) chỉ chạy ~5 fps vì giới hạn băng thông USB 2.0.
            if self.fourcc:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            cap.set(cv2.CAP_PROP_FPS, self.fps)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            # === [FPS FIX 2]: Một số camera/driver bỏ qua lệnh đặt kích thước -> thử lại theo thứ tự khác ===
            aw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            ah = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            if cap.isOpened() and (aw, ah) != (self.width, self.height):
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
                if self.fourcc:
                    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))
                cap.set(cv2.CAP_PROP_FPS, self.fps)
                aw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                ah = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                if (aw, ah) != (self.width, self.height):
                    print(f"[Camera CẢNH BÁO] Yêu cầu {self.width}x{self.height} nhưng camera trả {aw}x{ah}. "
                          f"Xem các chế độ hỗ trợ: v4l2-ctl -d /dev/video{self.cam_src} --list-formats-ext")
            if cap.isOpened():
                apply_v4l2_controls(int(self.cam_src), self.v4l2_controls)
        else:
            cap = cv2.VideoCapture(self.cam_src)

        if cap.isOpened():
            w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            f = cap.get(cv2.CAP_PROP_FPS)
            fcc = int(cap.get(cv2.CAP_PROP_FOURCC))
            fcc_str = "".join(chr((fcc >> (8 * i)) & 0xFF) for i in range(4)) if fcc > 0 else "?"
            print(f"[Camera] Mở thành công: {w}x{h} @ {f:.0f} fps, định dạng {fcc_str}")
            self._open_failed = False
        else:
            if not getattr(self, "_open_failed", False):
                print(f"[Camera] KHÔNG mở được camera {self.cam_src} (đang chờ camera, tự thử lại mỗi 2 s)")
            self._open_failed = True
        return cap

    def run(self):
        self.running = True
        n_fail = 0
        while self.running:
            ret, frame = self.cap.read()
            if not ret:
                if not self.is_live:
                    self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                # === [AUTOSTART]: Camera chưa cắm / chưa được nhận lúc khởi động -> thử mở lại mỗi 2 s
                # (không mở lại liên tục làm đầy log hệ thống) ===
                if not self.cap.isOpened():
                    time.sleep(2.0)
                    self.cap.release()
                    self.cap = self._open()
                    continue
                # === [FIX]: Camera rớt khung -> thử lại / mở lại thay vì thoát luồng vĩnh viễn ===
                n_fail += 1
                if n_fail % 30 == 0:
                    print("[Camera] Không đọc được khung hình, đang mở lại camera...")
                    self.cap.release()
                    time.sleep(0.5)
                    self.cap = self._open()
                time.sleep(0.01)
                continue
            n_fail = 0
            t_wall, t_mono = get_now_stamps()
            if self._t_last is not None and t_mono > self._t_last:
                inst = 1.0 / (t_mono - self._t_last)
                self.cam_fps = inst if self.cam_fps == 0 else 0.95 * self.cam_fps + 0.05 * inst
            self._t_last = t_mono
            info = {"t_wall": t_wall, "t_mono": t_mono}
            if self.queue.full():
                try:
                    self.queue.get_nowait()
                except queue.Empty:
                    pass
            self.queue.put((frame, info))

    def read(self):
        try:
            return True, self.queue.get(timeout=1.0)
        except queue.Empty:
            return False, (None, None)

    def release(self):
        self.running = False
        time.sleep(0.05)
        if self.cap.isOpened():
            self.cap.release()


# ==============================================================================
# === [PICAM]: Raspberry Pi Camera Module 3 (IMX708, cổng CSI) qua libcamera / Picamera2 ===
# Camera CSI KHÔNG đọc được bằng cv2.VideoCapture(0) trên Raspberry Pi OS Bookworm
# (/dev/video0 lúc này là ảnh Bayer thô chưa qua ISP) -> phải dùng Picamera2.
# Cài: sudo apt install -y python3-picamera2   (venv phải tạo với --system-site-packages)
# ==============================================================================
PICAM_NAMES = ("picam", "picamera", "picamera2", "csi", "libcamera", "cm3")


def is_picam_source(src):
    return str(src).strip().lower() in PICAM_NAMES


def picam_available():
    """True nếu có Picamera2 và thấy ít nhất 1 camera CSI."""
    try:
        from picamera2 import Picamera2
        return len(Picamera2.global_camera_info()) > 0
    except Exception:
        return False


def _boot_to_mono_offset():
    """libcamera đóng dấu thời gian theo CLOCK_BOOTTIME; quy đổi sang time.monotonic()."""
    try:
        return time.monotonic() - time.clock_gettime(time.CLOCK_BOOTTIME)
    except (AttributeError, OSError):
        return 0.0


class PiCamGrabber(threading.Thread):
    """Đọc Camera Module 3 bằng Picamera2. Cùng giao diện với Grabber (read/release/cam_fps).

    - Chụp chế độ cảm biến 2304x1296 (binning 2x2, GIỮ NGUYÊN toàn bộ góc nhìn) rồi ISP thu nhỏ về
      width x height -> fx/fy quy đổi theo tỷ lệ đúng. (Chế độ 1536x864 bị CẮT góc -> fx sai.)
    - Khóa FPS bằng FrameDurationLimits; phơi sáng tự động ưu tiên thời gian ngắn (chống nhòe chuyển động).
    - Mốc thời gian lấy từ cảm biến (SensorTimestamp + nửa thời gian phơi sáng) -> không cần latency_ms.
    """

    latency_compensated = True

    def __init__(self, width=640, height=360, fps=30, picam_cfg=None):
        super().__init__(daemon=True)
        self.width, self.height, self.fps = int(width), int(height), float(fps)
        self.pc = dict(picam_cfg or {})
        self.queue = queue.Queue(maxsize=1)
        self.cam_fps = 0.0
        self._t_last = None
        self.running = False
        self.is_live = True
        self.cam_src = "picam"
        self.picam = None
        self._fail_printed = False
        self._open()

    # ---------- mở camera ----------
    def _controls(self, cam, lc):
        frame_us = int(1e6 / max(1.0, self.fps))
        ctrls = {"FrameDurationLimits": (frame_us, frame_us)}
        avail = getattr(cam, "camera_controls", {}) or {}

        exp = self.pc.get("exposure_us", "auto")
        if str(exp).lower() != "auto":
            ctrls["ExposureTime"] = int(exp)            # cố định thời gian phơi sáng; gain vẫn tự chỉnh
        else:
            mode = str(self.pc.get("ae_exposure_mode", "short")).lower()
            enum = {"normal": "Normal", "short": "Short", "long": "Long"}.get(mode)
            if enum and "AeExposureMode" in avail and hasattr(lc, "AeExposureModeEnum"):
                ctrls["AeExposureMode"] = getattr(lc.AeExposureModeEnum, enum)

        if "AfMode" in avail and hasattr(lc, "AfModeEnum"):
            af = str(self.pc.get("af_mode", "continuous")).lower()
            if af == "manual":
                ctrls["AfMode"] = lc.AfModeEnum.Manual
                ctrls["LensPosition"] = float(self.pc.get("lens_position", 0.5))
            elif af == "continuous":
                ctrls["AfMode"] = lc.AfModeEnum.Continuous
                if "AfSpeed" in avail and hasattr(lc, "AfSpeedEnum"):
                    ctrls["AfSpeed"] = lc.AfSpeedEnum.Fast
        return ctrls

    def _open(self):
        try:
            from picamera2 import Picamera2
            from libcamera import Transform, controls as lc
        except ImportError:
            if not self._fail_printed:
                print("[PiCam] Chưa cài Picamera2: sudo apt install -y python3-picamera2 "
                      "(nếu dùng venv: tạo lại với python3 -m venv --system-site-packages venv)")
            self._fail_printed = True
            self.picam = None
            return
        try:
            idx = int(self.pc.get("index", 0))
            if len(Picamera2.global_camera_info()) <= idx:
                raise RuntimeError("không thấy camera CSI (kiểm tra cáp, chạy: rpicam-hello --list-cameras)")
            cam = Picamera2(idx)
            transform = Transform(hflip=bool(self.pc.get("hflip", False)), vflip=bool(self.pc.get("vflip", False)))
            sensor_size = tuple(int(v) for v in self.pc.get("sensor_mode", [2304, 1296]))
            kw = dict(main={"size": (self.width, self.height), "format": "RGB888"},
                      transform=transform, controls=self._controls(cam, lc), buffer_count=4)
            try:
                cfg = cam.create_video_configuration(sensor={"output_size": sensor_size}, **kw)
            except TypeError:                                    # Picamera2 bản cũ chưa có tham số sensor=
                cfg = cam.create_video_configuration(raw={"size": sensor_size}, **kw)
            cam.configure(cfg)
            cam.start()
            self.picam = cam
            self._fail_printed = False
            mode = cam.camera_configuration().get("sensor", {}) or {}
            print(f"[PiCam] Mở thành công Camera CSI: {self.width}x{self.height} @ {self.fps:.0f} fps "
                  f"(cảm biến {mode.get('output_size', sensor_size)}, AF {self.pc.get('af_mode', 'continuous')})")
        except Exception as e:
            if not self._fail_printed:
                print(f"[PiCam] KHÔNG mở được camera CSI: {e} (tự thử lại mỗi 2 s)")
            self._fail_printed = True
            self._close_cam()

    def _close_cam(self):
        cam, self.picam = self.picam, None
        if cam is not None:
            for fn in ("stop", "close"):
                try:
                    getattr(cam, fn)()
                except Exception:
                    pass

    # ---------- vòng đọc ----------
    def run(self):
        self.running = True
        while self.running:
            if self.picam is None:
                time.sleep(2.0)
                if self.running:
                    self._open()
                continue
            try:
                req = self.picam.capture_request()
                try:
                    frame = req.make_array("main")
                    md = req.get_metadata() or {}
                finally:
                    req.release()
            except Exception as e:
                if not self.running:
                    break
                print(f"[PiCam] Lỗi đọc khung hình ({e}), đang mở lại camera...")
                self._close_cam()
                continue

            t_wall, t_mono = get_now_stamps()
            # Thời điểm GIỮA lúc phơi sáng, theo đồng hồ time.monotonic() của Pi
            ts_ns = md.get("SensorTimestamp")
            if ts_ns:
                t_cap = ts_ns / 1e9 + _boot_to_mono_offset() + md.get("ExposureTime", 0) / 2e6
                if 0.0 <= t_mono - t_cap < 0.5:
                    t_wall -= (t_mono - t_cap)
                    t_mono = t_cap
            if frame.ndim == 3 and frame.shape[2] == 4:
                frame = frame[:, :, :3]
            if self._t_last is not None and t_mono > self._t_last:
                inst = 1.0 / (t_mono - self._t_last)
                self.cam_fps = inst if self.cam_fps == 0 else 0.95 * self.cam_fps + 0.05 * inst
            self._t_last = t_mono
            if self.queue.full():
                try:
                    self.queue.get_nowait()
                except queue.Empty:
                    pass
            self.queue.put((frame, {"t_wall": t_wall, "t_mono": t_mono}))

    def read(self):
        try:
            return True, self.queue.get(timeout=1.0)
        except queue.Empty:
            return False, (None, None)

    def release(self):
        self.running = False
        time.sleep(0.1)
        self._close_cam()


class LiveSource:
    """source: "picam" = Camera Module 3 (CSI) | "0", "1"... = webcam USB | "auto" | đường dẫn file video."""

    def __init__(self, cam_src="0", width=640, height=360, fps=30, fourcc="MJPG", v4l2_controls=None,
                 exposure="auto", picam=None):
        src = str(cam_src).strip()
        if src.lower() == "auto":
            src = "picam" if picam_available() else "0"
            print(f"[Camera] source: auto -> {'Camera CSI (picam)' if src == 'picam' else 'webcam USB 0'}")
        if is_picam_source(src):
            self.grabber = PiCamGrabber(width, height, fps, picam)
        else:
            self.grabber = Grabber(src, width, height, fps, fourcc, v4l2_controls, exposure)
        self.is_picamera = isinstance(self.grabber, PiCamGrabber)
        # Camera CSI đã tự bù độ trễ bằng mốc thời gian cảm biến -> main.py không trừ latency_ms nữa
        self.latency_compensated = self.is_picamera
        self.grabber.start()
        self.last_info = {}

    def read(self):
        ret, (frame, info) = self.grabber.read()
        if ret:
            self.last_info = info
            return True, frame
        return False, None

    @property
    def cam_fps(self):
        return self.grabber.cam_fps

    def release(self):
        self.grabber.release()
