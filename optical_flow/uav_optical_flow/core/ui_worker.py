"""
ui_worker.py - [V3 FPS FIX] Vẽ HUD + quỹ đạo 3D và nén JPEG cho trang web trong LUỒNG RIÊNG.

Bản trước: mỗi 0.1 s vòng xử lý chính phải tự vẽ HUD, vẽ quỹ đạo và nén 2 ảnh JPEG (~20-40 ms trên Pi 4)
-> khung kế tiếp bị bỏ, FPS tụt 30 -> 15-20 khi mở trang web (log session_0003 ngày 26/11).
Bản này: vòng chính chỉ "gửi" bản chụp dữ liệu (vài µs). Nếu luồng vẽ còn bận thì bỏ qua lần vẽ đó,
vòng chính không bao giờ phải chờ. OpenCV nhả GIL khi vẽ / nén nên luồng này chạy song song trên lõi khác.
"""
import threading
import time


class UIWorker(threading.Thread):
    def __init__(self, web, traj_view, draw_hud_fn):
        super().__init__(daemon=True, name="ui-worker")
        self.web = web
        self.traj_view = traj_view
        self.draw_hud = draw_hud_fn
        self._job = None
        self._lock = threading.Lock()
        self._event = threading.Event()
        self.running = True
        self.busy = False
        self.n_done = 0
        self.n_skipped = 0
        self.last_ms = 0.0

    def submit(self, frame, hud_args, hud_kwargs, z_m):
        """Gọi từ vòng chính. Không chặn. Trả về False nếu bỏ qua vì luồng vẽ còn bận."""
        if self.busy:
            self.n_skipped += 1
            return False
        traj_snap = self.traj_view.snapshot() if self.traj_view is not None else None
        with self._lock:
            self._job = (frame.copy(), hud_args, hud_kwargs, z_m, traj_snap)
        self._event.set()
        return True

    def run(self):
        while self.running:
            if not self._event.wait(0.5):
                continue
            self._event.clear()
            with self._lock:
                job, self._job = self._job, None
            if job is None:
                continue
            self.busy = True
            t0 = time.perf_counter()
            try:
                frame, args, kwargs, z_m, traj_snap = job
                vis = self.draw_hud(frame, *args, **kwargs)
                self.web.publish("video", vis)
                if traj_snap is not None:
                    self.web.publish("traj", traj_snap.render(z_m))
                self.n_done += 1
            except Exception as e:                       # không để lỗi vẽ làm chết luồng
                print(f"[UI] Lỗi vẽ giao diện web: {e}")
            finally:
                self.last_ms = (time.perf_counter() - t0) * 1000.0
                self.busy = False

    def stop(self):
        self.running = False
        self._event.set()
