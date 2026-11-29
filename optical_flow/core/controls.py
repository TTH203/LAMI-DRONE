"""
controls.py - [WEB CONTROL] Trạng thái điều khiển dùng chung giữa trang web (luồng HTTP) và vòng lặp main.py.

  * flow_on        : bật/tắt GỬI optical flow + vị trí XY cho Pixhawk (Pi vẫn tính để xem HUD / ghi log)
  * shutdown       : yêu cầu tắt nguồn Pi (main.py đóng log sạch rồi mới gọi lệnh poweroff)
An toàn: không cho tắt nguồn khi Pixhawk đang ARM hoặc drone đang bay (trừ khi config cho phép).
"""
import threading
import time


class RuntimeControls:
    def __init__(self, cfg=None):
        cfg = cfg or {}
        self._lock = threading.Lock()
        self.flow_on = bool(cfg.get("flow_on_at_start", True))
        self.allow_flow_off_when_armed = bool(cfg.get("allow_flow_off_when_armed", True))
        self.allow_shutdown_when_armed = bool(cfg.get("allow_shutdown_when_armed", False))
        self.token = str(cfg.get("token", "") or "")
        self.shutdown_requested = False
        self.flow_changed = False          # main.py đọc để báo STATUSTEXT 1 lần
        self._status = {}

    # ---------------- main.py cập nhật trạng thái mỗi khung (để trang web hiển thị)
    def set_status(self, **kw):
        with self._lock:
            self._status = dict(kw, t=time.time())

    def status(self):
        with self._lock:
            s = dict(self._status)
            s["flow_on"] = self.flow_on
            s["shutdown_requested"] = self.shutdown_requested
            s["need_token"] = bool(self.token)
        return s

    def check_token(self, tok):
        return (not self.token) or tok == self.token

    # ---------------- gọi từ trang web
    def set_flow(self, on):
        with self._lock:
            armed = bool(self._status.get("armed"))
            if not on and armed and not self.allow_flow_off_when_armed:
                return False, "Đang ARM: không cho tắt optical flow (web_control.allow_flow_off_when_armed)"
            if self.flow_on != bool(on):
                self.flow_on = bool(on)
                self.flow_changed = True
        return True, "Optical flow: BẬT" if on else "Optical flow: TẮT (Pi ngừng gửi flow + vị trí cho Pixhawk)"

    def request_shutdown(self):
        with self._lock:
            armed = bool(self._status.get("armed"))
            flying = bool(self._status.get("flying"))
            if (armed or flying) and not self.allow_shutdown_when_armed:
                why = "Pixhawk đang ARM" if armed else "drone đang bay (log bay đang ghi)"
                return False, f"KHÔNG tắt nguồn: {why}. Hạ cánh + DISARM trước."
            self.shutdown_requested = True
        return True, "Đang lưu log và tắt nguồn Pi... Đợi đèn xanh trên Pi tắt hẳn (~15 s) rồi mới rút nguồn."
