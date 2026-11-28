"""Xem liveview optical flow qua trình duyệt (MJPEG) - dùng được cả khi main.py chạy nền (systemd, không màn hình).

Mở trên laptop/điện thoại cùng mạng Wi-Fi với Pi:  http://<ip-cua-pi>:8080
  /            trang xem 2 khung: HUD camera + quỹ đạo XYZ
  /video.mjpg  luồng HUD camera
  /traj.mjpg   luồng quỹ đạo XYZ
  /snapshot.jpg  1 ảnh HUD

Chỉ nén JPEG khi có người đang xem -> không tốn CPU khi bay không ai mở trang.
Chỉ dùng thư viện chuẩn Python + OpenCV.
"""
import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

_PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>UAV Optical Flow - Liveview</title>
<style>body{margin:0;background:#111;color:#ddd;font-family:sans-serif}
h1{font-size:16px;margin:8px 12px}.row{display:flex;flex-wrap:wrap;gap:8px;padding:0 8px}
img{max-width:100%;height:auto;background:#000;border:1px solid #333}
p{font-size:12px;margin:6px 12px;color:#999}
.bar{display:flex;flex-wrap:wrap;gap:8px;align-items:center;padding:6px 12px}
button{font-size:15px;padding:10px 16px;border:0;border-radius:6px;color:#fff;cursor:pointer}
.on{background:#1e8e3e}.off{background:#666}.pw{background:#c5221f}
#st{font-family:monospace;font-size:13px;white-space:pre-wrap;margin:4px 12px;color:#cfc}
#msg{margin:4px 12px;font-size:14px;color:#fd6}
#warn div{margin:4px 12px;padding:8px 10px;border-radius:6px;background:#5c1a1a;color:#ffd7d7;font-size:14px}
#warn div.pa{background:#4a3b00;color:#ffe9a8}</style></head><body>
<h1>UAV Optical Flow - Liveview</h1>
<div class="bar">
 <button id="bflow" class="off" onclick="toggleFlow()">Optical flow: ...</button>
 <button class="pw" onclick="powerOff()">TẮT NGUỒN PI</button>
</div>
<div id="msg"></div><div id="warn"></div><div id="st">Đang lấy trạng thái...</div>
<div class="row"><img src="/video.mjpg" alt="HUD camera"><img src="/traj.mjpg" alt="Quy dao XYZ"></div>
<p>Hình được cập nhật theo display.ui_fps. Tắt trang khi bay để Pi không phải nén ảnh.
Tắt nguồn chỉ được khi đã hạ cánh và DISARM.</p>
<script>
var S={},TOK=localStorage.getItem('uavtok')||'';
function q(u,b){return fetch(u,{method:b?'POST':'GET',headers:{'X-Token':TOK}}).then(r=>r.json());}
function show(m){document.getElementById('msg').textContent=m;}
function need(){if(S.need_token&&!TOK){TOK=prompt('Mã điều khiển (web_control.token):')||'';localStorage.setItem('uavtok',TOK);}}
function refresh(){q('/status').then(s=>{S=s;var b=document.getElementById('bflow');
 b.textContent='Optical flow: '+(s.flow_on?'BẬT':'TẮT');b.className=s.flow_on?'on':'off';
 var f=x=>(x===null||x===undefined)?'-':x;
 document.getElementById('st').textContent=
 'Pixhawk: '+f(s.pixhawk)+'\\nARM: '+(s.armed?'CÓ':'KHÔNG')+' | Z: '+f(s.z)+' m | Trạng thái: '+f(s.reason)+
 '\\nKhóa XY: '+f(s.xy)+' | Log bay: '+(s.flying?'ĐANG GHI '+f(s.log):'dừng (chờ cất cánh)')+
 '\\nFPS: '+f(s.fps)+' | CPU: '+f(s.cpu)+' | vẽ web: '+f(s.ui_ms)+' ms'+
 '\\nPhiên bản: '+f(s.version)+
 (s.shutdown_requested?'\\n>>> ĐANG TẮT NGUỒN PI <<<':'');
 var w=document.getElementById('warn');w.textContent='';
 (s.problems||[]).forEach(function(t){var d=document.createElement('div');d.textContent='Pixhawk sai cấu hình: '+t;w.appendChild(d);});
 (s.prearm||[]).slice(-4).forEach(function(t){var d=document.createElement('div');d.className='pa';d.textContent='Pixhawk báo: '+t;w.appendChild(d);});}).catch(e=>{document.getElementById('st').textContent='Mất kết nối với Pi';});}
function toggleFlow(){need();var on=!S.flow_on;
 if(!on&&S.armed&&!confirm('Drone đang ARM. Tắt optical flow sẽ làm Pixhawk mất vị trí/vận tốc (LOITER không giữ được). Tiếp tục?'))return;
 q('/flow?on='+(on?1:0),1).then(r=>{show(r.msg);refresh();});}
function powerOff(){need();if(!confirm('Tắt nguồn Raspberry Pi?'))return;
 q('/shutdown',1).then(r=>{show(r.msg);refresh();});}
refresh();setInterval(refresh,1000);
</script>
</body></html>"""


class _Stream:
    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg = None
        self.seq = 0


class WebView:
    def __init__(self, port=8080, jpeg_quality=70, host="0.0.0.0", controls=None):
        self.controls = controls             # [WEB CONTROL] RuntimeControls (core/controls.py) hoặc None
        self.port = int(port)
        self.quality = int(jpeg_quality)
        self.streams = {"video": _Stream(), "traj": _Stream()}
        self._clients = 0
        self._lock = threading.Lock()
        self.server = None
        self.error = ""
        view = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.0"

            def log_message(self, *a):          # không in log mỗi request ra journal
                pass

            def do_GET(self):
                path = self.path.split("?")[0]
                if path in ("/", "/index.html"):
                    body = _PAGE.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif path in ("/video.mjpg", "/traj.mjpg"):
                    view._serve_mjpeg(self, "video" if path == "/video.mjpg" else "traj")
                elif path == "/snapshot.jpg":
                    view._serve_snapshot(self)
                elif path == "/status":
                    view._json(self, 200, view.controls.status() if view.controls else {})
                else:
                    self.send_error(404)

            # === [WEB CONTROL]: POST /flow?on=1|0 (bật/tắt optical flow), POST /shutdown (tắt nguồn Pi) ===
            def do_POST(self):
                path, _, qs = self.path.partition("?")
                c = view.controls
                if c is None:
                    return view._json(self, 404, {"ok": False, "msg": "Không bật điều khiển web"})
                if not c.check_token(self.headers.get("X-Token", "")):
                    return view._json(self, 403, {"ok": False, "msg": "Sai mã điều khiển (web_control.token)"})
                if path == "/flow":
                    on = "on=0" not in qs
                    ok, msg = c.set_flow(on)
                elif path == "/shutdown":
                    ok, msg = c.request_shutdown()
                else:
                    return view._json(self, 404, {"ok": False, "msg": "Không có lệnh này"})
                print(f"[WebControl] {self.client_address[0]} {path}: {msg}")
                view._json(self, 200, {"ok": ok, "msg": msg})

        try:
            self.server = ThreadingHTTPServer((host, self.port), Handler)
            self.server.daemon_threads = True
            threading.Thread(target=self.server.serve_forever, daemon=True).start()
        except OSError as e:
            self.error = f"Không mở được cổng {self.port}: {e}"
            self.server = None

    # ---------------------------------------------------------------- phía main.py
    @property
    def ok(self):
        return self.server is not None

    @property
    def has_clients(self):
        return self._clients > 0

    def publish(self, name, img):
        """Gửi 1 khung (ảnh BGR) cho luồng 'video' hoặc 'traj'. Bỏ qua nếu không ai xem."""
        if img is None or not self.has_clients:
            return
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        s = self.streams[name]
        with s.cond:
            s.jpeg = buf.tobytes()
            s.seq += 1
            s.cond.notify_all()

    def urls(self):
        ips = []
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("10.255.255.255", 1))      # không gửi gói nào, chỉ để biết IP mạng LAN
            ips.append(s.getsockname()[0])
            s.close()
        except OSError:
            pass
        host = socket.gethostname()
        out = [f"http://{ip}:{self.port}" for ip in ips]
        out.append(f"http://{host}.local:{self.port}")
        return out

    def close(self):
        if self.server is not None:
            self.server.shutdown()
            self.server.server_close()

    # ---------------------------------------------------------------- phía HTTP
    def _serve_mjpeg(self, h, name):
        s = self.streams[name]
        with self._lock:
            self._clients += 1
        try:
            h.send_response(200)
            h.send_header("Cache-Control", "no-cache, private")
            h.send_header("Pragma", "no-cache")
            h.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            h.end_headers()
            last = -1
            while True:
                with s.cond:
                    s.cond.wait_for(lambda: s.seq != last, timeout=2.0)
                    jpeg, last = s.jpeg, s.seq
                if jpeg is None:
                    continue
                h.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                h.wfile.write(f"Content-Length: {len(jpeg)}\r\n\r\n".encode())
                h.wfile.write(jpeg)
                h.wfile.write(b"\r\n")
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            with self._lock:
                self._clients -= 1

    @staticmethod
    def _json(h, code, obj):
        body = json.dumps(obj, ensure_ascii=False, default=str).encode("utf-8")
        h.send_response(code)
        h.send_header("Content-Type", "application/json; charset=utf-8")
        h.send_header("Cache-Control", "no-cache")
        h.send_header("Content-Length", str(len(body)))
        h.end_headers()
        h.wfile.write(body)

    def _serve_snapshot(self, h):
        s = self.streams["video"]
        with self._lock:
            self._clients += 1                      # để main.py nén 1 khung mới
        try:
            with s.cond:
                s.cond.wait_for(lambda: s.jpeg is not None, timeout=2.0)
                jpeg = s.jpeg
        finally:
            with self._lock:
                self._clients -= 1
        if jpeg is None:
            h.send_error(503, "Chưa có khung hình")
            return
        h.send_response(200)
        h.send_header("Content-Type", "image/jpeg")
        h.send_header("Content-Length", str(len(jpeg)))
        h.end_headers()
        h.wfile.write(jpeg)
