#!/usr/bin/env python3
"""
check_pipeline.py - Kiem tra TOAN BO chuoi truyen du lieu cua he thong, tung chang mot:

    Camera (CSI Camera Module 3 hoac USB) ──► Pi
    LiDAR ──► Pi (/dev/ttyAMA3)   HOAC   LiDAR ──► Pixhawk TELEM1 ──► Pi (DISTANCE_SENSOR)  [lidar.source]
    Pixhawk (TELEM2 ─ /dev/ttyAMA0) ──► Pi          (HEARTBEAT, ATTITUDE)
    Pi ──► Pixhawk                                    (Pixhawk tra COMMAND_ACK)
    Pi ──► Pixhawk ──► Mission Planner               (PI_TEST, PIPELINE TEST, khoang cach LiDAR)

Cach dung (tat main.py truoc, vi 2 chuong trinh khong mo chung 1 cong duoc):
    python3 check_pipeline.py                 # doc cong tu config.yaml
    python3 check_pipeline.py --seconds 30    # gui thu len Mission Planner lau hon
    python3 check_pipeline.py --no-camera     # bo qua camera
"""
import os
import sys
import time
import math
import argparse
import statistics
from collections import deque

import yaml

RED, GRN, YEL, CYN, RST = "\033[91m", "\033[92m", "\033[93m", "\033[96m", "\033[0m"
results = []      # (chang, ok, chi tiet)


def ok(stage, detail):
    results.append((stage, True, detail))
    print(f"  {GRN}[OK]{RST} {detail}")


def fail(stage, detail, hints=()):
    results.append((stage, False, detail))
    print(f"  {RED}[LOI]{RST} {detail}")
    for h in hints:
        print(f"        -> {h}")


def warn(msg):
    print(f"  {YEL}[!]{RST} {msg}")


# ---------------------------------------------------------------- 1. Camera
def check_camera(cfg):
    import cv2
    from core.camera_reader import _open_capture, apply_v4l2_controls
    from core.camera_reader import is_picam_source, picam_available
    stage = "Camera -> Pi"
    c = cfg["camera"]
    src = str(c.get("source", c.get("cam", "0"))).strip()
    if src.lower() == "auto":
        src = "picam" if picam_available() else "0"
    if is_picam_source(src):
        return check_picam(cfg, stage)
    print(f"\n{CYN}1) {stage} (USB){RST}")
    if not src.isdigit():
        warn(f"camera.cam = '{src}' khong phai camera USB -> bo qua")
        return
    if sys.platform.startswith("linux") and not os.path.exists(f"/dev/video{src}"):
        fail(stage, f"Khong co /dev/video{src}",
             ["ls /dev/video*  (camera USB co duoc nhan khong?)", "Rut/cam lai camera, thu cong USB khac"])
        return
    cap = _open_capture(int(src))
    if c.get("fourcc"):
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*c["fourcc"]))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, c.get("width", 640))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, c.get("height", 360))
    cap.set(cv2.CAP_PROP_FPS, c.get("fps", 30))
    if not cap.isOpened():
        fail(stage, f"Khong mo duoc camera {src}",
             ["Co chuong trinh khac dang dung camera (main.py, Cheese...)? Tat no di",
              "sudo usermod -aG video $USER"])
        return
    apply_v4l2_controls(int(src), c.get("v4l2_controls", {}))
    for _ in range(5):
        cap.read()
    n, t0, shape = 0, time.monotonic(), None
    while time.monotonic() - t0 < 3.0:
        r, f = cap.read()
        if r:
            n += 1
            shape = f.shape
    cap.release()
    fps = n / (time.monotonic() - t0)
    if not n:
        fail(stage, "Mo duoc camera nhung khong doc duoc khung hinh nao")
    elif fps < 20:
        ok(stage, f"{shape[1]}x{shape[0]} @ {fps:.1f} fps")
        warn("Duoi 20 fps: phong toi -> dat camera.exposure: 150 trong config.yaml, hoac bat them den")
    else:
        ok(stage, f"{shape[1]}x{shape[0]} @ {fps:.1f} fps")


def check_picam(cfg, stage):
    """Camera Module 3 (CSI) qua Picamera2: doc thu 3 s, do FPS va do sang."""
    print(f"\n{CYN}1) {stage} (CSI - Camera Module 3, Picamera2){RST}")
    c = cfg["camera"]
    try:
        from picamera2 import Picamera2
    except ImportError:
        fail(stage, "Chua cai Picamera2",
             ["sudo apt install -y python3-picamera2",
              "Neu dung venv: tao lai voi  python3 -m venv --system-site-packages venv"])
        return
    try:
        n_cam = len(Picamera2.global_camera_info())
    except Exception as e:
        n_cam = 0
        warn(f"Loi libcamera: {e}")
    if n_cam == 0:
        fail(stage, "Khong thay camera CSI nao",
             ["rpicam-hello --list-cameras   (phai thay 'imx708')",
              "Kiem tra cap: mat kim loai cap huong dung, cam chat 2 dau, dung cap 15 pin cho Pi 4",
              "/boot/firmware/config.txt can co camera_auto_detect=1 (hoac dtoverlay=imx708)",
              "Tat chuong trinh khac dang dung camera (main.py / dich vu uav-optical-flow, rpicam-*)"])
        return
    from core.camera_reader import LiveSource
    cam = LiveSource("picam", int(c.get("width", 640)), int(c.get("height", 360)), int(c.get("fps", 30)),
                     picam=c.get("picam"))
    n, shape, bright, t_end = 0, None, [], time.monotonic() + 6.0
    t0 = None
    while time.monotonic() < t_end:
        r, f = cam.read()
        if r:
            if t0 is None:                       # bo qua thoi gian khoi dong camera / AE
                t0 = time.monotonic()
                t_end = t0 + 3.0
                continue
            n += 1
            shape = f.shape
            bright.append(float(f.mean()))
    cam.release()
    if not n:
        fail(stage, "Mo duoc camera CSI nhung khong doc duoc khung hinh nao",
             ["Chay thu: rpicam-hello -t 5000", "Xem them loi [PiCam] o tren"])
        return
    fps = n / (time.monotonic() - t0)
    b = statistics.mean(bright)
    ok(stage, f"Camera Module 3: {shape[1]}x{shape[0]} @ {fps:.1f} fps, do sang TB {b:.0f}/255")
    if fps < 0.8 * float(c.get("fps", 30)):
        warn("FPS thap: Pi qua tai? Tat cua so HUD (display.show_video: false) hoac giam width/height")
    if b < 20:
        warn("Anh qua toi: bat them den, hoac bo exposure_us co dinh (dat \"auto\")")
    elif b > 235:
        warn("Anh qua chay sang: giam camera.picam.exposure_us hoac dat \"auto\"")


# ---------------------------------------------------------------- 2. LiDAR
def open_lidar(cfg):
    stage = "LiDAR -> Pi"
    L = cfg["lidar"]
    if str(L.get("source", "uart")).lower() == "pixhawk":
        print(f"\n{CYN}2) LiDAR -> Pixhawk (TELEM1) -> Pi: kiem tra o buoc 3b (qua MAVLink){RST}")
        return None, None
    import serial
    from core.lidar_reader import TFParser, diagnose_port_conflict
    port, baud = str(L.get("port", "/dev/ttyAMA3")), int(L.get("baudrate", 115200))
    print(f"\n{CYN}2) {stage} ({port} @ {baud}){RST}")
    if L.get("mock", False):
        warn("lidar.mock = true trong config.yaml -> main.py dang dung LiDAR GIA LAP. Doi thanh false de dung that")
    for w in diagnose_port_conflict(port):
        warn(w)
    if not os.path.exists(port):
        fail(stage, f"Khong co {port}",
             ["Them 'dtoverlay=uart3' vao /boot/firmware/config.txt roi reboot", "ls /dev/ttyAMA*"])
        return None, None
    try:
        ser = serial.Serial(port, baud, timeout=0.05)
    except Exception as e:
        fail(stage, f"Khong mo duoc {port}: {e}", ["sudo usermod -aG dialout $USER (dang xuat/dang nhap lai)"])
        return None, None
    p = TFParser()
    good, weak, dists, nbytes, errs = 0, 0, [], 0, 0
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:
        try:
            b = ser.read(256)
        except Exception:
            errs += 1
            time.sleep(0.002)
            continue
        nbytes += len(b)
        for f in p.feed(b):
            if f["valid"]:
                good += 1
                dists.append(f["dist_m"])
            else:
                weak += 1
    dt = time.monotonic() - t0
    if good:
        med = statistics.median(dists)
        ok(stage, f"{good / dt:.0f} Hz, khoang cach median {med:.2f} m (chua hieu chinh)"
                  + (f", {weak} goi tin hieu yeu" if weak else ""))
    elif weak:
        fail(stage, f"Chi nhan goi tin hieu YEU ({weak} goi)",
             ["LiDAR qua gan (< 0.2 m), be mat den/bong, hoac bi che"])
    elif nbytes:
        fail(stage, f"Co {nbytes} byte nhung khong co goi TF hop le ({p.n_bad_checksum} loi checksum)",
             ["Sai baudrate -> python3 test_lidar.py --port " + port + " --scan-baud"])
    else:
        fail(stage, "Khong nhan duoc byte nao",
             ["Day: TX LiDAR -> chan 29 (GPIO5 RX), RX LiDAR -> chan 7 (GPIO4 TX), GND chung, 5V",
              "TF-Luna: chan 5 phai THA NOI (noi GND la che do I2C)"])
    if errs:
        warn(f"{errs} lan doc loi 'multiple access' -> co chuong trinh khac dang doc {port}")
    return ser, p


# ---------------------------------------------------------------- 3+4. Pixhawk
def check_pixhawk(cfg):
    from core.attitude_reader import AttitudeReader
    from core.lidar_reader import diagnose_port_conflict
    A = cfg.get("attitude", {}) or {}
    conn, baud = str(A.get("connection", "/dev/ttyAMA0")), int(A.get("baudrate", 115200))
    print(f"\n{CYN}3) Pixhawk -> Pi ({conn} @ {baud}, cong TELEM2 tren Pixhawk){RST}")
    if not conn.startswith("udp:"):
        for w in diagnose_port_conflict(conn):
            warn(w)
        if not os.path.exists(conn):
            fail("Pixhawk -> Pi", f"Khong co {conn}", ["Can dtoverlay=disable-bt trong /boot/firmware/config.txt"])
            return None
    L = cfg.get("lidar", {}) or {}
    via_px = str(L.get("source", "uart")).lower() == "pixhawk"
    att = AttitudeReader(connection=conn, baudrate=baud, rate_hz=A.get("rate_hz", 50),
                         distance_rate_hz=float(L.get("pixhawk_rate_hz", 30)) if via_px else 0)
    att.lidar_samples = deque(maxlen=400)       # (t, dist_m, orientation, quality)
    att.lidar_via_pixhawk = via_px
    if via_px:
        att.add_distance_listener(lambda t, d, mn, mx, o, q: att.lidar_samples.append((time.monotonic(), d, o, q, mn, mx)))
    att.start()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 6 and att.target is None:
        time.sleep(0.1)
    if att.target is None:
        fail("Pixhawk -> Pi", "6 s khong nhan duoc goi MAVLink nao tu Pixhawk",
             [f"Day: TX Pixhawk TELEM2 -> chan 10 (GPIO15 RX) cua Pi, RX TELEM2 -> chan 8 (GPIO14 TX), GND chung",
              "Pixhawk: SERIAL2_PROTOCOL = 2, SERIAL2_BAUD = 115 (115200) - dung bang file pixhawk_telem2.param",
              f"Neu dung baud khac: sua attitude.baudrate trong config.yaml cho khop SERIAL2_BAUD"])
        att.running = False
        return None
    # cho HEARTBEAT + do tan so ATTITUDE
    while time.monotonic() - t0 < 6 and att.hb_info is None:
        time.sleep(0.1)
    if att.hb_info:
        t, ap, armed, mode = att.hb_info
        ok("Pixhawk -> Pi", f"HEARTBEAT: {t}, {ap}, {'ARMED' if armed else 'DISARMED'}, che do {mode} "
                            f"(sysid {att.target[0]})")
    else:
        warn("Nhan duoc ATTITUDE nhung chua thay HEARTBEAT")
        ok("Pixhawk -> Pi", f"Co du lieu tu Pixhawk (sysid {att.target[0]})")

    print(f"\n{CYN}4) Pi -> Pixhawk (Pi gui lenh, Pixhawk tra loi){RST}")
    t1 = time.monotonic()
    while time.monotonic() - t1 < 7 and not att.tx_confirmed:
        time.sleep(0.1)
    time.sleep(1.5)                        # cho tan so ATTITUDE on dinh sau khi Pixhawk nhan lenh
    if att.tx_confirmed:
        ok("Pi -> Pixhawk", f"Pixhawk da tra COMMAND_ACK cho lenh cua Pi; ATTITUDE nhan {att.att_hz:.0f} Hz")
        if att.att_hz < 10:
            warn("ATTITUDE < 10 Hz: bu nghieng LiDAR kem chinh xac (TELEM2 qua tai hoac Pixhawk bo qua yeu cau)")
    else:
        fail("Pi -> Pixhawk", "Pixhawk KHONG tra loi lenh cua Pi",
             ["Day TX cua Pi (chan 8, GPIO14) chua noi vao RX cua TELEM2 / long day",
              "SERIAL2_OPTIONS phai = 0"])
    if via_px:
        check_lidar_via_pixhawk(att, L)
    return att


def check_lidar_via_pixhawk(att, L):
    """LiDAR cam vao Pixhawk (TELEM1): Pixhawk co gui DISTANCE_SENSOR ve Pi khong?"""
    stage = "LiDAR -> Pixhawk -> Pi"
    want = L.get("pixhawk_orientation", 25)
    print(f"\n{CYN}3b) {stage} (goi DISTANCE_SENSOR tren TELEM2){RST}")
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0 and len(att.lidar_samples) < 20:
        time.sleep(0.1)
    smp = list(att.lidar_samples)
    if not smp:
        fail(stage, "Pixhawk khong gui do cao LiDAR nao ve Pi",
             ["Mission Planner -> tab Status: 'rangefinder1' co so khong? Khong co = Pixhawk chua doc duoc LiDAR:",
              "  Day: TX LiDAR -> RX TELEM1, RX LiDAR -> TX TELEM1, GND, 5V (TF-Luna chan 5 tha noi = UART)",
              "  Nap pixhawk_lidar_telem1.param (SERIAL1_PROTOCOL 9, SERIAL1_BAUD 115, RNGFND1_TYPE 20, "
              "RNGFND1_ORIENT 25) roi REBOOT Pixhawk",
              "  Khong co so voi RNGFND1_TYPE = 20 -> thu 27 (firmware ArduPilot moi dung 27 cho TF-Luna)",
              "rangefinder1 co so nhung Pi khong nhan: Pixhawk chua chap nhan SET_MESSAGE_INTERVAL -> dat SR2_EXTRA3 = 10"])
        return
    ori = sorted({o for _, _, o, _, _, _ in smp})
    good = [d for _, d, o, q, _, _ in smp if (want is None or o == want) and q != 1]
    span = max(smp[-1][0] - smp[0][0], 1e-3)
    hz = (len(smp) - 1) / span if len(smp) > 1 else 0.0
    mn, mx = smp[-1][4], smp[-1][5]
    if want is not None and want not in ori:
        fail(stage, f"Nhan duoc DISTANCE_SENSOR huong {ori}, nhung can huong {want} (xuong duoi)",
             ["Mission Planner: dat RNGFND1_ORIENT = 25 roi reboot Pixhawk",
              "Hoac sua lidar.pixhawk_orientation trong config.yaml"])
        return
    if not good:
        fail(stage, "Chi nhan goi tin hieu YEU / khong hop le", ["LiDAR bi che, qua gan, hoac be mat den/bong"])
        return
    med = statistics.median(good)
    ok(stage, f"{hz:.0f} Hz, do cao median {med:.2f} m (Pixhawk gioi han {mn:.2f}-{mx:.2f} m)")
    if hz < 10:
        warn("Duoi 10 Hz: dong bo voi camera kem -> kiem tra Pixhawk co chap nhan SET_MESSAGE_INTERVAL, "
             "hoac dat SR2_EXTRA3 = 20")
    if med <= mn + 0.01:
        warn("Do cao bang gioi han duoi RNGFND1_MIN: LiDAR qua gan mat dat hoac bi che")


# ---------------------------------------------------------------- 5. Mission Planner
def send_test(att, cfg, lidar_ser, lidar_parser, seconds):
    from core.mavlink_sender import MavlinkSender, SEV_INFO
    stage = "Pi -> Pixhawk -> Mission Planner"
    print(f"\n{CYN}5) {stage} - gui thu trong {seconds:.0f} s{RST}")
    print(f"  {YEL}Tren Mission Planner (ket noi Pixhawk qua USB hoac radio, KHONG qua /dev/ttyAMA0 cua Pi):{RST}")
    print("   a) Tab Messages (duoi HUD): dong 'PIPELINE TEST n'")
    print("   b) Ctrl+F -> MAVLink Inspector: Vehicle 1 -> Comp 191 -> NAMED_VALUE_FLOAT (PI_TEST tang dan)")
    print("   c) Tab Quick: nhap dup 1 o -> chon 'MAV_PI_TEST' / 'MAV_OF_Z'. Neu khong thay: chon component")
    print("      '1-191' o o chon ngay duoi nut Connect (Mission Planner xu ly tung component rieng)")
    print("   d) Tab Status -> 'rangefinder1' thay doi theo LiDAR (RNGFND1_TYPE = 10, hoac LiDAR cam vao Pixhawk)\n")
    L = cfg["lidar"]
    via_px = getattr(att, "lidar_via_pixhawk", False)
    sender = MavlinkSender(att, {"enabled": True, "compid": 191, "statustext": True},
                           L.get("min_dist_m", 0.1), L.get("max_dist_m", 10.0))
    offset, scale = float(L.get("offset_m", 0.0)), float(L.get("scale", 1.0))
    n = 0
    z_last = math.nan
    t_end = time.monotonic() + seconds
    t_slow = t_ds = 0.0
    while time.monotonic() < t_end:
        now = time.monotonic()
        if lidar_ser is not None:
            try:
                for f in lidar_parser.feed(lidar_ser.read(lidar_ser.in_waiting or 1)):
                    if f["valid"]:
                        z_last = scale * f["dist_m"] + offset
            except Exception:
                pass
        if via_px and att.lidar_samples:
            z_last = scale * att.lidar_samples[-1][1] + offset
        if not via_px and math.isfinite(z_last) and now - t_ds >= 0.05:   # DISTANCE_SENSOR 20 Hz
            t_ds = now
            sender.distance(z_last)
        if now - t_slow >= 0.5:                                     # 2 Hz
            t_slow = now
            n += 1
            sender.heartbeat()
            sender.named_float("PI_TEST", float(n))
            if math.isfinite(z_last):
                sender.named_float("OF_Z", z_last * 100.0)
            if n % 2 == 1:
                k = n // 2 + 1
                sender.text(f"PIPELINE TEST {k}", SEV_INFO, key=f"pt{k}", min_interval_s=0)
            print(f"\r  Da gui: {sender.n_packets} goi (PI_TEST = {n}"
                  + (f", LiDAR = {z_last:.2f} m" if math.isfinite(z_last) else "") + ")   ", end="", flush=True)
        time.sleep(0.005)
    print()
    if not att.tx_confirmed:
        fail(stage, f"Pi da ghi {sender.n_packets} goi ra cong nhung Pixhawk KHONG xac nhan nhan duoc (xem buoc 4)",
             ["Mission Planner se khong thay gi cho den khi sua xong buoc 4 (day TX cua Pi -> RX TELEM2)"])
    elif sender.n_packets and att.send_ok_ratio() > 0.95:
        ok(stage, f"Pi da gui {sender.n_packets} goi vao Pixhawk -> xem Mission Planner de xac nhan chang cuoi")
    else:
        fail(stage, f"Gui loi ({att.n_send_err} loi ghi cong)", ["Cong Pixhawk bi ngat trong luc gui?"])


def main():
    ap = argparse.ArgumentParser(description="Kiem tra toan bo chuoi du lieu Camera/LiDAR -> Pi -> Pixhawk -> MP")
    ap.add_argument("--config", default="config.yaml")
    ap.add_argument("--seconds", type=float, default=20.0, help="Thoi gian gui thu len Mission Planner")
    ap.add_argument("--no-camera", action="store_true")
    args = ap.parse_args()
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    with open(args.config, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    print(f"{CYN}=== KIEM TRA CHUOI DU LIEU: Camera/LiDAR -> Pi -> Pixhawk -> Mission Planner ==={RST}")
    try:
        import serial  # noqa: F401
    except ImportError:
        print(f"{RED}Chua cai pyserial: pip install pyserial{RST}")
        sys.exit(1)

    if not args.no_camera:
        try:
            check_camera(cfg)
        except Exception as e:
            fail("Camera -> Pi", f"Loi: {e}")
    lidar_ser, lidar_parser = open_lidar(cfg)
    att = check_pixhawk(cfg)
    if att is not None:
        send_test(att, cfg, lidar_ser, lidar_parser, args.seconds)
        att.running = False
    if lidar_ser is not None:
        lidar_ser.close()

    print(f"\n{CYN}=== TONG KET ==={RST}")
    for stage, good, detail in results:
        print(f"  {GRN + 'OK ' if good else RED + 'LOI'}{RST}  {stage:<34} {detail}")
    if all(g for _, g, _ in results) and results:
        print(f"\n{GRN}Tat ca chang phia Pi deu OK.{RST} Chang cuoi (Pixhawk -> Mission Planner): kiem tra muc 5a-5d.")
        print("Neu Mission Planner van khong hien gi: SERIAL2_OPTIONS = 0 tren Pixhawk, va Mission Planner phai")
        print("ket noi Pixhawk qua USB / radio (khong mo /dev/ttyAMA0 tren Pi).")
    sys.exit(0 if all(g for _, g, _ in results) else 1)


if __name__ == "__main__":
    main()
