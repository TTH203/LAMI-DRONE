"""
test_lidar.py - Test LiDAR doc lap (khong can chay main.py)

Ho tro giao thuc Benewake TFmini / TFmini-S / TFmini Plus / TF-Luna / TF02 (UART):
  Frame 9 byte: 0x59 0x59 | Dist_L Dist_H | Str_L Str_H | Temp_L Temp_H | Checksum
  Khoang cach (cm) = Dist_L + Dist_H*256

Cach dung:
  python test_lidar.py --list                       # Liet ke cac cong Serial
  python test_lidar.py --port COM3                  # Windows
  python test_lidar.py --port /dev/ttyUSB0          # Linux / Jetson / Pi
  python test_lidar.py --port COM3 --raw            # Chi in byte tho (debug day/baud)
  python test_lidar.py --port COM3 --scan-baud      # Thu nhieu baudrate
  python test_lidar.py --config config.yaml         # Lay port/baud tu config.yaml

Yeu cau: pip install pyserial  (va pyyaml neu dung --config)
"""
import argparse
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    if "--fit" not in sys.argv:   # --fit chi tinh toan, khong can pyserial
        print("[LOI] Chua cai pyserial. Chay: pip install pyserial")
        sys.exit(1)

HEADER = 0x59
FRAME_LEN = 9
COMMON_BAUDS = [115200, 9600, 19200, 38400, 57600, 230400, 256000, 460800, 921600]


def safe_read(s, n, stats):
    """Doc Serial, bo qua loi 'readiness but returned no data' (co tien trinh khac doc chung cong)."""
    try:
        return s.read(n)
    except serial.SerialException as e:
        stats["err"] = stats.get("err", 0) + 1
        if stats["err"] == 1:
            print(f"[!] {e}")
            print("    -> Co chuong trinh khac DANG DOC CHUNG cong nay. Kiem tra:")
            print(f"       sudo fuser -v {s.port}")
            print("       ps aux | grep -E 'main.py|test_lidar|getty'")
            print("       cat /proc/cmdline   (khong duoc co console=serial0 / console=ttyS0)")
        time.sleep(0.002)
        return b""


def list_ports():
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("[!] Khong tim thay cong Serial nao. Kiem tra cap USB-UART / driver (CH340, CP210x, FTDI).")
        return
    print("Cac cong Serial hien co:")
    for p in ports:
        print(f"  {p.device:<20} {p.description}  [{p.hwid}]")


def open_port(port, baud):
    try:
        return serial.Serial(port, baud, timeout=0.1)
    except serial.SerialException as e:
        msg = str(e)
        print(f"[LOI] Khong mo duoc cong {port}: {msg}")
        if "Permission" in msg or "Access is denied" in msg:
            print("  -> Linux: sudo usermod -aG dialout $USER (roi dang xuat/dang nhap lai)")
            print("  -> Windows: dong cac chuong trinh khac dang dung cong nay (Arduino IDE, main.py...)")
        else:
            print("  -> Kiem tra lai ten cong bang: python test_lidar.py --list")
        sys.exit(1)


def raw_mode(port, baud, seconds):
    s = open_port(port, baud)
    print(f"[RAW] {port} @ {baud} trong {seconds}s. Tim chuoi '59 59' de xac nhan dung giao thuc.\n")
    t0 = time.monotonic()
    total = 0
    stats = {}
    while time.monotonic() - t0 < seconds:
        b = safe_read(s, 64, stats)
        if b:
            total += len(b)
            print(b.hex(" "))
    s.close()
    print(f"\nTong so byte nhan duoc: {total}")
    if total == 0:
        print("[!] KHONG CO DU LIEU: sai cong, dao day TX/RX, thieu GND chung, hoac LiDAR chua cap nguon / dang o che do I2C.")


class TFParser:
    """Tach frame 0x59 0x59 tu dong byte, kiem tra checksum."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_checksum = 0

    def feed(self, data):
        self.buf.extend(data)
        frames = []
        while len(self.buf) >= FRAME_LEN:
            if self.buf[0] != HEADER or self.buf[1] != HEADER:
                del self.buf[0]
                continue
            f = self.buf[:FRAME_LEN]
            if (sum(f[:8]) & 0xFF) != f[8]:
                self.bad_checksum += 1
                del self.buf[0]
                continue
            dist_cm = f[2] | (f[3] << 8)
            strength = f[4] | (f[5] << 8)
            temp_c = (f[6] | (f[7] << 8)) / 8.0 - 256.0
            frames.append((dist_cm, strength, temp_c))
            del self.buf[:FRAME_LEN]
        return frames


def scan_baud(port, seconds_each=1.5):
    print(f"[SCAN] Thu cac baudrate tren {port}...\n")
    found = None
    for baud in COMMON_BAUDS:
        s = open_port(port, baud)
        s.reset_input_buffer()
        p = TFParser()
        stats = {}
        n_bytes = n_frames = 0
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds_each:
            b = safe_read(s, 256, stats)
            n_bytes += len(b)
            n_frames += len(p.feed(b))
        s.close()
        tag = "  <-- HOP LE" if n_frames > 0 else ""
        print(f"  {baud:>7}: {n_bytes:>5} byte, {n_frames:>4} frame dung, {p.bad_checksum:>4} loi checksum{tag}")
        if n_frames > 0 and found is None:
            found = baud
    print()
    if found:
        print(f"=> Baudrate dung: {found}. Dat trong config.yaml: lidar.baudrate: {found}")
    else:
        print("=> Khong baudrate nao cho frame hop le. Thu --raw de xem byte tho; co the LiDAR khong phai dong TF.")


def fit_calibration(text):
    """Hoi quy tuyen tinh z_that = scale * z_do + offset tu cac cap 'thuoc:lidar'."""
    pairs = []
    for item in text.split(","):
        a, b = item.split(":")
        pairs.append((float(a), float(b)))
    n = len(pairs)
    if n == 1:
        t, m = pairs[0]
        print(f"1 cap do -> chi tinh offset: offset_m: {t - m:.4f}   scale: 1.0")
        return
    mx = sum(m for _, m in pairs) / n
    my = sum(t for t, _ in pairs) / n
    sxx = sum((m - mx) ** 2 for _, m in pairs)
    sxy = sum((m - mx) * (t - my) for t, m in pairs)
    scale = sxy / sxx if sxx > 0 else 1.0
    offset = my - scale * mx
    print("thuoc(m)  lidar(m)  sau_hieu_chinh(m)  sai_so(cm)")
    for t, m in pairs:
        z = scale * m + offset
        print(f"{t:8.3f}  {m:8.3f}  {z:17.3f}  {100 * (z - t):+9.1f}")
    print(f"\nDat vao config.yaml (muc lidar):\n  offset_m: {offset:.4f}\n  scale: {scale:.4f}")


def measure_mode(port, baud, seconds, min_m, max_m, max_age_ms, offset=0.0, scale=1.0):
    s = open_port(port, baud)
    s.reset_input_buffer()
    p = TFParser()
    stats = {}
    print(f"[DO] {port} @ {baud} | khoang hop le {min_m}-{max_m} m | max_data_age {max_age_ms} ms")
    print(f"     Chay {seconds}s (Ctrl+C de dung som)\n")
    print(f"{'t(s)':>7} {'dist(m)':>8} {'strength':>9} {'temp(C)':>8} {'gap(ms)':>8}  trang thai")

    t_start = time.monotonic()
    t_last = None
    n_ok = n_out = n_weak = 0
    gaps = []
    dists = []
    last_print = 0.0
    try:
        while time.monotonic() - t_start < seconds:
            data = safe_read(s, 256, stats)
            t_rx = time.monotonic()
            for dist_cm, strength, temp in p.feed(data):
                z = scale * (dist_cm / 100.0) + offset
                gap = (t_rx - t_last) * 1000.0 if t_last else 0.0
                t_last = t_rx
                if t_rx - t_start > 0.2:
                    gaps.append(gap)

                if strength < 100 or strength == 65535:
                    status = "YEU/BAO HOA (strength)"
                    n_weak += 1
                elif not (min_m <= z <= max_m):
                    status = "NGOAI KHOANG min/max"
                    n_out += 1
                else:
                    status = "OK"
                    n_ok += 1
                    dists.append(z)

                # In toi da ~10 dong/giay cho de doc
                if t_rx - last_print >= 0.1:
                    last_print = t_rx
                    print(f"{t_rx - t_start:7.2f} {z:8.3f} {strength:9d} {temp:8.1f} {gap:8.1f}  {status}")

            # Canh bao khi khong co du lieu moi qua lau
            if t_last and (time.monotonic() - t_last) * 1000.0 > max_age_ms * 4:
                print(f"[!] Khong co frame moi {((time.monotonic() - t_last) * 1000):.0f} ms")
                t_last = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        s.close()

    total = n_ok + n_out + n_weak
    elapsed = time.monotonic() - t_start
    print("\n========== KET QUA ==========")
    print(f"Tong frame hop le     : {total}  ({total / elapsed:.1f} Hz)")
    print(f"  OK                  : {n_ok}")
    print(f"  Ngoai khoang min/max: {n_out}")
    print(f"  Tin hieu yeu        : {n_weak}")
    print(f"Loi checksum          : {p.bad_checksum}")
    print(f"Loi doc chung cong    : {stats.get('err', 0)}"
          + ("  <-- CO TIEN TRINH KHAC DANG DOC CONG NAY" if stats.get("err") else ""))
    if dists:
        dists.sort()
        print(f"Khoang cach (m)       : min {dists[0]:.3f} | median {dists[len(dists) // 2]:.3f} | max {dists[-1]:.3f}")
    if gaps:
        gaps.sort()
        p95 = gaps[int(len(gaps) * 0.95)]
        print(f"Khoang cach giua frame: median {gaps[len(gaps) // 2]:.1f} ms | p95 {p95:.1f} ms | max {gaps[-1]:.1f} ms")
        if p95 > max_age_ms:
            print(f"[!] p95 gap ({p95:.0f} ms) > max_data_age_ms ({max_age_ms:.0f} ms)"
                  f" -> main.py se bao du lieu cu. Tang max_data_age_ms hoac tang tan so LiDAR.")

    print("\n---------- CHAN DOAN ----------")
    if total == 0 and p.bad_checksum == 0:
        print("Khong nhan duoc frame nao -> chay lai voi --raw de xem co byte nao khong, hoac --scan-baud.")
    elif total == 0:
        print("Co du lieu nhung toan loi checksum -> sai baudrate. Chay --scan-baud.")
    elif n_ok == 0:
        print("LiDAR hoat dong nhung moi gia tri deu bi loai -> kiem tra min_dist_m/max_dist_m, huong dat LiDAR, be mat do.")
    else:
        print("LiDAR hoat dong tot. Neu main.py van khong nhan, loi nam o core/lidar_reader.py"
              " (cach parse frame hoac dong bo moc thoi gian t_mono voi camera).")


def main():
    ap = argparse.ArgumentParser(description="Test LiDAR doc lap")
    ap.add_argument("--list", action="store_true", help="Liet ke cong Serial")
    ap.add_argument("--port", help="Cong Serial, vd COM3 hoac /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--config", help="Doc port/baud/min/max/max_age tu config.yaml")
    ap.add_argument("--raw", action="store_true", help="In byte tho")
    ap.add_argument("--scan-baud", action="store_true", help="Thu nhieu baudrate")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--min", type=float, default=0.1, dest="min_m")
    ap.add_argument("--max", type=float, default=10.0, dest="max_m")
    ap.add_argument("--max-age", type=float, default=50.0, dest="max_age_ms")
    ap.add_argument("--offset", type=float, default=0.0, help="Hieu chinh: z = scale*z_do + offset (m)")
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--fit", help='Tinh he so hieu chinh tu cac cap "thuoc:lidar", vd "0.5:0.47,1.0:0.97,1.5:1.48"')
    args = ap.parse_args()

    if args.config:
        import yaml
        with open(args.config, "r", encoding="utf-8") as f:
            lc = yaml.safe_load(f)["lidar"]
        args.port = args.port or lc.get("port")
        args.baud = lc.get("baudrate", args.baud)
        args.min_m = lc.get("min_dist_m", args.min_m)
        args.max_m = lc.get("max_dist_m", args.max_m)
        args.max_age_ms = lc.get("max_data_age_ms", args.max_age_ms)
        args.offset = lc.get("offset_m", args.offset)
        args.scale = lc.get("scale", args.scale)

    if args.fit:
        fit_calibration(args.fit)
        return

    if args.list or not args.port:
        list_ports()
        if not args.port:
            print("\nChi dinh cong bang --port, vd: python test_lidar.py --port COM3")
        return

    if args.offset or args.scale != 1.0:
        print(f"[HIEU CHINH] z = {args.scale} * z_do + {args.offset} m")

    if args.raw:
        raw_mode(args.port, args.baud, args.seconds)
    elif args.scan_baud:
        scan_baud(args.port)
    else:
        measure_mode(args.port, args.baud, args.seconds, args.min_m, args.max_m, args.max_age_ms,
                     args.offset, args.scale)


if __name__ == "__main__":
    main()
