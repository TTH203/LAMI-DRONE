#!/usr/bin/env python3
"""
check_pixhawk.py - Kiem tra ket noi Pixhawk <-> Raspberry Pi qua TELEMETRY (UART, MAVLink)

Cach dung:
  python3 check_pixhawk.py                          # Tu do cong + baudrate
  python3 check_pixhawk.py --port /dev/ttyAMA0      # Chi dinh cong, tu do baudrate
  python3 check_pixhawk.py --port /dev/ttyAMA0 --baud 921600 --seconds 15

Kiem tra:
  1. Cong UART co bi chuong trinh khac dung chung khong (pixhawk_logger, getty...)
  2. Co byte nao den khong (day TX Pixhawk -> RX Pi)
  3. Baudrate dung chua (goi MAVLink hop le, dung CRC)
  4. HEARTBEAT: loai may bay, firmware, ARM/DISARM, che do bay
  5. Chieu Pi -> Pixhawk (day TX Pi -> RX Pixhawk): gui lenh, cho COMMAND_ACK
  6. Phien ban firmware, pin, GPS, goc nghieng (ATTITUDE), tan so cac goi tin

Chi gui lenh doc thong tin (REQUEST_MESSAGE / SET_MESSAGE_INTERVAL), KHONG arm, KHONG doi che do bay.
Can: pip install pyserial
"""
import os
import sys
import time
import glob
import math
import struct
import signal
import socket
import argparse
from collections import Counter

try:
    import serial
except ImportError:
    print("[LOI] Chua cai pyserial: pip install pyserial")
    sys.exit(1)

VERSION = "v5.1-udp"
RED, GRN, YEL, CYN, RST = "\033[91m", "\033[92m", "\033[93m", "\033[96m", "\033[0m"
BAUDS = [57600, 115200, 921600, 500000, 230400, 460800, 1500000, 38400]

# ----------------------------- MAVLink ---------------------------------
MSG = {"HEARTBEAT": 0, "SYS_STATUS": 1, "GPS_RAW_INT": 24, "ATTITUDE": 30,
       "COMMAND_LONG": 76, "COMMAND_ACK": 77, "AUTOPILOT_VERSION": 148, "STATUSTEXT": 253}
MSG_NAME = {v: k for k, v in MSG.items()}
CRC_EXTRA = {0: 50, 1: 124, 24: 24, 30: 39, 76: 152, 77: 143, 148: 178, 253: 83, 251: 170, 132: 85}
MAV_CMD_SET_MESSAGE_INTERVAL = 511
MAV_CMD_REQUEST_MESSAGE = 512

MAV_TYPE = {0: "Generic", 1: "Fixed wing", 2: "Quadrotor", 3: "Coaxial", 4: "Helicopter",
            6: "GCS", 10: "Ground rover", 11: "Boat", 12: "Submarine", 13: "Hexarotor",
            14: "Octorotor", 15: "Tricopter", 19: "VTOL", 20: "VTOL", 21: "VTOL", 29: "Dodecarotor"}
MAV_AUTOPILOT = {0: "Generic", 3: "ArduPilot", 8: "Invalid (khong phai autopilot)", 12: "PX4"}
MAV_STATE = {0: "UNINIT", 1: "BOOT", 2: "CALIBRATING", 3: "STANDBY", 4: "ACTIVE",
             5: "CRITICAL", 6: "EMERGENCY", 7: "POWEROFF", 8: "FLIGHT_TERMINATION"}
COPTER_MODES = {0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER",
                6: "RTL", 7: "CIRCLE", 9: "LAND", 11: "DRIFT", 13: "SPORT", 14: "FLIP",
                15: "AUTOTUNE", 16: "POSHOLD", 17: "BRAKE", 18: "THROW", 19: "AVOID_ADSB",
                20: "GUIDED_NOGPS", 21: "SMART_RTL", 22: "FLOWHOLD", 23: "FOLLOW", 24: "ZIGZAG",
                25: "SYSTEMID", 26: "AUTOROTATE", 27: "AUTO_RTL"}
GPS_FIX = {0: "No GPS", 1: "No fix", 2: "2D", 3: "3D", 4: "DGPS", 5: "RTK float", 6: "RTK fixed"}
ACK_RESULT = {0: "ACCEPTED", 1: "TEMPORARILY_REJECTED", 2: "DENIED", 3: "UNSUPPORTED",
              4: "FAILED", 5: "IN_PROGRESS", 6: "CANCELLED"}


# Giai thich cac thong bao PreArm hay gap (khong phai loi ket noi Pi <-> Pixhawk)
PREARM_HINTS = [
    ("EKF attitude is bad", "EKF chua hoi tu: de Pixhawk dung yen 30-60 s sau khi cap nguon; neu van loi -> calib accel/compass"),
    ("not using configured AHRS", "EKF dang khoi dong/chuyen AHRS: thuong tu het sau khi EKF hoi tu (AHRS_EKF_TYPE = 3)"),
    ("below minimum arming voltage", "Chua cam pin (chi cap nguon USB) -> binh thuong khi test tren ban"),
    ("Compass", "Can calib compass trong Mission Planner"),
    ("Accel", "Can calib accelerometer trong Mission Planner"),
    ("RC not calibrated", "Can calib radio (RC) trong Mission Planner"),
    ("GPS", "Chua co GPS fix / chua cam GPS -> binh thuong khi test trong nha"),
]


def x25_crc(data, crc=0xFFFF):
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


class MavParser:
    """Tach goi MAVLink v1/v2, chi tra ve goi da kiem CRC (cac msg trong CRC_EXTRA)."""

    def __init__(self):
        self.buf = bytearray()
        self.n_bad_crc = 0
        self.n_v1 = 0
        self.n_v2 = 0

    def feed(self, data):
        self.buf.extend(data)
        out = []
        while True:
            idx = [i for i in (self.buf.find(b"\xfd"), self.buf.find(b"\xfe")) if i >= 0]
            if not idx:
                self.buf.clear()
                return out
            i = min(idx)
            if i:
                del self.buf[:i]
            if len(self.buf) < 3:
                return out
            plen = self.buf[1]
            v2 = self.buf[0] == 0xFD
            if v2:
                if self.buf[2] & 0xFE:          # incompat_flags chi co the 0/1 -> byte gia
                    del self.buf[0]
                    continue
                if len(self.buf) < 10:
                    return out
                hdr = 10
                total = hdr + plen + 2 + (13 if self.buf[2] & 1 else 0)
                if len(self.buf) < total:
                    return out
                msgid = self.buf[7] | (self.buf[8] << 8) | (self.buf[9] << 16)
                sysid, compid = self.buf[5], self.buf[6]
            else:
                hdr = 6
                total = hdr + plen + 2
                if len(self.buf) < total:
                    return out
                msgid = self.buf[5]
                sysid, compid = self.buf[3], self.buf[4]
            extra = CRC_EXTRA.get(msgid)
            if extra is None:
                del self.buf[0]
                continue
            crc = x25_crc(bytes([extra]), x25_crc(self.buf[1:hdr + plen]))
            got = self.buf[hdr + plen] | (self.buf[hdr + plen + 1] << 8)
            if crc != got:
                self.n_bad_crc += 1
                del self.buf[0]
                continue
            if v2:
                self.n_v2 += 1
            else:
                self.n_v1 += 1
            out.append((msgid, sysid, compid, bytes(self.buf[hdr:hdr + plen])))
            del self.buf[:total]


def pad(payload, n):
    # MAVLink2: cat bot byte 0 o cuoi (can them lai) va co the co truong mo rong (dai hon) -> dung unpack_from
    return payload + b"\x00" * max(0, n - len(payload))


def command_long(tsys, tcomp, cmd, params, seq):
    p = list(params) + [0.0] * (7 - len(params))
    payload = struct.pack("<7fHBBB", *p, cmd, tsys, tcomp, 0)
    hdr = bytes([0xFD, len(payload), 0, 0, seq & 0xFF, 255, 190, 76, 0, 0])   # sysid 255 = GCS
    crc = x25_crc(bytes([CRC_EXTRA[76]]), x25_crc(hdr[1:] + payload))
    return hdr + payload + struct.pack("<H", crc)


# ----------------------------- He thong --------------------------------
class UdpLink:
    """Gia lap giao dien pyserial cho ket noi UDP (vd tu mavlink-router): udp:0.0.0.0:14551"""

    def __init__(self, spec, timeout=0.05):
        _, host, port = spec.split(":")
        self.port = spec
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            # [UDP FIX] Khong dung SO_REUSEADDR: neu cong da co chuong trinh khac (Mission Planner) -> bao loi ro rang
            self.sock.bind((host, int(port)))
        except OSError as e:
            self.sock.close()
            raise OSError(f"cong UDP {port} dang bi chuong trinh khac dung ({e}). "
                          f"Mission Planner dung 14550 -> Pi dung 14551") from None
        self.sock.settimeout(timeout)
        self.peer = None

    @property
    def in_waiting(self):
        return 0

    def read(self, n=1):
        try:
            data, addr = self.sock.recvfrom(65535)
            self.peer = addr
            return data
        except socket.timeout:
            return b""

    def write(self, data):
        if self.peer:
            self.sock.sendto(data, self.peer)
        return len(data)

    def reset_input_buffer(self):
        pass

    def close(self):
        self.sock.close()


def open_link(port, baud, timeout=0.05):
    if str(port).startswith("udp:"):
        return UdpLink(port, timeout)
    return serial.Serial(port, baud, timeout=timeout)


def candidate_ports():
    names = ["/dev/serial0", "/dev/ttyAMA0", "/dev/ttyAMA1", "/dev/ttyAMA2", "/dev/ttyAMA3",
             "/dev/ttyAMA4", "/dev/ttyAMA5", "/dev/ttyAMA10", "/dev/ttyS0",
             "/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyUSB0", "/dev/ttyUSB1"]
    bt = os.path.realpath("/dev/serial1") if os.path.exists("/dev/serial1") else None
    out, seen = [], set()
    for p in names:
        if not os.path.exists(p):
            continue
        r = os.path.realpath(p)
        if r == bt or r in seen:
            continue
        seen.add(r)
        out.append(p)
    return out


def port_users(port):
    if str(port).startswith("udp:"):
        return []
    real = os.path.realpath(port)
    users, me = [], os.getpid()
    for d in glob.glob("/proc/[0-9]*"):
        pid = int(os.path.basename(d))
        if pid == me:
            continue
        try:
            for fd in os.listdir(f"{d}/fd"):
                try:
                    if os.readlink(f"{d}/fd/{fd}") == real:
                        cmd = open(f"{d}/cmdline").read().replace("\0", " ").strip()
                        users.append((pid, cmd))
                        break
                except OSError:
                    pass
        except (PermissionError, FileNotFoundError):
            try:
                cmd = open(f"{d}/cmdline").read().replace("\0", " ")
                if "getty" in cmd and os.path.basename(real) in cmd:
                    users.append((pid, cmd.strip()))
            except OSError:
                pass
    return users


GCS_KEYWORDS = ("missionplanner", "mission planner", "qgroundcontrol", "mavproxy", "apm planner", "apmplanner")


def is_gcs(cmd):
    c = cmd.lower()
    return any(k in c for k in GCS_KEYWORDS)


def explain_gcs_same_port(port, gcs):
    print(f"\n{RED}=== NGUYEN NHAN: Mission Planner / GCS DANG DUNG CHUNG CONG {port} VOI PI ==={RST}")
    for pid, cmd in gcs:
        print(f"  PID {pid}: {cmd[:90]}")
    print(f"""
  - 2 chuong trinh cung doc 1 cong -> moi ben chi nhan 1 phan du lieu (Mission Planner thay 0.0 Hz).
  - Pixhawk KHONG BAO GIO gui nguoc goi tin ve dung cong no vua nhan -> goi tu Pi (Comp 191) khong
    the hien tren Mission Planner neu Mission Planner cung nghe {port}.

  {GRN}CACH SUA (chon 1):{RST}
  A) De nhat: cam cap USB tu Pixhawk vao Pi, Mission Planner ket noi cong USB:
       Mission Planner -> chon cong /dev/ttyACM0, toc do 115200 -> Connect
     /dev/ttyAMA0 (TELEM) de rieng cho main.py. Pixhawk tu chuyen tiep goi tu Pi len cong USB.
  B) Chay Mission Planner tren may tinh khac, noi Pixhawk qua USB hoac radio telemetry.
  C) Bat buoc dung chung {port}: dung mavlink-router tren Pi chia du lieu ra UDP:
       Mission Planner -> UDP 14550 ; config.yaml: attitude.connection: "udp:0.0.0.0:14551"
""")


def pause_processes(users):
    """Tam dung (SIGSTOP) cac tien trinh dang doc chung cong trong luc kiem tra."""
    paused = []
    for pid, cmd in users:
        try:
            os.kill(pid, signal.SIGSTOP)
            paused.append(pid)
            print(f"  {YEL}[TAM DUNG]{RST} PID {pid}: {cmd[:70]}")
        except PermissionError:
            print(f"  {RED}[LOI]{RST} Khong du quyen tam dung PID {pid} -> chay lai voi sudo")
        except ProcessLookupError:
            pass
    if paused:
        time.sleep(0.3)
    return paused


def resume_processes(pids):
    for pid in pids:
        try:
            os.kill(pid, signal.SIGCONT)
            print(f"  {GRN}[CHAY LAI]{RST} PID {pid}")
        except OSError:
            pass


def safe_read(ser, stats):
    try:
        n = ser.in_waiting
        return ser.read(n if n > 0 else 1)
    except (serial.SerialException, OSError):
        stats["shared_errors"] += 1
        time.sleep(0.002)
        return b""


def probe(port, baud, seconds=2.5):
    """Tra ve (so byte, so goi hop le, so heartbeat Pixhawk, so loi CRC, loi chung cong)."""
    try:
        ser = open_link(port, baud)
    except Exception as e:
        return None, str(e)
    stats = {"shared_errors": 0}
    p = MavParser()
    nbytes = nmsg = nhb = 0
    t0 = time.monotonic()
    try:
        ser.reset_input_buffer()
        while time.monotonic() - t0 < seconds:
            b = safe_read(ser, stats)
            nbytes += len(b)
            for msgid, sysid, compid, _ in p.feed(b):
                nmsg += 1
                # HEARTBEAT, hoac goi khac do autopilot (compid 1) gui -> chac chan la Pixhawk
                if compid == 1 and (msgid == 0 or msgid in (1, 24, 30, 253)):
                    nhb += 1
            if nhb >= 3:
                break
    finally:
        ser.close()
    return (nbytes, nmsg, nhb, p.n_bad_crc, stats["shared_errors"]), None


# ----------------------------- Kiem tra chinh --------------------------
def build_v2(msgid, payload, seq, sysid, compid=191):
    payload = payload.rstrip(b"\x00") or b"\x00"
    hdr = bytes([0xFD, len(payload), 0, 0, seq & 0xFF, sysid, compid, msgid & 0xFF, 0, 0])
    crc = x25_crc(bytes([CRC_EXTRA[msgid]]), x25_crc(hdr[1:] + payload))
    return hdr + payload + struct.pack("<H", crc)


def send_test(port, baud, seconds):
    """Gui goi thu Pi -> Pixhawk de kiem tra Pixhawk co chuyen tiep len Mission Planner khong."""
    print(f"\n{CYN}=== GUI THU LEN MISSION PLANNER qua {port} @ {baud} trong {seconds:.0f} s ==={RST}")
    ser = open_link(port, baud)
    ser.reset_input_buffer()
    p = MavParser()
    stats = {"shared_errors": 0}
    sysid = None
    t0 = time.monotonic()
    while sysid is None and time.monotonic() - t0 < 5:
        for msgid, sid, compid, _ in p.feed(safe_read(ser, stats)):
            if compid == 1 and msgid in (0, 1, 24, 30, 253):
                sysid = sid
    if sysid is None:
        print(f"  {RED}[LOI]{RST} 5 s khong nhan duoc gi tu Pixhawk -> khong biet sysid, dung sysid 1")
        sysid = 1
    else:
        print(f"  Pixhawk sysid = {sysid}. Pi se gui voi sysid {sysid}, compid 191 (ONBOARD_COMPUTER)")
    print(f"\n  {YEL}Trong luc nay, tren Mission Planner hay xem:{RST}")
    print("   - Ctrl+F -> MAVLink Inspector: phai xuat hien 'Comp 191' duoi Vehicle", sysid)
    print("   - Tab Messages (duoi HUD): dong 'PI TEST n'")
    print("   - Tab Quick: nhap dup 1 o -> tim 'PI_TEST' (gia tri tang dan)\n")
    seq = 0
    n = 0
    t_end = time.monotonic() + seconds
    t_next = 0.0
    while time.monotonic() < t_end:
        safe_read(ser, stats)                      # doc bo du lieu den de bo dem khong day
        now = time.monotonic()
        if now >= t_next:
            t_next = now + 0.5
            n += 1
            pk = build_v2(0, struct.pack("<IBBBBB", 0, 18, 8, 0, 4, 3), seq, sysid); seq += 1
            pk += build_v2(251, struct.pack("<If10s", int(now * 1000) & 0xFFFFFFFF, float(n), b"PI_TEST"), seq, sysid)
            seq += 1
            if n % 2 == 1:
                pk += build_v2(253, struct.pack("<B50s", 6, f"PI TEST {n // 2 + 1}".encode()), seq, sysid)
                seq += 1
            ser.write(pk)
            print(f"\r  Da gui {n} lan (HEARTBEAT + NAMED_VALUE_FLOAT PI_TEST={n}"
                  f"{' + STATUSTEXT' if n % 2 == 1 else ''})   ", end="", flush=True)
    ser.close()
    print(f"\n\n{CYN}=== KET LUAN ==={RST}")
    print(f"  Thay 'Comp 191' / 'PI TEST' tren Mission Planner -> {GRN}duong Pi -> Pixhawk -> Mission Planner OK{RST}.")
    print("     Neu main.py van khong hien: kiem tra config (attitude.enabled, mavlink_out.enabled = true)")
    print(f"  {RED}KHONG thay{RST} -> Pixhawk khong chuyen tiep. Kiem tra tren Pixhawk (Full Parameter List):")
    print("     - SERIALx_PROTOCOL = 2 (MAVLink2) cho cong TELEM noi voi Pi")
    print("     - SERIALx_OPTIONS: TAT bit 'Don't forward mavlink to/from' (bit 10) -> gia tri 0 la an toan")
    print("     - Mission Planner phai noi TRUC TIEP voi Pixhawk (USB hoac radio), khong qua Pi")
    if stats["shared_errors"]:
        print(f"  {RED}[LOI]{RST} Co chuong trinh khac dang doc chung cong ({stats['shared_errors']} loi) -> tat no truoc")


def full_check(port, baud, seconds):
    print(f"\n{CYN}=== KIEM TRA CHI TIET {port} @ {baud} trong {seconds:.0f} s ==={RST}")
    ser = open_link(port, baud)
    ser.reset_input_buffer()
    p = MavParser()
    stats = {"shared_errors": 0}
    counts = Counter()
    first_t, last_t = {}, {}
    hb = sysstat = gps = att = ver = None
    target = None
    acks = []
    texts = []
    seq = 0
    sent_req = False
    nbytes = 0
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        b = safe_read(ser, stats)
        nbytes += len(b)
        now = time.monotonic()
        for msgid, sysid, compid, pl in p.feed(b):
            counts[msgid] += 1
            first_t.setdefault(msgid, now)
            last_t[msgid] = now
            # Mat HEARTBEAT van biet duoc dia chi Pixhawk tu cac goi khac cua autopilot (compid 1)
            if target is None and compid == 1 and msgid in (1, 24, 30, 253):
                target = (sysid, compid)
            if msgid == 0:
                f = struct.unpack_from("<IBBBBB", pad(pl, 9))
                if f[2] != 8 and compid == 1:          # bo qua heartbeat GCS/companion
                    hb = (sysid, compid) + f
                    if target is None:
                        target = (sysid, compid)
            elif msgid == 1:
                sysstat = struct.unpack_from("<IIIHHhHHHHHHb", pad(pl, 31))
            elif msgid == 24:
                gps = struct.unpack_from("<QiiiHHHHBB", pad(pl, 30))
            elif msgid == 30:
                att = struct.unpack_from("<Iffffff", pad(pl, 28))
            elif msgid == 77:
                acks.append(struct.unpack_from("<HB", pad(pl, 3)))
            elif msgid == 148:
                ver = struct.unpack_from("<QQIIIIHH8s8s8s", pad(pl, 60))
            elif msgid == 253:
                sev, txt = struct.unpack_from("<B50s", pad(pl, 51))
                texts.append((sev, txt.split(b"\0")[0].decode(errors="replace")))

        # Gui lenh kiem tra chieu Pi -> Pixhawk (sau khi biet sysid cua Pixhawk)
        if target and not sent_req:
            sent_req = True
            ts, tc = target
            for msg_id, hz in ((30, 10), (1, 2), (24, 2)):
                ser.write(command_long(ts, tc, MAV_CMD_SET_MESSAGE_INTERVAL, [msg_id, 1e6 / hz], seq))
                seq += 1
            ser.write(command_long(ts, tc, MAV_CMD_REQUEST_MESSAGE, [148], seq))
            seq += 1
    ser.close()
    elapsed = time.monotonic() - t0

    ok_all = True
    print(f"\n{CYN}--- Ket qua ---{RST}")
    print(f"  Byte nhan: {nbytes} ({nbytes / elapsed:.0f} B/s) | goi hop le: {sum(counts.values())} "
          f"(MAVLink v2: {p.n_v2}, v1: {p.n_v1}) | loi CRC: {p.n_bad_crc}")
    if stats["shared_errors"]:
        ok_all = False
        print(f"  {RED}[LOI]{RST} {stats['shared_errors']} lan doc loi 'multiple access' -> co chuong trinh "
              f"khac dang doc chung cong (vd pixhawk_logger). Dung no truoc khi kiem tra.")

    # Chieu Pixhawk -> Pi
    if hb:
        sysid, compid, custom, vtype, ap, base, sstate, mver = hb
        armed = bool(base & 0x80)
        mode = COPTER_MODES.get(custom, f"custom {custom}") if ap == 3 and vtype in (2, 3, 4, 13, 14, 15, 29) \
            else f"custom_mode {custom}"
        hb_rate = (counts[0] - 1) / max(0.5, last_t[0] - first_t[0]) if counts[0] > 1 else 0.0
        print(f"  {GRN}[OK]{RST} Pixhawk -> Pi: nhan HEARTBEAT ({hb_rate:.1f} Hz), sysid={sysid} compid={compid}")
        print(f"       Loai: {MAV_TYPE.get(vtype, vtype)} | Firmware: {MAV_AUTOPILOT.get(ap, ap)} | "
              f"Trang thai: {MAV_STATE.get(sstate, sstate)}")
        print(f"       {'%sARMED%s' % (RED, RST) if armed else 'DISARMED'} | Che do bay: {mode}")
    elif target:
        ok_all = False
        print(f"  {YEL}[!]{RST} Pixhawk -> Pi: co du lieu tu Pixhawk (sysid={target[0]}) nhung KHONG thay HEARTBEAT")
        print("       -> Thuong do chuong trinh khac doc chung cong lay mat goi. Dung chuong trinh do roi chay lai.")
    else:
        ok_all = False
        print(f"  {RED}[LOI]{RST} Khong nhan HEARTBEAT tu Pixhawk")

    # Chieu Pi -> Pixhawk
    if target:
        if acks or ver:
            print(f"  {GRN}[OK]{RST} Pi -> Pixhawk: Pixhawk da tra loi lenh "
                  f"({', '.join(f'cmd {c}: {ACK_RESULT.get(r, r)}' for c, r in acks[:4]) or 'AUTOPILOT_VERSION'})")
            print("       => Ket noi telemetry HAI CHIEU hoat dong")
        else:
            ok_all = False
            print(f"  {RED}[LOI]{RST} Pi -> Pixhawk: gui lenh nhung KHONG co phan hoi (COMMAND_ACK)")
            print("       -> Day TX cua Pi (chan 8, GPIO14) chua noi vao RX cua cong TELEM Pixhawk, hoac long day")
            print("       -> Hoac Pixhawk dang bi gioi han: kiem tra SERIALx_PROTOCOL = 2 (MAVLink2)")

    if ver:
        fsw = ver[2]
        major, minor, patch, vt = fsw >> 24, (fsw >> 16) & 0xFF, (fsw >> 8) & 0xFF, fsw & 0xFF
        vt_name = {0: "dev", 64: "alpha", 128: "beta", 192: "rc", 255: "official"}.get(vt, vt)
        print(f"       Phien ban firmware: {major}.{minor}.{patch} ({vt_name}) | board 0x{ver[5]:08X}")
    if sysstat:
        v = sysstat[4] / 1000.0
        rem = sysstat[12]
        print(f"       Pin: {v:.2f} V" + (f", con {rem}%" if rem >= 0 else "") +
              (" (chi cap nguon USB/khong co cam bien pin?)" if v < 1 else ""))
    if gps:
        print(f"       GPS: {GPS_FIX.get(gps[8], gps[8])}, {gps[9]} ve tinh")
    if att:
        print(f"       Goc nghieng: roll {math.degrees(att[1]):+.1f} deg, pitch {math.degrees(att[2]):+.1f} deg, "
              f"yaw {math.degrees(att[3]):+.1f} deg")
    if texts:
        print("       Thong bao tu Pixhawk (STATUSTEXT):")
        uniq = list(dict.fromkeys(texts))          # bo dong lap, giu thu tu
        for sev, t in uniq[-6:]:
            print(f"         [{sev}] {t}")
            for key, hint in PREARM_HINTS:
                if key.lower() in t.lower():
                    print(f"             {YEL}-> {hint}{RST}")
                    break
        if any("PreArm" in t for _, t in texts):
            print(f"       {YEL}(Cac dong PreArm la canh bao cua Pixhawk truoc khi arm, KHONG phai loi ket noi){RST}")

    print(f"\n  Tan so goi tin (Hz):")
    for mid in sorted(counts):
        dur = max(0.5, last_t[mid] - first_t[mid]) if counts[mid] > 1 else elapsed
        print(f"    {MSG_NAME.get(mid, mid):<18} {counts[mid]:>5} goi  ~{(counts[mid] - 1) / dur if counts[mid] > 1 else 0:5.1f} Hz")
    if 30 in counts and counts[30] > 1:
        att_hz = (counts[30] - 1) / max(0.5, last_t[30] - first_t[30])
        if att_hz < 5:
            print(f"  {YEL}[!]{RST} ATTITUDE chi {att_hz:.1f} Hz (can >= 10 Hz cho bu nghieng LiDAR). "
                  f"Neu da het chung cong ma van thap: tang SRx_EXTRA1 (vd 10) tren Pixhawk.")
    if att is None and (hb or target):
        print(f"  {YEL}[!]{RST} Chua nhan ATTITUDE -> bu nghieng LiDAR se khong chay. Kiem tra SRx_EXTRA1 tren Pixhawk.")

    print(f"\n{CYN}=== KET LUAN ==={RST}")
    if ok_all:
        print(f"{GRN}Pixhawk ket noi tot voi Pi qua {port} @ {baud}.{RST}")
        print("Dat trong config.yaml (muc attitude) de bu nghieng LiDAR:")
        print(f'  connection: "{port}"\n  baudrate: {baud}')
        print(f"{YEL}Luu y:{RST} khong chay pixhawk_logger va main.py cung luc tren cung cong nay.")
    else:
        print(f"{RED}Ket noi CHUA hoan chinh - xem cac dong [LOI] o tren.{RST}")


def main():
    ap = argparse.ArgumentParser(description="Kiem tra ket noi Pixhawk qua UART telemetry")
    ap.add_argument("--port", help="Cong, vd /dev/ttyAMA0 (mac dinh: tu do)")
    ap.add_argument("--baud", type=int, help="Baudrate (mac dinh: tu do)")
    ap.add_argument("--seconds", type=float, default=10.0, help="Thoi gian kiem tra chi tiet")
    ap.add_argument("--send-test", action="store_true",
                    help="Gui goi thu Pi -> Pixhawk -> Mission Planner (PI_TEST, 'PI TEST n') thay vi kiem tra chi tiet")
    ap.add_argument("--no-pause", action="store_true",
                    help="KHONG tam dung chuong trinh dang dung chung cong (mac dinh: tam dung trong luc kiem tra)")
    args = ap.parse_args()

    print(f"{CYN}=== KIEM TRA KET NOI PIXHAWK QUA TELEMETRY (UART) - check_pixhawk {VERSION} ==={RST}")
    if args.port and str(args.port).startswith("udp:") and str(args.port).endswith(":14550"):
        print(f"{RED}[CANH BAO]{RST} Cong 14550 la cua MISSION PLANNER (theo setup_mavlink_router.sh).")
        print(f"  Neu Pi dung cong nay, goi tu Pi se KHONG toi Mission Planner. Hay dung: --port udp:0.0.0.0:14551")
    ports = [args.port] if args.port else candidate_ports()
    if not ports:
        print(f"{RED}Khong tim thay cong UART nao.{RST} Bat UART: sudo raspi-config -> Interface Options -> "
              f"Serial Port (login shell: No, hardware: Yes), roi reboot.")
        return

    print("\n1) Kiem tra cong co bi dung chung khong")
    blocked = set()
    holders = {}
    for port in ports:
        users = port_users(port)
        if users:
            for pid, cmd in users:
                print(f"  {YEL}[!]{RST} {port} dang bi PID {pid} giu: {cmd[:80]}")
                holders[pid] = cmd
            blocked.add(port)
        else:
            where = "UDP" if str(port).startswith("udp:") else os.path.realpath(port)
            print(f"  {GRN}[OK]{RST} {port} ({where}) khong bi chuong trinh khac dung")
    if os.geteuid() != 0:
        print(f"  {YEL}[!]{RST} Chay voi sudo de thay ca tien trinh cua root (getty...)")

    # [GCS FIX] KHONG tam dung Mission Planner/GCS (lam dung cua so) - day chinh la nguyen nhan loi
    gcs = [(pid, cmd) for pid, cmd in holders.items() if is_gcs(cmd)]
    if gcs:
        explain_gcs_same_port(ports[0] if len(ports) == 1 else "UART", gcs)
        if args.send_test:
            print(f"{YEL}Dung --send-test: dong Mission Planner khoi cong nay (lam theo A/B/C) roi chay lai.{RST}")
            return
        for pid, _ in gcs:
            holders.pop(pid, None)
        print(f"{YEL}Van kiem tra tiep, nhung KHONG tam dung Mission Planner -> ket qua co the bi nhieu.{RST}")

    paused = []
    if holders and not args.no_pause:
        print(f"\n  Tam dung cac chuong trinh tren TRONG LUC kiem tra (se tu chay lai khi xong):")
        paused = pause_processes(list(holders.items()))
        blocked.clear()
    try:
        run_checks(args, ports, blocked)
    finally:
        if paused:
            print()
            resume_processes(paused)
    if holders:
        print(f"\n{YEL}CHU Y:{RST} chuong trinh tren dang dung chung cong voi Pixhawk. Khi chay main.py (bu nghieng LiDAR)")
        print("  phai TAT HAN no, hoac dung mavlink-router de chia du lieu Pixhawk cho ca hai. Tim cach no tu khoi dong:")
        for pid in holders:
            print(f"    systemctl status {pid}      # neu la service: sudo systemctl disable --now <ten>.service")
        print("    crontab -l ; sudo crontab -l  # neu chay bang cron @reboot")


def run_checks(args, ports, blocked):

    bauds = [args.baud] if args.baud else BAUDS
    print("\n2) Do cong + baudrate (tim HEARTBEAT cua Pixhawk)")
    found = None
    for port in ports:
        if port in blocked and not args.port:
            continue
        for baud in ([0] if str(port).startswith("udp:") else bauds):   # UDP: khong co baudrate
            res, err = probe(port, baud, 4.0 if str(port).startswith("udp:") else 2.5)
            if res is None:
                print(f"  {port} @ {baud}: {RED}khong mo duoc{RST} ({err})")
                if "ermission" in (err or ""):
                    print("        -> sudo usermod -aG dialout $USER (roi dang xuat/dang nhap lai)")
                break
            nbytes, nmsg, nhb, bad, shared = res
            tag = ""
            if nhb:
                tag = f"{GRN}<-- PIXHAWK{RST}"
            elif nmsg:
                tag = f"{YEL}MAVLink nhung khong phai heartbeat autopilot{RST}"
            elif nbytes and bad:
                tag = f"{YEL}co du lieu, sai CRC -> sai baudrate?{RST}"
            elif nbytes:
                tag = f"{YEL}co byte nhung khong phai MAVLink{RST}"
            else:
                tag = "khong co byte nao"
            if shared:
                tag += f" {RED}(loi doc chung cong x{shared}){RST}"
            print(f"  {port:<14} @ {baud:>7}: {nbytes:>6} byte, {nmsg:>4} goi MAVLink  {tag}")
            if nhb:
                found = (port, baud)
                break
            if nbytes == 0 and baud == bauds[0] and not args.baud:
                # Khong co byte nao o baud dau tien -> thu nhanh cac baud con lai
                continue
        if found:
            break

    if not found:
        if args.port and str(args.port).startswith("udp:"):
            print(f"\n{RED}Khong nhan duoc gi qua {args.port}.{RST} Kiem tra mavlink-router:")
            print("  - sudo systemctl status mavlink-router   (phai la active (running))")
            print("  - /etc/mavlink-router/main.conf co [UdpEndpoint] Port = " + args.port.split(":")[-1])
            print("  - journalctl -u mavlink-router -n 30     (xem loi mo cong /dev/ttyAMA0)")
            return
        print(f"\n{RED}KHONG tim thay Pixhawk.{RST} Kiem tra lan luot:")
        print("  - Pixhawk da cap nguon (pin hoac USB)?")
        print("  - Day: TX Pixhawk -> RX Pi (chan 10, GPIO15); RX Pixhawk -> TX Pi (chan 8, GPIO14); GND chung")
        print("  - KHONG noi day 5V cua cong TELEM vao Pi neu Pi da co nguon rieng")
        print("  - Tren Pixhawk (Mission Planner): SERIALx_PROTOCOL = 2 (MAVLink2), SERIALx_BAUD = 57 / 115 / 921")
        print("    (x = so cong TELEM dang dung: TELEM1 = SERIAL1, TELEM2 = SERIAL2)")
        print("  - UART tren Pi da bat va khong bi console chiem: sudo python3 check_uart.py")
        return

    if args.send_test:
        send_test(found[0], found[1], max(args.seconds, 20.0))
    else:
        full_check(found[0], found[1], args.seconds)


if __name__ == "__main__":
    main()
