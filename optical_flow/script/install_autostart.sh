#!/usr/bin/env bash
# install_autostart.sh - Cho main.py (optical flow) TU CHAY moi khi cam nguon Raspberry Pi.
#
# Sau khi cai: cam nguon Pi -> khoang 20-40 s sau main.py tu chay (khong man hinh),
# gui OPTICAL_FLOW / DISTANCE_SENSOR / OF_* len Pixhawk -> mo Mission Planner la thay.
# Chuong trinh bi loi / rut camera -> tu khoi dong lai sau 3 s.
#
# Ban uav_optical_flow_2: chi chay NEN, KHONG mo cua so OpenCV tren Pi; xem liveview qua web cong 8080.
# Tu sua cau hinh UART, tat moi chuong trinh / dich vu tranh cong Pixhawk, nghe thu Pixhawk truoc khi bat.
#
# Cach dung (chay tren Pi, trong thu muc du an):
#   sudo bash install_autostart.sh              cai + bat tu chay NEN (systemd, khong mo cua so nao tren Pi)
#                                               -> xem liveview qua trinh duyet: http://<ip-pi>:8080
#   sudo bash install_autostart.sh uninstall    go bo (khong tu chay nua)
#   sudo bash install_autostart.sh status       xem trang thai + 30 dong log cuoi
#
# Lenh hay dung sau khi cai:
#   journalctl -u uav-optical-flow -f           xem log truc tiep (Ctrl+C de thoat xem, KHONG tat chuong trinh)
#   sudo systemctl stop uav-optical-flow        tam dung (vd. de chay main.py bang tay co cua so HUD)
#   sudo systemctl start uav-optical-flow       chay lai
#   sudo systemctl disable uav-optical-flow     tat tu chay khi khoi dong
set -e

SERVICE=uav-optical-flow
UNIT=/etc/systemd/system/$SERVICE.service
PROJECT_DIR="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
ACTION="${1:-install}"

if [ "$(id -u)" -ne 0 ]; then
    echo "Can chay voi sudo: sudo bash $0 $*"; exit 1
fi

# Nguoi dung chay chuong trinh (dung cho ca uninstall / desktop)
RUN_USER="${SUDO_USER:-}"
if [ -z "$RUN_USER" ] || [ "$RUN_USER" = "root" ]; then
    RUN_USER="$(stat -c %U "$PROJECT_DIR/main.py")"
fi
RUN_HOME="$(getent passwd "$RUN_USER" | cut -d: -f6)"
DESKTOP_FILE="$RUN_HOME/.config/autostart/$SERVICE.desktop"

case "$ACTION" in
  uninstall)
    systemctl disable --now "$SERVICE" 2>/dev/null || true
    rm -f "$UNIT" "$DESKTOP_FILE" "$PROJECT_DIR/run_desktop.sh" /etc/sudoers.d/uav-optical-flow
    pkill -u "$RUN_USER" -f "run_desktop.sh" 2>/dev/null || true
    systemctl daemon-reload
    echo "Da go dich vu $SERVICE. main.py se KHONG tu chay khi khoi dong nua."
    exit 0 ;;
  status)
    systemctl --no-pager status "$SERVICE" | head -15 || true
    echo "------ 30 dong log cuoi ------"
    journalctl -u "$SERVICE" -n 30 --no-pager || true
    exit 0 ;;
  install) ;;
  desktop) echo "Kieu desktop da bo: ban nay chi chay nen + xem qua web. Dang cai kieu nen..."; ACTION=install ;;
  *) echo "Lenh khong hop le: $ACTION (dung: install | uninstall | status)"; exit 1 ;;
esac

# ---------- 1) Nguoi dung & Python ----------
RUN_GROUP="$(id -gn "$RUN_USER")"

if [ -n "$PYTHON" ]; then
    PY="$PYTHON"
elif [ -x "$PROJECT_DIR/venv/bin/python" ]; then
    PY="$PROJECT_DIR/venv/bin/python"
elif [ -x "$PROJECT_DIR/.venv/bin/python" ]; then
    PY="$PROJECT_DIR/.venv/bin/python"
elif [ -n "$VIRTUAL_ENV" ] && [ -x "$VIRTUAL_ENV/bin/python" ]; then
    PY="$VIRTUAL_ENV/bin/python"
else
    PY="$(command -v python3)"
fi

echo "=== Thu muc du an : $PROJECT_DIR"
echo "=== Chay voi user : $RUN_USER"
echo "=== Python        : $PY"
echo "    (dung venv khac: sudo PYTHON=/duong/dan/venv/bin/python bash $0)"

# Sua loi ky tu xuong dong Windows (CRLF) neu file duoc chep tu Windows sang
for f in "$PROJECT_DIR"/*.py "$PROJECT_DIR"/core/*.py "$PROJECT_DIR"/config.yaml "$PROJECT_DIR"/*.sh; do
    [ -f "$f" ] && grep -q $'\r' "$f" && sed -i 's/\r$//' "$f" && echo "    Da doi CRLF -> LF: $(basename "$f")"
done

echo "=== 2) Kiem tra thu vien Python ==="
if ! sudo -u "$RUN_USER" "$PY" -c "import cv2, numpy, yaml, serial" 2>/tmp/uav_of_import.err; then
    echo "!!! Thieu thu vien Python cho user $RUN_USER:"
    cat /tmp/uav_of_import.err | tail -3
    echo "!!! Cai bang: $PY -m pip install opencv-python numpy pyyaml pyserial"
    echo "!!! (Raspberry Pi OS Bookworm: them --break-system-packages, hoac dung venv) roi chay lai script nay."
    exit 1
fi
echo "    OK: cv2, numpy, yaml, serial"

# Camera Module 3 (CSI) can Picamera2 (cai bang apt, khong cai duoc bang pip thuong)
if grep -qiE '^\s*source:\s*"?(picam|picamera2?|csi|libcamera|cm3|auto)"?' "$PROJECT_DIR/config.yaml"; then
    if sudo -u "$RUN_USER" "$PY" -c "import picamera2" 2>/dev/null; then
        echo "    OK: picamera2 (Camera Module 3)"
    else
        echo "!!! config.yaml dung Camera Module 3 (source: picam) nhung $PY khong import duoc picamera2."
        echo "!!! Cai: sudo apt install -y python3-picamera2"
        echo "!!! Neu dung venv: tao lai venv voi  python3 -m venv --system-site-packages venv"
        exit 1
    fi
    if command -v rpicam-hello >/dev/null 2>&1; then
        if rpicam-hello --list-cameras 2>&1 | grep -qi "imx708"; then
            echo "    OK: thay Camera Module 3 (imx708)"
        else
            echo "!!! Chua thay Camera Module 3: kiem tra cap CSI, chay  rpicam-hello --list-cameras"
            echo "    (dich vu van duoc cai; main.py se tu thu mo lai camera moi 2 s)"
        fi
    fi
fi

echo "=== 3) Quyen truy cap cong UART & camera ==="
usermod -aG dialout,video "$RUN_USER"
echo "    $RUN_USER thuoc nhom dialout, video"

echo "=== 4) Cau hinh UART cua Pi cho Pixhawk (TU SUA) ==="
CFG_TXT=/boot/firmware/config.txt; [ -f "$CFG_TXT" ] || CFG_TXT=/boot/config.txt
CMDLINE=/boot/firmware/cmdline.txt; [ -f "$CMDLINE" ] || CMDLINE=/boot/cmdline.txt
REBOOT_NEEDED=0
PX_PORT="$(grep -E '^\s*connection:' "$PROJECT_DIR/config.yaml" | head -1 | sed -E 's/.*connection:\s*"?([^"#]*)"?.*/\1/' | xargs)"
PX_BAUD="$(grep -A6 -E '^attitude:' "$PROJECT_DIR/config.yaml" | grep -E '^\s*baudrate:' | head -1 | sed -E 's/.*baudrate:\s*([0-9]+).*/\1/')"
PX_BAUD="${PX_BAUD:-115200}"
echo "    Pixhawk theo config.yaml: $PX_PORT @ $PX_BAUD"

# 4a) config.txt: bat UART, dua UART chuan (PL011) ra chan GPIO14/15 thay cho Bluetooth
UART_LINES="enable_uart=1 dtoverlay=disable-bt"
if ! grep -qiE '^\s*source:\s*"?pixhawk"?' "$PROJECT_DIR/config.yaml"; then
    UART_LINES="$UART_LINES dtoverlay=uart3"          # LiDAR cam thang vao Pi
fi
ADD=""
for line in $UART_LINES; do
    grep -qE "^\s*$line\s*$" "$CFG_TXT" 2>/dev/null || ADD="$ADD $line"
done
if [ -n "$ADD" ]; then
    [ -f "$CFG_TXT.bak-uav" ] || cp "$CFG_TXT" "$CFG_TXT.bak-uav"
    # bo cac dong cung loai dang bi tat (vd. enable_uart=0)
    sed -i -E '/^\s*enable_uart=0\s*$/d' "$CFG_TXT"
    { echo ""; echo "[all]"; echo "# --- uav_optical_flow: UART cho Pixhawk ---"; for l in $ADD; do echo "$l"; done; } >> "$CFG_TXT"
    echo "    Da them vao $CFG_TXT:$ADD   (ban sao: $CFG_TXT.bak-uav)"
    REBOOT_NEEDED=1
else
    echo "    OK: $CFG_TXT da co: $UART_LINES"
fi

# 4b) cmdline.txt: tat Linux console tren UART (console doc/ghi chung cong voi Pixhawk)
if grep -qE "console=(serial0|serial1|ttyAMA0|ttyS0)," "$CMDLINE" 2>/dev/null; then
    [ -f "$CMDLINE.bak-uav" ] || cp "$CMDLINE" "$CMDLINE.bak-uav"
    sed -i -E 's/\s*console=(serial0|serial1|ttyAMA0|ttyS0),[0-9]+//g' "$CMDLINE"
    echo "    Da tat serial console trong $CMDLINE   (ban sao: $CMDLINE.bak-uav)"
    REBOOT_NEEDED=1
else
    echo "    OK: khong co serial console tren UART"
fi

# 4c) Dich vu he thong hay chiem UART
for svc in serial-getty@ttyAMA0 serial-getty@serial0 serial-getty@ttyS0 hciuart; do
    if systemctl is-enabled "$svc" >/dev/null 2>&1 || systemctl is-active "$svc" >/dev/null 2>&1; then
        systemctl disable --now "$svc" >/dev/null 2>&1 || true
        systemctl mask "$svc" >/dev/null 2>&1 || true
        echo "    Da tat dich vu $svc (chiem UART)"
    fi
done
if systemctl is-active ModemManager >/dev/null 2>&1; then
    systemctl disable --now ModemManager >/dev/null 2>&1 || true
    echo "    Da tat ModemManager (hay do thu cong serial, lam hong goi MAVLink)"
fi
# mavlink-router chi dung khi config.yaml noi Pixhawk qua "udp:...". Noi thang UART thi router se giu mat cong.
case "$PX_PORT" in
  /dev/*)
    if systemctl is-enabled mavlink-router >/dev/null 2>&1 || systemctl is-active mavlink-router >/dev/null 2>&1; then
        systemctl disable --now mavlink-router >/dev/null 2>&1 || true
        echo "    Da tat mavlink-router (config.yaml noi Pixhawk truc tiep qua $PX_PORT)"
    fi ;;
  udp:*)
    if ! systemctl is-active mavlink-router >/dev/null 2>&1; then
        echo "!!! config.yaml dung $PX_PORT (qua mavlink-router) nhung mavlink-router chua chay: sudo bash setup_mavlink_router.sh"
    fi ;;
esac
if [ "$REBOOT_NEEDED" = 1 ]; then
    echo "!!! Da sua cau hinh UART -> CAN KHOI DONG LAI PI (sudo reboot) thi moi co hieu luc"
fi
if grep -qE "^\s*camera_auto_detect=0" "$CFG_TXT" 2>/dev/null && ! grep -qE "^\s*dtoverlay=imx708" "$CFG_TXT"; then
    echo "!!! $CFG_TXT dang tat camera_auto_detect ma khong co dtoverlay=imx708 -> Camera Module 3 khong chay"
fi

if [ ! -f "$PROJECT_DIR/core/web_view.py" ]; then
    echo "!!! Thieu core/web_view.py -> khong xem duoc liveview qua trinh duyet (chep file nay vao thu muc core/)"
fi

# Go tu chay kieu desktop cu (ca cac thu muc uav_optical_flow khac) - nguyen nhan co 2 main.py cung doc cong Pixhawk
for f in "$RUN_HOME"/.config/autostart/*uav*optical*.desktop "$RUN_HOME"/.config/autostart/uav-optical-flow.desktop; do
    [ -f "$f" ] && { echo "    Go tu chay desktop cu: $f"; rm -f "$f"; }
done
rm -f "$PROJECT_DIR/run_desktop.sh"
pkill -f "run_desktop.sh" 2>/dev/null || true

# Dich vu cu hay chiem cong Pixhawk (pixhawk_logger ...) -> tat han, de khi cam nguon khong tranh cong nua
for unit in $(systemctl list-unit-files --type=service --no-legend 2>/dev/null | awk '{print $1}' | grep -iE 'pixhawk[-_]?logger|mavproxy' || true); do
    systemctl disable --now "$unit" >/dev/null 2>&1 || true
    echo "    Da tat dich vu $unit (doc chung cong Pixhawk)"
done

# [WEB CONTROL] Cho phep nut "TAT NGUON PI" tren trang web: user chay dich vu duoc tat may khong can mat khau
SUDOERS_F=/etc/sudoers.d/uav-optical-flow
echo "$RUN_USER ALL=(root) NOPASSWD: /usr/bin/systemctl poweroff, /bin/systemctl poweroff, /sbin/shutdown -h now, /usr/sbin/shutdown -h now" > "$SUDOERS_F.tmp"
chmod 440 "$SUDOERS_F.tmp"
if visudo -cf "$SUDOERS_F.tmp" >/dev/null 2>&1; then
    mv "$SUDOERS_F.tmp" "$SUDOERS_F"
    echo "    Da cho phep nut tat nguon Pi tren trang web ($SUDOERS_F)"
else
    rm -f "$SUDOERS_F.tmp"
    echo "    CANH BAO: khong tao duoc $SUDOERS_F -> nut tat nguon tren web co the khong hoat dong"
fi

echo "=== 5) Tao dich vu $UNIT ==="
cat > "$UNIT" <<EOF
[Unit]
Description=UAV Optical Flow (Camera + LiDAR -> Pixhawk -> Mission Planner)
After=local-fs.target
StartLimitIntervalSec=0

[Service]
Type=simple
User=$RUN_USER
Group=$RUN_GROUP
SupplementaryGroups=dialout video
WorkingDirectory=$PROJECT_DIR
Environment=PYTHONUNBUFFERED=1
Environment=QT_QPA_PLATFORM=offscreen
Environment=OPENCV_LOG_LEVEL=ERROR
# Cho camera duoc nhan (toi da 20 s); main.py van tu mo lai camera / LiDAR / Pixhawk neu cam muon
ExecStartPre=/bin/sh -c 'for i in \$(seq 20); do [ -e /dev/video0 ] && exit 0; sleep 1; done; exit 0'
# Cho cong Pixhawk xuat hien (toi da 15 s)
ExecStartPre=/bin/sh -c 'case "$PX_PORT" in /dev/*) for i in \$(seq 15); do [ -e "$PX_PORT" ] && exit 0; sleep 1; done;; esac; exit 0'
ExecStart=$PY $PROJECT_DIR/main.py --config $PROJECT_DIR/config.yaml --no-display
Restart=always
RestartSec=3
KillSignal=SIGINT
TimeoutStopSec=10
Nice=-5

[Install]
WantedBy=multi-user.target
EOF

# Khong de 2 ban main.py tranh cong UART: dung MOI main.py cua du an (ca ban o thu muc uav_optical_flow cu)
systemctl stop "$SERVICE" 2>/dev/null || true
for pid in $(pgrep -f "main.py" || true); do
    cwd="$(readlink -f /proc/$pid/cwd 2>/dev/null || true)"
    case "$cwd" in
      *uav_optical_flow*|"$PROJECT_DIR")
        echo "    Dung main.py dang chay (PID $pid, thu muc $cwd)"; kill -INT "$pid" 2>/dev/null || true ;;
    esac
done
sleep 2
# Con chuong trinh nao giu cong Pixhawk khong?
if [ -n "$PX_PORT" ] && [ -e "$PX_PORT" ] && command -v fuser >/dev/null 2>&1; then
    if fuser "$PX_PORT" >/dev/null 2>&1; then
        echo "!!! Cong Pixhawk $PX_PORT van dang bi giu boi:"
        fuser -v "$PX_PORT" 2>&1 | sed 's/^/      /'
        echo "!!! Dang dung chuong trinh do de main.py doc duoc Pixhawk..."
        # Neu la dich vu systemd thi tat han (khong thi cam nguon lan sau no lai chiem cong)
        for pid in $(fuser "$PX_PORT" 2>/dev/null); do
            unit="$(ps -o unit= -p "$pid" 2>/dev/null | xargs || true)"
            case "$unit" in
              "$SERVICE.service"|user@*|session-*|"") ;;
              *.service)
                systemctl disable --now "$unit" >/dev/null 2>&1 || true
                echo "    Da tat dich vu $unit (giu cong $PX_PORT)" ;;
            esac
        done
        fuser -k -INT "$PX_PORT" >/dev/null 2>&1 || true; sleep 1
        fuser "$PX_PORT" >/dev/null 2>&1 && { fuser -k "$PX_PORT" >/dev/null 2>&1 || true; sleep 1; }
    else
        echo "    OK: khong co chuong trinh nao khac giu $PX_PORT"
    fi
fi

echo "=== 6) Nghe thu Pixhawk tren $PX_PORT ==="
case "$PX_PORT" in
  /dev/*)
    if [ ! -e "$PX_PORT" ]; then
        echo "!!! Khong co $PX_PORT (UART chua bat?) -> sau khi reboot chay lai script nay"
    else
        PROBE_OUT="$(sudo -u "$RUN_USER" "$PY" - "$PX_PORT" "$PX_BAUD" <<'PYEOF'
import sys, time
port, baud0 = sys.argv[1], int(sys.argv[2])
try:
    import serial
except ImportError:
    print("RESULT NOSERIAL"); sys.exit()

def crc_x25(data, crc=0xFFFF):
    for b in data:
        t = b ^ (crc & 0xFF); t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc

def heartbeats(buf):
    """Dem HEARTBEAT hop le (dung CRC) cua autopilot. Tra ve (so goi, sysid)."""
    n, sysid, i = 0, None, 0
    while i < len(buf) - 8:
        b = buf[i]
        if b == 0xFD and i + 12 <= len(buf):                        # MAVLink 2
            ln = buf[i + 1]; end = i + 10 + ln + 2
            if end <= len(buf) and buf[i + 7:i + 10] == b"\x00\x00\x00":
                crc = crc_x25(bytes([50]), crc_x25(buf[i + 1:i + 10 + ln]))
                if crc == (buf[end - 2] | buf[end - 1] << 8):
                    if buf[i + 6] == 1:                              # compid 1 = autopilot
                        n += 1; sysid = buf[i + 5]
                    i = end; continue
        elif b == 0xFE and i + 8 <= len(buf):                       # MAVLink 1
            ln = buf[i + 1]; end = i + 6 + ln + 2
            if end <= len(buf) and buf[i + 5] == 0:
                crc = crc_x25(bytes([50]), crc_x25(buf[i + 1:i + 6 + ln]))
                if crc == (buf[end - 2] | buf[end - 1] << 8):
                    if buf[i + 4] == 1:
                        n += 1; sysid = buf[i + 3]
                    i = end; continue
        i += 1
    return n, sysid

def listen(baud, sec):
    try:
        s = serial.Serial(port, baud, timeout=0.1, exclusive=True)
    except Exception as e:
        print(f"RESULT OPENFAIL {e}"); sys.exit()
    buf = bytearray(); t0 = time.time()
    while time.time() - t0 < sec:
        buf += s.read(512)
    s.close()
    return bytes(buf)

buf = listen(baud0, 3.5)
n, sysid = heartbeats(buf)
if n:
    print(f"RESULT OK {baud0} {n} {sysid}"); sys.exit()
if not buf:
    print("RESULT NOBYTES"); sys.exit()
for b in (115200, 57600, 921600, 460800, 230400, 500000, 1500000):
    if b == baud0:
        continue
    n, sysid = heartbeats(listen(b, 2.5))
    if n:
        print(f"RESULT BAUD {b} {n} {sysid}"); sys.exit()
print(f"RESULT GARBAGE {len(buf)}")
PYEOF
)"
        set -- $(echo "$PROBE_OUT" | grep '^RESULT' | tail -1)
        case "$2" in
          OK)       echo "    OK: nhan duoc $4 HEARTBEAT cua Pixhawk (sysid $5) tren $PX_PORT @ $3" ;;
          BAUD)     echo "!!! Pixhawk tra loi o baud $3 (khong phai $PX_BAUD) -> sua attitude.baudrate trong config.yaml = $3"
                    cp "$PROJECT_DIR/config.yaml" "$PROJECT_DIR/config.yaml.bak-baud"
                    awk -v nb="$3" 'BEGIN{a=0} /^attitude:/{a=1} /^[a-z_]+:/{if($0!~/^attitude:/)a=0}
                         a && /^[ \t]+baudrate:/ && !done {sub(/baudrate:[ \t]*[0-9]+/, "baudrate: " nb); done=1} {print}' \
                         "$PROJECT_DIR/config.yaml.bak-baud" > "$PROJECT_DIR/config.yaml"
                    chown "$RUN_USER:$RUN_GROUP" "$PROJECT_DIR/config.yaml"
                    echo "    Da sua config.yaml: attitude.baudrate = $3 (ban cu: config.yaml.bak-baud)" ;;
          NOBYTES)  echo "!!! KHONG nhan duoc byte nao tu Pixhawk tren $PX_PORT trong 3,5 s. Kiem tra:"
                    echo "      - Pixhawk co nguon chua (pin / USB)? Chi cam nguon Pi thi TELEM2 khong co du lieu"
                    echo "      - Day: chan 8 Pi (TX) -> RX TELEM2, chan 10 Pi (RX) <- TX TELEM2, chan 6 GND <-> GND"
                    echo "      - Pixhawk: SERIAL2_PROTOCOL = 2 (MAVLink2), SERIAL2_BAUD = 115"
                    [ "$REBOOT_NEEDED" = 1 ] && echo "      - Vua sua UART -> reboot roi chay lai script" ;;
          GARBAGE)  echo "!!! Nhan $3 byte nhung khong co goi MAVLink hop le o moi baud thu."
                    echo "      -> SERIAL2_PROTOCOL tren Pixhawk co dung = 2? Day TX/RX co bi nhieu / long GND?"
                    [ "$REBOOT_NEEDED" = 1 ] && echo "      -> Vua sua UART (Bluetooth / console dang chiem) -> reboot roi chay lai script" ;;
          OPENFAIL) echo "!!! Khong mo duoc $PX_PORT: $(echo "$PROBE_OUT" | sed 's/^RESULT OPENFAIL //')" ;;
          NOSERIAL) echo "!!! $PY chua co pyserial" ;;
          *)        echo "    (khong nghe thu duoc: $PROBE_OUT)" ;;
        esac
    fi ;;
  *) echo "    Bo qua (Pixhawk noi qua $PX_PORT)" ;;
esac

systemctl daemon-reload
systemctl enable "$SERVICE"
T_START="$(date '+%Y-%m-%d %H:%M:%S')"
systemctl restart "$SERVICE"
echo "=== 7) Cho main.py ket noi Pixhawk (toi da 25 s) ==="
PX_STATE="?"
for i in $(seq 25); do
    sleep 1
    LOG="$(journalctl -u "$SERVICE" --since "$T_START" --no-pager 2>/dev/null)"
    if echo "$LOG" | grep -q "ĐÃ KẾT NỐI"; then PX_STATE=OK; break; fi
    if echo "$LOG" | grep -q "Chưa kết nối sau 10 s"; then PX_STATE=FAIL; break; fi
done
systemctl --no-pager status "$SERVICE" | head -6 || true
echo "------ log ------"
journalctl -u "$SERVICE" --since "$T_START" --no-pager | grep -vE "INFO|^\[Status\]" | tail -15 || true
case "$PX_STATE" in
  OK)   echo ">>> PIXHAWK DA KET NOI VOI PI <<<" ;;
  FAIL) echo "!!! main.py chua ket noi duoc Pixhawk - xem dong [Pixhawk] o tren (ly do + cach sua)" ;;
  *)    echo "    Chua co ket qua sau 25 s, xem tiep: journalctl -u $SERVICE -f" ;;
esac
[ "$REBOOT_NEEDED" = 1 ] && echo "!!! NHO: sudo reboot de cau hinh UART moi co hieu luc"
sync

cat <<EOF

=== XONG ===
main.py se TU CHAY moi lan cam nguon Pi (khong can man hinh, khong can go lenh).
Tren Mission Planner (noi Pixhawk qua USB/radio):
  - Tab Messages : "OF: Pi optical flow dang chay"
  - Tab Status   : opt_m_x, opt_m_y, opt_qua, rangefinder1
  - Tab Quick    : MAV_OF_X, MAV_OF_Y, MAV_OF_Z, MAV_OF_OK ... (chon component 1-191 neu khong thay)
Log CSV moi lan bay: $PROJECT_DIR/output/session_XXXX_<ngay-gio>_flow.csv

XEM LIVEVIEW (HUD camera + quy dao XYZ) khi chay nen: mo trinh duyet tren laptop / dien thoai
cung mang Wi-Fi voi Pi:
  http://$(hostname -I | awk '{print $1}'):8080      hoac   http://$(hostname).local:8080
Khi cam nguon Pi KHONG mo cua so nao tren Pi (khong can man hinh / VNC).
Kiem tra Pixhawk: journalctl -u $SERVICE -f   -> phai thay dong "[Pixhawk] DA KET NOI"

Xem log truc tiep : journalctl -u $SERVICE -f
Chay tay co HUD   : sudo systemctl stop $SERVICE && python3 main.py   (xong: sudo systemctl start $SERVICE)
Go tu chay        : sudo bash $0 uninstall
EOF
