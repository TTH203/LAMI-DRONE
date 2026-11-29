#!/usr/bin/env python3
"""
check_uart.py - Kiem tra (va sua) xung dot cong UART tren Raspberry Pi cho LiDAR.

  sudo python3 check_uart.py          # Chi kiem tra, khong thay doi gi
  sudo python3 check_uart.py --fix    # Kiem tra + tu sua (co sao luu file he thong), sau do reboot

Kiem tra:
  1. /dev/serial0 tro toi cong nao (PL011 ttyAMA0 hay mini-UART ttyS0)
  2. Kernel console co dang dung UART khong (/proc/cmdline, cmdline.txt)
  3. Dich vu serial-getty co dang chay tren UART khong
  4. Tien trinh nao dang mo cong UART (main.py cu, test_lidar.py, minicom, getty...)
  5. config.txt: enable_uart / dtoverlay=disable-bt
  6. User hien tai co trong nhom dialout khong
"""
import os
import re
import sys
import glob
import time
import shutil
import signal
import subprocess

RED, GRN, YEL, RST = "\033[91m", "\033[92m", "\033[93m", "\033[0m"
UART_NAMES = ["serial0", "ttyS0", "ttyAMA0"]
problems = []


def ok(msg):
    print(f"  {GRN}[OK]{RST} {msg}")


def bad(msg, fix=None):
    print(f"  {RED}[LOI]{RST} {msg}")
    problems.append((msg, fix))


def warn(msg):
    print(f"  {YEL}[!]{RST} {msg}")


def run(cmd):
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        return r.returncode, (r.stdout + r.stderr).strip()
    except Exception as e:
        return 1, str(e)


def boot_file(name):
    for p in (f"/boot/firmware/{name}", f"/boot/{name}"):
        if os.path.isfile(p):
            return p
    return None


def uart_devices():
    devs = set()
    for n in UART_NAMES:
        p = f"/dev/{n}"
        if os.path.exists(p):
            devs.add(os.path.realpath(p))
    return devs


def check_mapping():
    print("\n1) Anh xa cong UART")
    if not os.path.exists("/dev/serial0"):
        bad("/dev/serial0 khong ton tai -> UART chua bat (enable_uart=1)", "enable_uart")
        return
    real = os.path.realpath("/dev/serial0")
    print(f"     /dev/serial0 -> {real}")
    if os.path.exists("/dev/serial1"):
        print(f"     /dev/serial1 -> {os.path.realpath('/dev/serial1')} (Bluetooth)")
    if real.endswith("ttyS0"):
        warn("serial0 dang dung mini-UART (ttyS0): baudrate phu thuoc xung CPU, de mat goi. "
             "Nen them dtoverlay=disable-bt")
    else:
        ok("serial0 dung UART chuan PL011 (ttyAMA0)")


def check_cmdline():
    print("\n2) Kernel console tren UART")
    cur = open("/proc/cmdline").read()
    hits = [t for t in cur.split() if re.match(r"console=(serial0|ttyS0|ttyAMA0)", t)]
    if hits:
        bad(f"Kernel dang dung UART lam console: {' '.join(hits)}", "cmdline")
    else:
        ok("Kernel khong dung UART lam console")


def check_getty():
    print("\n3) Dich vu serial-getty (dang nhap qua UART)")
    found = False
    for n in UART_NAMES:
        svc = f"serial-getty@{n}.service"
        _, active = run(["systemctl", "is-active", svc])
        _, enabled = run(["systemctl", "is-enabled", svc])
        if active == "active" or enabled == "enabled":
            found = True
            bad(f"{svc}: {active}/{enabled}", "getty")
    if not found:
        ok("Khong co serial-getty tren UART")


def processes_on_uart():
    devs = uart_devices()
    me = os.getpid()
    users = {}
    no_perm = False
    for pid_dir in glob.glob("/proc/[0-9]*"):
        pid = int(os.path.basename(pid_dir))
        if pid == me:
            continue
        try:
            fds = os.listdir(f"{pid_dir}/fd")
        except PermissionError:
            no_perm = True
            continue
        except FileNotFoundError:
            continue
        for fd in fds:
            try:
                target = os.readlink(f"{pid_dir}/fd/{fd}")
            except OSError:
                continue
            if target in devs:
                try:
                    cmd = open(f"{pid_dir}/cmdline").read().replace("\0", " ").strip()
                except OSError:
                    cmd = "?"
                users[pid] = (target, cmd)
    return users, no_perm


def check_processes():
    print("\n4) Tien trinh dang mo cong UART")
    users, no_perm = processes_on_uart()
    if no_perm:
        warn("Khong du quyen xem tien trinh cua user khac -> chay lai voi sudo de ket qua day du")
    if users:
        for pid, (dev, cmd) in users.items():
            bad(f"PID {pid} dang giu {dev}: {cmd[:90]}", ("kill", pid))
    else:
        ok("Khong co tien trinh nao dang mo cong UART")

    # Tien trinh Python lien quan dang chay ngam (ke ca khi khong giu cong)
    _, out = run(["pgrep", "-af", r"main\.py|test_lidar\.py|minicom|screen /dev/tty|picocom"])
    lines = [l for l in out.splitlines() if l.strip() and "check_uart" not in l]
    for l in lines:
        pid = int(l.split()[0])
        if pid not in users and pid != os.getpid():
            warn(f"Dang chay ngam: {l[:100]}")


def check_config_txt():
    print("\n5) config.txt")
    p = boot_file("config.txt")
    if not p:
        warn("Khong tim thay config.txt")
        return
    txt = open(p).read()
    active = [l.strip() for l in txt.splitlines() if l.strip() and not l.strip().startswith("#")]
    if "enable_uart=1" in active:
        ok("enable_uart=1")
    else:
        bad("Chua co enable_uart=1", "enable_uart")
    model = open("/proc/device-tree/model").read() if os.path.exists("/proc/device-tree/model") else ""
    if "Pi 5" in model:
        if "dtparam=uart0=on" not in active:
            warn("Pi 5: nen them dtparam=uart0=on va dung /dev/ttyAMA0")
    elif any(l.startswith("dtoverlay=disable-bt") or l.startswith("dtoverlay=pi3-disable-bt") for l in active):
        ok("dtoverlay=disable-bt (UART chuan PL011 cho GPIO14/15)")
    else:
        bad("Chua co dtoverlay=disable-bt -> dang dung mini-UART kem on dinh", "disable_bt")


def check_group():
    print("\n6) Quyen truy cap")
    import pwd
    user = os.environ.get("SUDO_USER") or pwd.getpwuid(os.getuid()).pw_name
    _, groups = run(["id", "-nG", user]) if user else (1, "")
    if "dialout" in groups.split():
        ok(f"User '{user}' thuoc nhom dialout")
    else:
        bad(f"User '{user}' chua thuoc nhom dialout", ("dialout", user))


def backup(path):
    b = f"{path}.bak_{time.strftime('%Y%m%d_%H%M%S')}"
    shutil.copy2(path, b)
    print(f"     sao luu: {b}")


def apply_fixes():
    if os.geteuid() != 0:
        print(f"\n{RED}Can chay voi sudo de sua: sudo python3 check_uart.py --fix{RST}")
        sys.exit(1)
    print("\n=== DANG SUA ===")
    need_reboot = False
    kinds = {f if isinstance(f, str) else f[0] for _, f in problems if f}

    for _, f in problems:
        if isinstance(f, tuple) and f[0] == "kill":
            pid = f[1]
            try:
                os.kill(pid, signal.SIGTERM)
                print(f"  Da dung PID {pid}")
            except OSError as e:
                print(f"  Khong dung duoc PID {pid}: {e}")
        if isinstance(f, tuple) and f[0] == "dialout":
            run(["usermod", "-aG", "dialout", f[1]])
            print(f"  Da them {f[1]} vao nhom dialout (dang xuat/dang nhap lai)")
            need_reboot = True

    if "getty" in kinds:
        for n in UART_NAMES:
            run(["systemctl", "disable", "--now", f"serial-getty@{n}.service"])
            run(["systemctl", "mask", f"serial-getty@{n}.service"])
        print("  Da tat va khoa serial-getty tren UART")

    if "cmdline" in kinds:
        p = boot_file("cmdline.txt")
        if p:
            backup(p)
            s = open(p).read()
            s2 = re.sub(r"\s*console=(serial0|ttyS0|ttyAMA0),\d+", "", s)
            open(p, "w").write(s2)
            print(f"  Da xoa console UART khoi {p}")
            need_reboot = True

    if kinds & {"enable_uart", "disable_bt"}:
        p = boot_file("config.txt")
        if p:
            backup(p)
            add = []
            txt = open(p).read()
            if "enable_uart" in kinds:
                add.append("enable_uart=1")
            if "disable_bt" in kinds:
                add.append("dtoverlay=disable-bt")
                run(["systemctl", "disable", "hciuart"])
            with open(p, "a") as f:
                f.write("\n# Them boi check_uart.py cho LiDAR\n[all]\n" + "\n".join(add) + "\n")
            print(f"  Da them vao {p}: {', '.join(add)}")
            need_reboot = True

    if need_reboot:
        print(f"\n{YEL}==> Can khoi dong lai: sudo reboot{RST}")
        print("    Sau reboot chay lai: sudo python3 check_uart.py  (phai khong con [LOI])")


def main():
    fix = "--fix" in sys.argv
    if not sys.platform.startswith("linux"):
        print("Script nay chay tren Raspberry Pi / Linux.")
        return
    print("=== KIEM TRA CONG UART CHO LIDAR ===")
    if os.geteuid() != 0:
        warn("Nen chay voi sudo de thay het tien trinh (vd getty chay bang root)")
    check_mapping()
    check_cmdline()
    check_getty()
    check_processes()
    check_config_txt()
    check_group()

    print("\n=== KET LUAN ===")
    if not problems:
        print(f"{GRN}Cong UART sach, khong co gi dung chung. Neu van loi -> kiem tra day TX/RX/GND.{RST}")
        return
    for msg, _ in problems:
        print(f"  - {msg}")
    if fix:
        apply_fixes()
    else:
        print(f"\nDe tu sua: {YEL}sudo python3 check_uart.py --fix{RST}")


if __name__ == "__main__":
    main()
