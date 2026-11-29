# UAV Optical Flow - Raspberry Pi 4 + LiDAR + Pixhawk (bản v13.1-2026.11.14)

## Tìm file theo công việc

- Chạy trên Pi: `main.py`, `config.yaml`, `requirements.txt`.
- Kiểm tra kết nối và thuật toán: `check_*.py`, `test_lidar.py`, `run_selftest.py`, `benchmark_flow.py`.
- Cài tự khởi động: `install_autostart.sh`.
- Tham số bộ điều khiển: [pixhawk/](pixhawk/).
- Hướng dẫn: [sử dụng](docs/HUONG_DAN.md), [khóa vị trí XY](docs/XY_LOCK_README.md).


## Sơ đồ hệ thống
```
Camera Module 3 ─CSI──────► Pi (main.py: optical flow -> X, Y, vận tốc)  [hoặc webcam USB]
LiDAR TF-Luna ─UART3 /dev/ttyAMA3─► Pi (độ cao Z: lọc median, hiệu chỉnh, bù nghiêng)
Pixhawk TELEM2 ◄─UART /dev/ttyAMA0─► Pi (Pixhawk -> Pi: góc nghiêng | Pi -> Pixhawk: OPTICAL_FLOW,
                                          DISTANCE_SENSOR, OF_* values, thông báo)
Pixhawk USB / radio TELEM1 ──► Mission Planner (laptop)
```

## Danh sách file
| File | Công dụng |
|---|---|
| `main.py` | Chương trình chính (HUD, cửa sổ tọa độ 3D XYZ, gửi kết quả lên Pixhawk) |
| `config.yaml` | Toàn bộ cấu hình: cổng, camera, LiDAR, Pixhawk, gửi MAVLink |
| `core/camera_reader.py` | Đọc Camera Module 3 (CSI, Picamera2) hoặc webcam USB (MJPG) |
| `core/optical_flow.py`, `core/flow_filter.py` | Lucas-Kanade + lọc điểm, kiểm tra độ sáng/độ nét |
| `core/lidar_reader.py` | Đọc LiDAR TF (tự kết nối lại, median, offset/scale) |
| `core/attitude_reader.py` | Đọc HEARTBEAT/ATTITUDE từ Pixhawk, bù nghiêng, COMMAND_ACK |
| `core/mavlink_sender.py` | Gửi OPTICAL_FLOW, DISTANCE_SENSOR, NAMED_VALUE_FLOAT, STATUSTEXT lên Pixhawk |
| `core/logger.py`, `core/trajectory_view.py` | Ghi CSV + HUD, cửa sổ tọa độ 3D |
| `check_pipeline.py` | **Kiểm tra cả chuỗi** Camera/LiDAR -> Pi -> Pixhawk -> Mission Planner |
| `check_pixhawk.py` | Kiểm tra riêng Pixhawk (`--send-test`, hỗ trợ `udp:`) |
| `check_uart.py` | Tìm/sửa xung đột cổng UART (getty, chương trình khác) |
| `test_lidar.py` | Test LiDAR riêng, dò baudrate, tính hệ số hiệu chỉnh `--fit` |
| `run_selftest.py` | 6 bài tự kiểm tra thuật toán (không cần phần cứng) |
| `install_autostart.sh` | **Cài 1 lần**: main.py tự chạy mỗi khi cắm nguồn Pi (dịch vụ systemd) |
| `setup_mavlink_router.sh` | (Tùy chọn) dùng chung Pixhawk cho nhiều chương trình qua UDP |
| `pixhawk/pixhawk_telem2.param` | SERIAL2_PROTOCOL = 2, SERIAL2_BAUD = 115 |
| `pixhawk/pixhawk_opticalflow.param` | FLOW_TYPE = 5 (Pixhawk nhận Pi là cảm biến optical flow) |
| `pixhawk_rangefinder_mavlink.param` | RNGFND1_TYPE = 10, RNGFND1_ORIENT = 25 (LiDAR làm rangefinder) |

## Cài đặt & chạy (làm theo thứ tự)
1. Pi: `/boot/firmware/config.txt` có `enable_uart=1`, `dtoverlay=disable-bt`, `dtoverlay=uart3`; tắt serial console
   (`sudo python3 check_uart.py --fix`), rồi `sudo reboot`.
2. `pip install -r requirements.txt` (hoặc ít nhất: opencv-python numpy pyyaml pyserial).
   Camera Module 3: `sudo apt install -y python3-picamera2` (venv phải tạo với `--system-site-packages`).
   Thử camera: `rpicam-hello --list-cameras` phải thấy `imx708`.
3. Pixhawk (Mission Planner -> Full Parameter List -> Load from file): nạp 3 file `.param`, Write, khởi động lại Pixhawk.
   Firmware 4.7: `RNGFND1_MIN = 0.2`, `RNGFND1_MAX = 10` (mét); không chặn chuyển tiếp MAVLink (MAVn_OPTIONS bit 1 = 0).
4. Mission Planner nối Pixhawk qua USB/radio (KHÔNG mở /dev/ttyAMA0 trên Pi). Tắt `pixhawk_logger` / mavlink-router nếu có.
5. `python3 run_selftest.py` -> `python3 check_pipeline.py` -> `python3 main.py`
   (dòng đầu phải là `v13.1-2026.11.14`; nếu thiếu/cũ file nào, main.py báo tên file).

## Camera Module 3 (CSI)
* `config.yaml` -> `camera.source: "picam"` (webcam USB: `"0"`; `"auto"`: có camera CSI thì dùng, không thì USB).
* Camera CSI không đọc được bằng `cv2.VideoCapture(0)` -> code đọc qua Picamera2 (`core/camera_reader.py`, `PiCamGrabber`).
* Chụp chế độ cảm biến 2304x1296 (giữ toàn bộ góc nhìn) rồi thu về 640x360, khóa 30 fps.
* Tiêu cự: bản thường `fx = fy = 3386` @ `fx_calib_width: 4608` (~470 px tại 640). Bản Wide: 1964.
* Lấy nét: `picam.af_mode: continuous` (mặc định). Nếu ảnh "thở" (nét/mờ liên tục) làm dao động flow,
  đổi `manual` + `lens_position` = 1 / độ cao bay (m), vd. bay 2 m -> 0.5.
* Phơi sáng: `picam.exposure_us: auto` + `ae_exposure_mode: short` (ít nhòe). Trong nhà tối có thể đặt cố định 10000.
* Mốc thời gian lấy từ cảm biến -> `latency_ms` không còn dùng với camera CSI.
* Hướng ảnh: cạnh trên ảnh phải là mũi drone. Sai thì dùng `picam.hflip` / `picam.vflip`
  rồi kiểm tra lại dấu `opt_m_x/opt_m_y` như mục 7 (`flow_flip_x/y`, `flow_swap_xy`).
* Kiểm tra: `python3 check_pipeline.py` (mục 1 hiện "Camera Module 3: 640x360 @ ~30 fps").

## Tự chạy khi cắm nguồn Pi (không cần gõ lệnh)
Làm **một lần** sau khi bước 1-5 ở trên đã chạy được bằng tay:
```bash
cd ~/uav_optical_flow            # thư mục chứa main.py trên Pi
sudo bash install_autostart.sh
```
Từ đó: cắm nguồn Pi + Pixhawk -> sau ~30 s `main.py` tự chạy (không màn hình) -> mở Mission Planner,
Connect Pixhawk là thấy dữ liệu. Tab Messages hiện `OF: Pi optical flow dang chay` là Pi đã chạy.
* Lỗi / rút camera, LiDAR, Pixhawk -> chương trình tự kết nối lại; nếu bị thoát thì systemd chạy lại sau 3 s.
* Camera không có hình: Messages báo `OF: khong co hinh tu camera`, `MAV_OF_OK = 0`.
* Mỗi lần bật tạo log mới: `output/session_0001_<ngày-giờ>_flow.csv`, `session_0002_...` (không ghi đè).
* Xem log: `journalctl -u uav-optical-flow -f` | trạng thái: `sudo bash install_autostart.sh status`
* Muốn chạy tay có cửa sổ HUD: `sudo systemctl stop uav-optical-flow` rồi `python3 main.py`
  (xong thì `sudo systemctl start uav-optical-flow`). KHÔNG chạy 2 bản `main.py` cùng lúc (tranh cổng UART).
* Gỡ tự chạy: `sudo bash install_autostart.sh uninstall`.
* Dùng venv: script tự nhận `venv/` hoặc `.venv/` trong thư mục dự án, hoặc `sudo PYTHON=/đường/dẫn/python bash install_autostart.sh`.
* Sửa `config.yaml` xong: `sudo systemctl restart uav-optical-flow`.

## Xem trên Mission Planner
* Tab Status: `opt_m_x`, `opt_m_y`, `opt_qua` (optical flow do Pixhawk báo, cần FLOW_TYPE = 5), `rangefinder1` (LiDAR, cm).
* Tab Quick: `MAV_OF_X`, `MAV_OF_Y`, `MAV_OF_Z`, `MAV_OF_VX`, `MAV_OF_VY`, `MAV_OF_RX`, `MAV_OF_RY`, `MAV_OF_QUAL`...
  (chọn component `1-191` dưới nút Connect nếu không thấy). Tab Messages: "OF: mat tracking / tracking OK".
* Optical flow CHƯA dùng để bay: chỉ bật EK3_SRC1_VELXY = 5 sau khi kiểm tra lắc roll/pitch đạt (xem mục 7).

## Phím tắt khi chạy main.py
`q` thoát | `r` đặt lại gốc X/Y | `c` xóa vết | `a d w s` / kéo chuột: xoay 3D | `v` đổi góc nhìn

---

# Lịch sử thay đổi chi tiết
# HỆ THỐNG ƯỚC TÍNH VẬN TỐC & DỊCH CHUYỂN UAV (OPTICAL FLOW + LIDAR)

Bộ mã nguồn được tích hợp và chuẩn hóa dành cho thử nghiệm trên Raspberry Pi 1

---

## 1. Cấu trúc thư mục dự án

```text
.
├── config.yaml          # File cấu hình tham số camera, LiDAR, bộ lọc
├── main.py              # Chương trình thực thi chính (HUD & Data Logger)
├── run_selftest.py      # Bộ kiểm thử tự động (Internal Validation)
├── requirements.txt     # Danh sách thư viện Python cần thiết
├── README.md            # Hướng dẫn vận hành & bàn giao
├── core/
│   ├── camera_reader.py # Luồng đọc ảnh đa luồng (LiveSource)
│   ├── lidar_reader.py  # Đọc gói tin TF-Mini & Đồng bộ thời gian (Time-Sync)
│   ├── optical_flow.py  # Thuật toán Lucas-Kanade & Cơ chế Reseeding
│   ├── flow_filter.py   # Lọc 3 lớp (LK, FB, MAD) & Kiểm tra độ nét khung ảnh
│   └── logger.py        # Hiển thị HUD & Ghi file nhật ký CSV
└── output/              # Thư mục lưu nhật ký đo đạc (CSV log)
```

---

## 2. Các bước cài đặt trên Raspberry Pi 1

### Bước 2.1: Cài đặt môi trường & Thư viện
Mở Terminal trên Pi 1, di chuyển vào thư mục dự án và thực thi lệnh:

```bash
pip install -r requirements.txt
```

### Bước 2.2: Kiểm tra cấu hình phần cứng trong `config.yaml`
Mở file `config.yaml` và kiểm tra các thông số kết nối thực tế trên Pi 1:

1. **Cảm biến LiDAR (TF-Mini):**
   * Chạy với cảm biến thật: Đặt `mock: false`.
   * Cổng Serial kết nối: Đặt `port: "/dev/ttyUSB0"` (hoặc `/dev/ttyAMA0` tùy thiết lập cổng trên Pi 1).
   * Tốc độ Baud: `baudrate: 115200`.

2. **Camera:**
   * Chỉ số camera kết nối: `cam: "0"` (hoặc đường dẫn thiết bị `/dev/video0`).
   * Tiêu cự giả định: `fx: 1400.0`, `fy: 1400.0`.

---

## 3. Khởi chạy và Thử nghiệm

### Bước 3.1: Chạy kiểm thử tự động (Self-Test)
Trước khi nối phần cứng thực tế, chạy bài kiểm thử để xác nhận logic hệ thống:

```bash
python run_selftest.py
```
*Yêu cầu:* Xuất hiện thông báo `=== TẤT CẢ 4 BÀI TEST CHẠY THÀNH CÔNG HOÀN TOÀN ===`.

### Bước 3.2: Chạy chương trình thời gian thực
Thực thi ứng dụng xử lý chính:

```bash
python main.py
```

---
---

## 4. Cập nhật: FPS 30 & đọc LiDAR thật

**FPS (trước ~5 fps):**
* Camera chụp `1280x720` nén **MJPG** (`camera.fourcc`). Ảnh 1920x1080 không nén qua USB 2.0 chỉ được ~5 fps.
* Optical flow xử lý ở `camera.proc_width: 640`. fx/fy tự quy đổi theo `fx_calib_width` (giữ nguyên 1400 @ 1920).
* Máy yếu (Pi 3, Pi Zero): giảm `proc_width` xuống 480 hoặc 320, hoặc chụp `640x480`.
* Khi chạy, dòng `[Camera] Mở thành công: ...` cho biết độ phân giải/fps/định dạng camera thực sự nhận.

**LiDAR thật (`mock: false`):**
* `port: "auto"` tự dò cổng: Pi `/dev/serial0`, `/dev/ttyAMA0`, `/dev/ttyUSB0`…; Windows `COMx`.
* Lý do lỗi hiển thị trên HUD:
  * `LIDAR_NO_PYSERIAL`: chạy `pip install pyserial`
  * `LIDAR_PORT_ERROR`: sai cổng / thiếu quyền (`sudo usermod -aG dialout $USER`) / UART chưa bật (`raspi-config`)
  * `LIDAR_WEAK_SIGNAL`: có dữ liệu nhưng cường độ < 100 (quá gần, bề mặt hấp thụ, bị che)
  * `LIDAR_DATA_TOO_OLD`: LiDAR ngừng gửi hoặc gửi chậm
* Test LiDAR riêng: `python test_lidar.py --port /dev/serial0` (xem `--help`).

---

## 5. Raspberry Pi 4: LiDAR mất dữ liệu & FPS 15

**LiDAR đo một lúc rồi ngừng** (log: `device reports readiness to read but returned no data`):
Serial console của Linux đang đọc chung cổng UART với LiDAR. Tắt nó đi (làm 1 lần):
```bash
sudo raspi-config        # Interface Options -> Serial Port -> login shell: No, hardware: Yes
sudo systemctl disable --now serial-getty@ttyS0.service serial-getty@ttyAMA0.service serial-getty@serial0.service
sudo reboot
```
Kiểm tra: `cat /proc/cmdline` KHÔNG được có `console=serial0` hoặc `console=ttyS0`.
Không chạy `test_lidar.py` cùng lúc với `main.py`.
Nên thêm `dtoverlay=disable-bt` vào `/boot/firmware/config.txt` để dùng UART chuẩn (PL011) thay cho mini-UART.

**FPS:** camera chụp thẳng 640x360 (`camera.width/height`), preview vẽ 15 lần/giây (`logging.preview_fps`).
Cài `sudo apt install v4l-utils` để code tắt chế độ webcam tự hạ xuống 15 fps khi phòng tối.
Dòng `[Stats]` in mỗi 5 s: nếu `Camera` ~15 fps thì nghẽn ở camera (thiếu sáng / độ phân giải),
nếu `Camera` ~30 nhưng `Xử lý` thấp thì giảm `proc_width` hoặc tắt `preview`.

---

## 6. Chuỗi truyền dữ liệu (v12)

```
Camera USB ──────────────► Pi (main.py: optical flow X/Y)
LiDAR  ──UART3 /dev/ttyAMA3──► Pi (độ cao Z)
Pixhawk TELEM2 ◄──UART /dev/ttyAMA0──► Pi   (Pixhawk gửi góc nghiêng; Pi gửi kết quả)
Pixhawk ──USB hoặc radio TELEM1──► Mission Planner
```

**Pixhawk** (Mission Planner → Config → Full Parameter List → Load from file):
* `pixhawk/pixhawk_telem2.param`: `SERIAL2_PROTOCOL = 2`, `SERIAL2_BAUD = 115`
* Không chặn chuyển tiếp: `SERIAL2_OPTIONS` bit 10 = 0 (firmware ≤ 4.6) hoặc `MAVn_OPTIONS` bit 1 = 0 (firmware 4.7+)
* Tùy chọn `pixhawk_rangefinder_mavlink.param`: `RNGFND1_TYPE = 10`, `RNGFND1_ORIENT = 25`, rồi
  `RNGFND1_MIN_CM = 10`, `RNGFND1_MAX_CM = 1000` (≤ 4.6) hoặc `RNGFND1_MIN = 0.1`, `RNGFND1_MAX = 10` (4.7+).
  ⚠️ Bật rangefinder thì Copter dùng nó để bám độ cao ở ALT_HOLD/LOITER.

**Mission Planner** phải nối Pixhawk qua USB hoặc radio, KHÔNG mở /dev/ttyAMA0 trên Pi.
Giá trị từ Pi: tab Quick → `MAV_OF_X`, `MAV_OF_Y`, `MAV_OF_Z`, ... (nếu không thấy: chọn component `1-191`
ở ô ngay dưới nút Connect). Thông báo: tab Messages. LiDAR (khi RNGFND1_TYPE = 10): tab Status → `rangefinder1`.

**Kiểm tra cả chuỗi bằng 1 lệnh:** `python3 check_pipeline.py` (tắt main.py trước).
Khi chạy main.py, dòng `[Pipeline]` mỗi 5 s cho biết từng chặng OK hay lỗi.

## 7. Optical flow hiện trên Mission Planner (opt_m_x, opt_m_y, opt_qua) - v13

Pi gửi gói OPTICAL_FLOW mỗi khung hình -> Pixhawk nhận Pi là cảm biến optical flow.
* Pixhawk: `FLOW_TYPE = 5` (file `pixhawk/pixhawk_opticalflow.param`) rồi KHỞI ĐỘNG LẠI Pixhawk.
* Mission Planner tab Status: `opt_m_x`, `opt_m_y` (rad/s, dòng quang đã trừ gyro), `opt_qua` (0-255).
  `opt_x`, `opt_y` có thể luôn 0 (Pixhawk gửi dạng số nguyên).
* Kiểm tra chiều/tỉ lệ: đặt camera nhìn mặt sàn có hoa văn, lắc drone bằng tay quanh trục roll rồi pitch
  (không dịch chuyển). Đúng thì opt_m_x / opt_m_y dao động quanh 0, nhỏ hơn nhiều so với tốc độ lắc.
  Nếu lớn và cùng nhịp lắc: thử `flow_flip_x` / `flow_flip_y` (config.yaml). Tinh chỉnh: FLOW_FXSCALER / FYSCALER.
* Tab Quick: `MAV_OF_RX`, `MAV_OF_RY` = tốc độ dòng quang Pi đã gửi (rad/s) để đối chiếu.
* CHƯA dùng để bay: EKF chỉ dùng khi đặt EK3_SRC1_VELXY = 5 - làm theo trang "Optical Flow Sensor Testing
  and Setup" của ArduPilot sau khi đã kiểm tra kỹ.
