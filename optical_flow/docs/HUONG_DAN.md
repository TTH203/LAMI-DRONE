# uav_optical_flow_2 — cắm nguồn là tự chạy, xem liveview qua web

## Khác gì so với `uav_optical_flow`

| Vấn đề ở bản cũ | Bản `_2` sửa thế nào |
|---|---|
| `install_autostart.sh` chỉ **cảnh báo** UART sai (thiếu `enable_uart=1` / `dtoverlay=disable-bt`, serial console bật) chứ không sửa → `/dev/ttyAMA0` có thể đang nối với chip Bluetooth, không phải chân GPIO14/15 → Pi không nghe được Pixhawk | Script **tự sửa** `config.txt`, `cmdline.txt`, tắt `serial-getty`, `hciuart`, `ModemManager` (có bản sao `.bak-uav`), báo khi cần reboot |
| `setup_mavlink_router.sh` (cách C cũ) cài `mavlink-router` giữ `/dev/ttyAMA0` mỗi lần khởi động, trong khi `config.yaml` lại đọc thẳng `/dev/ttyAMA0` → 2 chương trình chia nhau từng byte, hỏng gói MAVLink | Script tự tắt `mavlink-router` khi `config.yaml` nối thẳng UART; bỏ file `setup_mavlink_router.sh` khỏi bản này |
| Dịch vụ cũ (`pixhawk_logger`, `mavproxy`), bản tự chạy desktop (`run_desktop.sh`), `main.py` của thư mục cũ vẫn chạy song song | Script tắt hẳn các dịch vụ đó, gỡ autostart desktop, dừng mọi `main.py` của các thư mục `uav_optical_flow*` |
| `main.py` không chặn chạy 2 bản cùng lúc | Chỉ 1 bản chạy (khóa `/tmp/uav_optical_flow.lock`), cổng Pixhawk mở **độc quyền** |
| Không biết vì sao chưa kết nối | Script **nghe thử Pixhawk** trước khi bật (kiểm CRC gói HEARTBEAT, tự dò baud và sửa `config.yaml` nếu lệch); `main.py` in lý do sau 10 s |
| Có popup OpenCV trên Pi | `show_video: false`, `show_trajectory: false`, dịch vụ chạy `--no-display`; chỉ xem qua web |
| `pixhawk_rangefinder_mavlink.param` (RNGFND1_TYPE = 10: LiDAR cắm Pi) mâu thuẫn với `lidar.source: "pixhawk"` | Thay bằng `pixhawk_lidar_telem1.param` (LiDAR cắm TELEM1 Pixhawk) |

## Cài trên Pi

```
# chép cả thư mục uav_optical_flow_2 sang /home/raspberrypi4/ rồi:
cd ~/uav_optical_flow_2
sync
ls -la main.py core/*.py          # kích thước phải khác 0
sudo bash install_autostart.sh
```

- Thấy `CAN KHOI DONG LAI PI` → `sudo reboot`, rồi chạy lại `sudo bash install_autostart.sh` một lần.
- Thành công khi thấy `>>> PIXHAWK DA KET NOI VOI PI <<<`.
- Từ đó cắm nguồn Pi (Pixhawk cũng phải có nguồn) là `main.py` tự chạy, không mở cửa sổ nào trên Pi.

## Xem liveview

Trình duyệt trên laptop / điện thoại cùng Wi-Fi với Pi: **http://&lt;ip-cua-pi&gt;:8080** (ví dụ `http://192.168.88.171:8080`) hoặc `http://raspberrypi4.local:8080`.
Lưu ý gõ `http://`, không phải `https://`.

## Tham số Pixhawk (Mission Planner → Config → Full Parameter List → Load from file → Write Params → reboot Pixhawk)

- `pixhawk_telem2.param`: TELEM2 nối Pi — `SERIAL2_PROTOCOL = 2`, `SERIAL2_BAUD = 115`
- `pixhawk_lidar_telem1.param`: TF-Luna cắm TELEM1 Pixhawk — `SERIAL1_PROTOCOL = 9`, `SERIAL1_BAUD = 115`, `RNGFND1_TYPE = 20`, `RNGFND1_ORIENT = 25`, `RNGFND1_MIN = 0.2`, `RNGFND1_MAX = 8` (firmware cũ hơn 4.6: dùng `RNGFND1_MIN_CM = 20`, `RNGFND1_MAX_CM = 800`)
- `pixhawk_opticalflow.param`: `FLOW_TYPE = 5` (chỉ bật khi đã thử lắc tại chỗ)

## Lệnh hay dùng

```
journalctl -u uav-optical-flow -f        # log trực tiếp, phải có dòng "[Pixhawk] ĐÃ KẾT NỐI"
sudo bash install_autostart.sh status
sudo systemctl stop uav-optical-flow     # trước khi chạy check_pixhawk.py / test_lidar.py
sudo systemctl start uav-optical-flow
sudo shutdown -h now                     # tắt Pi đúng cách trước khi rút nguồn (tránh file 0 byte)
```
