# uav_optical_flow_2_xylock — khóa VỊ TRÍ X-Y khi cất cánh

Bản này giống hệt `uav_optical_flow_2`, chỉ thêm phần khóa vị trí X-Y. Bản cũ không bị sửa.

## Bản cũ thiếu gì

* Pi chỉ gửi `OPTICAL_FLOW` (tốc độ góc dòng quang) -> EKF3 chỉ có **nguồn vận tốc** (`EK3_SRC1_VELXY = 5`),
  **không có nguồn vị trí** (`EK3_SRC1_POSXY = 0`). LOITER chỉ triệt tiêu vận tốc, vị trí trôi dần.
* `OF_X / OF_Y` (Pi tự tính) chỉ gửi lên Mission Planner để XEM (`NAMED_VALUE_FLOAT`), Pixhawk không dùng.
* Lúc cất cánh: LiDAR trên đất đọc 0.10 m < `min_dist_m` 0.2 m -> `LIDAR_OUT_OF_BOUNDS` -> Pi bỏ hết số đo,
  X-Y đứng im giả (log session_0033: 1117 khung liền, dù chất lượng ảnh 0.92). Đúng pha dễ trôi nhất thì mù.

## Bản mới làm gì (`core/position_lock.py`)

1. Tích phân quãng đường X-Y từ optical flow (đã bù xoay gyro), quay sang khung Bắc-Đông bằng yaw Pixhawk.
2. Gốc (0, 0) = điểm drone đứng lúc **ARM**. Khi DISARM giữ cố định 0.
3. Sát đất (LiDAR < 0.2 m) vẫn đo, dùng độ cao kẹp `ground_alt_m`..0.2 m; ảnh không đo được thì coi vận tốc = 0.
4. Gửi `VISION_POSITION_ESTIMATE` 30 Hz -> EKF3 có vị trí -> LOITER / POSHOLD kéo về đúng điểm cất cánh.
5. Trên cao mất tracking > 0.5 s -> ngừng gửi vị trí, EKF quay về dùng vận tốc flow như bản cũ.
6. Tự gửi `SET_GPS_GLOBAL_ORIGIN` khi DISARM (ExternalNav không GPS cần gốc EKF).

## Pixhawk

Nạp `pixhawk_xy_poslock.param` (Config -> Full Parameter List -> Load from file -> Write Params) rồi **khởi động lại Pixhawk**:
`VISO_TYPE = 1`, `VISO_DELAY_MS = 50`, `VISO_POS_M_NSE = 0.1`, `EK3_SRC1_POSXY = 6`, `EK3_SRC1_VELXY = 5`, `FLOW_TYPE = 5`.

Nếu Mission Planner báo lỗi pre-arm về nguồn EKF (ghép vị trí ExtNav + vận tốc flow không được chấp nhận
trên firmware của bạn): đặt `EK3_SRC1_VELXY = 6` và `position_lock.send_vision_speed: true` trong `config.yaml`.

## Kiểm tra trước khi bay (bắt buộc)

1. Chạy `main.py`, log phải có `[XY LOCK] BẬT` và `[XY LOCK] DISARMED_HOLD`.
2. Mission Planner -> tab Messages không còn `PreArm: VisOdom not healthy`; trên bản đồ / HUD EKF có vị trí.
3. Tab Quick: `MAV_PL_N`, `MAV_PL_E` (cm), `MAV_PL_ST` (2 = DISARMED, 3 = GROUND_LOCK, 4 = AIR_TRACK, 5 = AIR_HOLD, 6 = LOST).
4. **Kiểm tra chiều (quan trọng nhất)**: ARM bằng tay (không cánh quạt hoặc tháo cánh), cầm drone ở ~0.5 m,
   mũi hướng Bắc, đưa về phía trước 50 cm -> `PL_N` tăng ~+50; sang phải -> `PL_E` tăng.
   Quay mũi hướng Đông rồi đưa về trước -> `PL_E` tăng. Sai dấu -> sửa `position_lock.sign_fwd / sign_right`
   (hoặc `swap_xy`). Sai dấu mà bay sẽ bị kéo xa ra (toilet-bowl / văng).
5. Bay thử LOITER thấp có dây buộc, sẵn sàng chuyển STABILIZE / ALT_HOLD.

Tắt hẳn tính năng: `position_lock.enabled: false` (hành vi y như bản cũ).

CSV có thêm cột: `pl_state, pl_n_cm, pl_e_cm, yaw_deg, armed`.

---

# Nút điều khiển trên web + log tự chạy theo chuyến bay

## Trang web http://<ip-pi>:8080

* **Optical flow: BẬT/TẮT** — TẮT thì Pi ngừng gửi `OPTICAL_FLOW` và vị trí XY cho Pixhawk (Pi vẫn tính để xem HUD,
  CSV có cột `of_on`). Đang ARM thì trang web hỏi xác nhận vì LOITER sẽ mất vị trí/vận tốc. Mission Planner
  báo `OF: TAT optical flow (web)` / `OF: BAT optical flow (web)`.
* **TẮT NGUỒN PI** — chỉ chạy khi Pixhawk đã DISARM và không đang bay; nếu không, trang web báo từ chối.
  Pi đóng file log, ghi xuống thẻ nhớ rồi mới `poweroff`. Đợi đèn xanh trên Pi tắt hẳn (~15 s) rồi mới rút nguồn.
  Cần chạy lại `sudo bash install_autostart.sh` một lần để cấp quyền tắt máy (`/etc/sudoers.d/uav-optical-flow`).
* Dòng trạng thái cập nhật mỗi giây: Pixhawk, ARM, Z, khóa XY, log đang ghi file nào.
* Muốn chặn người khác cùng Wi-Fi bấm nút: đặt `web_control.token: "1234"` (trình duyệt hỏi mã 1 lần).

## Log bay (`flight_log` trong config.yaml)

* Không ghi gì khi drone đứng trên đất. Cất cánh (LiDAR cao hơn mặt đất 5 cm, giữ 0.2 s) -> mở file MỚI
  `output/session_NNNN_<ngày-giờ>_flow.csv`, ghi kèm 2 s ngay trước lúc rời đất.
* Hạ cánh: z < 0.10 m giữ 1 s -> đóng file. Mỗi lần bay = 1 file.
  LiDAR đặt trên đất đọc 0.10–0.13 m (log session_0033), nên ngưỡng tự nới thành mức nền + 3 cm
  (thường ~0.13–0.15 m); nếu giữ đúng z < 0.10 m thì có lần sẽ không bao giờ dừng ghi.
* Đã thử lại với dữ liệu thật session_0033: nhận cất cánh ở t = 73.8 s (z 0.27 m), hạ cánh ở t = 302.3 s -> 1 file.
* `flight_log.mode: "always"` = ghi suốt như cũ. Chạy video offline luôn ghi suốt.

---

# Bản v3 (26/11/2026) - sửa theo log session_0003 và lần bay 26/11

Khi khởi động, Pi in `[Init] PHIÊN BẢN: uav_optical_flow_2_xylock v3 (26/11/2026)`; trang web cũng hiện dòng
"Phiên bản". Không thấy dòng này = Pi vẫn chạy bản cũ (log 26/11 là bản cũ: thiếu cột `of_on`, ghi suốt 30 phút).

## Đã sửa

| Vấn đề gặp | Nguyên nhân | Sửa trong v3 |
|---|---|---|
| FPS tụt 30 -> 15-20 | Vòng xử lý chính tự vẽ HUD + quỹ đạo + nén 2 ảnh JPEG cho trang web mỗi 0.1 s | Vẽ & nén trong luồng riêng (`core/ui_worker.py`); luồng bận thì bỏ lượt vẽ, vòng chính không chờ |
| FPS còn 8-13 khi bám kém | Mỗi khung bám kém lại dò lại điểm góc | Dò khẩn cấp tối đa 1 lần / 3 khung (`optical_flow.emergency_reseed_frames`) |
| Không rõ FPS tụt do đâu | Log không có số đo hiệu năng | CSV thêm `proc_ms`, `cpu_temp_c`, `throttled`; trang web hiện FPS, nhiệt độ CPU, cờ giảm xung |
| Bay xong không có log | Log chỉ bắt đầu khi LiDAR thấy cất cánh; mất LiDAR = không bao giờ ghi | ARM mà không có LiDAR quá 1 s -> vẫn ghi; DISARM 3 s -> đóng file. Cầm tay nhấc lên khi DISARM không tạo file |
| Không giữ vị trí, lỗi `EK3 sources require VisualOdom` | `VISO_TYPE` chưa = 1 / chưa reboot / firmware thiếu VISO | Pi tự đọc `VISO_TYPE`, `EK3_SRC1_POSXY`, `EK3_SRC1_VELXY`, `FLOW_TYPE`, `ARMING_CHECK` từ Pixhawk và hiện cảnh báo đỏ trên trang web + terminal + Mission Planner; hiện luôn các dòng PreArm của Pixhawk |
| Nút trên trang web không chạy / trạng thái đứng "Đang lấy trạng thái..." | Lỗi ký tự xuống dòng trong JavaScript của trang (lỗi của bản trước) | Đã sửa, đã thử bằng trình duyệt thật |

## Cài lên Pi

1. Chép cả thư mục này lên Pi, vào thư mục, chạy `sudo bash install_autostart.sh` (dịch vụ chuyển sang chạy bản này).
2. Pixhawk: `VISO_TYPE = 1`, `EK3_SRC1_POSXY = 6`, `EK3_SRC1_VELXY = 5` -> Write -> **reboot Pixhawk**.
   Không tìm thấy `VISO_TYPE` trong danh sách tham số = firmware thiếu Visual Odometry (trang web cũng báo).
3. Mở `http://<ip-pi>:8080`: không còn khung đỏ "Pixhawk sai cấu hình", FPS ~30, CPU < 75 °C.
