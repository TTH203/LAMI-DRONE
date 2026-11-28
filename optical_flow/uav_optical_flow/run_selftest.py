import time
import numpy as np
# === [TASK 1 KEEP / TASK 2 ADDED / TASK 3 ADDED]: Import đầy đủ các bộ test ===
from core.lidar_reader import LidarReader
from core.flow_filter import filter_flow, filter_flow_dense, compute_physical_velocity

# === [TASK 2 ADDED]: Test 1 - Kiểm tra đồng bộ mốc thời gian LiDAR & Data Age ===
def test_lidar_sync():
    lidar = LidarReader(mock=True, default_alt=2.0, serial_delay_ms=2.0, max_data_age_ms=50.0)
    lidar.start()
    time.sleep(0.05)
    
    t_query = time.monotonic() - 0.01
    dist_m, data_age_ms, valid, reason = lidar.get_synced_distance(t_query)
    lidar.stop()
    
    assert abs(dist_m - 2.0) < 0.1, f"Sai số LiDAR sync: {dist_m}m"
    assert valid, "Mẫu dữ liệu LiDAR hợp lệ bị đánh dấu invalid!"
    print(f" -> [PASS] LiDAR Time-Sync Test thành công (Dist: {dist_m:.2f}m, Age: {data_age_ms:.2f}ms).")

# === [TASK 2 ADDED]: Test 2 - Kiểm tra quy đổi đơn vị Pixel -> m/s ===
def test_velocity_conversion():
    vx, vy = compute_physical_velocity(du=14.0, dv=0.0, dt=0.1, z_m=2.0, fx=1400.0, fy=1400.0)
    assert abs(vx - 0.2) < 1e-4, f"Tính toán vận tốc m/s chưa chính xác: {vx}"
    print(f" -> [PASS] Quy đổi đơn vị Pixel -> m/s thành công (vx = {vx:.2f} m/s).")

# === [TASK 3 ADDED]: Test 3 - Kiểm tra nhận diện lỗi LiDAR Out-Of-Bounds ===
def test_lidar_fault_detection():
    lidar_low = LidarReader(mock=True, default_alt=0.05, min_dist_m=0.1, max_dist_m=10.0)
    lidar_low.start()
    time.sleep(0.03)
    _, _, valid_low, reason_low = lidar_low.get_synced_distance(time.monotonic())
    lidar_low.stop()
    assert not valid_low and reason_low == "LIDAR_OUT_OF_BOUNDS", f"Lỗi không nhận diện LiDAR out-of-bounds: {reason_low}"
    print(" -> [PASS] LiDAR Out-Of-Bounds Test thành công (Phát hiện 0.05m < 0.1m).")

# === [TASK 3 ADDED]: Test 4 - Kiểm tra nhận diện lỗi thiếu điểm NOT_ENOUGH_FEATURES ===
def test_flow_fault_detection():
    cfg = {"min_features": 30, "min_inliers": 5, "min_quality": 0.15, "k_err": 2.5, "fb_thresh": 1.5, "k_mad": 3.0, "min_resid": 0.5, "n_target": 80}
    p0_few = np.zeros((10, 1, 2), dtype=np.float32)
    _, _, _, _, _, valid, reason = filter_flow(p0_few, None, None, None, None, cfg)
    assert not valid and reason == "NOT_ENOUGH_FEATURES", f"Lỗi không nhận diện thiếu điểm: {reason}"
    print(" -> [PASS] Flow Fault-Detection Test thành công (Phát hiện NOT_ENOUGH_FEATURES).")

# === [CALIB]: Test 5 - Kiểm tra công thức hiệu chỉnh z = scale * z_đo + offset ===
def test_lidar_calibration():
    lidar = LidarReader(mock=False, offset_m=0.03, scale=1.02)
    z = lidar.calibrate(0.24)
    assert abs(z - (1.02 * 0.24 + 0.03)) < 1e-9, f"Sai công thức hiệu chỉnh: {z}"
    print(f" -> [PASS] Hiệu chỉnh LiDAR thành công (0.24 m -> {z:.4f} m).")

# === [TILT/FILTER]: Test 6 - Bù nghiêng, giải mã MAVLink ATTITUDE, median LiDAR ===
def test_tilt_and_filter():
    import math, struct
    from core.attitude_reader import tilt_compensate, MavParser, x25_crc, CRC_EXTRA
    assert x25_crc(b"123456789") == 0x6F91, "Sai CRC MAVLink"
    h = tilt_compensate(1.5, math.radians(10), math.radians(5))
    assert abs(h - 1.5 * math.cos(math.radians(10)) * math.cos(math.radians(5))) < 1e-9
    pl = struct.pack("<Iffffff", 0, math.radians(10), math.radians(5), 0, 0, 0, 0).rstrip(b"\0")
    hdr = bytes([0xFD, len(pl), 0, 0, 0, 1, 1, 30, 0, 0])
    c = x25_crc(bytes([CRC_EXTRA[30]]), x25_crc(hdr[1:] + pl))
    out = MavParser().feed(b"\x01\xfd\x02" + hdr + pl + struct.pack("<H", c))
    assert len(out) == 1 and out[0][0] == 30, "Không giải mã được gói ATTITUDE"
    lidar = LidarReader(mock=False, median_n=5, max_data_age_ms=50.0)
    t = time.monotonic()
    for i, d in enumerate([1.50, 1.51, 3.80, 1.49, 1.50]):   # 3.80 = gai nhiễu
        lidar._add_sample(d, t - 0.02 + i * 0.01)
    lidar.state = "CONNECTED"
    z, _, ok, _ = lidar.get_synced_distance(t)
    assert ok and abs(z - 1.50) < 1e-9, f"Median không loại được gai: {z}"
    print(f" -> [PASS] Bù nghiêng (1.5 m @ R10 P5 -> {h:.3f} m), MAVLink ATTITUDE, median loại gai (z = {z:.2f} m).")

# === [TASK 1 ADDED]: Test 7 - Kiểm tra giải mã rollspeed/pitchspeed & bù xoay Roll/Pitch ===
def test_gyro_compensation():
    import math
    from core.attitude_reader import AttitudeReader
    from core.flow_filter import compensate_rotation_flow, compute_physical_velocity

    # 1. Kiểm tra giải mã & nội suy cả góc nghiêng lẫn vận tốc góc gyro
    att = AttitudeReader(connection="udp:127.0.0.1:0", rate_hz=50)
    r_rad = math.radians(5.0)
    p_rad = math.radians(-3.0)
    rs_rad = math.radians(20.0)
    ps_rad = math.radians(-15.0)
    att.history.append((10.0, r_rad, p_rad, rs_rad, ps_rad))
    r_out, p_out, rs_out, ps_out, ok = att.get_attitude_and_rates(10.0)
    assert ok and abs(r_out - r_rad) < 1e-9 and abs(p_out - p_rad) < 1e-9, "Lỗi giải mã roll/pitch"
    assert abs(rs_out - rs_rad) < 1e-9 and abs(ps_out - ps_rad) < 1e-9, "Lỗi giải mã rollspeed/pitchspeed"

    # 2. Kiểm tra triệt tiêu dịch chuyển ảo khi xoay tại chỗ (d_roll = +2 deg, d_pitch = -1.5 deg)
    fx = fy = 470.3
    d_roll = math.radians(2.0)
    d_pitch = math.radians(-1.5)
    du_raw = fx * d_roll       # ~ +16.42 px (khung cảnh trôi sang phải khi nghiêng phải)
    dv_raw = fy * d_pitch      # ~ -12.31 px (khung cảnh trôi lên trên khi chúc mũi)
    du_comp, dv_comp = compensate_rotation_flow(du_raw, dv_raw, d_roll, d_pitch, fx, fy, sign_x=1.0, sign_y=1.0)
    vx, vy = compute_physical_velocity(du_comp, dv_comp, dt=0.0333, z_m=1.5, fx=fx, fy=fy)
    assert abs(du_comp) < 1e-6 and abs(dv_comp) < 1e-6, f"Chưa triệt tiêu hết xoay: ({du_comp}, {dv_comp})"
    assert abs(vx) < 1e-6 and abs(vy) < 1e-6, f"Vận tốc tịnh tiến phải bằng 0 khi xoay tại chỗ: ({vx}, {vy})"
    print(" -> [PASS] Gyro Compensation Test thành công (triệt tiêu dịch chuyển ảo khi xoay Roll/Pitch).")

# === [TASK 2 ADDED]: Test 8 - Kiểm tra thuật toán Dense Farnebäck & bộ lọc MAD không gian ===
def test_farneback_dense_flow():
    from core.optical_flow import create_optical_flow_tracker

    cfg = {
        "algorithm": "farneback",
        "fb_pyr_scale": 0.5,
        "fb_levels": 3,
        "fb_winsize": 15,
        "fb_iterations": 3,
        "fb_poly_n": 5,
        "fb_poly_sigma": 1.2,
        "fb_flags": 0,
        "fb_grid_step": 16,
        "fb_scale": 1.0,
        "min_inliers": 5,
        "min_quality": 0.15,
        "k_mad": 2.5,
        "min_resid": 1.0,
    }
    tracker = create_optical_flow_tracker(cfg)

    # Tạo ảnh hoa văn bàn cờ tổng hợp có độ tương phản rõ để đo dịch chuyển biết trước (dx=+6 px, dy=-4 px)
    h, w = 240, 320
    yy, xx = np.mgrid[0:h, 0:w]
    img0 = (((xx // 16 + yy // 16) % 2) * 180 + 35).astype(np.uint8)
    dx_true, dy_true = 6, -4
    img1 = np.roll(np.roll(img0, dx_true, axis=1), dy_true, axis=0)

    # Khung 1: nạp ảnh mốc
    _, _, _, _, _, reseeded1 = tracker.track(img0)
    assert reseeded1, "Khung đầu của Farnebäck phải trả về is_reseeded=True"

    # Khung 2: tính trường flow & lọc MAD không gian
    p0, p1, p0_back, st, err, reseeded2 = tracker.track(img1)
    assert not reseeded2 and p0 is not None and len(p0) > 20, "Farnebäck không tạo đủ điểm lưới"

    p0_in, p1_in, du, dv, quality, valid, reason = filter_flow_dense(p0, p1, cfg)
    assert valid and reason == "NONE", f"Farnebäck bị đánh dấu invalid: {reason} (Q={quality:.2f})"
    assert abs(du - dx_true) < 0.8 and abs(dv - dy_true) < 0.8, (
        f"Sai số ước lượng Farnebäck lớn: đo=({du:.2f}, {dv:.2f}), thật=({dx_true}, {dy_true})"
    )
    print(f" -> [PASS] Dense Farnebäck Test thành công (đo=({du:+.2f}, {dv:+.2f}) px vs thật=({dx_true:+d}, {dy_true:+d}) px, Q={quality:.2f}).")

# === [TASK 3 & 4 ADDED]: Test 9 - Kiểm tra đọc Video Offline (EOF) & Benchmark LK vs Farnebäck ===
def test_offline_video_and_benchmark():
    import os, tempfile, cv2
    from main import VideoFileSource
    from benchmark_flow import generate_synthetic_frames, evaluate_algorithm, load_config

    cfg = load_config("config.yaml")
    frames, fps = generate_synthetic_frames(
        width=320, height=180, fps=30.0, alt_m=1.0, fx=235.15, fy=235.15,
        gt_x_cm=50.0, gt_y_cm=0.0, duration_s=1.0
    )

    tmp_dir = tempfile.mkdtemp(prefix="uav_of_test_")
    vid_path = os.path.join(tmp_dir, "test_linear.mp4")
    vw = cv2.VideoWriter(vid_path, cv2.VideoWriter_fourcc(*"mp4v"), fps, (320, 180))
    for fr in frames:
        vw.write(fr)
    vw.release()

    # 1. Kiểm tra VideoFileSource đọc đủ 100% khung hình và báo eof=True ở cuối video
    src = VideoFileSource(vid_path, width=320, height=180, fallback_fps=30.0)
    read_count = 0
    while True:
        ret, fr = src.read()
        if not ret:
            break
        read_count += 1
    assert src.eof and read_count == len(frames), f"Đọc thiếu khung hình video offline: {read_count}/{len(frames)}"
    src.release()

    # 2. Kiểm tra bộ đối sánh LK vs Farnebäck trên cùng chuỗi khung hình
    res_lk = evaluate_algorithm(
        "lk", frames, fps, cfg, fx=235.15, fy=235.15, alt_m=1.0,
        invert_x=True, invert_y=False, gt_x_cm=50.0, gt_y_cm=0.0,
        csv_out_path=os.path.join(tmp_dir, "lk.csv")
    )
    res_fb = evaluate_algorithm(
        "farneback", frames, fps, cfg, fx=235.15, fy=235.15, alt_m=1.0,
        invert_x=True, invert_y=False, gt_x_cm=50.0, gt_y_cm=0.0,
        csv_out_path=os.path.join(tmp_dir, "fb.csv")
    )
    assert res_lk["rel_err_pct"] < 10.0, f"Sai số LK quá lớn: {res_lk['rel_err_pct']:.2f}%"
    assert res_fb["rel_err_pct"] < 10.0, f"Sai số Farnebäck quá lớn: {res_fb['rel_err_pct']:.2f}%"

    for fn in os.listdir(tmp_dir):
        os.remove(os.path.join(tmp_dir, fn))
    os.rmdir(tmp_dir)
    print(
        f" -> [PASS] Video Offline & Benchmark Test thành công "
        f"(LK err={res_lk['rel_err_pct']:.2f}%, Farnebäck err={res_fb['rel_err_pct']:.2f}%)."
    )

if __name__ == "__main__":
    print("=== BẮT ĐẦU CHẠY SELF-TEST ĐẦY ĐỦ (TASK 1 + 2 + 3 + 4) ===")
    test_lidar_sync()
    test_velocity_conversion()
    test_lidar_fault_detection()
    test_flow_fault_detection()
    test_lidar_calibration()
    test_tilt_and_filter()
    test_gyro_compensation()
    test_farneback_dense_flow()
    test_offline_video_and_benchmark()
    print("=== TẤT CẢ 9 BÀI TEST CHẠY THÀNH CÔNG HOÀN TOÀN ===")