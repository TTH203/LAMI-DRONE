import math
import numpy as np
import cv2


# === [TASK 1 - GYRO COMP]: Ước lượng riêng vector dịch chuyển pixel sinh ra do xoay Roll/Pitch ===
def estimate_rotation_flow(d_roll_rad, d_pitch_rad, fx, fy, sign_x=1.0, sign_y=1.0, max_step_rad=0.25):
    """
    Tính thành phần dịch chuyển điểm ảnh (du_rot, dv_rot) [pixel] sinh ra thuần túy do
    góc quay (d_roll_rad, d_pitch_rad) [rad] quanh trục Roll/Pitch giữa 2 khung hình.
    """
    if fx <= 0 or fy <= 0:
        return 0.0, 0.0

    if not (math.isfinite(d_roll_rad) and math.isfinite(d_pitch_rad)):
        return 0.0, 0.0

    # Giới hạn bước nhảy góc tối đa mỗi khung (~14.3 độ) để tránh gai nhiễu khi mất/có lại gói ATTITUDE
    d_roll = float(np.clip(d_roll_rad, -max_step_rad, max_step_rad))
    d_pitch = float(np.clip(d_pitch_rad, -max_step_rad, max_step_rad))

    du_rot = float(sign_x * fx * d_roll)
    dv_rot = float(sign_y * fy * d_pitch)
    return du_rot, dv_rot


# === [TASK 1 - GYRO COMP]: Hàm tách bỏ dịch chuyển pixel sinh ra do drone xoay Roll/Pitch tại chỗ ===
def compensate_rotation_flow(du, dv, d_roll_rad, d_pitch_rad, fx, fy, sign_x=1.0, sign_y=1.0, max_step_rad=0.25):
    """
    Trừ thành phần dịch chuyển điểm ảnh thuần túy do thay đổi góc nghiêng (d_roll, d_pitch)
    giữa 2 khung hình liên tiếp, giữ lại phần dịch chuyển tịnh tiến (du_trans, dv_trans)
    cho bộ tích lũy tọa độ (disp_x_cm, disp_y_cm) hiển thị và ghi log trên Raspberry Pi.
    """
    du_rot, dv_rot = estimate_rotation_flow(
        d_roll_rad, d_pitch_rad, fx, fy, sign_x=sign_x, sign_y=sign_y, max_step_rad=max_step_rad
    )
    return float(du - du_rot), float(dv - dv_rot)


# === [TASK 2 KEEP]: Hàm quy đổi dịch chuyển Pixel sang vận tốc Mét/giây ===
def compute_physical_velocity(du, dv, dt, z_m, fx, fy):
    """
    Quy đổi dịch chuyển pixel (du, dv) và khoảng thời gian dt (giây)
    sang vận tốc vật lý (vx, vy) tính bằng m/s dựa trên độ cao Z và tiêu cự fx, fy.
    """
    if dt <= 0 or fx <= 0 or fy <= 0 or z_m <= 0:
        return 0.0, 0.0

    vx = (du * z_m) / (fx * dt)
    vy = (dv * z_m) / (fy * dt)
    return float(vx), float(vy)


# === [TASK 3 / FPS FIX 4]: Giảm mẫu 2x2 khi tính meanStdDev & Laplacian (nhanh hơn ~4 lần trên Pi 4) ===
def check_frame_quality(gray, cfg):
    """
    Kiểm tra độ sáng trung bình, độ lệch chuẩn và độ tương phản Laplacian của ảnh
    để phát hiện trường hợp che kín ống kính hoặc môi trường tối om/thiếu chi tiết.
    """
    min_mean = cfg.get("min_brightness", 15.0)
    min_std = cfg.get("min_std_dev", 8.0)
    min_lap = cfg.get("min_laplacian_var", 10.0)

    # === [FPS FIX 4]: Lấy mẫu cách 1 pixel theo cả 2 chiều -> giảm 75% số pixel cần tính Laplacian ===
    gray_sub = gray[::2, ::2] if (gray.shape[0] >= 16 and gray.shape[1] >= 16) else gray

    # === [FPS FIX 3 KEEP]: cv2.meanStdDev nhanh hơn np.mean + np.std (1 lần duyệt ảnh, không tạo mảng float64) ===
    m, sd = cv2.meanStdDev(gray_sub)
    mean_v, std_v = float(m[0, 0]), float(sd[0, 0])

    # 1. Kiểm tra ảnh tối om hoặc bị che kín ống kính
    if mean_v < min_mean or std_v < min_std:
        return False, "CAMERA_COVERED_TOO_DARK"

    # 2. Kiểm tra bề mặt quá mờ / không có chi tiết góc cạnh
    # === [FPS FIX 3 KEEP]: Laplacian kiểu int16 + meanStdDev thay cho .var() ===
    _, lap_sd = cv2.meanStdDev(cv2.Laplacian(gray_sub, cv2.CV_16S))
    laplacian_var = float(lap_sd[0, 0]) ** 2
    if laplacian_var < min_lap:
        return False, "LOW_TEXTURE_SURFACE"

    return True, "NONE"


# === [TASK 1 KEEP / TASK 3 KEEP]: Thuật toán lọc 3 lớp & Kiểm tra điểm hợp lệ ===
def filter_flow(p0, p1, p0_back, st, err, cfg):
    min_features = cfg.get("min_features", 30)
    min_inliers = cfg.get("min_inliers", 5)
    min_quality = cfg.get("min_quality", 0.15)

    # 1. Kiểm tra đủ số điểm góc ban đầu hay không
    if p0 is None or len(p0) < min_features:
        return np.array([]), np.array([]), 0.0, 0.0, 0.0, False, "NOT_ENOUGH_FEATURES"

    if p1 is None or len(p1) == 0:
        return np.array([]), np.array([]), 0.0, 0.0, 0.0, False, "TRACKING_FAILED"

    valid_mask = (st.ravel() == 1)
    p0_v = p0[valid_mask].reshape(-1, 2)
    p1_v = p1[valid_mask].reshape(-1, 2)
    p0_b_v = p0_back[valid_mask].reshape(-1, 2)
    err_v = err[valid_mask].ravel()

    if len(p0_v) == 0:
        return np.array([]), np.array([]), 0.0, 0.0, 0.0, False, "LOW_INLIERS"

    # === [TASK 1 KEEP]: B1: Lọc LK Error ===
    med_err = np.median(err_v)
    mad_err = np.median(np.abs(err_v - med_err))
    mask_b1 = err_v <= (med_err + cfg["k_err"] * 1.4826 * mad_err + 1e-5)

    # === [TASK 1 KEEP]: B2: Lọc Tiến - Lùi (Forward-Backward) ===
    fb_dist = np.linalg.norm(p0_v - p0_b_v, axis=1)
    mask_b2 = fb_dist <= cfg["fb_thresh"]

    # === [TASK 1 KEEP]: B3: Lọc Hướng Vector (MAD) ===
    disp = p1_v - p0_v
    du, dv = disp[:, 0], disp[:, 1]
    med_u, med_v = np.median(du), np.median(dv)
    mad_u, mad_v = np.median(np.abs(du - med_u)), np.median(np.abs(dv - med_v))

    resid = np.sqrt((du - med_u) ** 2 + (dv - med_v) ** 2)
    mad_total = np.sqrt(mad_u ** 2 + mad_v ** 2)
    thresh_b3 = max(cfg["k_mad"] * 1.4826 * mad_total, cfg["min_resid"])
    mask_b3 = resid <= thresh_b3

    inliers_mask = mask_b1 & mask_b2 & mask_b3
    p0_in = p0_v[inliers_mask]
    p1_in = p1_v[inliers_mask]

    n_inliers = len(p0_in)
    n_tracked = len(p0_v)

    # === [TASK 3 KEEP]: Kiểm tra số điểm sạch tối thiểu ===
    if n_inliers < min_inliers:
        return p0_in, p1_in, 0.0, 0.0, 0.0, False, "LOW_INLIERS"

    du_mean = float(np.mean(p1_in[:, 0] - p0_in[:, 0]))
    dv_mean = float(np.mean(p1_in[:, 1] - p0_in[:, 1]))

    # === [TASK 1 KEEP]: Tính chỉ số Quality ===
    q_n = min(1.0, n_inliers / max(1, cfg["n_target"]))
    q_r = n_inliers / max(1, n_tracked)
    q_c = 1.0 / (1.0 + (mad_total / 2.0))
    quality = float(q_n * q_r * q_c)

    # === [TASK 3 KEEP]: Kiểm tra chất lượng tối thiểu ===
    if quality < min_quality:
        return p0_in, p1_in, du_mean, dv_mean, quality, False, "LOW_QUALITY"

    return p0_in, p1_in, du_mean, dv_mean, quality, True, "NONE"


# === [TASK 2 ADDED]: Bộ lọc đồng thuận không gian (MAD) & tính Quality cho Dense Farnebäck ===
def filter_flow_dense(p0, p1, cfg):
    """
    Lọc ngoại lai trên trường vector lưới dày đặc của thuật toán Farnebäck bằng MAD không gian,
    trả về cùng định dạng (p0_in, p1_in, du_mean, dv_mean, quality, valid, reason) như filter_flow().
    """
    min_inliers = cfg.get("min_inliers", 5)
    min_quality = cfg.get("min_quality", 0.15)

    if p0 is None or p1 is None or len(p0) == 0:
        return np.array([]), np.array([]), 0.0, 0.0, 0.0, False, "TRACKING_FAILED"

    p0_v = p0.reshape(-1, 2)
    p1_v = p1.reshape(-1, 2)
    disp = p1_v - p0_v
    finite_mask = np.isfinite(disp[:, 0]) & np.isfinite(disp[:, 1])
    p0_v = p0_v[finite_mask]
    p1_v = p1_v[finite_mask]
    disp = disp[finite_mask]

    n_total = len(p0_v)
    if n_total == 0:
        return np.array([]), np.array([]), 0.0, 0.0, 0.0, False, "LOW_INLIERS"

    # Lọc đồng thuận vector toàn khung hình theo trung vị & độ lệch tuyệt đối trung vị (MAD)
    du, dv = disp[:, 0], disp[:, 1]
    med_u, med_v = np.median(du), np.median(dv)
    mad_u, mad_v = np.median(np.abs(du - med_u)), np.median(np.abs(dv - med_v))

    resid = np.sqrt((du - med_u) ** 2 + (dv - med_v) ** 2)
    mad_total = np.sqrt(mad_u ** 2 + mad_v ** 2)
    thresh = max(cfg.get("k_mad", 2.5) * 1.4826 * mad_total, cfg.get("min_resid", 1.0))

    inliers_mask = resid <= thresh
    p0_in = p0_v[inliers_mask]
    p1_in = p1_v[inliers_mask]
    n_inliers = len(p0_in)

    if n_inliers < min_inliers:
        return p0_in, p1_in, 0.0, 0.0, 0.0, False, "LOW_INLIERS"

    du_mean = float(np.mean(p1_in[:, 0] - p0_in[:, 0]))
    dv_mean = float(np.mean(p1_in[:, 1] - p0_in[:, 1]))

    # Chỉ số Quality cho Dense Flow: tỷ lệ điểm lưới đồng thuận * độ đồng nhất vector
    q_r = n_inliers / max(1, n_total)
    q_c = 1.0 / (1.0 + (mad_total / 2.0))
    quality = float(q_r * q_c)

    if quality < min_quality:
        return p0_in, p1_in, du_mean, dv_mean, quality, False, "LOW_QUALITY"

    return p0_in, p1_in, du_mean, dv_mean, quality, True, "NONE"