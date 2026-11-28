import os
import csv
import math
import cv2


# === [TASK 1 KEEP]: Khởi tạo Class DataLogger & FlowVisualizer cơ bản ===
class DataLogger:
    def __init__(self, output_dir, name="session"):
        os.makedirs(output_dir, exist_ok=True)
        self.csv_path = os.path.join(output_dir, f"{name}_flow.csv")
        self.file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        # === [FPS FIX]: Ghi đĩa theo lô thay vì flush mỗi khung hình (thẻ SD trên Pi rất chậm) ===
        self.n_rows = 0
        self.flush_every = 30

        # === [TASK 2 ADDED]: Thêm vx_m_s, vy_m_s, data_age_ms ===
        # === [TASK 3 ADDED]: Thêm invalid_reason ===
        # === [TASK 4 ADDED]: Thêm disp_x_cm, disp_y_cm (Dịch chuyển tích lũy cm) ===
        self.writer.writerow([
            "t_wall", "t_mono", "du_px", "dv_px", "vx_m_s", "vy_m_s",
            "disp_x_cm", "disp_y_cm", "z_m", "data_age_ms", "quality",
            "valid", "invalid_reason", "inliers", "dt_ms",
            # === [TILT]: Khoảng cách xiên gốc, góc nghiêng, trạng thái bù nghiêng ===
            "z_raw_m", "roll_deg", "pitch_deg", "tilt_comp",
            # === [TASK 1 - GYRO COMP]: Dữ liệu pixel thô, thành phần xoay đã trừ & vận tốc góc gyro ===
            "du_raw_px", "dv_raw_px", "du_rot_px", "dv_rot_px",
            "rollspeed_dps", "pitchspeed_dps", "gyro_comp",
            # === [TASK 2]: Tên thuật toán Optical Flow đang chạy ("lk" hoặc "farneback") ===
            "algo",
            # === [XY LOCK]: Trạng thái khóa vị trí X-Y & vị trí NED gửi EKF (cm), yaw, ARM ===
            "pl_state", "pl_n_cm", "pl_e_cm", "yaw_deg", "armed",
            # [WEB CONTROL]: 1 = đang gửi optical flow cho Pixhawk, 0 = đã tắt bằng nút trên web
            "of_on",
            # [V3 FPS DIAG]: thời gian xử lý 1 khung (ms), nhiệt độ CPU (°C), cờ giảm xung Pi (vcgencmd get_throttled)
            "proc_ms", "cpu_temp_c", "throttled"
        ])

    # === [TASK 2 / TASK 3 / TASK 4 / TASK 1 / TASK 2 MODIFIED]: Nhận thêm tham số thuật toán algo ===
    def log(self, t_wall, t_mono, du, dv, vx, vy, disp_x_cm, disp_y_cm, z_m, data_age_ms,
            quality, valid, invalid_reason, inliers, dt_ms,
            z_raw_m=math.nan, roll_deg=math.nan, pitch_deg=math.nan, tilt_comp="OFF",
            du_raw=math.nan, dv_raw=math.nan, du_rot=0.0, dv_rot=0.0,
            rollspeed_dps=math.nan, pitchspeed_dps=math.nan, gyro_comp="OFF",
            algo="lk", pl_state="OFF", pl_n_cm=math.nan, pl_e_cm=math.nan, yaw_deg=math.nan, armed=0, of_on=1, proc_ms=math.nan, cpu_temp_c=math.nan, throttled=-1):
        # === [TASK 3 ADDED]: Đánh dấu chuỗi INVALID thay vì gán số 0.0000 khi hệ thống lỗi ===
        vx_str = f"{vx:.4f}" if valid else "INVALID"
        vy_str = f"{vy:.4f}" if valid else "INVALID"
        du_str = f"{du:.3f}" if valid else "INVALID"
        dv_str = f"{dv:.3f}" if valid else "INVALID"
        # === [TASK 1 - GYRO COMP]: Định dạng giá trị pixel thô trước bù xoay để đối chiếu ===
        du_raw_str = f"{du_raw:.3f}" if (valid and math.isfinite(du_raw)) else "INVALID"
        dv_raw_str = f"{dv_raw:.3f}" if (valid and math.isfinite(dv_raw)) else "INVALID"

        self.writer.writerow([
            f"{t_wall:.4f}", f"{t_mono:.4f}", du_str, dv_str,
            vx_str, vy_str, f"{disp_x_cm:.2f}", f"{disp_y_cm:.2f}",
            f"{z_m:.3f}", f"{data_age_ms:.2f}", f"{quality:.3f}",
            int(valid), invalid_reason, inliers, f"{dt_ms:.2f}",
            f"{z_raw_m:.3f}", f"{roll_deg:.2f}", f"{pitch_deg:.2f}", tilt_comp,
            du_raw_str, dv_raw_str, f"{du_rot:.3f}", f"{dv_rot:.3f}",
            f"{rollspeed_dps:.2f}", f"{pitchspeed_dps:.2f}", gyro_comp,
            algo,
            pl_state, f"{pl_n_cm:.2f}", f"{pl_e_cm:.2f}", f"{yaw_deg:.2f}", int(armed), int(of_on),
            f"{proc_ms:.1f}", f"{cpu_temp_c:.1f}", (hex(throttled) if throttled >= 0 else "-1")
        ])
        self.n_rows += 1
        if self.n_rows % self.flush_every == 0:
            self.file.flush()
            # === [AUTOSTART]: Rút nguồn Pi đột ngột -> chỉ mất tối đa ~5 s dữ liệu cuối (ép ghi xuống thẻ SD) ===
            if self.n_rows % (self.flush_every * 5) == 0:
                try:
                    os.fsync(self.file.fileno())
                except OSError:
                    pass

    def close(self):
        self.file.flush()
        try:
            os.fsync(self.file.fileno())
        except OSError:
            pass
        self.file.close()


class FlowVisualizer:
    @staticmethod
    # === [TASK 2 / TASK 3 / TASK 4 / TASK 1 / TASK 2 / HUD FIX]: Cập nhật tham số vẽ HUD ===
    def draw_hud(frame, p0, p1, du, dv, vx, vy, disp_x_cm, disp_y_cm, z_m, data_age_ms,
                 quality, valid, invalid_reason, fps,
                 z_raw=math.nan, roll=math.nan, pitch=math.nan, tilt_status="OFF",
                 pixhawk=None, gyro_status="OFF", algo="lk"):
        vis = frame.copy()

        # === [HUD FIX]: Luôn vẽ các điểm đặc trưng sạch (inliers) đã qua bộ lọc của Optical Flow:
        # - Xanh lá (0, 255, 0): Toàn hệ thống hợp lệ (Camera + LiDAR + Tilt đều OK)
        # - Vàng cam (0, 200, 255): Camera bám đặc trưng tốt nhưng LiDAR hoặc Pixhawk chưa sẵn sàng ===
        if p0 is not None and p1 is not None and len(p0) > 0:
            pt_color = (0, 255, 0) if valid else (0, 200, 255)
            # === [TASK 2]: Khi dùng lưới dày đặc Farnebäck có hàng trăm điểm -> vẽ nét mảnh hơn để dễ nhìn ===
            is_dense = str(algo).lower() == "farneback"
            line_thick = 1 if is_dense else 2
            dot_radius = 2 if is_dense else 3
            for pt0, pt1 in zip(p0, p1):
                x0, y0 = map(int, pt0)
                x1, y1 = map(int, pt1)
                cv2.line(vis, (x0, y0), (x1, y1), pt_color, line_thick)
                cv2.circle(vis, (x1, y1), dot_radius, pt_color, -1)

        color_status = (0, 255, 0) if valid else (0, 0, 255)
        # === [TASK 3 ADDED]: Hiển thị lý do lỗi màu đỏ khi bị INVALID ===
        status_text = "VALID" if valid else f"INVALID ({invalid_reason})"
        vel_text = f"({vx:.2f}, {vy:.2f}) m/s" if valid else "INVALID (N/A)"

        cv2.putText(vis, f"FPS: {fps:.1f}", (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 2)
        cv2.putText(vis, f"Status: {status_text}", (20, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color_status, 2)
        # === [TASK 2 ADDED]: Hiển thị vận tốc m/s ===
        cv2.putText(vis, f"Vel: {vel_text}", (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (0, 255, 255) if valid else (0, 0, 255), 2)
        # === [TASK 4 ADDED]: Hiển thị Dịch chuyển tích lũy (cm) lên HUD ===
        cv2.putText(vis, f"Disp (X, Y): ({disp_x_cm:.1f}, {disp_y_cm:.1f}) cm", (20, 105),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        # === [TASK 2 / LIDAR FIX]: Hiển thị độ cao LiDAR và tuổi dữ liệu Data Age ===
        if z_m is None or not math.isfinite(z_m):
            cv2.putText(vis, "LiDAR Z: N/A (chua co du lieu)", (20, 130),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
        else:
            cv2.putText(vis, f"LiDAR Z: {z_m:.2f} m (Age: {data_age_ms:.1f}ms)", (20, 130),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 2)
        cv2.putText(vis, f"Quality: {quality:.2f}", (20, 155), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color_status, 2)

        # === [TILT]: Hiển thị góc nghiêng & khoảng cách xiên gốc ===
        if tilt_status == "ON":
            t_txt = (f"Tilt R{math.degrees(roll):+.1f} P{math.degrees(pitch):+.1f} deg | "
                     f"xien {z_raw:.2f} -> cao {z_m:.2f} m")
            t_col = (0, 255, 0)
        elif tilt_status == "NO_DATA":
            t_txt, t_col = "Tilt: chua co du lieu Pixhawk (khong bu nghieng)", (0, 165, 255)
        else:
            t_txt, t_col = "Tilt: tat bu nghieng", (180, 180, 180)
        cv2.putText(vis, t_txt, (20, 180), cv2.FONT_HERSHEY_SIMPLEX, 0.5, t_col, 2)

        # === [PIXHAWK CHECK]: Trạng thái kết nối Pixhawk (xanh = OK, đỏ = chưa/mất kết nối) ===
        if pixhawk is not None:
            txt, ok = pixhawk
            cv2.putText(vis, txt, (20, 205), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 255, 0) if ok else (0, 0, 255), 2)

        # === [TASK 1 - GYRO COMP]: Hiển thị trạng thái bù xoay Roll/Pitch trên Pi ===
        g_col = (0, 255, 0) if gyro_status.startswith("ON") else (180, 180, 180)
        cv2.putText(vis, f"GyroComp: {gyro_status}", (20, 230), cv2.FONT_HERSHEY_SIMPLEX, 0.5, g_col, 2)

        # === [TASK 2]: Hiển thị thuật toán Optical Flow đang sử dụng (LK hoặc FARNEBACK) ===
        algo_label = "FARNEBACK (Dense)" if str(algo).lower() == "farneback" else "LUCAS-KANADE (Sparse)"
        cv2.putText(vis, f"Algo: {algo_label}", (20, 255), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 220, 120), 2)

        bar_w = int(quality * 150)
        cv2.rectangle(vis, (vis.shape[1] - 170, 20), (vis.shape[1] - 20, 35), (50, 50, 50), -1)
        cv2.rectangle(vis, (vis.shape[1] - 170, 20), (vis.shape[1] - 170 + bar_w, 35), color_status, -1)
        return vis