"""
benchmark_flow.py - Công cụ Benchmark & Đối sánh trực tiếp Sparse Lucas-Kanade (LK)
vs Dense Farnebäck trên cùng một video offline hoặc kịch bản mô phỏng chuẩn xác.

Cách chạy ví dụ:
  1. Chạy thử ngay bằng video mô phỏng nội bộ (không cần file video ngoài):
     python benchmark_flow.py --synthetic --alt 1.0 --gt-x 100.0 --gt-y 0.0

  2. Chạy trên video quay thực tế (vd: di chuyển camera ngang 100 cm ở độ cao 0.8 m):
     python benchmark_flow.py --video test_move.mp4 --alt 0.8 --gt-x 100.0 --gt-y 0.0

  3. Xuất thêm video so sánh song song hai thuật toán (LK bên trái, Farnebäck bên phải):
     python benchmark_flow.py --video test_move.mp4 --alt 0.8 --gt-x 100.0 --save-video
"""
import os
import csv
import math
import time
import argparse
import yaml
import cv2
import numpy as np

from core.optical_flow import create_optical_flow_tracker
from core.flow_filter import (
    check_frame_quality,
    filter_flow,
    filter_flow_dense,
    compute_physical_velocity,
)
from core.logger import FlowVisualizer


def load_config(path):
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def generate_synthetic_frames(width=640, height=360, fps=30.0, alt_m=1.0, fx=470.3, fy=470.3,
                              gt_x_cm=100.0, gt_y_cm=0.0, duration_s=4.0):
    """
    Tạo chuỗi khung hình mặt đất giàu chi tiết (lưới gạch + nhiễu hạt + vân đá) dịch chuyển
    tuyến tính theo quỹ đạo thật (gt_x_cm, gt_y_cm) ở độ cao alt_m để chấm điểm MAE / RMSE tuyệt đối.
    """
    n_frames = max(10, int(round(duration_s * fps)))
    # Tổng dịch chuyển pixel tương ứng với quãng đường thật (gt_x_cm, gt_y_cm):
    # disp_cm = (du * z_m / fx) * 100  =>  total_du = (gt_x_cm / 100) * fx / z_m
    total_du = (gt_x_cm / 100.0) * fx / max(0.05, alt_m)
    total_dv = (gt_y_cm / 100.0) * fy / max(0.05, alt_m)

    pad_x = int(abs(total_du)) + 160
    pad_y = int(abs(total_dv)) + 160
    big_w = width + 2 * pad_x
    big_h = height + 2 * pad_y

    rng = np.random.default_rng(42)
    yy, xx = np.mgrid[0:big_h, 0:big_w]
    # Tạo hoa văn nền gạch + vân sóng đa tần số + nhiễu hạt sắc nét để cả LK và Farnebäck đều có đặc trưng
    tiles = (((xx // 32) + (yy // 32)) % 2) * 55
    waves = 35.0 * np.sin(xx * 0.11) * np.cos(yy * 0.09) + 25.0 * np.sin((xx + yy) * 0.05)
    texture = rng.normal(125.0, 28.0, size=(big_h, big_w))
    canvas = np.clip(texture + tiles + waves, 15, 240).astype(np.uint8)
    # Vẽ thêm các chấm tròn & vạch kẻ mốc trên nền
    for gy in range(20, big_h - 20, 48):
        for gx in range(20, big_w - 20, 48):
            cv2.circle(canvas, (gx, gy), 4, 25, -1)
            cv2.rectangle(canvas, (gx + 12, gy + 12), (gx + 22, gy + 22), 235, 1)

    frames = []
    for i in range(n_frames):
        alpha = i / max(1, n_frames - 1)
        ox = int(round(pad_x + alpha * total_du))
        oy = int(round(pad_y + alpha * total_dv))
        crop_gray = canvas[oy:oy + height, ox:ox + width]
        frame_bgr = cv2.cvtColor(crop_gray, cv2.COLOR_GRAY2BGR)
        frames.append(frame_bgr)
    return frames, fps


def load_video_frames(video_path, width=640, height=360, fallback_fps=30.0):
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        raise RuntimeError(f"Không mở được file video: {video_path}")
    src_fps = float(cap.get(cv2.CAP_PROP_FPS))
    if not math.isfinite(src_fps) or src_fps <= 1.0 or src_fps > 240.0:
        src_fps = float(fallback_fps)

    frames = []
    while True:
        ret, frame = cap.read()
        if not ret or frame is None:
            break
        if width > 0 and height > 0 and (frame.shape[1] != width or frame.shape[0] != height):
            frame = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
        frames.append(frame)
    cap.release()
    if len(frames) < 2:
        raise RuntimeError(f"Video có quá ít khung hình ({len(frames)} frames): {video_path}")
    return frames, src_fps


def evaluate_algorithm(algo, frames, fps, cfg, fx, fy, alt_m, invert_x=True, invert_y=False,
                       gt_x_cm=None, gt_y_cm=None, csv_out_path=None, capture_vis=False):
    of_cfg = cfg.get("optical_flow", {})
    tracker = create_optical_flow_tracker(of_cfg, algo_override=algo)
    dt = 1.0 / max(1.0, fps)
    sx = -1.0 if invert_x else 1.0
    sy = -1.0 if invert_y else 1.0

    disp_x_cm = 0.0
    disp_y_cm = 0.0

    proc_times_ms = []
    qualities = []
    inliers_list = []
    vx_list = []
    vy_list = []
    traj_x = []
    traj_y = []
    valid_flags = []
    reasons = {}
    vis_frames = []

    os.makedirs(os.path.dirname(csv_out_path), exist_ok=True)
    with open(csv_out_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "frame_idx", "t_s", "du_px", "dv_px", "vx_m_s", "vy_m_s",
            "cam_x_cm", "cam_y_cm", "z_m", "quality", "valid", "invalid_reason",
            "inliers", "proc_ms", "algo"
        ])

        for idx, frame in enumerate(frames):
            t_s = idx * dt
            t0 = time.perf_counter()

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            frame_ok, frame_reason = check_frame_quality(gray, of_cfg)
            p0, p1, p0_back, st, err, is_reseeded = tracker.track(gray)

            if is_reseeded:
                p0_in = np.empty((0, 2))
                p1_in = np.empty((0, 2))
                du, dv, quality, flow_valid, flow_reason = 0.0, 0.0, 0.0, False, "RESEEDING_POINTS"
            elif algo == "farneback":
                p0_in, p1_in, du, dv, quality, flow_valid, flow_reason = filter_flow_dense(
                    p0, p1, of_cfg
                )
            else:
                p0_in, p1_in, du, dv, quality, flow_valid, flow_reason = filter_flow(
                    p0, p1, p0_back, st, err, of_cfg
                )

            if frame_ok and not flow_valid and not is_reseeded:
                tracker.trigger_immediate_reseed()

            if not frame_ok:
                reason = frame_reason
            elif not flow_valid:
                reason = flow_reason
            else:
                reason = "NONE"

            valid = bool(frame_ok and flow_valid)
            if valid:
                vx, vy = compute_physical_velocity(du, dv, dt, alt_m, fx, fy)
                disp_x_cm += vx * dt * 100.0
                disp_y_cm += vy * dt * 100.0
            else:
                vx, vy = 0.0, 0.0

            proc_ms = (time.perf_counter() - t0) * 1000.0
            cam_x = sx * disp_x_cm
            cam_y = sy * disp_y_cm

            # Bỏ qua khung đầu tiên (khung khởi tạo mốc) khi thống kê FPS & tỷ lệ lỗi
            if idx > 0:
                proc_times_ms.append(proc_ms)
                valid_flags.append(int(valid))
                reasons[reason] = reasons.get(reason, 0) + 1
                if valid:
                    qualities.append(quality)
                    inliers_list.append(len(p0_in))
                    vx_list.append(sx * vx)
                    vy_list.append(sy * vy)

            traj_x.append(cam_x)
            traj_y.append(cam_y)

            writer.writerow([
                idx, f"{t_s:.4f}", f"{du:.3f}", f"{dv:.3f}",
                f"{sx * vx:.4f}", f"{sy * vy:.4f}", f"{cam_x:.2f}", f"{cam_y:.2f}",
                f"{alt_m:.3f}", f"{quality:.3f}", int(valid), reason,
                len(p0_in), f"{proc_ms:.2f}", algo
            ])

            if capture_vis:
                inst_fps = 1000.0 / max(1e-3, proc_ms)
                vis = FlowVisualizer.draw_hud(
                    frame, p0_in, p1_in, du, dv, sx * vx, sy * vy,
                    cam_x, cam_y, alt_m, 0.0, quality, valid, reason, inst_fps,
                    tilt_status="OFF", gyro_status="OFF", algo=algo
                )
                vis_frames.append(vis)

    mean_ms = float(np.mean(proc_times_ms)) if proc_times_ms else 0.0
    p95_ms = float(np.percentile(proc_times_ms, 95)) if proc_times_ms else 0.0
    mean_fps = (1000.0 / mean_ms) if mean_ms > 0 else 0.0
    valid_pct = (100.0 * float(np.mean(valid_flags))) if valid_flags else 0.0
    mean_qual = float(np.mean(qualities)) if qualities else 0.0
    mean_inliers = float(np.mean(inliers_list)) if inliers_list else 0.0
    std_vx = float(np.std(vx_list)) if vx_list else 0.0
    std_vy = float(np.std(vy_list)) if vy_list else 0.0

    final_x = traj_x[-1] if traj_x else 0.0
    final_y = traj_y[-1] if traj_y else 0.0
    total_dist = math.hypot(final_x, final_y)

    # Tính sai số MAE, RMSE và sai số điểm cuối nếu có mốc thực tế (gt_x_cm, gt_y_cm)
    err_end_cm = math.nan
    rel_err_pct = math.nan
    mae_cm = math.nan
    rmse_cm = math.nan
    if gt_x_cm is not None or gt_y_cm is not None:
        gx = float(gt_x_cm if gt_x_cm is not None else 0.0)
        gy = float(gt_y_cm if gt_y_cm is not None else 0.0)
        err_end_cm = math.hypot(final_x - gx, final_y - gy)
        gt_dist = math.hypot(gx, gy)
        if gt_dist > 1e-6:
            rel_err_pct = 100.0 * err_end_cm / gt_dist

        n_pts = len(traj_x)
        alphas = np.linspace(0.0, 1.0, n_pts)
        gt_xs = alphas * gx
        gt_ys = alphas * gy
        step_errs = np.hypot(np.array(traj_x) - gt_xs, np.array(traj_y) - gt_ys)
        mae_cm = float(np.mean(step_errs))
        rmse_cm = float(np.sqrt(np.mean(step_errs ** 2)))

    return {
        "algo": algo,
        "frames": len(frames),
        "fps": mean_fps,
        "mean_ms": mean_ms,
        "p95_ms": p95_ms,
        "valid_pct": valid_pct,
        "mean_quality": mean_qual,
        "mean_inliers": mean_inliers,
        "std_vx": std_vx,
        "std_vy": std_vy,
        "final_x_cm": final_x,
        "final_y_cm": final_y,
        "total_dist_cm": total_dist,
        "err_end_cm": err_end_cm,
        "rel_err_pct": rel_err_pct,
        "mae_cm": mae_cm,
        "rmse_cm": rmse_cm,
        "reasons": reasons,
        "csv_path": csv_out_path,
        "vis_frames": vis_frames,
    }


def main():
    p = argparse.ArgumentParser(description="Benchmark đối sánh Sparse Lucas-Kanade vs Dense Farnebäck")
    p.add_argument("--config", default="config.yaml", help="Đường dẫn file cấu hình YAML")
    p.add_argument("--video", default=None, help="Đường dẫn file video đầu vào (.mp4, .avi, .mkv)")
    p.add_argument("--synthetic", action="store_true",
                   help="Tạo video mô phỏng nội bộ theo quãng đường --gt-x / --gt-y để chạy benchmark ngay")
    p.add_argument("--alt", type=float, default=None, help="Độ cao camera Z cố định (m), mặc định lấy từ config.yaml")
    p.add_argument("--gt-x", type=float, default=None, help="Quãng đường thực tế trục X camera (cm)")
    p.add_argument("--gt-y", type=float, default=None, help="Quãng đường thực tế trục Y camera (cm)")
    p.add_argument("--output-dir", default="output/benchmark", help="Thư mục xuất kết quả đối sánh")
    p.add_argument("--save-video", action="store_true", help="Xuất video so sánh song song LK vs Farnebäck (.mp4)")
    args = p.parse_args()

    if not args.video and not args.synthetic:
        p.error("Cần truyền --video <file.mp4> hoặc bật --synthetic để chạy benchmark.")

    if args.video and os.path.exists(args.video):
        args.video = os.path.abspath(args.video)
    args.config = os.path.abspath(args.config)
    args.output_dir = os.path.abspath(args.output_dir)
    os.chdir(os.path.dirname(os.path.abspath(__file__)))

    cfg = load_config(args.config)
    cam_cfg = cfg.get("camera", {})
    lidar_cfg = cfg.get("lidar", {})
    disp_cfg = cfg.get("display", {})

    width = int(cam_cfg.get("width", 640))
    height = int(cam_cfg.get("height", 360))
    cfg_fps = float(cam_cfg.get("fps", 30))

    fx_raw = float(cam_cfg.get("fx", 3386.0))
    fy_raw = float(cam_cfg.get("fy", 3386.0))
    calib_w = float(cam_cfg.get("fx_calib_width", 4608))
    proc_w = float(cam_cfg.get("proc_width", width))
    scale_f = (proc_w / calib_w) if calib_w > 0 else 1.0
    fx = fx_raw * scale_f
    fy = fy_raw * scale_f

    alt_m = float(args.alt if args.alt is not None else lidar_cfg.get("default_alt", 1.0))
    invert_x = bool(disp_cfg.get("trajectory_invert_x", True))
    invert_y = bool(disp_cfg.get("trajectory_invert_y", False))

    if args.synthetic:
        gt_x = float(args.gt_x if args.gt_x is not None else 100.0)
        gt_y = float(args.gt_y if args.gt_y is not None else 0.0)
        frames, fps = generate_synthetic_frames(
            width=width, height=height, fps=cfg_fps, alt_m=alt_m,
            fx=fx, fy=fy, gt_x_cm=gt_x, gt_y_cm=gt_y, duration_s=4.0
        )
        run_tag = f"synthetic_x{int(gt_x)}_y{int(gt_y)}"
        print(f"[Benchmark] Nguồn: VIDEO MÔ PHỎNG ({len(frames)} frames @ {fps:.1f} FPS | Z={alt_m:.2f}m | GT=({gt_x:+.1f}, {gt_y:+.1f}) cm)")
    else:
        gt_x = args.gt_x
        gt_y = args.gt_y
        frames, fps = load_video_frames(args.video, width=width, height=height, fallback_fps=cfg_fps)
        run_tag = os.path.splitext(os.path.basename(args.video))[0]
        print(f"[Benchmark] Nguồn: {args.video} ({len(frames)} frames @ {fps:.1f} FPS | Z={alt_m:.2f}m)")

    results = {}
    for algo in ("lk", "farneback"):
        csv_path = os.path.join(args.output_dir, f"{run_tag}_{algo}.csv")
        res = evaluate_algorithm(
            algo=algo,
            frames=frames,
            fps=fps,
            cfg=cfg,
            fx=fx,
            fy=fy,
            alt_m=alt_m,
            invert_x=invert_x,
            invert_y=invert_y,
            gt_x_cm=gt_x,
            gt_y_cm=gt_y,
            csv_out_path=csv_path,
            capture_vis=args.save_video,
        )
        results[algo] = res

    lk = results["lk"]
    fb = results["farneback"]

    # Xuất bảng tổng hợp CSV
    summary_csv = os.path.join(args.output_dir, f"{run_tag}_summary.csv")
    with open(summary_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([
            "algorithm", "frames", "fps", "mean_ms", "p95_ms", "valid_pct",
            "mean_quality", "mean_inliers", "std_vx_m_s", "std_vy_m_s",
            "final_x_cm", "final_y_cm", "total_dist_cm",
            "endpoint_err_cm", "rel_err_pct", "mae_cm", "rmse_cm"
        ])
        for r in (lk, fb):
            w.writerow([
                r["algo"], r["frames"], f"{r['fps']:.2f}", f"{r['mean_ms']:.2f}", f"{r['p95_ms']:.2f}",
                f"{r['valid_pct']:.2f}", f"{r['mean_quality']:.3f}", f"{r['mean_inliers']:.1f}",
                f"{r['std_vx']:.4f}", f"{r['std_vy']:.4f}",
                f"{r['final_x_cm']:.2f}", f"{r['final_y_cm']:.2f}", f"{r['total_dist_cm']:.2f}",
                f"{r['err_end_cm']:.2f}" if math.isfinite(r["err_end_cm"]) else "N/A",
                f"{r['rel_err_pct']:.2f}" if math.isfinite(r["rel_err_pct"]) else "N/A",
                f"{r['mae_cm']:.2f}" if math.isfinite(r["mae_cm"]) else "N/A",
                f"{r['rmse_cm']:.2f}" if math.isfinite(r["rmse_cm"]) else "N/A",
            ])

    # In bảng đối sánh trực quan ra Terminal
    print("\n" + "=" * 78)
    print(f"BẢNG ĐỐI SÁNH SPARSE LUCAS-KANADE (LK) VS DENSE FARNEBÄCK [{run_tag}]")
    print("=" * 78)
    print(f"{'Chỉ số đánh giá':<34} | {'Lucas-Kanade (LK)':>18} | {'Dense Farnebäck':>18}")
    print("-" * 78)
    print(f"{'Tốc độ xử lý trung bình (FPS)':<34} | {lk['fps']:>18.1f} | {fb['fps']:>18.1f}")
    print(f"{'Thời gian xử lý TB (ms/frame)':<34} | {lk['mean_ms']:>18.2f} | {fb['mean_ms']:>18.2f}")
    print(f"{'Độ trễ P95 (ms/frame)':<34} | {lk['p95_ms']:>18.2f} | {fb['p95_ms']:>18.2f}")
    print(f"{'Tỷ lệ khung hình hợp lệ (VALID %)':<34} | {lk['valid_pct']:>17.1f}% | {fb['valid_pct']:>17.1f}%")
    print(f"{'Điểm chất lượng TB (Quality)':<34} | {lk['mean_quality']:>18.3f} | {fb['mean_quality']:>18.3f}")
    print(f"{'Số vector/điểm sạch TB (Inliers)':<34} | {lk['mean_inliers']:>18.1f} | {fb['mean_inliers']:>18.1f}")
    print(f"{'Độ nhiễu vận tốc std(vx, vy) m/s':<34} | {lk['std_vx']:.3f}, {lk['std_vy']:.3f}       | {fb['std_vx']:.3f}, {fb['std_vy']:.3f}")
    print(f"{'Tọa độ cuối ước tính (X, Y) cm':<34} | ({lk['final_x_cm']:+6.1f}, {lk['final_y_cm']:+6.1f}) | ({fb['final_x_cm']:+6.1f}, {fb['final_y_cm']:+6.1f})")
    print(f"{'Tổng quãng đường ước tính (cm)':<34} | {lk['total_dist_cm']:>18.2f} | {fb['total_dist_cm']:>18.2f}")
    if math.isfinite(lk["err_end_cm"]):
        print("-" * 78)
        print(f"{'Sai số điểm cuối (cm)':<34} | {lk['err_end_cm']:>18.2f} | {fb['err_end_cm']:>18.2f}")
        print(f"{'Sai số tương đối (%)':<34} | {lk['rel_err_pct']:>17.2f}% | {fb['rel_err_pct']:>17.2f}%")
        print(f"{'Sai số tuyệt đối TB quỹ đạo MAE':<34} | {lk['mae_cm']:>15.2f} cm | {fb['mae_cm']:>15.2f} cm")
        print(f"{'Sai số toàn phương TB RMSE':<34} | {lk['rmse_cm']:>15.2f} cm | {fb['rmse_cm']:>15.2f} cm")
    print("=" * 78)
    print(f"[Output] Log chi tiết LK       : {lk['csv_path']}")
    print(f"[Output] Log chi tiết Farnebäck: {fb['csv_path']}")
    print(f"[Output] Bảng tổng hợp CSV     : {summary_csv}")

    if args.save_video and lk["vis_frames"] and fb["vis_frames"]:
        vid_out = os.path.join(args.output_dir, f"{run_tag}_compare.mp4")
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        out_w = lk["vis_frames"][0].shape[1] * 2
        out_h = lk["vis_frames"][0].shape[0]
        vw = cv2.VideoWriter(vid_out, fourcc, fps, (out_w, out_h))
        for f_lk, f_fb in zip(lk["vis_frames"], fb["vis_frames"]):
            vw.write(np.hstack([f_lk, f_fb]))
        vw.release()
        print(f"[Output] Video đối sánh song song: {vid_out}")


if __name__ == "__main__":
    main()