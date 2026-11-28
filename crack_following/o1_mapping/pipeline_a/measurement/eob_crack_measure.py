#!/usr/bin/env python3
"""

HƯỚNG DẪN CHẠY NHANH:
  - Cách 1 (Bấm Run trực tiếp):
      Sửa mục [PHẦN CẤU HÌNH NGƯỜI DÙNG] bên dưới (INPUT_DIR, OUTPUT_DIR, JOBS)
      rồi chạy: python eob_crack_measure.py
  - Cách 2 (Chạy 1 ảnh lẻ qua Terminal):
      python eob_crack_measure.py --mask ... --cuts ... --image ... --name ... --out_dir ...
"""

import argparse
import os
import sys
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")

from collections import deque
from typing import Optional, Tuple, Dict, Any, List

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.spatial import cKDTree
from skimage.measure import find_contours
from skimage.morphology import skeletonize


# ==============================================================================
# >>> PHẦN CẤU HÌNH NGƯỜI DÙNG <<<
# ==============================================================================

# 1. Thư mục chứa ảnh gốc, ảnh mask nhị phân và các file CSV mặt cắt đầu vào
#    Ví dụ Windows: r"D:\DoAn_VetNut\tuan8_yolo_mask"
#    Ví dụ Colab:   "/content/drive/MyDrive/CrackProject/tuan8_yolo_mask"
INPUT_DIR = r"EOB/mask_yolo"

# 2. Thư mục lưu toàn bộ file CSV kết quả và ảnh minh họa 20 mặt cắt
OUTPUT_DIR = r"./output_eob_yolo"

# 3. File CSV chiều dài thủ công (nếu có, để None nếu không dùng)
#    File cần có cột 'anh' và 'trung_binh_px' (như chieu_dai_tuan8.csv)
MANUAL_LENGTH_CSV = "chieu_dai_tuan8.csv"

# 4. Danh sách các bộ ảnh cần chạy trong INPUT_DIR
#    - name:   Tên mã ảnh (dùng đặt tên file output & khớp cột 'anh' trong MANUAL_LENGTH_CSV)
#    - mask:   Tên file ảnh mask nhị phân (mask tay hoặc mask nhị phân xuất từ YOLO26x)
#    - image:  Tên file ảnh gốc / ảnh ghép (để None nếu chỉ có mask)
#    - cuts:   Tên file CSV chứa 20 mặt cắt chuẩn (cột: mat_cat, x1, y1, x2, y2, rong_px)
#    - manual_length: (Tùy chọn) Điền số px trực tiếp nếu không dùng MANUAL_LENGTH_CSV
JOBS: List[Dict[str, Any]] = [
    {
        "name": "IMG_2508",
        "mask": "IMG_2508_mask.png",
        "image": "IMG_2508.jpg",  # Đổi thành "IMG_2508.jpg" nếu trong thư mục có ảnh gốc
        "cuts": "chieu_rong_2508.csv",
    },
    {
        "name": "IMG_2608",
        "mask": "IMG_2608_mask.png",
        "image": "IMG_2608.jpg",
        "cuts": "chieu_rong_2608.csv",
    },
    {
        "name": "IMG_2708",
        "mask": "IMG_2708_mask.png",
        "image": "IMG_2708.jpg",
        "cuts": "chieu_rong_2708.csv",
    },
    {
        "name": "IMG_2808",
        "mask": "IMG_2808_mask.png",
        "image": "IMG_2808.jpg",
        "cuts": "chieu_rong_2808.csv",
    },
    # --- MẪU KHI TÁI SỬ DỤNG CHO MASK YOLO26x (Bỏ dấu # để dùng) ---
    # {
    #     "name": "YOLO26x_anh_ghep",
    #     "mask": "anh_ghep_yolo26x_mask.png",
    #     "image": "anh_ghep.jpg",
    #     "cuts": "chieu_rong_anh_ghep.csv",
    #     "manual_length": 4520.5,
    # },
   
]

# 5. Tham số thuật toán EOB (thường giữ nguyên mặc định)
MAX_SNAP_DIST_PX = 20.0   # Bán kính tối đa (px) dời điểm mặt cắt về skeleton; quá mức này -> "không đo được"
PRUNE_MODE = "diameter"   # "diameter" (cắt râu nhiễu bằng DFS) hoặc "none" (giữ toàn bộ nhánh chữ T/X)
K_SKEL = 21               # Số điểm lân cận trên skeleton cho PCA
K_EDGE = 15               # Số điểm lân cận trên biên cho OrthoBoundary & ESD

# ==============================================================================
# >>> HẾT PHẦN CẤU HÌNH — KHÔNG CẦN SỬA CODE BÊN DƯỚI <<<
# ==============================================================================


# ==============================================================================
# 1. ĐỌC MASK, TRÍCH XUẤT KHUNG XƯƠNG & CẮT TỈA NHÁNH NHIỄU (TREE-BASED DFS)
# ==============================================================================

def load_binary_mask(mask_path: str, threshold: int = 127) -> np.ndarray:
    """Đọc ảnh mask (mask tay hoặc mask AI dạng {0,1} / {0,255}) và chuyển thành nhị phân {0, 1}."""
    mask = cv2.imread(mask_path, cv2.IMREAD_GRAYSCALE)
    if mask is None:
        raise FileNotFoundError(f"Không thể đọc file mask: {mask_path}")
    if mask.max() <= 1:
        return (mask > 0).astype(np.uint8)
    return (mask > threshold).astype(np.uint8)


def extract_skeleton(binary_mask: np.ndarray) -> np.ndarray:
    """Trích xuất khung xương (skeleton) 1-pixel từ ảnh mask nhị phân."""
    return skeletonize(binary_mask > 0).astype(np.uint8)


def prune_skeleton_diameter(
    skel: np.ndarray,
    min_component_px: int = 15,
    prune_mode: str = "diameter",
) -> Tuple[np.ndarray, float]:
    """
    Cắt tỉa khung xương theo thuật toán Tree-Based Maximum Diameter (Li et al., 2025).
    - prune_mode='diameter': Giữ đường kính dài nhất (2-pass BFS) trên từng thành phần liên thông.
    - prune_mode='none': Giữ nguyên toàn bộ khung xương (khi vết nứt phân nhánh chữ T/X rõ rệt).
    """
    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(skel, connectivity=8)
    pruned = np.zeros_like(skel, dtype=np.uint8)
    total_length = 0.0

    for lbl in range(1, num_labels):
        if stats[lbl, cv2.CC_STAT_AREA] < min_component_px:
            continue
        ys, xs = np.where(labels == lbl)
        pts = list(zip(ys, xs))
        pt_set = set(pts)

        adj = {p: [] for p in pts}
        for y, x in pts:
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dy == 0 and dx == 0:
                        continue
                    nb = (y + dy, x + dx)
                    if nb in pt_set:
                        w = 1.41421356 if (dy != 0 and dx != 0) else 1.0
                        adj[(y, x)].append((nb, w))

        if prune_mode == "none":
            for y, x in pts:
                pruned[y, x] = 1
            edge_sum = sum(w for p in pts for _, w in adj[p])
            total_length += edge_sum / 2.0
            continue

        def farthest_node(start):
            dist = {start: 0.0}
            parent = {start: None}
            q = deque([start])
            while q:
                u = q.popleft()
                for v, w in adj[u]:
                    if v not in dist:
                        dist[v] = dist[u] + w
                        parent[v] = u
                        q.append(v)
            far = max(dist, key=dist.get)
            return far, dist[far], parent

        u, _, _ = farthest_node(pts[0])
        v, max_dist, parent = farthest_node(u)

        curr = v
        while curr is not None:
            pruned[curr[0], curr[1]] = 1
            curr = parent[curr]
        total_length += max_dist

    return pruned, float(total_length)


# ==============================================================================
# 2. THUẬT TOÁN EDGE-ORTHOBOUNDARY (EOB)
# ==============================================================================

def pca_direction(pts_xy: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Tính vector tiếp tuyến (tangent) và pháp tuyến (normal) đơn vị bằng PCA."""
    if len(pts_xy) < 2:
        return np.array([0.0, 1.0]), np.array([1.0, 0.0])
    centered = pts_xy - pts_xy.mean(axis=0)
    cov = np.cov(centered.T)
    if cov.ndim < 2:
        return np.array([0.0, 1.0]), np.array([1.0, 0.0])
    eigvals, eigvecs = np.linalg.eigh(cov)
    tangent = eigvecs[:, np.argmax(eigvals)]
    tangent = tangent / (np.linalg.norm(tangent) + 1e-12)
    normal = np.array([-tangent[1], tangent[0]])
    return tangent, normal


def ray_cast_boundary(
    binary_mask: np.ndarray,
    p0_xy: np.ndarray,
    direction_xy: np.ndarray,
    max_steps: float = 150.0,
    step: float = 0.25,
) -> np.ndarray:
    """Bắn tia sub-pixel từ p0 theo hướng direction_xy cho tới khi chạm biên ngoài của mask."""
    h, w = binary_mask.shape
    x0, y0 = float(p0_xy[0]), float(p0_xy[1])
    dx, dy = float(direction_xy[0]), float(direction_xy[1])
    last_inside = np.array([x0, y0], dtype=float)

    n_iters = int(max_steps / step)
    for i in range(1, n_iters + 1):
        t = i * step
        x = x0 + dx * t
        y = y0 + dy * t
        ix, iy = int(round(x)), int(round(y))
        if ix < 0 or ix >= w or iy < 0 or iy >= h:
            return last_inside
        if binary_mask[iy, ix] == 0:
            return np.array([x0 + dx * (t - 0.5 * step), y0 + dy * (t - 0.5 * step)], dtype=float)
        last_inside = np.array([x, y], dtype=float)
    return last_inside


def compute_eob_at_point(
    binary_mask: np.ndarray,
    skel_pts_xy: np.ndarray,
    skel_tree: cKDTree,
    contour_pts_xy: np.ndarray,
    contour_tree: cKDTree,
    p_skel_xy: np.ndarray,
    k_skel: int = 21,
    k_edge: int = 15,
) -> Dict[str, Any]:
    """
    Tính bề rộng vết nứt tại 1 điểm khung xương p_skel_xy bằng thuật toán EOB:
      1. PCA trên lân cận k_skel điểm khung xương -> hướng tiếp tuyến t_s, pháp tuyến n_s.
      2. Bắn tia dọc +/- n_s tìm 2 điểm biên ban đầu b1, b2.
      3. PCA trên lân cận k_edge điểm biên sub-pixel (mức 0.5) quanh b1, b2
         -> hiệu chỉnh hướng lan truyền t_corr và pháp tuyến n_corr (OrthoBoundary).
      4. Giao điểm pháp tuyến hiệu chỉnh +/- n_corr với biên -> p1_ob, p2_ob (W_OB).
      5. Tính khoảng cách biên ngắn nhất (ESD) giữa hai biên đối diện và kết hợp
         với OrthoBoundary tạo ra bề rộng cuối cùng W_EOB.
    """
    k_s = min(k_skel, len(skel_pts_xy))
    _, idx_s = skel_tree.query(p_skel_xy, k=k_s)
    t_s, n_s = pca_direction(skel_pts_xy[np.atleast_1d(idx_s)])

    b1 = ray_cast_boundary(binary_mask, p_skel_xy, n_s)
    b2 = ray_cast_boundary(binary_mask, p_skel_xy, -n_s)

    k_e = min(k_edge, len(contour_pts_xy))
    _, idx1 = contour_tree.query(b1, k=k_e)
    _, idx2 = contour_tree.query(b2, k=k_e)
    pts1 = contour_pts_xy[np.atleast_1d(idx1)]
    pts2 = contour_pts_xy[np.atleast_1d(idx2)]

    side1 = np.dot(pts1 - p_skel_xy, n_s) >= 0
    side2 = np.dot(pts2 - p_skel_xy, n_s) <= 0
    if side1.sum() >= 3:
        pts1 = pts1[side1]
    if side2.sum() >= 3:
        pts2 = pts2[side2]

    t1, _ = pca_direction(pts1)
    t2, _ = pca_direction(pts2)
    if np.dot(t1, t_s) < 0:
        t1 = -t1
    if np.dot(t2, t_s) < 0:
        t2 = -t2

    t_corr = t1 + t2
    norm_t = np.linalg.norm(t_corr)
    t_corr = t_s if norm_t < 1e-6 else (t_corr / norm_t)
    n_corr = np.array([-t_corr[1], t_corr[0]])

    p1_ob = ray_cast_boundary(binary_mask, p_skel_xy, n_corr)
    p2_ob = ray_cast_boundary(binary_mask, p_skel_xy, -n_corr)
    w_ob = float(np.linalg.norm(p1_ob - p2_ob))

    d1 = np.linalg.norm(pts2 - p1_ob, axis=1)
    d2 = np.linalg.norm(pts1 - p2_ob, axis=1)
    w_esd = 0.5 * (float(np.min(d1)) + float(np.min(d2)))
    w_eob = 0.5 * (w_ob + w_esd)

    return {
        "w_eob_px": w_eob,
        "w_ob_px": w_ob,
        "w_esd_px": w_esd,
        "p1": p1_ob,
        "p2": p2_ob,
        "normal": n_corr,
    }


# ==============================================================================
# 3. CHẠY ĐO EOB TRÊN 20 MẶT CẮT CHUẨN & ĐỐI CHIẾU VỚI SỐ ĐO THỦ CÔNG
# ==============================================================================

def evaluate_eob_on_cuts(
    mask_path: str,
    cuts_csv_path: str,
    image_name: str,
    orig_image_path: Optional[str] = None,
    out_dir: str = "output_eob",
    manual_length_px: Optional[float] = None,
    max_snap_dist: float = 20.0,
    prune_mode: str = "diameter",
    k_skel: int = 21,
    k_edge: int = 15,
) -> Tuple[pd.DataFrame, Dict[str, Any], str]:
    """
    Đo bề rộng bằng thuật toán EOB trên các tọa độ mặt cắt chuẩn.
    - Tự động dời điểm mặt cắt về skeleton gần nhất trong phạm vi max_snap_dist,
      ghi rõ tọa độ mới (skel_x, skel_y) và khoảng dời (khoang_doi_px).
    - Nếu mask bỏ sót vết nứt tại vị trí đo -> ghi 'không đo được'.
    - Xuất file CSV chi tiết và ảnh minh họa tổng hợp 20 mặt cắt trên cùng 1 ảnh.
    """
    os.makedirs(out_dir, exist_ok=True)
    bin_mask = load_binary_mask(mask_path)

    skel = extract_skeleton(bin_mask)
    pruned_skel, skel_len_px = prune_skeleton_diameter(skel, prune_mode=prune_mode)

    sy, sx = np.where(pruned_skel > 0)
    has_skel = len(sx) > 0
    if has_skel:
        skel_pts_xy = np.column_stack([sx, sy]).astype(float)
        skel_tree = cKDTree(skel_pts_xy)
        contours = find_contours(bin_mask.astype(float), 0.5)
        contour_pts_xy = np.vstack([c[:, ::-1] for c in contours]) if contours else np.empty((0, 2))
        contour_tree = cKDTree(contour_pts_xy) if len(contour_pts_xy) > 0 else None
    else:
        skel_pts_xy, skel_tree, contour_pts_xy, contour_tree = None, None, None, None

    # Tự động nhận diện dấu phẩy (,) hoặc chấm phẩy (;) và xóa ký tự ẩn/khoảng trắng tên cột
    cuts_df = pd.read_csv(cuts_csv_path, sep=None, engine="python", encoding="utf-8-sig")
    cuts_df.columns = [str(c).strip() for c in cuts_df.columns]
    records = []

    for _, row in cuts_df.iterrows():
        mc_id = int(row["mat_cat"]) if "mat_cat" in cuts_df.columns else (row_idx + 1)
        x1, y1, x2, y2 = float(row["x1"]), float(row["y1"]), float(row["x2"]), float(row["y2"])
        w_manual = float(row["rong_px"]) if "rong_px" in row and pd.notna(row["rong_px"]) else np.nan
        orig_x = 0.5 * (x1 + x2)
        orig_y = 0.5 * (y1 + y2)

        if not has_skel or contour_tree is None:
            measured = False
            shift_px = np.nan
            ps = None
        else:
            shift_px, idx = skel_tree.query([orig_x, orig_y])
            ps = skel_pts_xy[idx]
            measured = bool(shift_px <= max_snap_dist)

        if not measured:
            records.append({
                "anh": image_name,
                "mat_cat": mc_id,
                "trang_thai": "không đo được",
                "orig_x": round(orig_x, 2),
                "orig_y": round(orig_y, 2),
                "skel_x": "không đo được",
                "skel_y": "không đo được",
                "khoang_doi_px": "không đo được",
                "x1_manual": round(x1, 2),
                "y1_manual": round(y1, 2),
                "x2_manual": round(x2, 2),
                "y2_manual": round(y2, 2),
                "rong_thu_cong_px": round(w_manual, 2) if pd.notna(w_manual) else np.nan,
                "rong_EOB_px": "không đo được",
                "chenh_lech_EOB_px": "không đo được",
                "sai_so_tuyet_doi_EOB_px": "không đo được",
                "eob_x1": np.nan, "eob_y1": np.nan,
                "eob_x2": np.nan, "eob_y2": np.nan,
            })
            continue

        eob_res = compute_eob_at_point(
            bin_mask, skel_pts_xy, skel_tree,
            contour_pts_xy, contour_tree, ps,
            k_skel=k_skel, k_edge=k_edge,
        )
        w_eob = eob_res["w_eob_px"]
        p1, p2 = eob_res["p1"], eob_res["p2"]
        diff_eob = (w_eob - w_manual) if pd.notna(w_manual) else np.nan

        records.append({
            "anh": image_name,
            "mat_cat": mc_id,
            "trang_thai": "OK",
            "orig_x": round(orig_x, 2),
            "orig_y": round(orig_y, 2),
            "skel_x": round(float(ps[0]), 2),
            "skel_y": round(float(ps[1]), 2),
            "khoang_doi_px": round(float(shift_px), 2),
            "x1_manual": round(x1, 2),
            "y1_manual": round(y1, 2),
            "x2_manual": round(x2, 2),
            "y2_manual": round(y2, 2),
            "rong_thu_cong_px": round(w_manual, 2) if pd.notna(w_manual) else np.nan,
            "rong_EOB_px": round(w_eob, 2),
            "chenh_lech_EOB_px": round(diff_eob, 2) if pd.notna(diff_eob) else np.nan,
            "sai_so_tuyet_doi_EOB_px": round(abs(diff_eob), 2) if pd.notna(diff_eob) else np.nan,
            "eob_x1": round(float(p1[0]), 2), "eob_y1": round(float(p1[1]), 2),
            "eob_x2": round(float(p2[0]), 2), "eob_y2": round(float(p2[1]), 2),
        })

    res_df = pd.DataFrame(records)
    csv_out = os.path.join(out_dir, f"ket_qua_EOB_{image_name}.csv")
    res_df.to_csv(csv_out, index=False, encoding="utf-8-sig")

    valid = res_df[res_df["trang_thai"] == "OK"].copy()
    if len(valid) > 0 and valid["rong_thu_cong_px"].notna().any():
        eob_abs = pd.to_numeric(valid["sai_so_tuyet_doi_EOB_px"])
        eob_mae = float(eob_abs.mean())
        eob_rmse = float(np.sqrt(np.mean(eob_abs ** 2)))
        eob_max = float(eob_abs.max())
    else:
        eob_mae = eob_rmse = eob_max = np.nan

    summary = {
        "anh": image_name,
        "so_mat_cat_do_duoc": f"{len(valid)}/{len(res_df)}",
        "chieu_dai_thu_cong_px": round(manual_length_px, 1) if manual_length_px is not None else np.nan,
        "chieu_dai_skeleton_px": round(skel_len_px, 1),
        "chenh_lech_dai_px": round(skel_len_px - manual_length_px, 1) if manual_length_px is not None else np.nan,
        "EOB_MAE_px": round(eob_mae, 3),
        "EOB_RMSE_px": round(eob_rmse, 3),
        "EOB_MaxErr_px": round(eob_max, 2),
    }

    vis_out = os.path.join(out_dir, f"minh_hoa_EOB_20_mat_cat_{image_name}.png")
    render_combined_20_cuts_figure(
        bin_mask=bin_mask,
        pruned_skel=pruned_skel,
        res_df=res_df,
        summary=summary,
        image_name=image_name,
        orig_image_path=orig_image_path,
        save_path=vis_out,
    )
    return res_df, summary, vis_out


# ==============================================================================
# 4. MINH HỌA TỔNG HỢP 20 MẶT CẮT TRÊN CÙNG 1 ẢNH
# ==============================================================================

def render_combined_20_cuts_figure(
    bin_mask: np.ndarray,
    pruned_skel: np.ndarray,
    res_df: pd.DataFrame,
    summary: Dict[str, Any],
    image_name: str,
    orig_image_path: Optional[str],
    save_path: str,
    crop_half_size: int = 38,
) -> None:
    h, w = bin_mask.shape

    if orig_image_path and os.path.exists(orig_image_path):
        bg_bgr = cv2.imread(orig_image_path)
        if bg_bgr is not None:
            if bg_bgr.shape[:2] != (h, w):
                bg_bgr = cv2.resize(bg_bgr, (w, h), interpolation=cv2.INTER_LINEAR)
            bg_rgb = cv2.cvtColor(bg_bgr, cv2.COLOR_BGR2RGB)
        else:
            bg_rgb = np.stack([bin_mask * 220] * 3, axis=-1)
    else:
        bg_rgb = np.zeros((h, w, 3), dtype=np.uint8)
        bg_rgb[bin_mask > 0] = [190, 200, 215]

    overlay = bg_rgb.copy()
    mask_bool = bin_mask > 0
    overlay[mask_bool] = (0.55 * overlay[mask_bool] + 0.45 * np.array([255, 80, 80])).astype(np.uint8)
    overlay[pruned_skel > 0] = [0, 240, 255]

    fig = plt.figure(figsize=(22, 13), facecolor="#0f172a")
    gs = fig.add_gridspec(4, 7, width_ratios=[1.5, 0.15, 1, 1, 1, 1, 1], wspace=0.18, hspace=0.35)

    ax_full = fig.add_subplot(gs[:, 0])
    ys_m, xs_m = np.where(bin_mask > 0)
    if len(xs_m) > 0:
        x_min = max(0, int(xs_m.min()) - 220)
        x_max = min(w, int(xs_m.max()) + 220)
    else:
        x_min, x_max = 0, w
    ax_full.imshow(overlay[:, x_min:x_max])
    for _, r in res_df.iterrows():
        ox = float(r["orig_x"]) - x_min
        oy = float(r["orig_y"])
        color = "#22c55e" if r["trang_thai"] == "OK" else "#ef4444"
        ax_full.plot(ox, oy, "o", color=color, markersize=4.5, markeredgecolor="black", markeredgewidth=0.5)
        ax_full.text(
            ox + 18, oy, f"#{int(r['mat_cat'])}",
            color="yellow", fontsize=7.5, fontweight="bold", va="center",
            bbox=dict(boxstyle="round,pad=0.12", facecolor="#0f172a", alpha=0.75, edgecolor="none"),
        )
    ax_full.set_title(f"Toàn cảnh 20 mặt cắt\n({image_name})", color="white", fontsize=11, fontweight="bold", pad=8)
    ax_full.axis("off")

    n_cuts = min(len(res_df), 20)
    for i in range(n_cuts):
        r = res_df.iloc[i]
        row_idx = i // 5
        col_idx = 2 + (i % 5)
        ax = fig.add_subplot(gs[row_idx, col_idx])

        cx, cy = float(r["orig_x"]), float(r["orig_y"])
        x0 = max(0, int(round(cx)) - crop_half_size)
        x1 = min(w, int(round(cx)) + crop_half_size)
        y0 = max(0, int(round(cy)) - crop_half_size)
        y1 = min(h, int(round(cy)) + crop_half_size)

        ax.imshow(overlay[y0:y1, x0:x1], interpolation="nearest")
        ax.plot(
            [float(r["x1_manual"]) - x0, float(r["x2_manual"]) - x0],
            [float(r["y1_manual"]) - y0, float(r["y2_manual"]) - y0],
            color="#facc15", linestyle="--", linewidth=1.8,
        )

        if r["trang_thai"] == "OK":
            ax.plot(
                [float(r["eob_x1"]) - x0, float(r["eob_x2"]) - x0],
                [float(r["eob_y1"]) - y0, float(r["eob_y2"]) - y0],
                color="#22c55e", linestyle="-", linewidth=2.0,
            )
            ax.plot(
                float(r["skel_x"]) - x0, float(r["skel_y"]) - y0,
                "ro", markersize=3.8, markeredgecolor="white", markeredgewidth=0.5,
            )
            err_txt = f"{r['sai_so_tuyet_doi_EOB_px']:.2f}" if pd.notna(r["sai_so_tuyet_doi_EOB_px"]) else "N/A"
            man_txt = f"{r['rong_thu_cong_px']:.1f}" if pd.notna(r["rong_thu_cong_px"]) else "N/A"
            title_txt = (
                f"MC #{int(r['mat_cat'])} | Man:{man_txt} px\n"
                f"EOB:{r['rong_EOB_px']:.2f} px (|Err|:{err_txt})"
            )
            title_color = "#e2e8f0"
        else:
            ax.plot(cx - x0, cy - y0, "rx", markersize=9, markeredgewidth=2)
            title_txt = f"MC #{int(r['mat_cat'])} | KHÔNG ĐO ĐƯỢC"
            title_color = "#f87171"

        ax.set_title(title_txt, color=title_color, fontsize=8.5, fontweight="bold", pad=4)
        ax.set_xticks([])
        ax.set_yticks([])
        for spine in ax.spines.values():
            spine.set_edgecolor("#334155")
            spine.set_linewidth(1.0)

    suptitle = (
        f"KẾT QUẢ ĐO BỀ RỘNG VẾT NỨT BẰNG THUẬT TOÁN EOB TRÊN 20 MẶT CẮT CHUẨN — {image_name}\n"
        f"Đo được: {summary['so_mat_cat_do_duoc']} | "
        f"EOB MAE: {summary['EOB_MAE_px']} px | RMSE: {summary['EOB_RMSE_px']} px | "
        f"MaxErr: {summary['EOB_MaxErr_px']} px | Chiều dài Skeleton: {summary['chieu_dai_skeleton_px']} px"
    )
    fig.suptitle(suptitle, color="white", fontsize=12.5, fontweight="bold", y=0.98)
    fig.text(
        0.55, 0.015,
        "Chú thích:  [Đỏ mờ] Mask vết nứt   |   [Xanh dương nhạt] Skeleton (DFS pruned)   |   "
        "[Vàng nét đứt] Mặt cắt thủ công   |   [Xanh lá liền] Đoạn đo EOB   |   [Chấm đỏ] Điểm Skeleton",
        color="#cbd5e1", fontsize=9.5, ha="center",
    )

    plt.savefig(save_path, dpi=180, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)


# ==============================================================================
# 5. CHẠY HÀNG LOẠT THEO PHẦN CẤU HÌNH HOẶC CHẠY LẺ BẰNG TERMINAL
# ==============================================================================

def resolve_path(base_dir: str, rel_or_abs: Optional[str]) -> Optional[str]:
    if not rel_or_abs:
        return None
    if os.path.isabs(rel_or_abs):
        return rel_or_abs
    return os.path.join(base_dir, rel_or_abs)


def run_batch_from_config() -> None:
    """Chạy toàn bộ danh sách ảnh đã khai báo trong mục PHẦN CẤU HÌNH NGƯỜI DÙNG."""
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    len_lookup: Dict[str, float] = {}
    len_csv_path = resolve_path(INPUT_DIR, MANUAL_LENGTH_CSV)
    if len_csv_path and os.path.exists(len_csv_path):
        len_df = pd.read_csv(len_csv_path)
        if "anh" in len_df.columns and "trung_binh_px" in len_df.columns:
            len_lookup = dict(zip(len_df["anh"], len_df["trung_binh_px"]))

    all_dfs, summaries = [], []
    for job in JOBS:
        name = job["name"]
        mask_path = resolve_path(INPUT_DIR, job["mask"])
        cuts_path = resolve_path(INPUT_DIR, job["cuts"])
        img_path = resolve_path(INPUT_DIR, job.get("image"))
        man_len = job.get("manual_length", len_lookup.get(name, None))

        if not os.path.exists(mask_path) or not os.path.exists(cuts_path):
            print(f"[BỎ QUA] {name}: Không tìm thấy '{mask_path}' hoặc '{cuts_path}'")
            continue

        print(f"Đang xử lý EOB: {name} ...")
        df_res, summ, vis_path = evaluate_eob_on_cuts(
            mask_path=mask_path,
            cuts_csv_path=cuts_path,
            image_name=name,
            orig_image_path=img_path,
            out_dir=OUTPUT_DIR,
            manual_length_px=float(man_len) if man_len is not None else None,
            max_snap_dist=MAX_SNAP_DIST_PX,
            prune_mode=PRUNE_MODE,
            k_skel=K_SKEL,
            k_edge=K_EDGE,
        )
        all_dfs.append(df_res)
        summaries.append(summ)
        print(f"  -> Xong {name} | EOB MAE={summ['EOB_MAE_px']} px | Hình: {vis_path}")

    if all_dfs:
        pd.concat(all_dfs, ignore_index=True).to_csv(
            os.path.join(OUTPUT_DIR, "ket_qua_EOB_tat_ca_mat_cat.csv"),
            index=False, encoding="utf-8-sig",
        )
        summ_df = pd.DataFrame(summaries)
        summ_df.to_csv(
            os.path.join(OUTPUT_DIR, "bang_tong_hop_EOB.csv"),
            index=False, encoding="utf-8-sig",
        )
        print("\n=== BẢNG TỔNG HỢP SAI SỐ EOB ===")
        print(summ_df.to_string(index=False))
        print(f"\nĐã lưu toàn bộ kết quả vào thư mục: {os.path.abspath(OUTPUT_DIR)}")


def main():
    if len(sys.argv) == 1:
        run_batch_from_config()
        return

    parser = argparse.ArgumentParser(description="Đo bề rộng vết nứt bằng thuật toán EOB trên 20 mặt cắt chuẩn.")
    parser.add_argument("--mask", required=True, help="Đường dẫn ảnh mask nhị phân")
    parser.add_argument("--cuts", required=True, help="Đường dẫn file CSV tọa độ mặt cắt")
    parser.add_argument("--image", default=None, help="Đường dẫn ảnh gốc/ảnh ghép (tùy chọn)")
    parser.add_argument("--name", default="crack", help="Tên mã ảnh")
    parser.add_argument("--out_dir", default=OUTPUT_DIR, help="Thư mục lưu kết quả")
    parser.add_argument("--manual_length", type=float, default=None, help="Chiều dài thủ công (px)")
    parser.add_argument("--max_snap_dist", type=float, default=MAX_SNAP_DIST_PX, help="Khoảng dời tối đa (px)")
    parser.add_argument("--prune_mode", choices=["diameter", "none"], default=PRUNE_MODE, help="Chế độ cắt tỉa skeleton")
    args = parser.parse_args()

    _, summary, vis_out = evaluate_eob_on_cuts(
        mask_path=args.mask,
        cuts_csv_path=args.cuts,
        image_name=args.name,
        orig_image_path=args.image,
        out_dir=args.out_dir,
        manual_length_px=args.manual_length,
        max_snap_dist=args.max_snap_dist,
        prune_mode=args.prune_mode,
    )
    print("\n=== TỔNG HỢP KẾT QUẢ EOB ===")
    for k, v in summary.items():
        print(f"  {k}: {v}")
    print(f"\nẢnh minh họa: {vis_out}")


if __name__ == "__main__":
    main()
