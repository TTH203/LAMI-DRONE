#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
stitching.py - Ghép ảnh (image stitching) bằng SIFT + RANSAC Homography.

Ghép toàn bộ ảnh trong MỘT thư mục (số lượng ảnh bất kỳ, ít nhất 2) thành một ảnh toàn cảnh.
Các ảnh liền nhau phải chồng lấn (overlap) với nhau. Ảnh được sắp theo SỐ đầu tiên trong tên
file (img_1, img_2, ..., img_10), không sắp theo chữ cái.

Quy trình (B1 -> B6):
    B1. Ảnh xám -> CLAHE -> SIFT                       (tìm điểm đặc trưng)
    B2. BFMatcher (L2, k = 2) + ratio test của Lowe    (so khớp 2 ảnh liền kề)
    B3. RANSAC findHomography (ảnh sau -> ảnh trước)   (loại điểm khớp sai, tìm ma trận H)
    B4. Đánh giá từng cặp: inlier ratio, RMSE chiếu lại (hold-out 70/30), overlap đo được
    B5. Nhân dồn H về ảnh neo (ảnh ở giữa), warp, trộn biên bằng distance transform
    B6. Lưu ảnh ghép + bản đồ khung ảnh + transforms.json + file CSV + ảnh biểu đồ

Cách dùng nhanh:
    python stitching.py                  (chương trình hỏi đường dẫn thư mục ảnh)
    python stitching.py data/my_images
    python stitching.py data/my_images -o results/run1 --debug

Dùng như thư viện:
    from pathlib import Path
    from stitching import Config, stitch_folder
    result = stitch_folder(Path("data/my_images"), Path("results/my_images"), Config())
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import sys
import time
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Callable

import cv2 as cv
import numpy as np

__all__ = ["Config", "PairResult", "StitchError", "StitchResult", "stitch_folder"]

IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff"}
BOX_COLORS_BGR = [(30, 40, 255), (20, 210, 20), (255, 150, 0), (220, 20, 220)]  # đỏ, lục, lam, tím
SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_INPUT_NAME = "data"  # thư mục ảnh mặc định khi chạy không tham số
MOSAIC_NAME = "mosaic_SIFT.jpg"
MOSAIC_BOXES_NAME = "mosaic_SIFT_overlap_boxes.jpg"
TRANSFORMS_NAME = "transforms.json"
CHART_NAME = "pairwise_metrics_chart.png"
PAIRS_CSV_NAME = "pairwise_metrics.csv"
SIZE_CSV_NAME = "mosaic_size.csv"
DEBUG_PREVIEW_WIDTH = 2400  # chỉ thu nhỏ ảnh minh họa --debug, KHÔNG ảnh hưởng ảnh ghép hay số liệu


class StitchError(RuntimeError):
    """Lỗi khiến không thể ghép ảnh; thông điệp đã đủ rõ để in thẳng cho người dùng."""


# ==============================================================================
# 0. CẤU HÌNH & KẾT QUẢ
# ==============================================================================
@dataclass(frozen=True)
class Config:
    """Tham số của pipeline. Giá trị mặc định là bộ tham số đã dùng trong báo cáo tuần 4-8."""

    use_clahe: bool = True                # CLAHE chỉ dùng để TÌM điểm; ảnh ghép vẫn lấy từ ảnh gốc
    clahe_clip: float = 3.0
    clahe_grid: tuple[int, int] = (16, 16)
    nfeatures: int = 15000                # số điểm SIFT tối đa mỗi ảnh
    contrast_threshold: float = 0.01      # thấp hơn mặc định (0.04) vì bê tông trơn, ít đặc trưng
    ratio: float = 0.75                   # ngưỡng ratio test Lowe (Lowe đề xuất 0.8)
    ransac_thresh: float = 3.0            # điểm chiếu lệch <= 3 px được tính là inlier
    min_inliers: int = 20                 # cặp "thành công" khi có H và >= 20 inlier
    max_canvas: int = 20000               # cạnh tối đa (px) của ảnh ghép; vượt -> coi là H suy biến
    force: bool = False                   # True = vẫn ghép dù có cặp không đạt ngưỡng inlier (dễ ra ảnh rác)


@dataclass
class PairResult:
    """Kết quả của một cặp ảnh liền kề (ảnh i, ảnh i+1)."""

    label: str                  # ví dụ "1-2"
    img1: str
    img2: str
    kp1: int
    kp2: int
    good: int                   # số cặp khớp sau ratio test
    inliers: int                # số cặp khớp còn lại sau RANSAC
    success: bool               # có H và inliers >= min_inliers
    H: np.ndarray | None        # ảnh sau -> ảnh trước
    rmse: float | None          # RMSE chiếu lại đối xứng (px), None nếu không tính được
    overlap: float | None       # overlap đo được (0..1), None nếu không tính được
    feature_ms: float
    match_ms: float
    ransac_ms: float

    @property
    def inlier_ratio(self) -> float:
        return self.inliers / self.good if self.good else 0.0

    @property
    def total_ms(self) -> float:
        return self.feature_ms + self.match_ms + self.ransac_ms

    def csv_row(self, folder: str) -> dict[str, object]:
        return {
            "folder": folder, "pair": self.label, "img1": self.img1, "img2": self.img2,
            "kp1": self.kp1, "kp2": self.kp2, "good_matches": self.good,
            "ransac_inliers": self.inliers, "inlier_ratio": f"{self.inlier_ratio:.4f}",
            "reproj_rmse_px": _fmt(self.rmse),
            "feature_time_ms": f"{self.feature_ms:.2f}", "matching_time_ms": f"{self.match_ms:.2f}",
            "ransac_time_ms": f"{self.ransac_ms:.2f}", "total_time_ms": f"{self.total_ms:.2f}",
            "stitch_success": "success" if self.success else "fail",
        }


@dataclass
class StitchResult:
    mosaic: np.ndarray | None
    pairs: list[PairResult]
    output_dir: Path


@dataclass
class _Homography:
    H: np.ndarray | None
    inliers: int
    mask: list[int] | None
    rmse: float | None
    overlap: float | None
    ransac_ms: float


def _fmt(value: float | None, digits: int = 4) -> str:
    return "N/A" if value is None else f"{value:.{digits}f}"


# ==============================================================================
# 1. ĐỌC / GHI ẢNH (an toàn với đường dẫn có dấu tiếng Việt trên Windows)
# ==============================================================================
def read_image(path: Path) -> np.ndarray:
    """cv.imread không đọc được đường dẫn Unicode trên Windows -> đọc bytes rồi giải mã."""
    try:
        data = np.fromfile(str(path), dtype=np.uint8)
    except OSError as exc:
        raise StitchError(f"Không mở được file ảnh: {path} ({exc})") from exc
    image = cv.imdecode(data, cv.IMREAD_COLOR) if data.size else None
    if image is None:
        raise StitchError(f"Không đọc được ảnh (file hỏng hoặc sai định dạng): {path}")
    return image


def write_image(path: Path, image: np.ndarray) -> None:
    ok, buffer = cv.imencode(path.suffix or ".jpg", image)
    if not ok:
        raise StitchError(f"Không ghi được ảnh: {path}")
    buffer.tofile(str(path))


def list_images(folder: Path) -> list[Path]:
    """Mọi ảnh trong thư mục, sắp theo số đầu tiên trong tên file (img_2 đứng trước img_10)."""
    if not folder.is_dir():
        raise StitchError(f"Không tìm thấy thư mục ảnh: {folder}")
    files = [p for p in folder.iterdir()
             if p.is_file() and not p.name.startswith(".") and p.suffix.lower() in IMAGE_EXTS]

    def sort_key(p: Path) -> tuple[int, str]:
        match = re.search(r"\d+", p.stem)
        return (int(match.group()) if match else sys.maxsize, p.name)

    return sorted(files, key=sort_key)


# ==============================================================================
# 2. B1 - ĐẶC TRƯNG SIFT
# ==============================================================================
class FeatureExtractor:
    """Ảnh màu -> xám -> (CLAHE) -> SIFT. CLAHE chỉ phục vụ việc tìm điểm."""

    def __init__(self, cfg: Config) -> None:
        self._clahe = cv.createCLAHE(clipLimit=cfg.clahe_clip, tileGridSize=cfg.clahe_grid) \
            if cfg.use_clahe else None
        self._sift = cv.SIFT_create(nfeatures=cfg.nfeatures, contrastThreshold=cfg.contrast_threshold)

    def __call__(self, image: np.ndarray):
        gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY)
        if self._clahe is not None:
            gray = self._clahe.apply(gray)
        t0 = time.perf_counter()
        keypoints, descriptors = self._sift.detectAndCompute(gray, None)
        return keypoints, descriptors, (time.perf_counter() - t0) * 1000.0


# ==============================================================================
# 3. B2 - SO KHỚP + RATIO TEST
# ==============================================================================
def match_features(des1, des2, ratio: float):
    """Brute-force L2, 2 láng giềng gần nhất, giữ cặp nếu d1 < ratio * d2 (Lowe)."""
    if des1 is None or des2 is None:
        return [], 0.0
    t0 = time.perf_counter()
    knn = cv.BFMatcher(cv.NORM_L2).knnMatch(des1, des2, k=2)
    good = [pair[0] for pair in knn
            if len(pair) == 2 and pair[0].distance < ratio * pair[1].distance]
    return good, (time.perf_counter() - t0) * 1000.0


# ==============================================================================
# 4. B3 + B4 - RANSAC HOMOGRAPHY VÀ ĐÁNH GIÁ CẶP
# ==============================================================================
def _reprojection_rmse_and_overlap(shape1, shape2, pts1, pts2, H_full, mask):
    """RMSE chiếu lại đối xứng (hold-out 70/30 trên tập inlier) và overlap đo được.

    - RMSE: chia ngẫu nhiên (seed cố định) inlier thành 70% để ước lượng lại H, 30% để đo sai số
      hai chiều (2->1 và 1->2) -> độc lập với H do RANSAC chọn. Dưới 12 inlier thì dùng thẳng H_full.
    - Overlap: diện tích giao giữa khung ảnh 1 và khung ảnh 2 sau khi warp / diện tích ảnh nhỏ hơn.
    """
    if H_full is None or mask is None:
        return None, None
    keep = mask.ravel().astype(bool)
    n_in = int(keep.sum())
    if n_in < 4:
        return None, None

    in1, in2 = pts1[keep], pts2[keep]
    if n_in >= 12:
        perm = np.random.RandomState(seed=100 + n_in).permutation(n_in)
        split = max(4, int(round(n_in * 0.70)))
        train, test = perm[:split], perm[split:]
        if len(test) < 4:
            test = perm
        H_eval, _ = cv.findHomography(in2[train], in1[train], 0)
        if H_eval is None:
            H_eval = H_full
        eval1, eval2 = in1[test], in2[test]
    else:
        H_eval, eval1, eval2 = H_full, in1, in2

    forward = np.sum((cv.perspectiveTransform(eval2, H_eval).reshape(-1, 2)
                      - eval1.reshape(-1, 2)) ** 2, axis=1)
    try:
        backward = np.sum((cv.perspectiveTransform(eval1, np.linalg.inv(H_eval)).reshape(-1, 2)
                           - eval2.reshape(-1, 2)) ** 2, axis=1)
        sq_err = 0.5 * (forward + backward)
    except np.linalg.LinAlgError:
        sq_err = forward
    rmse = float(np.sqrt(np.mean(sq_err)))

    h1, w1 = shape1[:2]
    h2, w2 = shape2[:2]
    corners2 = np.float32([[0, 0], [w2, 0], [w2, h2], [0, h2]]).reshape(-1, 1, 2)
    poly2_in_1 = cv.perspectiveTransform(corners2, H_full).reshape(-1, 2).astype(np.float32)
    poly1 = np.float32([[0, 0], [w1, 0], [w1, h1], [0, h1]])
    try:
        inter_area, _ = cv.intersectConvexConvex(poly2_in_1, poly1)
        denom = min(float(w1 * h1), abs(cv.contourArea(poly2_in_1)))
        overlap = float(inter_area / denom) if denom > 0 else 0.0
    except cv.error:
        overlap = 0.0
    return rmse, overlap


def estimate_homography(shape1, shape2, kp1, kp2, good, cfg: Config) -> _Homography:
    """RANSAC tìm H (ảnh 2 -> ảnh 1). Chỉ chạy khi có đủ >= min_inliers cặp khớp tốt."""
    if len(good) < cfg.min_inliers:
        return _Homography(None, 0, None, None, None, 0.0)

    pts1 = np.float32([kp1[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
    pts2 = np.float32([kp2[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
    t0 = time.perf_counter()
    H, mask = cv.findHomography(pts2, pts1, cv.RANSAC, cfg.ransac_thresh)
    ransac_ms = (time.perf_counter() - t0) * 1000.0
    if H is None or mask is None:
        return _Homography(None, 0, None, None, None, ransac_ms)

    mask_list = mask.ravel().tolist()
    rmse, overlap = _reprojection_rmse_and_overlap(shape1, shape2, pts1, pts2, H, mask)
    return _Homography(H, int(sum(mask_list)), mask_list, rmse, overlap, ransac_ms)


# ==============================================================================
# 5. B5 - GHÉP TOÀN CẢNH
# ==============================================================================
def _line_thickness(width: int, height: int) -> int:
    return max(4, int(round(min(width, height) / 300.0)))


def compose_mosaic(images: list[np.ndarray], H_pairs: list[np.ndarray | None], max_canvas: int):
    """Nhân dồn H về ảnh neo n//2, warp từng ảnh lên canvas chung, trộn bằng distance transform.

    Trả về (mosaic, polygons, anchor, transforms).
    polygons[i] là khung ảnh i trên mosaic (dùng để vẽ bản đồ khung);
    transforms[i] là ma trận 3x3 đưa tọa độ pixel của ảnh i vào tọa độ của ảnh ghép.
    """
    n = len(images)
    missing = [f"{i + 1}-{i + 2}" for i, H in enumerate(H_pairs) if H is None]
    if missing:
        raise StitchError(
            f"Không tính được homography cho cặp: {', '.join(missing)}. "
            "Hai ảnh này không đủ điểm khớp - hãy tăng overlap hoặc kiểm tra thứ tự/nội dung ảnh.")

    anchor = n // 2
    to_anchor: list[np.ndarray] = [np.eye(3)] * n
    for i in range(anchor + 1, n):
        H = to_anchor[i - 1] @ H_pairs[i - 1]
        to_anchor[i] = H / H[2, 2]
    for i in range(anchor - 1, -1, -1):
        try:
            H = to_anchor[i + 1] @ np.linalg.inv(H_pairs[i])
        except np.linalg.LinAlgError as exc:
            raise StitchError(f"Homography cặp {i + 1}-{i + 2} suy biến (không nghịch đảo được).") from exc
        to_anchor[i] = H / H[2, 2]

    corners = []
    for img, H in zip(images, to_anchor):
        h, w = img.shape[:2]
        pts = np.float32([[0, 0], [0, h], [w, h], [w, 0]]).reshape(-1, 1, 2)
        corners.append(cv.perspectiveTransform(pts, H))
    all_corners = np.concatenate(corners, axis=0).reshape(-1, 2)
    if not np.isfinite(all_corners).all() or np.abs(all_corners).max() > 1e7:
        raise StitchError("Ma trận biến đổi bị suy biến (tọa độ vô hạn/quá lớn); bỏ qua ghép toàn cảnh.")

    xmin, ymin = np.floor(all_corners.min(axis=0)).astype(np.int64)
    xmax, ymax = np.ceil(all_corners.max(axis=0)).astype(np.int64)
    canvas_w, canvas_h = int(xmax - xmin), int(ymax - ymin)
    if not (0 < canvas_w <= max_canvas and 0 < canvas_h <= max_canvas):
        raise StitchError(
            f"Ảnh ghép dự kiến {canvas_w}x{canvas_h} px, vượt giới hạn {max_canvas} px "
            "(ma trận biến đổi suy biến hoặc sai số tích lũy quá lớn); bỏ qua ghép toàn cảnh.")

    shift = np.array([[1, 0, -xmin], [0, 1, -ymin], [0, 0, 1]], dtype=np.float64)
    thick = _line_thickness(canvas_w, canvas_h)
    try:
        acc = np.zeros((canvas_h, canvas_w, 3), dtype=np.float32)
        weight = np.zeros((canvas_h, canvas_w), dtype=np.float32)
    except MemoryError as exc:
        raise StitchError(f"Không đủ RAM để tạo ảnh ghép {canvas_w}x{canvas_h} px.") from exc

    polygons = []
    transforms = []
    for i, img in enumerate(images):
        h, w = img.shape[:2]
        H_shifted = shift @ to_anchor[i]
        transforms.append(H_shifted)
        warped = cv.warpPerspective(img, H_shifted, (canvas_w, canvas_h))
        valid = cv.warpPerspective(np.ones((h, w), dtype=np.uint8), H_shifted,
                                   (canvas_w, canvas_h), flags=cv.INTER_NEAREST)
        dist = cv.distanceTransform((valid > 0).astype(np.uint8), cv.DIST_L2, 3)  # trọng số = xa biên
        acc += warped.astype(np.float32) * dist[:, :, None]
        weight += dist

        inset = i * (thick * 2 + 4)  # lùi dần từng ảnh để các khung không chồng khít lên nhau
        box = np.float32([[inset, inset], [inset, h - inset],
                          [w - inset, h - inset], [w - inset, inset]]).reshape(-1, 1, 2)
        polygons.append(np.int32(cv.perspectiveTransform(box, H_shifted)))

    mosaic = np.zeros((canvas_h, canvas_w, 3), dtype=np.uint8)
    filled = weight > 0
    mosaic[filled] = (acc[filled] / weight[filled, None]).astype(np.uint8)
    return mosaic, polygons, anchor, transforms


def _frame_corners(H: np.ndarray, width: int, height: int) -> np.ndarray:
    """Bốn góc của khung ảnh (trái-trên, phải-trên, phải-dưới, trái-dưới) sau khi đưa vào ảnh ghép."""
    pts = np.float32([[0, 0], [width, 0], [width, height], [0, height]]).reshape(-1, 1, 2)
    return cv.perspectiveTransform(pts, H).reshape(-1, 2)


def write_transforms_json(path: Path, paths: list[Path], images: list[np.ndarray], transforms: list[np.ndarray],
                          anchor: int, mosaic_shape: tuple[int, ...], pairs: list[PairResult]) -> None:
    """Lưu phép biến đổi từng ảnh và vùng chồng lấp của từng cặp, để đối chiếu hoặc dùng lại ở bước sau."""
    frames = [_frame_corners(H, img.shape[1], img.shape[0]) for H, img in zip(transforms, images)]

    image_rows = []
    for i, (p, img, H, corners) in enumerate(zip(paths, images, transforms, frames), start=1):
        image_rows.append({
            "index": i, "file": p.name, "width": int(img.shape[1]), "height": int(img.shape[0]),
            "H_to_mosaic": H.tolist(),
            "corners_in_mosaic": corners.astype(np.float64).round(2).tolist(),
        })

    pair_rows = []
    for i, pair in enumerate(pairs):
        area, poly = cv.intersectConvexConvex(frames[i].astype(np.float32), frames[i + 1].astype(np.float32))
        pair_rows.append({
            "pair": pair.label, "img1": pair.img1, "img2": pair.img2,
            "success": bool(pair.success), "ransac_inliers": int(pair.inliers),
            "reproj_rmse_px": None if pair.rmse is None else round(float(pair.rmse), 4),
            "overlap_area_px": round(float(area), 1),
            "overlap_polygon_in_mosaic": [] if area <= 0 or poly is None else poly.reshape(-1, 2).astype(np.float64).round(2).tolist(),
            "H_next_to_prev": None if pair.H is None else pair.H.tolist(),
        })

    data = {
        "description": ("H_to_mosaic đưa tọa độ pixel (x, y) của ảnh gốc vào tọa độ ảnh ghép: "
                        "[x', y', 1] ~ H_to_mosaic @ [x, y, 1]. Gốc tọa độ ở góc trên trái, đơn vị pixel. "
                        "H_next_to_prev đưa ảnh i+1 về ảnh i (kết quả RANSAC của từng cặp)."),
        "mosaic": {"width": int(mosaic_shape[1]), "height": int(mosaic_shape[0])},
        "anchor_image": anchor + 1,
        "images": image_rows,
        "pairs": pair_rows,
    }
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")


def draw_overlap_boxes(mosaic: np.ndarray, polygons: list[np.ndarray]) -> np.ndarray:
    """Vẽ khung từng ảnh gốc (đánh số) lên bản sao của ảnh ghép để thấy vùng chồng lấn."""
    out = mosaic.copy()
    h, w = out.shape[:2]
    thick = _line_thickness(w, h)
    font_scale = max(0.85, min(2.2, w / 1050.0))
    for i, poly in enumerate(polygons):
        color = BOX_COLORS_BGR[i % len(BOX_COLORS_BGR)]
        cv.polylines(out, [poly], True, color, thick, cv.LINE_AA)
        x, y = poly.reshape(-1, 2).min(axis=0)
        org = (int(np.clip(x + 3 * thick, 0, w - 1)), int(np.clip(y + 50 * font_scale + 3 * thick, 0, h - 1)))
        cv.putText(out, f"{i + 1}", org, cv.FONT_HERSHEY_SIMPLEX, font_scale, color,
                   max(2, thick - 1), cv.LINE_AA)
    return out


# ==============================================================================
# 6. HÌNH MINH HỌA (--debug) VÀ GHI CSV
# ==============================================================================
def _shrink(image: np.ndarray, max_w: int = DEBUG_PREVIEW_WIDTH) -> np.ndarray:
    h, w = image.shape[:2]
    if w <= max_w:
        return image
    return cv.resize(image, (max_w, max(1, int(round(h * max_w / w)))), interpolation=cv.INTER_AREA)


def _save_debug_images(debug_dir: Path, images, keypoints, pair_data) -> None:
    debug_dir.mkdir(parents=True, exist_ok=True)
    for i, (img, kps) in enumerate(zip(images, keypoints), start=1):
        vis = cv.drawKeypoints(img, kps, None, flags=cv.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS)
        write_image(debug_dir / f"keypoints_{i}.jpg", _shrink(vis))
    for label, i, good, mask in pair_data:
        vis = cv.drawMatches(images[i], keypoints[i], images[i + 1], keypoints[i + 1], good, None,
                             matchColor=(0, 230, 0) if mask is not None else (0, 165, 255),
                             matchesMask=mask, flags=cv.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS)
        write_image(debug_dir / f"pair_{label}_matches.jpg", _shrink(vis))


def _write_csv(path: Path, rows: list[dict[str, object]]) -> None:
    with open(path, "w", newline="", encoding="utf-8-sig") as f:  # utf-8-sig: Excel mở không lỗi font
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def save_metrics_chart(path: Path, pairs: list[PairResult], folder_name: str, min_inliers: int) -> bool:
    """Vẽ ảnh biểu đồ từ số liệu của pairwise_metrics.csv. Trả về False nếu chưa cài matplotlib.

    Chỉ vẽ các thông số chính: Good matches, Inliers, Min inliers, Inlier ratio, RMSE, Time.
    """
    try:
        import matplotlib
        matplotlib.use("Agg")  # chỉ lưu file, không mở cửa sổ
        import matplotlib.pyplot as plt
    except ImportError:
        return False

    blue, aqua, orange, gray = "#2a78d6", "#1baf7a", "#eb6834", "#898781"
    n = len(pairs)
    x = np.arange(n)
    labels = [p.label if p.success else f"{p.label}\n(chưa đạt)" for p in pairs]
    show_values = n <= 12
    width = 0.4 if n <= 2 else 0.7

    good = [p.good for p in pairs]
    inl = [p.inliers for p in pairs]
    ratio = [p.inlier_ratio * 100 for p in pairs]
    time_ms = [p.total_ms for p in pairs]
    # cặp chưa đạt chỉ có vài điểm khớp đúng nên RMSE không đáng tin: để trống
    rmse = [np.nan if (p.rmse is None or not p.success) else p.rmse for p in pairs]

    n_ok = sum(p.success for p in pairs)
    fig_w = min(24, max(12, 0.5 * n + 8))
    fig, axes = plt.subplots(2, 2, figsize=(fig_w, 8))
    fig.suptitle(f"Số liệu ghép ảnh: {folder_name}  |  {n_ok}/{n} cặp đạt", fontsize=15, fontweight="bold")

    def style(ax, title, ylabel, pad=6):
        ax.set_title(title, fontsize=12, loc="left", pad=pad)
        ax.set_ylabel(ylabel, fontsize=10)
        ax.set_xticks(x)
        ax.set_xticklabels(labels, fontsize=9 if n <= 12 else 7)
        ax.set_xlabel("Cặp ảnh liền nhau", fontsize=9)
        ax.grid(axis="y", color="#d9d8d2", linewidth=0.8)
        ax.set_axisbelow(True)
        for side in ("top", "right", "left"):
            ax.spines[side].set_visible(False)
        ax.tick_params(axis="y", length=0)
        ax.margins(y=0.12)

    def annotate(ax, bars, values, digits):
        if not show_values:
            return
        for bar, v in zip(bars, values):
            if not np.isnan(v):
                ax.annotate(f"{v:,.{digits}f}", (bar.get_x() + bar.get_width() / 2, bar.get_height()),
                            ha="center", va="bottom", fontsize=9, xytext=(0, 2), textcoords="offset points")

    def mark_failed(bars):
        for bar, p in zip(bars, pairs):
            if not p.success:
                bar.set_hatch("//")
                bar.set_edgecolor("white")

    # 1. Good matches, Inliers, Min inliers
    ax = axes[0, 0]
    w = width / 2
    ax.bar(x - w / 2, good, w, color=blue, label="Good matches")
    b2 = ax.bar(x + w / 2, inl, w, color=aqua, label="Inliers")
    annotate(ax, b2, inl, 0)  # chỉ ghi số của cột Inliers cho đỡ chen nhau
    mark_failed(b2)
    ax.axhline(min_inliers, color=orange, linestyle="--", linewidth=1.2, label=f"Min inliers ({min_inliers})")
    ax.legend(fontsize=8, frameon=False, loc="lower left", bbox_to_anchor=(0, 1.0), ncol=3, columnspacing=1.0,
              handlelength=1.2)
    style(ax, "Good matches và Inliers (điểm)", "Số điểm", pad=26)

    # 2. Inlier ratio
    ax = axes[0, 1]
    b = ax.bar(x, ratio, width, color=blue)
    annotate(ax, b, ratio, 1)
    mark_failed(b)
    ax.set_ylim(0, 110)
    style(ax, "Inlier ratio (%)", "%", pad=26)

    # 3. RMSE
    ax = axes[1, 0]
    b = ax.bar(x, [0 if np.isnan(v) else v for v in rmse], width, color=blue)
    annotate(ax, b, rmse, 2)
    for i, v in enumerate(rmse):
        if np.isnan(v):
            ax.text(i, 0.03, "chưa đánh giá", transform=ax.get_xaxis_transform(), rotation=90,
                    ha="center", va="bottom", fontsize=8, color=gray)
    style(ax, "RMSE chiếu lại (px), càng nhỏ càng tốt", "pixel")
    valid_rmse = [v for v in rmse if not np.isnan(v)]
    ax.set_ylim(0, max(valid_rmse) * 1.2 if valid_rmse else 1)  # trục luôn bắt đầu từ 0

    # 4. Time
    ax = axes[1, 1]
    b = ax.bar(x, time_ms, width, color=blue)
    annotate(ax, b, time_ms, 0)
    style(ax, "Thời gian xử lý mỗi cặp (ms)", "ms")
    ax.set_ylim(bottom=0)

    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(str(path), dpi=130)
    plt.close(fig)
    return True


# ==============================================================================
# 7. HÀM CHÍNH: GHÉP MỘT THƯ MỤC ẢNH
# ==============================================================================
def stitch_folder(input_dir: Path | str, output_dir: Path | str, cfg: Config | None = None,
                  debug: bool = False, verbose: bool = True) -> StitchResult:
    """Chạy B1..B6 cho mọi ảnh trong input_dir, lưu kết quả vào output_dir.

    Raises StitchError nếu thư mục sai, ảnh không đọc được, hoặc không ghép được toàn cảnh.
    Nếu chỉ riêng bước ghép (B5) thất bại, các file CSV vẫn được lưu rồi mới raise.
    """
    cfg = cfg or Config()
    input_dir, output_dir = Path(input_dir), Path(output_dir)
    log: Callable[..., None] = print if verbose else (lambda *_a, **_k: None)

    paths = list_images(input_dir)
    n = len(paths)
    if n < 2:
        raise StitchError(f"Cần ít nhất 2 ảnh trong {input_dir} (hiện có {n}).")
    folder_name = input_dir.resolve().name
    no_digit = [p.name for p in paths if not re.search(r"\d+", p.stem)]
    if no_digit:
        log(f"CẢNH BÁO: file không có số trong tên, bị xếp cuối theo thứ tự chữ cái: {', '.join(no_digit)}")

    log("=" * 95)
    log(f"GHÉP {n} ẢNH ({n - 1} cặp) TRONG: {input_dir}")
    log(f"CLAHE {'bật' if cfg.use_clahe else 'tắt'} | SIFT {cfg.nfeatures} điểm | ratio {cfg.ratio} | "
        f"RANSAC {cfg.ransac_thresh} px | thành công khi >= {cfg.min_inliers} inlier")
    log("=" * 95)
    for i, p in enumerate(paths, start=1):
        log(f"  Ảnh {i}: {p.name}")

    images = [read_image(p) for p in paths]
    sizes = {img.shape[:2] for img in images}
    if len(sizes) > 1:
        log("CẢNH BÁO: các ảnh có kích thước khác nhau; vẫn ghép được nhưng nên dùng ảnh cùng kích thước.")

    # B1. Điểm đặc trưng
    extract = FeatureExtractor(cfg)
    features = [extract(img) for img in images]
    keypoints = [f[0] for f in features]
    log("  B1 keypoints  : " + ", ".join(f"ảnh {i + 1}={len(k)}" for i, k in enumerate(keypoints)))

    # B2-B4. Từng cặp liền kề
    pairs: list[PairResult] = []
    H_pairs: list[np.ndarray | None] = []
    debug_pairs = []
    for i in range(n - 1):
        label = f"{i + 1}-{i + 2}"
        kp1, des1, t1 = features[i]
        kp2, des2, t2 = features[i + 1]
        good, match_ms = match_features(des1, des2, cfg.ratio)
        geo = estimate_homography(images[i].shape, images[i + 1].shape, kp1, kp2, good, cfg)
        pair = PairResult(
            label=label, img1=paths[i].name, img2=paths[i + 1].name, kp1=len(kp1), kp2=len(kp2),
            good=len(good), inliers=geo.inliers,
            success=geo.H is not None and geo.inliers >= cfg.min_inliers,
            H=geo.H, rmse=geo.rmse, overlap=geo.overlap,
            feature_ms=t1 + t2, match_ms=match_ms, ransac_ms=geo.ransac_ms)
        pairs.append(pair)
        H_pairs.append(geo.H)
        debug_pairs.append((label, i, good, geo.mask))
        log(f"  Cặp {label:<6}: B2 good = {pair.good:>5} | B3 inliers = {pair.inliers:>5} "
            f"({pair.inlier_ratio * 100:5.1f}%) | B4 RMSE = {_fmt(pair.rmse, 3):>7} px, "
            f"overlap đo = {'N/A' if pair.overlap is None else f'{pair.overlap * 100:.1f}%':>6} "
            f"-> {'Thành công' if pair.success else 'Thất bại'}")

    # B5. Ghép toàn cảnh
    mosaic = polygons = transforms = None
    stitch_error: StitchError | None = None
    try:
        failed = [p.label for p in pairs if not p.success]
        if failed and not cfg.force:
            raise StitchError(
                f"Cặp {', '.join(failed)} không đạt ngưỡng {cfg.min_inliers} inlier nên không ghép "
                "(ghép từ cặp kém tin cậy sẽ ra ảnh méo/rác). Hãy kiểm tra thứ tự ảnh, tăng overlap, "
                "hoặc dùng --force để ghép bất chấp.")
        mosaic, polygons, anchor, transforms = compose_mosaic(images, H_pairs, cfg.max_canvas)
        log(f"  B5 ghép       : panorama {mosaic.shape[1]}x{mosaic.shape[0]} px (neo = ảnh {anchor + 1})")
    except StitchError as exc:
        stitch_error = exc
        log(f"  B5 ghép       : THẤT BẠI - {exc}")

    # B6. Lưu kết quả (CSV luôn được lưu, kể cả khi ghép thất bại, để còn xem cặp nào hỏng)
    output_dir.mkdir(parents=True, exist_ok=True)
    _write_csv(output_dir / PAIRS_CSV_NAME, [p.csv_row(folder_name) for p in pairs])
    try:
        chart_saved = save_metrics_chart(output_dir / CHART_NAME, pairs, folder_name, cfg.min_inliers)
    except Exception as exc:  # biểu đồ chỉ là phần phụ, không để làm dừng việc ghép ảnh
        chart_saved = False
        log(f"  Biểu đồ       : chưa vẽ được ({exc})")
    else:
        if not chart_saved:
            log("  Biểu đồ       : bỏ qua vì chưa cài matplotlib (gõ: pip install matplotlib)")
    if mosaic is None:  # tránh nhầm ảnh ghép cũ của lần chạy trước với kết quả lần này
        for stale in (MOSAIC_NAME, MOSAIC_BOXES_NAME, TRANSFORMS_NAME):
            (output_dir / stale).unlink(missing_ok=True)

    n_ok = sum(p.success for p in pairs)
    h0, w0 = images[0].shape[:2]
    size_row: dict[str, object] = {
        "folder": folder_name, "images": n, "pairs_success": f"{n_ok}/{n - 1}",
        "input_width_px": w0, "input_height_px": h0,
        "mosaic_width_px": "N/A", "mosaic_height_px": "N/A", "mosaic_file_MB": "N/A", "mosaic_file": "N/A",
    }
    if mosaic is not None:
        mosaic_path = output_dir / MOSAIC_NAME
        write_image(mosaic_path, mosaic)
        write_image(output_dir / MOSAIC_BOXES_NAME, draw_overlap_boxes(mosaic, polygons))
        write_transforms_json(output_dir / TRANSFORMS_NAME, paths, images, transforms, anchor, mosaic.shape, pairs)
        size_mb = mosaic_path.stat().st_size / (1024 * 1024)
        size_row.update(mosaic_width_px=mosaic.shape[1], mosaic_height_px=mosaic.shape[0],
                        mosaic_file_MB=f"{size_mb:.2f}", mosaic_file=MOSAIC_NAME)
        log(f"  Kích thước    : {mosaic.shape[1]} x {mosaic.shape[0]} px (rộng x cao) | {size_mb:.2f} MB")
    _write_csv(output_dir / SIZE_CSV_NAME, [size_row])
    if debug:
        _save_debug_images(output_dir / "debug", images, keypoints, debug_pairs)

    log(f"  Tổng kết      : {n_ok}/{n - 1} cặp thành công | ảnh ghép: {'có' if mosaic is not None else 'KHÔNG'}")
    log(f"  Đã lưu kết quả: {output_dir}")
    if mosaic is not None and n_ok < n - 1:  # chỉ xảy ra khi --force
        log("  CẢNH BÁO      : có cặp không đạt ngưỡng inlier (--force) -> ảnh ghép có thể méo/sai lệch.")
    if stitch_error is not None:
        raise stitch_error
    return StitchResult(mosaic=mosaic, pairs=pairs, output_dir=output_dir)


# ==============================================================================
# 8. DÒNG LỆNH
# ==============================================================================
def build_parser() -> argparse.ArgumentParser:
    default = Config()
    parser = argparse.ArgumentParser(
        prog="stitching.py",
        description="Ghép toàn bộ ảnh trong một thư mục thành ảnh toàn cảnh (SIFT + RANSAC Homography).",
        epilog=("Ví dụ:\n"
                "  python stitching.py                  (chương trình hỏi đường dẫn thư mục ảnh)\n"
                "  python stitching.py data/my_images\n"
                "  python stitching.py data/my_images -o results/run1 --debug\n"
                "  python stitching.py data/my_images --min-inliers 15 --ratio 0.8"),
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input_dir", type=Path, nargs="?", default=None,
                        help=("thư mục chứa các ảnh cần ghép (>= 2 ảnh, đặt tên có số thứ tự: 1.jpg, 2.jpg, ...). "
                              f"Bỏ trống thì chương trình sẽ hỏi đường dẫn khi chạy"))
    parser.add_argument("-o", "--output-dir", type=Path, default=None,
                        help="thư mục lưu kết quả (mặc định: results/<tên thư mục ảnh>)")
    parser.add_argument("--debug", action="store_true",
                        help="lưu thêm ảnh keypoints và ảnh điểm khớp từng cặp vào <output>/debug/")
    parser.add_argument("--no-clahe", action="store_true", help="tắt CLAHE trước khi tìm điểm SIFT")
    parser.add_argument("--nfeatures", type=int, default=default.nfeatures,
                        help="số điểm SIFT tối đa mỗi ảnh (mặc định: %(default)s)")
    parser.add_argument("--ratio", type=float, default=default.ratio,
                        help="ngưỡng ratio test của Lowe (mặc định: %(default)s)")
    parser.add_argument("--ransac-thresh", type=float, default=default.ransac_thresh,
                        help="ngưỡng sai số RANSAC, đơn vị px (mặc định: %(default)s)")
    parser.add_argument("--min-inliers", type=int, default=default.min_inliers,
                        help="số inlier tối thiểu để một cặp được coi là thành công (mặc định: %(default)s)")
    parser.add_argument("--max-canvas", type=int, default=default.max_canvas,
                        help="cạnh tối đa (px) của ảnh ghép, nên <= 32000 (mặc định: %(default)s)")
    parser.add_argument("--force", action="store_true",
                        help="vẫn ghép dù có cặp không đạt ngưỡng inlier (kết quả có thể méo/rác)")
    return parser


def main(argv: list[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):  # in tiếng Việt đúng trên console Windows
        try:
            stream.reconfigure(encoding="utf-8")
        except (AttributeError, ValueError):
            pass

    args = build_parser().parse_args(argv)
    cfg = replace(Config(), use_clahe=not args.no_clahe, nfeatures=args.nfeatures, ratio=args.ratio,
                  ransac_thresh=args.ransac_thresh, min_inliers=args.min_inliers,
                  max_canvas=args.max_canvas, force=args.force)
    input_dir = args.input_dir
    asked = False
    if input_dir is None:  # chạy không tham số (ví dụ bấm nút Run trong VS Code): hỏi đường dẫn
        asked = True
        try:
            typed = input("Dán đường dẫn thư mục chứa ảnh cần ghép rồi nhấn Enter\n"
                          f"(để trống = dùng thư mục '{DEFAULT_INPUT_NAME}' cạnh file code): ")
        except EOFError:
            typed = ""
        typed = typed.strip().strip('"').strip("'")
        input_dir = Path(typed).expanduser() if typed else SCRIPT_DIR / DEFAULT_INPUT_NAME
        if not input_dir.is_dir():
            if typed:
                print(f"LỖI: không tìm thấy thư mục '{typed}'. Kiểm tra lại đường dẫn.", file=sys.stderr)
            else:
                input_dir.mkdir(parents=True, exist_ok=True)
                print(f"Đã tạo sẵn thư mục {input_dir}\nHãy copy ảnh vào đó rồi chạy lại.", file=sys.stderr)
            return _finish(1, asked)
    output_dir = args.output_dir or SCRIPT_DIR / "results" / input_dir.resolve().name
    try:
        stitch_folder(input_dir, output_dir, cfg, debug=args.debug)
    except StitchError as exc:
        print(f"LỖI: {exc}", file=sys.stderr)
        return _finish(1, asked)
    return _finish(0, asked)


def _finish(code: int, asked: bool) -> int:
    """Khi chạy kiểu hỏi đường dẫn (bấm đúp / Run), giữ cửa sổ lại để người dùng đọc kết quả."""
    if asked and sys.stdin is not None and sys.stdin.isatty() and sys.platform == "win32":
        try:
            input("\nNhấn Enter để đóng...")
        except EOFError:
            pass
    return code


if __name__ == "__main__":
    sys.exit(main())
