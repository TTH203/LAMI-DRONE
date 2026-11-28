# =============================================================================
# A3 - ĐO HÌNH HỌC VẾT NỨT: SKELETON (chiều dài) + EDT (chiều rộng)   [Minh]
#
#   Input : mask nhị phân vết nứt (trắng = vết nứt) + danh sách mặt cắt (x1, y1, x2, y2)
#   Output: chiều dài (px hoặc mm), chiều rộng tại từng mặt cắt (px hoặc mm),
#           vị trí KHÔNG đo được được báo riêng (do_duoc = 0 + lý do)
#
#   Quy trình: làm sạch mask -> EDT -> skeleton (MAT) -> cắt nhánh thừa (DSE) -> đo
#   Hàm đo chỉ nhận mask, nên Quy trình B dùng lại nguyên code này trên mask đã hợp nhất.
#
# Dùng như thư viện:
#   from skeleton_edt import do_vet_nut
#   kq = do_vet_nut(mask, mat_cat, mm_tren_px=None)
#
# Dùng dòng lệnh:
#   python skeleton_edt.py mask.png --mat-cat mat_cat.csv [--ra thu_muc_ket_qua] [--mm-tren-px 0.25]
#   mat_cat.csv: cột mat_cat, x1, y1, x2, y2 (toạ độ px trên ảnh của mask)
#   Mặc định kết quả ghi vào results/<tên mask>/ cạnh file này.
#
# Cần: numpy, opencv-python, scikit-image
# =============================================================================
import os
import csv
import argparse
import numpy as np
import cv2 as cv
from skimage.morphology import medial_axis, skeletonize

# -----------------------------------------------------------------------------
# THAM SỐ
# -----------------------------------------------------------------------------
# Làm sạch mask - 2 tham số TỰ CHỌN (từ code tuần 7), chưa có cơ sở lý thuyết/thực nghiệm.
TI_LE_CHAM_ROI = 0.05    # bỏ mảnh có diện tích < 5% mảnh lớn nhất
LO_TOI_DA = 100          # lấp lỗ (vùng nền bị vết nứt bao kín) có diện tích <= 100 px

# Cắt nhánh thừa DSE - theo Ong et al. (2022), mục 3.1:
ALPHA = 75               # nhánh cuối có trọng số w < ALPHA thì bị cắt (giá trị của bài báo)

KERNEL_3x3 = np.ones((3, 3), np.uint8)
VONG_8 = [(-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1)]   # 8 láng giềng theo vòng


# =============================================================================
# 1. ĐỌC MASK
# =============================================================================
def doc_mask(path):
    """Mask -> mảng 0/1. Dùng imdecode để đọc được cả đường dẫn có dấu tiếng Việt."""
    anh = cv.imdecode(np.fromfile(path, np.uint8), cv.IMREAD_GRAYSCALE)
    return (anh > 127).astype(np.uint8)


# =============================================================================
# 2. LÀM SẠCH MASK
# =============================================================================
def lam_sach_mask(mask):
    """Bỏ chấm rời nhỏ, lấp lỗ nhỏ bên trong vết nứt."""
    mask = mask.copy()
    n, nhan, tk, _ = cv.connectedComponentsWithStats(mask, connectivity=8)
    if n > 2:                                                       # có hơn 1 mảnh
        dien_tich = tk[1:, cv.CC_STAT_AREA]
        giu = [i + 1 for i, a in enumerate(dien_tich) if a >= TI_LE_CHAM_ROI * dien_tich.max()]
        mask = np.isin(nhan, giu).astype(np.uint8)
    cao, rong = mask.shape
    n, nhan, tk, _ = cv.connectedComponentsWithStats(1 - mask, connectivity=4)
    for i in range(1, n):                                            # mảnh nền không chạm viền ảnh = lỗ
        x, y, w, h, dien_tich = tk[i]
        cham_vien = x == 0 or y == 0 or x + w == rong or y + h == cao
        if not cham_vien and dien_tich <= LO_TOI_DA:
            mask[nhan == i] = 1
    return mask


# =============================================================================
# 3. EDT + SKELETON
# =============================================================================
def tinh_EDT(mask):
    """Khoảng cách từ mỗi pixel vết nứt tới pixel nền gần nhất."""
    return cv.distanceTransform(mask, cv.DIST_L2, cv.DIST_MASK_PRECISE)


def tinh_skeleton(mask):
    """Skeleton bằng Medial Axis Transform (MAT) theo Ong et al. (2022): tâm các đĩa lớn nhất
    nằm trong vết nứt. medial_axis xoá pixel theo thứ tự ngẫu nhiên -> cố định rng=0 để chạy lại
    ra cùng kết quả; sau đó skeletonize để đường dày đúng 1 pixel (medial_axis đôi chỗ dày 2 pixel)."""
    S = medial_axis(mask > 0, rng=0)
    return skeletonize(S).astype(np.uint8)


# =============================================================================
# 3b. CẮT NHÁNH THỪA BẰNG DSE (Discrete Skeleton Evolution) - Ong et al. (2022) mục 3.1
#     Ý tưởng: hình vết nứt = hợp các đĩa (tâm = điểm skeleton, bán kính = EDT).            [Công thức 1]
#     Nhánh cuối nào chỉ tự mình che được ít pixel (w nhỏ) thì là nhánh thừa -> cắt.        [Công thức 2]
# =============================================================================
def lang_gieng(S):
    """bac = số láng giềng skeleton; cn = số lần chuyển 0 -> 1 khi đi một vòng 8 ô = số hướng đi ra.
    Điểm đầu: bac == 1. Điểm giao: cn >= 3."""
    cao, rong = S.shape
    p = np.pad((S > 0).astype(np.uint8), 1)
    vong = [p[1 + dy:1 + dy + cao, 1 + dx:1 + dx + rong] for dy, dx in VONG_8]
    bac = np.zeros(S.shape, np.int32)
    cn = np.zeros(S.shape, np.int32)
    for i in range(8):
        bac += vong[i]
        cn += ((vong[i] == 0) & (vong[(i + 1) % 8] == 1)).astype(np.int32)
    tren_skeleton = S > 0
    return np.where(tren_skeleton, bac, 0), np.where(tren_skeleton, cn, 0)


def them_dia(cnt, y, x, r, dau):
    """Cộng (dau=+1) / trừ (dau=-1) 1 vào mọi pixel của cnt trong đĩa tâm (y, x) bán kính r."""
    R = int(np.ceil(r))
    y0, y1 = max(0, y - R), min(cnt.shape[0], y + R + 1)
    x0, x1 = max(0, x - R), min(cnt.shape[1], x + R + 1)
    yy, xx = np.ogrid[y0:y1, x0:x1]
    trong_dia = ((yy - y) ** 2 + (xx - x) ** 2) < r * r
    cnt[y0:y1, x0:x1] += (trong_dia * dau).astype(cnt.dtype)


def xoa_pixel(S, cnt, dist, ys, xs):
    """Xoá pixel (ys, xs) khỏi skeleton và trừ đĩa của chúng khỏi cnt."""
    for y, x in zip(ys, xs):
        them_dia(cnt, y, x, dist[y, x], -1)
    S[ys, xs] = 0


def dung_lai_hinh(S, dist):
    """cnt[p] = số đĩa của skeleton phủ pixel p."""
    cnt = np.zeros(S.shape, np.int16)
    for y, x in zip(*np.nonzero(S)):
        them_dia(cnt, y, x, dist[y, x], +1)
    return cnt


def tim_nhanh_cuoi(S):
    """Nhánh cuối = đoạn skeleton có đúng 1 điểm đầu và sát một điểm giao. Trả về (list (ys, xs), vung_nut)."""
    bac, cn = lang_gieng(S)
    diem_dau = bac == 1
    vung_nut = cv.dilate((cn >= 3).astype(np.uint8), KERNEL_3x3) > 0
    doan = ((S > 0) & ~vung_nut).astype(np.uint8)
    n, nhan, tk, _ = cv.connectedComponentsWithStats(doan, connectivity=8)
    danh_sach = []
    for i in range(1, n):
        x, y, w, h, _ = tk[i]
        y0, y1, x0, x1 = max(0, y - 1), y + h + 1, max(0, x - 1), x + w + 1
        cua_so = nhan[y0:y1, x0:x1] == i
        if diem_dau[y0:y1, x0:x1][cua_so].sum() != 1:
            continue
        sat_nut = (cv.dilate(cua_so.astype(np.uint8), KERNEL_3x3) > 0) & vung_nut[y0:y1, x0:x1]
        if sat_nut.any():
            ys, xs = np.nonzero(cua_so)
            danh_sach.append((ys + y0, xs + x0))
    return danh_sach, vung_nut


def trong_so_nhanh(ys, xs, dist, cnt):
    """Công thức (2): w = số pixel mà CHỈ đĩa của nhánh này phủ."""
    R = int(np.ceil(dist[ys, xs].max())) + 1
    y0, y1 = max(0, ys.min() - R), min(cnt.shape[0], ys.max() + R + 1)
    x0, x1 = max(0, xs.min() - R), min(cnt.shape[1], xs.max() + R + 1)
    cnt_nhanh = np.zeros((y1 - y0, x1 - x0), np.int16)
    for y, x in zip(ys - y0, xs - x0):
        them_dia(cnt_nhanh, y, x, dist[y + y0, x + x0], +1)
    duy_nhat = (cnt_nhanh > 0) & (cnt_nhanh == cnt[y0:y1, x0:x1])
    return int(duy_nhat.sum())


def cat_nhanh_DSE(S, dist):
    """Lặp: tìm các nhánh cuối, tính w; nhánh có w nhỏ nhất mà w < ALPHA thì cắt, rồi tính lại; hết thì dừng.
    Sau mỗi lần cắt, xoá 1-2 pixel sót sát điểm giao cũ (cn == 1) để điểm giao cũ không còn là giao giả.
    Trả về (skeleton sau DSE, số nhánh đã cắt)."""
    S = S.copy()
    cnt = dung_lai_hinh(S, dist)
    so_cat = 0
    while True:
        nhanh, vung_nut = tim_nhanh_cuoi(S)
        if not nhanh:
            break
        w = [trong_so_nhanh(ys, xs, dist, cnt) for ys, xs in nhanh]
        i = int(np.argmin(w))
        if w[i] >= ALPHA:
            break
        xoa_pixel(S, cnt, dist, *nhanh[i])
        so_cat += 1
        for _ in range(3):                                          # dọn pixel sót sát điểm giao cũ
            _, cn = lang_gieng(S)
            sot = np.nonzero((S > 0) & (cn == 1) & vung_nut)
            if len(sot[0]) == 0:
                break
            xoa_pixel(S, cnt, dist, sot[0], sot[1])
    return S, so_cat


# =============================================================================
# 4. CHIỀU DÀI, CHIỀU RỘNG
# =============================================================================
def chieu_dai_skeleton(S):
    """Chiều dài = tổng độ dài mọi liên kết giữa 2 pixel skeleton kề nhau:
    ngang/dọc = 1, chéo = sqrt(2), mỗi liên kết tính 1 lần. Liên kết chéo bị bỏ nếu 2 pixel đã nối
    qua pixel góc chung (tránh cộng trùng tam giác 1 + 1 + sqrt2). Đơn vị: px."""
    A = np.pad(S > 0, 1)
    c, phai, duoi = A[1:-1, 1:-1], A[1:-1, 2:], A[2:, 1:-1]
    trai, duoi_phai, duoi_trai = A[1:-1, :-2], A[2:, 2:], A[2:, :-2]
    ngang_doc = (c & phai).sum() + (c & duoi).sum()
    cheo = (c & duoi_phai & ~phai & ~duoi).sum() + (c & duoi_trai & ~trai & ~duoi).sum()
    return float(ngang_doc + np.sqrt(2) * cheo)


def chieu_rong_mat_cat(S, edt, x1, y1, x2, y2):
    """Chiều rộng = 2 x EDT tại điểm skeleton gần đoạn mặt cắt (x1,y1)-(x2,y2) nhất.
    Trả về (W_px, do_duoc, ly_do). KHÔNG đo được (W = nan, do_duoc = 0) khi:
      - skeleton rỗng;
      - điểm skeleton gần nhất nằm ngoài đĩa của chính nó so với mặt cắt, tức khoảng cách từ điểm đó
        tới mặt cắt > EDT + 1 px -> mặt cắt rơi vào chỗ vết nứt đứt / skeleton không đi qua.
    Quy tắc "+1 px" là lựa chọn của Minh (dung sai rời rạc hoá pixel), CHƯA thống nhất với Phong."""
    ys, xs = np.nonzero(S)
    if len(ys) == 0:
        return float("nan"), 0, "skeleton rong"
    dx, dy = x2 - x1, y2 - y1
    t = np.clip(((xs - x1) * dx + (ys - y1) * dy) / (dx * dx + dy * dy), 0, 1)   # chiếu lên đoạn
    kc = np.hypot(xs - (x1 + t * dx), ys - (y1 + t * dy))
    i = int(np.argmin(kc))
    r = float(edt[ys[i], xs[i]])
    if kc[i] > r + 1:
        return float("nan"), 0, f"skeleton gan nhat cach mat cat {kc[i]:.1f} px > EDT+1 = {r + 1:.1f}"
    return 2.0 * r, 1, ""


# =============================================================================
# 5. HÀM CHÍNH: MASK -> KẾT QUẢ (Quy trình A và B dùng chung)
# =============================================================================
def do_vet_nut(mask, mat_cat=(), mm_tren_px=None):
    """mask: mảng 0/1 (hoặc 0/255) cùng cỡ ảnh. mat_cat: danh sách (ten, x1, y1, x2, y2).
    mm_tren_px: nếu có hiệu chuẩn thì đổi sang mm, nếu None thì giữ px.
    Trả về dict: don_vi, chieu_dai, so_nhanh_DSE_cat, rong (list dict: mat_cat, rong, do_duoc, ly_do),
    skeleton, edt."""
    mask = lam_sach_mask((np.asarray(mask) > 0).astype(np.uint8))
    edt = tinh_EDT(mask)
    S, so_cat = cat_nhanh_DSE(tinh_skeleton(mask), edt)
    k = 1.0 if mm_tren_px is None else float(mm_tren_px)
    rong = []
    for ten, x1, y1, x2, y2 in mat_cat:
        W, ok, ly_do = chieu_rong_mat_cat(S, edt, float(x1), float(y1), float(x2), float(y2))
        rong.append({"mat_cat": ten, "rong": W * k, "do_duoc": ok, "ly_do": ly_do})
    return {"don_vi": "px" if mm_tren_px is None else "mm",
            "chieu_dai": chieu_dai_skeleton(S) * k, "so_nhanh_DSE_cat": so_cat,
            "rong": rong, "skeleton": S, "edt": edt}


def ghi_csv(path, cot, dong):
    with open(path, "w", newline="", encoding="utf-8-sig") as f:    # utf-8-sig để Excel đọc đúng
        w = csv.writer(f)
        w.writerow(cot)
        w.writerows(dong)


def main():
    ap = argparse.ArgumentParser(description="Đo chiều dài (skeleton) và chiều rộng (EDT) vết nứt từ mask")
    ap.add_argument("mask", help="file mask nhị phân (trắng = vết nứt)")
    ap.add_argument("--mat-cat", help="CSV mặt cắt: mat_cat, x1, y1, x2, y2")
    ap.add_argument("--ra", default=None, help="thư mục ghi chieu_dai.csv, chieu_rong.csv (mặc định results/<tên mask>)")
    ap.add_argument("--mm-tren-px", type=float, default=None, help="hiệu chuẩn mm/px (bỏ trống = px)")
    a = ap.parse_args()

    mat_cat = []
    if a.mat_cat:
        with open(a.mat_cat, encoding="utf-8-sig") as f:
            mat_cat = [(r["mat_cat"], r["x1"], r["y1"], r["x2"], r["y2"]) for r in csv.DictReader(f)]
    kq = do_vet_nut(doc_mask(a.mask), mat_cat, a.mm_tren_px)

    if a.ra is None:
        a.ra = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results",
                            os.path.splitext(os.path.basename(a.mask))[0])
    os.makedirs(a.ra, exist_ok=True)
    dv = kq["don_vi"]
    ghi_csv(os.path.join(a.ra, "chieu_dai.csv"), ["mask", f"chieu_dai_{dv}", "so_nhanh_DSE_cat"],
            [[os.path.basename(a.mask), round(kq["chieu_dai"], 2), kq["so_nhanh_DSE_cat"]]])
    ghi_csv(os.path.join(a.ra, "chieu_rong.csv"), ["mat_cat", f"rong_2EDT_{dv}", "do_duoc", "ly_do"],
            [[r["mat_cat"], "" if not r["do_duoc"] else round(r["rong"], 2), r["do_duoc"], r["ly_do"]]
             for r in kq["rong"]])
    khong_do = [r["mat_cat"] for r in kq["rong"] if not r["do_duoc"]]
    print(f"Chieu dai: {kq['chieu_dai']:.2f} {dv} | DSE cat {kq['so_nhanh_DSE_cat']} nhanh | "
          f"{len(kq['rong']) - len(khong_do)}/{len(kq['rong'])} mat cat do duoc")
    if khong_do:
        print("KHONG do duoc:", ", ".join(khong_do))
    print("Da ghi:", os.path.abspath(a.ra))


if __name__ == "__main__":
    main()
