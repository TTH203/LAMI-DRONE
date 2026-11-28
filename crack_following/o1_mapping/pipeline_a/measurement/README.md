# A3 — Đo hình học vết nứt

- **Skeleton:** trích đường tâm và đo chiều dài theo đoạn hoặc nhánh đã chốt.
- **EDT:** Minh phụ trách đo chiều rộng theo bản đồ khoảng cách.
- **EOB:** Phong phụ trách đo chiều rộng từ hai biên.

Hai phương pháp đo rộng dùng cùng mã mặt cắt và báo riêng những vị trí không đo được. Ghi đơn vị px, hoặc mm khi có hiệu chuẩn. Quy trình B tái sử dụng cùng code đo trên mask đã hợp nhất.

---

## Phần EOB (`eob_crack_measure.py`)

### 1. Tổng quan phương pháp
- **Trích xuất & cắt tỉa skeleton:** Dùng `skeletonize` trích khung xương 1-pixel, sau đó cắt tỉa râu nhiễu bằng đường kính lớn nhất (2-pass BFS) với `PRUNE_MODE = "diameter"` (hoặc `"none"` để giữ toàn bộ nhánh chữ T/X).
- **Đo bề rộng Edge-OrthoBoundary (EOB):** Tính hướng tiếp tuyến/pháp tuyến cục bộ trên skeleton bằng PCA (`K_SKEL = 21`) và xác định hai điểm biên đối xứng (`K_EDGE = 15`) để tính bề rộng theo đơn vị `px`.
- **Khớp vị trí mặt cắt:** Các điểm mặt cắt đầu vào được dời về điểm skeleton gần nhất trong bán kính `MAX_SNAP_DIST_PX = 20.0` px; các vị trí vượt quá ngưỡng hoặc không tìm được cặp biên sẽ được báo riêng là không đo được.

### 2. Dữ liệu đầu vào
Đặt trong `INPUT_DIR` (mặc định `EOB/mask_yolo`):
- **Ảnh mask nhị phân:** Mask thủ công hoặc mask nhị phân xuất từ YOLO (dạng `{0, 1}` hoặc `{0, 255}`).
- **File CSV mặt cắt chuẩn (`cuts`):** Chứa các cột `mat_cat`, `x1`, `y1`, `x2`, `y2`, `rong_px`.
- **Ảnh gốc / ảnh ghép (`image`):** Tùy chọn, dùng làm nền vẽ hình minh họa mặt cắt.
- **File CSV chiều dài thủ công (`MANUAL_LENGTH_CSV`):** Tùy chọn, gồm cột `anh` và `trung_binh_px` (hoặc truyền trực tiếp `manual_length`).

### 3. Yêu cầu thư viện
```bash
pip install numpy pandas opencv-python matplotlib scipy scikit-image
```

### 4. Cách chạy

**Cách 1 — Chạy hàng loạt theo cấu hình trong file:**
1. Sửa `INPUT_DIR`, `OUTPUT_DIR`, `MANUAL_LENGTH_CSV` và danh sách `JOBS` trong mục `PHẦN CẤU HÌNH NGƯỜI DÙNG` của `eob_crack_measure.py`.
2. Chạy:
   ```bash
   python eob_crack_measure.py
   ```

**Cách 2 — Chạy lẻ 1 ảnh qua Terminal (CLI):**
```bash
python eob_crack_measure.py --mask <path_mask> --cuts <path_cuts.csv> --image <path_anh_goc> --name <ten_anh> --out_dir <thu_muc_output>
```
Các tùy chọn bổ sung: `--manual_length`, `--max_snap_dist` (mặc định `20.0`), `--prune_mode` (`diameter` hoặc `none`).

### 5. Kết quả đầu ra (`OUTPUT_DIR`)
- `ket_qua_EOB_tat_ca_mat_cat.csv`: Kết quả chi tiết từng mặt cắt (tọa độ skeleton, tọa độ 2 điểm biên `eob_x1, eob_y1, eob_x2, eob_y2`, bề rộng `rong_EOB_px`, sai số và trạng thái đo được / không đo được).
- `bang_tong_hop_EOB.csv`: Bảng tổng hợp theo từng ảnh (`so_mat_cat_do_duoc`, `EOB_MAE_px`, `EOB_RMSE_px`, `EOB_MaxErr_px`, `chieu_dai_skeleton_px`).
- Ảnh minh họa các mặt cắt kèm lớp mask, skeleton, mặt cắt thủ công và đoạn đo EOB.

