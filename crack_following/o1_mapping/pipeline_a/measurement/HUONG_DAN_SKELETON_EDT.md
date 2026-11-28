# A3 - Đo hình học vết nứt (code): Skeleton + EDT

Chương trình đo **chiều dài** vết nứt bằng skeleton và **chiều rộng** bằng bản đồ khoảng cách (EDT), từ một mask nhị phân.
Đây là bước đo trong quy trình đo vết nứt bê tông từ video UAV. Phần đo chiều rộng từ hai biên (EOB) do Phong phụ trách, đặt cùng thư mục này.

```
video UAV -> tách ảnh -> ghép ảnh (A1) -> phân đoạn vết nứt (mask) -> [ đo: skeleton + EDT (file này) | EOB ] -> chiều dài, chiều rộng
```

Code đo chỉ nhận mask nên dùng được cho cả quy trình A (mask của ảnh ghép) và quy trình B (mask đã hợp nhất). Code nằm trong một file: `skeleton_edt.py`.

---

## Cách dùng

**Bước 1. Tải code và cài thư viện (làm một lần)**

- Lấy code: clone repo nhóm bằng GitHub Desktop, rồi mở thư mục `crack_following/o1_mapping/pipeline_a/measurement`.
- Cài Python (python.org) và chọn ô *Add Python to PATH* khi cài.
- Mở thư mục code trong terminal và gõ:

```
pip install -r requirements.txt
```

Lệnh này cài ba thư viện: `opencv-python` và `numpy` để xử lý ảnh, `scikit-image` để tìm skeleton.

**Bước 2. Chuẩn bị mask và danh sách mặt cắt** (xem mục *Chuẩn bị đầu vào*).

**Bước 3. Chạy chương trình**

```
python skeleton_edt.py mask.png --mat-cat mat_cat.csv
```

Nếu chỉ cần chiều dài thì bỏ `--mat-cat`. Kết quả được lưu tại: `results/<tên mask>/` (cạnh file `skeleton_edt.py`).

---

## Chuẩn bị đầu vào

**Mask.** Ảnh PNG (hoặc ảnh xám) cùng kích thước với ảnh gốc, **trắng = vết nứt**, đen = nền (điểm ảnh có giá trị lớn hơn 127 được tính là vết nứt). Đường dẫn có dấu tiếng Việt vẫn đọc được.

**Mặt cắt.** File CSV có bốn cột toạ độ, mỗi dòng một mặt cắt:

```
mat_cat,x1,y1,x2,y2
W01,1048,278,1062,274
W02,1084,386,1096,382
```

- `mat_cat` là tên mặt cắt (chữ hoặc số tuỳ ý). `(x1, y1)` và `(x2, y2)` là hai đầu của mặt cắt.
- Toạ độ tính bằng pixel, gốc ở góc trên bên trái, `x` sang phải, `y` xuống dưới.
- **Mask và toạ độ mặt cắt phải cùng một hệ toạ độ** (cùng kích thước ảnh). Chương trình không tự co giãn toạ độ.

---

## Kết quả

Các file được lưu trong `results/<tên mask>/`:

| File | Nội dung |
|------|----------|
| `chieu_dai.csv` | Chiều dài vết nứt (một dòng cho mỗi lần chạy) |
| `chieu_rong.csv` | Chiều rộng tại từng mặt cắt, kèm cột báo vị trí không đo được |

Các cột trong `chieu_dai.csv`:

| Cột | Ý nghĩa |
|-----|---------|
| `mask` | Tên file mask |
| `chieu_dai_px` | Chiều dài skeleton, đơn vị pixel. Là `chieu_dai_mm` khi có `--mm-tren-px` |
| `so_nhanh_DSE_cat` | Số nhánh thừa đã bị cắt bằng DSE |

Các cột trong `chieu_rong.csv`:

| Cột | Ý nghĩa |
|-----|---------|
| `mat_cat` | Tên mặt cắt |
| `rong_2EDT_px` | Chiều rộng = 2 × EDT tại điểm skeleton gần mặt cắt nhất (đơn vị pixel, hoặc `_mm`). **Để trống** khi không đo được |
| `do_duoc` | `1` là đo được, `0` là không đo được |
| `ly_do` | Lý do khi `do_duoc = 0`, nếu đo được thì để trống |

File CSV mở trực tiếp bằng Excel được.

---

## Vị trí không đo được

Một mặt cắt được báo riêng (`do_duoc = 0`, chiều rộng để trống) khi:

- skeleton rỗng (mask không có vết nứt), hoặc
- điểm skeleton gần mặt cắt nhất cách mặt cắt **xa hơn `EDT + 1` pixel**. Nghĩa là mặt cắt không chạm vào đĩa lớn nhất của điểm skeleton đó, thường do mặt cắt rơi vào chỗ vết nứt bị đứt hoặc nằm ngoài vết nứt.

**Quy tắc `EDT + 1 pixel` là tạm thời.** Phần "EDT" có lý do hình học (EDT là bán kính đĩa lớn nhất tại điểm skeleton). Dung sai 1 pixel do Minh chọn để bù sai lệch rời rạc hoá pixel, chưa có căn cứ thực nghiệm và chưa thống nhất với Phong cho phần EOB.

---

## Các tùy chọn

| Tùy chọn | Mặc định | Ý nghĩa |
|----------|----------|---------|
| `mask` | bắt buộc | File mask cần đo |
| `--mat-cat` | không có | File CSV mặt cắt (cột `mat_cat, x1, y1, x2, y2`). Bỏ qua thì chỉ đo chiều dài |
| `--ra` | `results/<tên mask>` | Thư mục lưu kết quả |
| `--mm-tren-px` | không có | Hệ số hiệu chuẩn (mm trên mỗi pixel). Có thì kết quả đổi sang mm, không có thì giữ pixel |

Ví dụ:

```
python skeleton_edt.py "D:\mask\IMG_2508.png" --mat-cat mat_cat.csv --ra results\lan_1 --mm-tren-px 0.25
```

Xem toàn bộ tùy chọn: `python skeleton_edt.py -h`

---

## Dùng trong code Python

```python
from skeleton_edt import do_vet_nut, doc_mask

mask = doc_mask("mask.png")                              # mảng 0/1
mat_cat = [("W01", 1048, 278, 1062, 274)]                # (tên, x1, y1, x2, y2)
kq = do_vet_nut(mask, mat_cat, mm_tren_px=None)          # None = pixel

print(kq["don_vi"], kq["chieu_dai"], kq["so_nhanh_DSE_cat"])
for r in kq["rong"]:                                     # kết quả từng mặt cắt
    print(r["mat_cat"], r["rong"], r["do_duoc"], r["ly_do"])
# kq["skeleton"] và kq["edt"] là mảng numpy, dùng để vẽ hoặc kiểm tra
```

Khi gọi từ Python, hàm chỉ trả về kết quả, không tự ghi file CSV.

---

## Cách chương trình làm việc

| Bước | Nội dung | Chi tiết |
|------|----------|----------|
| 1 | Làm sạch mask | Bỏ các mảnh rời có diện tích nhỏ hơn 5% mảnh lớn nhất. Lấp các lỗ (vùng nền bị vết nứt bao kín) có diện tích từ 100 pixel trở xuống |
| 2 | EDT | Khoảng cách từ mỗi điểm ảnh vết nứt tới điểm ảnh nền gần nhất (`cv.distanceTransform`) |
| 3 | Skeleton | Medial Axis Transform (`skimage.morphology.medial_axis`, `rng=0` để chạy lại ra cùng kết quả), rồi `skeletonize` để đường dày đúng 1 pixel |
| 4 | Cắt nhánh thừa | DSE (Discrete Skeleton Evolution): nhánh cuối nào chỉ tự che được ít hơn 75 pixel (`ALPHA = 75`) của hình vết nứt thì bị cắt |
| 5 | Chiều dài | Tổng độ dài các liên kết giữa hai pixel skeleton kề nhau: ngang hoặc dọc tính 1, chéo tính √2 |
| 6 | Chiều rộng | Tại mỗi mặt cắt, lấy điểm skeleton gần mặt cắt nhất, chiều rộng = 2 × EDT tại điểm đó |

Skeleton bằng MAT và cắt nhánh DSE làm theo mục 3.1 của bài Ong et al. (2022) (xem *Tài liệu*).

---

## Lưu ý

- **Chiều dài hiện là chiều dài của toàn bộ skeleton** sau khi cắt nhánh thừa, gồm mọi nhánh còn lại. Chương trình chưa tách chiều dài theo từng đoạn hoặc từng nhánh đã chốt.
- **Hai tham số làm sạch mask** (5% và 100 pixel) do Minh tự chọn, chưa có cơ sở lý thuyết hay thực nghiệm. Trên 4 mask kẻ tay đã thử, bước này không đổi điểm ảnh nào (theo ghi chú trong code tuần 8).
- **Chiều rộng là chiều rộng tại điểm skeleton gần mặt cắt**, không phải chiều rộng lớn nhất của vết nứt, và nó phụ thuộc vị trí mặt cắt.
- **Mask quyết định kết quả.** Mask YOLO hay dày hơn vết nứt thật nên chiều rộng đo ra thường lớn hơn đo tay. Chương trình đo đúng những gì mask có, không sửa mask.
- **Chưa thử** trên mask hợp nhất của quy trình B.
- **Đơn vị đo:** mặc định là pixel. Muốn đổi sang mm, cần hệ số `--mm-tren-px` từ thước hoặc vật mốc có kích thước đã biết trong ảnh.

---

## Khi chương trình báo vấn đề

| Thông báo hoặc hiện tượng | Cách xử lý |
|---------------------------|------------|
| `FileNotFoundError` | Đường dẫn mask hoặc file mặt cắt chưa đúng. Trên Windows, bấm chuột phải vào file và chọn **Copy as path** |
| `TypeError: '>' not supported between instances of 'NoneType' and 'int'` | File mask không mở được như một ảnh. Kiểm tra lại file |
| `KeyError: 'x2'` (hoặc `'x1'`, `'y1'`, `'y2'`, `'mat_cat'`) | File CSV mặt cắt thiếu cột đó. Cần đủ năm cột `mat_cat, x1, y1, x2, y2` |
| `Chieu dai: 0.00` và mọi mặt cắt không đo được | Mask không có điểm trắng nào (không có vết nứt trong mask) |
| Nhiều mặt cắt báo không đo được | Kiểm tra mask và toạ độ mặt cắt có cùng kích thước ảnh không (xem *Chuẩn bị đầu vào*) |
| Chữ tiếng Việt hiển thị chưa đúng trong terminal | Dùng Windows Terminal, hoặc đặt biến `PYTHONUTF8=1`. File kết quả không bị ảnh hưởng |

---

## Các file trong thư mục này

```
.
├── skeleton_edt.py              # code đo (chạy trực tiếp hoặc dùng như thư viện)
├── requirements.txt             # danh sách thư viện cần cài
├── HUONG_DAN_SKELETON_EDT.md    # file hướng dẫn này
└── README.md                    # mô tả chung của A3 (do nhóm viết)
```

Phần EOB của Phong sẽ nằm cùng thư mục. Thư mục `results/` do chương trình tạo ra và không đưa lên GitHub.

---

## Tài liệu

Ong, J. C. H., Ismadi, M.-Z. P., Wang, X. (2022). A hybrid method for pavement crack width measurement. *Measurement*, 197, 111260.
