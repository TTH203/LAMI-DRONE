# A1 - Ghép ảnh (code): SIFT + RANSAC

Chương trình ghép nhiều ảnh trong một thư mục thành một ảnh dài (ảnh toàn cảnh).
Đây là một bước trong quy trình đo vết nứt bê tông từ video UAV:

```
video UAV -> tách ảnh (có phần chồng nhau) -> [ ghép ảnh: repo này ] -> tách vết nứt -> đo bề rộng, diện tích
```

Code ghép ảnh nằm trong một file: `stitching.py`. File `tao_anh_thu.py` (không bắt buộc) giúp tạo bộ ảnh thử.

---

## Cách dùng

**Bước 1. Tải code và cài thư viện (làm một lần)**

- Lấy code: clone repo nhóm bằng GitHub Desktop, rồi mở thư mục `crack_following/o1_mapping/pipeline_a/stitching`.
- Cài Python (python.org) và chọn ô *Add Python to PATH* khi cài.
- Mở thư mục code trong terminal và gõ:

```
pip install -r requirements.txt
```

Lệnh này cài ba thư viện: `opencv-python` và `numpy` để ghép ảnh, `matplotlib` để vẽ ảnh biểu đồ.

**Bước 2. Chạy chương trình**

- Cách 1: mở `stitching.py` trong VS Code rồi bấm nút ▶ (Run).
- Cách 2: gõ trong terminal:

```
python stitching.py
```

**Bước 3. Nhập đường dẫn thư mục ảnh**

Chương trình hiện dòng "Dán đường dẫn thư mục chứa ảnh cần ghép". Bạn dán đường dẫn vào rồi nhấn Enter.
Trên Windows, bấm chuột phải vào thư mục và chọn **Copy as path** để lấy đường dẫn.

Ảnh ghép được lưu tại: `results/<tên thư mục ảnh>/mosaic_SIFT.jpg` (cạnh file `stitching.py`).

---

## Chuẩn bị ảnh

Đặt các ảnh cần ghép vào một thư mục, đặt tên theo thứ tự di chuyển:

```
vet_nut_1/
├── 1.jpg
├── 2.jpg
└── 3.jpg
```

- Định dạng ảnh: `.jpg .jpeg .png .bmp .tif .tiff`.
- Thứ tự ghép lấy theo **số đầu tiên trong tên file**. Ví dụ `img_2` đứng trước `img_10`. Tên như `frame_001.png` cũng dùng được.
- Hai ảnh liền nhau cần có phần chung. Nên để phần chung khoảng **60-70%**. Với video quay cầm tay, 70% cho kết quả ổn định nhất trong các lần thử của đề tài. Ở mức 60% có cặp ảnh chỉ đạt khoảng 21 điểm khớp, gần sát mức tối thiểu (20).
- Nên dùng ảnh cùng kích thước và cùng một hướng di chuyển (ví dụ lướt dọc bức tường từ trái sang phải).
- Bề mặt cần có vân hoặc chi tiết. Bề mặt quá trơn hoặc có hoa văn lặp lại thì chương trình dễ nhận nhầm điểm khớp.

---

## Kết quả

Các file được lưu trong `results/<tên thư mục ảnh>/`:

| File | Nội dung |
|------|----------|
| `mosaic_SIFT.jpg` | Ảnh ghép (kết quả chính) |
| `transforms.json` | Phép biến đổi của từng ảnh vào ảnh ghép và vùng chung của từng cặp (xem mô tả bên dưới) |
| `mosaic_SIFT_overlap_boxes.jpg` | Ảnh ghép có vẽ khung và số thứ tự của từng ảnh gốc, giúp nhìn thấy phần chung |
| `pairwise_metrics.csv` | Số liệu của từng cặp ảnh liền nhau |
| `pairwise_metrics_chart.png` | Ảnh biểu đồ vẽ từ số liệu trong `pairwise_metrics.csv` (xem mô tả bên dưới) |
| `mosaic_size.csv` | Kích thước ảnh gốc, ảnh ghép và số cặp ghép đạt |
| `debug/` | Chỉ có khi dùng `--debug`: ảnh các điểm đặc trưng và điểm khớp của từng cặp |

Các cột trong `pairwise_metrics.csv`:

| Cột | Ý nghĩa |
|-----|---------|
| `pair`, `img1`, `img2` | Cặp ảnh, ví dụ `1-2` |
| `kp1`, `kp2` | Số điểm đặc trưng tìm được ở mỗi ảnh |
| `good_matches` | Số cặp điểm khớp sau bước lọc ratio test |
| `ransac_inliers`, `inlier_ratio` | Số cặp điểm khớp đúng sau RANSAC, và tỉ lệ so với `good_matches` |
| `reproj_rmse_px` | Sai số khi chiếu điểm sang ảnh còn lại (đơn vị pixel). Số càng nhỏ càng tốt |
| `*_time_ms` | Thời gian tìm đặc trưng, so khớp, RANSAC và tổng (mili giây) |
| `stitch_success` | `success` khi `ransac_inliers` đạt mức tối thiểu `--min-inliers`, ngược lại là `fail` |

### Ảnh biểu đồ `pairwise_metrics_chart.png`

Sau mỗi lần chạy, chương trình vẽ sẵn một ảnh gồm 4 ô, dùng đúng các thông số chính trong `pairwise_metrics.csv`, để xem nhanh chất lượng ghép mà không cần mở file CSV:

| Ô | Thông số | Cách đọc |
|---|----------|----------|
| 1 | Good matches, Inliers, Min inliers | Cột xanh lá (Inliers) càng cao càng chắc. Đường gạch cam là mức tối thiểu (Min inliers) |
| 2 | Inlier ratio (%) | Tỉ lệ Inliers trên Good matches, càng gần 100% càng tốt |
| 3 | RMSE chiếu lại (px) | Sai số, càng nhỏ càng tốt |
| 4 | Thời gian xử lý mỗi cặp (ms) | Thời gian tổng của từng cặp ảnh |

Tiêu đề của ảnh ghi tên thư mục ảnh và số cặp đạt, ví dụ `4/4 cặp đạt`.

Cặp ảnh chưa đạt mức tối thiểu được vẽ bằng cột gạch chéo và ghi "chưa đạt" dưới tên cặp. RMSE của cặp đó để trống ("chưa đánh giá"), vì chỉ có vài Inliers nên số này chưa đáng tin.

Ảnh biểu đồ cần thư viện `matplotlib`, đã nằm trong `requirements.txt`. Nếu máy chưa cài, chương trình vẫn ghép ảnh bình thường và bỏ qua ảnh biểu đồ. Cài thêm bằng lệnh `pip install matplotlib`.

### Nội dung của `transforms.json`

File này giúp các bước sau (ví dụ quy trình B) dùng lại đúng phép ghép của quy trình A. Tọa độ tính bằng pixel, gốc ở góc trên bên trái.

| Phần | Nội dung |
|------|----------|
| `mosaic` | Chiều rộng và chiều cao của ảnh ghép |
| `anchor_image` | Số thứ tự của ảnh mốc (ảnh được giữ nguyên vị trí) |
| `images[i].H_to_mosaic` | Ma trận 3x3 đưa tọa độ pixel của ảnh `i` vào tọa độ ảnh ghép: `[x', y', 1] ~ H @ [x, y, 1]` |
| `images[i].corners_in_mosaic` | Bốn góc của ảnh `i` trên ảnh ghép (trái-trên, phải-trên, phải-dưới, trái-dưới) |
| `pairs[k].overlap_polygon_in_mosaic` | Các đỉnh của vùng chung giữa hai ảnh liền nhau trên ảnh ghép |
| `pairs[k].overlap_area_px` | Diện tích vùng chung (pixel vuông) |
| `pairs[k].H_next_to_prev` | Ma trận RANSAC của cặp, đưa ảnh sau về ảnh trước |
| `pairs[k].success`, `ransac_inliers`, `reproj_rmse_px` | Cặp có đạt hay không, số điểm khớp đúng, sai số chiếu lại |

Ví dụ đọc lại bằng Python:

```python
import json
import numpy as np

data = json.load(open("results/vet_nut_1/transforms.json", encoding="utf-8"))
H1 = np.array(data["images"][0]["H_to_mosaic"])   # ma trận của ảnh 1
```

File CSV mở trực tiếp bằng Excel được. Khi một cặp ảnh chưa đạt, chương trình không tạo ảnh ghép nhưng vẫn lưu file CSV để bạn biết cặp nào cần xem lại. Ảnh ghép của lần chạy trước (nếu có) được gỡ khỏi thư mục kết quả để không bị nhầm với lần chạy này.

---

## Các tùy chọn

Phần lớn trường hợp bạn không cần dùng tới. Các tùy chọn được thêm vào sau lệnh chạy, ví dụ:

```
python stitching.py "D:\anh\vet_nut_1" -o results\lan_1 --debug
```

| Tùy chọn | Mặc định | Ý nghĩa |
|----------|----------|---------|
| `input_dir` | hỏi khi chạy | Thư mục chứa ảnh cần ghép (từ 2 ảnh trở lên) |
| `-o`, `--output-dir` | `results/<tên thư mục ảnh>` | Thư mục lưu kết quả |
| `--debug` | tắt | Lưu thêm ảnh điểm đặc trưng và điểm khớp vào `debug/` |
| `--no-clahe` | CLAHE bật | Tắt bước tăng tương phản CLAHE trước khi tìm điểm đặc trưng |
| `--nfeatures` | `15000` | Số điểm đặc trưng tối đa của mỗi ảnh. Giảm số này để chạy nhanh hơn |
| `--ratio` | `0.75` | Ngưỡng ratio test của Lowe. Tăng lên (ví dụ 0.8) thì giữ được nhiều điểm khớp hơn, nhưng dễ lẫn điểm khớp chưa đúng |
| `--ransac-thresh` | `3.0` | Sai số tối đa (pixel) để một điểm khớp được tính là đúng |
| `--min-inliers` | `20` | Số điểm khớp đúng tối thiểu để một cặp ảnh được tính là đạt |
| `--max-canvas` | `20000` | Cạnh dài tối đa (pixel) của ảnh ghép. Nên để từ 32000 trở xuống |
| `--force` | tắt | Vẫn ghép khi có cặp ảnh chưa đạt mức tối thiểu. Ảnh ghép có thể chưa đẹp |

Xem toàn bộ tùy chọn: `python stitching.py -h`

Mã trả về của chương trình: `0` khi ghép xong, `1` khi chưa ghép được (đường dẫn chưa đúng, ảnh không đọc được, cặp ảnh chưa đạt).

---

## Dùng trong code Python

```python
from pathlib import Path
from stitching import Config, stitch_folder, StitchError

cfg = Config(ratio=0.75, min_inliers=20)   # chỉ ghi tham số muốn đổi
try:
    result = stitch_folder(Path("data/vet_nut_1"), Path("results/vet_nut_1"), cfg, verbose=False)
except StitchError as e:
    print("Chưa ghép được:", e)
else:
    print(result.mosaic.shape)             # ảnh ghép (mảng numpy, màu BGR)
    for p in result.pairs:                 # kết quả từng cặp
        print(p.label, p.inliers, p.rmse, p.success)
```

---

## Cách chương trình làm việc

| Bước | Nội dung | Chi tiết |
|------|----------|----------|
| 1 | Tìm điểm đặc trưng | Chuyển ảnh sang xám, tăng tương phản bằng CLAHE (clip 3.0, lưới 16x16), rồi tìm điểm bằng SIFT (tối đa 15000 điểm, `contrastThreshold = 0.01`) |
| 2 | So khớp hai ảnh liền nhau | Brute-force L2, lấy 2 điểm gần nhất, lọc bằng ratio test của Lowe (0.75) |
| 3 | Tính ma trận H | RANSAC `findHomography` (từ ảnh sau sang ảnh trước), ngưỡng 3 pixel |
| 4 | Đánh giá từng cặp | Tỉ lệ điểm khớp đúng, sai số chiếu lại (chia 70/30 để kiểm tra), phần chung đo được. Cặp **đạt** khi có ma trận H và có từ 20 điểm khớp đúng |
| 5 | Ghép ảnh | Lấy ảnh ở giữa làm mốc (ảnh thứ `n // 2`), nhân các ma trận H về ảnh mốc, chiếu từng ảnh lên khung chung và làm mượt vùng giáp nhau |
| 6 | Lưu kết quả | Ảnh ghép, ảnh vẽ khung, `transforms.json`, hai file CSV, ảnh biểu đồ (và ảnh `debug/` nếu bật `--debug`) |

CLAHE chỉ dùng để tìm điểm đặc trưng, vì bề mặt bê tông ít tương phản. Ảnh ghép luôn được tạo từ ảnh gốc.

---

## Thử nhanh khi chưa có bộ ảnh

File `tao_anh_thu.py` tạo bộ ảnh thử từ **một ảnh rộng** hoặc **một video**.

1. Chạy `tao_anh_thu.py` (bấm ▶ Run trong VS Code, hoặc gõ `python tao_anh_thu.py`).
2. Dán đường dẫn của ảnh rộng hoặc video rồi nhấn Enter.
3. Các ảnh được lưu trong `data/<tên file>/` cạnh file code, và chương trình in ra đường dẫn thư mục đó.
4. Chạy `stitching.py` và dán đường dẫn vừa được in ra.

Hai cách tạo ảnh:

| Nguồn | Cách tạo | Ghi chú |
|-------|----------|---------|
| Ảnh rộng | Cắt thành `N` ảnh, hai ảnh liền nhau có phần chung theo ý bạn (mặc định 60%) | Phần chung đúng như đã chọn |
| Video | Lấy `N` khung hình cách đều nhau | Phần chung phụ thuộc tốc độ di chuyển của camera. Nên chọn video quay chậm và đều |

Tùy chọn (không bắt buộc): `-n` đổi số ảnh (mặc định 5), `--overlap` đổi phần chung của ảnh rộng (mặc định 0.6). Ví dụ:

```
python tao_anh_thu.py "D:\anh\tuong_rong.jpg" -n 4 --overlap 0.7
```

Ảnh cắt từ cùng một ảnh gốc khớp với nhau rất tốt (khoảng 99% điểm khớp đúng), nên đây là điều kiện thuận lợi hơn video quay cầm tay thực tế.

---

## Lưu ý

- **Sai số cộng dồn:** các ma trận H được nhân nối tiếp theo chuỗi ảnh, nên ảnh ghép dài có thể hơi cong hoặc nghiêng dần về hai đầu, nhất là khi quay cầm tay. Việc lấy ảnh giữa làm mốc giúp giảm bớt nhưng chưa loại hết.
- **Vật đứng yên trong khung hình** (ví dụ chân người quay) sẽ xuất hiện lặp lại trong ảnh ghép. Nên che hoặc cắt phần này trước khi ghép.
- **Độ sáng không đều** giữa các ảnh có thể để lại vệt ở vùng giáp nhau. Quanh ảnh ghép có thể có viền đen mỏng.
- **Phù hợp với bề mặt gần phẳng** như tường hoặc mặt bê tông, vì chương trình dùng một phép biến đổi phối cảnh (homography) cho mỗi cặp ảnh.
- **Thời gian và bộ nhớ:** mỗi cặp ảnh 4K mất vài giây. Ảnh ghép cỡ 12000 x 3000 pixel cần khoảng 1-2 GB RAM trong lúc xử lý. Nếu máy có ít RAM, hãy giảm `--nfeatures`.
- **Đơn vị đo:** số đo trên ảnh ghép đang tính bằng pixel. Muốn đổi sang mm, cần có thước hoặc vật mốc có kích thước đã biết trong ảnh.

---

## Khi chương trình báo vấn đề

| Thông báo hoặc hiện tượng | Cách xử lý |
|---------------------------|------------|
| `Cặp X-Y không đạt ngưỡng ... inlier nên không ghép` | Hai ảnh có ít phần chung hoặc ít chi tiết. Kiểm tra lại thứ tự tên file, và chụp hoặc quay với phần chung lớn hơn. Nếu ảnh vẫn ổn, có thể giảm `--min-inliers` hoặc tăng `--ratio` |
| `Ảnh ghép dự kiến ... vượt giới hạn` hoặc `Ma trận ... suy biến` | Một cặp ảnh cho ma trận H chưa đúng (thường do vân lặp lại). Xem `pairwise_metrics.csv` và ảnh trong `debug/` để tìm cặp đó |
| `Không đọc được ảnh` | File có đuôi ảnh nhưng không mở được. Hãy thay bằng file ảnh khác |
| `Cần ít nhất 2 ảnh` | Thư mục không có ảnh, đường dẫn chưa đúng, hoặc đuôi file không thuộc danh sách hỗ trợ |
| `module 'cv2' has no attribute 'SIFT_create'` | OpenCV là bản cũ. Chạy `pip install -U opencv-python` |
| Ảnh ghép sai thứ tự | Tên file chưa có số, hoặc số chưa theo thứ tự di chuyển. Đặt lại tên `1`, `2`, `3`, ... |
| Chữ tiếng Việt hiển thị chưa đúng trong terminal | Dùng Windows Terminal, hoặc đặt biến `PYTHONUTF8=1`. File kết quả không bị ảnh hưởng |

---

## Các file trong thư mục này

```
.
├── stitching.py             # code ghép ảnh (chạy trực tiếp hoặc dùng như thư viện)
├── tao_anh_thu.py           # tạo bộ ảnh thử từ một ảnh rộng hoặc một video
├── requirements.txt         # danh sách thư viện cần cài
├── HUONG_DAN_STITCHING.md   # file hướng dẫn này
└── README.md                # mô tả chung của A1 (do nhóm viết)
```

Thư mục `results/` và `data/` do chương trình tạo ra. Hai thư mục này không đưa lên GitHub.
