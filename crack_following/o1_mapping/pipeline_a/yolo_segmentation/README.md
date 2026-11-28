# A2 — Phân đoạn ảnh ghép bằng YOLO

Nhận ảnh màu từ bước ghép. Xuất mask cùng kích thước và hệ tọa độ với ảnh ghép. Ghi checkpoint, kích thước đầu vào và ngưỡng tạo mask để chạy lại.

---

## 1. Cấu hình chạy hiện tại (`YOLO.py`)

| Tham số | Giá trị trong `YOLO.py` | Ghi chú |
| :--- | :--- | :--- |
| **Checkpoint** | `Model/crack_dataset_50next/best.pt` | Sửa biến `MODEL_PATH` để đổi sang checkpoint khác |
| **Đầu vào (`input_path`)** | 1 file ảnh hoặc 1 thư mục ảnh | Hỗ trợ `.jpg`, `.jpeg`, `.png`, `.bmp`, `.webp` (mặc định trỏ tới `Pic_test/real_data_1`) |
| **Kích thước đầu vào (`imgsz`)** | `1280` (chế độ xem trực tiếp) / `1920` (chế độ lưu file) | Ảnh kết quả được trả về đúng kích thước ảnh gốc |
| **Ngưỡng tin cậy (`conf`)** | `0.25` | Lọc các vùng dự đoán có độ tự tin $\ge 0.25$ |
| **Đầu ra (`Test_Result/`)** | `Test_Result/<tên_folder>/predicted_<tên_ảnh>` | Nếu để trống tên folder sẽ tự đặt `Prediction_YYYYMMDD_HHMMSS` |

---

## 2. Yêu cầu môi trường

```bash
pip install ultralytics opencv-python
```

---

## 3. Hướng dẫn chạy lại

1. Kiểm tra lại đường dẫn `MODEL_PATH` (file `.pt`) và `input_path` (ảnh hoặc thư mục ảnh đầu vào) trong file `YOLO.py`.
2. Chạy script:
   ```bash
   python YOLO.py
   ```
3. Chọn chế độ trên terminal:
   - Nhấn **`1`**: Xem trực tiếp kết quả từng ảnh trong cửa sổ hiển thị (`960x640`, bấm phím bất kỳ để qua ảnh tiếp theo, bấm `q` để thoát).
   - Nhấn **`2`**: Nhập tên thư mục muốn lưu (hoặc Enter để tự đặt theo ngày giờ) để xuất toàn bộ ảnh kết quả vào `Test_Result/`.


