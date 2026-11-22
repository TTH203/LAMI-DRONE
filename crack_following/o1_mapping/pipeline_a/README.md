# Quy trình A — Ghép ảnh trước, phân đoạn sau

1. [Ghép ảnh](stitching/): căn chỉnh chuỗi ảnh chồng lấp và ghép thành một ảnh màu.
2. [Phân đoạn bằng YOLO](yolo_segmentation/): chạy YOLO trên ảnh ghép và xuất mask theo hệ tọa độ của ảnh ghép.
3. [Đo hình học](measurement/): dùng skeleton để đo chiều dài, EDT và EOB để đo chiều rộng tại các mặt cắt đã chốt.
