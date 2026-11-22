# O1 – Tái tạo và đo hình học ngoại tuyến

A: chuỗi ảnh → căn chỉnh và ghép màu → phân đoạn ảnh ghép → đo.
B: chuỗi ảnh → phân đoạn từng ảnh → biến đổi và hợp nhất mask → đo.

Dùng chung phép căn chỉnh SIFT + RANSAC, hệ tọa độ đầu ra, code skeleton/EDT/EOB và tham chiếu độc lập. Báo cáo sai số căn chỉnh, chiều dài, chiều rộng và tính liên thông. Minh phụ trách skeleton/EDT. Phong phụ trách EOB và đưa mask YOLO vào phép thử chung.
