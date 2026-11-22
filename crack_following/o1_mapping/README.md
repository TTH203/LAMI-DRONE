# O1 – Tái tạo và đo hình học ngoại tuyến

- [Quy trình A](pipeline_a/): ghép ảnh màu → phân đoạn ảnh ghép bằng YOLO → skeleton, EDT và EOB.
- [Quy trình B](pipeline_b/): phân đoạn từng ảnh bằng YOLO → căn chỉnh và hợp nhất mask → skeleton, EDT và EOB.

Hai quy trình dùng chung phép căn chỉnh SIFT + RANSAC, hệ tọa độ đầu ra, code đo và tham chiếu độc lập. Báo cáo sai số căn chỉnh, chiều dài, chiều rộng và khả năng kết nối ở vùng chồng lấp.
