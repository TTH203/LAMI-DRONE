# Quy trình B — Phân đoạn từng ảnh rồi hợp nhất mask

Chạy YOLO trên từng ảnh gốc → biến đổi mask về hệ tọa độ chung → hợp nhất mask tại vùng chồng lấp → đo chiều dài và chiều rộng.

Dùng chung phép căn chỉnh của [A1](../pipeline_a/stitching/) và code đo [skeleton, EDT, EOB](../pipeline_a/measurement/). So sánh A và B trên cùng chuỗi ảnh, cùng tham chiếu và cùng vị trí đo.
