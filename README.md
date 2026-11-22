# UAV Crack Inspection

Repository của nhóm cho hai nhánh công việc.

| Nhánh công việc | Phạm vi |
|---|---|
| [Optical Flow](optical_flow/) | Optical flow, LiDAR, giao tiếp Pi–Pixhawk và kiểm thử cảm biến. |
| [UAV bám vết nứt](crack_following/) | O1 đo ngoại tuyến, O2 tạo tham chiếu, O3 điều khiển và O4 kiểm chứng tích hợp. |

Trong [O1](crack_following/o1_mapping/), [quy trình A](crack_following/o1_mapping/pipeline_a/) ghép ảnh màu trước khi phân đoạn và [quy trình B](crack_following/o1_mapping/pipeline_b/) phân đoạn từng ảnh trước khi hợp nhất mask. Thư mục [shared](shared/) dành cho các mô-đun dùng chung.

## Đồng bộ bằng GitHub Desktop

1. Thành viên có quyền truy cập chọn **Clone repository** cho `TTH203/UAV`.
2. Chuyển về `main`, chọn **Fetch origin** rồi **Pull origin** nếu có thay đổi. Tạo branch theo việc, ví dụ `optical-flow/sensor-test`, `o1/edt-width` hoặc `o1/eob-width`.
3. Commit, chọn **Publish branch** hoặc **Push origin**, rồi mở Pull Request vào `main`. Ghi cấu hình, cách chạy thử và kết quả kiểm tra.
4. Người tích hợp chạy lại mẫu rồi merge. Cả nhóm quay về `main` và pull để đồng bộ.

Dataset, trọng số, video và log lớn lưu ở kho dữ liệu nhóm. Mỗi lần chạy ghi mã commit, cấu hình, phiên bản model, mã bộ dữ liệu và liên kết kết quả.

## Công việc đầu tiên ở O1

Minh đưa skeleton và EDT vào thư mục đo hình học của A. Phong đưa EOB vào cùng thư mục và thêm code xuất mask ở bước YOLO. Thống nhất kích thước, hệ tọa độ mask, mã ảnh và mặt cắt, đơn vị px/mm và cách ghi vị trí không đo được. A và B dùng chung phép căn chỉnh và code đo để so sánh trên cùng chuỗi ảnh chồng lấp có tham chiếu.
