# UAV Crack Inspection

Repository của nhóm cho bốn mục tiêu trong Research Proposal.

| Mục tiêu | Phạm vi |
|---|---|
| [O1](objectives/o1_mapping/) | Tái tạo và đo ngoại tuyến. So sánh A: ghép màu → phân đoạn và B: phân đoạn từng ảnh → biến đổi và hợp nhất mask. |
| [O2](objectives/o2_reference/) | Đồ thị đường tâm, duy trì đúng nhánh qua các khung hình và tạo tham chiếu chuyển động. |
| [O3](objectives/o3_control/) | Điều khiển bám, giữ khoảng cách và giao tiếp với bộ điều khiển bay. |
| [O4](objectives/o4_integration/) | Đánh giá chuỗi ảnh UAV do O2–O3 thu nhận bằng quy trình đo O1. |
| [Shared](shared/) | Phân đoạn, skeleton và hiệu chuẩn dùng chung. |
| [Platform](platform/optical_flow_lidar/) | Code nền tảng và kiểm thử optical flow, LiDAR. |

## Đồng bộ bằng GitHub Desktop

1. Thành viên có quyền truy cập chọn **Clone repository** và mở repo `TTH203/UAV`.
2. Chuyển về `main`, chọn **Fetch origin** rồi **Pull origin** nếu có thay đổi. Tạo branch theo việc, ví dụ `o1/edt-width` hoặc `o1/eob-width`.
3. Commit, chọn **Publish branch** hoặc **Push origin**, rồi mở Pull Request vào `main`. Gắn Issue, ghi cấu hình, cách chạy thử và kết quả kiểm tra.
4. Người tích hợp chạy lại mẫu rồi merge. Cả nhóm quay về `main` và pull để đồng bộ.

Dataset, trọng số, video và log lớn lưu ở kho dữ liệu nhóm. Mỗi lần chạy ghi mã commit, cấu hình, phiên bản model, mã bộ dữ liệu và liên kết kết quả.

## Công việc đầu tiên ở O1

- Minh đưa code skeleton và EDT vào O1. Phong đưa EOB và phần xuất mask YOLO vào cùng thư mục để thử trên cùng dữ liệu.
- Thống nhất kích thước, hệ tọa độ mask, mã ảnh và mã mặt cắt, đơn vị px/mm và cách ghi vị trí không đo được.
- Cho A và B dùng chung phép căn chỉnh và code đo. Chạy đối chứng trên cùng chuỗi ảnh chồng lấp có tham chiếu.
