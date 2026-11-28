import os
import glob
import cv2
from datetime import datetime
from ultralytics import YOLO

# Xác định thư mục gốc của Model YOLO dựa trên vị trí của file test.py
# (test.py nằm ở: Model YOLO/Code Python/test.py -> BASE_DIR là: Model YOLO)
BASE_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))

# Đường dẫn model và thư mục kết quả tự động gắn theo BASE_DIR
MODEL_PATH = os.path.join(BASE_DIR, 'Model', 'crack_dataset_50next', 'best.pt')
TEST_RESULT_DIR = os.path.join(BASE_DIR, 'Test_Result')

# Đường dẫn ảnh/folder cần test (nằm trong Pic_test)
# Ví dụ: os.path.join(BASE_DIR, 'Pic_test', '3 mask') hoặc os.path.join(BASE_DIR, 'Pic_test', 'test4.jpg')
input_path = os.path.join(BASE_DIR, 'Pic_test','real_data_1')

print(f"Loading model từ: {MODEL_PATH}")
if not os.path.exists(MODEL_PATH):
    print(f"Lỗi: Không tìm thấy file weights tại {MODEL_PATH}")
    exit()

model = YOLO(MODEL_PATH)

# 1. Thu thập danh sách ảnh hợp lệ
valid_extensions = ('.jpg', '.jpeg', '.png', '.bmp', '.webp')
if os.path.isfile(input_path):
    image_paths = [input_path]
elif os.path.isdir(input_path):
    image_paths = [
        f for f in glob.glob(os.path.join(input_path, '*'))
        if f.lower().endswith(valid_extensions)
    ]
else:
    image_paths = []

if not image_paths:
    print(f"Không tìm thấy ảnh hợp lệ tại: {input_path}")
else:
    print("=" * 45)
    print(f"Tìm thấy {len(image_paths)} ảnh cần xử lý.")
    print("CHỌN CHỨC NĂNG:")
    print("1: Xem ảnh dự đoán trực tiếp (bấm phím bất kỳ chuyển ảnh, 'q' để thoát)")
    print("2: Lưu toàn bộ kết quả vào 1 folder trong Test_Result")
    print("=" * 45)
    choice = input("Nhập lựa chọn (1 hoặc 2): ").strip()

    if choice == '1':
        win_name = 'nhan dien vet nut'
        cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win_name, 960, 640)

        for idx, img_path in enumerate(image_paths, 1):
            img = cv2.imread(img_path)
            if img is None:
                continue

            result = model.predict(source=img, imgsz=1280, conf=0.25)
            annotated = result[0].plot()

            print(f"[{idx}/{len(image_paths)}] Đang xem: {os.path.basename(img_path)} (Bấm phím bất kỳ để tiếp, 'q' để thoát)")
            cv2.imshow(win_name, annotated)
            key = cv2.waitKey(0) & 0xFF
            if key == ord('q'):
                break

        cv2.destroyAllWindows()

    elif choice == '2':
        # Nhập tên folder muốn lưu
        custom_name = input("Nhập tên folder muốn lưu (để trống sẽ tự đặt theo ngày giờ): ").strip()
        if custom_name:
            folder_name = custom_name
        else:
            folder_name = f"Prediction_{datetime.now().strftime('%Y%m%d_%H%M%S')}"

        output_dir = os.path.join(TEST_RESULT_DIR, folder_name)
        os.makedirs(output_dir, exist_ok=True)

        for idx, img_path in enumerate(image_paths, 1):
            img = cv2.imread(img_path)
            if img is None:
                continue

            result = model.predict(source=img, imgsz=1920, conf=0.25)
            annotated = result[0].plot()

            filename = os.path.basename(img_path)
            save_path = os.path.join(output_dir, f'predicted_{filename}')
            cv2.imwrite(save_path, annotated)
            print(f"[{idx}/{len(image_paths)}] Đã lưu: {save_path}")

        print(f"\n[OK] Toàn bộ kết quả đã lưu vào folder: {output_dir}")

    else:
        print("\nLựa chọn không hợp lệ! Vui lòng chỉ nhập 1 hoặc 2.")
