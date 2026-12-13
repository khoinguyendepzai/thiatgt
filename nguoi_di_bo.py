import cv2
import os
from datetime import datetime

# ================= CẤU HÌNH =================
CLASS_NAME = "cac_vat_the"               # Tên đối tượng cần chụp (sau đổi thành "nguoi_di_bo", "o_to"...)
SAVE_DIR = os.path.join("dataset_yolo2", CLASS_NAME) # Thư mục lưu: dataset_yolo/xe_may
CAMERA_ID = 0                       # 0 là webcam laptop/mặc định, đổi thành 1 hoặc 2 nếu dùng cam ngoài
FRAME_WIDTH = 640                   # Khớp với ROAD_FRAME_SIZE (640x360) hoặc 1280x720 tùy độ phân giải cam
FRAME_HEIGHT = 360
# ============================================

def main():
    # Tự động tạo thư mục lưu ảnh nếu chưa tồn tại
    os.makedirs(SAVE_DIR, exist_ok=True)

    # Mở camera (dùng CAP_DSHOW trên Windows để mở cam nhanh hơn)
    cap = cv2.VideoCapture(CAMERA_ID, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_HEIGHT)

    if not cap.isOpened():
        print(f"[LOI] Khong the mo camera ID = {CAMERA_ID}. Hay thu doi CAMERA_ID thanh 1 hoac 2.")
        return

    # Đếm số ảnh hiện có trong thư mục để nối tiếp số thứ tự
    existing_files = [f for f in os.listdir(SAVE_DIR) if f.endswith(('.jpg', '.png'))]
    count = len(existing_files)

    print("==========================================")
    print(f" BAT DAU THU THAP DU LIEU: {CLASS_NAME.upper()}")
    print(f" Thu muc luu: {os.path.abspath(SAVE_DIR)}")
    print(" - Nhan phim 's' de CHUP & LUU ANH")
    print(" - Nhan phim 'q' hoac 'ESC' de THOAT")
    print("==========================================")

    flash_frames = 0  # Tạo hiệu ứng nháy màn hình khi chụp thành công

    while True:
        ret, frame = cap.read()
        if not ret:
            print("[LOI] Mat tin hieu tu camera!")
            break

        # Tạo bản sao để vẽ chữ hướng dẫn lên màn hình xem trước (không làm dính chữ vào ảnh gốc đem train)
        display_frame = frame.copy()

        # Hiệu ứng nháy trắng nhẹ 2 frame để biết đã bấm chụp ăn
        if flash_frames > 0:
            cv2.rectangle(display_frame, (0, 0), (display_frame.shape[1], display_frame.shape[0]), (255, 255, 255), 15)
            flash_frames -= 1

        # Hiển thị thông tin trạng thái trên cửa sổ xem trước
        cv2.putText(display_frame, f"Class: {CLASS_NAME} | Da chup: {count} anh", (15, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.putText(display_frame, "Nhan 'S' de chup | 'Q' de thoat", (15, 60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

        cv2.imshow("Thu thap du lieu YOLO", display_frame)

        key = cv2.waitKey(1) & 0xFF

        # Nhấn 's' hoặc 'S' để lưu ảnh
        if key in (ord('s'), ord('S')):
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
            filename = f"{CLASS_NAME}_{count + 1:04d}_{timestamp}.jpg"
            filepath = os.path.join(SAVE_DIR, filename)

            # Lưu biến `frame` gốc (ảnh sạch, không có chữ)
            cv2.imwrite(filepath, frame)
            count += 1
            flash_frames = 2
            print(f"[{count}] Da luu: {filepath}")

        # Nhấn 'q', 'Q' hoặc ESC (mã 27) để thoát
        elif key in (ord('q'), ord('Q'), 27):
            break

    cap.release()
    cv2.destroyAllWindows()
    print(f"\n[HOAN TAT] Tong cong da co {count} anh trong thu muc '{SAVE_DIR}'.")

if __name__ == "__main__":
    main()