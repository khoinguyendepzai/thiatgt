import os
import time
import cv2
from frame_transport import FrameReceiver

# Cấu hình cổng UDP (7001 = cam nhìn đường YOLO)
PORT = 7001
AUTO_INTERVAL_S = 0.25      # Chụp tự động mỗi 0.25s (4 ảnh/giây) khi bật Auto
BLUR_THRESHOLD = 45.0       # Ngưỡng nét tối thiểu (dưới mức này là ảnh bị rung nhòe)
ROI_TOP_RATIO = 0.20        # Hiển thị vạch cắt bỏ 30% phần trên (trần nhà/bầu trời)

# Danh sách 5 Case cho bài toán xe đi thẳng
CASES = {
    "1": "case1_khoang_cach",
    "2": "case2_lac_ngang_lan",
    "3": "case3_che_khuat_doc",
    "4": "case4_ngoai_lan_via_he",
    "5": "case5_anh_sang_va_nen_trong",
}

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
DATASET_ROOT = os.path.join(BASE_DIR, "dataset_raw")
for folder in CASES.values():
    os.makedirs(os.path.join(DATASET_ROOT, folder), exist_ok=True)

def count_images(case_key: str) -> int:
    folder = os.path.join(DATASET_ROOT, CASES[case_key])
    return len([f for f in os.listdir(folder) if f.endswith(".jpg")])

def is_sharp(frame, threshold: float) -> tuple[bool, float]:
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    score = cv2.Laplacian(gray, cv2.CV_64F).var()
    return score >= threshold, score

current_case = "1"
auto_mode = False
last_auto_time = 0.0
last_frame = None
flash_frames = 0

rx = FrameReceiver(port=PORT, frame_size=None)
print(f"Đang chờ camera trên cổng UDP {PORT}...")
print(f"Thư mục lưu dataset: {DATASET_ROOT}")
print("Điều khiển: [1-5] Đổi Case | [s] Chụp 1 tấm | [Space] Bật/tắt chụp tự động | [q] Thoát")

try:
    while True:
        frame, _ = rx.latest(timeout=0.05)
        if frame is not None:
            last_frame = frame

        if last_frame is not None:
            h, w = last_frame.shape[:2]
            roi_y = int(h * ROI_TOP_RATIO)
            sharp, blur_score = is_sharp(last_frame, BLUR_THRESHOLD)
            cnt = count_images(current_case)

            # Chế độ chụp tự động khi đẩy xe
            now = time.perf_counter()
            if auto_mode and sharp and (now - last_auto_time >= AUTO_INTERVAL_S):
                cnt += 1
                filename = os.path.join(DATASET_ROOT, CASES[current_case], f"{CASES[current_case]}_{cnt:03d}.jpg")
                cv2.imwrite(filename, last_frame)  # Lưu ảnh gốc sạch (chưa vẽ chữ/vạch)
                last_auto_time = now
                flash_frames = 3
                print(f"[AUTO][{CASES[current_case]}] {cnt}/60 ảnh (nét: {blur_score:.0f})")

            # Vẽ giao diện hỗ trợ lên bản sao hiển thị
            display = last_frame.copy()
            # Vẽ đường vạch đứt ngang báo vùng ROI (phần trên vạch này sẽ cắt bỏ khi train)
            cv2.line(display, (0, roi_y), (w, roi_y), (255, 200, 0), 1, cv2.LINE_AA)
            cv2.putText(display, "Vung cat bo (ROI 30%)", (w - 195, max(18, roi_y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 200, 0), 1, cv2.LINE_AA)

            # Trạng thái Case & Số lượng ảnh
            mode_txt = "AUTO: BAT (Space tat)" if auto_mode else "THU CONG ('s' chup | Space auto)"
            header = f"[{current_case}] {CASES[current_case]}: {cnt}/60 | {mode_txt}"
            color = (0, 255, 0) if flash_frames > 0 else ((0, 165, 255) if auto_mode else (0, 255, 255))
            cv2.putText(display, header, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(display, header, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.58, color, 2, cv2.LINE_AA)

            # Cảnh báo độ nét
            sharp_txt = f"Do net: {blur_score:.0f} ({'OK' if sharp else 'MO - BO QUA'})"
            sharp_col = (0, 255, 0) if sharp else (0, 0, 255)
            cv2.putText(display, sharp_txt, (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(display, sharp_txt, (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.52, sharp_col, 2, cv2.LINE_AA)

            if flash_frames > 0:
                flash_frames -= 1

            cv2.imshow(f"Data Collector - Port {PORT}", display)

        key = cv2.waitKey(1) & 0xFF
        if chr(key) in CASES:
            current_case = chr(key)
            auto_mode = False
            print(f"--> Đã chuyển sang: {CASES[current_case]} (hiện có {count_images(current_case)} ảnh)")
        elif key == ord(" "):
            auto_mode = not auto_mode
            print(f"--> Chế độ chụp tự động: {'BẬT' if auto_mode else 'TẮT'}")
        elif key == ord("s") and last_frame is not None:
            cnt = count_images(current_case) + 1
            filename = os.path.join(DATASET_ROOT, CASES[current_case], f"{CASES[current_case]}_{cnt:03d}.jpg")
            cv2.imwrite(filename, last_frame)
            flash_frames = 5
            print(f"[MANUAL][{CASES[current_case]}] {cnt}/60 ảnh")
        elif key in (ord("q"), 27):
            break
except KeyboardInterrupt:
    pass
finally:
    rx.close()
    cv2.destroyAllWindows()
    print("\n=== TỔNG KẾT DATASET ===")
    for k, folder in CASES.items():
        print(f"  Case {k} ({folder}): {count_images(k)} ảnh")