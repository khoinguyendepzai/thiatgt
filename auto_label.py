import os
import shutil
import cv2
import numpy as np
from ultralytics import YOLO

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
RAW_DIR = os.path.join(BASE_DIR, "dataset_raw")
OUT_DIR = os.path.join(BASE_DIR, "dataset_auto_labeled")
IMG_OUT = os.path.join(OUT_DIR, "images")
LBL_OUT = os.path.join(OUT_DIR, "labels")

if os.path.exists(OUT_DIR):
    shutil.rmtree(OUT_DIR)
os.makedirs(IMG_OUT, exist_ok=True)
os.makedirs(LBL_OUT, exist_ok=True)

# Map cả COCO bicycle (1) và motorcycle (3) thành xe_may (1)
COCO_TO_CUSTOM = {
    0: 0,  # person -> nguoi_di_bo
    1: 1,  # bicycle -> xe_may (bắt đúng chiếc xe vàng của bạn)
    3: 1,  # motorcycle -> xe_may
    2: 2,  # car -> o_to
}
CLASS_NAMES = ["nguoi_di_bo", "xe_may", "o_to"]

with open(os.path.join(OUT_DIR, "classes.txt"), "w", encoding="utf-8") as f:
    f.write("\n".join(CLASS_NAMES) + "\n")

def is_duplicate(img1, img2, diff_threshold=4.5) -> bool:
    if img1 is None or img1.shape != img2.shape:
        return False
    g1 = cv2.resize(cv2.cvtColor(img1, cv2.COLOR_BGR2GRAY), (160, 90))
    g2 = cv2.resize(cv2.cvtColor(img2, cv2.COLOR_BGR2GRAY), (160, 90))
    return np.mean(cv2.absdiff(g1, g2)) < diff_threshold

model_coco = YOLO("yolov8x.pt")
# Nạp thêm 2 model cũ của bạn để hỗ trợ bắt vật thể đặc thù trên sa hình
model_bike = YOLO(os.path.join(BASE_DIR, "xe_may.pt")) if os.path.exists(os.path.join(BASE_DIR, "xe_may.pt")) else None
model_ped = YOLO(os.path.join(BASE_DIR, "nguoi_di_bo.pt")) if os.path.exists(os.path.join(BASE_DIR, "nguoi_di_bo.pt")) else None

total_kept = 0
for case_folder in sorted(os.listdir(RAW_DIR)):
    case_path = os.path.join(RAW_DIR, case_folder)
    if not os.path.isdir(case_path):
        continue
    prev_img = None
    for fname in sorted(os.listdir(case_path)):
        if not fname.lower().endswith((".jpg", ".png")):
            continue
        img = cv2.imread(os.path.join(case_path, fname))
        if img is None or is_duplicate(prev_img, img):
            continue
        prev_img = img

        total_kept += 1
        out_name = f"{case_folder}_{total_kept:04d}"
        cv2.imwrite(os.path.join(IMG_OUT, out_name + ".jpg"), img)

        yolo_lines = []
        # 1. Dùng YOLOv8x bắt người (0), xe đạp/xe máy (1, 3), ô tô (2)
        res = model_coco.predict(img, conf=0.15, iou=0.5, verbose=False)[0]
        has_ped, has_bike = False, False
        if res.boxes is not None:
            for box, cls_id in zip(res.boxes.xywhn.cpu().numpy(), res.boxes.cls.cpu().numpy().astype(int)):
                if cls_id in COCO_TO_CUSTOM and box[2] * box[3] <= 0.85:
                    cid = COCO_TO_CUSTOM[cls_id]
                    yolo_lines.append(f"{cid} {box[0]:.6f} {box[1]:.6f} {box[2]:.6f} {box[3]:.6f}")
                    if cid == 0: has_ped = True
                    if cid == 1: has_bike = True

        # 2. Nếu YOLOv8x sót người hoặc xe máy, dùng chính model cũ của bạn bù vào
        if not has_ped and model_ped:
            r_p = model_ped.predict(img, conf=0.35, verbose=False)[0]
            if r_p.boxes is not None:
                for box in r_p.boxes.xywhn.cpu().numpy():
                    yolo_lines.append(f"0 {box[0]:.6f} {box[1]:.6f} {box[2]:.6f} {box[3]:.6f}")

        if not has_bike and model_bike:
            r_b = model_bike.predict(img, conf=0.35, verbose=False)[0]
            if r_b.boxes is not None:
                for box in r_b.boxes.xywhn.cpu().numpy():
                    yolo_lines.append(f"1 {box[0]:.6f} {box[1]:.6f} {box[2]:.6f} {box[3]:.6f}")

        with open(os.path.join(LBL_OUT, out_name + ".txt"), "w", encoding="utf-8") as f:
            if yolo_lines:
                f.write("\n".join(yolo_lines) + "\n")

print(f"Xong! Đã xuất {total_kept} ảnh kèm nhãn vào {OUT_DIR}")