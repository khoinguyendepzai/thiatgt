"""FILE CẤU HÌNH (Đã tối ưu cho Main Master)"""
from __future__ import annotations
from dataclasses import dataclass

@dataclass(frozen=True)
class ClassCfg:
    key: str
    model: str
    names: tuple[str, ...] = ()
    real_height_m: float | None = None
    real_width_m: float | None = None
    conf: float = 0.65
    color: tuple[int, int, int] = (0, 255, 0)

# ================= CÁC VẬT THỂ =================
# ============ CÁC VẬT THỂ ============
CLASSES = (
    ClassCfg(key="xe_may", model="best_openvino_model", names=("xe_may",), real_height_m=0.115, real_width_m=0.18, conf=0.5, color=(255, 128, 0)),
    ClassCfg(key="nguoi_di_bo", model="best_openvino_model", names=("nguoi_di_bo",), real_height_m=0.13, real_width_m=None, conf=0.5, color=(0, 200, 255)),
    ClassCfg(key="o_to", model="best_openvino_model", names=("o_to",), real_height_m=0.17, real_width_m=None, conf=0.5, color=(0, 255, 0)),
)

# ================= KHOẢNG CÁCH =================
FRAME_W, FRAME_H = 1280, 720
FOCAL_LENGTH = 1700
ROAD_FX_PX = FOCAL_LENGTH

# ================= CHỐNG NHẬN NHẦM =================
IMGSZ = 416
NMS_IOU = 0.5
DEVICE = ""
CROSS_CLASS_IOU = 0.7
RIDER_OVERLAP = 0.5
MIN_BOX_HEIGHT_PX = 12
DISTANCE_RANGE_M = (0.05, 30.0)

# ================= THEO DÕI TỪNG VẬT THỂ =================
MATCH_IOU = 0.3
CONFIRM_FRAMES = 2
MAX_MISSED_S = 0.3
SMOOTH_FRAMES = 5