"""Laptop HSV tuner. Press S to export color_settings.json; Q to quit."""
import json
from pathlib import Path
import cv2
import numpy as np

DRAW_COLORS = {
    "RED": (0, 0, 255), "BLUE": (255, 0, 0),
    "PINK": (203, 192, 255), "GREEN": (0, 255, 0),
}
MIN_CONTOUR_AREA = 500
KERNEL_SIZE = 3
SETTINGS_FILE = Path(__file__).resolve().parent / "color_settings.json"
kernel = np.ones((KERNEL_SIZE, KERNEL_SIZE), np.uint8)

cv2.namedWindow("HSV Settings", cv2.WINDOW_NORMAL)

def create_hsv_trackbars(name, h_min, h_max, s_min, v_min):
    cv2.createTrackbar(name + " H min", "HSV Settings", h_min, 179, lambda x: None)
    cv2.createTrackbar(name + " H max", "HSV Settings", h_max, 179, lambda x: None)
    cv2.createTrackbar(name + " S min", "HSV Settings", s_min, 255, lambda x: None)
    cv2.createTrackbar(name + " V min", "HSV Settings", v_min, 255, lambda x: None)

create_hsv_trackbars("BLUE", 100, 129, 80, 100)
create_hsv_trackbars("PINK", 145, 174, 50, 120)
create_hsv_trackbars("GREEN", 35, 85, 50, 50)
cv2.createTrackbar("RED H low max", "HSV Settings", 5, 20, lambda x: None)
cv2.createTrackbar("RED H high min", "HSV Settings", 175, 179, lambda x: None)
cv2.createTrackbar("RED S min", "HSV Settings", 120, 255, lambda x: None)
cv2.createTrackbar("RED V min", "HSV Settings", 70, 255, lambda x: None)

def get_hsv_ranges():
    ranges = {}
    for name in ("BLUE", "PINK", "GREEN"):
        h_min = cv2.getTrackbarPos(name + " H min", "HSV Settings")
        h_max = cv2.getTrackbarPos(name + " H max", "HSV Settings")
        s_min = cv2.getTrackbarPos(name + " S min", "HSV Settings")
        v_min = cv2.getTrackbarPos(name + " V min", "HSV Settings")
        ranges[name] = [([h_min, s_min, v_min], [max(h_min, h_max), 255, 255])]
    low_max = cv2.getTrackbarPos("RED H low max", "HSV Settings")
    high_min = cv2.getTrackbarPos("RED H high min", "HSV Settings")
    red_s = cv2.getTrackbarPos("RED S min", "HSV Settings")
    red_v = cv2.getTrackbarPos("RED V min", "HSV Settings")
    ranges["RED"] = [
        ([0, red_s, red_v], [low_max, 255, 255]),
        ([high_min, red_s, red_v], [179, 255, 255]),
    ]
    return ranges

def save_settings():
    settings = {
        "version": 1,
        "color_ranges": get_hsv_ranges(),
        "min_contour_area": MIN_CONTOUR_AREA,
        "kernel_size": KERNEL_SIZE,
        "open_iterations": 1,
        "close_iterations": 1,
        "mirror": True,
        "width": 640,
        "height": 480,
    }
    temp = SETTINGS_FILE.with_suffix(".json.tmp")
    with temp.open("w", encoding="utf-8") as f:
        json.dump(settings, f, ensure_ascii=False, indent=2)
    temp.replace(SETTINGS_FILE)
    print(f"Настройки сохранены: {SETTINGS_FILE.resolve()}")
    print("Перенесите color_settings.json на Raspberry Pi.")

def build_mask(hsv, ranges):
    mask = None
    for lower, upper in ranges:
        current = cv2.inRange(hsv, np.asarray(lower, np.uint8), np.asarray(upper, np.uint8))
        mask = current if mask is None else cv2.bitwise_or(mask, current)
    return mask

def main():
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        raise RuntimeError("Не удалось открыть камеру ноутбука")
    print("Настройте HSV-ползунки. S — сохранить настройки; Q — выйти.")
    try:
        while True:
            ret, frame = cap.read()
            if not ret or frame is None:
                print("Ошибка получения изображения")
                break
            frame = cv2.flip(frame, 1)
            hsv_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            total_mask = np.zeros(frame.shape[:2], dtype=np.uint8)
            for name, ranges in get_hsv_ranges().items():
                mask = build_mask(hsv_frame, ranges)
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=1)
                total_mask = cv2.bitwise_or(total_mask, mask)
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                for contour in contours:
                    if cv2.contourArea(contour) < MIN_CONTOUR_AREA:
                        continue
                    rect = cv2.minAreaRect(contour)
                    (cx, cy), (w, h), angle = rect
                    if w <= 0 or h <= 0:
                        continue
                    if w < h:
                        angle += 90
                    angle %= 180
                    width_px, height_px = max(w, h), min(w, h)
                    cx, cy = int(cx), int(cy)
                    box = cv2.boxPoints(rect).astype(np.int32)
                    color = DRAW_COLORS[name]
                    cv2.drawContours(frame, [box], 0, color, 2)
                    x, y = int(box[:, 0].min()), int(box[:, 1].min())
                    cv2.putText(frame, name, (max(0, x), max(20, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
                    cv2.circle(frame, (cx, cy), 4, color, -1)
                    cv2.putText(frame, f"X:{cx} Y:{cy} Angle:{angle:.1f}", (cx + 10, cy + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1)
            cv2.imshow("Object Detection", frame)
            cv2.imshow("Color Mask", total_mask)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("s"), ord("S")):
                save_settings()
            elif key in (ord("q"), ord("Q")):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
