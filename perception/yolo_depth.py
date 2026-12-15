import threading
import numpy as np
import cv2
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from ultralytics import YOLO

RGB_TOPIC = "/world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/image"
DEPTH_TOPIC = "/depth_camera"
CLASSES = [0, 1, 2, 3, 5, 7]   # person, bicycle, car, motorcycle, bus, truck
D_AVOID = 10.0                 # m  -> AVOID
D_CRIT = 5.0                   # m  -> HOVER
MIN_DEPTH_CONF = 0.4           # below this, distance is not trusted

lock = threading.Lock()
data = {"rgb": None, "depth": None}

def on_rgb(msg):
    img = np.frombuffer(msg.data, dtype=np.uint8)
    ch = img.size // (msg.width * msg.height)
    img = img.reshape(msg.height, msg.width, ch)
    if ch == 3:
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    with lock:
        data["rgb"] = img.copy()

def on_depth(msg):
    d = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
    with lock:
        data["depth"] = d.copy()

def box_distance(box, rgb_shape, depth):
    """Median depth inside the central part of the box.
    Returns (distance_m, confidence 0..1)."""
    h, w = rgb_shape[:2]
    dh, dw = depth.shape
    x1, y1, x2, y2 = box
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    hw, hh = (x2 - x1) * 0.25, (y2 - y1) * 0.25   # central 50% only
    u1 = max(0, int((cx - hw) / w * dw)); u2 = min(dw, int((cx + hw) / w * dw) + 1)
    v1 = max(0, int((cy - hh) / h * dh)); v2 = min(dh, int((cy + hh) / h * dh) + 1)
    roi = depth[v1:v2, u1:u2]
    if roi.size == 0:
        return None, 0.0
    valid = roi[np.isfinite(roi) & (roi > 0.1)]
    conf = valid.size / roi.size
    if valid.size < 5:
        return None, conf
    return float(np.median(valid)), conf

def main():
    model = YOLO("yolo11n.pt")
    node = Node()
    ok1 = node.subscribe(Image, RGB_TOPIC, on_rgb)
    ok2 = node.subscribe(Image, DEPTH_TOPIC, on_depth)
    print(f"RGB subscribed: {ok1} | Depth subscribed: {ok2}")
    printed = False

    while True:
        with lock:
            rgb, depth = data["rgb"], data["depth"]
            data["rgb"] = None
        if rgb is None or depth is None:
            cv2.waitKey(5)
            continue
        if not printed:
            print(f"RGB shape: {rgb.shape} | Depth shape: {depth.shape}")
            printed = True

        r = model(rgb, verbose=False, device=0, conf=0.5, classes=CLASSES)[0]
        out = rgb.copy()
        nearest = None

        for b in r.boxes:
            box = b.xyxy[0].tolist()
            name = model.names[int(b.cls)]
            dist, dconf = box_distance(box, rgb.shape, depth)

            if dist is None or dconf < MIN_DEPTH_CONF:
                color, label = (200, 200, 200), f"{name} | dist ?"
            else:
                nearest = dist if nearest is None else min(nearest, dist)
                if dist < D_CRIT:
                    color = (0, 0, 255)      # red
                elif dist < D_AVOID:
                    color = (0, 165, 255)    # orange
                else:
                    color = (0, 200, 0)      # green
                label = f"{name} {float(b.conf):.2f} | {dist:.1f} m"

            x1, y1, x2, y2 = map(int, box)
            cv2.rectangle(out, (x1, y1), (x2, y2), color, 3)
            cv2.putText(out, label, (x1, max(30, y1 - 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, color, 2)

        if nearest is None:
            state = "CRUISE"
        elif nearest < D_CRIT:
            state = "HOVER"
        elif nearest < D_AVOID:
            state = "AVOID"
        else:
            state = "CRUISE"
        info = f"nearest: {nearest:.1f} m" if nearest else "nearest: -"
        cv2.putText(out, f"{info} | suggested state: {state}", (10, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 0), 2)

        cv2.imshow("AeroSafe - YOLO + Depth", out)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
