import time
import threading
import numpy as np
import cv2
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from ultralytics import YOLO

TOPIC = "/world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/image"

latest = {"frame": None}
lock = threading.Lock()

def on_image(msg: Image):
    # Gazebo callback: convert raw bytes to an OpenCV image
    img = np.frombuffer(msg.data, dtype=np.uint8)
    ch = img.size // (msg.width * msg.height)
    img = img.reshape(msg.height, msg.width, ch)
    if ch == 3:
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    with lock:
        latest["frame"] = img.copy()

def main():
    model = YOLO("yolo11n.pt")
    node = Node()
    if not node.subscribe(Image, TOPIC, on_image):
        print("Subscribe FAILED - is PX4/Gazebo running?")
        return
    print("Subscribed. Press q in the window to quit.")

    t_prev = time.time()
    while True:
        with lock:
            frame = latest["frame"]
            latest["frame"] = None
        if frame is None:
            time.sleep(0.005)
            continue

        r = model(frame, verbose=False, device=0, conf=0.5, classes=[0, 1, 2, 3, 5, 7])[0]
        out = r.plot()

        now = time.time()
        fps = 1.0 / max(now - t_prev, 1e-6)
        t_prev = now
        cv2.putText(out, f"FPS {fps:.1f} | detections {len(r.boxes)}",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

        cv2.imshow("AeroSafe - YOLO on Gazebo camera", out)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
