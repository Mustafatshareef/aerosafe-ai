import socket, json, time
import cv2
from ultralytics import YOLO
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
import yolo_depth as yd

ADDR = ("127.0.0.1", 15000)


def main():
    model = YOLO("yolo11n.pt")
    node = Node()
    node.subscribe(Image, yd.RGB_TOPIC, yd.on_rgb)
    node.subscribe(Image, yd.DEPTH_TOPIC, yd.on_depth)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    print("Perception node running ->", ADDR)

    seq = 0
    t_prev = time.time()
    fps = 0.0

    while True:
        with yd.lock:
            rgb, depth = yd.data["rgb"], yd.data["depth"]
            yd.data["rgb"] = None
        if rgb is None or depth is None:
            cv2.waitKey(5)
            continue

        r = model(rgb, verbose=False, device=0, conf=0.5, classes=yd.CLASSES)[0]
        out = rgb.copy()
        img_h = rgb.shape[0]

        nearest, nearest_conf = None, 0.0
        n_dets = len(r.boxes)
        n_unknown = 0            # objects seen by YOLO but with no trusted distance
        unknown_max_h = 0.0      # biggest such box, as a fraction of image height

        for b in r.boxes:
            box = b.xyxy[0].tolist()
            dist, dconf = yd.box_distance(box, rgb.shape, depth)
            ok = dist is not None and dconf >= yd.MIN_DEPTH_CONF
            x1, y1, x2, y2 = map(int, box)

            if ok:
                if nearest is None or dist < nearest:
                    nearest, nearest_conf = dist, dconf
            else:
                n_unknown += 1
                unknown_max_h = max(unknown_max_h, (y2 - y1) / img_h)

            if not ok:
                color = (200, 200, 200)
            elif dist < yd.D_CRIT:
                color = (0, 0, 255)
            elif dist < yd.D_AVOID:
                color = (0, 165, 255)
            else:
                color = (0, 200, 0)
            label = f"{model.names[int(b.cls)]} | " + (f"{dist:.1f} m" if ok else "dist ?")
            cv2.rectangle(out, (x1, y1), (x2, y2), color, 3)
            cv2.putText(out, label, (x1, max(30, y1 - 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, color, 2)

        seq += 1
        msg = {
            "t": time.time(),
            "seq": seq,
            "nearest": nearest,
            "conf": nearest_conf,
            "n_dets": n_dets,
            "n_unknown": n_unknown,
            "unknown_max_h": unknown_max_h,
        }
        sock.sendto(json.dumps(msg).encode(), ADDR)

        # heartbeat / status overlay
        now = time.time()
        fps = 0.9 * fps + 0.1 * (1.0 / max(now - t_prev, 1e-6))
        t_prev = now
        txt = f"nearest: {nearest:.1f} m (conf {nearest_conf:.2f})" if nearest else "nearest: -"
        cv2.putText(out, txt, (80, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 0), 2)
        cv2.putText(out, f"FPS {fps:.1f} | dets {n_dets} | unknown {n_unknown} | msg #{seq}",
                    (80, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)

        cv2.imshow("AeroSafe - Perception", out)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
