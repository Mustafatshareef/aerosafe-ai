"""AeroSafe AI - perception node v3 (v2 + flight HUD from the supervisor)
= perception_node.py  +  AI landing-site search for emergency landing.

Landing-site idea (as in the proposal, after Nepal & Eslamiat 2022):
YOLO finds objects that make a spot unsafe (people, vehicles). The ground in
front of the drone is split into a grid; a cell is a candidate landing site
only if it is real ground within depth range AND at least LANDING_RADIUS
metres away from every detected object. The best cell is sent to the
supervisor as (forward, right) metres in the drone body frame.
"""
import socket, json, time, math
import numpy as np
import cv2
from ultralytics import YOLO
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
import yolo_depth as yd

try:
    from gz.msgs10.camera_info_pb2 import CameraInfo
except ImportError:
    CameraInfo = None

ADDR = ("127.0.0.1", 15000)
CAMINFO_TOPIC = "/world/default/model/x500_depth_0/link/camera_link/sensor/IMX214/camera_info"
HFOV_FALLBACK = 1.2          # rad, only if camera_info never arrives

# ---- landing-site search (forward camera looks at the ground ahead) ----
GRID_ROWS, GRID_COLS = 4, 9
GROUND_TOP = 0.55            # cells start at 55% of image height (just below the horizon)
SITE_MIN_D, SITE_MAX_D = 4.0, 15.0   # m, usable ground distance
MIN_VALID = 0.6              # fraction of valid depth pixels in a cell
LANDING_RADIUS = 3.0         # m, required clearance from every detected object
BOX_MARGIN = 0.3             # grow boxes by 30% for the pixel overlap test
CENTRAL_FOV = 0.6            # only land where the camera also sees around the site
                             # (|right| <= 60% of the half field of view)

cam = {"fx": None, "cx": None}


def on_caminfo(msg):
    try:
        k = list(msg.intrinsics.k)
        if len(k) >= 3 and k[0] > 0:
            cam["fx"], cam["cx"] = k[0], k[2]
    except Exception:
        pass


def intrinsics(w):
    if cam["fx"]:
        return cam["fx"], cam["cx"]
    fx = (w / 2.0) / math.tan(HFOV_FALLBACK / 2.0)
    return fx, w / 2.0


def to_body(u, z, fx, cx):
    """pixel column u at depth z -> (forward, right) metres in body frame"""
    return float(z), float((u - cx) / fx * z)


def overlaps(a, b):
    return not (a[2] <= b[0] or b[2] <= a[0] or a[3] <= b[1] or b[3] <= a[1])


FLAT_TOL = 0.12              # depth may differ from the flat-ground depth of its row by 12%
MIN_FLAT = 0.85              # fraction of a cell's pixels that must look like flat ground


def ground_profile(depth):
    """Median depth of each image row = depth of flat ground on that row
    (ground dominates every row below the horizon). Works for any camera pitch."""
    d = np.where(np.isfinite(depth) & (depth > 0.1), depth, np.nan)
    with np.errstate(all="ignore"):
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", category=RuntimeWarning)
            return np.nanmedian(d, axis=1)


def find_landing_site(rgb, depth, dets, fx, cx):
    """Returns (cells, best, obstacles).
    cell status: 'ok' | 'person' (near a YOLO detection) | 'object' (depth says not flat
    ground: bench, tree, ball... things YOLO does not know) | 'far' (no usable ground)."""
    h, w = rgb.shape[:2]
    dh, dw = depth.shape
    rowg = ground_profile(depth)
    obstacles = [to_body((d["box"][0] + d["box"][2]) / 2, d["dist"], fx, cx)
                 for d in dets if d["dist"] is not None]
    grown = []
    for d in dets:
        x1, y1, x2, y2 = d["box"]
        mx, my = (x2 - x1) * BOX_MARGIN, (y2 - y1) * BOX_MARGIN
        grown.append((x1 - mx, y1 - my, x2 + mx, y2 + my))

    ys = np.linspace(h * GROUND_TOP, h, GRID_ROWS + 1).astype(int)
    xs = np.linspace(0, w, GRID_COLS + 1).astype(int)
    cells = []
    # pass 1: classify every cell
    for r in range(GRID_ROWS):
        for c in range(GRID_COLS):
            x1, x2, y1, y2 = int(xs[c]), int(xs[c + 1]), int(ys[r]), int(ys[r + 1])
            cell = {"rect": (x1, y1, x2, y2), "ok": False, "status": "far"}
            cells.append(cell)
            u1 = int(x1 / w * dw); u2 = max(int(x2 / w * dw), u1 + 1)
            v1 = int(y1 / h * dh); v2 = max(int(y2 / h * dh), v1 + 1)
            roi = depth[v1:v2, u1:u2]
            g = rowg[v1:v2][:, None]
            valid = np.isfinite(roi) & (roi > 0.1) & np.isfinite(g)
            if roi.size == 0 or valid.sum() / roi.size < MIN_VALID:
                continue
            z = float(np.median(roi[valid]))
            if not (SITE_MIN_D <= z <= SITE_MAX_D):
                continue
            fwd, right = to_body((x1 + x2) / 2, z, fx, cx)
            cell.update(fwd=fwd, right=right)
            if any(overlaps((x1, y1, x2, y2), gb) for gb in grown):
                cell["status"] = "person"
                continue
            flat = (np.abs(roi - g) <= FLAT_TOL * g) & valid
            if flat.sum() / valid.sum() < MIN_FLAT:
                cell["status"] = "object"      # something sticks out of the ground
                zo = float(np.min(roi[valid]))
                obstacles.append(to_body((x1 + x2) / 2, zo, fx, cx))
                continue
            cell["status"] = "ground"
    # pass 2: clearance from every person AND every depth obstacle
    best = None
    for cell in cells:
        if cell["status"] != "ground":
            continue
        fwd, right = cell["fwd"], cell["right"]
        if abs(right) > CENTRAL_FOV * fwd * (w / 2.0) / fx:
            continue     # too close to the edge of view: people just outside it are unseen
        clear = min([math.hypot(fwd - of, right - orr) for of, orr in obstacles], default=99.0)
        cell["clear"] = clear
        if clear < LANDING_RADIUS:
            continue
        score = min(clear, 10.0) - 0.2 * math.hypot(fwd, right)
        cell.update(ok=True, score=score, status="ok")
        if best is None or score > best["score"]:
            best = cell
    return cells, best, obstacles


def main():
    model = YOLO("yolo11n.pt")
    node = Node()
    node.subscribe(Image, yd.RGB_TOPIC, yd.on_rgb)
    node.subscribe(Image, yd.DEPTH_TOPIC, yd.on_depth)
    if CameraInfo is not None:
        node.subscribe(CameraInfo, CAMINFO_TOPIC, on_caminfo)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    hud = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)      # status from the supervisor
    hud.bind(("127.0.0.1", 15002))
    hud.setblocking(False)
    status = {}
    print("Perception node v3 running ->", ADDR)

    seq, t_prev, fps, printed_fx = 0, time.time(), 0.0, False

    while True:
        with yd.lock:
            rgb, depth = yd.data["rgb"], yd.data["depth"]
            yd.data["rgb"] = None
        if rgb is None or depth is None:
            cv2.waitKey(5)
            continue

        img_h, img_w = rgb.shape[:2]
        fx, cx = intrinsics(img_w)
        if not printed_fx:
            src = "camera_info" if cam["fx"] else f"fallback HFOV {HFOV_FALLBACK} rad"
            print(f"Camera fx={fx:.1f}, cx={cx:.1f} ({src})")
            printed_fx = True

        r = model(rgb, verbose=False, device=0, conf=0.5, classes=yd.CLASSES)[0]
        out = rgb.copy()

        nearest, nearest_conf = None, 0.0
        n_unknown, unknown_max_h = 0, 0.0
        dets = []
        for b in r.boxes:
            box = b.xyxy[0].tolist()
            dist, dconf = yd.box_distance(box, rgb.shape, depth)
            ok = dist is not None and dconf >= yd.MIN_DEPTH_CONF
            dets.append({"box": box, "dist": dist if ok else None})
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

        # ---- AI landing-site search ----
        cells, best, obstacles = find_landing_site(rgb, depth, dets, fx, cx)
        colors = {"ok": (0, 190, 0), "ground": (0, 120, 0), "person": (0, 0, 220),
                  "object": (0, 140, 255), "far": (120, 120, 120)}
        for c in cells:
            x1, y1, x2, y2 = c["rect"]
            cv2.rectangle(out, (x1 + 3, y1 + 3), (x2 - 3, y2 - 3), colors[c["status"]],
                          2 if c["status"] in ("person", "object") else 1)
        if best:
            x1, y1, x2, y2 = best["rect"]
            cv2.rectangle(out, (x1 + 3, y1 + 3), (x2 - 3, y2 - 3), (255, 80, 0), 4)
            cv2.putText(out, "LAND", (x1 + 10, y1 + 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 80, 0), 3)
            site_txt = (f"landing site: {best['fwd']:.1f} m fwd, {best['right']:+.1f} m right, "
                        f"clearance {min(best['clear'], 99):.1f} m")
        else:
            site_txt = "landing site: none safe in view"

        seq += 1
        msg = {
            "t": time.time(), "seq": seq,
            "nearest": nearest, "conf": nearest_conf,
            "n_dets": len(dets), "n_unknown": n_unknown, "unknown_max_h": unknown_max_h,
            "obstacles": [[round(f, 2), round(rr, 2)] for f, rr in obstacles],
            "landing": ({"ok": True, "fwd": round(best["fwd"], 2), "right": round(best["right"], 2),
                         "clear": round(min(best["clear"], 99.0), 2)} if best else {"ok": False}),
        }
        sock.sendto(json.dumps(msg).encode(), ADDR)

        now = time.time()
        fps = 0.9 * fps + 0.1 * (1.0 / max(now - t_prev, 1e-6))
        t_prev = now
        txt = f"nearest: {nearest:.1f} m (conf {nearest_conf:.2f})" if nearest else "nearest: -"
        cv2.putText(out, txt, (80, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 0), 2)
        cv2.putText(out, f"FPS {fps:.1f} | dets {len(dets)} | unknown {n_unknown} | msg #{seq}",
                    (80, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
        cv2.putText(out, site_txt, (80, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 80, 0), 2)
        cv2.putText(out, "grid: red=near person  orange=object (depth)  green=safe ground  blue=LAND",
                    (80, 155), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (60, 60, 60), 2)

        while True:
            try:
                pkt, _ = hud.recvfrom(1024)
                status = json.loads(pkt)
            except BlockingIOError:
                break
            except ValueError:
                pass
        if status and time.time() - status.get("t", 0) < 1.0:
            mode = status.get("mode", "?")
            red = mode in ("FORCED", "EMERGENCY_SELECT", "EMERGENCY_GOTO", "DESCENT", "ABORT")
            col = (0, 0, 255) if red else (0, 140, 0)
            line = f"ALT {status.get('alt', 0):.1f} m   |   MODE: {mode}"
            if "target_dist" in status:
                line += f"   |   to landing site: {status['target_dist']:.1f} m"
            (tw, th), _ = cv2.getTextSize(line, cv2.FONT_HERSHEY_SIMPLEX, 1.1, 3)
            cv2.rectangle(out, (70, 175), (100 + tw, 225), (255, 255, 255), -1)
            cv2.putText(out, line, (85, 213), cv2.FONT_HERSHEY_SIMPLEX, 1.1, col, 3)

        cv2.imshow("AeroSafe - Perception v3", out)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
