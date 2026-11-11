import os
os.environ["OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS"] = "0"
import time
import math
import numpy as np
import cv2
import serial
from ultralytics import YOLO

# serial connection
SERIAL_PORT = "COM3"
BAUD_RATE = 115200
ser = None
try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.01)
    time.sleep(2)
    ser_status = "ONLINE"
except Exception:
    ser_status = "SIM"

model = YOLO("balloon.pt")
cam = cv2.VideoCapture(0)

# reduce exposure to prevent motion blur
cam.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
cam.set(cv2.CAP_PROP_EXPOSURE, -6)

# tracking memory and velocity
smooth_tx, smooth_ty = None, None
vx, vy = 0, 0
lost_count, max_lost = 0, 10
fps, prev_t = 0, time.time()
start_epoch = time.time()

# multi-target cycling
target_idx = 0
DEADZONE = 35

# osd text with stroke
def osd_text(img, text, x, y, color=(255, 255, 255), scale=1.0):
    font = cv2.FONT_HERSHEY_PLAIN
    for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
        cv2.putText(img, text, (x + dx, y + dy), font, scale, (0, 0, 0), 1, cv2.LINE_4)
    cv2.putText(img, text, (x, y), font, scale, color, 1, cv2.LINE_4)

# target bracket corners [ ] (crisp L-brackets)
def draw_bracket(img, x1, y1, x2, y2, color, length=12):
    # black outline
    for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
        c = (0, 0, 0)
        cv2.line(img, (x1+dx, y1+dy), (x1 + length+dx, y1+dy), c, 1)
        cv2.line(img, (x1+dx, y1+dy), (x1+dx, y1 + length+dy), c, 1)
        cv2.line(img, (x2+dx, y1+dy), (x2 - length+dx, y1+dy), c, 1)
        cv2.line(img, (x2+dx, y1+dy), (x2+dx, y1 + length+dy), c, 1)
        cv2.line(img, (x1+dx, y2+dy), (x1 + length+dx, y2+dy), c, 1)
        cv2.line(img, (x1+dx, y2+dy), (x1+dx, y2 - length+dy), c, 1)
        cv2.line(img, (x2+dx, y2+dy), (x2 - length+dx, y2+dy), c, 1)
        cv2.line(img, (x2+dx, y2+dy), (x2+dx, y2 - length+dy), c, 1)

    # colored brackets
    cv2.line(img, (x1, y1), (x1 + length, y1), color, 1)
    cv2.line(img, (x1, y1), (x1, y1 + length), color, 1)
    cv2.line(img, (x2, y1), (x2 - length, y1), color, 1)
    cv2.line(img, (x2, y1), (x2, y1 + length), color, 1)
    cv2.line(img, (x1, y2), (x1 + length, y2), color, 1)
    cv2.line(img, (x1, y2), (x1, y2 - length), color, 1)
    cv2.line(img, (x2, y2), (x2 - length, y2), color, 1)
    cv2.line(img, (x2, y2), (x2, y2 - length), color, 1)

while True:
    ret, frame = cam.read()
    if not ret:
        break
    frame = cv2.flip(frame, 1)
    h, w, _ = frame.shape
    cx, cy = w // 2, h // 2

    # fps calculation
    curr_t = time.time()
    fps = 0.9 * fps + 0.1 * (1.0 / (curr_t - prev_t + 1e-6))
    prev_t = curr_t

    # timer like 00:03
    elapsed = int(curr_t - start_epoch)
    timer_str = f"{(elapsed%3600)//60:02d}:{elapsed%60:02d}"

    # detection on gpu
    results = model.track(frame, persist=True, conf=0.25, iou=0.5, device=0, verbose=False)
    boxes = results[0].boxes

    # extract all detected targets
    detected_targets = []
    if len(boxes) > 0:
        for b in boxes:
            bx1, by1, bx2, by2 = map(int, b.xyxy[0])
            bconf = float(b.conf[0])
            bcx, bcy = (bx1 + bx2) // 2, (by1 + by2) // 2
            dist = math.hypot(bcx - cx, bcy - cy)
            detected_targets.append((bx1, by1, bx2, by2, bconf, dist, bcx, bcy))

    # sort targets by distance to center
    detected_targets.sort(key=lambda t: t[5])

    active_target = None
    target_count = len(detected_targets)

    if target_count > 0:
        lost_count = 0
        target_idx = target_idx % target_count
        active_target = detected_targets[target_idx]

        raw_tx, raw_ty = active_target[6], active_target[7]

        # calculate velocity and smooth position
        if smooth_tx is not None:
            vx = raw_tx - smooth_tx
            vy = raw_ty - smooth_ty
            smooth_tx = int(0.6 * smooth_tx + 0.4 * raw_tx)
            smooth_ty = int(0.6 * smooth_ty + 0.4 * raw_ty)
        else:
            smooth_tx, smooth_ty = raw_tx, raw_ty
            vx, vy = 0, 0
    else:
        target_idx = 0
        lost_count += 1
        # predict next position using velocity during motion blur
        if lost_count <= max_lost and smooth_tx is not None:
            smooth_tx = int(smooth_tx + 0.8 * vx)
            smooth_ty = int(smooth_ty + 0.8 * vy)
            vx = int(vx * 0.7)
            vy = int(vy * 0.7)
        else:
            smooth_tx, smooth_ty = None, None
            vx, vy = 0, 0

    dx, dy, fire = 0, 0, 0
    if smooth_tx is not None and smooth_ty is not None:
        dx = smooth_tx - cx
        dy = smooth_ty - cy
        if abs(dx) < DEADZONE and abs(dy) < DEADZONE:
            fire = 1

    # send packet to arduino
    packet = f"<{dx},{dy},{fire}>\n"
    if ser is not None and ser.is_open:
        try:
            ser.write(packet.encode("ascii"))
        except Exception:
            pass

    # ================= CRISP RETRO DIGITAL OSD =================
    W = (240, 240, 240)
    G = (80, 255, 80)
    R = (40, 40, 255)
    DIM = (140, 140, 140)

    # 1. Top bar
    osd_text(frame, "IR  8452", 20, 28, W, scale=1.1)
    osd_text(frame, timer_str, cx - 18, 28, W, scale=1.1)
    osd_text(frame, "MERGEN", w - 75, 28, W, scale=1.1)

    # 2. Left column
    osd_text(frame, f"FPS {fps:4.1f}", 20, 52, W, scale=1.0)
    osd_text(frame, f"CAM {w}x{h}", 20, 72, W, scale=1.0)
    osd_text(frame, f"DX  {dx:+4d}", 20, 96, (R if abs(dx) > DEADZONE else G), scale=1.0)
    osd_text(frame, f"DY  {dy:+4d}", 20, 116, (R if abs(dy) > DEADZONE else G), scale=1.0)
    osd_text(frame, f"TRK {lost_count}/{max_lost}", 20, 136, W, scale=1.0)

    # 3. Right column
    osd_text(frame, f"LNK {ser_status}", w - 90, 52, ((0, 200, 255) if ser_status == "SIM" else G), scale=1.0)
    osd_text(frame, f"CNF {active_target[4]:.2f}" if active_target else "CNF 0.00", w - 90, 72, W, scale=1.0)
    osd_text(frame, f"CMD <{dx},{dy},{fire}>", w - 135, 96, W, scale=0.9)
    osd_text(frame, f"LAZ {'FIRE' if fire else 'RDY'}", w - 90, 116, (R if fire else G), scale=1.0)

    # 4. Center Crosshair (Original sharp style)
    cv2.line(frame, (cx - 30, cy), (cx - 8, cy), (0, 0, 0), 3)
    cv2.line(frame, (cx - 30, cy), (cx - 8, cy), G, 1)
    cv2.line(frame, (cx + 8, cy), (cx + 30, cy), (0, 0, 0), 3)
    cv2.line(frame, (cx + 8, cy), (cx + 30, cy), G, 1)
    cv2.line(frame, (cx, cy - 30), (cx, cy - 8), (0, 0, 0), 3)
    cv2.line(frame, (cx, cy - 8), (cx, cy - 30), G, 1)
    cv2.line(frame, (cx, cy + 8), (cx, cy + 30), (0, 0, 0), 3)
    cv2.line(frame, (cx, cy + 8), (cx, cy + 30), G, 1)
    cv2.circle(frame, (cx, cy), 1, G, -1)

    # 5. Center brackets (Original 45x45 box)
    draw_bracket(frame, cx - 45, cy - 45, cx + 45, cy + 45, (160, 160, 160), length=10)

    # 6. Render All Targets in Field of View
    for i, t in enumerate(detected_targets):
        tx1, ty1, tx2, ty2, tconf, _, _, _ = t
        is_active = (i == target_idx)
        color = (R if fire else G) if is_active else DIM

        # bracket corners
        draw_bracket(frame, tx1, ty1, tx2, ty2, color, length=10)

        # small confidence and id tag: e.g. T1 c=0.92
        tag = f"T{i+1} c={tconf:.2f}"
        osd_text(frame, tag, tx1, ty1 - 6, color, scale=0.9)

    # lead line to active target
    if smooth_tx is not None and smooth_ty is not None:
        tc = R if fire else G
        cv2.line(frame, (cx, cy), (smooth_tx, smooth_ty), (0, 0, 0), 2)
        cv2.line(frame, (cx, cy), (smooth_tx, smooth_ty), tc, 1)

    # 7. Status Banner
    if fire:
        osd_text(frame, "L O C K E D", cx - 50, cy - 55, G, scale=1.2)
    elif smooth_tx is not None:
        osd_text(frame, "ACQUIRED" if active_target else "PREDICTING", cx - 38, cy - 55, W, scale=1.0)

    # 8. Top-right Mini Radar
    rw, rx0, ry0 = 35, w - 50, 180
    pts = []
    for a in range(8):
        ang = a * (2 * math.pi / 8) + (math.pi / 8)
        pts.append([int(rx0 + rw * math.cos(ang)), int(ry0 + rw * math.sin(ang))])
    cv2.polylines(frame, [np.array(pts, dtype=np.int32)], True, (0, 0, 0), 3)
    cv2.polylines(frame, [np.array(pts, dtype=np.int32)], True, G, 1)
    cv2.circle(frame, (rx0, ry0), 1, W, -1)

    for i, t in enumerate(detected_targets):
        tdx = t[6] - cx
        tdy = t[7] - cy
        pip_x = int(rx0 + max(-rw + 4, min(rw - 4, tdx * rw / (w // 2))))
        pip_y = int(ry0 + max(-rw + 4, min(rw - 4, tdy * rw / (h // 2))))
        pip_col = (R if fire else G) if (i == target_idx) else DIM
        cv2.circle(frame, (pip_x, pip_y), 2, pip_col, -1)

    # WINDOW TITLE: MERGEN INTERFACE
    cv2.imshow("MERGEN INTERFACE", frame)

    key = cv2.waitKey(1) & 0xFF
    if key == ord('q'):
        break
    elif key == ord('t') or key == ord(' '):
        if target_count > 1:
            target_idx = (target_idx + 1) % target_count
            smooth_tx, smooth_ty = None, None

if ser is not None and ser.is_open:
    ser.write(b"<0,0,0>\n")
    ser.close()
cam.release()
cv2.destroyAllWindows()
