import os
os.environ["OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS"] = "0"
import time
import math
import numpy as np
import cv2
import serial

# serial connection to arduino
SERIAL_PORT = "COM3"
BAUD_RATE = 115200
ser = None
try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.01)
    time.sleep(2)
    ser_status = "ONLINE"
except Exception:
    ser_status = "SIM"

cam = cv2.VideoCapture(0)

# tracking memory
smooth_tx, smooth_ty = None, None
lost_count, max_lost = 0, 10
fps, prev_t = 0, time.time()
start_epoch = time.time()

# 4-way crisp 1px stroke outline
def osd_text(img, text, x, y, color=(255, 255, 255), scale=1.0):
    font = cv2.FONT_HERSHEY_PLAIN
    for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
        cv2.putText(img, text, (x + dx, y + dy), font, scale, (0, 0, 0), 1, cv2.LINE_4)
    cv2.putText(img, text, (x, y), font, scale, color, 1, cv2.LINE_4)

# helper: draw sharp bracket corners [ ]
def draw_bracket(img, x1, y1, x2, y2, color, length=12):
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

    cv2.line(img, (x1, y1), (x1 + length, y1), color, 1)
    cv2.line(img, (x1, y1), (x1, y1 + length), color, 1)
    cv2.line(img, (x2, y1), (x2 - length, y1), color, 1)
    cv2.line(img, (x2, y1), (x2, y1 + length), color, 1)
    cv2.line(img, (x1, y2), (x1 + length, y2), color, 1)
    cv2.line(img, (x1, y2), (x1, y2 - length), color, 1)
    cv2.line(img, (x2, y2), (x2 - length, y2), color, 1)
    cv2.line(img, (x2, y2), (x2 - length, y2), color, 1)

# hsv red color ranges
low_red1 = np.array([0, 120, 70])
high_red1 = np.array([10, 255, 255])
low_red2 = np.array([170, 120, 70])
high_red2 = np.array([180, 255, 255])

while True:
    ret, frame = cam.read()
    if not ret:
        break
    frame = cv2.flip(frame, 1)
    h, w, _ = frame.shape
    cx, cy = w // 2, h // 2

    # calculate real fps
    curr_t = time.time()
    fps = 0.9 * fps + 0.1 * (1.0 / (curr_t - prev_t + 1e-6))
    prev_t = curr_t

    # mission timer
    elapsed = int(curr_t - start_epoch)
    timer_str = f"{(elapsed%3600)//60:02d}:{elapsed%60:02d}"

    # red color masking
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask1 = cv2.inRange(hsv, low_red1, high_red1)
    mask2 = cv2.inRange(hsv, low_red2, high_red2)
    mask = mask1 + mask2
    mask = cv2.erode(mask, None, iterations=2)
    mask = cv2.dilate(mask, None, iterations=2)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    target_box = None
    target_area = 0

    if len(contours) > 0:
        c = max(contours, key=cv2.contourArea)
        target_area = int(cv2.contourArea(c))
        if target_area > 500:
            lost_count = 0
            x, y, bw, bh = cv2.boundingRect(c)
            target_box = (x, y, x + bw, y + bh)

            raw_tx = x + bw // 2
            raw_ty = y + bh // 2

            if smooth_tx is None:
                smooth_tx, smooth_ty = raw_tx, raw_ty
            else:
                smooth_tx = int(0.6 * smooth_tx + 0.4 * raw_tx)
                smooth_ty = int(0.6 * smooth_ty + 0.4 * raw_ty)
        else:
            lost_count += 1
            if lost_count > max_lost:
                smooth_tx, smooth_ty = None, None
    else:
        lost_count += 1
        if lost_count > max_lost:
            smooth_tx, smooth_ty = None, None

    dx, dy, fire = 0, 0, 0
    if smooth_tx is not None and smooth_ty is not None:
        dx = smooth_tx - cx
        dy = smooth_ty - cy
        if abs(dx) < 35 and abs(dy) < 35:
            fire = 1

    # send to arduino: <dx,dy,fire>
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

    # 1. Top bar: Mode, Timer, Call-sign
    osd_text(frame, "OPT-RED", 20, 28, W, scale=1.1)
    osd_text(frame, timer_str, cx - 18, 28, W, scale=1.1)
    osd_text(frame, "MERGEN", w - 75, 28, W, scale=1.1)

    # 2. Left column (Clean digital telemetry)
    osd_text(frame, f"FPS {fps:4.1f}", 20, 52, W, scale=1.0)
    osd_text(frame, f"CAM {w}x{h}", 20, 72, W, scale=1.0)
    osd_text(frame, f"DX  {dx:+4d}", 20, 96, (R if abs(dx) > 35 else G), scale=1.0)
    osd_text(frame, f"DY  {dy:+4d}", 20, 116, (R if abs(dy) > 35 else G), scale=1.0)
    osd_text(frame, f"AREA {target_area}px", 20, 136, W, scale=1.0)

    # 3. Right column
    osd_text(frame, f"LNK {ser_status}", w - 90, 52, ((0, 200, 255) if ser_status == "SIM" else G), scale=1.0)
    osd_text(frame, f"TRK {lost_count}/{max_lost}", w - 90, 72, W, scale=1.0)
    osd_text(frame, f"CMD <{dx},{dy},{fire}>", w - 135, 96, W, scale=0.9)
    osd_text(frame, f"LAZ {'FIRE' if fire else 'RDY'}", w - 90, 116, (R if fire else G), scale=1.0)

    # 4. Center Crosshair (Crisp, 1px)
    cv2.line(frame, (cx - 30, cy), (cx - 8, cy), (0, 0, 0), 3)
    cv2.line(frame, (cx - 30, cy), (cx - 8, cy), G, 1)
    cv2.line(frame, (cx + 8, cy), (cx + 30, cy), (0, 0, 0), 3)
    cv2.line(frame, (cx + 8, cy), (cx + 30, cy), G, 1)
    cv2.line(frame, (cx, cy - 30), (cx, cy - 8), (0, 0, 0), 3)
    cv2.line(frame, (cx, cy - 8), (cx, cy - 30), G, 1)
    cv2.line(frame, (cx, cy + 8), (cx, cy + 30), (0, 0, 0), 3)
    cv2.line(frame, (cx, cy + 8), (cx, cy + 30), G, 1)
    cv2.circle(frame, (cx, cy), 1, G, -1)

    # 5. Center brackets and Target tracking
    draw_bracket(frame, cx - 55, cy - 55, cx + 55, cy + 55, (160, 160, 160), length=10)

    if target_box is not None:
        tc = R if fire else G
        draw_bracket(frame, target_box[0], target_box[1], target_box[2], target_box[3], tc, length=8)
        cv2.line(frame, (cx, cy), (smooth_tx, smooth_ty), (0, 0, 0), 2)
        cv2.line(frame, (cx, cy), (smooth_tx, smooth_ty), tc, 1)

    # 6. Status Banner
    if fire:
        osd_text(frame, "L O C K E D", cx - 50, cy - 65, G, scale=1.2)
    elif smooth_tx is not None:
        osd_text(frame, "ACQUIRED", cx - 38, cy - 65, W, scale=1.0)

    # 7. Top-right Octagonal Radar (Crisp 1px with outline)
    rw, rx0, ry0 = 35, w - 50, 180
    pts = []
    for a in range(8):
        ang = a * (2 * math.pi / 8) + (math.pi / 8)
        pts.append([int(rx0 + rw * math.cos(ang)), int(ry0 + rw * math.sin(ang))])
    cv2.polylines(frame, [np.array(pts, dtype=np.int32)], True, (0, 0, 0), 3)
    cv2.polylines(frame, [np.array(pts, dtype=np.int32)], True, G, 1)
    cv2.circle(frame, (rx0, ry0), 1, W, -1)
    if smooth_tx is not None:
        pip_x = int(rx0 + max(-rw + 4, min(rw - 4, dx * rw / (w // 2))))
        pip_y = int(ry0 + max(-rw + 4, min(rw - 4, dy * rw / (h // 2))))
        cv2.circle(frame, (pip_x, pip_y), 3, (0, 0, 0), -1)
        cv2.circle(frame, (pip_x, pip_y), 2, (R if fire else G), -1)

    cv2.imshow("MERGEN OSD - RED OPTICAL TRACKER", frame)
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

if ser is not None and ser.is_open:
    ser.write(b"<0,0,0>\n")
    ser.close()
cam.release()
cv2.destroyAllWindows()
