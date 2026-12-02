"""
================================================================================
DIEU KHIEN CANH TAY ROBOT 5-DOF BANG CU CHI BAN TAY (AI MEDIAPIPE - OFFLINE)
Do an Co cau chap hanh - UET (Dai hoc Cong nghe - DHQGHN)
--------------------------------------------------------------------------------
Tinh nang chinh:
1. Nhan dien 21 diem khop ban tay thoi gian thuc bang MediaPipe HandLandmarker
   (100% Offline voi model hand_landmarker.task cuc bo - khong can Internet).
2. Che do 1 (Mac dinh - THEO TAY 3D / FREE TRACKING):
   - Di chuyen ban tay Trai/Phai  -> Xoay de J1 (20..160 do)
   - Dua ban tay Len/Xuong        -> Nang/Ha khop vai J2 (55..138 do)
   - Dua ban tay Gan/Xa camera    -> Vuon/Thu khuyu tay J3 + Can bang co tay J4
   - Nghieng ban tay Trai/Phai    -> Xoay co tay J5 (co the Bat/Tat bang phim [r])
   - Chum ngon Cai + Tro (hoac Nam tay) -> DONG KEP FinRay | Xoe ra -> MO KEP
3. Che do 2 (Phim [m] - CU CHI NGON TAY / STEP MODE):
   - 1 ngon tro: Nhich de J1 & Vai J2 theo huong chi ngon tay
   - 2 ngon: Vuon/Thu khuyu J3 theo chieu len/xuong
   - Nam tay (0 ngon): Dong kep | Xoe 5 ngon: Mo kep
   - 3 ngon (giu 1.2s): Tu dong ve Home an toan
4. An toan tuyet doi cho MG996R:
   - Bo loc muot EMA chong rung + Deadband 2 do + Gioi han toc do gui 18 Hz.
   - Mac dinh khoi dong o che do PAUSE (mo phong), bam [SPACE] de BAT LIVE.
   - Tu dong ket noi lai ESP32 ngam qua Wi-Fi 'RobotArm' (ws://192.168.4.1:81/).
================================================================================
"""

import os
import sys
import json
import math
import time
import socket
import threading

import cv2
import numpy as np
import websocket
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
CONFIG_FILE = os.path.join(SCRIPT_DIR, "calibration.json")
MODEL_FILE = os.path.join(SCRIPT_DIR, "hand_landmarker.task")
WS_URL = "ws://192.168.4.1:81/"

# ==========================================
# CAU HINH MAC DINH & DONG BO calibration.json
# ==========================================
config_data = {
    "j1_invert": True,
    "gripper_open": 35,
    "gripper_close": 110,
}

def load_config():
    if os.path.exists(CONFIG_FILE):
        try:
            with open(CONFIG_FILE, "r", encoding="utf-8") as f:
                loaded = json.load(f)
                for k in ("j1_invert", "gripper_open", "gripper_close"):
                    if k in loaded:
                        config_data[k] = loaded[k]
        except Exception as e:
            print(f"[!] Khong doc duoc calibration.json: {e}")

# ==========================================
# KET NOI WEBSOCKET ESP32 (AUTO-RECONNECT + TELEMETRY)
# ==========================================
ws_send_lock = threading.Lock()
ws = None
ws_connected = False
ws_on_robot_wifi = False
servo_enabled = False
esp_v2_smooth = False
esp_speed = 1.0
esp_acc = 0.8
esp_voltage = 0.0
esp_current = 0.0
esp_overcurrent = False
last_ws_err = "Dang khoi tao ket noi..."
reconnect_event = threading.Event()
stop_threads = False

def check_robot_wifi():
    """Kiem tra xem laptop da nhan IP 192.168.4.x tu Wi-Fi RobotArm chua."""
    try:
        ips = socket.gethostbyname_ex(socket.gethostname())[2]
        return any(ip.startswith("192.168.4.") for ip in ips)
    except Exception:
        return False

def close_ws_quiet():
    global ws, ws_connected
    with ws_send_lock:
        old = ws
        ws = None
        ws_connected = False
    if old is not None:
        try:
            old.close()
        except Exception:
            pass

def send_robot_cmd(cmd):
    global ws, ws_connected, last_ws_err
    if not ws_connected:
        return False
    with ws_send_lock:
        if ws is None:
            ws_connected = False
            return False
        try:
            ws.send(cmd)
            return True
        except Exception as e:
            last_ws_err = f"Loi gui lenh: {e}"
            print(f"[!] {last_ws_err}")
            try:
                ws.close()
            except Exception:
                pass
            ws = None
            ws_connected = False
            return False

def ws_worker_loop():
    """Luong nen: tu ket noi ESP32 (timeout 3.5s) + doc xa telemetry chong tre/nghen."""
    global ws, ws_connected, ws_on_robot_wifi, last_ws_err
    global servo_enabled, esp_v2_smooth, esp_voltage, esp_current, esp_overcurrent
    prev_err = None

    while not stop_threads:
        ws_on_robot_wifi = check_robot_wifi()

        if not ws_connected:
            try:
                sock = websocket.create_connection(
                    WS_URL,
                    timeout=3.5,
                    enable_multithread=True,
                )
                sock.settimeout(0.4)
                with ws_send_lock:
                    ws = sock
                    ws_connected = True
                esp_v2_smooth = False
                last_ws_err = ""
                prev_err = None
                print("[OK] Da ket noi WebSocket thanh cong toi ESP32 (192.168.4.1:81)!")
                send_robot_cmd(f"spd {esp_speed:.1f}")
                send_robot_cmd(f"acc {esp_acc:.1f}")
            except Exception as e:
                err_txt = str(e)
                last_ws_err = err_txt
                if err_txt != prev_err:
                    wifi_hint = "DA BAT WiFi RobotArm nhung cong 81 khong phan hoi (dong tab 192.168.4.1 / bam nut EN tren ESP32)" if ws_on_robot_wifi else "Chua bat WiFi RobotArm (chua co IP 192.168.4.x)"
                    print(f"[!] Chua ket noi duoc ESP32: {err_txt} | {wifi_hint}")
                    prev_err = err_txt
                close_ws_quiet()
                reconnect_event.wait(2.0)
                reconnect_event.clear()
                continue

        # Khi da ket noi: lien tuc doc xa goi JSON telemetry cua ESP32 de tranh day buffer
        cur_sock = ws
        if cur_sock is None:
            ws_connected = False
            continue
        try:
            msg = cur_sock.recv()
            if msg:
                try:
                    data = json.loads(msg)
                    if data.get("tel"):
                        if data.get("has"):
                            esp_voltage = float(data.get("v", 0.0))
                            esp_current = float(data.get("i", 0.0))
                        esp_overcurrent = bool(data.get("oc", False))
                    elif "on" in data:
                        servo_enabled = bool(data.get("on", False))
                        if "acc" in data:
                            esp_v2_smooth = True
                except Exception:
                    pass
        except websocket.WebSocketTimeoutException:
            continue
        except Exception as e:
            last_ws_err = f"Mat ket noi ESP32: {e}"
            print(f"[!] {last_ws_err}")
            close_ws_quiet()
            reconnect_event.wait(1.5)
            reconnect_event.clear()

# ==========================================
# KHOI TAO MEDIAPIPE HAND LANDMARKER (OFFLINE)
# ==========================================
def create_hand_detector():
    if not os.path.exists(MODEL_FILE):
        print(f"[LOI] Khong tim thay file model: {MODEL_FILE}")
        print("-> Vui long kiem tra lai file hand_landmarker.task trong thu muc du an!")
        return None

    # Doc bytes truc tiep de tranh loi duong dan tieng Viet (Unicode) tren Windows
    with open(MODEL_FILE, "rb") as f:
        model_bytes = f.read()

    options = vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_buffer=model_bytes),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=1,
        min_hand_detection_confidence=0.60,
        min_hand_presence_confidence=0.55,
        min_tracking_confidence=0.50,
    )
    return vision.HandLandmarker.create_from_options(options)

# ==========================================
# HO TRO CAMERA (MO NHANH, CHONG TREO WINDOWS)
# ==========================================
def open_camera(index):
    """Mo camera an toan tren Windows: thu DSHOW truoc, loi thi tu chuyen sang MSMF (co timeout)."""
    params = [
        cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 2500,
        cv2.CAP_PROP_READ_TIMEOUT_MSEC, 2500,
    ]
    for b_name, backend in (("DSHOW", cv2.CAP_DSHOW), ("MSMF", cv2.CAP_MSMF)):
        print(f"    -> Thu Camera [{index}] ({b_name})...", flush=True)
        cap = None
        try:
            cap = cv2.VideoCapture(index, backend, params)
            if not cap.isOpened():
                cap.release()
                continue

            # Doc thu 1 khung hinh o do phan giai mac dinh truoc (tranh treo khi ep FPS/size)
            ok = False
            for _ in range(3):
                ret, frame = cap.read()
                if ret and frame is not None and frame.size > 0:
                    ok = True
                    break
                time.sleep(0.05)

            if not ok:
                cap.release()
                continue

            # Nang len 1280x720 (khong ep CAP_PROP_FPS de tranh deadlock driver Windows)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

            ret2, frame2 = cap.read()
            if ret2 and frame2 is not None and frame2.size > 0:
                h, w = frame2.shape[:2]
                print(f"[OK] Da mo Camera [{index}] ({b_name}, {w}x{h})!", flush=True)
                return cap

            cap.release()
        except Exception as e:
            print(f"    [!] Loi {b_name} idx={index}: {e}", flush=True)
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass
    return None

# ==========================================
# TOAN HOC PHAN TICH CU CHI BAN TAY
# ==========================================
def dist2d(a, b):
    return math.hypot(a.x - b.x, a.y - b.y)

def count_extended_fingers(lm):
    """Dem so ngon tay dang duoi (4 ngon chinh: Tro, Giua, Ap ut, Ut) + Ngon cai."""
    wrist = lm[0]
    palm_size = max(dist2d(wrist, lm[9]), 1e-4)

    # 4 ngon chinh: dau ngon xa co tay hon khop PIP (chi so tip vs pip)
    finger_pairs = [(8, 6), (12, 10), (16, 14), (20, 18)]
    extended = []
    for tip_i, pip_i in finger_pairs:
        d_tip = dist2d(wrist, lm[tip_i])
        d_pip = dist2d(wrist, lm[pip_i])
        extended.append(d_tip > d_pip + 0.08 * palm_size)

    # Ngon cai: khoang cach tu dau ngon cai #4 den goc ngon ut #17 > goc ngon tro #5 den #17
    d_thumb = dist2d(lm[4], lm[17])
    d_thumb_ip = dist2d(lm[3], lm[17])
    thumb_ext = d_thumb > d_thumb_ip + 0.05 * palm_size

    return thumb_ext, extended

def clamp(val, lo, hi):
    return max(lo, min(hi, val))

def map_range(val, in_lo, in_hi, out_lo, out_hi):
    if abs(in_hi - in_lo) < 1e-6:
        return (out_lo + out_hi) * 0.5
    t = clamp((val - in_lo) / (in_hi - in_lo), 0.0, 1.0)
    return out_lo + t * (out_hi - out_lo)

# ==========================================
# VE GIAO DIEN HUD & KHUNG XUONG BAN TAY
# ==========================================
HAND_CONNECTIONS = list(vision.HandLandmarksConnections.HAND_CONNECTIONS)

def draw_hand_skeleton(frame, lm, is_gripping):
    h, w = frame.shape[:2]
    pts = [(int(p.x * w), int(p.y * h)) for p in lm]

    # Ve xuong ban tay
    for conn in HAND_CONNECTIONS:
        cv2.line(frame, pts[conn.start], pts[conn.end], (255, 220, 0), 2, cv2.LINE_AA)

    # Ve cac khop
    for i, pt in enumerate(pts):
        col = (0, 255, 180) if i in (4, 8, 9) else (255, 255, 255)
        rad = 6 if i in (4, 8, 9) else 4
        cv2.circle(frame, pt, rad, col, -1, cv2.LINE_AA)

    # Ve duong noi kep ngon cai (#4) - ngon tro (#8)
    pinch_col = (0, 80, 255) if is_gripping else (0, 255, 100)
    cv2.line(frame, pts[4], pts[8], pinch_col, 3, cv2.LINE_AA)
    mid = ((pts[4][0] + pts[8][0]) // 2, (pts[4][1] + pts[8][1]) // 2)
    cv2.circle(frame, mid, 8, pinch_col, -1, cv2.LINE_AA)

    # Ve tam dieu khien (#9 - goc ngon giua)
    cv2.circle(frame, pts[9], 12, (0, 255, 255), 2, cv2.LINE_AA)
    return pts[9]

def draw_servo_bars(frame, angles, live_mode, gripper_open, gripper_close):
    h, w = frame.shape[:2]
    panel_w = 250
    x0 = w - panel_w - 15
    y0 = 105
    panel_h = 310

    overlay = frame.copy()
    cv2.rectangle(overlay, (x0, y0), (w - 15, y0 + panel_h), (18, 18, 28), -1)
    cv2.addWeighted(overlay, 0.78, frame, 0.22, 0, frame)
    border_col = (0, 255, 120) if live_mode else (0, 180, 255)
    cv2.rectangle(frame, (x0, y0), (w - 15, y0 + panel_h), border_col, 2)

    title = "GOC SERVO (LIVE)" if live_mode else "GOC SERVO (MO PHONG)"
    cv2.putText(frame, title, (x0 + 14, y0 + 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.52, border_col, 2)

    labels = [
        ("J1 De xoay", angles[0], 10, 170, (255, 180, 50)),
        ("J2 Vai",     angles[1], 45, 145, (100, 220, 255)),
        ("J3 Khuyu",   angles[2], 40, 140, (120, 255, 120)),
        ("J4 Co tay",  angles[3], 30, 150, (220, 160, 255)),
        ("J5 Xoay tay",angles[4], 15, 165, (255, 150, 200)),
        ("J6 Kep",     angles[5], min(gripper_open, gripper_close), max(gripper_open, gripper_close), (0, 140, 255)),
    ]

    bar_x = x0 + 14
    bar_w = panel_w - 28
    for idx, (name, val, lo, hi, col) in enumerate(labels):
        yy = y0 + 55 + idx * 42
        val_int = int(round(val))
        txt = f"{name}: {val_int} deg"
        if idx == 5:
            state_txt = "DONG" if abs(val_int - gripper_close) < abs(val_int - gripper_open) else "MO"
            txt = f"{name}: {state_txt} ({val_int})"
        cv2.putText(frame, txt, (bar_x, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (235, 235, 235), 1)

        # Thanh nen & thanh gia tri
        cv2.rectangle(frame, (bar_x, yy + 6), (bar_x + bar_w, yy + 18), (60, 60, 70), -1)
        ratio = clamp((val - lo) / max(hi - lo, 1e-4), 0.0, 1.0)
        fill_w = int(bar_w * ratio)
        cv2.rectangle(frame, (bar_x, yy + 6), (bar_x + fill_w, yy + 18), col, -1)

# ==========================================
# CHUONG TRINH CHINH
# ==========================================
def main():
    global stop_threads, esp_speed, esp_acc

    load_config()
    gripper_open = int(config_data.get("gripper_open", 35))
    gripper_close = int(config_data.get("gripper_close", 110))
    j1_invert = bool(config_data.get("j1_invert", True))

    print("=" * 68)
    print("  DIEU KHIEN CANH TAY ROBOT 5-DOF BANG CU CHI BAN TAY (AI MEDIAPIPE)")
    print("=" * 68)

    # 1. Mo camera TRUOC khi nap MediaPipe & WebSocket (tranh xung dot COM/DirectShow tren Windows)
    #    Thu thu tu 0 -> 2 -> 1 -> 3 (tranh Snap Camera thuong nam o index 1)
    cam_indices = [0, 2, 1, 3]
    current_cam_pos = 0
    cap = None
    for pos, idx in enumerate(cam_indices):
        print(f"[*] Dang thu mo Camera index [{idx}]...", flush=True)
        cap = open_camera(idx)
        if cap is not None:
            current_cam_pos = pos
            break

    if cap is None:
        print("[LOI] Khong tim thay camera nao! Kiem tra quyen truy cap webcam Windows hoac dong app dang dung cam.")
        input("Nhan Enter de thoat...")
        return

    # 2. Nap mo hinh AI MediaPipe Offline
    print("[*] Dang nap mo hinh AI nhan dien ban tay cuc bo (100% Offline)...", flush=True)
    detector = create_hand_detector()
    if detector is None:
        cap.release()
        input("Nhan Enter de thoat...")
        return

    # 3. Khoi dong luong ket noi ESP32 ngam + doc telemetry
    t_ws = threading.Thread(target=ws_worker_loop, daemon=True)
    t_ws.start()
    print("[OK] San sang! Dang hien cua so dieu khien camera...", flush=True)

    # Trang thai dieu khien
    live_control = False           # Mac dinh PAUSE an toan; bam SPACE de BAT LIVE
    control_mode = 1               # 1 = Theo tay 3D (Free Tracking), 2 = Cu chi ngon tay (Step)
    roll_enabled = True            # Bat/Tat xoay co tay J5
    is_gripping = False            # Trang thai kep (co hysteresis)

    # Goc muc tieu & goc loc muot hien tai: [J1, J2, J3, J4, J5, J6(Gripper)]
    smooth_angles = [90.0, 90.0, 90.0, 90.0, 90.0, float(gripper_open)]
    last_sent = [90, 90, 90, 90, 90, gripper_open]
    last_send_time = 0.0
    SEND_INTERVAL = 0.055          # ~18 Hz (em, khong nghen ESP32)
    EMA_ALPHA = 0.24               # He so loc muot (0.15 rat cham muot, 0.35 nhanh)

    three_finger_start = None
    gesture_label = "Dua ban tay vao khung hinh..."
    status_msg = "CHE DO AN TOAN (PAUSE): Gio tay thu truoc -> Bam [SPACE] de BAT dieu khien Robot!"

    cv2.namedWindow("Robot Hand Gesture Control", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("Robot Hand Gesture Control", 1280, 720)

    start_ts_ms = int(time.monotonic() * 1000)
    last_ts_ms = -1
    fps_prev = time.monotonic()
    fps_val = 0.0

    try:
        while True:
            ret, frame = cap.read()
            if not ret or frame is None:
                time.sleep(0.02)
                continue

            # Lat guong de thao tac tu nhien nhu nhin guong
            frame = cv2.flip(frame, 1)
            h, w = frame.shape[:2]

            # Tinh FPS
            now = time.monotonic()
            dt = max(now - fps_prev, 1e-4)
            fps_val = 0.85 * fps_val + 0.15 * (1.0 / dt)
            fps_prev = now

            # Nhan dien ban tay bang MediaPipe Tasks (timestamp phai tang nghiem ngat)
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
            ts_ms = int(now * 1000) - start_ts_ms
            if ts_ms <= last_ts_ms:
                ts_ms = last_ts_ms + 1
            last_ts_ms = ts_ms

            result = detector.detect_for_video(mp_image, ts_ms)

            # Vung dieu khien trung tam (Active Control Box)
            box_x1, box_y1 = int(w * 0.16), int(h * 0.16)
            box_x2, box_y2 = int(w * 0.76), int(h * 0.84)
            if control_mode == 1:
                box_col = (0, 255, 130) if live_control else (90, 140, 180)
                cv2.rectangle(frame, (box_x1, box_y1), (box_x2, box_y2), box_col, 2)
                cv2.putText(frame, "VUNG DIEU KHIEN TAY (TRAI/PHAI = J1 | LEN/XUONG = J2 | GAN/XA = J3)",
                            (box_x1 + 8, box_y1 - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, box_col, 1)

            hand_detected = bool(result.hand_landmarks and len(result.hand_landmarks) > 0)

            if hand_detected:
                lm = result.hand_landmarks[0]
                wrist = lm[0]
                mcp_mid = lm[9]
                palm_size = max(dist2d(wrist, mcp_mid), 1e-4)

                # Tinh ty le chum ngon cai (#4) va ngon tro (#8)
                pinch_ratio = dist2d(lm[4], lm[8]) / palm_size
                thumb_ext, ext4 = count_extended_fingers(lm)
                num_ext4 = sum(ext4)
                total_fingers = num_ext4 + (1 if thumb_ext else 0)

                if control_mode == 1:
                    # ===================================================
                    # CHE DO 1: THEO TAY 3D (FREE HAND TRACKING)
                    # ===================================================
                    # 1) Truc X -> De xoay J1
                    hx = mcp_mid.x
                    if j1_invert:
                        target_j1 = map_range(hx, 0.16, 0.76, 160.0, 20.0)
                    else:
                        target_j1 = map_range(hx, 0.16, 0.76, 20.0, 160.0)

                    # 2) Truc Y -> Khop vai J2 (tay thap xuong -> J2 tang de ha canh tay xuong)
                    hy = mcp_mid.y
                    target_j2 = map_range(hy, 0.18, 0.82, 55.0, 138.0)

                    # 3) Do to ban tay (Gan/Xa camera) -> Khuyu J3 (gan cam -> vuon xa ra)
                    # palm_size thuong dao dong tu ~0.11 (xa) den ~0.27 (gan)
                    target_j3 = map_range(palm_size, 0.11, 0.27, 55.0, 125.0)

                    # 4) Co tay J4 tu dong can bang theo J2/J3 de dau kep huong dep xuong ban
                    target_j4 = clamp(185.0 - 0.55 * target_j2 - 0.45 * target_j3, 45.0, 140.0)

                    # 5) Nghieng long ban tay -> Xoay co tay J5
                    if roll_enabled:
                        dx_roll = lm[17].x - lm[5].x
                        dy_roll = lm[17].y - lm[5].y
                        roll_deg = math.degrees(math.atan2(dy_roll, dx_roll))
                        # Khi tay dung thang, roll_deg quanh 0 (tay phai) hoac +-180 (tay trai)
                        if roll_deg > 90:
                            roll_deg -= 180
                        elif roll_deg < -90:
                            roll_deg += 180
                        target_j5 = clamp(90.0 + roll_deg * 1.2, 20.0, 160.0)
                    else:
                        target_j5 = 90.0

                    # 6) Kep FinRay: Chum ngon cai+tro HOAC nam chat tay -> Dong kep
                    is_fist = (num_ext4 == 0)
                    if is_fist or pinch_ratio < 0.38:
                        is_gripping = True
                    elif (not is_fist) and pinch_ratio > 0.56:
                        is_gripping = False

                    target_grip = float(gripper_close if is_gripping else gripper_open)

                    # Loc muot EMA cho 5 khop tay
                    targets = [target_j1, target_j2, target_j3, target_j4, target_j5, target_grip]
                    for i in range(5):
                        smooth_angles[i] = (1.0 - EMA_ALPHA) * smooth_angles[i] + EMA_ALPHA * targets[i]
                    smooth_angles[5] = target_grip

                    grip_lbl = "DONG KEP" if is_gripping else "MO KEP"
                    gesture_label = f"THEO TAY 3D | {grip_lbl} | Do sau tay: {palm_size:.2f}"

                else:
                    # ===================================================
                    # CHE DO 2: CU CHI NGON TAY (STEP COMMANDS)
                    # ===================================================
                    cx_norm = (mcp_mid.x - 0.5) * 2.0  # -1..+1
                    cy_norm = (mcp_mid.y - 0.5) * 2.0  # -1..+1

                    if num_ext4 == 0 and not thumb_ext:
                        # Nam tay -> Dong kep
                        is_gripping = True
                        smooth_angles[5] = float(gripper_close)
                        gesture_label = "CU CHI: NAM TAY (0 NGON) -> DONG KEP"
                        three_finger_start = None

                    elif total_fingers >= 5:
                        # Xoe 5 ngon -> Mo kep
                        is_gripping = False
                        smooth_angles[5] = float(gripper_open)
                        gesture_label = "CU CHI: XOE 5 NGON -> MO KEP"
                        three_finger_start = None

                    elif num_ext4 == 1 and ext4[0]:
                        # 1 ngon tro -> Nhich de J1 & vai J2
                        step_j1 = (-2.2 if j1_invert else 2.2) * (cx_norm if abs(cx_norm) > 0.22 else 0.0)
                        step_j2 = 2.0 * (cy_norm if abs(cy_norm) > 0.22 else 0.0)
                        smooth_angles[0] = clamp(smooth_angles[0] + step_j1, 15.0, 165.0)
                        smooth_angles[1] = clamp(smooth_angles[1] + step_j2, 50.0, 140.0)
                        gesture_label = "CU CHI: 1 NGON TRO -> NHICH DE J1 & VAI J2"
                        three_finger_start = None

                    elif num_ext4 == 2 and ext4[0] and ext4[1]:
                        # 2 ngon -> Vuon/Thu khuyu J3
                        step_j3 = -2.2 * (cy_norm if abs(cy_norm) > 0.22 else 0.0)
                        smooth_angles[2] = clamp(smooth_angles[2] + step_j3, 45.0, 135.0)
                        smooth_angles[3] = clamp(185.0 - 0.55 * smooth_angles[1] - 0.45 * smooth_angles[2], 45.0, 140.0)
                        gesture_label = "CU CHI: 2 NGON -> VUON/THU KHUYU J3 (LEN=XA, XUONG=GAN)"
                        three_finger_start = None

                    elif num_ext4 == 3:
                        # Giu 3 ngon 1.2s -> Ve Home
                        if three_finger_start is None:
                            three_finger_start = now
                        held = now - three_finger_start
                        gesture_label = f"CU CHI: 3 NGON -> GIU DE VE HOME ({held:.1f}s / 1.2s)"
                        if held >= 1.2:
                            smooth_angles = [90.0, 90.0, 90.0, 90.0, 90.0, float(gripper_open)]
                            is_gripping = False
                            if live_control and ws_connected:
                                send_robot_cmd("home")
                                last_sent = [90, 90, 90, 90, 90, gripper_open]
                            status_msg = "DA VE HOME AN TOAN BANG CU CHI 3 NGON!"
                            three_finger_start = None
                    else:
                        gesture_label = f"CU CHI: {total_fingers} ngon (Giu yen vi tri)"
                        three_finger_start = None

                # Ve khung xuong ban tay
                draw_hand_skeleton(frame, lm, is_gripping)

                # Gui lenh sang ESP32 neu dang BAT LIVE (vi buoc 0.5 do + gom goi dong bo V2)
                if live_control and ws_connected and (now - last_send_time >= SEND_INTERVAL):
                    changed = False
                    vals_f = [round(smooth_angles[k] * 2.0) / 2.0 for k in range(6)]
                    for j_idx in range(6):
                        deadband = 0.5 if esp_v2_smooth else (1.0 if j_idx == 5 else 1.5)
                        if abs(vals_f[j_idx] - last_sent[j_idx]) >= deadband:
                            changed = True
                            break
                    if changed:
                        if esp_v2_smooth:
                            cmd = "all " + " ".join(f"{v:.1f}" for v in vals_f)
                            if send_robot_cmd(cmd):
                                last_sent = list(vals_f)
                                last_send_time = now
                        else:
                            sent_any = False
                            for j_idx in range(6):
                                deadband = 1.0 if j_idx == 5 else 1.5
                                if abs(vals_f[j_idx] - last_sent[j_idx]) >= deadband:
                                    if send_robot_cmd(f"j {j_idx} {vals_f[j_idx]:.1f}"):
                                        last_sent[j_idx] = vals_f[j_idx]
                                        sent_any = True
                            if sent_any:
                                last_send_time = now
            else:
                three_finger_start = None
                gesture_label = "KHONG THAY BAN TAY - Robot dang giu yen vi tri an toan"

            # ===================================================
            # VE THANH TRANG THAI HUD PHIA TREN & PHIA DUOI
            # ===================================================
            top_bar = frame.copy()
            cv2.rectangle(top_bar, (10, 10), (w - 10, 95), (15, 15, 22), -1)
            cv2.addWeighted(top_bar, 0.80, frame, 0.20, 0, frame)

            # Dong 1: Trang thai LIVE / PAUSE + Thong bao chinh
            if live_control:
                if ws_connected:
                    badge_col = (0, 195, 75)
                    badge_txt = "LIVE: DANG DIEU KHIEN"
                elif ws_on_robot_wifi:
                    badge_col = (0, 60, 220)
                    badge_txt = "ESP32 TREO PORT 81!"
                else:
                    badge_col = (0, 0, 210)
                    badge_txt = "CHUA BAT WIFI RobotArm!"
            else:
                badge_col = (0, 140, 220)
                badge_txt = "PAUSE (MO PHONG)"

            cv2.rectangle(frame, (20, 18), (295, 50), badge_col, -1)
            cv2.putText(frame, badge_txt, (30, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)

            cv2.putText(frame, f">> {gesture_label}", (310, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.54, (0, 255, 255), 2)

            # Dong 2: Thong so he thong & Chan doan ket noi ro rang
            if ws_connected:
                tel_str = f" ({esp_voltage:.1f}V {esp_current:.1f}A)" if esp_voltage > 0.5 else ""
                srv_str = "Servo:ON" if servo_enabled else "Servo:OFF(Bam h)"
                ws_txt = f"ESP32: DA KET NOI{tel_str} {srv_str}"
                ws_col = (0, 255, 100)
            elif ws_on_robot_wifi:
                ws_txt = "DA BAT WiFi RobotArm - ESP32 TREO! Dong tab 192.168.4.1 & bam nut EN [w]"
                ws_col = (0, 165, 255)
            else:
                ws_txt = "ESP32: CHUA KET NOI (Can bat WiFi RobotArm) [w]"
                ws_col = (80, 120, 255)

            mode_txt = "Mode 1: THEO TAY 3D" if control_mode == 1 else "Mode 2: CU CHI NGON"
            j1_txt = f"Dao J1: {'ON' if j1_invert else 'OFF'}"
            roll_txt = f"Xoay J5: {'ON' if roll_enabled else 'OFF'}"
            cam_idx = cam_indices[current_cam_pos]

            info_line = f"{ws_txt} | {mode_txt} | {j1_txt} | {roll_txt} | Cam[{cam_idx}] | {fps_val:.0f}FPS"
            cv2.putText(frame, info_line, (22, 78), cv2.FONT_HERSHEY_SIMPLEX, 0.44, ws_col, 1)

            # Ve 6 thanh goc Servo ben phai
            draw_servo_bars(frame, smooth_angles, live_control and ws_connected, gripper_open, gripper_close)

            # Thanh phim tat phia duoi
            bot_bar = frame.copy()
            cv2.rectangle(bot_bar, (10, h - 62), (w - 10, h - 10), (15, 15, 22), -1)
            cv2.addWeighted(bot_bar, 0.82, frame, 0.18, 0, frame)

            cv2.putText(frame, status_msg, (22, h - 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 230, 120), 1)
            keys_line = "PHIM: [SPACE] Bat/Dung | [ / ] Cham-Nhanh | [w] Ket noi | [m] Mode | [h] Home | [c] Cam | [i] Dao J1 | [r] J5 | [q] Thoat"
            cv2.putText(frame, keys_line, (22, h - 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.43, (200, 210, 220), 1)

            cv2.imshow("Robot Hand Gesture Control", frame)

            # ===================================================
            # XU LY PHIM TAT
            # ===================================================
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break

            elif key == 32:  # SPACE
                live_control = not live_control
                if live_control:
                    if ws_connected:
                        if not servo_enabled:
                            send_robot_cmd("home")
                        send_robot_cmd(f"spd {esp_speed:.1f}")
                        send_robot_cmd(f"acc {esp_acc:.1f}")
                        status_msg = f"DA BAT LIVE (Toc do {esp_speed:.1f}x, Do em {esp_acc:.1f}x)! Dua tay vao khung de dieu khien!"
                    elif ws_on_robot_wifi:
                        reconnect_event.set()
                        status_msg = "DA BAT WiFi RobotArm nhung cong 81 dang bi nghen! Hay dong tab 192.168.4.1 & bam nut EN tren ESP32!"
                    else:
                        reconnect_event.set()
                        status_msg = "CHUA KET NOI Wi-Fi 'RobotArm'! Hay bat Wi-Fi RobotArm roi bam [w]!"
                else:
                    status_msg = "DA TAM DUNG (PAUSE): Robot dung yen an toan. Bam [SPACE] de tiep tuc."

            elif key == ord('['):
                esp_speed = max(0.3, round(esp_speed - 0.1, 1))
                esp_acc = max(0.3, round(esp_acc - 0.1, 1))
                if ws_connected:
                    send_robot_cmd(f"spd {esp_speed:.1f}")
                    send_robot_cmd(f"acc {esp_acc:.1f}")
                status_msg = f"Da giam toc do & tang do em: spd={esp_speed:.1f}x, acc={esp_acc:.1f}x"

            elif key == ord(']'):
                esp_speed = min(1.8, round(esp_speed + 0.1, 1))
                esp_acc = min(1.8, round(esp_acc + 0.1, 1))
                if ws_connected:
                    send_robot_cmd(f"spd {esp_speed:.1f}")
                    send_robot_cmd(f"acc {esp_acc:.1f}")
                status_msg = f"Da tang toc do: spd={esp_speed:.1f}x, acc={esp_acc:.1f}x"

            elif key == ord('w'):
                close_ws_quiet()
                reconnect_event.set()
                status_msg = "Dang thu ket noi lai WebSocket toi ESP32 (192.168.4.1:81)..."

            elif key == ord('m'):
                control_mode = 2 if control_mode == 1 else 1
                if control_mode == 1:
                    status_msg = "Da chuyen sang MODE 1: THEO TAY 3D (Tay di dau, Robot theo do + Chum ngon de Kep)."
                else:
                    status_msg = "Da chuyen sang MODE 2: CU CHI NGON TAY (1 ngon: J1/J2 | 2 ngon: J3 | 0/5 ngon: Kep | 3 ngon: Home)."

            elif key == ord('h'):
                smooth_angles = [90.0, 90.0, 90.0, 90.0, 90.0, float(gripper_open)]
                is_gripping = False
                if ws_connected:
                    send_robot_cmd("home")
                    send_robot_cmd(f"j 5 {gripper_open}")
                    last_sent = [90, 90, 90, 90, 90, gripper_open]
                    status_msg = "DA GUI LENH VE HOME & BAT SERVO AN TOAN!"
                else:
                    status_msg = "Da reset goc mo phong ve Home (Chua ket noi ESP32)."

            elif key == ord('i'):
                j1_invert = not j1_invert
                status_msg = f"Da dao chieu quay Trai/Phai de J1: {'ON' if j1_invert else 'OFF'}"

            elif key == ord('r'):
                roll_enabled = not roll_enabled
                if not roll_enabled:
                    smooth_angles[4] = 90.0
                status_msg = f"Xoay co tay J5 theo do nghieng ban tay: {'BAT' if roll_enabled else 'TAT (Co dinh 90 do)'}"

            elif key == ord('c'):
                cap.release()
                switched = False
                for offset in range(1, len(cam_indices) + 1):
                    next_pos = (current_cam_pos + offset) % len(cam_indices)
                    new_cap = open_camera(cam_indices[next_pos])
                    if new_cap is not None:
                        cap = new_cap
                        current_cam_pos = next_pos
                        status_msg = f"Da chuyen sang Camera index [{cam_indices[current_cam_pos]}]!"
                        switched = True
                        break
                if not switched:
                    status_msg = "Khong tim thay camera khac! Giu nguyen camera hien tai."
                    cap = open_camera(cam_indices[current_cam_pos])

    finally:
        stop_threads = True
        reconnect_event.set()
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()
        detector.close()
        close_ws_quiet()
        print("[OK] Da dong chuong trinh dieu khien bang cu chi tay an toan.")

if __name__ == "__main__":
    main()
