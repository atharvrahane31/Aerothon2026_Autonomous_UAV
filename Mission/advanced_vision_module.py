#!/usr/bin/env python3
import os
import sys
import cv2
import time
import math
import threading
import numpy as np
from collections import deque, Counter
import torch
from ultralytics import YOLO
import gc

# 1. Silence FFmpeg POC/RPS warning flood and Qt warnings
cv2.setNumThreads(1)
os.environ["OPENCV_FFMPEG_LOGLEVEL"] = "-8"
os.environ["QT_LOGGING_RULES"] = "qt.qpa.*=false;*.warning=false"
os.environ["QT_QPA_PLATFORM"] = "xcb"

# 2. Configure FFmpeg capture parameters for low-latency RTSP over TCP
os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = "rtsp_transport;tcp|fflags;nobuffer|flags;low_delay"

sys.path.insert(0, "/home/atharv/siyi-python-sdk")

try:
    from stn_quad import load_quad_stn, quad_from_net
    TORCH_OK = True
except ImportError:
    TORCH_OK = False
    print("[STN] STN modules missing/disabled.")

# Unified Single-Model Class Mapping
CLASS_QR = 0
CLASS_BLUE_BANNER = 1
CLASS_GREEN_BANNER = 2
CLASS_RED_ZONE = 3


class VideoStreamThread:
    """Low-Latency FFmpeg RTSP Stream Reader with Frame-ID Deduplication & Inverted Flip"""
    def __init__(self, rtsp_url):
        self.cap = cv2.VideoCapture(rtsp_url, cv2.CAP_FFMPEG)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        
        print("[CAMERA] Syncing stream keyframe...")
        for _ in range(50):
            ret, frame = self.cap.read()
            if ret and frame is not None and frame.size > 0:
                break
            time.sleep(0.05)
            
        self.grabbed = False
        self.frame = None
        self.frame_id = 0
        self.running = True
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self._update, daemon=True)
        self.thread.start()

    def _update(self):
        while self.running:
            ret, frame = self.cap.read()
            if ret and frame is not None:
                frame_flipped = cv2.flip(frame, 1)
                frame_flipped = cv2.flip(frame_flipped, 1)
                with self.lock:
                    self.grabbed = True
                    self.frame = frame_flipped
                    self.frame_id += 1
            else:
                time.sleep(0.005)

    def read(self, last_id=-1):
        with self.lock:
            if not self.grabbed or self.frame is None or self.frame_id == last_id:
                return False, None, last_id
            return True, self.frame.copy(), self.frame_id

    def release(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join(timeout=0.5)
        self.cap.release()


class UnifiedVisionDetector:
    """Threaded High-FPS TensorRT Single-Vision Pipeline with Strict STN QR Pattern Matching"""
    def __init__(self, simulation=False, master=None,
                 model_path="vaishnavi_yolov26.engine",
                 gimbal_ip="192.168.144.25", port=37260,
                 rtsp="rtsp://192.168.144.25:8554/main.264"):
        self.simulation = simulation
        self.master = master
        self.width = 640
        self.height = 480
        self.center_x = self.width // 2
        self.center_y = self.height // 2
        self.model_path = model_path

        # Gimbal targets (Inverted Mount configuration)
        self.TARGET_YAW = 0.0
        self.TARGET_PITCH = -90.0
        self.YAW_DIR = -1
        self.PITCH_DIR = 1

        self.last_lock_reassert_time = 0.0
        self.gimbal_moving = False
        self.last_angle_text = "Yaw: -- Pitch: --"
        self.sim_frame = None
        self.sim_frame_id = 0
        self.sim_lock = threading.Lock()

        # DYNAMIC FOCUS STATE
        self.focus_target = "ALL"

        # Threading mechanisms for FPS decoupling
        blank = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        self.latest_data = {
            'frame': blank,
            'raw_frame': blank,
            'fps': 0.0,
            'qr': {'found': False, 'data': None, 'dx': 0, 'dy': 0, 'bbox': None, 'conf': 0.0},
            'banner': {'found': False, 'dx': 0, 'dy': 0, 'bbox': None, 'conf': 0.0, 'color': None, 'yaw_error': 0.0},
            'red_zone': {'state': "NORMAL", 'cx': self.center_x}
        }
        self.data_lock = threading.Lock()
        self.running = True

        # Strict STN & QR Pattern Matching Config
        self.N_MODULES = 21
        self.USE_STANDARD_QR_MASK = True
        self.CELL_PX = 12
        self.SAMPLE_FRACTION = 0.5
        self.USE_STN = True
        self.STN_WEIGHTS = "qr_stn.pt"
        self.STN_DEVICE = "cuda" if (TORCH_OK and torch.cuda.is_available()) else "cpu"
        self.STN_NET = None
        self.USE_CV_FALLBACK = True
        self.USE_ECC_REFINE = True
        self.ECC_ITERS = 30
        self.ECC_MIN_START = 0.55
        self.ECC_TRIGGER_BELOW = 0.97
        self.MATCH_MIN_SCORE = 0.85      # Strict pattern similarity threshold
        self.MATCH_MIN_MARGIN = 0.08
        self.VOTE_WINDOW = 6
        self.VOTE_MIN = 2                # Fast 2-vote confirmation once STN matches >= 0.85
        self.MAX_REFS = 1
        self.ENROLL_FRAMES = 5
        self.ENROLL_CONSISTENCY = 0.90
        self.ENROLL_DUP_SCORE = 0.75
        self.CROP_PAD_RATIO = 0.25
        self.QR_TRACK_RADIUS_PX = 160
        self.QR_TRACK_TTL_FRAMES = 30
        self.refs = {}
        self.qr_tracks = []
        self.enroll_owner = None
        self.det_std = cv2.QRCodeDetector()
        self.FINDER = np.zeros((7, 7), dtype=np.float32)
        self.FINDER[0, :] = self.FINDER[-1, :] = self.FINDER[:, 0] = self.FINDER[:, -1] = 1
        self.FINDER[2:5, 2:5] = 1

        # Stream Setup
        if not self.simulation:
            from siyi_sdk import SIYISDK
            self.gimbal = SIYISDK(server_ip=gimbal_ip, port=port)
            if self.gimbal.connect():
                time.sleep(0.2)
                self.gimbal.requestLockMode()
                time.sleep(0.1)
                self.maintain_gimbal_lock(force=True)
            self.stream = VideoStreamThread(rtsp)
        else:
            from gz.msgs10.image_pb2 import Image
            from gz.transport13 import Node
            self.gz_node = Node()
            topic = "/world/empty/model/iris_gimbal_lidar/model/gimbal/link/pitch_link/sensor/camera/image"
            def cb(msg):
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
                bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
                with self.sim_lock:
                    self.sim_frame = bgr
                    self.sim_frame_id += 1
            self.gz_node.subscribe(Image, topic, cb)

        # Launch Background AI Thread
        self.inference_thread = threading.Thread(target=self._inference_loop, daemon=True)
        self.inference_thread.start()

        while not hasattr(self, 'model_ready'):
            time.sleep(0.1)

    def _inference_loop(self):
        """Dedicated background thread for all CUDA/TensorRT/STN processing."""
        print("[CAMERA] Loading Unified TensorRT Engine & STN in background thread...")
        self.device = 0 if torch.cuda.is_available() else "cpu"

        self._load_stn()

        self.model = YOLO(self.model_path, task="detect")

        dummy = np.zeros((640, 640, 3), dtype=np.uint8)
        with torch.no_grad():
            _ = self.model.predict(dummy, device=self.device, verbose=False)

        gc.collect()
        if torch.cuda.is_available():
            torch.cuda.empty_cache()

        self.model_ready = True
        print("[CAMERA] Perception Pipeline Online. Unified High-FPS Mode Active.")

        frame_idx = 0
        last_stream_id = -1
        fps_buffer = deque(maxlen=30)
        morph_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))

        while self.running:
            loop_start = time.time()
            
            frame = None
            if not self.simulation:
                ret, raw, new_id = self.stream.read(last_stream_id)
                if ret and raw is not None:
                    last_stream_id = new_id
                    frame = cv2.resize(raw, (self.width, self.height))
            else:
                with self.sim_lock:
                    if self.sim_frame is not None and self.sim_frame_id != last_stream_id:
                        last_stream_id = self.sim_frame_id
                        frame = cv2.resize(self.sim_frame, (self.width, self.height))

            if frame is None:
                time.sleep(0.005)
                continue

            frame_idx += 1
            now = time.time()
            fps_buffer.append(now)
            fps = (len(fps_buffer) - 1) / (fps_buffer[-1] - fps_buffer[0]) if len(fps_buffer) > 1 else 0.0

            raw_frame = frame
            vis_frame = frame.copy()

            with self.data_lock:
                current_focus = self.focus_target

            data = {
                'frame': vis_frame,
                'raw_frame': raw_frame,
                'fps': fps,
                'qr': {'found': False, 'data': None, 'dx': 0, 'dy': 0, 'bbox': None, 'conf': 0.0},
                'banner': {'found': False, 'dx': 0, 'dy': 0, 'bbox': None, 'conf': 0.0, 'color': None, 'yaw_error': 0.0},
                'red_zone': {'state': "NORMAL", 'cx': self.center_x}
            }

            # Inference using single model (half=True removed to prevent deprecation warnings)
            with torch.no_grad():
                res = self.model.predict(raw_frame, device=self.device, conf=0.35, verbose=False, imgsz=640)[0]

            detected_banners = []
            qr_boxes = []
            largest_red_area = 0
            best_red_box = None

            for box in res.boxes:
                cls_id, conf = int(box.cls[0]), float(box.conf[0])
                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
                cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
                area = (x2 - x1) * (y2 - y1)

                if cls_id == CLASS_QR:
                    if current_focus in ["ALL", "QR_RED"]:
                        qr_boxes.append((x1, y1, x2, y2, cx, cy, conf))
                elif cls_id == CLASS_RED_ZONE:
                    if current_focus in ["ALL", "QR_RED"]:
                        if area > largest_red_area:
                            largest_red_area, best_red_box = area, (x1, y1, x2, y2)
                elif cls_id == CLASS_BLUE_BANNER:
                    if current_focus in ["ALL", "BANNERS"]:
                        detected_banners.append((x1, y1, x2, y2, cx, cy, conf, CLASS_BLUE_BANNER))
                elif cls_id == CLASS_GREEN_BANNER:
                    if current_focus in ["ALL", "BANNERS"]:
                        detected_banners.append((x1, y1, x2, y2, cx, cy, conf, CLASS_GREEN_BANNER))

            del res

            used = set()
            best_matched_qr = None
            best_matched_score = -1.0
            best_raw_qr = None
            best_raw_conf = -1.0

            # --- STRICT STN QR PATTERN VERIFICATION ---
            for i, (x1, y1, x2, y2, cx, cy, conf) in enumerate(qr_boxes):
                if conf > best_raw_conf:
                    best_raw_conf = conf
                    best_raw_qr = {
                        'found': True, 'data': None,
                        'dx': cx - self.center_x, 'dy': cy - self.center_y,
                        'bbox': (x1, y1, x2, y2), 'conf': conf
                    }

                px1, py1, px2, py2 = self.padded_box(raw_frame.shape, (x1, y1, x2, y2), self.CROP_PAD_RATIO)
                crop = raw_frame[py1:py2, px1:px2]

                track, best_d = None, self.QR_TRACK_RADIUS_PX
                for t in self.qr_tracks:
                    if id(t) in used:
                        continue
                    d = math.hypot(t["cx"] - cx, t["cy"] - cy)
                    if d < best_d:
                        track, best_d = t, d

                if track is None:
                    track = {"name": None, "score": None, "mismatch_streak": 0}
                    self.qr_tracks.append(track)
                used.add(id(track))
                track.update(cx=cx, cy=cy, last=frame_idx)

                color = (0, 200, 255)
                lbl = f"QR_RAW ({conf:.2f})"

                if crop.size > 0:
                    gray, quad, method = self.find_quad(crop)
                    if quad is not None:
                        warped = self.rectify(gray, quad)
                        soft = self.sample_matrix(warped)

                        # Always evaluate STN pattern against enrolled reference(s)
                        m = self.match_pattern(soft)
                        if self.USE_ECC_REFINE and m is not None and self.ECC_MIN_START <= m[1] < self.ECC_TRIGGER_BELOW:
                            soft2 = self.refine_soft(warped, self.refs[m[0]], m[3])
                            if soft2 is not None:
                                m2 = self.match_pattern(soft2)
                                if m2 is not None and m2[1] > m[1]:
                                    soft, m = soft2, m2

                        votes = track.setdefault("votes", deque(maxlen=self.VOTE_WINDOW))
                        if m is not None:
                            margin_ok = True if m[2] == 0.0 else (m[1] - m[2]) >= self.MATCH_MIN_MARGIN
                            if m[1] >= self.MATCH_MIN_SCORE and margin_ok:
                                votes.append(m[0])
                                track["score"] = m[1]
                                track["mismatch_streak"] = 0
                            else:
                                votes.append(None)
                                # If STN clearly sees a DIFFERENT QR pattern (score < 0.78), increment mismatch
                                if m[1] < 0.78:
                                    track["mismatch_streak"] = track.get("mismatch_streak", 0) + 1
                                    lbl = f"OTHER QR ({m[1]:.2f})"
                                    color = (0, 0, 255)
                        else:
                            votes.append(None)

                        # Clear track name if STN repeatedly proves this is a different QR code
                        if track.get("mismatch_streak", 0) >= 3:
                            track["name"] = None
                            track["score"] = None

                        counts = Counter(v for v in votes if v is not None)
                        if counts:
                            vname, n = counts.most_common(1)[0]
                            if n >= self.VOTE_MIN:
                                track["name"] = vname

                        # Enrollment logic (only when refs is empty during Phase 2)
                        if not track["name"] and len(self.refs) < self.MAX_REFS:
                            owner_alive = self.enroll_owner is not None and any(t is self.enroll_owner for t in self.qr_tracks)
                            if not owner_alive:
                                self.enroll_owner = track
                            if self.enroll_owner is track:
                                duplicate = m is not None and m[1] >= self.ENROLL_DUP_SCORE
                                if not duplicate:
                                    ref = self.try_enroll(track, soft)
                                    if ref is not None:
                                        new_name = f"QR_{len(self.refs) + 1}"
                                        self.refs[new_name] = ref
                                        track["name"] = new_name
                                        track["score"] = 1.0
                                        self.enroll_owner = None
                                        print(f"[STN] Enrolled reference QR pattern '{new_name}' via {method.upper()}.")

                # ONLY report `data: track['name']` if STN explicitly verified this track!
                if track["name"]:
                    color = (0, 255, 0)
                    sc = track.get('score') or 1.0
                    lbl = f"{track['name']} [STN:{sc:.2f}]"
                    if sc > best_matched_score:
                        best_matched_score = sc
                        best_matched_qr = {
                            'found': True, 'data': track['name'],
                            'dx': cx - self.center_x, 'dy': cy - self.center_y,
                            'bbox': (x1, y1, x2, y2), 'conf': conf
                        }

                cv2.rectangle(vis_frame, (max(0, x1 - 3), max(0, y1 - 3)), (min(self.width, x2 + 3), min(self.height, y2 + 3)), color, 2)
                cv2.putText(vis_frame, lbl, (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

            # Never attach fake/fallback names to raw QR boxes!
            if best_matched_qr:
                data['qr'] = best_matched_qr
            elif best_raw_qr:
                data['qr'] = best_raw_qr

            self.qr_tracks[:] = [t for t in self.qr_tracks if frame_idx - t["last"] <= self.QR_TRACK_TTL_FRAMES]

            if detected_banners:
                best_banner = max(detected_banners, key=lambda b: b[6])
                bx1, by1, bx2, by2, bcx, bcy, bconf, bcls = best_banner

                color_map = {
                    CLASS_BLUE_BANNER: ((255, 0, 0), "BLUE BANNER"),
                    CLASS_GREEN_BANNER: ((0, 255, 0), "GREEN BANNER")
                }
                display_color, display_name = color_map.get(bcls, ((255, 255, 255), "BANNER"))

                roi = raw_frame[max(0, by1):min(self.height, by2), max(0, bx1):min(self.width, bx2)]
                yaw_error = 0.0

                if roi.size > 0 and roi.shape[0] >= 10 and roi.shape[1] >= 10:
                    hsv_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
                    if bcls == CLASS_GREEN_BANNER:
                        lower, upper = np.array([35, 50, 50]), np.array([85, 255, 255])
                    elif bcls == CLASS_BLUE_BANNER:
                        lower, upper = np.array([95, 50, 50]), np.array([135, 255, 255])
                    else:
                        lower, upper = np.array([0, 0, 0]), np.array([255, 255, 255])

                    mask = cv2.inRange(hsv_roi, lower, upper)
                    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, morph_kernel)
                    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

                    if cnts:
                        c = max(cnts, key=cv2.contourArea)
                        if cv2.contourArea(c) >= 150:
                            rect = cv2.minAreaRect(c)
                            box = cv2.boxPoints(rect)

                            d01 = math.hypot(box[0][0] - box[1][0], box[0][1] - box[1][1])
                            d12 = math.hypot(box[1][0] - box[2][0], box[1][1] - box[2][1])

                            if d01 > d12:
                                dx = box[1][0] - box[0][0]
                                dy = box[1][1] - box[0][1]
                            else:
                                dx = box[2][0] - box[1][0]
                                dy = box[2][1] - box[1][1]

                            line_angle = math.degrees(math.atan2(dy, dx))
                            while line_angle > 90.0:
                                line_angle -= 180.0
                            while line_angle < -90.0:
                                line_angle += 180.0

                            yaw_error = line_angle

                            length = math.hypot(dx, dy)
                            if length > 0:
                                vx_abs, vy_abs = dx / length, dy / length
                            else:
                                vx_abs, vy_abs = 1.0, 0.0

                            p1 = (int(bcx - vx_abs * 80), int(bcy - vy_abs * 80))
                            p2 = (int(bcx + vx_abs * 80), int(bcy + vy_abs * 80))
                            cv2.line(vis_frame, p1, p2, (240, 240, 240), 2)

                data['banner'] = {
                    'found': True, 'dx': bcx - self.center_x, 'dy': bcy - self.center_y,
                    'bbox': (bx1, by1, bx2, by2), 'conf': bconf, 'color': display_name,
                    'yaw_error': yaw_error
                }

                cv2.rectangle(
                    vis_frame,
                    (max(0, bx1 - 3), max(0, by1 - 3)),
                    (min(self.width, bx2 + 3), min(self.height, by2 + 3)),
                    display_color, 2
                )
                cv2.putText(
                    vis_frame, f"{display_name} ({bconf:.2f}) YAW ERR: {yaw_error:.1f}",
                    (bx1, max(20, by1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, display_color, 2
                )

            cb = (int(self.width * 0.35), int(self.height * 0.25), int(self.width * 0.65), int(self.height * 0.75))
            tb = (int(self.width * 0.10), int(self.height * 0.05), int(self.width * 0.90), int(self.height * 0.95))
            box_color_cb = (230, 230, 230)

            if best_red_box and largest_red_area > (self.width * self.height * 0.015):
                rx1, ry1, rx2, ry2 = best_red_box
                roi = raw_frame[max(0, ry1):min(self.height, ry2), max(0, rx1):min(self.width, rx2)]
                hsv_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
                mask1 = cv2.inRange(hsv_roi, np.array([0, 100, 100]), np.array([10, 255, 255]))
                mask2 = cv2.inRange(hsv_roi, np.array([160, 100, 100]), np.array([180, 255, 255]))
                mask = mask1 | mask2
                cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

                if cnts:
                    c = max(cnts, key=cv2.contourArea)
                    c_shifted = c + np.array([[max(0, rx1), max(0, ry1)]])
                    rect = cv2.minAreaRect(c_shifted)
                    box = np.int32(cv2.boxPoints(rect))

                    data['red_zone']['cx'] = int(rect[0][0])
                    cv2.drawContours(vis_frame, [box], 0, (0, 0, 255), 3)

                    def poly_intersects_box(poly, bbox, contour):
                        bx1, by1, bx2, by2 = bbox
                        for pt in poly:
                            if bx1 < pt[0] < bx2 and by1 < pt[1] < by2:
                                return True
                        for corner in [(bx1, by1), (bx2, by1), (bx2, by2), (bx1, by2)]:
                            if cv2.pointPolygonTest(contour, corner, False) >= 0:
                                return True
                        return False

                    if poly_intersects_box(box, cb, c_shifted):
                        data['red_zone']['state'] = "EVADE"
                        box_color_cb = (0, 0, 255)
                    elif poly_intersects_box(box, tb, c_shifted):
                        data['red_zone']['state'] = "EDGE_FOLLOW"
                        box_color_cb = (0, 165, 255)
                else:
                    data['red_zone']['cx'] = (rx1 + rx2) // 2
                    if (rx1 < cb[2] and rx2 > cb[0]) and (ry1 < cb[3] and ry2 > cb[1]):
                        data['red_zone']['state'] = "EVADE"
                        box_color_cb = (0, 0, 255)
                    elif (rx1 < tb[2] and rx2 > tb[0]) and (ry1 < tb[3] and ry2 > tb[1]):
                        data['red_zone']['state'] = "EDGE_FOLLOW"
                        box_color_cb = (0, 165, 255)

            cv2.rectangle(vis_frame, (cb[0], cb[1]), (cb[2], cb[3]), box_color_cb, 1)
            cv2.line(vis_frame, (self.center_x - 15, self.center_y), (self.center_x + 15, self.center_y), (230, 230, 230), 1)
            cv2.line(vis_frame, (self.center_x, self.center_y - 15), (self.center_x, self.center_y + 15), (230, 230, 230), 1)

            # ALWAYS RENDER INFERENCE FPS ON SCREEN
            cv2.putText(vis_frame, f"INF FPS: {fps:.1f} [{current_focus}]", (self.width - 230, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
            if not self.simulation:
                cv2.putText(vis_frame, self.last_angle_text, (10, self.height - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)

            with self.data_lock:
                self.latest_data = data

            if frame_idx % 120 == 0:
                gc.collect()

            # --- HARDWARE PROTECTION LAYER ---
            elapsed = time.time() - loop_start
            if elapsed < 0.050:
                time.sleep(0.050 - elapsed)

    def capture_and_process(self, focus="ALL"):
        """Focus accepts 'ALL', 'BANNERS', or 'QR_RED'. Filters outputs to save CPU cycles."""
        self.maintain_gimbal_lock()
        with self.data_lock:
            self.focus_target = focus
            return {
                'frame': self.latest_data['frame'],
                'raw_frame': self.latest_data['raw_frame'],
                'fps': self.latest_data.get('fps', 0.0),
                'qr': dict(self.latest_data['qr']),
                'banner': dict(self.latest_data['banner']),
                'red_zone': dict(self.latest_data['red_zone'])
            }

    def _enforce_simulation_gimbal_nadir(self):
        if not self.master:
            return
        self.master.mav.command_long_send(self.master.target_system, self.master.target_component, 205, 0, 2, 0, 0, 0, 0, 0, 0)
        self.master.mav.command_long_send(self.master.target_system, self.master.target_component, 1000, 0, -90.0, 0, 0, 0, 0, 0, 0)

    def maintain_gimbal_lock(self, force=False):
        now = time.time()
        if not force and (now - self.last_lock_reassert_time < 0.20):
            return
        self.last_lock_reassert_time = now

        if self.simulation:
            self._enforce_simulation_gimbal_nadir()
            return

        if hasattr(self, 'gimbal') and self.gimbal is not None:
            try:
                attitude = self.gimbal.getAttitude()
                if attitude is not None:
                    live_yaw, live_pitch, _ = attitude
                    self.last_angle_text = f"Yaw: {live_yaw:.1f} Pitch: {live_pitch:.1f}"

                    diff_y = self.TARGET_YAW - live_yaw
                    diff_p = self.TARGET_PITCH - live_pitch

                    if abs(diff_y) > 1.5 or abs(diff_p) > 1.5:
                        raw_speed_y = int(diff_y * 2.0) * self.YAW_DIR
                        raw_speed_p = int(diff_p * 2.0) * self.PITCH_DIR

                        speed_y = max(-50, min(50, raw_speed_y))
                        speed_p = max(-50, min(50, raw_speed_p))

                        if speed_y > 0:
                            speed_y = max(speed_y, 10)
                        elif speed_y < 0:
                            speed_y = min(speed_y, -10)

                        if speed_p > 0:
                            speed_p = max(speed_p, 10)
                        elif speed_p < 0:
                            speed_p = min(speed_p, -10)

                        self.gimbal.requestGimbalSpeed(speed_y, speed_p)
                        self.gimbal_moving = True
                    elif self.gimbal_moving or force:
                        self.gimbal.requestGimbalSpeed(0, 0)
                        self.gimbal_moving = False
            except Exception:
                pass

    def _load_stn(self):
        if not (self.USE_STN and TORCH_OK):
            return
        if not os.path.isfile(self.STN_WEIGHTS):
            print(f"[STN] Warning: STN weights '{self.STN_WEIGHTS}' not found!")
            return
        try:
            self.STN_NET = load_quad_stn(self.STN_WEIGHTS, self.STN_DEVICE)
            with torch.no_grad():
                quad_from_net(self.STN_NET, np.zeros((200, 200), np.uint8), self.STN_DEVICE)
            print(f"[STN] Loaded STN weights '{self.STN_WEIGHTS}' on {self.STN_DEVICE}.")
        except Exception as e:
            print(f"[STN] Failed to load STN: {e}")

    def order_quad(self, pts):
        pts = np.array(pts, dtype=np.float32).reshape(4, 2)
        c = pts.mean(axis=0)
        ang = np.arctan2(pts[:, 1] - c[1], pts[:, 0] - c[0])
        return pts[np.argsort(ang)].astype(np.float32)

    def valid_quad(self, q, shape):
        q = np.asarray(q, dtype=np.float32).reshape(4, 2)
        if not np.all(np.isfinite(q)):
            return False
        q4 = q.reshape(4, 1, 2)
        if not cv2.isContourConvex(q4):
            return False
        if cv2.contourArea(q4) < 0.10 * shape[0] * shape[1]:
            return False
        edges = [float(np.linalg.norm(q[i] - q[(i + 1) % 4])) for i in range(4)]
        return min(edges) > 8 and max(edges) / min(edges) < 4.0

    def rectify(self, gray, quad):
        size = self.N_MODULES * self.CELL_PX
        dst = np.array([[0, 0], [size - 1, 0], [size - 1, size - 1], [0, size - 1]], np.float32)
        M = cv2.getPerspectiveTransform(quad, dst)
        return cv2.warpPerspective(gray, M, (size, size), flags=cv2.INTER_CUBIC)

    def sample_matrix(self, warped):
        _, binary = cv2.threshold(warped, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        n, c = self.N_MODULES, self.CELL_PX
        cells = binary.reshape(n, c, n, c)
        lo = int(c * (1.0 - self.SAMPLE_FRACTION) / 2)
        hi = c - lo
        return cells[:, lo:hi, :, lo:hi].mean(axis=(1, 3)) / 255.0

    def find_quad(self, crop_bgr):
        h, w = crop_bgr.shape[:2]
        s = max(1.0, 200.0 / float(min(h, w)))
        img = cv2.resize(crop_bgr, None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC) if s != 1.0 else crop_bgr
        padded = cv2.copyMakeBorder(img, 20, 20, 20, 20, cv2.BORDER_REPLICATE)
        gray = cv2.cvtColor(padded, cv2.COLOR_BGR2GRAY)
        if self.STN_NET is not None:
            try:
                with torch.no_grad():
                    raw_quad = quad_from_net(self.STN_NET, gray, self.STN_DEVICE)
                q = self.order_quad(raw_quad)
                if self.valid_quad(q, gray.shape) and self.looks_like_qr(self.sample_matrix(self.rectify(gray, q))):
                    return gray, q, "stn"
            except Exception:
                pass
        if self.USE_CV_FALLBACK:
            ok, pts = self.det_std.detect(gray)
            if ok and pts is not None:
                q = self.order_quad(pts)
                if self.valid_quad(q, gray.shape):
                    return gray, q, "opencv"
        return gray, None, "none"

    def padded_box(self, shape, xyxy, pad_ratio):
        x1, y1, x2, y2 = xyxy
        fh, fw = shape[:2]
        px, py = int((x2 - x1) * pad_ratio), int((y2 - y1) * pad_ratio)
        return max(0, x1 - px), max(0, y1 - py), min(fw, x2 + px), min(fh, y2 + py)

    def data_mask(self, n):
        m = np.ones((n, n), dtype=bool)
        if not self.USE_STANDARD_QR_MASK:
            return m
        m[:9, :9] = False
        m[:9, n - 8:] = False
        m[n - 8:, :9] = False
        m[6, :] = False
        m[:, 6] = False
        if n >= 25:
            c = n // 2
            m[c - 2:c + 3, c - 2:c + 3] = False
        return m

    def match_pattern(self, soft):
        if soft is None or not self.refs:
            return None
        mask = self.data_mask(self.N_MODULES)
        results = []
        for name, ref in self.refs.items():
            best_sc, best_k = -1.0, 0
            for k in range(4):
                rot = np.rot90(soft, k)
                sc = 1.0 - float(np.abs(rot[mask] - ref[mask]).mean())
                if sc > best_sc:
                    best_sc, best_k = sc, k
            results.append((best_sc, name, best_k))
        results.sort(reverse=True)
        best_sc, best_name, best_k = results[0]
        second_sc = results[1][0] if len(results) > 1 else 0.0
        return best_name, best_sc, second_sc, best_k

    def refine_soft(self, warped, ref, k):
        size = self.N_MODULES * self.CELL_PX
        tmpl_mod = np.rot90(ref, -k)
        tmpl = cv2.resize((1.0 - tmpl_mod).astype(np.float32), (size, size), interpolation=cv2.INTER_NEAREST)
        sigma = self.CELL_PX * 0.25
        tmpl = cv2.GaussianBlur(tmpl, (0, 0), sigma)
        img = cv2.GaussianBlur(warped.astype(np.float32) / 255.0, (0, 0), sigma)
        Hm = np.eye(3, dtype=np.float32)
        crit = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, self.ECC_ITERS, 1e-5)
        try:
            _, Hm = cv2.findTransformECC(tmpl, img, Hm, cv2.MOTION_HOMOGRAPHY, crit, None, 5)
        except cv2.error:
            return None
        aligned = cv2.warpPerspective(warped, Hm, (size, size), flags=cv2.INTER_CUBIC + cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
        return self.sample_matrix(aligned)

    def looks_like_qr(self, soft):
        if not self.USE_STANDARD_QR_MASK:
            return True
        b = (soft > 0.5).astype(np.float32)
        corners = [b[:7, :7], b[:7, -7:], b[-7:, :7], b[-7:, -7:]]
        good = sum(int(1.0 - float(np.abs(c - self.FINDER).mean()) >= 0.80) for c in corners)
        return good >= 3

    def try_enroll(self, track, soft):
        buf = track.setdefault("enroll_buf", [])
        if not self.looks_like_qr(soft):
            return None
        if not buf:
            buf.append(soft)
            return None
        base_bin = buf[0] > 0.5
        best_k, best_sc = 0, -1.0
        for k in range(4):
            sc = 1.0 - float(np.abs((np.rot90(soft, k) > 0.5) != base_bin).mean())
            if sc > best_sc:
                best_sc, best_k = sc, k
        if best_sc < self.ENROLL_CONSISTENCY:
            buf.clear()
            buf.append(soft)
            return None
        buf.append(np.rot90(soft, best_k))
        if len(buf) >= self.ENROLL_FRAMES:
            return (np.mean(buf, axis=0) > 0.5).astype(np.float32)
        return None

    def cleanup(self):
        print("[VISION] Shutting down perception and centering gimbal...")
        self.running = False
        if hasattr(self, 'inference_thread'):
            self.inference_thread.join(timeout=1.0)
        if not self.simulation:
            if hasattr(self, 'stream'):
                self.stream.release()
            if hasattr(self, 'gimbal') and self.gimbal is not None:
                try:
                    self.gimbal.requestGimbalSpeed(0, 0)
                    time.sleep(0.1)
                    self.gimbal.requestFollowMode()
                    time.sleep(0.2)
                    self.gimbal.disconnect()
                except Exception:
                    pass
        else:
            if hasattr(self, 'gz_node'):
                self.gz_node.unsubscribe("/world/empty/model/iris_gimbal_lidar/model/gimbal/link/pitch_link/sensor/camera/image")