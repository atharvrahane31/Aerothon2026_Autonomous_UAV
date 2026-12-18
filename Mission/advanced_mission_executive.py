#!/usr/bin/env python3
import sys
import time
import math
import cv2
import threading
import numpy as np
from pymavlink import mavutil

# Prevent OpenCV from spawning excess CPU threads that clash with TensorRT and freeze Ubuntu
cv2.setNumThreads(1)

from advanced_vision_module import UnifiedVisionDetector
from bous_dynamic_planner import GeofenceBoustrophedonPlanner
from lidar_navigator import LidarCorridorNavigator

# ==============================================================================
# MISSION CONFIGURATION
# ==============================================================================
SIMULATION = True
CONNECTION_STRING = "udpin:0.0.0.0:14552" if SIMULATION else "udpin:127.0.0.1:14560"

# Altitudes
ALT_INIT_TAKEOFF   = 5.0    # Step 1 Initial QR Scan (5m)
ALT_CORRIDOR       = 3.0    # Corridor entry and transit altitude (3m)
ALT_SURVEY         = 10.0   # Boustrophedon survey altitude (10m)
ALT_SURVEY_RETRY   = 10.0   # Lower survey altitude for clear reverse rescan
ALT_PAYLOAD_DROP   = 5.0    # Hover altitude for servo payload release (5m)

# Vertical Speed Limits
SPEED_TAKEOFF_CMS  = 75.0   # 0.75 m/s initial climb rate (in cm/s for WPNAV_SPEED_UP)
SPEED_TRANSITION_VZ= 1.00   # 1.0 m/s for intermediate climbs and descents

# Horizontal Speeds
SPEED_CORRIDOR_MPS = 0.75   # 75 cm/s
SPEED_BOUS_MPS     = 2.50   # Primary survey speed (2.5 m/s)
SPEED_BOUS_RETRY   = 1.50   # Slower rescan speed to eliminate motion blur (1.5 m/s)
SPEED_TRANSIT_MPS  = 2.00   # Transit speed (2.0 m/s)
SPEED_HOME_MPS     = 2.50   # Direct flight to Home speed (2.5 m/s)
QR_ALIGN_MAX_MPS   = 1.00   # Smooth centering max speed limit (1.0 m/s)

# Survey Grid Parameters
TRACK_SPACING_M    = 12.0   # Primary path spacing (12m)
RETRY_SPACING_M    = 12.0   # Minimized path spacing for reverse rescan (6m)
FENCE_MARGIN_M     = 7.0    # Inward safety margin (Strict Geofence Compliance)

# Target Offsets (0 = Center of frame)
BANNER_ALIGN_DY    = 0      # Target Y-offset (0 aligns banner dead-center)

# Universal Safety Shield
LIDAR_AVOID_DIST   = 0.60   # 60cm active repulsion boundary

# MAVLink Control Masks
MASK_VEL_YAW_RATE  = 0b011111000111  # (1991) Body Frame: Uses VX, VY, VZ, and Yaw Rate
MASK_VEL_ABS_YAW   = 0b101111000111  # (3015) Local Frame: Uses VN, VE, VZ, and Absolute Yaw

# Servo Configuration (10s timers)
SERVO_AUX_CHANNEL  = 9      # AUX1 maps to RC Output 9
SERVO_FORWARD_TIME = 5.0   # 10s forward actuation
SERVO_STOP_TIME    = 1.0    # 1s stop
SERVO_REVERSE_TIME = 2.0   # 10s reverse actuation
# ==============================================================================

class TelemetryStore:
    def __init__(self):
        self.lock = threading.Lock()
        self.sectors = [65535.0] * 8
        self.timestamps = [0.0] * 8
        self.current_alt = 0.0
        self.lat = 0.0
        self.lon = 0.0
        self.heading = 0.0
        self.gps_locked = False
        self.is_armed = False
        self.fence_items = {}
        self.fence_count = None

    def update_distance(self, msg):
        orientation = getattr(msg, 'orientation', -1)
        if 0 <= orientation <= 7:
            current_cm = msg.current_distance
            min_cm = msg.min_distance
            max_cm = msg.max_distance
            with self.lock:
                if min_cm <= current_cm <= max_cm and current_cm < 65534:
                    self.sectors[orientation] = current_cm / 100.0
                else:
                    self.sectors[orientation] = 65535.0
                self.timestamps[orientation] = time.time()

    def update_obstacle_distance(self, msg):
        with self.lock:
            now = time.time()
            mapping = {0: 0, 9: 1, 18: 2, 54: 6, 63: 7}
            for msg_idx, orient in mapping.items():
                if msg_idx < len(msg.distances):
                    d = msg.distances[msg_idx]
                    if 0 < d < 65534:
                        self.sectors[orient] = d / 100.0
                    else:
                        self.sectors[orient] = 65535.0
                    self.timestamps[orient] = now

    def update_gps(self, msg):
        with self.lock:
            self.lat = msg.lat / 1e7
            self.lon = msg.lon / 1e7
            self.current_alt = msg.relative_alt / 1000.0
            self.heading = msg.hdg / 100.0
            if msg.lat != 0 and msg.lon != 0:
                self.gps_locked = True

    def get_sectors_and_times(self):
        with self.lock:
            return list(self.sectors), list(self.timestamps)


class MissionExecutive:
    def __init__(self):
        print("=" * 70)
        print("STARTING ADVANCED MISSION EXECUTIVE (PRE-FLIGHT INITIALIZATION)")
        print("=" * 70)
        cv2.namedWindow("Autonomous Flight", cv2.WINDOW_AUTOSIZE)
        t0 = time.time()
        
        self.frame_count = 0

        self.store = TelemetryStore()
        self.lidar_nav = LidarCorridorNavigator(nominal_speed_mps=SPEED_CORRIDOR_MPS)
        self.last_lidar_print_time = 0.0

        print(f"[SETUP 1/4] Connecting to MAVLink endpoint: {CONNECTION_STRING}...")
        self.master = mavutil.mavlink_connection(CONNECTION_STRING)

        self.master.wait_heartbeat(timeout=5.0)
        while self.master.target_system == 0:
            self.master.wait_heartbeat(timeout=1.0)

        if self.master.target_component == 0:
            self.master.target_component = mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1

        print(f"[SETUP 1/4] Heartbeat acknowledged! System: {self.master.target_system}, Component: {self.master.target_component}")

        self.master.mav.request_data_stream_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, 15, 1
        )

        self.master.mav.param_set_send(
            self.master.target_system, self.master.target_component,
            b'SERVO9_FUNCTION', 0.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        )

        self.master.mav.param_set_send(
            self.master.target_system, self.master.target_component,
            b'WP_YAW_BEHAVIOR', 1.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        )

        self.t_recv = threading.Thread(target=self._telemetry_worker, daemon=True)
        self.t_recv.start()

        # FETCH GEOFENCE FIRST TO PREVENT PACKET LOSS DURING AI MODEL LOAD
        print("[SETUP 2/4] Verifying GPS Lock and Recording Home Coordinates...")
        while not self.store.gps_locked:
            print("  -> Waiting for 3D GPS Lock...")
            if time.time() - t0 > 8.0:
                break
            time.sleep(0.5)

        with self.store.lock:
            self.home_lat = self.store.lat
            self.home_lon = self.store.lon
            self.init_ground_heading = self.store.heading
        print(f"[SETUP 2/4] Home Base Point: Lat={self.home_lat:.7f}, Lon={self.home_lon:.7f} | Heading: {self.init_ground_heading:.1f}°")

        print("[SETUP 3/4] Reading preloaded geofence from Flight Controller (Read-Only)...")
        self.preloaded_ground_fence = self.fetch_existing_fence_safely(max_retries=5)
        
        if self.preloaded_ground_fence is None or len(self.preloaded_ground_fence) < 3:
            print("\n" + "!" * 70)
            print("❌ [CRITICAL PRE-FLIGHT ERROR] Geofence download failed or has < 3 vertices!")
            print("--> Mission CANNOT be executed without a confirmed geofence.")
            print("--> Verify geofence is uploaded in Mission Planner and autopilot is connected.")
            print("!" * 70 + "\n")
            self.fence_valid = False
        else:
            self.fence_valid = True
            print(f"[SETUP 3/4] Geofence verified ({len(self.preloaded_ground_fence)} vertices). Boustrophedon is structurally confined.")

        # ONLY LOAD AI MODEL ONCE CRITICAL FLIGHT PARAMETERS ARE SECURED
        print("[SETUP 4/4] Initializing Camera & TensorRT Engine (High-FPS Thread)...")
        self.vision = UnifiedVisionDetector(simulation=SIMULATION, master=self.master)

        print(f"[SETUP READY] Initialization complete in {time.time() - t0:.2f}s.\n")
        self.target_qr_string = None
        self.corridor_exit_latlon = None
        self.detected_blue_banner_latlon = None
        self.best_blue_banner_score = 0.0

    def _telemetry_worker(self):
        while True:
            try:
                msg = self.master.recv_match(
                    type=['DISTANCE_SENSOR', 'OBSTACLE_DISTANCE', 'GLOBAL_POSITION_INT', 'HEARTBEAT', 'STATUSTEXT', 'COMMAND_ACK', 'MISSION_COUNT', 'MISSION_ITEM_INT', 'FENCE_POINT'],
                    blocking=True, timeout=0.5
                )
            except Exception:
                continue
            if not msg:
                continue
            m_type = msg.get_type()
            if m_type == 'DISTANCE_SENSOR':
                self.store.update_distance(msg)
            elif m_type == 'OBSTACLE_DISTANCE':
                self.store.update_obstacle_distance(msg)
            elif m_type == 'GLOBAL_POSITION_INT':
                self.store.update_gps(msg)
            elif m_type == 'HEARTBEAT':
                with self.store.lock:
                    self.store.is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            elif m_type == 'STATUSTEXT':
                print(f"  [AUTOPILOT MSG] {msg.text}")
            elif m_type == 'COMMAND_ACK':
                if msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                    print(f"  [ARM COMMAND ACK] Result: {msg.result} (0=ACCEPTED)")
            elif m_type == 'MISSION_COUNT':
                if getattr(msg, 'mission_type', mavutil.mavlink.MAV_MISSION_TYPE_FENCE) == mavutil.mavlink.MAV_MISSION_TYPE_FENCE:
                    with self.store.lock:
                        self.store.fence_count = msg.count
            elif m_type == 'MISSION_ITEM_INT':
                with self.store.lock:
                    self.store.fence_items[msg.seq] = msg

    def trigger_emergency_rtl(self):
        print("\n" + "!" * 70)
        print("🚨 [EMERGENCY TRIGGERED] Immediate RTL initiated!")
        print("!" * 70)
        try:
            self.set_aux_servo_pwm(1500)
            rtl_mode_id = self.master.mode_mapping()["RTL"]
            self.master.mav.set_mode_send(
                self.master.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                rtl_mode_id
            )
            print("✅ Drone is returning to launch (RTL engaged).")
        except Exception as e:
            print(f"❌ Failed to set RTL: {e}")

    def log_lidar_diagnostics(self, context_tag="DECISION"):
        now = time.time()
        if now - self.last_lidar_print_time < 0.60:
            return
        self.last_lidar_print_time = now
        sectors, _ = self.store.get_sectors_and_times()
        
        f_str  = f"{sectors[0]:.2f}m" if sectors[0] < 50 else "OPEN"
        fr_str = f"{sectors[1]:.2f}m" if sectors[1] < 50 else "OPEN"
        r_str  = f"{sectors[2]:.2f}m" if sectors[2] < 50 else "OPEN"
        l_str  = f"{sectors[6]:.2f}m" if sectors[6] < 50 else "OPEN"
        fl_str = f"{sectors[7]:.2f}m" if sectors[7] < 50 else "OPEN"

        print(f"📡 [LIDAR {context_tag}] Fwd: {f_str} | FL: {fl_str} | L: {l_str} | FR: {fr_str} | R: {r_str}")

    def fetch_existing_fence_safely(self, max_retries=5):
        for attempt in range(1, max_retries + 1):
            with self.store.lock:
                self.store.fence_items.clear()
                self.store.fence_count = None

            print(f"[FENCE SYNC] Requesting fence list (Attempt {attempt}/{max_retries})...")

            self.master.mav.mission_request_list_send(
                self.master.target_system, self.master.target_component, 
                mavutil.mavlink.MAV_MISSION_TYPE_FENCE
            )

            t_start = time.time()
            count = 0
            while time.time() - t_start < 3.0:
                with self.store.lock:
                    if self.store.fence_count is not None and self.store.fence_count > 0:
                        count = self.store.fence_count
                        break
                time.sleep(0.05)

            if count == 0:
                print(f"[FENCE WARNING] Autopilot reported 0 fence items on attempt {attempt}.")
                time.sleep(0.3)
                continue

            print(f"🔄 FC reported {count} fence items. Downloading vertices...")

            all_received = True
            for seq in range(count):
                item_received = False
                for sub_retry in range(4):
                    self.master.mav.mission_request_int_send(
                        self.master.target_system, self.master.target_component, seq, 
                        mavutil.mavlink.MAV_MISSION_TYPE_FENCE
                    )
                    t_item = time.time()
                    while time.time() - t_item < 0.35:
                        with self.store.lock:
                            if seq in self.store.fence_items:
                                item_received = True
                                break
                        time.sleep(0.02)
                    if item_received:
                        break

                if not item_received:
                    print(f"[FENCE WARNING] Failed to download vertex {seq} after retries.")
                    all_received = False
                    break

            if not all_received:
                time.sleep(0.3)
                continue

            fence_points = []
            with self.store.lock:
                for seq in sorted(self.store.fence_items.keys()):
                    it = self.store.fence_items[seq]
                    cmd = getattr(it, 'command', 0)
                    if cmd in (5001, mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION):
                        fence_points.append((it.x / 1e7, it.y / 1e7))
                    elif it.x != 0 and it.y != 0:
                        fence_points.append((it.x / 1e7, it.y / 1e7))

            if len(fence_points) >= 3:
                self.master.mav.mission_ack_send(
                    self.master.target_system, self.master.target_component,
                    mavutil.mavlink.MAV_MISSION_ACCEPTED,
                    mavutil.mavlink.MAV_MISSION_TYPE_FENCE
                )
                return fence_points
            else:
                print(f"[FENCE WARNING] Retrieved only {len(fence_points)} inclusion vertices on attempt {attempt}.")
                time.sleep(0.3)

        return None

    def pump_telemetry_and_vision(self, status_text="RUNNING", focus="ALL"):
        det = self.vision.capture_and_process(focus)
        frame = det.get('frame')
        inf_fps = det.get('fps', 0.0)
        
        self.frame_count += 1
        
        if frame is not None and self.frame_count % 3 == 0:
            disp = cv2.resize(frame.copy(), (640, 480))
            cv2.putText(disp, status_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
            cv2.putText(disp, "Press 'q' for Immediate RTL", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
            cv2.putText(disp, f"Inference FPS: {inf_fps:.1f}", (10, 465), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
            cv2.imshow("Autonomous Autonomy Pipeline", disp)
            
        if cv2.waitKey(1) & 0xFF == ord('q'):
            self.trigger_emergency_rtl()
            raise KeyboardInterrupt("User interrupted mission with 'q'")
                
        return det

    def compute_banner_yaw_error(self, frame, bbox, color_name):
        if frame is None or bbox is None:
            return 0.0
        x1, y1, x2, y2 = [int(v) for v in bbox]
        h_f, w_f = frame.shape[:2]
        x1 = max(0, x1); y1 = max(0, y1); x2 = min(w_f, x2); y2 = min(h_f, y2)
        roi = frame[y1:y2, x1:x2]
        if roi.size == 0 or roi.shape[0] < 10 or roi.shape[1] < 10:
            return 0.0

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        if "GREEN" in color_name:
            mask = cv2.inRange(hsv, np.array([35, 50, 50]), np.array([85, 255, 255]))
        elif "BLUE" in color_name:
            mask = cv2.inRange(hsv, np.array([95, 50, 50]), np.array([135, 255, 255]))
        else:
            mask = cv2.inRange(hsv, np.array([10, 50, 50]), np.array([25, 255, 255]))

        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            return 0.0
        c = max(cnts, key=cv2.contourArea)
        if cv2.contourArea(c) < 150:
            return 0.0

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

        angle_deg = math.degrees(math.atan2(dy, dx))
        while angle_deg > 90.0: angle_deg -= 180.0
        while angle_deg < -90.0: angle_deg += 180.0
        return angle_deg

    def calculate_corridor_center_offset(self):
        sectors, _ = self.store.get_sectors_and_times()
        left_dist = sectors[6]
        right_dist = sectors[2]
        fl_dist = sectors[7]
        fr_dist = sectors[1]

        valid_lateral = (left_dist < 6.0 and right_dist < 6.0)
        valid_front = (fl_dist < 6.0 and fr_dist < 6.0)

        lat_err = 0.0
        if valid_lateral:
            lat_err = (left_dist - right_dist) / 2.0
        elif left_dist < 1.2:
            lat_err = (left_dist - 1.2)
        elif right_dist < 1.2:
            lat_err = (1.2 - right_dist)

        yaw_err = 0.0
        if valid_front:
            yaw_err = (fr_dist - fl_dist) * 15.0

        return lat_err, yaw_err, (valid_lateral or valid_front)

    def align_in_corridor_center(self, duration_sec=3.0):
        t_start = time.time()
        while time.time() - t_start < duration_sec:
            lat_err, yaw_err, valid = self.calculate_corridor_center_offset()
            if valid:
                vy = max(-0.25, min(0.25, -lat_err * 0.45))
                yaw_rate = max(-0.35, min(0.35, math.radians(yaw_err) * 0.8))
                self.send_body_velocity(0.0, vy, 0.0, yaw_rate=yaw_rate, disable_avoidance=True)
            else:
                self.send_body_velocity(0.0, 0.0, 0.0, yaw_rate=0.0, disable_avoidance=True)
            self.pump_telemetry_and_vision("ALIGNING TO CORRIDOR CENTERLINE", focus="QR_RED")
            time.sleep(0.04)
        self.send_body_velocity(0, 0, 0, yaw_rate=0, disable_avoidance=True)

    def update_blue_banner_visibility_cache(self, det):
        if det['banner']['found'] and det['banner']['color'] == "BLUE BANNER":
            bbox = det['banner'].get('bbox')
            conf = det['banner'].get('conf', 0.5)
            dx = det['banner'].get('dx', 0.0)
            dy = det['banner'].get('dy', 0.0)
            if bbox is not None:
                area = abs(bbox[2] - bbox[0]) * abs(bbox[3] - bbox[1])
                center_weight = 1.0 / (1.0 + math.hypot(dx, dy) / 120.0)
                visibility_score = area * conf * center_weight
                if visibility_score > self.best_blue_banner_score:
                    self.best_blue_banner_score = visibility_score
                    with self.store.lock:
                        self.detected_blue_banner_latlon = (self.store.lat, self.store.lon)
                    print(f"📌 [BG BLUE BANNER CACHE] Updated best Blue Banner GPS anchor: {self.detected_blue_banner_latlon} (Score: {visibility_score:.1f})")

    def set_aux_servo_pwm(self, pwm_value):
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_SERVO, 0, SERVO_AUX_CHANNEL, pwm_value, 0, 0, 0, 0, 0
        )

    def set_target_yaw(self, yaw_deg, yaw_speed_degs=30.0):
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_CMD_CONDITION_YAW, 0,
            float(yaw_deg), float(yaw_speed_degs), 0, 0, 0, 0, 0
        )

    def send_body_velocity(self, vx, vy, vz=0.0, yaw_rate=0.0, disable_avoidance=False):
        if not disable_avoidance:
            sectors, _ = self.store.get_sectors_and_times()
            safe_dist = LIDAR_AVOID_DIST

            if sectors[0] < safe_dist: vx = min(vx, 0.0)
            if sectors[4] < safe_dist: vx = max(vx, 0.0)
            if sectors[6] < safe_dist: vy = max(vy, 0.0)
            if sectors[2] < safe_dist: vy = min(vy, 0.0)

            if sectors[1] < safe_dist and vx > 0 and vy > 0: vx, vy = 0.0, 0.0
            if sectors[7] < safe_dist and vx > 0 and vy < 0: vx, vy = 0.0, 0.0
            if sectors[3] < safe_dist and vx < 0 and vy > 0: vx, vy = 0.0, 0.0
            if sectors[5] < safe_dist and vx < 0 and vy < 0: vx, vy = 0.0, 0.0

        self.master.mav.set_position_target_local_ned_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED, MASK_VEL_YAW_RATE,
            0, 0, 0, float(vx), float(vy), float(vz), 0, 0, 0, 0, float(yaw_rate)
        )

    def send_local_velocity(self, vn, ve, vz=0.0):
        speed = math.hypot(vn, ve)
        with self.store.lock:
            hdg_rad = math.radians(self.store.heading)

        if speed > 0.25:
            target_yaw_rad = math.atan2(ve, vn)
        else:
            target_yaw_rad = hdg_rad

        self.master.mav.set_position_target_local_ned_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, MASK_VEL_ABS_YAW,
            0, 0, 0, float(vn), float(ve), float(vz), 0, 0, 0, target_yaw_rad, 0.0
        )

    def arm_and_takeoff(self, target_alt):
        print("\n[TAKEOFF] Setting GUIDED mode...")
        if "GUIDED" not in self.master.mode_mapping():
            print("❌ Unknown mode: GUIDED")
            return False

        mode_id = self.master.mode_mapping()["GUIDED"]
        self.master.set_mode(mode_id)
        time.sleep(0.5)

        self.master.mav.param_set_send(
            self.master.target_system, self.master.target_component,
            b'WPNAV_SPEED_UP', SPEED_TAKEOFF_CMS, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        )
        time.sleep(0.3)

        print(f"[TAKEOFF] Sending ARM command to System {self.master.target_system}, Component {self.master.target_component}...")

        arm_send_timer = 0.0
        t_arm_start = time.time()
        arm_confirmed = False

        while time.time() - t_arm_start < 8.0:
            self.pump_telemetry_and_vision("WAITING FOR MOTOR ARM...", focus="QR_RED")
            if time.time() - arm_send_timer > 1.5:
                self.master.mav.command_long_send(
                    self.master.target_system, self.master.target_component,
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                    1, 0, 0, 0, 0, 0, 0
                )
                arm_send_timer = time.time()

            with self.store.lock:
                if self.store.is_armed:
                    print("✅ Drone ARMED successfully!")
                    arm_confirmed = True
                    break
            time.sleep(0.04)

        if not arm_confirmed:
            print("❌ Arming timed out. Check terminal for [AUTOPILOT MSG] rejection reasons.")
            return False

        with self.store.lock:
            current_ground_yaw = float(self.store.heading)

        print(f"\n[TAKEOFF] Commanding takeoff to {target_alt:.1f}m at 0.75 m/s (Heading: {current_ground_yaw:.1f}°)...")
        self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
            0, 0, 0, current_ground_yaw, 0, 0, float(target_alt)
        )

        takeoff_start = time.time()
        while time.time() - takeoff_start < 30.0:
            cur_alt = self.store.current_alt
            self.pump_telemetry_and_vision(f"CLIMBING (0.75m/s): {cur_alt:.2f}m / {target_alt:.1f}m", focus="QR_RED")
            if cur_alt >= (target_alt - 0.35):
                print(f"✅ Target altitude of {target_alt:.1f}m reached (Current: {cur_alt:.2f}m)!\n")
                return True
            time.sleep(0.05)
        return True

    def transition_altitude(self, target_alt, vz_speed=SPEED_TRANSITION_VZ):
        while True:
            err = target_alt - self.store.current_alt
            self.pump_telemetry_and_vision(f"ALT TRANSITION (1.0m/s) -> {target_alt:.1f}m (Cur: {self.store.current_alt:.1f}m)", focus="QR_RED")
            if abs(err) <= 0.25:
                self.send_body_velocity(0, 0, 0, disable_avoidance=True)
                break
            vz = -vz_speed if err > 0 else vz_speed
            self.send_body_velocity(0, 0, vz, disable_avoidance=True)
            time.sleep(0.04)

    def execute_survey_loop(self, waypoints, target_norm, speed_mps, pass_label="PASS 1"):
        matched_qr = False
        wp_queue = list(waypoints)

        smooth_vn, smooth_ve = 0.0, 0.0
        is_first_frame = True
        alpha = 0.15
        evade_direction = 0
        avoid_blend = 0.0

        while len(wp_queue) > 0 and not matched_qr:
            wp_lat, wp_lon = wp_queue.pop(0)
            print(f"[{pass_label}] Heading to WP: ({wp_lat:.6f}, {wp_lon:.6f}) | Remaining: {len(wp_queue)}")

            while True:
                # 1. Run BOTH models ("ALL") simultaneously during Boustrophedon so Blue Banner is cached in background
                det = self.pump_telemetry_and_vision(f"{pass_label} ({speed_mps}m/s) | Target: {self.target_qr_string}", focus="ALL")
                self.update_blue_banner_visibility_cache(det)

                # 2. Strict STN Pattern Match Check
                active_speed = speed_mps
                if det['qr']['found']:
                    qr_raw = det['qr']['data']
                    if qr_raw is not None:
                        detected_norm = str(qr_raw).strip().lower()
                        if target_norm and (target_norm == detected_norm or target_norm in detected_norm):
                            print(f"\n🎯 [STN MATCH CONFIRMED] Target Pattern verified by STN: '{qr_raw}'!")
                            matched_qr = True
                            break
                    else:
                        # Slow down slightly when passing over any QR candidate so STN gets 2-3 crisp frames to verify or reject
                        active_speed = min(speed_mps, 1.0)

                avoid_state = det['red_zone']['state']
                red_cx = det['red_zone']['cx']

                with self.store.lock:
                    cur_lat, cur_lon = self.store.lat, self.store.lon

                dn = (wp_lat - cur_lat) * 111320.0
                de = (wp_lon - cur_lon) * (40075000.0 * math.cos(math.radians(cur_lat)) / 360.0)
                dist = math.hypot(dn, de)
                if dist < 1.3:
                    break

                un, ue = dn / dist, de / dist
                
                # --- 3. RED ZONE EDGE FOLLOWING & EVASION (MATCHING RETURN TRANSIT LOGIC) ---
                if avoid_state == "EVADE":
                    target_blend = 1.0
                    if evade_direction == 0:
                        evade_direction = -1 if red_cx < 320 else 1
                elif avoid_state == "EDGE_FOLLOW":
                    target_blend = 0.85
                    if evade_direction == 0:
                        evade_direction = -1 if red_cx < 320 else 1
                else:
                    target_blend = 0.0
                    evade_direction = 0

                if target_blend > avoid_blend:
                    avoid_blend += 0.60 * (target_blend - avoid_blend)
                else:
                    avoid_blend += 0.05 * (target_blend - avoid_blend)

                if evade_direction == -1:
                    evade_n, evade_e = -ue, un
                elif evade_direction == 1:
                    evade_n, evade_e = ue, -un
                else:
                    evade_n, evade_e = un, ue

                fwd_weight = max(0.0, 1.0 - avoid_blend)
                blend_n = un * fwd_weight + evade_n * avoid_blend
                blend_e = ue * fwd_weight + evade_e * avoid_blend
                
                b_mag = math.hypot(blend_n, blend_e)
                if b_mag > 0:
                    blend_n /= b_mag
                    blend_e /= b_mag

                vn = blend_n * active_speed
                ve = blend_e * active_speed

                if is_first_frame:
                    smooth_vn, smooth_ve = vn, ve
                    is_first_frame = False
                else:
                    smooth_vn = alpha * vn + (1.0 - alpha) * smooth_vn
                    smooth_ve = alpha * ve + (1.0 - alpha) * smooth_ve

                self.send_local_velocity(smooth_vn, smooth_ve, vz=0.0)
                time.sleep(0.04)

        return matched_qr

    def run(self):
        try:
            if not getattr(self, 'fence_valid', False):
                print("\n" + "=" * 70)
                print("🛑 [MISSION ABORTED BEFORE TAKEOFF]")
                print("--> Flight halted: A valid geofence with >= 3 vertices is required.")
                print("--> Upload the mission boundary in Mission Planner and re-run.")
                print("=" * 70 + "\n")
                return

            print("\n[PHASE 1] Takeoff to 5m at 0.75 m/s...")
            if not self.arm_and_takeoff(ALT_INIT_TAKEOFF):
                print("❌ Takeoff aborted.")
                return

            print("[PHASE 2] Translating 1m forward and capturing initial QR pattern via STN...")
            t_start = time.time()
            while time.time() - t_start < 2.0:
                self.send_body_velocity(0.5, 0.0)
                det = self.pump_telemetry_and_vision("FORWARD 1m | ENROLLING INITIAL PATTERN", focus="QR_RED")
                if det['qr']['found'] and det['qr']['data']:
                    self.target_qr_string = det['qr']['data']
                    print(f"[TARGET ACQUIRED] Auto-enrolled STN Pattern: '{self.target_qr_string}'")
                    break
                time.sleep(0.04)

            if not self.target_qr_string:
                print("⚠ Initial motion missed pattern. Hovering for 4s to auto-enroll via STN...")
                t_hover = time.time()
                while time.time() - t_hover < 4.0:
                    self.send_body_velocity(0, 0, 0)
                    det = self.pump_telemetry_and_vision("HOVER | ENROLLING PATTERN", focus="QR_RED")
                    if det['qr']['found'] and det['qr']['data']:
                        self.target_qr_string = det['qr']['data']
                        print(f"[TARGET ACQUIRED] Auto-enrolled STN Pattern: '{self.target_qr_string}'")
                        break
                    time.sleep(0.04)

            print("\n[PHASE 2.5] Translating 2m forward before searching for Entrance Green Banner...")
            t_fwd = time.time()
            while time.time() - t_fwd < 4.0:
                self.send_body_velocity(0.5, 0.0, 0.0)
                self.pump_telemetry_and_vision("MOVING 2m FORWARD", focus="QR_RED")
                time.sleep(0.04)
            self.send_body_velocity(0.0, 0.0, 0.0)

            # -----------------------------------------------------------------
            # 3. TANGENTIAL SEARCH & ENHANCED HORIZONTAL YAW/CORRIDOR ALIGNMENT (GREEN)
            # -----------------------------------------------------------------
            print("\n[PHASE 3] Searching & Aligning GREEN ENTRANCE BANNER at 5m Altitude...")
            banner_aligned = False
            banner_seen = False
            consecutive_centered = 0
            banner_detect_frames = 0
            search_start_time = time.time()
            align_start_time = None

            smooth_vx_b, smooth_vy_b, smooth_yaw_b = 0.0, 0.0, 0.0
            alpha_b = 0.60  # Responsive filter

            while not banner_aligned:
                det = self.pump_telemetry_and_vision("ALIGNING GREEN BANNER HORIZONTALLY AT 5M", focus="ALL")
                self.log_lidar_diagnostics("PHASE 3 ENTRANCE")

                is_green_now = (det['banner']['found'] and det['banner']['color'] == "GREEN BANNER")
                if is_green_now:
                    banner_detect_frames = min(5, banner_detect_frames + 1)
                else:
                    banner_detect_frames = max(0, banner_detect_frames - 1)

                if is_green_now and banner_detect_frames >= 3:
                    banner_seen = True
                    if align_start_time is None:
                        align_start_time = time.time()
                        print("🎯 [GREEN BANNER DETECTED] Validated over frames. Aligning center & horizontal yaw...")
                    
                    dx = det['banner']['dx']
                    dy = det['banner']['dy']
                    err_y = dy - BANNER_ALIGN_DY
                    yaw_err = self.compute_banner_yaw_error(det['frame'], det['banner']['bbox'], "GREEN BANNER")

                    target_vx = max(-0.35, min(0.35, -0.012 * err_y))
                    target_vy = max(-0.35, min(0.35, 0.012 * dx))
                    target_yaw_rate = max(-0.6, min(0.6, math.radians(yaw_err) * 1.5))

                    if abs(err_y) < 55: target_vx *= 0.5
                    if abs(dx) < 55: target_vy *= 0.5
                    if abs(yaw_err) < 12.0: target_yaw_rate *= 0.6

                    smooth_vx_b = alpha_b * target_vx + (1.0 - alpha_b) * smooth_vx_b
                    smooth_vy_b = alpha_b * target_vy + (1.0 - alpha_b) * smooth_vy_b
                    smooth_yaw_b = alpha_b * target_yaw_rate + (1.0 - alpha_b) * smooth_yaw_b

                    if abs(dx) < 25 and abs(err_y) < 25 and abs(yaw_err) < 6.0:
                        consecutive_centered += 1
                        self.send_body_velocity(0, 0, 0, yaw_rate=0.0)
                        if consecutive_centered >= 4:
                            print("✅ [GREEN BANNER CENTERED] Centered and aligned horizontally with banner length!")
                            banner_aligned = True
                            break
                    else:
                        consecutive_centered = 0
                        self.send_body_velocity(smooth_vx_b, smooth_vy_b, 0.0, yaw_rate=smooth_yaw_b)

                    if time.time() - align_start_time > 15.0:
                        print("⚠ Centering timed out. Moving to corridor descent...")
                        self.send_body_velocity(0, 0, 0, yaw_rate=0.0)
                        banner_aligned = True
                        break

                elif is_green_now and not banner_seen:
                    self.send_body_velocity(0.0, 0.0, 0.0, yaw_rate=0.0)

                elif banner_seen:
                    consecutive_centered = 0
                    smooth_vx_b *= 0.85
                    smooth_vy_b *= 0.85
                    self.send_body_velocity(smooth_vx_b, smooth_vy_b, 0.0, yaw_rate=0.0)
                    if align_start_time and (time.time() - align_start_time > 15.0):
                        print("⚠ Proceeding to corridor descent...")
                        self.send_body_velocity(0, 0, 0, yaw_rate=0.0)
                        banner_aligned = True
                        break
                else:
                    elapsed = time.time() - search_start_time
                    if elapsed > 15.0:
                        print("⚠ Green Banner search sweep timed out (15s).")
                        break

                    if elapsed < 5.0:
                        self.send_body_velocity(vx=1.0, vy=-2.0, vz=0.0)
                    elif elapsed < 10.0:
                        self.send_body_velocity(vx=1.0, vy=2.0, vz=0.0)
                    else:
                        self.send_body_velocity(vx=1.0, vy=-2.0, vz=0.0)
                
                time.sleep(0.04)

            if not banner_aligned and not banner_seen:
                print("\n⚠ [SEARCH TIMEOUT] Green Banner not found within 15 seconds.")
                print("[PHASE 3 FALLBACK] Ascending to 10m (1.0 m/s)...")
                self.transition_altitude(10.0, vz_speed=SPEED_TRANSITION_VZ)
                
                print("[PHASE 3 FALLBACK] Moving left to align with takeoff point...")
                t_left = time.time()
                while time.time() - t_left < 3.0:
                    self.send_body_velocity(vx=0.0, vy=-1.5, vz=0.0)
                    self.pump_telemetry_and_vision("FALLBACK: ALIGNING TO TAKEOFF (LEFT)", focus="ALL")
                    time.sleep(0.04)
                self.send_body_velocity(0, 0, 0)
                print("✅ Fallback alignment complete. Proceeding to Corridor Phase.")

            print("[PHASE 3] Stabilizing on corridor centerline axis via LiDAR...")
            self.align_in_corridor_center(duration_sec=2.0)

            print(f"\n[PHASE 4A] Descending drone strictly to {ALT_CORRIDOR:.1f}m altitude at {SPEED_TRANSITION_VZ:.1f} m/s...")
            self.transition_altitude(ALT_CORRIDOR, vz_speed=SPEED_TRANSITION_VZ)

            self.align_in_corridor_center(duration_sec=1.5)

            # -----------------------------------------------------------------
            # 4B. TRAVERSE CORRIDOR (USING UPDATED LIDAR NAVIGATOR LOGIC)
            # -----------------------------------------------------------------
            print("[PHASE 4B] Entering corridor. Engaging LiDAR Corridor Navigator...")
            self.lidar_nav.reset_state()
            corridor_active = True
            corridor_timer = time.time()

            while corridor_active:
                sectors, timestamps = self.store.get_sectors_and_times()
                self.log_lidar_diagnostics("CORRIDOR INWARD")

                corridor_exit, reason = self.lidar_nav.check_corridor_exit(sectors, timestamps)

                if corridor_exit:
                    with self.store.lock:
                        self.corridor_exit_latlon = (self.store.lat, self.store.lon)
                    print(f"\n📌 [CORRIDOR EXIT DETECTED] {reason}!")
                    print(f"✅ GPS Anchor Saved at Corridor Exit: {self.corridor_exit_latlon}\n")
                    self.send_body_velocity(0.0, 0.0, 0.0, disable_avoidance=True)
                    corridor_active = False
                else:
                    vx, vy, raw_yaw_rate, action = self.lidar_nav.compute_corridor_velocity(sectors, timestamps)
                    self.send_body_velocity(vx, vy, vz=0.0, yaw_rate=raw_yaw_rate, disable_avoidance=True)
                    self.pump_telemetry_and_vision(f"CORRIDOR LIDAR: {action} (YAW {raw_yaw_rate:.2f})", focus="QR_RED")

                    if time.time() - corridor_timer > 35.0:
                        with self.store.lock:
                            self.corridor_exit_latlon = (self.store.lat, self.store.lon)
                        print(f"[CORRIDOR TIMEOUT] Max duration. Saved Exit Anchor: {self.corridor_exit_latlon}")
                        self.send_body_velocity(0.0, 0.0, 0.0, disable_avoidance=True)
                        corridor_active = False
                time.sleep(0.04)

            # -----------------------------------------------------------------
            # 5. ASCEND TO 10m (1.0 m/s) & RUN BOUSTROPHEDON (LIDAR PRINTS OFF)
            # -----------------------------------------------------------------
            print(f"\n[PHASE 5] Ascending to {ALT_SURVEY:.1f}m altitude at {SPEED_TRANSITION_VZ:.1f} m/s (LiDAR Logging Silenced)...")
            self.transition_altitude(ALT_SURVEY, vz_speed=SPEED_TRANSITION_VZ)

            target_norm = str(self.target_qr_string).strip().lower() if self.target_qr_string else ""
            print(f"[PHASE 5] Active Target Pattern Filter: '{target_norm}'")

            planner = GeofenceBoustrophedonPlanner(
                global_fence_coords=self.preloaded_ground_fence,
                track_spacing_meters=TRACK_SPACING_M,
                margin_meters=FENCE_MARGIN_M
            )

            print("[PHASE 5] Pass 1: Calculating survey strictly bounded by geofence margin...")
            pass1_wps = planner.generate_forward_boustrophedon(
                drone_current_latlon=self.corridor_exit_latlon,
                home_latlon=(self.home_lat, self.home_lon)
            )
            print(f"[PHASE 5] Pass 1: Generated {len(pass1_wps)} waypoints at {SPEED_BOUS_MPS} m/s.")

            matched_qr_found = self.execute_survey_loop(pass1_wps, target_norm, SPEED_BOUS_MPS, pass_label="SURVEY PASS 1")

            if not matched_qr_found:
                print("\n" + "=" * 70)
                print("⚠ [PASS 1 COMPLETE: PATTERN NOT FOUND] Initiating Reverse Boustrophedon Rescan...")
                print(f"--> Reducing track spacing to {RETRY_SPACING_M}m and maintaining altitude {ALT_SURVEY_RETRY}m")
                print("=" * 70)

                with self.store.lock:
                    drone_pos_end_pass1 = (self.store.lat, self.store.lon)

                self.transition_altitude(ALT_SURVEY_RETRY, vz_speed=SPEED_TRANSITION_VZ)

                pass2_wps = planner.generate_reverse_boustrophedon(
                    drone_current_latlon=drone_pos_end_pass1,
                    reference_exit_latlon=self.corridor_exit_latlon,
                    reduced_spacing_meters=RETRY_SPACING_M
                )
                print(f"[PHASE 5] Pass 2: Generated {len(pass2_wps)} dense reverse waypoints at {SPEED_BOUS_RETRY} m/s.")

                matched_qr_found = self.execute_survey_loop(pass2_wps, target_norm, SPEED_BOUS_RETRY, pass_label="REVERSE RESCAN")

            # -----------------------------------------------------------------
            # 6. PAYLOAD DROP & BACKGROUND SERVO REVERSE DURING ALTITUDE CLIMB
            # -----------------------------------------------------------------
            if matched_qr_found:
                print(f"\n[PHASE 6] Strict centering over STN-verified QR pattern while descending to {ALT_PAYLOAD_DROP}m...")
                align_start = time.time()
                consecutive_centered_frames = 0
                altitude_reached = False
                
                smooth_vx = 0.0
                smooth_vy = 0.0
                alpha_qr = 0.15  
                frames_lost = 0

                while time.time() - align_start < 30.0:
                    det = self.pump_telemetry_and_vision("STRICT ALIGNING & DESCENDING", focus="ALL")
                    self.update_blue_banner_visibility_cache(det)
                    
                    err_alt = ALT_PAYLOAD_DROP - self.store.current_alt
                    if abs(err_alt) <= 0.25:
                        altitude_reached = True
                        vz = 0.0
                    else:
                        altitude_reached = False
                        vz_speed = 0.8
                        vz = -vz_speed if err_alt > 0 else vz_speed

                    target_valid = False

                    if det['qr']['found']:
                        qr_raw = det['qr']['data']
                        qr_data = str(qr_raw).strip().lower() if qr_raw is not None else ""
                        
                        # Since Phase 6 only triggers AFTER STN verified this exact QR code location,
                        # we track either the STN-verified label or the immediate bounding box right underneath us
                        if (qr_raw is not None and (not target_norm or target_norm in qr_data)) or (qr_raw is None and math.hypot(det['qr']['dx'], det['qr']['dy']) < 160):
                            target_valid = True
                            dx, dy = det['qr']['dx'], det['qr']['dy']
                            frames_lost = 0
                            
                            if abs(dx) < 10 and abs(dy) < 10:
                                consecutive_centered_frames += 1
                            else:
                                consecutive_centered_frames = 0

                            Kp = 0.008
                            raw_vx = -Kp * dy
                            raw_vy = Kp * dx
                            
                            dist = math.hypot(dx, dy)
                            if dist < 40.0:
                                brake_factor = max(0.15, dist / 40.0) 
                                raw_vx *= brake_factor
                                raw_vy *= brake_factor
                            
                            raw_vx = max(-QR_ALIGN_MAX_MPS, min(QR_ALIGN_MAX_MPS, raw_vx))
                            raw_vy = max(-QR_ALIGN_MAX_MPS, min(QR_ALIGN_MAX_MPS, raw_vy))
                            
                            smooth_vx = alpha_qr * raw_vx + (1.0 - alpha_qr) * smooth_vx
                            smooth_vy = alpha_qr * raw_vy + (1.0 - alpha_qr) * smooth_vy

                    if not target_valid:
                        consecutive_centered_frames = 0
                        frames_lost += 1
                        smooth_vx *= 0.85
                        smooth_vy *= 0.85
                        vz = 0.0

                    self.send_body_velocity(smooth_vx, smooth_vy, vz)

                    if altitude_reached and consecutive_centered_frames >= 5:
                        print(f"🎯 Drone STRICTLY CENTERED over QR pattern at {ALT_PAYLOAD_DROP}m drop altitude!")
                        self.send_body_velocity(0, 0, 0)
                        break
                    time.sleep(0.03)

                if self.store.current_alt > ALT_PAYLOAD_DROP + 0.3:
                    self.transition_altitude(ALT_PAYLOAD_DROP, vz_speed=SPEED_TRANSITION_VZ)

                print(f"[PAYLOAD] Actuating AUX1 Forward (PWM 1000) for {SERVO_FORWARD_TIME}s...")
                self.set_aux_servo_pwm(1000)
                t_fwd_start = time.time()
                while time.time() - t_fwd_start < SERVO_FORWARD_TIME:
                    elapsed = time.time() - t_fwd_start
                    self.send_body_velocity(0, 0, 0)
                    self.pump_telemetry_and_vision(f"PAYLOAD FORWARD: {SERVO_FORWARD_TIME - elapsed:.1f}s", focus="ALL")
                    time.sleep(0.04)

                print(f"[PAYLOAD] Servo Neutral (PWM 1500) for {SERVO_STOP_TIME}s...")
                self.set_aux_servo_pwm(1500)
                t_stop_start = time.time()
                while time.time() - t_stop_start < SERVO_STOP_TIME:
                    self.send_body_velocity(0, 0, 0)
                    self.pump_telemetry_and_vision("PAYLOAD NEUTRAL HOLD", focus="ALL")
                    time.sleep(0.04)

                print(f"[PAYLOAD] Initiating Servo Reverse (PWM 2000) in BACKGROUND while ascending to 10m...")
                
                def background_servo_reverse_task():
                    self.set_aux_servo_pwm(2000)
                    t_bg_rev = time.time()
                    while time.time() - t_bg_rev < SERVO_REVERSE_TIME:
                        time.sleep(0.1)
                    self.set_aux_servo_pwm(1500)
                    print("[PAYLOAD] Background servo reverse completed and reset to 1500.")

                bg_servo_thread = threading.Thread(target=background_servo_reverse_task, daemon=True)
                bg_servo_thread.start()

                while self.store.current_alt < ALT_SURVEY - 0.25:
                    det = self.pump_telemetry_and_vision("ASCENDING TO 10M | REVERSING SERVO IN BACKGROUND", focus="ALL")
                    self.update_blue_banner_visibility_cache(det)
                    self.send_body_velocity(0, 0, -SPEED_TRANSITION_VZ)
                    time.sleep(0.04)
                self.send_body_velocity(0, 0, 0)
            else:
                print("\n" + "!" * 70)
                print("⚠ [MISSION RESCUE] PATTERN NOT FOUND IN BOTH PASSES. Aborting drop to preserve payload!")
                print("!" * 70)

            if self.store.current_alt < ALT_SURVEY - 0.25:
                self.transition_altitude(ALT_SURVEY, vz_speed=SPEED_TRANSITION_VZ)

            # -----------------------------------------------------------------
            # 7. TRANSIT TO BLUE BANNER OR CORRIDOR EXIT
            # -----------------------------------------------------------------
            target_transit = self.detected_blue_banner_latlon if self.detected_blue_banner_latlon is not None else self.corridor_exit_latlon
            print(f"\n[PHASE 7] Transiting to Exit Blue Banner ({target_transit}) at {SPEED_TRANSIT_MPS} m/s...")

            smooth_vn, smooth_ve = 0.0, 0.0
            is_first_frame = True
            alpha = 0.15
            evade_direction = 0
            avoid_blend = 0.0
            transit_blue_frames = 0

            while True:
                det = self.pump_telemetry_and_vision("TRANSIT TO BLUE BANNER", focus="ALL")
                self.update_blue_banner_visibility_cache(det)

                if self.detected_blue_banner_latlon is not None:
                    target_transit = self.detected_blue_banner_latlon

                if det['banner']['found'] and det['banner']['color'] == "BLUE BANNER":
                    transit_blue_frames += 1
                else:
                    transit_blue_frames = 0
                
                avoid_state = det['red_zone']['state']
                red_cx = det['red_zone']['cx']

                with self.store.lock:
                    c_lat, c_lon = self.store.lat, self.store.lon
                dn = (target_transit[0] - c_lat) * 111320.0
                de = (target_transit[1] - c_lon) * (40075000.0 * math.cos(math.radians(c_lat)) / 360.0)
                dist = math.hypot(dn, de)

                if dist < 1.3 or (dist < 4.5 and transit_blue_frames >= 3):
                    self.send_local_velocity(0, 0, 0)
                    break

                un, ue = dn / dist, de / dist
                
                # --- PROACTIVE RED ZONE EVASION ---
                if avoid_state == "EVADE":
                    target_blend = 1.0
                    if evade_direction == 0:
                        evade_direction = -1 if red_cx < 320 else 1
                elif avoid_state == "EDGE_FOLLOW":
                    target_blend = 0.85
                    if evade_direction == 0:
                        evade_direction = -1 if red_cx < 320 else 1
                else:
                    target_blend = 0.0
                    evade_direction = 0

                if target_blend > avoid_blend:
                    avoid_blend += 0.60 * (target_blend - avoid_blend)
                else:
                    avoid_blend += 0.05 * (target_blend - avoid_blend)

                if evade_direction == -1:
                    evade_n, evade_e = -ue, un
                elif evade_direction == 1:
                    evade_n, evade_e = ue, -un
                else:
                    evade_n, evade_e = un, ue

                fwd_weight = max(0.0, 1.0 - avoid_blend)
                blend_n = un * fwd_weight + evade_n * avoid_blend
                blend_e = ue * fwd_weight + evade_e * avoid_blend
                
                b_mag = math.hypot(blend_n, blend_e)
                if b_mag > 0:
                    blend_n /= b_mag
                    blend_e /= b_mag

                vn = blend_n * SPEED_TRANSIT_MPS
                ve = blend_e * SPEED_TRANSIT_MPS

                if is_first_frame:
                    smooth_vn, smooth_ve = vn, ve
                    is_first_frame = False
                else:
                    smooth_vn = alpha * vn + (1.0 - alpha) * smooth_vn
                    smooth_ve = alpha * ve + (1.0 - alpha) * smooth_ve

                self.send_local_velocity(smooth_vn, smooth_ve, vz=0.0)
                time.sleep(0.04)

            # -----------------------------------------------------------------
            # 8. DETECT & DYNAMICALLY ALIGN BLUE EXIT BANNER HORIZONTALLY
            # -----------------------------------------------------------------
            print("\n[PHASE 8] Centering on BLUE EXIT BANNER at Altitude (10m)...")
            return_banner_aligned = False
            return_banner_seen = False
            consecutive_centered_return = 0
            banner_detect_frames_return = 0
            search_start_time = time.time()
            align_start_time_return = None

            smooth_vx_ret, smooth_vy_ret, smooth_yaw_ret = 0.0, 0.0, 0.0
            alpha_ret = 0.60

            while not return_banner_aligned:
                det = self.pump_telemetry_and_vision("SEARCHING / ALIGNING BLUE EXIT BANNER HORIZONTALLY", focus="ALL")
                self.log_lidar_diagnostics("PHASE 8 BLUE CENTERING")
                self.update_blue_banner_visibility_cache(det)

                is_blue_now = (det['banner']['found'] and det['banner']['color'] == "BLUE BANNER")
                if is_blue_now:
                    banner_detect_frames_return = min(5, banner_detect_frames_return + 1)
                else:
                    banner_detect_frames_return = max(0, banner_detect_frames_return - 1)

                if is_blue_now and banner_detect_frames_return >= 3:
                    return_banner_seen = True
                    if align_start_time_return is None:
                        align_start_time_return = time.time()
                        print("🎯 [BLUE BANNER DETECTED] Validated over frames. Aligning center & horizontal yaw...")

                    dx = det['banner']['dx']
                    dy = det['banner']['dy']
                    err_y = dy - BANNER_ALIGN_DY
                    yaw_err = self.compute_banner_yaw_error(det['frame'], det['banner']['bbox'], "BLUE BANNER")

                    target_vx = max(-0.35, min(0.35, -0.012 * err_y))
                    target_vy = max(-0.35, min(0.35, 0.012 * dx))
                    target_yaw_rate = max(-0.6, min(0.6, math.radians(yaw_err) * 1.5))

                    if abs(err_y) < 55: target_vx *= 0.5
                    if abs(dx) < 55: target_vy *= 0.5
                    if abs(yaw_err) < 12.0: target_yaw_rate *= 0.6

                    smooth_vx_ret = alpha_ret * target_vx + (1.0 - alpha_ret) * smooth_vx_ret
                    smooth_vy_ret = alpha_ret * target_vy + (1.0 - alpha_ret) * smooth_vy_ret
                    smooth_yaw_ret = alpha_ret * target_yaw_rate + (1.0 - alpha_ret) * smooth_yaw_ret

                    if abs(dx) < 25 and abs(err_y) < 25 and abs(yaw_err) < 6.0:
                        consecutive_centered_return += 1
                        self.send_body_velocity(0, 0, 0, yaw_rate=0.0)
                        if consecutive_centered_return >= 4:
                            print("🎯 [BLUE BANNER CENTERED] Drone perfectly aligned horizontally at 10m!")
                            with self.store.lock:
                                self.detected_blue_banner_latlon = (self.store.lat, self.store.lon)
                            print(f"📌 [BLUE BANNER SAVED] Return Blue Banner GPS anchor secured at: {self.detected_blue_banner_latlon}")
                            return_banner_aligned = True
                            break
                    else:
                        consecutive_centered_return = 0
                        self.send_body_velocity(smooth_vx_ret, smooth_vy_ret, 0.0, yaw_rate=smooth_yaw_ret)

                    if time.time() - align_start_time_return > 15.0:
                        self.send_body_velocity(0, 0, 0, yaw_rate=0.0)
                        with self.store.lock:
                            self.detected_blue_banner_latlon = (self.store.lat, self.store.lon)
                        print(f"📌 [BLUE BANNER SAVED] Return Blue Banner GPS anchor secured at: {self.detected_blue_banner_latlon}")
                        return_banner_aligned = True
                        break

                elif is_blue_now and not return_banner_seen:
                    self.send_body_velocity(0.0, 0.0, 0.0, yaw_rate=0.0)

                elif return_banner_seen:
                    consecutive_centered_return = 0
                    smooth_vx_ret *= 0.85
                    smooth_vy_ret *= 0.85
                    self.send_body_velocity(smooth_vx_ret, smooth_vy_ret, 0.0, yaw_rate=0.0)
                    if align_start_time_return and (time.time() - align_start_time_return > 15.0):
                        self.send_body_velocity(0, 0, 0, yaw_rate=0.0)
                        with self.store.lock:
                            self.detected_blue_banner_latlon = (self.store.lat, self.store.lon)
                        print(f"📌 [BLUE BANNER SAVED] Return Blue Banner GPS anchor secured at: {self.detected_blue_banner_latlon}")
                        return_banner_aligned = True
                        break
                else:
                    elapsed = time.time() - search_start_time
                    if elapsed > 15.0:
                        break
                        
                    if elapsed < 5.0:
                        self.send_body_velocity(vx=1.0, vy=-2.0, vz=0.0)
                    elif elapsed < 10.0:
                        self.send_body_velocity(vx=1.0, vy=2.0, vz=0.0)
                    else:
                        self.send_body_velocity(vx=1.0, vy=-2.0, vz=0.0)
                
                time.sleep(0.04)

            # Fallback ONLY if blue banner was NEVER seen anywhere
            if not return_banner_aligned and not return_banner_seen:
                print("\n⚠ [SEARCH TIMEOUT] Blue Banner not found in 15s.")
                print(f"--> Initiating Full Geofence Boustrophedon Search towards Anchor at {SPEED_TRANSITION_VZ:.1f} m/s...")
                self.transition_altitude(ALT_SURVEY, vz_speed=SPEED_TRANSITION_VZ)

                with self.store.lock:
                    current_pos = (self.store.lat, self.store.lon)

                lats = [p[0] for p in self.preloaded_ground_fence]
                lons = [p[1] for p in self.preloaded_ground_fence]
                min_lat, max_lat = min(lats), max(lats)
                min_lon, max_lon = min(lons), max(lons)
                
                corners = [
                    (min_lat, min_lon),
                    (min_lat, max_lon),
                    (max_lat, min_lon),
                    (max_lat, max_lon)
                ]
                
                closest_corner = min(corners, key=lambda c: math.hypot(c[0] - current_pos[0], c[1] - current_pos[1]))
                opposite_corner = max(corners, key=lambda c: math.hypot(c[0] - closest_corner[0], c[1] - closest_corner[1]))

                print(f"[PHASE 8 FALLBACK] Target Grid strictly bounded by {FENCE_MARGIN_M}m inward margin.")
                
                fallback_wps = planner.generate_forward_boustrophedon(
                    drone_current_latlon=closest_corner,
                    home_latlon=opposite_corner
                )
                print(f"[PHASE 8 FALLBACK] Generated {len(fallback_wps)} sweep waypoints across the fence.")

                wp_queue = list(fallback_wps)
                smooth_vn, smooth_ve = 0.0, 0.0
                is_first_frame = True
                evade_direction = 0
                avoid_blend = 0.0
                banner_detect_frames_fb = 0
                consecutive_centered_fb = 0

                while len(wp_queue) > 0 and not return_banner_aligned:
                    wp_lat, wp_lon = wp_queue.pop(0)
                    while True:
                        det = self.pump_telemetry_and_vision(f"RETURN SWEEP ({SPEED_BOUS_MPS}m/s)", focus="ALL")
                        self.update_blue_banner_visibility_cache(det)
                        
                        is_blue_fb = (det['banner']['found'] and det['banner']['color'] == "BLUE BANNER")
                        if is_blue_fb:
                            banner_detect_frames_fb = min(5, banner_detect_frames_fb + 1)
                        else:
                            banner_detect_frames_fb = max(0, banner_detect_frames_fb - 1)

                        if is_blue_fb and banner_detect_frames_fb >= 3:
                            dx = det['banner']['dx']
                            dy = det['banner']['dy']
                            err_y = dy - BANNER_ALIGN_DY
                            yaw_err = self.compute_banner_yaw_error(det['frame'], det['banner']['bbox'], "BLUE BANNER")
                            active_yaw_rate = max(-0.5, min(0.5, math.radians(yaw_err) * 1.3))

                            if abs(dx) < 25 and abs(err_y) < 25 and abs(yaw_err) < 6.0:
                                consecutive_centered_fb += 1
                                self.send_body_velocity(0, 0, 0, yaw_rate=0.0)
                                if consecutive_centered_fb >= 4:
                                    print("✅ [BLUE BANNER ALIGNED] Centered at banner horizontally!")
                                    with self.store.lock:
                                        self.detected_blue_banner_latlon = (self.store.lat, self.store.lon)
                                    print(f"📌 [BLUE BANNER SAVED] Return Blue Banner GPS anchor secured at: {self.detected_blue_banner_latlon}")
                                    return_banner_aligned = True
                                    break
                            else:
                                consecutive_centered_fb = 0
                                vx = max(-0.35, min(0.35, -0.012 * err_y))
                                vy = max(-0.35, min(0.35, 0.012 * dx))
                                if abs(err_y) < 55: vx *= 0.5
                                if abs(dx) < 55: vy *= 0.5
                                if abs(yaw_err) < 12.0: active_yaw_rate *= 0.6
                                self.send_body_velocity(vx, vy, 0.0, yaw_rate=active_yaw_rate)
                            
                            if align_start_time_return is None:
                                align_start_time_return = time.time()
                            if time.time() - align_start_time_return > 15.0:
                                self.send_body_velocity(0, 0, 0, yaw_rate=0.0)
                                with self.store.lock:
                                    self.detected_blue_banner_latlon = (self.store.lat, self.store.lon)
                                print(f"📌 [BLUE BANNER SAVED] Return Blue Banner GPS anchor secured at: {self.detected_blue_banner_latlon}")
                                return_banner_aligned = True
                                break
                            time.sleep(0.04)
                            continue

                        avoid_state = det['red_zone']['state']
                        red_cx = det['red_zone']['cx']

                        with self.store.lock:
                            c_lat, c_lon = self.store.lat, self.store.lon
                        dn = (wp_lat - c_lat) * 111320.0
                        de = (wp_lon - c_lon) * (40075000.0 * math.cos(math.radians(c_lat)) / 360.0)
                        dist = math.hypot(dn, de)
                        if dist < 1.3:
                            break

                        un, ue = dn / dist, de / dist
                        
                        # --- PROACTIVE RED ZONE EVASION ---
                        if avoid_state == "EVADE":
                            target_blend = 1.0
                            if evade_direction == 0:
                                evade_direction = -1 if red_cx < 320 else 1
                        elif avoid_state == "EDGE_FOLLOW":
                            target_blend = 0.85
                            if evade_direction == 0:
                                evade_direction = -1 if red_cx < 320 else 1
                        else:
                            target_blend = 0.0
                            evade_direction = 0

                        if target_blend > avoid_blend:
                            avoid_blend += 0.60 * (target_blend - avoid_blend)
                        else:
                            avoid_blend += 0.05 * (target_blend - avoid_blend)

                        if evade_direction == -1:
                            evade_n, evade_e = -ue, un
                        elif evade_direction == 1:
                            evade_n, evade_e = ue, -un
                        else:
                            evade_n, evade_e = un, ue

                        fwd_weight = max(0.0, 1.0 - avoid_blend)
                        blend_n = un * fwd_weight + evade_n * avoid_blend
                        blend_e = ue * fwd_weight + evade_e * avoid_blend
                        
                        b_mag = math.hypot(blend_n, blend_e)
                        if b_mag > 0:
                            blend_n /= b_mag
                            blend_e /= b_mag

                        vn = blend_n * SPEED_BOUS_MPS
                        ve = blend_e * SPEED_BOUS_MPS

                        if is_first_frame:
                            smooth_vn, smooth_ve = vn, ve
                            is_first_frame = False
                        else:
                            smooth_vn = alpha * vn + (1.0 - alpha) * smooth_vn
                            smooth_ve = alpha * ve + (1.0 - alpha) * smooth_ve

                        self.send_local_velocity(smooth_vn, smooth_ve, vz=0.0)
                        time.sleep(0.04)

            # Centerline stabilization prior to return descent
            print("[PHASE 8] Stabilizing on corridor centerline axis via LiDAR...")
            self.align_in_corridor_center(duration_sec=2.0)

            # Descend strictly to 2m
            print(f"\n[PHASE 9A] Descending drone strictly to {ALT_CORRIDOR:.1f}m altitude at {SPEED_TRANSITION_VZ:.1f} m/s...")
            self.transition_altitude(ALT_CORRIDOR, vz_speed=SPEED_TRANSITION_VZ)

            # Re-lock centerline at corridor altitude
            self.align_in_corridor_center(duration_sec=1.5)

            # -----------------------------------------------------------------
            # 9B. TRAVERSE RETURN CORRIDOR (USING UPDATED LIDAR NAVIGATOR LOGIC)
            # -----------------------------------------------------------------
            print("[PHASE 9B] Traversing return corridor. Engaging LiDAR Corridor Navigator...")
            self.lidar_nav.reset_state()
            corridor_return_start = time.time()

            while time.time() - corridor_return_start < 35.0:
                sectors, timestamps = self.store.get_sectors_and_times()
                self.log_lidar_diagnostics("CORRIDOR RETURN")

                corridor_exit, reason = self.lidar_nav.check_corridor_exit(sectors, timestamps)

                if corridor_exit:
                    print(f"[RETURN CORRIDOR EXIT] {reason}. Stopping...")
                    self.send_body_velocity(0.0, 0.0, 0.0, disable_avoidance=True)
                    break
                else:
                    vx, vy, raw_yaw_rate, action = self.lidar_nav.compute_corridor_velocity(sectors, timestamps)
                    self.send_body_velocity(vx, vy, vz=0.0, yaw_rate=raw_yaw_rate, disable_avoidance=True)
                    self.pump_telemetry_and_vision(f"RETURN CORRIDOR: {action} (YAW {raw_yaw_rate:.2f})", focus="QR_RED")
                time.sleep(0.04)

            self.send_body_velocity(0.0, 0.0, 0.0, disable_avoidance=True)
            print("✅ Return corridor traversal complete.")

            # -----------------------------------------------------------------
            # 10. FLY TO PRECISE HOME COORDINATES -> RESTORE YAW -> LAND
            # -----------------------------------------------------------------
            print(f"\n[PHASE 10] Returning to Precise Home Spot ({self.home_lat:.7f}, {self.home_lon:.7f}) at {SPEED_HOME_MPS} m/s...")

            smooth_vn, smooth_ve = 0.0, 0.0
            is_first_frame = True
            alpha = 0.15
            evade_direction = 0
            avoid_blend = 0.0

            while True:
                det = self.pump_telemetry_and_vision("PRECISION APPROACH TO HOME", focus="QR_RED")
                avoid_state = det['red_zone']['state']
                red_cx = det['red_zone']['cx']

                with self.store.lock:
                    c_lat, c_lon = self.store.lat, self.store.lon
                dn = (self.home_lat - c_lat) * 111320.0
                de = (self.home_lon - c_lon) * (40075000.0 * math.cos(math.radians(c_lat)) / 360.0)
                dist_to_home = math.hypot(dn, de)

                if dist_to_home < 0.35:
                    self.send_local_velocity(0, 0, 0)
                    print(f"🎯 [PRECISION LOCK] Reached exact takeoff point (Error: {dist_to_home*100:.1f} cm)!")
                    break

                un, ue = dn / dist_to_home, de / dist_to_home
                approach_speed = max(0.25, min(SPEED_HOME_MPS, dist_to_home * 0.85))
                
                # --- PROACTIVE RED ZONE EVASION ---
                if avoid_state == "EVADE":
                    target_blend = 1.0
                    if evade_direction == 0:
                        evade_direction = -1 if red_cx < 320 else 1
                elif avoid_state == "EDGE_FOLLOW":
                    target_blend = 0.85
                    if evade_direction == 0:
                        evade_direction = -1 if red_cx < 320 else 1
                else:
                    target_blend = 0.0
                    evade_direction = 0

                if target_blend > avoid_blend:
                    avoid_blend += 0.60 * (target_blend - avoid_blend)
                else:
                    avoid_blend += 0.05 * (target_blend - avoid_blend)

                if evade_direction == -1:
                    evade_n, evade_e = -ue, un
                elif evade_direction == 1:
                    evade_n, evade_e = ue, -un
                else:
                    evade_n, evade_e = un, ue

                fwd_weight = max(0.0, 1.0 - avoid_blend)
                blend_n = un * fwd_weight + evade_n * avoid_blend
                blend_e = ue * fwd_weight + evade_e * avoid_blend
                
                b_mag = math.hypot(blend_n, blend_e)
                if b_mag > 0:
                    blend_n /= b_mag
                    blend_e /= b_mag

                vn = blend_n * approach_speed
                ve = blend_e * approach_speed

                if is_first_frame:
                    smooth_vn, smooth_ve = vn, ve
                    is_first_frame = False
                else:
                    smooth_vn = alpha * vn + (1.0 - alpha) * smooth_vn
                    smooth_ve = alpha * ve + (1.0 - alpha) * smooth_ve

                self.send_local_velocity(smooth_vn, smooth_ve, vz=0.0)
                time.sleep(0.04)

            print(f"🧭 [PHASE 10] Aligning drone to original takeoff heading ({self.init_ground_heading:.1f}°)...")
            self.send_local_velocity(0, 0, 0)
            self.set_target_yaw(self.init_ground_heading, yaw_speed_degs=45.0)
            t_settle = time.time()
            while time.time() - t_settle < 2.5:
                self.pump_telemetry_and_vision("YAW ALIGN TO TAKEOFF HEADING", focus="QR_RED")
                time.sleep(0.04)

            print("[PHASE 10] Initiating LAND mode on exact home point...")
            land_mode_id = self.master.mode_mapping()["LAND"]
            self.master.mav.set_mode_send(
                self.master.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                land_mode_id
            )

            while True:
                self.pump_telemetry_and_vision("PRECISION TOUCHDOWN ON HOME SPOT...", focus="QR_RED")
                with self.store.lock:
                    armed_state = self.store.is_armed
                if not armed_state:
                    print("\n🏁 [MISSION COMPLETE] Drone precision-landed and disarmed successfully.")
                    break
                time.sleep(0.05)

        except (KeyboardInterrupt, Exception) as e:
            print(f"\n[INTERRUPT DETECTED] Reason: {e}")
            self.trigger_emergency_rtl()

        finally:
            self.vision.cleanup()
            cv2.destroyAllWindows()


if __name__ == "__main__":
    MissionExecutive().run()