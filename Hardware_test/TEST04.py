#!/usr/bin/env python3

import time
import sys
import math
from pymavlink import mavutil

# Global variable to hold our camera module later
qr_module = None

# ============================================================
# 🔗 EXTERNAL VISION SCRIPT HELPERS
# ============================================================

def is_qr_detected():
    """Checks if a QR code is visible in the camera frame."""
    if qr_module:
        if hasattr(qr_module, 'is_qr_in_view'):
            return qr_module.is_qr_in_view()
        elif hasattr(qr_module, 'is_qr_detected'):
            return qr_module.is_qr_detected()
    return False

def decode_qr():
    """Returns decoded text string if read, otherwise None."""
    if qr_module and hasattr(qr_module, 'decode_qr'):
        return qr_module.decode_qr()
    return None

def stop_camera():
    """Attempts to cleanly shut down the camera script/module."""
    if qr_module:
        print("[-->] Stopping camera module...")
        if hasattr(qr_module, 'quit'):
            qr_module.quit()
        elif hasattr(qr_module, 'stop'):
            qr_module.stop()
        elif hasattr(qr_module, 'release'):
            qr_module.release()
        elif hasattr(qr_module, 'close'):
            qr_module.close()
        elif hasattr(qr_module, 'cleanup'):
            qr_module.cleanup()
        print("✅ Camera script terminated successfully.")

# ============================================================
# FLIGHT CONFIGURATION
# ============================================================

CONNECTION_STRING = 'udpin:127.0.0.1:14560'

TAKEOFF_ALT_M = 3.5
HOVER_ALT_M = 2.0
ALT_THRESHOLD_M = 0.2  # 20cm threshold for altitude checks

FORWARD_VELOCITY_MS = 0.5  # 50 cm/s
STEP_FORWARD_M = 1.0       # Distance to move after reading QR

SETPOINT_RATE_HZ = 10.0
LAND_TIMEOUT_S = 60.0

# ============================================================
# SAFETY & GPS CHECKS
# ============================================================

def wait_for_safety_and_gps(master):
    print("\n[-->] Running Pre-Arm Safety and GPS Checks...")
    gps_ok, prearm_ok = False, False
    
    try:
        PREARM_FLAG = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
    except AttributeError:
        PREARM_FLAG = 4194304 
        
    start_time = time.time()

    while not (gps_ok and prearm_ok):
        msg = master.recv_match(type=['GPS_RAW_INT', 'SYS_STATUS'], blocking=True, timeout=1.0)
        if not msg:
            continue
            
        msg_type = msg.get_type()

        if msg_type == 'GPS_RAW_INT':
            if msg.fix_type >= 3:
                if not gps_ok:
                    print(f"\n✅ GPS Lock acquired! (Fix: {msg.fix_type})")
                    gps_ok = True
            else:
                gps_ok = False

        if msg_type == 'SYS_STATUS':
            is_ready = (msg.onboard_control_sensors_health & PREARM_FLAG) == PREARM_FLAG
            if is_ready:
                if not prearm_ok:
                    print("✅ FCU Pre-Arm safety checks passing.")
                    prearm_ok = True
            else:
                prearm_ok = False
                
    print("\n✅ All safety checks passed. Ready to proceed.")
    return True

# ============================================================
# FLIGHT CONTROL FUNCTIONS
# ============================================================

def set_mode(master, mode_name):
    print(f"\n[-->] Changing mode to {mode_name}...")
    mode_id = master.mode_mapping()[mode_name]
    master.set_mode(mode_id)
    
    start = time.time()
    while time.time() - start < 5.0:
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if msg and mavutil.mode_string_v10(msg) == mode_name:
            print(f"✅ Mode changed to {mode_name}")
            return True
    return False

def arm_drone(master):
    print("\n[-->] Sending ARM command...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
    
    start = time.time()
    while time.time() - start < 5.0:
        ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=1.0)
        if ack and ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            if ack.result == 0:
                print("✅ Drone ARMED successfully!")
                return True
    return False

def command_takeoff(master, target_altitude):
    print(f"\n[-->] Commanding takeoff to {target_altitude:.1f}m...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, target_altitude)

def command_land(master):
    print("\n[-->] Commanding LAND...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)

def force_disarm(master):
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 21196, 0, 0, 0, 0, 0)

# ============================================================
# GUIDED POSITION & VELOCITY SETPOINTS
# ============================================================

def get_local_position(master):
    msg = master.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=2.0)
    if msg:
        return (msg.x, msg.y, msg.z)
    return None

def send_velocity_target(master, vx, vy, vz):
    type_mask = (
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
    )
    master.mav.set_position_target_local_ned_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        type_mask, 0, 0, 0, vx, vy, vz, 0, 0, 0, 0, 0)

def send_position_target(master, x, y, z):
    type_mask = (
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
        mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
    )
    master.mav.set_position_target_local_ned_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        type_mask, x, y, z, 0, 0, 0, 0, 0, 0, 0, 0)

# ============================================================
# MONITORS
# ============================================================

def wait_for_altitude(master, target_alt_m, timeout=20.0):
    start = time.time()
    while time.time() - start < timeout:
        msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=False)
        if msg:
            current_alt = msg.relative_alt / 1000.0
            if abs(current_alt - target_alt_m) <= ALT_THRESHOLD_M:
                print(f"✅ Reached target altitude of {target_alt_m}m")
                return True
        time.sleep(0.1)
    return False

def wait_for_disarm(master, timeout):
    print(f"\n[-->] Waiting up to {timeout:.0f}s for auto-disarm...")
    start = time.time()
    while time.time() - start < timeout:
        msg = master.recv_match(type="HEARTBEAT", blocking=False)
        if msg:
            is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if not is_armed:
                print("✅ Touchdown confirmed. Drone AUTO-DISARMED.")
                return True
        time.sleep(0.1)
    return False

# ============================================================
# MAIN SEQUENCE
# ============================================================

def main():
    global qr_module  # Allow us to modify the global variable

    print(f"Connecting to {CONNECTION_STRING}...")
    master = mavutil.mavlink_connection(CONNECTION_STRING)
    master.wait_heartbeat()
    print("⚡ Connected!")

    # 1. Safety Checks
    if not wait_for_safety_and_gps(master):
        return

    if not set_mode(master, "GUIDED"):
        return

    # 2. Arm & Takeoff to 4m
    if not arm_drone(master):
        return
    command_takeoff(master, TAKEOFF_ALT_M)
    wait_for_altitude(master, TAKEOFF_ALT_M)

    # ------------------------------------------------------------
    # 3. INITIALIZE CAMERA SCRIPT ONLY AFTER TAKEOFF
    # ------------------------------------------------------------
    print("\n[-->] Airborne! Initializing camera and QR script (TEST04_img)...")
    try:
        import TEST04_img
        qr_module = TEST04_img
        print("✅ Camera module loaded successfully.")
    except ImportError:
        print("\n❌ ERROR: 'TEST04_img.py' not found! Aborting mission.")
        command_land(master)
        return

    # Give the camera hardware a brief moment to warm up
    time.sleep(1.0) 

    # 4. Move Forward at 50cm/s until QR detected by TEST04_img
    print(f"\n[-->] Scanning: Moving forward at {FORWARD_VELOCITY_MS} m/s...")
    dt = 1.0 / SETPOINT_RATE_HZ
    
    while True:
        # Send Velocity Target: X is Forward (North in local frame)
        send_velocity_target(master, vx=FORWARD_VELOCITY_MS, vy=0.0, vz=0.0)
        
        # Check module
        if is_qr_detected():
            print("\n🎯 QR Code detected in camera! Stopping forward movement.")
            break
            
        time.sleep(dt)

    # 5. Hover there until QR read success
    print("[-->] Holding position to decode QR data...")
    pos = get_local_position(master)
    if not pos:
        print("❌ Lost position context. Initiating emergency land.")
        command_land(master)
        return
        
    hover_x, hover_y = pos[0], pos[1]
    qr_data = None
    
    while not qr_data:
        # Maintain hover at 4m (NED altitude is negative)
        send_position_target(master, hover_x, hover_y, -TAKEOFF_ALT_M)
        
        # Read from TEST04_img
        qr_data = decode_qr()
        time.sleep(dt)

    print(f"\n✅ QR Read Success! Payload: '{qr_data}'")
    
    # === NEW: Quit the camera script once QR is read ===
    stop_camera()

    # 6. Descend and hover at 2m
    print(f"\n[-->] Descending to {HOVER_ALT_M}m...")
    while True:
        send_position_target(master, hover_x, hover_y, -HOVER_ALT_M)
        
        msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=False)
        if msg:
            current_alt = msg.relative_alt / 1000.0
            if abs(current_alt - HOVER_ALT_M) <= ALT_THRESHOLD_M:
                print(f"✅ Stabilized at {HOVER_ALT_M}m hover.")
                break
        time.sleep(dt)

    # 7. Move forward 1m
    print(f"\n[-->] Stepping forward {STEP_FORWARD_M}m...")
    target_x = hover_x + STEP_FORWARD_M
    
    move_start = time.time()
    while time.time() - move_start < 5.0:
        send_position_target(master, target_x, hover_y, -HOVER_ALT_M)
        time.sleep(dt)

    # 8. Land & Disarm
    command_land(master)
    if not wait_for_disarm(master, LAND_TIMEOUT_S):
        print("⚠️ Force disarming...")
        force_disarm(master)

    print("\n✅ SEQUENCE COMPLETE.")

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n[!] INTERRUPTED! Attempting Emergency Land...")
        conn = mavutil.mavlink_connection(CONNECTION_STRING)
        conn.mav.command_long_send(
            conn.target_system, conn.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)