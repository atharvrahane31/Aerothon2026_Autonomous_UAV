#!/usr/bin/env python3

# ============================================================
# STEPS:
# 1. Arm the drone.
# 2. Takeoff to 4m altitude.
# 3. If takeoff fails within 10s, disarm the drone.
# 4. Record the takeoff point as the circle's center.
# 5. Move to the circle's perimeter (4m away from center).
# 6. Trace a smooth circle (Radius 4m) around the center at medium speed.
# 7. Return to the center takeoff point.
# 8. Land exactly where it started.
# ============================================================

import time
import sys
import math

from pymavlink import mavutil

# ============================================================
# FLIGHT CONFIGURATION
# ============================================================

CONNECTION_STRING = 'udpin:127.0.0.1:14560'

# Updated to 4 meters for both Altitude and Radius
TARGET_ALTITUDE_M = 4.0
ALT_REACHED_THRESHOLD_M = 3.75
CIRCLE_RADIUS_M = 4.0

# Medium speed parameters (in cm/s)
SPEED_XY_CMS = 100.0  # 1 m/s
CIRCLE_DURATION_S = 30.0 # Time to complete one full circle (Circumference ~25.1m / 1m/s = ~25s, padded to 30s for smoothness)

SETPOINT_RATE_HZ = 10.0
TAKEOFF_TIMEOUT_S = 10.0
LAND_TIMEOUT_S = 45.0

# ============================================================
# SAFETY, GPS, & MODES
# ============================================================

def wait_for_safety_and_gps(master):
    print("\n[-->] Running Pre-Arm Safety and GPS Checks...")
    gps_ok = False
    prearm_ok = False
    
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
                    hdop = msg.eph / 100.0
                    print(f"\n✅ GPS Lock acquired! (Fix: {msg.fix_type}, Sats: {msg.satellites_visible}, HDOP: {hdop:.2f}m)")
                    gps_ok = True
            else:
                gps_ok = False

        if msg_type == 'SYS_STATUS':
            is_ready = (msg.onboard_control_sensors_health & PREARM_FLAG) == PREARM_FLAG
            if is_ready:
                if not prearm_ok:
                    print("\n✅ FCU Pre-Arm safety checks passing.")
                    prearm_ok = True
            else:
                prearm_ok = False
                
        if time.time() - start_time > 10.0:
            status_gps = "OK" if gps_ok else "WAITING"
            status_arm = "OK" if prearm_ok else "WAITING"
            print(f"\n[Status] GPS: {status_gps} | Pre-Arm Checks: {status_arm}")
            start_time = time.time()
            
    return True

def set_mode(master, mode_name):
    print(f"\n[-->] Changing mode to {mode_name}...")
    mode_mapping = master.mode_mapping()
    mode_id = mode_mapping.get(mode_name)
    if mode_id is None:
        return False
        
    master.set_mode(mode_id)
    start = time.time()
    while time.time() - start < 5.0:
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if msg and mavutil.mode_string_v10(msg) == mode_name:
            print(f"✅ Mode changed to {mode_name}")
            return True
    return False

def set_medium_speed(master):
    print(f"\n[-->] Setting flight speeds to Medium ({SPEED_XY_CMS/100} m/s)...")
    master.mav.param_set_send(master.target_system, master.target_component, b"WPNAV_SPEED_UP", 200.0, 0)
    master.mav.param_set_send(master.target_system, master.target_component, b"WPNAV_SPEED_DN", 150.0, 0)
    master.mav.param_set_send(master.target_system, master.target_component, b"WPNAV_SPEED", SPEED_XY_CMS, 0)
    time.sleep(1)

# ============================================================
# COMMANDS & NAVIGATION
# ============================================================

def arm_drone(master):
    print("\n[-->] Sending ARM command...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
    
    start = time.time()
    while time.time() - start < 5.0:
        ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=1.0)
        if ack and ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("✅ Drone ARMED successfully!")
                return True
    return False

def disarm_drone(master):
    print("\n[-->] Sending DISARM command...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0)
    return True

def command_takeoff(master, target_altitude):
    print(f"\n[-->] Commanding takeoff to {target_altitude:.1f} meters...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, target_altitude)

def command_land(master):
    print("\n[-->] Commanding LAND (straight down)...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)

def get_local_position(master):
    msg = master.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=5.0)
    if msg is None:
        return None
    return (msg.x, msg.y, msg.z)

def send_position_target(master, x, y, z):
    type_mask = 0b110111111000 # Mask to ignore velocity/accel/yaw, strictly position
    master.mav.set_position_target_local_ned_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        type_mask, x, y, z, 0, 0, 0, 0, 0, 0, 0, 0)

def goto_position(master, target_x, target_y, target_z, duration_s):
    dt = 1.0 / SETPOINT_RATE_HZ
    start_time = time.time()
    while time.time() - start_time < duration_s:
        send_position_target(master, target_x, target_y, target_z)
        time.sleep(dt)

def trace_circle(master, center_x, center_y, target_z, radius, duration_s):
    print(f"\n[-->] Moving to circle perimeter (Radius: {radius}m)...")
    
    # Generate 36 points (every 10 degrees)
    num_points = 36
    time_per_segment = duration_s / num_points
    
    # Move to the first point of the circle (Angle 0)
    start_x = center_x + radius * math.cos(0)
    start_y = center_y + radius * math.sin(0)
    goto_position(master, start_x, start_y, target_z, duration_s=8.0) # 8 secs to get to perimeter
    
    print("\n[-->] Tracing circle...")
    for i in range(1, num_points + 1):
        theta = (i / float(num_points)) * 2.0 * math.pi
        target_x = center_x + radius * math.cos(theta)
        target_y = center_y + radius * math.sin(theta)
        
        goto_position(master, target_x, target_y, target_z, time_per_segment)
        
        if i % 9 == 0:
            print(f"  Passed {int(math.degrees(theta))} degrees...")

# ============================================================
# MAIN EXECUTOR
# ============================================================

def main():
    print(f"Connecting to local Router on {CONNECTION_STRING}...")
    master = mavutil.mavlink_connection(CONNECTION_STRING)
    master.wait_heartbeat(timeout=2.0)
    
    if not wait_for_safety_and_gps(master): return

    input("\n>>> Type Enter to ARM the drone: ")
    if not set_mode(master, "GUIDED"): return
    set_medium_speed(master)
    
    if not arm_drone(master): return
    input(f"\n>>> Type Enter to TAKEOFF ({TARGET_ALTITUDE_M}m): ")

    # Record Center Point
    home_pos = get_local_position(master)
    takeoff_x, takeoff_y = home_pos[0], home_pos[1]
    print(f"📍 Center position recorded at X: {takeoff_x:.2f}, Y: {takeoff_y:.2f}")

    command_takeoff(master, TARGET_ALTITUDE_M)
    
    # Monitor Altitude
    start_time = time.time()
    target_reached = False
    while time.time() - start_time < TAKEOFF_TIMEOUT_S:
        msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=False)
        if msg:
            alt = msg.relative_alt / 1000.0
            print(f"Current Altitude: {alt:.2f} m", end="\r")
            if alt >= ALT_REACHED_THRESHOLD_M:
                target_reached = True
                print(f"\n✅ Reached {TARGET_ALTITUDE_M}m!")
                break
        time.sleep(0.05)

    if not target_reached:
        print("\n[!] Takeoff failed (Likely testing without propellers).")
        disarm_drone(master)
        return
        
    airborne_pos = get_local_position(master)
    target_z_ned = airborne_pos[2] 
    
    print("\n========================================")
    print("       INITIATING CIRCLE MISSION")
    print("========================================")
    
    trace_circle(master, takeoff_x, takeoff_y, target_z_ned, CIRCLE_RADIUS_M, CIRCLE_DURATION_S)
    
    print("\n[-->] Returning to Center Point...")
    goto_position(master, takeoff_x, takeoff_y, target_z_ned, duration_s=8.0)

    print("\n========================================")
    print("       INITIATING LANDING")
    print("========================================")
    command_land(master)

    start = time.time()
    while time.time() - start < LAND_TIMEOUT_S:
        msg = master.recv_match(type="HEARTBEAT", blocking=False)
        if msg and not bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            print("\n✅ Touchdown confirmed. Drone has AUTO-DISARMED.")
            break
        time.sleep(0.05)
        
    print("\n✅ MISSION COMPLETE")

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n\n[!] PROGRAM INTERRUPTED BY USER!")
        master = mavutil.mavlink_connection(CONNECTION_STRING)
        master.mav.command_long_send(master.target_system, master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)
        print("✅ Emergency LAND commanded.")