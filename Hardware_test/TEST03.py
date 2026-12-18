#!/usr/bin/env python3

# ============================================================
# STEPS:
# 1. Arm the drone.
# 2. Takeoff to 5m.
# 3. Print the GPS location (Latitude, Longitude) after reaching 5m.
# 4. Move in a square boundary (Forward 5m, Right 5m, Backward 5m, Left 5m to original position).
# 5. Land at the takeoff position.
# 6. If takeoff fails within 10s, disarm the drone (useful for testing without props).
# ============================================================

import time
import sys
import math

from pymavlink import mavutil

# ============================================================
# FLIGHT CONFIGURATION
# ============================================================

CONNECTION_STRING = 'udpin:127.0.0.1:14560'

TARGET_ALTITUDE_M = 5.0
ALT_REACHED_THRESHOLD_M = 4.75

SQUARE_SIDE_M = 5.0

SETPOINT_RATE_HZ = 10.0
TAKEOFF_TIMEOUT_S = 10.0  # 10s timeout for prop-less testing
LAND_TIMEOUT_S = 45.0

# ============================================================
# SAFETY & GPS CHECKS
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
            print(".", end="", flush=True)
            continue
            
        msg_type = msg.get_type()

        if msg_type == 'GPS_RAW_INT':
            if msg.fix_type >= 3:
                if not gps_ok:
                    hdop = msg.eph / 100.0
                    print(f"\n✅ GPS Lock acquired! (Fix: {msg.fix_type}, Sats: {msg.satellites_visible}, HDOP: {hdop:.2f}m)")
                    gps_ok = True
            else:
                if gps_ok:
                    print(f"\n⚠️ GPS Lock lost! (Fix dropped to {msg.fix_type})")
                gps_ok = False

        if msg_type == 'SYS_STATUS':
            is_ready = (msg.onboard_control_sensors_health & PREARM_FLAG) == PREARM_FLAG
            if is_ready:
                if not prearm_ok:
                    print("\n✅ FCU Pre-Arm safety checks passing.")
                    prearm_ok = True
            else:
                if prearm_ok:
                    print("\n⚠️ FCU Pre-Arm checks failing. Waiting...")
                prearm_ok = False
                
        if time.time() - start_time > 10.0:
            status_gps = "OK" if gps_ok else "WAITING"
            status_arm = "OK" if prearm_ok else "WAITING"
            print(f"\n[Status] GPS: {status_gps} | Pre-Arm Checks: {status_arm}")
            start_time = time.time()
            
    print("\n========================================")
    print(" ✅ DRONE IS FULLY READY TO ARM")
    print("========================================")
    return True

# ============================================================
# MODE & SPEEDS
# ============================================================

def set_mode(master, mode_name):
    print(f"\n[-->] Changing mode to {mode_name}...")
    mode_mapping = master.mode_mapping()
    
    if mode_mapping is None or mode_name not in mode_mapping:
        print(f"❌ Unknown mode: {mode_name}")
        return False
        
    mode_id = mode_mapping[mode_name]
    master.set_mode(mode_id)
    
    start = time.time()
    while time.time() - start < 5.0:
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if msg and mavutil.mode_string_v10(msg) == mode_name:
            print(f"✅ Mode changed to {mode_name}")
            return True
            
    print(f"⚠️ Mode change to {mode_name} was rejected.")
    return False

def set_standard_speeds(master):
    print("\n[-->] Setting flight speeds to 1 m/s...")
    master.mav.param_set_send(master.target_system, master.target_component, b"WPNAV_SPEED_UP", 100.0, 0)
    master.mav.param_set_send(master.target_system, master.target_component, b"WPNAV_SPEED_DN", 100.0, 0)
    master.mav.param_set_send(master.target_system, master.target_component, b"WPNAV_SPEED", 100.0, 0)
    time.sleep(1)

# ============================================================
# ARM & DISARM
# ============================================================

def arm_drone(master):
    print("\n[-->] Sending ARM command...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 1, 0, 0, 0, 0, 0, 0
    )
    
    start = time.time()
    while time.time() - start < 5.0:
        ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=1.0)
        if ack and ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("✅ Drone ARMED successfully!")
                return True
            print(f"❌ ARM command rejected by flight controller. Code: {ack.result}")
            return False
            
    print("❌ ARM ACK timeout.")
    return False

def disarm_drone(master):
    print("\n[-->] Sending DISARM command...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 0, 0, 0, 0, 0, 0, 0
    )
    
    start = time.time()
    while time.time() - start < 5.0:
        ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=1.0)
        if ack and ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print("✅ Drone DISARMED successfully!")
                return True
    return False

# ============================================================
# FLIGHT COMMANDS
# ============================================================

def command_takeoff(master, target_altitude):
    print(f"\n[-->] Commanding takeoff to {target_altitude:.1f} meters...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0, 0, 0, 0, 0, 0, 0, target_altitude
    )

def command_land(master):
    print("\n[-->] Commanding LAND (straight down)...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND,
        0, 0, 0, 0, 0, 0, 0, 0
    )

def print_gps_location(master):
    print("\n[-->] Fetching current GPS Coordinates...")
    msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=3.0)
    if msg:
        lat = msg.lat / 1e7
        lon = msg.lon / 1e7
        alt = msg.relative_alt / 1000.0
        print("========================================")
        print(f" 📍 GPS LOCATION REACHED")
        print(f"    Latitude : {lat}")
        print(f"    Longitude: {lon}")
        print(f"    Altitude : {alt}m")
        print("========================================")
    else:
        print("⚠️ Could not retrieve GPS location within timeout.")

# ============================================================
# LOCAL POSITION & GUIDED SETPOINTS
# ============================================================

def get_local_position(master, timeout=5.0):
    msg = master.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=timeout)
    if msg is None:
        return None
    return (msg.x, msg.y, msg.z)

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
        type_mask, x, y, z, 0, 0, 0, 0, 0, 0, 0, 0
    )

def goto_position(master, target_x, target_y, target_z, duration_s):
    """Holds a position setpoint for a given duration to allow the drone to fly there."""
    dt = 1.0 / SETPOINT_RATE_HZ
    start_time = time.time()
    
    while time.time() - start_time < duration_s:
        send_position_target(master, target_x, target_y, target_z)
        time.sleep(dt)

# ============================================================
# MONITORS
# ============================================================

def wait_for_takeoff(master, target_altitude, threshold, timeout):
    print(f"\n[-->] Monitoring altitude (Target: {target_altitude:.1f}m)...")
    start_time = time.time()
    
    while (time.time() - start_time < timeout):
        msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=False)
        if msg:
            current_alt_m = msg.relative_alt / 1000.0
            print(f"Current Altitude: {current_alt_m:.2f} m", end="\r")
            
            if current_alt_m >= threshold:
                print(f"\n✅ Target altitude of {target_altitude:.1f}m reached!")
                return True
        time.sleep(0.05)
        
    print(f"\n⏰ Timeout! Failed to reach {target_altitude:.1f}m within {timeout} seconds.")
    return False

def wait_for_disarm(master, timeout):
    print(f"\n[-->] Waiting up to {timeout:.0f} seconds for auto-disarm...")
    start = time.time()
    while (time.time() - start < timeout):
        msg = master.recv_match(type="HEARTBEAT", blocking=False)
        if msg:
            is_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if not is_armed:
                print("\n✅ Touchdown confirmed. Drone has AUTO-DISARMED.")
                return True
        time.sleep(0.05)
    return False

# ============================================================
# MAIN EXECUTOR
# ============================================================

def main():
    print(f"Connecting to local Router on {CONNECTION_STRING}...")
    master = mavutil.mavlink_connection(CONNECTION_STRING)
    
    master.wait_heartbeat(timeout=2.0)
    print(f"⚡ Connected! System ID: {master.target_system}")
    
    if not wait_for_safety_and_gps(master):
        return

    while True:
        user_input = input("\n>>> Type '1' and press Enter to ARM the drone: ").strip()
        if user_input == '1':
            break

    if not set_mode(master, "GUIDED"):
        return
    time.sleep(1)
    set_standard_speeds(master)

    # 1. Arm Drone
    if not arm_drone(master):
        return

    while True:
        user_input = input(f"\n>>> Type '2' and press Enter to TAKEOFF ({TARGET_ALTITUDE_M}m): ").strip()
        if user_input == '2':
            break

    # Record exact Home Position
    home_pos = get_local_position(master)
    if not home_pos:
        print("❌ Failed to read home position. Aborting.")
        return
        
    takeoff_x, takeoff_y = home_pos[0], home_pos[1]
    print(f"📍 Home position recorded at X: {takeoff_x:.2f}, Y: {takeoff_y:.2f}")

    # 2. Command Takeoff
    command_takeoff(master, TARGET_ALTITUDE_M)
    
    # Check if takeoff succeeded within timeout
    target_reached = wait_for_takeoff(master, TARGET_ALTITUDE_M, ALT_REACHED_THRESHOLD_M, TAKEOFF_TIMEOUT_S)

    if not target_reached:
        print("\n[!] Takeoff failed (Likely testing without propellers).")
        # 6. Disarm if takeoff failed
        disarm_drone(master)
        print("✅ Mission aborted safely.")
        return
        
    airborne_pos = get_local_position(master)
    target_z_ned = airborne_pos[2] 
    
    # 3. Print GPS Location after reaching altitude
    print_gps_location(master)
    
    print("\n========================================")
    print("       INITIATING SQUARE MISSION")
    print("========================================")
    
    # 4. Move in a 5x5m Square relative to Local NED (North-East-Down)
    # Forward (+X), Right (+Y), Backward (-X relative to forward), Left (-Y relative to right)
    
    print(f"\n[-->] Moving Forward {SQUARE_SIDE_M}m...")
    pos1_x = takeoff_x + SQUARE_SIDE_M
    pos1_y = takeoff_y
    goto_position(master, pos1_x, pos1_y, target_z_ned, duration_s=10.0)

    print(f"\n[-->] Moving Right {SQUARE_SIDE_M}m...")
    pos2_x = pos1_x
    pos2_y = takeoff_y + SQUARE_SIDE_M
    goto_position(master, pos2_x, pos2_y, target_z_ned, duration_s=10.0)

    print(f"\n[-->] Moving Backward {SQUARE_SIDE_M}m (Again Right)...")
    pos3_x = takeoff_x
    pos3_y = pos2_y
    goto_position(master, pos3_x, pos3_y, target_z_ned, duration_s=10.0)

    print(f"\n[-->] Moving Left {SQUARE_SIDE_M}m (Return to Origin)...")
    goto_position(master, takeoff_x, takeoff_y, target_z_ned, duration_s=10.0)

    print("\n✅ Square mission complete. Drone is above original takeoff position.")

    # 5. Land at original position
    print("\n========================================")
    print("       INITIATING LANDING")
    print("========================================")
    command_land(master)

    wait_for_disarm(master, LAND_TIMEOUT_S)
    print("\n✅ MISSION COMPLETE")

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n\n[!] PROGRAM INTERRUPTED BY USER!")
        print("[!] Attempting emergency LAND...")
        try:
            emergency_conn = mavutil.mavlink_connection(CONNECTION_STRING)
            emergency_conn.mav.command_long_send(
                emergency_conn.target_system, emergency_conn.target_component,
                mavutil.mavlink.MAV_CMD_NAV_LAND,
                0, 0, 0, 0, 0, 0, 0, 0
            )
            print("✅ Emergency LAND command sent successfully.")
        except Exception as e:
            print(f"❌ Could not send emergency LAND: {e}")