#!/usr/bin/env python3

# ============================================================
# STEPS:
# 1. Arm the drone.
# 2. Takeoff to 4m altitude.
# 3. Record the exact takeoff position.
# 4. Draw a 4x4m square at 0.5 m/s.
#    - Point 1: X + 4m, Y
#    - Point 2: X + 4m, Y + 4m
#    - Point 3: X,      Y + 4m
#    - Point 4: X,      Y      (Back to Takeoff)
# 5. Precisely land at the takeoff point.
# ============================================================

import time
import math
from pymavlink import mavutil

# ============================================================
# CONFIGURATION
# ============================================================
CONNECTION_STRING = 'udpin:127.0.0.1:14560'

TARGET_ALTITUDE_M = 4.0
SQUARE_SIZE_M = 4.0
SPEED_XY_CMS = 50.0  # 0.5 m/s for smooth, controlled movement

# Distance threshold to consider a waypoint "reached"
ARRIVAL_TOLERANCE_M = 0.2 
TIMEOUT_PER_LEG_S = 30.0

# ============================================================
# HELPER FUNCTIONS
# ============================================================

def wait_for_safety_and_gps(master):
    print("\n[-->] Waiting for GPS lock and Pre-Arm checks...")
    gps_ok = prearm_ok = False
    
    # Pre-Arm check flag
    try:
        PREARM_FLAG = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
    except AttributeError:
        PREARM_FLAG = 4194304 
        
    start_time = time.time()
    while not (gps_ok and prearm_ok):
        msg = master.recv_match(type=['GPS_RAW_INT', 'SYS_STATUS'], blocking=True, timeout=1.0)
        if not msg:
            continue

        if msg.get_type() == 'GPS_RAW_INT' and msg.fix_type >= 3:
            gps_ok = True
        if msg.get_type() == 'SYS_STATUS' and (msg.onboard_control_sensors_health & PREARM_FLAG) == PREARM_FLAG:
            prearm_ok = True
            
        if time.time() - start_time > 5.0:
            print(f"[Status] GPS: {'OK' if gps_ok else 'WAITING'} | Pre-Arm: {'OK' if prearm_ok else 'WAITING'}")
            start_time = time.time()
            
    print("\n✅ GPS and Pre-arm checks passed!")
    return True

def set_mode(master, mode_name):
    print(f"\n[-->] Changing mode to {mode_name}...")
    mode_id = master.mode_mapping().get(mode_name)
    master.set_mode(mode_id)
    
    while True:
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if msg and mavutil.mode_string_v10(msg) == mode_name:
            print(f"✅ Mode changed to {mode_name}")
            break

def set_speed(master, speed_cms):
    print(f"\n[-->] Setting flight speed to {speed_cms/100.0} m/s...")
    # Adjust waypoint nav speeds for smooth movement
    master.mav.param_set_send(master.target_system, master.target_component, b"WPNAV_SPEED", speed_cms, 0)
    time.sleep(0.5)

def get_local_position(master):
    msg = master.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=2.0)
    if msg:
        return msg.x, msg.y, msg.z
    return None

def command_takeoff(master, alt):
    print(f"\n[-->] Taking off to {alt}m...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt)

    while True:
        pos = get_local_position(master)
        if pos:
            current_alt = -pos[2]  # Z is down in NED, so negative Z is altitude
            print(f"Altitude: {current_alt:.2f}m", end="\r")
            if current_alt >= (alt - 0.2):
                print(f"\n✅ Takeoff altitude of {alt}m reached.")
                break
        time.sleep(0.1)

# ============================================================
# NEW PRECISION NAVIGATION LOGIC
# ============================================================

def fly_to_point(master, target_x, target_y, target_z, label):
    print(f"\n[-->] Flying to {label} -> X: {target_x:.2f}, Y: {target_y:.2f}")
    
    start_time = time.time()
    type_mask = 0b110111111000  # Position control only
    
    while time.time() - start_time < TIMEOUT_PER_LEG_S:
        # 1. Send the target coordinate
        master.mav.set_position_target_local_ned_send(
            0, master.target_system, master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask, target_x, target_y, target_z, 0, 0, 0, 0, 0, 0, 0, 0)
        
        # 2. Check current position
        pos = get_local_position(master)
        if pos:
            curr_x, curr_y = pos[0], pos[1]
            
            # 3. Calculate distance remaining to target (Pythagorean theorem)
            distance = math.sqrt((target_x - curr_x)**2 + (target_y - curr_y)**2)
            print(f"Distance to {label}: {distance:.2f}m remaining", end="\r")
            
            # 4. Break if we are close enough!
            if distance <= ARRIVAL_TOLERANCE_M:
                print(f"\n✅ Arrived at {label}!")
                time.sleep(1) # Small pause for smooth cornering
                return
                
        time.sleep(0.5)
        
    print(f"\n[!] Timeout reached before arriving at {label}.")

# ============================================================
# MAIN SCRIPT
# ============================================================

def main():
    master = mavutil.mavlink_connection(CONNECTION_STRING)
    master.wait_heartbeat()
    
    if not wait_for_safety_and_gps(master): return

    input("\n>>> Press Enter to ARM and Start Mission: ")
    set_mode(master, "GUIDED")
    set_speed(master, SPEED_XY_CMS)
    
    # Arming
    master.mav.command_long_send(master.target_system, master.target_component,
                                 mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
    time.sleep(2)

    # Takeoff
    command_takeoff(master, TARGET_ALTITUDE_M)
    
    # ----------------------------------------------------
    # RECORD EXACT HOME POINT
    # ----------------------------------------------------
    pos = get_local_position(master)
    if not pos:
        print("[!] Could not read position. Aborting.")
        return
        
    home_x, home_y, target_z = pos[0], pos[1], pos[2]
    print(f"\n📍 TAKEOFF POINT LOCKED: X={home_x:.2f}, Y={home_y:.2f}")

    # ----------------------------------------------------
    # DRAW THE SQUARE
    # ----------------------------------------------------
    # We add offsets to the home_x and home_y values
    fly_to_point(master, home_x + SQUARE_SIZE_M, home_y, target_z, "Corner 1")
    fly_to_point(master, home_x + SQUARE_SIZE_M, home_y + SQUARE_SIZE_M, target_z, "Corner 2")
    fly_to_point(master, home_x, home_y + SQUARE_SIZE_M, target_z, "Corner 3")
    
    # Return directly to the recorded home point
    fly_to_point(master, home_x, home_y, target_z, "Takeoff Point (Home)")

    # ----------------------------------------------------
    # LANDING
    # ----------------------------------------------------
    print("\n[-->] Commencing precise landing...")
    master.mav.command_long_send(master.target_system, master.target_component,
                                 mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)

    # Wait for disarm
    while True:
        msg = master.recv_match(type="HEARTBEAT", blocking=True)
        if msg and not (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
            print("\n✅ Drone Landed and Disarmed Successfully.")
            break

if __name__ == "__main__":
    main()