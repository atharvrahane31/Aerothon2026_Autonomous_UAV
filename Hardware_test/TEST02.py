######## SQUARE #####
### not TESTED ####

#!/usr/bin/env python3

import time
import sys
import math

from pymavlink import mavutil

# ============================================================
# FLIGHT CONFIGURATION
# ============================================================

CONNECTION_STRING = 'udpin:127.0.0.1:14560'

TARGET_ALTITUDE_M = 3.0
ALT_REACHED_THRESHOLD_M = 2.85

SQUARE_SIDE_M = 3.0
SQUARE_NUM_WAYPOINTS = 36
SQUARE_PERIOD_S = 120.0  # SLOWED DOWN: Takes 2 minutes to complete the square

SETPOINT_RATE_HZ = 10.0
TAKEOFF_TIMEOUT_S = 10.0 # Strict 10-second timeout for propeller-less testing
LAND_TIMEOUT_S = 60.0    # Increased for very slow descent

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
                    print("\n✅ FCU Pre-Arm safety checks passing (EKF aligned, compass ok).")
                    prearm_ok = True
            else:
                if prearm_ok:
                    print("\n⚠️ FCU Pre-Arm checks failing. Waiting for estimators to settle...")
                prearm_ok = False
                
        if time.time() - start_time > 10.0:
            status_gps = "OK" if gps_ok else "WAITING"
            status_arm = "OK" if prearm_ok else "WAITING"
            print(f"\n[Status] GPS: {status_gps} | Pre-Arm Checks: {status_arm}")
            start_time = time.time()
            
    print("\n✅ All safety checks passed. GPS is locked. Ready to proceed.")
    return True

# ============================================================
# MODE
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
            
    print(f"⚠️ Mode change to {mode_name} was rejected or timed out.")
    return False

# ============================================================
# SET MINIMUM SPEEDS
# ============================================================

def set_minimum_speeds(master):
    print("\n[-->] Setting flight speeds to MINIMUM (10 cm/s)...")
    
    # Takeoff climb rate (10 cm/s)
    master.mav.param_set_send(master.target_system, master.target_component,
        b"WPNAV_SPEED_UP", 10.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        
    # Landing descent rate (10 cm/s)
    master.mav.param_set_send(master.target_system, master.target_component,
        b"WPNAV_SPEED_DN", 10.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        
    # General waypoint speed (10 cm/s)
    master.mav.param_set_send(master.target_system, master.target_component,
        b"WPNAV_SPEED", 10.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        
    time.sleep(1)

# ============================================================
# ARM
# ============================================================

def arm_drone(master):
    print("\n[-->] Sending NORMAL ARM command...")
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
                print("✅ Drone ARMED successfully! Propellers may spin.")
                return True
            print(f"❌ ARM command rejected by flight controller. Code: {ack.result}")
            return False
            
    print("❌ ARM ACK timeout.")
    return False

def force_disarm(master):
    print("\n[-->] Sending FORCE DISARM command...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 0, 21196, 0, 0, 0, 0, 0
    )

# ============================================================
# TAKEOFF & LANDING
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

# ============================================================
# LOCAL POSITION & SQUARE TRACE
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

def build_square_waypoints(x0, y0, side, num_points):
    corners = [
        (x0, y0),                 # Start
        (x0 + side, y0),          # North
        (x0 + side, y0 + side),   # East
        (x0, y0 + side),          # South
        (x0, y0)                  # Back to start
    ]

    points_per_side = max(1, num_points // 4)
    waypoints = []

    for i in range(4):
        cx0, cy0 = corners[i]
        cx1, cy1 = corners[i + 1]

        for j in range(points_per_side):
            t = j / points_per_side
            wx = cx0 + (cx1 - cx0) * t
            wy = cy0 + (cy1 - cy0) * t
            waypoints.append((wx, wy))

    # Exact closing point
    waypoints.append(corners[-1])
    return waypoints

def trace_square(master, side=SQUARE_SIDE_M, num_points=SQUARE_NUM_WAYPOINTS, period_s=SQUARE_PERIOD_S):
    print(f"\n[-->] Tracing {side:.1f}m square incredibly slowly over {period_s}s...")
    
    start_pos = get_local_position(master)
    if start_pos is None:
        print("❌ Cannot get local position to start square.")
        return False
        
    x0, y0, z0 = start_pos
    waypoints = build_square_waypoints(x0, y0, side, num_points)
    
    dt_per_waypoint = period_s / len(waypoints)
    setpoint_interval = 1.0 / SETPOINT_RATE_HZ
    
    for idx, (wx, wy) in enumerate(waypoints):
        wp_start = time.time()
        while (time.time() - wp_start < dt_per_waypoint):
            send_position_target(master, wx, wy, z0)
            time.sleep(setpoint_interval)
            
        if idx % 6 == 0 or idx == len(waypoints) - 1:
            print(f"  Waypoint {idx}/{len(waypoints)}: X={wx:.2f}, Y={wy:.2f}")
            
    print("\n✅ Square trace complete.")
    return True

# ============================================================
# ALTITUDE & LANDING MONITORS
# ============================================================

def wait_for_takeoff(master, target_altitude, threshold, timeout):
    print(f"\n[-->] Monitoring altitude for up to {timeout:.0f} seconds (Target: {target_altitude:.1f}m)...")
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
        
    print(f"\n⏰ Timeout! Failed to reach {target_altitude:.1f}m.")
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
        
    print("\n⏰ Land detector timeout.")
    return False

# ============================================================
# MAIN EXECUTOR
# ============================================================

def main():
    print(f"Connecting to local Router on {CONNECTION_STRING}...")
    
    master = mavutil.mavlink_connection(CONNECTION_STRING)
    
    print("[-->] Waiting for heartbeat...")
    heartbeat = master.wait_heartbeat(timeout=2.0)
    if heartbeat is None:
        print("❌ No heartbeat received. Check router connection and ports.")
        return
        
    print(f"⚡ Instantly Connected! System ID: {master.target_system} Component ID: {master.target_component}")
    
    # 1. Enforce Safety Checks & GPS Lock
    if not wait_for_safety_and_gps(master):
        return

    # 2. Switch to GUIDED mode
    if not set_mode(master, "GUIDED"):
        print("❌ Could not enter GUIDED mode.")
        return
        
    time.sleep(1)

    # 3. Configure Minimum Flight Speeds
    set_minimum_speeds(master)

    # 4. ARM the Drone
    if not arm_drone(master):
        print("❌ ARM failed. Terminating script.")
        return

    print("\n[-->] Waiting 5 seconds before takeoff to allow motors to spin up...")
    time.sleep(5)

    # 5. Takeoff
    command_takeoff(master, TARGET_ALTITUDE_M)
    
    # 6. Wait for Takeoff (Strict 10s timeout for propeller-less test)
    target_reached = wait_for_takeoff(master, TARGET_ALTITUDE_M, ALT_REACHED_THRESHOLD_M, TAKEOFF_TIMEOUT_S)

    if not target_reached:
        print("\n[!] 10 seconds elapsed without gaining altitude.")
        print("[!] Assuming PROPELLER-LESS TEST. Disarming immediately!")
        force_disarm(master)
        print("\n✅ TEST COMPLETE (Aborted on ground)")
        return
        
    # --- IF PROPELLERS ARE ON AND IT CLIMBS SUCCESSFULLY ---
    print("\n========================================")
    print("       STARTING 3m x 3m SQUARE")
    print("========================================")
    
    # 7. Execute Mission
    trace_square(master)

    print("\n[-->] Initiating Landing Sequence...")
    command_land(master)

    # 8. Safe Shutdown
    auto_disarmed = wait_for_disarm(master, LAND_TIMEOUT_S)
    
    if not auto_disarmed:
        print("\n⚠️ Drone did not auto-disarm within the timeout. Forcing Disarm...")
        force_disarm(master)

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
            
    except Exception as e:
        print(f"\n❌ Error: {e}")