


#!/usr/bin/env python3
import time
import sys
import math
from pymavlink import mavutil

from path1 import (
    BoustrophedonPlanner,
    upload_mission_to_drone,
)

# --- CONFIGURATION ---
S2_CHANNEL = 7              
S2_TRIGGER_PWM = 1500       
SAFE_MANUAL_MODE = 'LOITER' 

# Operation constraints
TARGET_ALTITUDE_M = 6.0     # Changed to 6 meters
TRACK_SPACING_M = 4.5
HORIZ_SPEED_MS = 1.5        # Horizontal survey speed (1.5 m/s)
VERT_SPEED_MS = 0.5         # Takeoff and Landing speed (0.5 m/s)
RETURN_SPEED_MS = 4.0       # Return to home speed (4 m/s)
# ---------------------

def trigger_manual_override(master):
    print("\n🚨 S2 SWITCH PRESSED! ABORTING AUTOMATION!")
    if SAFE_MANUAL_MODE in master.mode_mapping():
        mode_id = master.mode_mapping()[SAFE_MANUAL_MODE]
        master.set_mode(mode_id)
        print("✅ Control transferred. You now have manual control.")
    else:
        print(f"❌ Critical: Could not find {SAFE_MANUAL_MODE} mode ID!")
    sys.exit(0) 

def check_rc_override(master, msg):
    if msg.get_type() == 'RC_CHANNELS':
        chan_value = getattr(msg, f'chan{S2_CHANNEL}_raw', 0)
        if chan_value > S2_TRIGGER_PWM:
            trigger_manual_override(master)

def set_mode(master, mode_name):
    print(f"\n[-->] Changing mode to {mode_name}...")
    if mode_name not in master.mode_mapping():
        print(f"❌ Unknown mode : {mode_name}")
        return False
    mode_id = master.mode_mapping()[mode_name]
    master.set_mode(mode_id)
    return True

def enforce_strict_speed(master, horiz_ms, vert_ms):
    horiz_cms = horiz_ms * 100.0
    vert_cms = vert_ms * 100.0
    print(f"\n[-->] Speed Configuration: Horizontal: {horiz_ms} m/s | Vertical: {vert_ms} m/s")
    
    master.mav.param_set_send(
        master.target_system, master.target_component,
        b'WPNAV_SPEED', horiz_cms, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
    )
    master.mav.param_set_send(
        master.target_system, master.target_component,
        b'WPNAV_SPEED_UP', vert_cms, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
    )
    master.mav.param_set_send(
        master.target_system, master.target_component,
        b'WPNAV_SPEED_DN', vert_cms, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
    )
    
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, 0,
        1, horiz_ms, -1, 0, 0, 0, 0
    )
    time.sleep(1)

def force_yaw_behavior(master):
    """Forces the drone to face the next waypoint (Face Forward)"""
    print("[-->] Forcing WP_YAW_BEHAVIOR to Face Next Waypoint (1)")
    master.mav.param_set_send(
        master.target_system, master.target_component,
        b'WP_YAW_BEHAVIOR', 1, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
    )

def arm_drone(master):
    print("\n[-->] Sending NORMAL ARM command (requires GPS lock)...")
    
    while master.recv_match(type='STATUSTEXT', blocking=False):
        pass

    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
        1, 0, 0, 0, 0, 0, 0
    )
    
    ack = master.recv_match(type='COMMAND_ACK', blocking=True, timeout=10.0)
    
    if ack and ack.result == 0:
        print("✅ Drone ARMED successfully!")
        return True
        
    print(f"❌ ARM Failed. Error code: {ack.result if ack else 'Timeout'}")
    
    time.sleep(1.0) 
    
    print("\n--- PRE-ARM FAILURE REASONS ---")
    found_reason = False
    while True:
        msg = master.recv_match(type='STATUSTEXT', blocking=False)
        if not msg:
            break
        print(f"⚠️ {msg.text}")
        found_reason = True
        
    if not found_reason:
        print("⚠️ No text reason provided. (Check if hardware safety switch is pressed or check Mission Planner)")
    print("-------------------------------\n")
        
    return False

def command_takeoff(master, target_altitude):
    print(f"\n[-->] Commanding takeoff to {target_altitude} meters (Speed: {VERT_SPEED_MS} m/s)...")
    ignore_yaw = float('nan') 
    
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
        0, 0, 0, ignore_yaw, 0, 0, target_altitude
    )

def command_land(master):
    print(f"\n[-->] Commanding LAND mode (Speed: {VERT_SPEED_MS} m/s)...")
    set_mode(master, 'LAND')

def force_disarm(master):
    print("\n[-->] Sending FORCE DISARM command (Emergency failsafe)...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
        0, 21196, 0, 0, 0, 0, 0
    )

def get_fence_from_drone(master):
    print("\n[-->] Downloading Geofence from drone memory...")
    fence_coords = []
    
    master.mav.mission_request_list_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_MISSION_TYPE_FENCE
    )
    
    msg = master.recv_match(type='MISSION_COUNT', blocking=True, timeout=5.0)
    if not msg:
        print("❌ Timeout waiting for MISSION_COUNT. Drone may not have a fence configured.")
        return []
        
    count = msg.count
    print(f"Detected {count} total fence items.")
    
    for i in range(count):
        master.mav.mission_request_int_send(
            master.target_system, master.target_component, i,
            mavutil.mavlink.MAV_MISSION_TYPE_FENCE
        )
        item = master.recv_match(type=['MISSION_ITEM_INT', 'MISSION_ITEM'], blocking=True, timeout=5.0)
        
        if not item:
            print(f"❌ Timeout waiting for fence sequence {i}")
            return []
            
        if item.command == 5001:
            if item.get_type() == 'MISSION_ITEM_INT':
                lat = item.x / 1e7
                lon = item.y / 1e7
            else:
                lat = item.x
                lon = item.y
            
            if lat != 0.0 and lon != 0.0:
                fence_coords.append((lat, lon))
                
    master.mav.mission_ack_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_MISSION_ACCEPTED,
        mavutil.mavlink.MAV_MISSION_TYPE_FENCE
    )
    
    if len(fence_coords) < 3:
        print("❌ Not enough polygon vertices to form a valid coverage area (needs at least 3).")
        return []
        
    return fence_coords

def main():
    print("Connecting to drone...")
    master = mavutil.mavlink_connection('udpin:127.0.0.1:14560') 
    # master = mavutil.mavlink_connection("udpin:0.0.0.0:14552")
    
    master.wait_heartbeat(timeout=5.0)
    while master.target_system == 0:
        master.wait_heartbeat(timeout=1.0)
    print(f"⚡ Connected! System {master.target_system}")

    print("\n[-->] Waiting for valid GPS position to establish connection...")
    msg_home = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=15.0)
    if not msg_home:
        print("❌ Could not get GPS fix. Aborting.")
        return

    FENCE_COORDS = get_fence_from_drone(master)
    if not FENCE_COORDS:
        print("\n❌ ABORT: No valid Geofence found on the drone.")
        sys.exit(1)

    enforce_strict_speed(master, HORIZ_SPEED_MS, VERT_SPEED_MS)
    force_yaw_behavior(master)
    set_mode(master, 'GUIDED')
    time.sleep(1)

    if not arm_drone(master):
        sys.exit(1)

    print("\n⏳ Waiting 5 seconds before takeoff. Press S2 on MK32 to abort...")
    wait_start = time.time()
    while time.time() - wait_start < 5:
        msg = master.recv_match(blocking=False)
        if msg:
            check_rc_override(master, msg)
        time.sleep(0.05)
        
    # --- NEW: Record EXACT position right before liftoff ---
    print("\n📍 Recording precise takeoff location...")
    msg_takeoff = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5.0)
    takeoff_lat = msg_takeoff.lat / 1e7
    takeoff_lon = msg_takeoff.lon / 1e7
    print(f"✅ Exact Takeoff Coordinates Locked: Lat={takeoff_lat:.7f}, Lon={takeoff_lon:.7f}")
    
    command_takeoff(master, TARGET_ALTITUDE_M)
    print(f"\nMonitoring altitude to reach {TARGET_ALTITUDE_M}m...")
    
    target_reached = False
    current_lat, current_lon, current_yaw = takeoff_lat, takeoff_lon, 0.0
    
    while True:
        msg = master.recv_match(blocking=False)
        if msg:
            check_rc_override(master, msg)
            
            if msg.get_type() == 'GLOBAL_POSITION_INT':
                current_alt_m = msg.relative_alt / 1000.0
                current_lat = msg.lat / 1e7
                current_lon = msg.lon / 1e7
                current_yaw = msg.hdg / 100.0
                
                print(f"Climbing... Current Altitude: {current_alt_m:.2f} m", end="\r")
                if current_alt_m >= (TARGET_ALTITUDE_M - 0.3):
                    print(f"\n✅ Target altitude of {TARGET_ALTITUDE_M}m reached.")
                    target_reached = True
                    break
        time.sleep(0.05)

    if not target_reached:
        command_land(master)
        sys.exit(1)
        
    print(f"\n=== GENERATING PATH: Perimeter First -> Boustrophedon (Spacing: {TRACK_SPACING_M}m) ===")
    planner = BoustrophedonPlanner(
        fence_coords=FENCE_COORDS,
        track_spacing_meters=TRACK_SPACING_M,
        margin_from_fence_meters=1.0, 
    )
    waypoints = planner.generate_path(
        current_drone_latlon=(current_lat, current_lon),
        home_latlon=(takeoff_lat, takeoff_lon),
        current_yaw_deg=current_yaw,
    )
    
    if not waypoints:
        print("❌ Error: Path generation resulted in 0 waypoints. Aborting.")
        command_land(master)
        sys.exit(1)

    print(f"✅ Generated {len(waypoints)} waypoints.")

    upload_mission_to_drone(master, waypoints, altitude_m=TARGET_ALTITUDE_M, speed_ms=HORIZ_SPEED_MS)
    
    enforce_strict_speed(master, HORIZ_SPEED_MS, VERT_SPEED_MS)
    set_mode(master, 'AUTO')
    
    print("\nExecuting Survey. Press S2 on MK32 to abort...")
    total_waypoints = len(waypoints)
    final_lat, final_lon = waypoints[-1]
    
    while True:
        msg = master.recv_match(blocking=False)
        if msg:
            check_rc_override(master, msg)
            
            if msg.get_type() == 'MISSION_CURRENT':
                current_wp = msg.seq
                
            elif msg.get_type() == 'GLOBAL_POSITION_INT':
                drone_lat = msg.lat / 1e7
                drone_lon = msg.lon / 1e7
                
                d_lat = (final_lat - drone_lat) * 111320.0
                d_lon = ((final_lon - drone_lon) * 40075000.0 * math.cos(math.radians(drone_lat)) / 360.0)
                dist_to_end = math.sqrt(d_lat**2 + d_lon**2)

                wp_print = locals().get('current_wp', 0)
                print(f"Survey Progress: WP {wp_print + 1}/{total_waypoints} | Dist to Finish: {dist_to_end:.1f}m   ", end="\r")

                if (wp_print >= total_waypoints - 1 and dist_to_end <= 2.0) or wp_print >= total_waypoints:
                    print("\n✅ Ground coverage completed successfully!")
                    break
        time.sleep(0.05)

    print(f"\n[-->] Returning to EXACT Takeoff Position at {RETURN_SPEED_MS} m/s...")
    set_mode(master, 'GUIDED')
    enforce_strict_speed(master, RETURN_SPEED_MS, VERT_SPEED_MS)

    master.mav.set_position_target_global_int_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b0000111111111000,
        int(takeoff_lat * 1e7), int(takeoff_lon * 1e7),
        TARGET_ALTITUDE_M, 0, 0, 0, 0, 0, 0, 0, 0
    )

    # --- NEW: Hover & Settle Logic ---
    settle_start_time = None
    while True:
        msg = master.recv_match(blocking=False)
        if msg:
            check_rc_override(master, msg)
            
            if msg.get_type() == 'GLOBAL_POSITION_INT':
                drone_lat = msg.lat / 1e7
                drone_lon = msg.lon / 1e7
                
                d_lat = (takeoff_lat - drone_lat) * 111320.0
                d_lon = ((takeoff_lon - drone_lon) * 40075000.0 * math.cos(math.radians(drone_lat)) / 360.0)
                dist_to_home = math.sqrt(d_lat**2 + d_lon**2)
                
                if dist_to_home <= 0.5: # 50cm precision circle
                    if settle_start_time is None:
                        settle_start_time = time.time()
                        print(f"\n⚓ Positioning exactly over takeoff spot... allowing drone to settle.")
                    elif time.time() - settle_start_time > 3.0: # Hover for 3 seconds to cancel momentum
                        print(f"\n✅ Settled perfectly over Takeoff Position (Distance: {dist_to_home:.2f}m)")
                        break
                else:
                    settle_start_time = None # Reset timer if it drifts outside the 50cm circle
                    print(f"Returning... Distance to Takeoff: {dist_to_home:.1f}m   ", end="\r")
        time.sleep(0.05)

    command_land(master)
    print("\nWaiting up to 45 seconds for drone to auto-disarm upon touchdown...")
    
    landing_start = time.time()
    auto_disarmed = False
    
    while time.time() - landing_start < 45:
        msg = master.recv_match(blocking=False)
        if msg:
            check_rc_override(master, msg)
            if msg.get_type() == 'HEARTBEAT':
                is_armed = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                if not is_armed:
                    print("\n✅ Touchdown confirmed. Drone has safely AUTO-DISARMED.")
                    auto_disarmed = True
                    break
        time.sleep(0.05)
        
    if not auto_disarmed:
        print("\n⏰ Land detector timeout! Drone thinks it is still flying.")
        force_disarm(master)

if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("\nKeyboard Interrupt detected. Exiting.")