### TEST06 not tested
### armed, takeoff 4, servo lua, forward, land

#!/usr/bin/env python3

import time
import sys
import math
from pymavlink import mavutil

# ============================================================
# FLIGHT CONFIGURATION
# ============================================================
CONNECTION_STRING = 'udpin:127.0.0.1:14560'
TARGET_ALTITUDE_M = 4.0
ALT_REACHED_THRESHOLD_M = 3.8
MOVE_FORWARD_DIST_M = 5.0
LUA_TRIGGER_CHANNEL = 6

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
                    print(f"\n✅ GPS Lock acquired! (Fix: {msg.fix_type}, Sats: {msg.satellites_visible})")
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
            print(f"\n[Status] GPS: {'OK' if gps_ok else 'WAITING'} | Pre-Arm Checks: {'OK' if prearm_ok else 'WAITING'}")
            start_time = time.time()
            
    return True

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

def trigger_lua_channel(master, pwm_value):
    print(f"\n[-->] Setting RC Channel {LUA_TRIGGER_CHANNEL} to {pwm_value} PWM to trigger Lua script...")
    # 65535 means "ignore this channel". We only override Channel 8.
    channels = [65535] * 8
    channels[LUA_TRIGGER_CHANNEL - 1] = pwm_value
    master.mav.rc_channels_override_send(
        master.target_system, master.target_component,
        *channels
    )

def send_position_target(master, x, y, z):
    type_mask = 0b110111111000 # Mask to ignore velocity/accel/yaw
    master.mav.set_position_target_local_ned_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        type_mask, x, y, z, 0, 0, 0, 0, 0, 0, 0, 0)

def move_forward(master, distance_m, duration_s):
    print(f"\n[-->] Calculating forward position ({distance_m}m)...")
    
    # Grab current position and heading
    pos_msg = master.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=3.0)
    att_msg = master.recv_match(type="ATTITUDE", blocking=True, timeout=3.0)
    
    if not pos_msg or not att_msg:
        print("[!] Failed to get position or attitude. Cannot move forward safely.")
        return
        
    current_x, current_y, current_z = pos_msg.x, pos_msg.y, pos_msg.z
    yaw = att_msg.yaw
    
    # Calculate target 5m ahead based on where the nose is pointing
    target_x = current_x + (distance_m * math.cos(yaw))
    target_y = current_y + (distance_m * math.sin(yaw))
    
    print(f"[-->] Moving to X: {target_x:.2f}, Y: {target_y:.2f} (Duration: {duration_s}s)")
    
    dt = 1.0 / SETPOINT_RATE_HZ
    start_time = time.time()
    while time.time() - start_time < duration_s:
        send_position_target(master, target_x, target_y, current_z)
        time.sleep(dt)

# ============================================================
# MAIN EXECUTOR
# ============================================================
def main():
    print(f"Connecting to {CONNECTION_STRING}...")
    master = mavutil.mavlink_connection(CONNECTION_STRING)
    master.wait_heartbeat(timeout=2.0)
    
    if not wait_for_safety_and_gps(master): return

    input("\n>>> Type Enter to ARM the drone: ")
    if not set_mode(master, "GUIDED"): return
    if not arm_drone(master): return
    
    input(f"\n>>> Type Enter to TAKEOFF ({TARGET_ALTITUDE_M}m): ")
    command_takeoff(master, TARGET_ALTITUDE_M)
    
    start_time = time.time()
    while time.time() - start_time < TAKEOFF_TIMEOUT_S:
        msg = master.recv_match(type="GLOBAL_POSITION_INT", blocking=False)
        if msg:
            alt = msg.relative_alt / 1000.0
            print(f"Current Altitude: {alt:.2f} m", end="\r")
            if alt >= ALT_REACHED_THRESHOLD_M:
                print(f"\n✅ Reached {TARGET_ALTITUDE_M}m altitude!")
                break
        time.sleep(0.05)

    # 1. Trigger Lua script to move servo 90 degrees
    trigger_lua_channel(master, pwm_value=2000)
    print("Waiting 3 seconds for servo to move...")
    time.sleep(3.0) 
    
    # Reset the channel so it doesn't stay locked high indefinitely
    trigger_lua_channel(master, pwm_value=1500) 

    # 2. Move forward 5m
    move_forward(master, distance_m=MOVE_FORWARD_DIST_M, duration_s=10.0)

    # 3. Land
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