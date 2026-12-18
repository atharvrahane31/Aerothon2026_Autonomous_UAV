####  TAKEOFF 3M and LAND
### TEST 001 ###
# SUCCESS #

import time
import sys
from pymavlink import mavutil

# --- CONFIGURATION ---
S2_CHANNEL = 7             # The RC channel your S2 switch is mapped to
S2_TRIGGER_PWM = 1500      # PWM threshold. Usually, switches jump to 2000 when flipped down.
SAFE_MANUAL_MODE = 'LOITER' # The mode to switch into when you take manual control
# ---------------------

def set_mode(master, mode_name):
    print(f"\n[-->] Changing mode to {mode_name}...")
    if mode_name not in master.mode_mapping():
        print(f"❌ Unknown mode : {mode_name}")
        return False
    mode_id = master.mode_mapping()[mode_name]
    master.set_mode(mode_id)
    return True

def set_slow_takeoff_speed(master):
    print("\n[-->] Setting climb speed to 50 cm/s (very slow)...")
    master.mav.param_set_send(
        master.target_system, master.target_component,
        b'WPNAV_SPEED_UP', 50.0, mavutil.mavlink.MAV_PARAM_TYPE_REAL32
    )
    time.sleep(1) 

def arm_drone(master):
    print("\n[-->] Sending NORMAL ARM command...")
    # Param 2 is 0 -> Normal arming (requires GPS lock and safety checks)
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
        1, 0, 0, 0, 0, 0, 0
    )
    ack = master.recv_match(type='COMMAND_ACK', blocking=True, timeout=5.0)
    if ack and ack.result == 0:
        print("✅ Drone ARMED successfully!")
        return True
    print(f"❌ ARM Failed. Ensure you have GPS lock! Error code: {ack.result if ack else 'Timeout'}")
    return False

def command_takeoff(master, target_altitude):
    print(f"\n[-->] Commanding takeoff to {target_altitude} meters...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0,
        0, 0, 0, 0, 0, 0, target_altitude
    )

def command_land(master):
    print("\n[-->] Commanding LAND...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_LAND, 0,
        0, 0, 0, 0, 0, 0, 0
    )

def force_disarm(master):
    print("\n[-->] Sending FORCE DISARM command (Emergency failsafe)...")
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
        0, 21196, 0, 0, 0, 0, 0
    )

def trigger_manual_override(master):
    """Called when the S2 switch is pressed."""
    print("\n🚨 S2 SWITCH PRESSED! ABORTING AUTOMATION!")
    print("Handing control back to MK32...")
    set_mode(master, SAFE_MANUAL_MODE)
    print("✅ Control transferred. You now have manual control.")
    sys.exit(0) # Immediately end the Python script

def main():
    print("Connecting to local Router...")
    master = mavutil.mavlink_connection('udpin:127.0.0.1:14560')
    
    master.wait_heartbeat(timeout=5.0)
    while master.target_system == 0:
        master.wait_heartbeat(timeout=1.0)
    print(f"⚡ Connected! System {master.target_system}")

    set_mode(master, 'GUIDED')
    time.sleep(1)
    set_slow_takeoff_speed(master)

    if arm_drone(master):
        
        # --- NEW: 5-Second Wait Before Takeoff ---
        print("\n⏳ Waiting 5 seconds before takeoff. Press S2 on MK32 to abort...")
        wait_start = time.time()
        while time.time() - wait_start < 5:
            msg = master.recv_match(type='RC_CHANNELS', blocking=False)
            if msg and getattr(msg, f'chan{S2_CHANNEL}_raw', 0) > S2_TRIGGER_PWM:
                trigger_manual_override(master)
            time.sleep(0.05)
        # -----------------------------------------
        
        command_takeoff(master, 3.0)
        
        print("\nMonitoring altitude for 20 seconds. Press S2 on MK32 to abort...")
        start_time = time.time()
        target_reached = False
        
        while time.time() - start_time < 20:
            msg = master.recv_match(blocking=False)
            
            if msg:
                msg_type = msg.get_type()
                
                if msg_type == 'RC_CHANNELS':
                    chan_value = getattr(msg, f'chan{S2_CHANNEL}_raw', 0)
                    if chan_value > S2_TRIGGER_PWM:
                        trigger_manual_override(master)
                
                elif msg_type == 'GLOBAL_POSITION_INT':
                    current_alt_m = msg.relative_alt / 1000.0
                    print(f"Current Altitude: {current_alt_m:.2f} m")
                    if current_alt_m >= 2.6:
                        print("✅ Target altitude of 2m reached successfully!")
                        target_reached = True
                        break
            
            time.sleep(0.05) 
            
        if not target_reached:
            print("\n⏰ 20 seconds elapsed! Failed to reach 2 meters.")
            print("Initiating Landing Sequence...")
            command_land(master)
        else:
            # --- NEW: Immediate Landing ---
            print("\nInitiating Immediate Landing Sequence...")
            command_land(master)
            
        print("\nWaiting up to 45 seconds for drone to auto-disarm upon touchdown...")
        landing_start = time.time()
        auto_disarmed = False
        
        while time.time() - landing_start < 45:
            msg = master.recv_match(blocking=False)
            if msg:
                if msg.get_type() == 'RC_CHANNELS':
                    if getattr(msg, f'chan{S2_CHANNEL}_raw', 0) > S2_TRIGGER_PWM:
                        trigger_manual_override(master)
                        
                elif msg.get_type() == 'HEARTBEAT':
                    is_armed = msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                    if not is_armed:
                        print("✅ Touchdown confirmed. Drone has safely AUTO-DISARMED.")
                        auto_disarmed = True
                        break
            time.sleep(0.05)
            
        if not auto_disarmed:
            print("\n⏰ Land detector timeout! Drone thinks it is still flying.")
            force_disarm(master)

if __name__ == '__main__':
    main()