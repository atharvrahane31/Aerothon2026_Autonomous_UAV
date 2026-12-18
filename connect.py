####### CONNECTION SCRIPT ########
import time
import socket
import threading
from pymavlink import mavutil


# ============================================================
# CONFIGURATION
# ============================================================

# MK32 / Flight Controller MAVLink endpoint
MK32_CONN = 'udpout:192.168.144.12:19856'

# Mission Planner
MP_ADDR = ('127.0.0.1', 14551)

# Your Python command/script
SCRIPT_ADDR = ('127.0.0.1', 14560)

# Local UDP port for commands coming FROM Mission Planner/script
LOCAL_BIND = ('127.0.0.1', 14552)


# ============================================================
# CONNECT TO MK32
# ============================================================

print("====================================================")
print("          MAVLink UDP ROUTER")
print("====================================================")

print(f"[ROUTER] Connecting to MK32: {MK32_CONN}")

drone = mavutil.mavlink_connection(MK32_CONN)


# ============================================================
# WAIT FOR HEARTBEAT
# ============================================================

print("[ROUTER] Waiting for Flight Controller heartbeat...")

while True:

    # Send GCS heartbeat to wake/identify ourselves
    drone.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0,
        0,
        0
    )

    msg = drone.recv_match(
        type='HEARTBEAT',
        blocking=True,
        timeout=1
    )

    if msg:

        if msg.get_srcSystem() != 0:

            print(
                f"[ROUTER] Connected to System "
                f"{msg.get_srcSystem()} "
                f"Component {msg.get_srcComponent()}"
            )

            break


# ============================================================
# REQUEST GPS TELEMETRY
# ============================================================

print("[ROUTER] Requesting GPS telemetry...")


# GLOBAL_POSITION_INT
# 5 Hz = 200000 microseconds
try:

    drone.mav.command_long_send(
        drone.target_system,
        drone.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
        0,

        # Message ID
        mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,

        # Interval in microseconds
        200000,

        0,
        0,
        0,
        0,
        0
    )

    print("[ROUTER] Requested GLOBAL_POSITION_INT at 5 Hz.")

except Exception as e:

    print(f"[ROUTER] Failed to request GLOBAL_POSITION_INT: {e}")


# GPS_RAW_INT
try:

    drone.mav.command_long_send(
        drone.target_system,
        drone.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
        0,

        # Message ID
        mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT,

        # Interval in microseconds
        200000,

        0,
        0,
        0,
        0,
        0
    )

    print("[ROUTER] Requested GPS_RAW_INT at 5 Hz.")

except Exception as e:

    print(f"[ROUTER] Failed to request GPS_RAW_INT: {e}")


# ============================================================
# REQUEST GPS2_RAW
# ============================================================

try:

    drone.mav.command_long_send(
        drone.target_system,
        drone.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
        0,

        mavutil.mavlink.MAVLINK_MSG_ID_GPS2_RAW,

        500000,  # 2 Hz

        0,
        0,
        0,
        0,
        0
    )

    print("[ROUTER] Requested GPS2_RAW at 2 Hz.")

except Exception as e:

    print(f"[ROUTER] GPS2_RAW request failed: {e}")


# ============================================================
# LOCAL SOCKET
# ============================================================

local_sock = socket.socket(
    socket.AF_INET,
    socket.SOCK_DGRAM
)

local_sock.bind(LOCAL_BIND)

print(
    f"[ROUTER] Local command socket listening on "
    f"{LOCAL_BIND[0]}:{LOCAL_BIND[1]}"
)


# ============================================================
# COMMAND FORWARDING THREAD
# ============================================================

def listen_and_forward():

    print("[ROUTER] Command forwarding thread started.")

    while True:

        try:

            data, addr = local_sock.recvfrom(4096)

            if data:

                # Forward raw MAVLink packet to MK32
                drone.write(data)

        except Exception as e:

            print(f"[ROUTER] Command forwarding error: {e}")


command_thread = threading.Thread(
    target=listen_and_forward,
    daemon=True
)

command_thread.start()


# ============================================================
# TELEMETRY ROUTER
# ============================================================

print("")
print("====================================================")
print("ROUTER ACTIVE")
print("====================================================")
print(f"MK32       : {MK32_CONN}")
print(f"MissionPlanner : {MP_ADDR}")
print(f"Script     : {SCRIPT_ADDR}")
print(f"Local CMD  : {LOCAL_BIND}")
print("")
print("Waiting for MAVLink telemetry...")
print("====================================================")


# Counters for diagnostics
message_count = 0
gps_raw_count = 0
global_pos_count = 0

last_status_time = time.time()


try:

    while True:

        # Receive MAVLink message
        msg = drone.recv_match(
            blocking=False
        )

        if msg:

            message_count += 1

            msg_type = msg.get_type()

            # ------------------------------------------------
            # GPS_RAW_INT
            # ------------------------------------------------

            if msg_type == 'GPS_RAW_INT':

                gps_raw_count += 1

                print("")
                print("--------------- GPS_RAW_INT ----------------")

                print(
                    f"Fix Type     : {msg.fix_type}"
                )

                print(
                    f"Satellites   : {msg.satellites_visible}"
                )

                print(
                    f"Latitude     : {msg.lat / 1e7:.7f}"
                )

                print(
                    f"Longitude    : {msg.lon / 1e7:.7f}"
                )

                print(
                    f"Altitude     : {msg.alt / 1000:.2f} m"
                )

                print(
                    f"HDOP         : {msg.eph / 100:.2f}"
                )

                print(
                    f"VDOP         : {msg.epv / 100:.2f}"
                )

                print("---------------------------------------------")


            # ------------------------------------------------
            # GLOBAL_POSITION_INT
            # ------------------------------------------------

            elif msg_type == 'GLOBAL_POSITION_INT':

                global_pos_count += 1

                print("")
                print("------------ GLOBAL_POSITION_INT ------------")

                print(
                    f"Latitude     : {msg.lat / 1e7:.7f}"
                )

                print(
                    f"Longitude    : {msg.lon / 1e7:.7f}"
                )

                print(
                    f"Altitude     : {msg.alt / 1000:.2f} m"
                )

                print(
                    f"Relative Alt : {msg.relative_alt / 1000:.2f} m"
                )

                print(
                    f"Velocity N   : {msg.vx / 100:.2f} m/s"
                )

                print(
                    f"Velocity E   : {msg.vy / 100:.2f} m/s"
                )

                print(
                    f"Velocity D   : {msg.vz / 100:.2f} m/s"
                )

                print("---------------------------------------------")


            # ------------------------------------------------
            # GET ORIGINAL MAVLink PACKET
            # ------------------------------------------------

            buf = msg.get_msgbuf()

            if buf:

                # Forward to Mission Planner
                try:

                    local_sock.sendto(
                        buf,
                        MP_ADDR
                    )

                except Exception as e:

                    print(
                        f"[ROUTER] MP forwarding error: {e}"
                    )


                # Forward to your script
                try:

                    local_sock.sendto(
                        buf,
                        SCRIPT_ADDR
                    )

                except Exception as e:

                    print(
                        f"[ROUTER] Script forwarding error: {e}"
                    )


        # ----------------------------------------------------
        # STATUS EVERY 5 SECONDS
        # ----------------------------------------------------

        current_time = time.time()

        if current_time - last_status_time >= 5:

            print("")
            print("============== ROUTER STATUS ==============")

            print(
                f"Total MAVLink messages : {message_count}"
            )

            print(
                f"GPS_RAW_INT received   : {gps_raw_count}"
            )

            print(
                f"GLOBAL_POSITION_INT    : {global_pos_count}"
            )

            print(
                f"Mission Planner        : "
                f"{MP_ADDR[0]}:{MP_ADDR[1]}"
            )

            print(
                f"Script                 : "
                f"{SCRIPT_ADDR[0]}:{SCRIPT_ADDR[1]}"
            )

            print("============================================")
            print("")

            last_status_time = current_time


        # Prevent CPU from running at 100%
        time.sleep(0.001)


except KeyboardInterrupt:

    print("")
    print("[ROUTER] Ctrl+C received.")
    print("[ROUTER] Shutting down...")


finally:

    try:
        local_sock.close()
    except:
        pass

    print("[ROUTER] Router stopped.")