#!/usr/bin/env python3
import time
from typing import Tuple, List

class LidarCorridorNavigator:
    def __init__(self,
                 nominal_speed_mps: float = 0.40,
                 corridor_width_m: float = 3.5,
                 max_wall_dist_m: float = 4.0,       # Distance threshold to consider a wall "ended"
                 front_obstacle_dist_m: float = 2.0,
                 critical_stop_dist_m: float = 1.1,
                 min_side_clearance_m: float = 0.75,
                 kp_lateral: float = 0.60,
                 max_lateral_speed_mps: float = 0.50,
                 avoid_lateral_speed_mps: float = 0.45,
                 kp_yaw: float = 0.35,
                 max_yaw_rate: float = 0.25,
                 max_data_age_sec: float = 1.0):
        
        self.cruise_speed = nominal_speed_mps
        self.corridor_width = corridor_width_m
        self.max_wall_dist = max_wall_dist_m
        self.front_obstacle_dist = front_obstacle_dist_m
        self.critical_stop_dist = critical_stop_dist_m
        self.min_side_clearance = min_side_clearance_m
        
        self.kp_lateral = kp_lateral
        self.max_lat_spd = max_lateral_speed_mps
        self.avoid_lat_spd = avoid_lateral_speed_mps
        self.kp_yaw = kp_yaw
        self.max_yaw_rate = max_yaw_rate
        self.max_data_age = max_data_age_sec
        
        self.exit_counter = 0
        self.has_entered_corridor = False

    def reset_state(self):
        """Call this before starting a new corridor phase to reset entrance/exit flags."""
        self.exit_counter = 0
        self.has_entered_corridor = False

    def _is_fresh(self, timestamp: float, now: float) -> bool:
        return (now - timestamp) < self.max_data_age

    def is_sensor_healthy(self, timestamps: List[float]) -> bool:
        now = time.time()
        recent_updates = sum(1 for idx in [0, 1, 2, 6, 7] if self._is_fresh(timestamps[idx], now))
        return recent_updates >= 1

    def check_corridor_exit(self, sectors: List[float], timestamps: List[float]) -> Tuple[bool, str]:
        """
        Detects if the drone has exited the corridor.
        Must FIRST enter the corridor (detect lateral walls), and THEN lose them to trigger an exit.
        """
        now = time.time()
        
        if not self.is_sensor_healthy(timestamps):
            return False, "NO LIDAR DATA DETECTED"

        d_r = sectors[2] if self._is_fresh(timestamps[2], now) else 65535.0
        d_l = sectors[6] if self._is_fresh(timestamps[6], now) else 65535.0

        r_valid = d_r <= self.max_wall_dist
        l_valid = d_l <= self.max_wall_dist

        # 1. Entrance Logic: Drone must see at least one wall to confirm it is inside
        if (r_valid or l_valid) and not self.has_entered_corridor:
            self.has_entered_corridor = True

        # 2. Exit Logic: Trigger if we have successfully entered first AND both walls disappear > 4m
        if self.has_entered_corridor and not r_valid and not l_valid:
            self.exit_counter += 1
            # 4 consecutive frames required to prevent a small gap in the pipe from tricking it
            if self.exit_counter >= 4:  
                return True, "WALLS ENDED (>4m OR OUT OF RANGE)"
        else:
            self.exit_counter = 0

        if not self.has_entered_corridor:
            return False, "APPROACHING ENTRANCE"

        return False, "TRACKING WALLS"

    def compute_corridor_velocity(self, sectors: List[float], timestamps: List[float]) -> Tuple[float, float, float, str]:
        """
        Executes internal corridor collision avoidance and centering logic.
        """
        now = time.time()

        d_fwd = sectors[0] if self._is_fresh(timestamps[0], now) else 65535.0
        d_fr  = sectors[1] if self._is_fresh(timestamps[1], now) else 65535.0
        d_r   = sectors[2] if self._is_fresh(timestamps[2], now) else 65535.0
        d_l   = sectors[6] if self._is_fresh(timestamps[6], now) else 65535.0
        d_fl  = sectors[7] if self._is_fresh(timestamps[7], now) else 65535.0

        f_valid  = d_fwd < self.max_wall_dist
        fr_valid = d_fr < self.max_wall_dist
        r_valid  = d_r < self.max_wall_dist
        l_valid  = d_l < self.max_wall_dist
        fl_valid = d_fl < self.max_wall_dist

        forward_blocked = f_valid and (d_fwd < self.front_obstacle_dist)
        diag_pinch = (fl_valid and d_fl < 1.3) or (fr_valid and d_fr < 1.3)

        vx_cmd = self.cruise_speed
        vy_cmd = 0.0
        yaw_rate_cmd = 0.0
        action = "CRUISE"

        if forward_blocked or diag_pinch:
            if d_fwd < self.critical_stop_dist:
                vx_cmd = 0.0
                action = "OBSTACLE -> EMERGENCY BRAKE"
            else:
                vx_cmd = 0.10
                action = "OBSTACLE -> SLOWING"

            left_space = (d_fl if fl_valid else 4.0) + (d_l if l_valid else 2.0)
            right_space = (d_fr if fr_valid else 4.0) + (d_r if r_valid else 2.0)

            if right_space > left_space:
                if d_r > self.min_side_clearance:
                    vy_cmd = self.avoid_lat_spd
                    action += " | SLIDE RIGHT"
                else:
                    vy_cmd = 0.0
                    vx_cmd = 0.0
                    action += " | RIGHT PINCH"
            else:
                if d_l > self.min_side_clearance:
                    vy_cmd = -self.avoid_lat_spd
                    action += " | SLIDE LEFT"
                else:
                    vy_cmd = 0.0
                    vx_cmd = 0.0
                    action += " | LEFT PINCH"
        else:
            if l_valid and d_l < self.min_side_clearance:
                vy_cmd = self.max_lat_spd
                action = "PUSH OFF LEFT WALL"
            elif r_valid and d_r < self.min_side_clearance:
                vy_cmd = -self.max_lat_spd
                action = "PUSH OFF RIGHT WALL"
            elif l_valid and r_valid:
                error_lateral = d_r - d_l
                vy_cmd = self.kp_lateral * error_lateral
                action = "WALL CENTERING"
            elif l_valid and not r_valid:
                vy_cmd = self.kp_lateral * (1.75 - d_l)
                action = "LEFT WALL TRACKING"
            elif r_valid and not l_valid:
                vy_cmd = -self.kp_lateral * (1.75 - d_r)
                action = "RIGHT WALL TRACKING"

            vy_cmd = max(-self.max_lat_spd, min(self.max_lat_spd, vy_cmd))

            if fr_valid and fl_valid and abs(d_fr - d_fl) < 1.0:
                yaw_error = d_fr - d_fl
                yaw_rate_cmd = self.kp_yaw * yaw_error
                yaw_rate_cmd = max(-self.max_yaw_rate, min(self.max_yaw_rate, yaw_rate_cmd))

        return vx_cmd, vy_cmd, yaw_rate_cmd, action