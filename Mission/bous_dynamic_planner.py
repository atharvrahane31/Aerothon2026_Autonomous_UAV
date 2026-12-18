#!/usr/bin/env python3
import math
from typing import List, Tuple

class GeofenceBoustrophedonPlanner:
    def __init__(self, global_fence_coords: List[Tuple[float, float]],
                 track_spacing_meters: float = 12.0,
                 margin_meters: float = 5.0):
        self.raw_fence = global_fence_coords
        self.spacing_m = track_spacing_meters
        self.margin_m = max(2.5, margin_meters)

        if len(self.raw_fence) < 3:
            raise ValueError("Geofence must contain at least 3 vertices.")

        self.ref_lat = self.raw_fence[0][0]
        self.ref_lon = self.raw_fence[0][1]

        self.poly_xy = [self._latlon_to_xy(lat, lon) for lat, lon in self.raw_fence]
        self.buffered_poly = self._shrink_polygon(self.poly_xy, self.margin_m)

    def _latlon_to_xy(self, lat: float, lon: float) -> Tuple[float, float]:
        dn = (lat - self.ref_lat) * 111320.0
        de = (lon - self.ref_lon) * (40075000.0 * math.cos(math.radians(self.ref_lat)) / 360.0)
        return (dn, de)

    def _xy_to_latlon(self, n: float, e: float) -> Tuple[float, float]:
        lat = self.ref_lat + (n / 111320.0)
        lon = self.ref_lon + (e / (40075000.0 * math.cos(math.radians(self.ref_lat)) / 360.0))
        return (lat, lon)

    def _point_in_polygon(self, n: float, e: float, poly: List[Tuple[float, float]]) -> bool:
        inside = False
        n_pts = len(poly)
        p1n, p1e = poly[0]
        for i in range(n_pts + 1):
            p2n, p2e = poly[i % n_pts]
            if e > min(p1e, p2e) and e <= max(p1e, p2e):
                if n <= max(p1n, p2n):
                    if p1e != p2e:
                        xinters = (e - p1e) * (p2n - p1n) / (p2e - p1e) + p1n
                    if p1n == p2n or n <= xinters:
                        inside = not inside
            p1n, p1e = p2n, p2e
        return inside

    def _shrink_polygon(self, poly: List[Tuple[float, float]], margin: float) -> List[Tuple[float, float]]:
        cn = sum(p[0] for p in poly) / len(poly)
        ce = sum(p[1] for p in poly) / len(poly)
        shrunk = []
        for n, e in poly:
            dn = cn - n
            de = ce - e
            dist = math.hypot(dn, de)
            if dist <= margin:
                shrunk.append((n + dn * 0.5, e + de * 0.5))
            else:
                scale = margin / dist
                shrunk.append((n + dn * scale, e + de * scale))
        return shrunk

    def _get_line_intersections_with_poly(self, origin: Tuple[float, float],
                                          direction: Tuple[float, float],
                                          poly: List[Tuple[float, float]]) -> List[float]:
        on, oe = origin
        dn, de = direction
        intersections = []

        for i in range(len(poly)):
            p1n, p1e = poly[i]
            p2n, p2e = poly[(i + 1) % len(poly)]
            vn = p2n - p1n
            ve = p2e - p1e

            denom = dn * ve - de * vn
            if abs(denom) < 1e-6:
                continue

            t = ((p1n - on) * ve - (p1e - oe) * vn) / denom
            u = ((p1n - on) * de - (p1e - oe) * dn) / denom

            if 0.0 <= u <= 1.0:
                intersections.append(t)

        intersections.sort()
        return intersections

    def _get_opposite_fence_vector(self, drone_pos: Tuple[float, float],
                                   fwd_dir: Tuple[float, float]) -> Tuple[float, float]:
        """
        Finds the orientation of the boundary fence wall opposite from Home.
        """
        poly = self.buffered_poly
        on, oe = drone_pos
        dn, de = fwd_dir

        best_t = -1.0
        best_seg = (poly[0], poly[1])

        for i in range(len(poly)):
            p1 = poly[i]
            p2 = poly[(i + 1) % len(poly)]
            vn = p2[0] - p1[0]
            ve = p2[1] - p1[1]

            denom = dn * ve - de * vn
            if abs(denom) < 1e-6:
                continue

            t = ((p1[0] - on) * ve - (p1[1] - oe) * vn) / denom
            u = ((p1[0] - on) * de - (p1[1] - oe) * dn) / denom

            if 0.0 <= u <= 1.0 and t > 0.0:
                if t > best_t:
                    best_t = t
                    best_seg = (p1, p2)

        edge_n = best_seg[1][0] - best_seg[0][0]
        edge_e = best_seg[1][1] - best_seg[0][1]
        edge_len = math.hypot(edge_n, edge_e)

        if edge_len > 1e-3:
            return (edge_n / edge_len, edge_e / edge_len)
        return (-de, dn)

    def generate_forward_boustrophedon(self, drone_current_latlon: Tuple[float, float],
                                       home_latlon: Tuple[float, float]) -> List[Tuple[float, float]]:
        """
        Starts at the drone's position after gaining 10m height.
        Takes the closest left or right lateral point parallel to the opposite fence,
        then sweeps forward toward the opposite fence wall.
        """
        poly = self.buffered_poly
        drone_n, drone_e = self._latlon_to_xy(drone_current_latlon[0], drone_current_latlon[1])
        home_n, home_e = self._latlon_to_xy(home_latlon[0], home_latlon[1])

        # 1. Forward direction vector pointing from Home through 10m point into survey field
        fwd_n = drone_n - home_n
        fwd_e = drone_e - home_e
        dist_from_home = math.hypot(fwd_n, fwd_e)

        if dist_from_home < 1.0:
            cn = sum(p[0] for p in poly) / len(poly)
            ce = sum(p[1] for p in poly) / len(poly)
            fwd_n = cn - drone_n
            fwd_e = ce - drone_e
            dist_from_home = math.hypot(fwd_n, fwd_e)

        fwd_n /= dist_from_home
        fwd_e /= dist_from_home

        # 2. Get unit vector parallel to the opposite fence
        par_n, par_e = self._get_opposite_fence_vector((drone_n, drone_e), (fwd_n, fwd_e))

        # 3. Advance step vector pointing forward into the field (away from Home)
        step_n = -par_e
        step_e = par_n
        if (step_n * fwd_n + step_e * fwd_e) < 0:
            step_n, step_e = -step_n, -step_e

        # 4. Measure maximum depth toward the opposite fence
        fwd_inter = self._get_line_intersections_with_poly((drone_n, drone_e), (step_n, step_e), poly)
        max_depth = max([t for t in fwd_inter if t > 0], default=60.0)
        num_passes = max(2, int(max_depth / self.spacing_m))

        local_wps = []

        # 5. Track 0 passes DIRECTLY through the 10m drone position
        # Find intersections along the line parallel to the opposite fence
        first_lat_inter = self._get_line_intersections_with_poly((drone_n, drone_e), (par_n, par_e), poly)

        if len(first_lat_inter) >= 2:
            t_left = first_lat_inter[0]
            t_right = first_lat_inter[-1]

            pt_left = (drone_n + t_left * par_n, drone_e + t_left * par_e)
            pt_right = (drone_n + t_right * par_n, drone_e + t_right * par_e)

            d_left = math.hypot(pt_left[0] - drone_n, pt_left[1] - drone_e)
            d_right = math.hypot(pt_right[0] - drone_n, pt_right[1] - drone_e)

            # Start with whichever lateral point (left or right) is closer
            sweep_from_left = (d_left <= d_right)
        else:
            sweep_from_left = True

        # 6. Generate raster passes stepping FORWARD toward the opposite fence
        for i in range(num_passes + 1):
            offset = i * self.spacing_m
            origin_n = drone_n + offset * step_n
            origin_e = drone_e + offset * step_e

            lat_inter = self._get_line_intersections_with_poly((origin_n, origin_e), (par_n, par_e), poly)

            if len(lat_inter) >= 2:
                p_a = (origin_n + lat_inter[0] * par_n, origin_e + lat_inter[0] * par_e)
                p_b = (origin_n + lat_inter[-1] * par_n, origin_e + lat_inter[-1] * par_e)

                if sweep_from_left:
                    local_wps.extend([p_a, p_b])
                else:
                    local_wps.extend([p_b, p_a])

                sweep_from_left = not sweep_from_left

        # 7. Convert to GPS and ensure geofence containment
        final_gps = []
        cn = sum(p[0] for p in poly) / len(poly)
        ce = sum(p[1] for p in poly) / len(poly)

        for n, e in local_wps:
            if self._point_in_polygon(n, e, self.poly_xy):
                final_gps.append(self._xy_to_latlon(n, e))
            else:
                safe_n = n * 0.85 + cn * 0.15
                safe_e = e * 0.85 + ce * 0.15
                final_gps.append(self._xy_to_latlon(safe_n, safe_e))

        return final_gps

    def generate_reverse_boustrophedon(self, drone_current_latlon: Tuple[float, float],
                                       reference_exit_latlon: Tuple[float, float],
                                       reduced_spacing_meters: float = 6.0) -> List[Tuple[float, float]]:
        curr_n, curr_e = self._latlon_to_xy(drone_current_latlon[0], drone_current_latlon[1])
        exit_n, exit_e = self._latlon_to_xy(reference_exit_latlon[0], reference_exit_latlon[1])

        rev_n = exit_n - curr_n
        rev_e = exit_e - curr_e
        rev_dist = math.hypot(rev_n, rev_e)

        if rev_dist < 1e-3:
            rev_n, rev_e = -1.0, 0.0
            rev_dist = 40.0
        else:
            rev_n /= rev_dist
            rev_e /= rev_dist

        par_n = -rev_e
        par_e = rev_n

        num_passes = max(2, int(rev_dist / reduced_spacing_meters))
        local_wps = []
        sweep_from_left = True

        for i in range(num_passes + 1):
            offset = i * reduced_spacing_meters
            origin_n = curr_n + offset * rev_n
            origin_e = curr_e + offset * rev_e

            intersections = self._get_line_intersections_with_poly((origin_n, origin_e), (par_n, par_e), self.buffered_poly)
            if len(intersections) >= 2:
                pt_a = (origin_n + intersections[0] * par_n, origin_e + intersections[0] * par_e)
                pt_b = (origin_n + intersections[-1] * par_n, origin_e + intersections[-1] * par_e)

                if sweep_from_left:
                    local_wps.extend([pt_a, pt_b])
                else:
                    local_wps.extend([pt_b, pt_a])
                sweep_from_left = not sweep_from_left

        final_gps = []
        cn = sum(p[0] for p in self.buffered_poly) / len(self.buffered_poly)
        ce = sum(p[1] for p in self.buffered_poly) / len(self.buffered_poly)

        for n, e in local_wps:
            if self._point_in_polygon(n, e, self.poly_xy):
                final_gps.append(self._xy_to_latlon(n, e))
            else:
                safe_n = n * 0.85 + cn * 0.15
                safe_e = e * 0.85 + ce * 0.15
                final_gps.append(self._xy_to_latlon(safe_n, safe_e))

        return final_gps