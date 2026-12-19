"""TECS Auto-Land glide-slope, obstacle clearance, and QGC WPL 110 waypoint generator."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Tuple

import numpy as np

from terrain import along_and_cross_m, dest_point, local_xy_m


@dataclass
class Obstacle:
    lat: float
    lon: float
    height_agl: float
    radius_m: float = 25.0
    name: str = "Obs"


@dataclass
class WaypointItem:
    seq: int
    cmd: int
    cmd_name: str
    lat: float
    lon: float
    alt_agl: float
    p1: float = 0.0
    p2: float = 0.0
    p3: float = 0.0
    p4: float = 0.0
    frame: int = 3


@dataclass
class PlanResult:
    approach_bearing_deg: float
    target_sink_ms: float
    groundspeed_ms: float
    headwind_ms: float
    crosswind_ms: float
    glide_ratio: float
    slope_deg: float
    approach_dist_m: float
    loiter_dist_m: float
    waypoints: List[WaypointItem]
    sample_dists_m: np.ndarray
    sample_coords: List[Tuple[float, float]]
    glide_agl: np.ndarray
    min_clearance_m: float
    conflict_msg: str
    runway_poly: List[Tuple[float, float]]
    corridor_poly: List[Tuple[float, float]]
    flare_start_agl: float
    flare_dist_m: float
    flare_point: Tuple[float, float]
    undershoot_m: float
    overshoot_m: float
    dispersion_poly: List[Tuple[float, float]]


def compute_autoland_plan(
    td_lat: float,
    td_lon: float,
    landing_hdg_deg: float,
    tecs_land_arspd: float,
    tecs_sink_max: float,
    entry_agl: float,
    pseudo_base_agl: float = 0.0,
    sink_factor: float = 0.70,
    glide_angle_deg: float | None = None,
    loiter_radius_m: float = 60.0,
    corridor_half_w_m: float = 60.0,
    clearance_margin_m: float = 15.0,
    wind_speed_ms: float = 0.0,
    wind_dir_deg: float = 0.0,
    pattern_enabled: bool = False,
    pattern_side: str = "left",
    pattern_width_m: float = 150.0,
    runway_len_m: float = 100.0,
    runway_width_m: float = 20.0,
    flare_alt_m: float = 3.0,
    flare_sec: float = 2.0,
    rngfnd_landing: bool = False,
    tecs_pitch_min_deg: float = -15.0,
    use_loiter: bool = True,
    obstacles: List[Obstacle] | None = None,
    terrain_msl: List[float] | None = None,
) -> PlanResult:
    """Compute TECS approach geometry, wind-corrected glide profile, traffic pattern, runway box, and waypoints."""
    obstacles = obstacles or []
    approach_brg = (landing_hdg_deg + 180.0) % 360.0

    # Wind correction (wind_dir_deg = meteorological direction wind blows FROM)
    wind_rel_rad = float(np.radians(wind_dir_deg - landing_hdg_deg))
    headwind_ms = float(wind_speed_ms * np.cos(wind_rel_rad))
    crosswind_ms = float(wind_speed_ms * np.sin(wind_rel_rad))
    groundspeed_ms = max(3.0, float(tecs_land_arspd) - headwind_ms)

    if glide_angle_deg is not None and glide_angle_deg > 0.5:
        slope_deg = float(glide_angle_deg)
        target_sink = groundspeed_ms * float(np.tan(np.radians(slope_deg)))
    else:
        target_sink = max(0.3, sink_factor * tecs_sink_max)
        slope_deg = float(np.degrees(np.arctan2(target_sink, groundspeed_ms)))
    glide_ratio = groundspeed_ms / max(0.2, target_sink)

    approach_dist = entry_agl * glide_ratio
    loiter_dist = approach_dist + max(100.0, 2.0 * loiter_radius_m)

    n_pts = 41
    dists = np.linspace(0.0, loiter_dist, n_pts)
    coords = [dest_point(td_lat, td_lon, approach_brg, float(d)) for d in dists]

    # Glide path relative to touchdown with flare curve near d=0
    flare_start_agl = max(0.5, float(flare_alt_m), target_sink * float(flare_sec))
    flare_dist_m = min(approach_dist * 0.45, flare_start_agl * glide_ratio)
    linear_glide = pseudo_base_agl + np.minimum(dists, approach_dist) / glide_ratio
    if flare_dist_m > 1.0:
        # Smooth quadratic flare blend below flare_dist_m
        t_flare = np.clip(dists / flare_dist_m, 0.0, 1.0)
        glide_agl = np.where(
            dists < flare_dist_m,
            pseudo_base_agl + (flare_start_agl * (t_flare ** 1.65)),
            linear_glide,
        )
    else:
        glide_agl = linear_glide

    # Undershoot / Overshoot dispersion estimate (baro +-2m or LiDAR +-0.3m, gust +-2 m/s, flare float)
    vert_err_m = 0.3 if rngfnd_landing else 2.0
    baro_err_m = vert_err_m * glide_ratio
    gust_err_m = min(entry_agl, 25.0) * (2.0 / max(0.3, target_sink)) * 0.5
    flare_float_m = groundspeed_ms * float(flare_sec) * 0.5
    undershoot_m = float(baro_err_m + gust_err_m)
    overshoot_m = float(baro_err_m + gust_err_m + flare_float_m)

    # Terrain relative to touchdown MSL
    if terrain_msl and len(terrain_msl) == len(dists):
        td_msl = terrain_msl[0]
        terr_rel = np.array(terrain_msl, dtype=float) - td_msl
    else:
        terr_rel = np.zeros_like(dists)

    # Check terrain + obstacle clearance along approach corridor & runway box
    min_clear = float("inf")
    worst_note = ""
    for d, tr, gl in zip(dists, terr_rel, glide_agl):
        clr = float(gl - tr)
        if clr < min_clear:
            min_clear = clr
            if d > 10.0 and clr < clearance_margin_m:
                worst_note = f"Terrain clearance {clr:.1f}m < {clearance_margin_m:.0f}m at {d:.0f}m out"

    rwy_half_w = max(2.0, runway_width_m * 0.5)
    for obs in obstacles:
        along, cross = along_and_cross_m(td_lat, td_lon, approach_brg, obs.lat, obs.lon)
        # Check runway box (ahead of touchdown: -runway_len_m <= along < 0)
        if -runway_len_m <= along < 0.0 and cross <= (rwy_half_w + obs.radius_m):
            clr = float(pseudo_base_agl - obs.height_agl)
            if clr <= min_clear:
                min_clear = clr
                worst_note = (
                    f"CONFLICT (RUNWAY): {obs.name} ({obs.height_agl:.0f}m AGL, {-along:.0f}m past TD) inside runway box!"
                )
        # Check go-around / abort climb corridor (+200 m past runway end at 5 deg climb)
        elif (-runway_len_m - 200.0) <= along < -runway_len_m and cross <= (corridor_half_w_m + obs.radius_m):
            dist_past_rwy = (-along) - runway_len_m
            go_around_alt = pseudo_base_agl + dist_past_rwy * float(np.tan(np.radians(5.0)))
            clr = float(go_around_alt - obs.height_agl)
            if clr <= min_clear:
                min_clear = clr
                if clr < clearance_margin_m and "RUNWAY" not in worst_note:
                    worst_note = (
                        f"CONFLICT (GO-AROUND): {obs.name} ({obs.height_agl:.0f}m AGL, {dist_past_rwy:.0f}m past rwy) -> clr={clr:.1f}m!"
                    )
        elif 0.0 <= along <= loiter_dist and cross <= (corridor_half_w_m + obs.radius_m):
            idx = int(np.argmin(np.abs(dists - along)))
            obs_top_rel = float(terr_rel[idx] + obs.height_agl)
            clr = float(glide_agl[idx] - obs_top_rel)
            if clr <= min_clear:
                min_clear = clr
                if clr < clearance_margin_m:
                    worst_note = (
                        f"CONFLICT: {obs.name} ({obs.height_agl:.0f}m AGL at {along:.0f}m) -> "
                        f"clearance={clr:.1f}m (need {clearance_margin_m:.0f}m). Increase Entry Alt or steepen/shift!"
                    )

    if not worst_note:
        if slope_deg > abs(tecs_pitch_min_deg):
            worst_note = (
                f"CONFLICT (PITCH): Slope {slope_deg:.1f} deg exceeds TECS_PITCH_MIN ({abs(tecs_pitch_min_deg):.0f} deg)!"
            )
        else:
            worst_note = f"CLEAR: Min clearance = {min_clear:.1f} m above terrain & obstacles."

    entry_alt = pseudo_base_agl + entry_agl
    f_lat, f_lon = dest_point(td_lat, td_lon, approach_brg, approach_dist)

    if pattern_enabled:
        side_brg = (landing_hdg_deg - 90.0) % 360.0 if pattern_side == "left" else (landing_hdg_deg + 90.0) % 360.0
        # Downwind Start abeam touchdown (offset laterally by pattern_width_m)
        dw_lat, dw_lon = dest_point(td_lat, td_lon, side_brg, pattern_width_m)
        # Base Turn point abeam Final Entry (approach_dist behind TD, offset laterally by pattern_width_m)
        bt_lat, bt_lon = dest_point(f_lat, f_lon, side_brg, pattern_width_m)
        loiter_signed = -loiter_radius_m if pattern_side == "left" else loiter_radius_m
        if use_loiter:
            waypoints = [
                WaypointItem(1, 189, "DO_LAND_START", dw_lat, dw_lon, entry_alt),
                WaypointItem(2, 31, "NAV_LOITER_TO_ALT", dw_lat, dw_lon, entry_alt, p2=loiter_signed),
                WaypointItem(3, 16, "NAV_WAYPOINT (BASE)", bt_lat, bt_lon, entry_alt),
                WaypointItem(4, 16, "NAV_WAYPOINT (FINAL)", f_lat, f_lon, entry_alt),
                WaypointItem(5, 21, "NAV_LAND", td_lat, td_lon, pseudo_base_agl),
            ]
        else:
            waypoints = [
                WaypointItem(1, 189, "DO_LAND_START", dw_lat, dw_lon, entry_alt),
                WaypointItem(2, 16, "NAV_WAYPOINT (DOWNWIND)", dw_lat, dw_lon, entry_alt),
                WaypointItem(3, 16, "NAV_WAYPOINT (BASE)", bt_lat, bt_lon, entry_alt),
                WaypointItem(4, 16, "NAV_WAYPOINT (FINAL)", f_lat, f_lon, entry_alt),
                WaypointItem(5, 21, "NAV_LAND", td_lat, td_lon, pseudo_base_agl),
            ]
        # Check obstacles against Downwind, Base, and Loiter circle
        for obs in obstacles:
            along_dw, cross_dw = along_and_cross_m(dw_lat, dw_lon, approach_brg, obs.lat, obs.lon)
            on_dw = (-loiter_radius_m <= along_dw <= approach_dist) and (cross_dw <= corridor_half_w_m + obs.radius_m)
            # Base leg runs from bt -> f_lat/f_lon (perpendicular to approach_brg)
            base_brg = (landing_hdg_deg + 90.0) % 360.0 if pattern_side == "left" else (landing_hdg_deg - 90.0) % 360.0
            along_bs, cross_bs = along_and_cross_m(bt_lat, bt_lon, base_brg, obs.lat, obs.lon)
            on_bs = (0.0 <= along_bs <= pattern_width_m) and (cross_bs <= corridor_half_w_m + obs.radius_m)
            # Loiter circle around dw_lat/dw_lon
            dist_loiter = (along_dw**2 + cross_dw**2) ** 0.5
            on_loiter = dist_loiter <= (loiter_radius_m + obs.radius_m + 15.0)
            if on_dw or on_bs or on_loiter:
                clr = float(entry_alt - obs.height_agl)
                if clr <= min_clear:
                    min_clear = clr
                if clr < clearance_margin_m and "RUNWAY" not in worst_note:
                    leg_lbl = "LOITER" if on_loiter else ("DOWNWIND" if on_dw else "BASE")
                    worst_note = (
                        f"CONFLICT ({leg_lbl}): {obs.name} ({obs.height_agl:.0f}m AGL) -> "
                        f"pattern clearance={clr:.1f}m (need {clearance_margin_m:.0f}m)!"
                    )
    else:
        if use_loiter:
            l_lat, l_lon = dest_point(td_lat, td_lon, approach_brg, loiter_dist)
            waypoints = [
                WaypointItem(1, 189, "DO_LAND_START", l_lat, l_lon, entry_alt),
                WaypointItem(2, 31, "NAV_LOITER_TO_ALT", l_lat, l_lon, entry_alt, p2=loiter_radius_m),
                WaypointItem(3, 16, "NAV_WAYPOINT", f_lat, f_lon, entry_alt),
                WaypointItem(4, 21, "NAV_LAND", td_lat, td_lon, pseudo_base_agl),
            ]
        else:
            waypoints = [
                WaypointItem(1, 189, "DO_LAND_START", f_lat, f_lon, entry_alt),
                WaypointItem(2, 16, "NAV_WAYPOINT (FINAL)", f_lat, f_lon, entry_alt),
                WaypointItem(3, 21, "NAV_LAND", td_lat, td_lon, pseudo_base_agl),
            ]

    # Runway box polygon (from TD extending runway_len_m along landing_hdg_deg, width runway_width_m)
    left_brg = (landing_hdg_deg - 90.0) % 360.0
    right_brg = (landing_hdg_deg + 90.0) % 360.0
    rwy_end_lat, rwy_end_lon = dest_point(td_lat, td_lon, landing_hdg_deg, runway_len_m)
    runway_poly = [
        dest_point(td_lat, td_lon, left_brg, rwy_half_w),
        dest_point(td_lat, td_lon, right_brg, rwy_half_w),
        dest_point(rwy_end_lat, rwy_end_lon, right_brg, rwy_half_w),
        dest_point(rwy_end_lat, rwy_end_lon, left_brg, rwy_half_w),
    ]

    # Touchdown dispersion box (-undershoot_m behind TD to +overshoot_m ahead of TD)
    disp_half_w = max(1.5, rwy_half_w * 0.8)
    u_lat, u_lon = dest_point(td_lat, td_lon, approach_brg, undershoot_m)
    o_lat, o_lon = dest_point(td_lat, td_lon, landing_hdg_deg, overshoot_m)
    dispersion_poly = [
        dest_point(u_lat, u_lon, left_brg, disp_half_w),
        dest_point(u_lat, u_lon, right_brg, disp_half_w),
        dest_point(o_lat, o_lon, right_brg, disp_half_w),
        dest_point(o_lat, o_lon, left_brg, disp_half_w),
    ]
    flare_point = dest_point(td_lat, td_lon, approach_brg, flare_dist_m)

    # Approach corridor polygon (from TD back to approach_dist, half-width corridor_half_w_m)
    corridor_poly = [
        dest_point(td_lat, td_lon, left_brg, corridor_half_w_m),
        dest_point(td_lat, td_lon, right_brg, corridor_half_w_m),
        dest_point(f_lat, f_lon, right_brg, corridor_half_w_m),
        dest_point(f_lat, f_lon, left_brg, corridor_half_w_m),
    ]

    return PlanResult(
        approach_bearing_deg=approach_brg,
        target_sink_ms=target_sink,
        groundspeed_ms=groundspeed_ms,
        headwind_ms=headwind_ms,
        crosswind_ms=crosswind_ms,
        glide_ratio=glide_ratio,
        slope_deg=slope_deg,
        approach_dist_m=approach_dist,
        loiter_dist_m=loiter_dist,
        waypoints=waypoints,
        sample_dists_m=dists,
        sample_coords=coords,
        glide_agl=glide_agl,
        min_clearance_m=min_clear,
        conflict_msg=worst_note,
        runway_poly=runway_poly,
        corridor_poly=corridor_poly,
        flare_start_agl=flare_start_agl,
        flare_dist_m=flare_dist_m,
        flare_point=flare_point,
        undershoot_m=undershoot_m,
        overshoot_m=overshoot_m,
        dispersion_poly=dispersion_poly,
    )


def find_best_heading(
    td_lat: float,
    td_lon: float,
    tecs_land_arspd: float,
    tecs_sink_max: float,
    entry_agl: float,
    pseudo_base_agl: float = 0.0,
    glide_angle_deg: float | None = None,
    loiter_radius_m: float = 60.0,
    corridor_half_w_m: float = 60.0,
    clearance_margin_m: float = 15.0,
    wind_speed_ms: float = 0.0,
    wind_dir_deg: float = 0.0,
    runway_len_m: float = 100.0,
    runway_width_m: float = 20.0,
    obstacles: List[Obstacle] | None = None,
) -> float:
    """Sweep 0-345 deg in 15 deg steps and return landing heading with best clearance + headwind score."""
    best_hdg = 0.0
    best_score = -1e9
    for hdg in range(0, 360, 15):
        res = compute_autoland_plan(
            td_lat=td_lat,
            td_lon=td_lon,
            landing_hdg_deg=float(hdg),
            tecs_land_arspd=tecs_land_arspd,
            tecs_sink_max=tecs_sink_max,
            entry_agl=entry_agl,
            pseudo_base_agl=pseudo_base_agl,
            glide_angle_deg=glide_angle_deg,
            loiter_radius_m=loiter_radius_m,
            corridor_half_w_m=corridor_half_w_m,
            clearance_margin_m=clearance_margin_m,
            wind_speed_ms=wind_speed_ms,
            wind_dir_deg=wind_dir_deg,
            runway_len_m=runway_len_m,
            runway_width_m=runway_width_m,
            obstacles=obstacles,
        )
        # Prefer clearance above margin, then headwind
        clr_score = min(res.min_clearance_m, clearance_margin_m + 10.0)
        score = clr_score * 10.0 + res.headwind_ms
        if score > best_score:
            best_score = score
            best_hdg = float(hdg)
    return best_hdg


def simulate_flight_track(
    waypoints: List[WaypointItem],
    airspeed_ms: float,
    max_bank_deg: float = 35.0,
) -> Tuple[List[Tuple[float, float]], float, int]:
    """Compute smooth turn-arc simulated flight track for given airspeed and max bank angle."""
    nav_wps = [w for w in waypoints if w.cmd not in (183, 177) and (abs(w.lat) > 0.001 or abs(w.lon) > 0.001)]
    r_min = (max(5.0, airspeed_ms) ** 2) / (9.80665 * math.tan(math.radians(max(10.0, min(70.0, max_bank_deg)))))
    if len(nav_wps) < 2:
        return [(w.lat, w.lon) for w in nav_wps], r_min, 0

    track: List[Tuple[float, float]] = []
    if nav_wps[0].cmd not in (17, 18, 19, 31):
        track.append((nav_wps[0].lat, nav_wps[0].lon))
    tight_turns = 0
    for i in range(0, len(nav_wps) - 1):
        p1 = nav_wps[i]
        p2 = nav_wps[i + 1]
        p0 = nav_wps[i - 1] if i > 0 else p1
        n1, e1 = local_xy_m(p1.lat, p1.lon, p0.lat, p0.lon)  # vector p1 -> p0
        n2, e2 = local_xy_m(p1.lat, p1.lon, p2.lat, p2.lon)  # vector p1 -> p2
        d1, d2 = math.hypot(n1, e1), math.hypot(n2, e2)
        # Simulate circular loiter orbit for LOITER_UNLIM / TURNS / TIME / TO_ALT
        if p1.cmd in (17, 18, 19, 31) and d2 >= 1.0:
            r_loit = abs(p1.p2) if abs(p1.p2) > 5.0 else r_min
            if r_loit < r_min:
                tight_turns += 1
            ccw = p1.p2 < 0
            out_ang = math.atan2(e2, n2)
            in_ang = math.atan2(-e1, -n1) if d1 >= 1.0 else out_ang
            # Radial angle from loiter center to tangent point on circle
            a_start = in_ang + (math.pi * 0.5 if ccw else -math.pi * 0.5)
            a_end = out_ang + (math.pi * 0.5 if ccw else -math.pi * 0.5)
            if ccw:
                sweep = (a_start - a_end) % (2.0 * math.pi)
                if sweep < 0.2:
                    sweep += 2.0 * math.pi
                # CCW in compass angle (East=pi/2, North=0) decreases azimuth angle
                da = -sweep - 2.0 * math.pi
            else:
                sweep = (a_end - a_start) % (2.0 * math.pi)
                if sweep < 0.2:
                    sweep += 2.0 * math.pi
                da = sweep + 2.0 * math.pi
            steps = 72
            for s in range(steps + 1):
                ang = a_start + da * (s / steps)
                pn = r_loit * math.cos(ang)
                pe = r_loit * math.sin(ang)
                brg = (math.degrees(math.atan2(pe, pn)) + 360.0) % 360.0
                track.append(dest_point(p1.lat, p1.lon, brg, r_loit))
            continue

        if i == 0:
            continue

        if d1 < 1.0 or d2 < 1.0:
            track.append((p1.lat, p1.lon))
            continue

        u1n, u1e = n1 / d1, e1 / d1
        u2n, u2e = n2 / d2, e2 / d2
        dot = max(-1.0, min(1.0, u1n * u2n + u1e * u2e))
        theta = math.acos(dot)  # interior angle between incoming and outgoing legs
        if theta > math.radians(172.0):
            track.append((p1.lat, p1.lon))
            continue

        # Sharp ~180 deg U-turn reversal: draw a smooth teardrop loop of radius r_min
        if theta < math.radians(12.0):
            tight_turns += 1
            # Swing out past p1 and laterally by 2*r_min, then rejoin p1->p2
            perpn, perpe = -u2e, u2n
            cen_n = -u2n * r_min + perpn * r_min
            cen_e = -u2e * r_min + perpe * r_min
            a0 = math.atan2(-perpe, -perpn)
            for s in range(17):
                ang = a0 - math.pi * 1.5 * (s / 16.0)
                pn = cen_n + r_min * math.cos(ang)
                pe = cen_e + r_min * math.sin(ang)
                d_pt = math.hypot(pn, pe)
                brg = (math.degrees(math.atan2(pe, pn)) + 360.0) % 360.0
                track.append(dest_point(p1.lat, p1.lon, brg, d_pt))
            continue

        # Tangent setback distance for circular fillet of radius r_min
        half_t = theta * 0.5
        tan_dist = r_min / max(0.05, math.tan(half_t))
        max_setback = min(d1, d2) * 0.48
        if tan_dist > max_setback:
            tight_turns += 1
            tan_dist = max_setback
        r_eff = tan_dist * math.tan(half_t)

        # Fillet entry & exit points in local NE around p1
        t1n, t1e = u1n * tan_dist, u1e * tan_dist
        t2n, t2e = u2n * tan_dist, u2e * tan_dist
        # Bisector points toward arc center
        bn, be = u1n + u2n, u1e + u2e
        bnorm = math.hypot(bn, be)
        if bnorm < 1e-6:
            track.append((p1.lat, p1.lon))
            continue
        c_dist = r_eff / max(0.05, math.sin(half_t))
        cn, ce = (bn / bnorm) * c_dist, (be / bnorm) * c_dist

        a1 = math.atan2(t1e - ce, t1n - cn)
        a2 = math.atan2(t2e - ce, t2n - cn)
        da = (a2 - a1 + math.pi) % (2.0 * math.pi) - math.pi

        steps = 16
        for s in range(steps + 1):
            ang = a1 + da * (s / steps)
            pn = cn + r_eff * math.cos(ang)
            pe = ce + r_eff * math.sin(ang)
            d_pt = math.hypot(pn, pe)
            brg = (math.degrees(math.atan2(pe, pn)) + 360.0) % 360.0
            track.append(dest_point(p1.lat, p1.lon, brg, d_pt))

    track.append((nav_wps[-1].lat, nav_wps[-1].lon))
    return track, r_min, tight_turns


def export_qgc_waypoints(
    home_lat: float,
    home_lon: float,
    waypoints: List[WaypointItem],
    out_path: str,
    mission_wps: List[WaypointItem] | None = None,
    home_msl: float = 0.0,
) -> int:
    """Write Mission Planner / QGC WPL 110 .waypoints file (optional cruise mission + Auto-Land)."""
    lines = ["QGC WPL 110"]
    # Seq 0: Home (MAV_CMD_NAV_WAYPOINT = 16, frame 0)
    lines.append(f"0\t1\t0\t16\t0\t0\t0\t0\t{home_lat:.7f}\t{home_lon:.7f}\t{home_msl:.2f}\t1")
    all_wps: List[WaypointItem] = []
    seq = 1
    for mw in (mission_wps or []):
        all_wps.append(WaypointItem(seq, mw.cmd, mw.cmd_name, mw.lat, mw.lon, mw.alt_agl, mw.p1, mw.p2, mw.p3, mw.p4, mw.frame))
        seq += 1
    for wp in waypoints:
        all_wps.append(WaypointItem(seq, wp.cmd, wp.cmd_name, wp.lat, wp.lon, wp.alt_agl, wp.p1, wp.p2, wp.p3, wp.p4, wp.frame))
        seq += 1
    for wp in all_wps:
        lines.append(
            f"{wp.seq}\t0\t{wp.frame}\t{wp.cmd}\t{wp.p1:.1f}\t{wp.p2:.1f}\t{wp.p3:.1f}\t{wp.p4:.1f}\t"
            f"{wp.lat:.7f}\t{wp.lon:.7f}\t{wp.alt_agl:.2f}\t1"
        )
    with open(out_path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")
    return len(all_wps)

