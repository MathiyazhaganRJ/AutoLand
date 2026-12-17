"""TECS Auto-Land glide-slope, obstacle clearance, and QGC WPL 110 waypoint generator."""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple

import numpy as np

from terrain import along_and_cross_m, dest_point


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


@dataclass
class PlanResult:
    approach_bearing_deg: float
    target_sink_ms: float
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
    obstacles: List[Obstacle] | None = None,
    terrain_msl: List[float] | None = None,
) -> PlanResult:
    """Compute TECS approach geometry, glide profile, obstacle check, and Mission Planner waypoints."""
    obstacles = obstacles or []
    approach_brg = (landing_hdg_deg + 180.0) % 360.0
    if glide_angle_deg is not None and glide_angle_deg > 0.5:
        slope_deg = float(glide_angle_deg)
        target_sink = tecs_land_arspd * float(np.tan(np.radians(slope_deg)))
    else:
        target_sink = max(0.3, sink_factor * tecs_sink_max)
        slope_deg = float(np.degrees(np.arctan2(target_sink, tecs_land_arspd)))
    glide_ratio = tecs_land_arspd / max(0.2, target_sink)

    approach_dist = entry_agl * glide_ratio
    loiter_dist = approach_dist + max(100.0, 2.0 * loiter_radius_m)

    n_pts = 41
    dists = np.linspace(0.0, loiter_dist, n_pts)
    coords = [dest_point(td_lat, td_lon, approach_brg, float(d)) for d in dists]

    # Glide path relative to touchdown (pseudo_base_agl at d=0, linear up to entry_agl+pseudo_base_agl at approach_dist)
    glide_agl = pseudo_base_agl + np.minimum(dists, approach_dist) / glide_ratio

    # Terrain relative to touchdown MSL
    if terrain_msl and len(terrain_msl) == len(dists):
        td_msl = terrain_msl[0]
        terr_rel = np.array(terrain_msl, dtype=float) - td_msl
    else:
        terr_rel = np.zeros_like(dists)

    # Check terrain + obstacle clearance along approach corridor
    min_clear = float("inf")
    worst_note = ""
    for d, tr, gl in zip(dists, terr_rel, glide_agl):
        clr = float(gl - tr)
        if clr < min_clear:
            min_clear = clr
            if d > 10.0 and clr < clearance_margin_m:
                worst_note = f"Terrain clearance {clr:.1f}m < {clearance_margin_m:.0f}m at {d:.0f}m out"

    for obs in obstacles:
        along, cross = along_and_cross_m(td_lat, td_lon, approach_brg, obs.lat, obs.lon)
        if 0.0 <= along <= loiter_dist and cross <= (corridor_half_w_m + obs.radius_m):
            idx = int(np.argmin(np.abs(dists - along)))
            obs_top_rel = float(terr_rel[idx] + obs.height_agl)
            clr = float(glide_agl[idx] - obs_top_rel)
            if clr < min_clear:
                min_clear = clr
            if clr < clearance_margin_m:
                worst_note = (
                    f"CONFLICT: {obs.name} ({obs.height_agl:.0f}m AGL at {along:.0f}m) -> "
                    f"clearance={clr:.1f}m (need {clearance_margin_m:.0f}m). Increase Entry Alt or steepen/shift!"
                )

    if not worst_note:
        worst_note = f"CLEAR: Min clearance = {min_clear:.1f} m above terrain & obstacles."

    entry_alt = pseudo_base_agl + entry_agl
    l_lat, l_lon = dest_point(td_lat, td_lon, approach_brg, loiter_dist)
    f_lat, f_lon = dest_point(td_lat, td_lon, approach_brg, approach_dist)

    waypoints = [
        WaypointItem(1, 189, "DO_LAND_START", l_lat, l_lon, entry_alt),
        WaypointItem(2, 31, "NAV_LOITER_TO_ALT", l_lat, l_lon, entry_alt, p2=loiter_radius_m),
        WaypointItem(3, 16, "NAV_WAYPOINT", f_lat, f_lon, entry_alt),
        WaypointItem(4, 21, "NAV_LAND", td_lat, td_lon, pseudo_base_agl),
    ]

    return PlanResult(
        approach_bearing_deg=approach_brg,
        target_sink_ms=target_sink,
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
    )


def export_qgc_waypoints(home_lat: float, home_lon: float, waypoints: List[WaypointItem], out_path: str) -> int:
    """Write Mission Planner / QGC WPL 110 .waypoints file."""
    lines = ["QGC WPL 110"]
    # Seq 0: Home (MAV_CMD_NAV_WAYPOINT = 16, frame 0)
    lines.append(f"0\t1\t0\t16\t0\t0\t0\t0\t{home_lat:.7f}\t{home_lon:.7f}\t0.00\t1")
    for wp in waypoints:
        lines.append(
            f"{wp.seq}\t0\t3\t{wp.cmd}\t{wp.p1:.1f}\t{wp.p2:.1f}\t{wp.p3:.1f}\t{wp.p4:.1f}\t"
            f"{wp.lat:.7f}\t{wp.lon:.7f}\t{wp.alt_agl:.2f}\t1"
        )
    with open(out_path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")
    return len(waypoints)

