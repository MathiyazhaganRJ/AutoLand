"""Geodesy and terrain elevation profile fetcher (Open-Meteo / offline fallback)."""

from __future__ import annotations

import json
import math
import urllib.request
from typing import List, Tuple

EARTH_R = 6371000.0


def dest_point(lat: float, lon: float, bearing_deg: float, dist_m: float) -> Tuple[float, float]:
    """Return (lat, lon) at dist_m along bearing_deg from (lat, lon)."""
    if dist_m == 0.0:
        return lat, lon
    ang = dist_m / EARTH_R
    brg = math.radians(bearing_deg)
    lat1 = math.radians(lat)
    lon1 = math.radians(lon)

    lat2 = math.asin(math.sin(lat1) * math.cos(ang) + math.cos(lat1) * math.sin(ang) * math.cos(brg))
    lon2 = lon1 + math.atan2(
        math.sin(brg) * math.sin(ang) * math.cos(lat1),
        math.cos(ang) - math.sin(lat1) * math.sin(lat2),
    )
    return math.degrees(lat2), ((math.degrees(lon2) + 540.0) % 360.0) - 180.0


def local_xy_m(lat0: float, lon0: float, lat1: float, lon1: float) -> Tuple[float, float]:
    """Return local (North_m, East_m) from (lat0, lon0) to (lat1, lon1)."""
    dlat = math.radians(lat1 - lat0)
    dlon = math.radians(lon1 - lon0)
    north = dlat * EARTH_R
    east = dlon * EARTH_R * math.cos(math.radians((lat0 + lat1) * 0.5))
    return north, east


def along_and_cross_m(
    td_lat: float, td_lon: float, approach_bearing_deg: float, obs_lat: float, obs_lon: float
) -> Tuple[float, float]:
    """Return (dist_behind_td_m, cross_track_m) along the approach ray."""
    n, e = local_xy_m(td_lat, td_lon, obs_lat, obs_lon)
    brg = math.radians(approach_bearing_deg)
    ux, uy = math.cos(brg), math.sin(brg)  # North, East unit vector along approach
    along = n * ux + e * uy
    cross = abs(-n * uy + e * ux)
    return along, cross


def fetch_terrain_profile(points: List[Tuple[float, float]], default_msl: float = 0.0) -> Tuple[List[float], str]:
    """Fetch MSL elevations (m) for (lat, lon) points via Open-Meteo Elevation API."""
    if not points:
        return [], "empty"
    lats = ",".join(f"{p[0]:.6f}" for p in points)
    lons = ",".join(f"{p[1]:.6f}" for p in points)
    url = f"https://api.open-meteo.com/v1/elevation?latitude={lats}&longitude={lons}"
    try:
        req = urllib.request.Request(url, headers={"User-Agent": "ArduPlane-AutoLand-Planner/1.0"})
        with urllib.request.urlopen(req, timeout=5.0) as resp:
            data = json.loads(resp.read().decode("utf-8"))
        elev = data.get("elevation")
        if isinstance(elev, list) and len(elev) == len(points):
            return [float(x) for x in elev], "Open-Meteo DEM (Online)"
    except Exception:
        pass
    return [float(default_msl)] * len(points), "Offline Flat Fallback"

