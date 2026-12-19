"""Constraint-aware Skywriting (Text & SVG) Waypoint Generator for ArduPlane."""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Dict, List, Tuple

from planner import WaypointItem
from terrain import dest_point

# Single-stroke vector font on normalized [0..1] x [0..1] cell (y=0 bottom, y=1 top)
_FONT: Dict[str, List[List[Tuple[float, float]]]] = {
    "A": [[(0.0, 0.0), (0.5, 1.0), (1.0, 0.0)], [(0.2, 0.38), (0.8, 0.38)]],
    "B": [[(0.0, 0.0), (0.0, 1.0), (0.65, 1.0), (0.85, 0.85), (0.85, 0.65), (0.65, 0.52), (0.0, 0.52)],
          [(0.65, 0.52), (0.9, 0.38), (0.9, 0.14), (0.65, 0.0), (0.0, 0.0)]],
    "C": [[(0.9, 0.82), (0.65, 1.0), (0.25, 1.0), (0.0, 0.75), (0.0, 0.25), (0.25, 0.0), (0.65, 0.0), (0.9, 0.18)]],
    "D": [[(0.0, 0.0), (0.0, 1.0), (0.6, 1.0), (0.9, 0.75), (0.9, 0.25), (0.6, 0.0), (0.0, 0.0)]],
    "E": [[(0.9, 1.0), (0.0, 1.0), (0.0, 0.0), (0.9, 0.0)], [(0.0, 0.5), (0.7, 0.5)]],
    "F": [[(0.9, 1.0), (0.0, 1.0), (0.0, 0.0)], [(0.0, 0.52), (0.7, 0.52)]],
    "G": [[(0.9, 0.82), (0.65, 1.0), (0.25, 1.0), (0.0, 0.75), (0.0, 0.25), (0.25, 0.0), (0.75, 0.0), (0.9, 0.2), (0.9, 0.48), (0.5, 0.48)]],
    "H": [[(0.0, 0.0), (0.0, 1.0)], [(1.0, 1.0), (1.0, 0.0)], [(0.0, 0.5), (1.0, 0.5)]],
    "I": [[(0.2, 1.0), (0.8, 1.0)], [(0.5, 1.0), (0.5, 0.0)], [(0.2, 0.0), (0.8, 0.0)]],
    "J": [[(0.15, 1.0), (0.85, 1.0), (0.85, 0.22), (0.6, 0.0), (0.25, 0.0), (0.0, 0.22)]],
    "K": [[(0.0, 0.0), (0.0, 1.0)], [(0.9, 1.0), (0.0, 0.45), (0.9, 0.0)]],
    "L": [[(0.0, 1.0), (0.0, 0.0), (0.9, 0.0)]],
    "M": [[(0.0, 0.0), (0.0, 1.0), (0.5, 0.35), (1.0, 1.0), (1.0, 0.0)]],
    "N": [[(0.0, 0.0), (0.0, 1.0), (1.0, 0.0), (1.0, 1.0)]],
    "O": [[(0.5, 1.0), (0.15, 0.85), (0.0, 0.5), (0.15, 0.15), (0.5, 0.0), (0.85, 0.15), (1.0, 0.5), (0.85, 0.85), (0.5, 1.0)]],
    "P": [[(0.0, 0.0), (0.0, 1.0), (0.7, 1.0), (0.9, 0.82), (0.9, 0.62), (0.7, 0.48), (0.0, 0.48)]],
    "Q": [[(0.5, 1.0), (0.15, 0.85), (0.0, 0.5), (0.15, 0.15), (0.5, 0.0), (0.85, 0.15), (1.0, 0.5), (0.85, 0.85), (0.5, 1.0)], [(0.6, 0.3), (1.0, -0.05)]],
    "R": [[(0.0, 0.0), (0.0, 1.0), (0.7, 1.0), (0.9, 0.82), (0.9, 0.62), (0.7, 0.48), (0.0, 0.48)], [(0.45, 0.48), (0.95, 0.0)]],
    "S": [[(0.9, 0.85), (0.65, 1.0), (0.25, 1.0), (0.05, 0.8), (0.15, 0.58), (0.75, 0.45), (0.92, 0.22), (0.7, 0.0), (0.25, 0.0), (0.0, 0.18)]],
    "T": [[(0.0, 1.0), (1.0, 1.0)], [(0.5, 1.0), (0.5, 0.0)]],
    "U": [[(0.0, 1.0), (0.0, 0.25), (0.25, 0.0), (0.75, 0.0), (1.0, 0.25), (1.0, 1.0)]],
    "V": [[(0.0, 1.0), (0.5, 0.0), (1.0, 1.0)]],
    "W": [[(0.0, 1.0), (0.25, 0.0), (0.5, 0.65), (0.75, 0.0), (1.0, 1.0)]],
    "X": [[(0.0, 1.0), (1.0, 0.0)], [(1.0, 1.0), (0.0, 0.0)]],
    "Y": [[(0.0, 1.0), (0.5, 0.5), (1.0, 1.0)], [(0.5, 0.5), (0.5, 0.0)]],
    "Z": [[(0.0, 1.0), (1.0, 1.0), (0.0, 0.0), (1.0, 0.0)]],
    "0": [[(0.5, 1.0), (0.15, 0.8), (0.15, 0.2), (0.5, 0.0), (0.85, 0.2), (0.85, 0.8), (0.5, 1.0)]],
    "1": [[(0.25, 0.8), (0.55, 1.0), (0.55, 0.0)], [(0.2, 0.0), (0.9, 0.0)]],
    "2": [[(0.1, 0.8), (0.35, 1.0), (0.75, 1.0), (0.9, 0.78), (0.75, 0.52), (0.05, 0.0), (0.95, 0.0)]],
    "3": [[(0.1, 0.85), (0.4, 1.0), (0.75, 1.0), (0.9, 0.78), (0.7, 0.54), (0.4, 0.54)],
          [(0.7, 0.54), (0.92, 0.32), (0.75, 0.0), (0.35, 0.0), (0.1, 0.16)]],
    "4": [[(0.75, 0.0), (0.75, 1.0), (0.05, 0.32), (0.95, 0.32)]],
    "5": [[(0.9, 1.0), (0.15, 1.0), (0.15, 0.56), (0.7, 0.56), (0.9, 0.36), (0.85, 0.12), (0.6, 0.0), (0.15, 0.0)]],
    "6": [[(0.8, 0.9), (0.5, 1.0), (0.15, 0.75), (0.1, 0.25), (0.35, 0.0), (0.75, 0.0), (0.9, 0.25), (0.75, 0.48), (0.15, 0.48)]],
    "7": [[(0.05, 1.0), (0.95, 1.0), (0.35, 0.0)]],
    "8": [[(0.5, 0.52), (0.2, 0.65), (0.2, 0.88), (0.5, 1.0), (0.8, 0.88), (0.8, 0.65), (0.5, 0.52),
           (0.15, 0.35), (0.15, 0.12), (0.5, 0.0), (0.85, 0.12), (0.85, 0.35), (0.5, 0.52)]],
    "9": [[(0.85, 0.52), (0.25, 0.52), (0.1, 0.75), (0.25, 1.0), (0.65, 1.0), (0.9, 0.75), (0.85, 0.25), (0.5, 0.0), (0.2, 0.1)]],
    "-": [[(0.2, 0.5), (0.8, 0.5)]],
    ".": [[(0.45, 0.0), (0.55, 0.0), (0.55, 0.08), (0.45, 0.08), (0.45, 0.0)]],
}


@dataclass
class SkyArtResult:
    waypoints: List[WaypointItem]
    ref_strokes_latlon: List[List[Tuple[float, float]]]
    r_min_m: float
    r_design_m: float
    recommended_min_height_m: float
    est_dist_m: float
    est_time_s: float
    warning_msg: str
    rec_wp_radius_m: int
    rec_lim_roll_cd: int
    rec_l1_period: int
    rec_loiter_rad_m: int
    rec_airspeed_ms: float


def min_turn_radius_m(airspeed_ms: float, max_bank_deg: float) -> float:
    """Compute fixed-wing minimum turn radius R = V^2 / (g * tan(bank))."""
    bank_rad = math.radians(max(10.0, min(70.0, max_bank_deg)))
    return (max(5.0, airspeed_ms) ** 2) / (9.80665 * math.tan(bank_rad))


def _text_to_local_strokes(text: str, height_m: float) -> List[List[Tuple[float, float]]]:
    """Convert text string into centered 2D strokes in meters (x=East, y=North)."""
    clean = text.upper()
    char_w = height_m * 0.65
    gap = height_m * 0.28
    total_w = max(char_w, len(clean) * (char_w + gap) - gap)
    x_cursor = -total_w * 0.5
    y_off = -height_m * 0.5

    strokes: List[List[Tuple[float, float]]] = []
    for ch in clean:
        if ch == " ":
            x_cursor += char_w + gap
            continue
        glyph = _FONT.get(ch)
        if glyph:
            for st in glyph:
                strokes.append([(x_cursor + px * char_w, y_off + py * height_m) for px, py in st])
        x_cursor += char_w + gap
    return strokes


def parse_svg_strokes(svg_text: str, target_height_m: float) -> List[List[Tuple[float, float]]]:
    """Parse SVG <path>, <polyline>, <polygon>, <line>, <rect>, <circle> into centered 2D strokes (m)."""
    root = ET.fromstring(svg_text)
    raw_strokes: List[List[Tuple[float, float]]] = []

    def _cubic(p0, p1, p2, p3, steps=8):
        pts = []
        for i in range(1, steps + 1):
            t = i / steps
            u = 1.0 - t
            x = (u**3) * p0[0] + 3 * (u**2) * t * p1[0] + 3 * u * (t**2) * p2[0] + (t**3) * p3[0]
            y = (u**3) * p0[1] + 3 * (u**2) * t * p1[1] + 3 * u * (t**2) * p2[1] + (t**3) * p3[1]
            pts.append((x, y))
        return pts

    def _quad(p0, p1, p2, steps=6):
        pts = []
        for i in range(1, steps + 1):
            t = i / steps
            u = 1.0 - t
            x = (u**2) * p0[0] + 2 * u * t * p1[0] + (t**2) * p2[0]
            y = (u**2) * p0[1] + 2 * u * t * p1[1] + (t**2) * p2[1]
            pts.append((x, y))
        return pts

    token_re = re.compile(r"[MmLlHhVvCcQqZz]|[-+]?(?:\d*\.\d+|\d+\.?)(?:[eE][-+]?\d+)?")

    for el in root.iter():
        tag = el.tag.split("}")[-1].lower()
        if tag == "path":
            d_attr = el.attrib.get("d", "")
            tokens = token_re.findall(d_attr)
            idx = 0
            cur = (0.0, 0.0)
            start = (0.0, 0.0)
            cmd = ""
            stroke: List[Tuple[float, float]] = []

            def _num():
                nonlocal idx
                val = float(tokens[idx])
                idx += 1
                return val

            while idx < len(tokens):
                tok = tokens[idx]
                if tok.isalpha():
                    cmd = tok
                    idx += 1
                    if cmd in ("Z", "z"):
                        if stroke and stroke[-1] != start:
                            stroke.append(start)
                        cur = start
                    continue
                if cmd in ("M", "m"):
                    if len(stroke) >= 2:
                        raw_strokes.append(stroke)
                    x, y = _num(), _num()
                    if cmd == "m":
                        x, y = cur[0] + x, cur[1] + y
                    cur = (x, y)
                    start = cur
                    stroke = [cur]
                    cmd = "L" if cmd == "M" else "l"
                elif cmd in ("L", "l"):
                    x, y = _num(), _num()
                    if cmd == "l":
                        x, y = cur[0] + x, cur[1] + y
                    cur = (x, y)
                    stroke.append(cur)
                elif cmd in ("H", "h"):
                    x = _num()
                    cur = (x if cmd == "H" else cur[0] + x, cur[1])
                    stroke.append(cur)
                elif cmd in ("V", "v"):
                    y = _num()
                    cur = (cur[0], y if cmd == "V" else cur[1] + y)
                    stroke.append(cur)
                elif cmd in ("C", "c"):
                    x1, y1, x2, y2, x, y = _num(), _num(), _num(), _num(), _num(), _num()
                    if cmd == "c":
                        x1, y1 = cur[0] + x1, cur[1] + y1
                        x2, y2 = cur[0] + x2, cur[1] + y2
                        x, y = cur[0] + x, cur[1] + y
                    stroke.extend(_cubic(cur, (x1, y1), (x2, y2), (x, y)))
                    cur = (x, y)
                elif cmd in ("Q", "q"):
                    x1, y1, x, y = _num(), _num(), _num(), _num()
                    if cmd == "q":
                        x1, y1 = cur[0] + x1, cur[1] + y1
                        x, y = cur[0] + x, cur[1] + y
                    stroke.extend(_quad(cur, (x1, y1), (x, y)))
                    cur = (x, y)
                else:
                    idx += 1
            if len(stroke) >= 2:
                raw_strokes.append(stroke)
        elif tag in ("polyline", "polygon"):
            nums = [float(v) for v in re.findall(r"[-+]?(?:\d*\.\d+|\d+\.?)", el.attrib.get("points", ""))]
            pts = [(nums[i], nums[i + 1]) for i in range(0, len(nums) - 1, 2)]
            if tag == "polygon" and len(pts) >= 2:
                pts.append(pts[0])
            if len(pts) >= 2:
                raw_strokes.append(pts)
        elif tag == "line":
            raw_strokes.append([
                (float(el.attrib.get("x1", 0)), float(el.attrib.get("y1", 0))),
                (float(el.attrib.get("x2", 0)), float(el.attrib.get("y2", 0))),
            ])
        elif tag == "rect":
            x, y = float(el.attrib.get("x", 0)), float(el.attrib.get("y", 0))
            w, h = float(el.attrib.get("width", 0)), float(el.attrib.get("height", 0))
            if w > 0 and h > 0:
                raw_strokes.append([(x, y), (x + w, y), (x + w, y + h), (x, y + h), (x, y)])
        elif tag == "circle":
            cx, cy, r = float(el.attrib.get("cx", 0)), float(el.attrib.get("cy", 0)), float(el.attrib.get("r", 0))
            if r > 0:
                raw_strokes.append([(cx + r * math.cos(a), cy + r * math.sin(a)) for a in [i * math.pi / 8 for i in range(17)]])

    if not raw_strokes:
        return []
    all_x = [p[0] for st in raw_strokes for p in st]
    all_y = [p[1] for st in raw_strokes for p in st]
    cx = 0.5 * (min(all_x) + max(all_x))
    cy = 0.5 * (min(all_y) + max(all_y))
    span_y = max(1e-6, max(all_y) - min(all_y))
    scale = target_height_m / span_y
    # Flip SVG Y-down to North-up
    return [[((p[0] - cx) * scale, (cy - p[1]) * scale) for p in st] for st in raw_strokes]


def _to_latlon(center_lat: float, center_lon: float, rot_deg: float, x_m: float, y_m: float) -> Tuple[float, float]:
    """Rotate local (East x_m, North y_m) by rot_deg clockwise and project from center."""
    rad = math.radians(rot_deg)
    # Standard ENU rotation clockwise by rot_deg
    east = x_m * math.cos(rad) + y_m * math.sin(rad)
    north = -x_m * math.sin(rad) + y_m * math.cos(rad)
    d = math.hypot(east, north)
    if d < 0.05:
        return center_lat, center_lon
    brg = (math.degrees(math.atan2(east, north)) + 360.0) % 360.0
    return dest_point(center_lat, center_lon, brg, d)


def _teardrop_corner(
    p_prev: Tuple[float, float],
    p_corner: Tuple[float, float],
    p_next: Tuple[float, float],
    r_design: float,
) -> List[Tuple[float, float]]:
    """Insert a 270-deg teardrop turn-out loop outside a sharp corner so fixed-wing aligns cleanly."""
    v1 = (p_corner[0] - p_prev[0], p_corner[1] - p_prev[1])
    v2 = (p_next[0] - p_corner[0], p_next[1] - p_corner[1])
    n1, n2 = math.hypot(*v1), math.hypot(*v2)
    if n1 < 1.0 or n2 < 1.0:
        return [p_corner]
    u1 = (v1[0] / n1, v1[1] / n1)
    u2 = (v2[0] / n2, v2[1] / n2)
    dot = max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1]))
    ang_deg = math.degrees(math.acos(dot))
    if ang_deg < 75.0:
        return [p_corner]

    # Extend past corner along incoming heading, swing wide by 2*R_design, re-enter along outgoing heading
    cross = u1[0] * u2[1] - u1[1] * u2[0]
    side = 1.0 if cross >= 0 else -1.0
    perp1 = (-u1[1] * side, u1[0] * side)
    out1 = (p_corner[0] + u1[0] * r_design * 1.1, p_corner[1] + u1[1] * r_design * 1.1)
    apex = (out1[0] - perp1[0] * r_design * 1.6, out1[1] - perp1[1] * r_design * 1.6)
    lead_in = (p_corner[0] - u2[0] * r_design * 0.9, p_corner[1] - u2[1] * r_design * 0.9)
    return [p_corner, out1, apex, lead_in]


def compile_sky_art(
    strokes: List[List[Tuple[float, float]]],
    center_lat: float,
    center_lon: float,
    altitude_m: float,
    heading_deg: float,
    airspeed_ms: float,
    max_bank_deg: float,
    height_m: float,
    teardrop_corners: bool = True,
    smoke_servo_ch: int = 0,
    smoke_pwm_on: int = 1900,
    smoke_pwm_off: int = 1100,
    alt_frame: int = 10,
) -> SkyArtResult:
    """Convert 2D strokes (m) into turn-radius-constrained ArduPlane waypoints."""
    r_min = min_turn_radius_m(airspeed_ms, max_bank_deg)
    r_design = 1.2 * r_min
    rec_min_h = 6.0 * r_design

    ref_latlon = [[_to_latlon(center_lat, center_lon, heading_deg, p[0], p[1]) for p in st] for st in strokes]

    wps: List[WaypointItem] = []
    seq = 1
    total_dist = 0.0
    prev_xy: Tuple[float, float] | None = None

    def _add_wp(x: float, y: float, name: str = "NAV_WAYPOINT"):
        nonlocal seq, total_dist, prev_xy
        if prev_xy is not None:
            d = math.hypot(x - prev_xy[0], y - prev_xy[1])
            if d < 12.0:
                return
            total_dist += d
        lat, lon = _to_latlon(center_lat, center_lon, heading_deg, x, y)
        wps.append(WaypointItem(seq, 16, name, lat, lon, altitude_m, frame=alt_frame))
        seq += 1
        prev_xy = (x, y)

    def _add_servo(pwm: int):
        nonlocal seq
        if smoke_servo_ch <= 0:
            return
        lat, lon = (wps[-1].lat, wps[-1].lon) if wps else (center_lat, center_lon)
        wps.append(WaypointItem(seq, 183, "DO_SET_SERVO", lat, lon, 0.0, p1=float(smoke_servo_ch), p2=float(pwm), frame=0))
        seq += 1

    min_spacing = max(25.0, 0.8 * r_design)
    for s_idx, st in enumerate(strokes):
        if len(st) < 2:
            continue
        # Smooth transition from previous stroke end with R_design standoff
        if s_idx > 0 and prev_xy is not None:
            dx = st[0][0] - prev_xy[0]
            dy = st[0][1] - prev_xy[1]
            d_jump = math.hypot(dx, dy)
            if d_jump > 1.0:
                ux, uy = dx / d_jump, dy / d_jump
                if d_jump < 2.2 * r_design:
                    # Insert lateral swing-out so plane turns cleanly onto new stroke
                    mid_x = 0.5 * (prev_xy[0] + st[0][0]) - uy * r_design * 1.4
                    mid_y = 0.5 * (prev_xy[1] + st[0][1]) + ux * r_design * 1.4
                    _add_wp(mid_x, mid_y, "TRANSIT_ARC")

        _add_wp(st[0][0], st[0][1], "STROKE_START")
        _add_servo(smoke_pwm_on)

        for i in range(1, len(st) - 1):
            p0, p1, p2 = st[i - 1], st[i], st[i + 1]
            if teardrop_corners:
                tpts = _teardrop_corner(p0, p1, p2, r_design)
                if len(tpts) > 1:
                    _add_wp(tpts[0][0], tpts[0][1], "NAV_WAYPOINT")
                    _add_servo(smoke_pwm_off)
                    for tp in tpts[1:]:
                        _add_wp(tp[0], tp[1], "NAV_WAYPOINT")
                    _add_servo(smoke_pwm_on)
                else:
                    _add_wp(tpts[0][0], tpts[0][1], "NAV_WAYPOINT")
            else:
                if math.hypot(p1[0] - prev_xy[0], p1[1] - prev_xy[1]) >= min_spacing:
                    _add_wp(p1[0], p1[1], "NAV_WAYPOINT")

        _add_wp(st[-1][0], st[-1][1], "STROKE_END")
        _add_servo(smoke_pwm_off)

    est_time = total_dist / max(5.0, airspeed_ms)
    warn = ""
    if not strokes:
        warn = "No valid strokes found."
    elif height_m < rec_min_h:
        warn = f"WARNING: Height {height_m:.0f}m < recommended {rec_min_h:.0f}m (6×R_design) — letters may smear!"
    else:
        warn = f"OK: {len(wps)} WPs | R_min={r_min:.0f}m (R_design={r_design:.0f}m) | {total_dist:.0f}m ({est_time/60:.1f} min)"

    rec_wp_rad = max(15, min(35, int(round(0.45 * r_min))))
    rec_roll_cd = int(round(max(10.0, min(70.0, max_bank_deg)) * 100))
    rec_l1 = 14 if r_min < 30.0 else 16
    rec_loiter = max(40, int(round(r_design)))

    return SkyArtResult(
        waypoints=wps,
        ref_strokes_latlon=ref_latlon,
        r_min_m=r_min,
        r_design_m=r_design,
        recommended_min_height_m=rec_min_h,
        est_dist_m=total_dist,
        est_time_s=est_time,
        warning_msg=warn,
        rec_wp_radius_m=rec_wp_rad,
        rec_lim_roll_cd=rec_roll_cd,
        rec_l1_period=rec_l1,
        rec_loiter_rad_m=rec_loiter,
        rec_airspeed_ms=float(airspeed_ms),
    )


def generate_text_sky_art(
    text: str,
    center_lat: float,
    center_lon: float,
    altitude_m: float,
    heading_deg: float,
    airspeed_ms: float,
    max_bank_deg: float,
    height_m: float,
    teardrop_corners: bool = True,
    smoke_servo_ch: int = 0,
    smoke_pwm_on: int = 1900,
    smoke_pwm_off: int = 1100,
    alt_frame: int = 10,
) -> SkyArtResult:
    strokes = _text_to_local_strokes(text, height_m)
    return compile_sky_art(
        strokes, center_lat, center_lon, altitude_m, heading_deg, airspeed_ms,
        max_bank_deg, height_m, teardrop_corners, smoke_servo_ch, smoke_pwm_on, smoke_pwm_off, alt_frame,
    )

