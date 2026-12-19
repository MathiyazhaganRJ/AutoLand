"""ArduPlane Map-Based Auto-Land & Terrain Planner — Black/Grey/Green UI."""

from __future__ import annotations

import copy
import json
import math
import sys
from pathlib import Path
from typing import List, Optional

import numpy as np
from PySide6.QtCore import QObject, QThread, QTimer, QUrl, Signal, Slot
from PySide6.QtWebChannel import QWebChannel
from PySide6.QtWebEngineCore import QWebEngineSettings
from PySide6.QtWebEngineWidgets import QWebEngineView
from PySide6.QtWidgets import QApplication, QFileDialog, QMainWindow, QMessageBox

from planner import Obstacle, PlanResult, WaypointItem, compute_autoland_plan, export_qgc_waypoints, find_best_heading, simulate_flight_track
from sky_art import SkyArtResult, compile_sky_art, generate_text_sky_art, parse_svg_strokes
from terrain import along_and_cross_m, dest_point, fetch_terrain_profile, local_xy_m

BASE_DIR = Path(__file__).resolve().parent
DEFAULT_LAT = 8.310135007359301
DEFAULT_LON = 77.31299391847618


class _DemWorker(QThread):
    done = Signal(int, list, str)

    def __init__(self, req_id: int, coords: List[tuple[float, float]], app_brg: float, corr_w: float) -> None:
        super().__init__()
        self.req_id = req_id
        self.coords = coords
        self.app_brg = app_brg
        self.corr_w = corr_w

    def run(self) -> None:
        n = len(self.coords)
        left_brg = (self.app_brg - 90.0) % 360.0
        right_brg = (self.app_brg + 90.0) % 360.0
        left_pts = [dest_point(p[0], p[1], left_brg, self.corr_w) for p in self.coords]
        right_pts = [dest_point(p[0], p[1], right_brg, self.corr_w) for p in self.coords]
        all_elevs, src = fetch_terrain_profile(self.coords + left_pts + right_pts, default_msl=0.0)
        if len(all_elevs) == 3 * n:
            center, left, right = all_elevs[:n], all_elevs[n : 2 * n], all_elevs[2 * n :]
            # Keep touchdown point exact; use worst-case across 3-ray corridor elsewhere
            elevs = [center[0]] + [max(center[i], left[i], right[i]) for i in range(1, n)]
            if "Online" in src or "Cached" in src:
                src = src.replace(")", ", 3-Ray)")
        else:
            elevs = all_elevs[:n]
        self.done.emit(self.req_id, elevs, src)


class _MissionDemWorker(QThread):
    done = Signal(int, dict)

    def __init__(self, req_id: int, wps: list, td_msl_fallback: float) -> None:
        super().__init__()
        self.req_id = req_id
        self.wps = wps
        self.td_msl_fallback = td_msl_fallback

    def run(self) -> None:
        if len(self.wps) < 2:
            self.done.emit(self.req_id, {})
            return
        pts: List[tuple[float, float]] = []
        dists: List[float] = []
        alts: List[float] = []
        wp_marks: List[dict] = []
        cum_d = 0.0
        n_legs = len(self.wps) - 1
        pts_per_leg = max(3, min(12, 84 // max(1, n_legs)))
        for i in range(n_legs):
            a, b = self.wps[i], self.wps[i + 1]
            dn, de = local_xy_m(a["lat"], a["lon"], b["lat"], b["lon"])
            leg_d = math.hypot(dn, de)
            if i == 0:
                wp_marks.append({"d": 0.0, "label": f"WP{a['seq']}"})
            if leg_d < 1.0:
                wp_marks.append({"d": round(cum_d, 1), "label": f"WP{b['seq']}"})
                continue
            brg = (math.degrees(math.atan2(de, dn)) + 360.0) % 360.0
            start_s = 0 if i == 0 else 1
            for s in range(start_s, pts_per_leg + 1):
                frac = s / pts_per_leg
                d_along = leg_d * frac
                pt = dest_point(a["lat"], a["lon"], brg, d_along)
                pts.append(pt)
                dists.append(round(cum_d + d_along, 1))
                alts.append(round(a["alt"] + (b["alt"] - a["alt"]) * frac, 2))
            cum_d += leg_d
            wp_marks.append({"d": round(cum_d, 1), "label": f"WP{b['seq']}"})

        elevs, src = fetch_terrain_profile(pts, default_msl=self.td_msl_fallback)
        base_msl = elevs[0] if elevs else 0.0
        terr = [round(e - base_msl, 2) for e in elevs]
        self.done.emit(self.req_id, {"dists": dists, "terr": terr, "alts": alts, "marks": wp_marks, "src": src})


class PlannerBridge(QObject):
    def __init__(self, win: "AutoLandPlannerWindow") -> None:
        super().__init__()
        self.win = win

    @Slot(str)
    def updateParams(self, payload_json: str) -> None:
        self.win.on_js_params(json.loads(payload_json))

    @Slot(float, float, float, float, str)
    def addObstacle(self, lat: float, lon: float, h: float, r: float, name: str) -> None:
        self.win.add_obstacle(lat, lon, h, r, name)

    @Slot(int, str, float, float)
    def updateObstacle(self, idx: int, name: str, h: float, r: float) -> None:
        self.win.update_obstacle(idx, name, h, r)

    @Slot(int, float, float)
    def moveObstacle(self, idx: int, lat: float, lon: float) -> None:
        self.win.move_obstacle(idx, lat, lon)

    @Slot(int)
    def deleteObstacle(self, idx: int) -> None:
        self.win.delete_obstacle(idx)

    @Slot()
    def clearObstacles(self) -> None:
        self.win.clear_obstacles()

    @Slot()
    def findBestHeading(self) -> None:
        self.win.find_best_heading()

    @Slot()
    def requestDem(self) -> None:
        self.win.schedule_dem()

    @Slot()
    def loadBin(self) -> None:
        self.win.load_bin()

    @Slot()
    def importWaypoints(self) -> None:
        self.win.import_waypoints()

    @Slot()
    def saveSite(self) -> None:
        self.win.save_site()

    @Slot()
    def loadSite(self) -> None:
        self.win.load_site()

    @Slot()
    def exportWaypoints(self) -> None:
        self.win.export_waypoints()

    @Slot()
    def clearMission(self) -> None:
        self.win.clear_mission()

    @Slot()
    def undo(self) -> None:
        self.win.undo()

    @Slot(float, float)
    def addMissionWp(self, lat: float, lon: float) -> None:
        self.win.add_mission_wp(lat, lon)

    @Slot(float, float)
    def addMissionWpStart(self, lat: float, lon: float) -> None:
        self.win.add_mission_wp_start(lat, lon)

    @Slot(int)
    def insertMissionWpBefore(self, idx: int) -> None:
        self.win.insert_mission_wp_before(idx)

    @Slot(int, int, int, float, float, float)
    def updateMissionWp(self, idx: int, cmd: int, frame: int, alt: float, p1: float, p2: float) -> None:
        self.win.update_mission_wp(idx, cmd, frame, alt, p1, p2)

    @Slot(int)
    def setMissionFrameAll(self, frame: int) -> None:
        self.win.set_mission_frame_all(frame)

    @Slot(int, float, float)
    def moveMissionWpPos(self, idx: int, lat: float, lon: float) -> None:
        self.win.move_mission_wp_pos(idx, lat, lon)

    @Slot(str, float, float)
    def moveMissionWpsGroup(self, indices_json: str, dlat: float, dlon: float) -> None:
        self.win.move_mission_wps_group(json.loads(indices_json), dlat, dlon)

    @Slot(int, int)
    def moveMissionWpOrder(self, idx: int, delta: int) -> None:
        self.win.move_mission_wp_order(idx, delta)

    @Slot(int)
    def deleteMissionWp(self, idx: int) -> None:
        self.win.delete_mission_wp(idx)

    @Slot(int, int, float, float)
    def insertHoldAfter(self, idx: int, cmd: int, p1: float, radius: float) -> None:
        self.win.insert_hold_after(idx, cmd, p1, radius)

    @Slot(str)
    def generateSkyArtText(self, payload_json: str) -> None:
        self.win.generate_sky_art_text(json.loads(payload_json))

    @Slot(str)
    def importSkyArtSvg(self, payload_json: str) -> None:
        self.win.import_sky_art_svg(json.loads(payload_json))


class AutoLandPlannerWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("ArduPlane Auto-Land & Terrain Planner")
        self.resize(1380, 860)

        self.state = {
            "lat": DEFAULT_LAT,
            "lon": DEFAULT_LON,
            "hdg": 90.0,
            "arspd": 16.0,
            "smax": 3.0,
            "entry": 50.0,
            "base": 0.0,
            "loiter": 60.0,
            "margin": 15.0,
            "surrounding_h": 0.0,
            "glide_angle": -1.0,
            "wind_spd": 0.0,
            "wind_dir": 90.0,
            "pattern_on": False,
            "pattern_side": "left",
            "pattern_w": 150.0,
            "rwy_len": 100.0,
            "rwy_w": 20.0,
            "corridor_w": 60.0,
            "flare_alt": 3.0,
            "flare_sec": 2.0,
            "rngfnd_landing": False,
            "tecs_pitch_min": -15.0,
            "use_loiter": True,
            "alt_frame": 10,
            "max_bank": 35.0,
        }
        self._obstacles: List[Obstacle] = []
        self._mission_wps: List[WaypointItem] = []
        self._sky_ref_strokes: List[list] = []
        self._sky_summary: dict = {}
        self._last_sky_cfg: Optional[dict] = None
        self._undo_stack: List[dict] = []
        self._terrain_msl: List[float] = []
        self._terrain_src: str = "Fetching DEM..."
        self._mission_prof: dict = {}
        self._mission_dem_req_id: int = 0
        self._plan: Optional[PlanResult] = None
        self._active_threads: List[_DemWorker] = []
        self._dem_req_id: int = 0

        self._dem_timer = QTimer(self)
        self._dem_timer.setSingleShot(True)
        self._dem_timer.setInterval(300)
        self._dem_timer.timeout.connect(self._fetch_terrain)

        self.web = QWebEngineView()
        self.web.settings().setAttribute(QWebEngineSettings.WebAttribute.LocalContentCanAccessRemoteUrls, True)
        self.web.settings().setAttribute(QWebEngineSettings.WebAttribute.LocalContentCanAccessFileUrls, True)
        self.channel = QWebChannel(self.web.page())
        self.bridge = PlannerBridge(self)
        self.channel.registerObject("bridge", self.bridge)
        self.web.page().setWebChannel(self.channel)
        self.web.loadFinished.connect(lambda _ok: self._recompute(recenter=True))
        self.web.load(QUrl.fromLocalFile(str(BASE_DIR / "map.html")))
        self.setCentralWidget(self.web)

    def closeEvent(self, event) -> None:
        for th in list(self._active_threads):
            th.wait(1500)
        super().closeEvent(event)

    def _push_undo(self) -> None:
        snap = {
            "state": copy.deepcopy(self.state),
            "mission_wps": copy.deepcopy(self._mission_wps),
            "obstacles": copy.deepcopy(self._obstacles),
            "sky_ref": copy.deepcopy(self._sky_ref_strokes),
            "sky_sum": copy.deepcopy(self._sky_summary),
        }
        self._undo_stack.append(snap)
        if len(self._undo_stack) > 30:
            self._undo_stack.pop(0)

    def undo(self) -> None:
        if not self._undo_stack:
            return
        snap = self._undo_stack.pop()
        self.state = snap["state"]
        self._mission_wps = snap["mission_wps"]
        self._obstacles = snap["obstacles"]
        self._sky_ref_strokes = snap["sky_ref"]
        self._sky_summary = snap["sky_sum"]
        self.schedule_dem()
        self._recompute(recenter=False)

    def on_js_params(self, data: dict) -> None:
        fetch_dem = bool(data.pop("fetch_dem", False))
        sky_dirty = any(k in data and data[k] != self.state.get(k) for k in ("arspd", "max_bank"))
        if any(k in data and data[k] != self.state.get(k) for k in ("lat", "lon", "hdg")):
            self._push_undo()
        self.state.update(data)
        if sky_dirty and self._last_sky_cfg and self._mission_wps:
            self._regen_sky_from_cfg()
        if fetch_dem:
            self.schedule_dem()
        self._recompute(recenter=False)

    def add_obstacle(self, lat: float, lon: float, h: float, r: float, name: str = "Obs") -> None:
        self._push_undo()
        lbl = f"{name}{len(self._obstacles) + 1}" if name in ("Tree", "House", "Tower", "Obs") else name
        self._obstacles.append(Obstacle(lat, lon, h, r, lbl))
        self._recompute(recenter=False)

    def update_obstacle(self, idx: int, name: str, h: float, r: float) -> None:
        if 0 <= idx < len(self._obstacles):
            self._push_undo()
            self._obstacles[idx].name = name
            self._obstacles[idx].height_agl = max(0.0, float(h))
            self._obstacles[idx].radius_m = max(1.0, float(r))
            self._recompute(recenter=False)

    def move_obstacle(self, idx: int, lat: float, lon: float) -> None:
        if 0 <= idx < len(self._obstacles):
            self._push_undo()
            self._obstacles[idx].lat = float(lat)
            self._obstacles[idx].lon = float(lon)
            self._recompute(recenter=False)

    def delete_obstacle(self, idx: int) -> None:
        if 0 <= idx < len(self._obstacles):
            self._push_undo()
            self._obstacles.pop(idx)
            self._recompute(recenter=False)

    def clear_obstacles(self) -> None:
        if self._obstacles:
            self._push_undo()
        self._obstacles.clear()
        self._recompute(recenter=False)

    def clear_mission(self) -> None:
        if self._mission_wps:
            self._push_undo()
        self._mission_wps.clear()
        self._sky_ref_strokes.clear()
        self._sky_summary = {}
        self._last_sky_cfg = None
        self._recompute(recenter=False)

    def _regen_sky_from_cfg(self) -> None:
        cfg = self._last_sky_cfg
        if not cfg:
            return
        res = compile_sky_art(
            strokes=cfg["strokes"],
            center_lat=float(cfg["lat"]),
            center_lon=float(cfg["lon"]),
            altitude_m=float(cfg["alt"]),
            heading_deg=float(cfg["rot"]),
            airspeed_ms=float(self.state["arspd"]),
            max_bank_deg=float(self.state["max_bank"]),
            height_m=float(cfg["height"]),
            teardrop_corners=bool(cfg["teardrop"]),
            smoke_servo_ch=int(cfg["servo_ch"]),
            smoke_pwm_on=int(cfg["pwm_on"]),
            smoke_pwm_off=int(cfg["pwm_off"]),
            alt_frame=int(self.state.get("alt_frame", 10)),
        )
        self._mission_wps = res.waypoints
        self._sky_ref_strokes = [[[pt[0], pt[1]] for pt in st] for st in res.ref_strokes_latlon]
        self._sky_summary = {
            "r_min": res.r_min_m,
            "r_design": res.r_design_m,
            "rec_min_h": res.recommended_min_height_m,
            "wp_count": len(res.waypoints),
            "dist_m": res.est_dist_m,
            "time_s": res.est_time_s,
            "msg": res.warning_msg,
            "rec_wp_radius": res.rec_wp_radius_m,
            "rec_lim_roll_cd": res.rec_lim_roll_cd,
            "rec_l1_period": res.rec_l1_period,
            "rec_loiter_rad": res.rec_loiter_rad_m,
            "rec_airspeed": res.rec_airspeed_ms,
        }

    def _apply_sky_result(self, res: SkyArtResult) -> None:
        self._push_undo()
        self._mission_wps = res.waypoints
        self._sky_ref_strokes = [[[pt[0], pt[1]] for pt in st] for st in res.ref_strokes_latlon]
        self._sky_summary = {
            "r_min": res.r_min_m,
            "r_design": res.r_design_m,
            "rec_min_h": res.recommended_min_height_m,
            "wp_count": len(res.waypoints),
            "dist_m": res.est_dist_m,
            "time_s": res.est_time_s,
            "msg": res.warning_msg,
            "rec_wp_radius": res.rec_wp_radius_m,
            "rec_lim_roll_cd": res.rec_lim_roll_cd,
            "rec_l1_period": res.rec_l1_period,
            "rec_loiter_rad": res.rec_loiter_rad_m,
            "rec_airspeed": res.rec_airspeed_ms,
        }
        self._recompute(recenter=True)

    def generate_sky_art_text(self, cfg: dict) -> None:
        from sky_art import _text_to_local_strokes
        clat = float(cfg.get("lat") or self.state["lat"])
        clon = float(cfg.get("lon") or self.state["lon"])
        h_m = float(cfg.get("height", 300.0))
        self._last_sky_cfg = {
            "strokes": _text_to_local_strokes(str(cfg.get("text", "RJ")), h_m),
            "lat": clat, "lon": clon,
            "alt": float(cfg.get("alt", 120.0)),
            "rot": float(cfg.get("rot", 0.0)),
            "height": h_m,
            "teardrop": bool(cfg.get("teardrop", True)),
            "servo_ch": int(cfg.get("servo_ch", 0)),
            "pwm_on": int(cfg.get("pwm_on", 1900)),
            "pwm_off": int(cfg.get("pwm_off", 1100)),
        }
        res = generate_text_sky_art(
            text=str(cfg.get("text", "RJ")),
            center_lat=clat,
            center_lon=clon,
            altitude_m=float(cfg.get("alt", 120.0)),
            heading_deg=float(cfg.get("rot", 0.0)),
            airspeed_ms=float(cfg.get("arspd", self.state["arspd"])),
            max_bank_deg=float(cfg.get("bank", 35.0)),
            height_m=float(cfg.get("height", 300.0)),
            teardrop_corners=bool(cfg.get("teardrop", True)),
            smoke_servo_ch=int(cfg.get("servo_ch", 0)),
            smoke_pwm_on=int(cfg.get("pwm_on", 1900)),
            smoke_pwm_off=int(cfg.get("pwm_off", 1100)),
            alt_frame=int(self.state.get("alt_frame", 10)),
        )
        self._apply_sky_result(res)

    def import_sky_art_svg(self, cfg: dict) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "Import SVG Line-Art for Sky Art", "", "SVG Files (*.svg);;All Files (*)")
        if not path:
            return
        try:
            svg_txt = Path(path).read_text(encoding="utf-8")
            h_m = float(cfg.get("height", 300.0))
            strokes = parse_svg_strokes(svg_txt, h_m)
            if not strokes:
                QMessageBox.warning(self, "Empty SVG", "No valid <path>, <polyline>, <line>, or <circle> strokes found in SVG.")
                return
            clat = float(cfg.get("lat") or self.state["lat"])
            clon = float(cfg.get("lon") or self.state["lon"])
            self._last_sky_cfg = {
                "strokes": strokes,
                "lat": clat, "lon": clon,
                "alt": float(cfg.get("alt", 120.0)),
                "rot": float(cfg.get("rot", 0.0)),
                "height": h_m,
                "teardrop": bool(cfg.get("teardrop", True)),
                "servo_ch": int(cfg.get("servo_ch", 0)),
                "pwm_on": int(cfg.get("pwm_on", 1900)),
                "pwm_off": int(cfg.get("pwm_off", 1100)),
            }
            res = compile_sky_art(
                strokes=strokes,
                center_lat=clat,
                center_lon=clon,
                altitude_m=float(cfg.get("alt", 120.0)),
                heading_deg=float(cfg.get("rot", 0.0)),
                airspeed_ms=float(cfg.get("arspd", self.state["arspd"])),
                max_bank_deg=float(cfg.get("bank", 35.0)),
                height_m=h_m,
                teardrop_corners=bool(cfg.get("teardrop", True)),
                smoke_servo_ch=int(cfg.get("servo_ch", 0)),
                smoke_pwm_on=int(cfg.get("pwm_on", 1900)),
                smoke_pwm_off=int(cfg.get("pwm_off", 1100)),
                alt_frame=int(self.state.get("alt_frame", 10)),
            )
            self._apply_sky_result(res)
        except Exception as exc:
            QMessageBox.critical(self, "SVG Import Error", str(exc))

    @staticmethod
    def _cmd_name(cmd: int) -> str:
        return {
            16: "NAV_WAYPOINT",
            17: "NAV_LOITER_UNLIM",
            18: "NAV_LOITER_TURNS",
            19: "NAV_LOITER_TIME",
            21: "NAV_LAND",
            22: "NAV_TAKEOFF",
            31: "NAV_LOITER_TO_ALT",
            177: "DO_JUMP",
            183: "DO_SET_SERVO",
            189: "DO_LAND_START",
        }.get(cmd, f"CMD_{cmd}")

    def add_mission_wp(self, lat: float, lon: float) -> None:
        self._push_undo()
        default_alt = self._mission_wps[-1].alt_agl if self._mission_wps else (self.state["entry"] + 20.0)
        seq = len(self._mission_wps) + 1
        frm = int(self.state.get("alt_frame", 3))
        self._mission_wps.append(WaypointItem(seq, 16, "NAV_WAYPOINT", float(lat), float(lon), float(default_alt), frame=frm))
        self._recompute(recenter=False)

    def add_mission_wp_start(self, lat: float, lon: float) -> None:
        self._push_undo()
        default_alt = self._mission_wps[0].alt_agl if self._mission_wps else (self.state["entry"] + 20.0)
        frm = int(self.state.get("alt_frame", 3))
        self._mission_wps.insert(0, WaypointItem(1, 16, "NAV_WAYPOINT", float(lat), float(lon), float(default_alt), frame=frm))
        self._recompute(recenter=False)

    def insert_mission_wp_before(self, idx: int) -> None:
        if not (0 <= idx < len(self._mission_wps)):
            return
        self._push_undo()
        ref = self._mission_wps[idx]
        if idx > 0:
            prev = self._mission_wps[idx - 1]
            lat, lon = 0.5 * (prev.lat + ref.lat), 0.5 * (prev.lon + ref.lon)
        else:
            lat, lon = dest_point(ref.lat, ref.lon, (self.state["hdg"] + 180.0) % 360.0, 80.0)
        self._mission_wps.insert(idx, WaypointItem(0, 16, "NAV_WAYPOINT", lat, lon, ref.alt_agl, frame=ref.frame))
        self._recompute(recenter=False)

    def update_mission_wp(self, idx: int, cmd: int, frame: int, alt: float, p1: float, p2: float) -> None:
        if 0 <= idx < len(self._mission_wps):
            self._push_undo()
            w = self._mission_wps[idx]
            w.cmd = int(cmd)
            w.cmd_name = self._cmd_name(w.cmd)
            w.frame = int(frame)
            w.alt_agl = float(alt)
            w.p1 = float(p1)
            w.p2 = float(p2)
            self._recompute(recenter=False)

    def set_mission_frame_all(self, frame: int) -> None:
        self._push_undo()
        frm = int(frame)
        self.state["alt_frame"] = frm
        for w in self._mission_wps:
            w.frame = frm
        self._recompute(recenter=False)

    def move_mission_wp_pos(self, idx: int, lat: float, lon: float) -> None:
        if 0 <= idx < len(self._mission_wps):
            self._push_undo()
            self._mission_wps[idx].lat = float(lat)
            self._mission_wps[idx].lon = float(lon)
            self._recompute(recenter=False)

    def move_mission_wps_group(self, indices: list, dlat: float, dlon: float) -> None:
        if any(isinstance(idx, int) and 0 <= idx < len(self._mission_wps) for idx in indices):
            self._push_undo()
        moved = False
        for idx in indices:
            if isinstance(idx, int) and 0 <= idx < len(self._mission_wps):
                self._mission_wps[idx].lat += float(dlat)
                self._mission_wps[idx].lon += float(dlon)
                moved = True
        if moved:
            self._recompute(recenter=False)

    def move_mission_wp_order(self, idx: int, delta: int) -> None:
        j = idx + int(delta)
        if 0 <= idx < len(self._mission_wps) and 0 <= j < len(self._mission_wps):
            self._push_undo()
            self._mission_wps[idx], self._mission_wps[j] = self._mission_wps[j], self._mission_wps[idx]
            self._recompute(recenter=False)

    def delete_mission_wp(self, idx: int) -> None:
        if 0 <= idx < len(self._mission_wps):
            self._push_undo()
            self._mission_wps.pop(idx)
            self._recompute(recenter=False)

    def insert_hold_after(self, idx: int, cmd: int, p1: float, radius: float) -> None:
        self._push_undo()
        if not self._mission_wps:
            lat, lon = self.state["lat"], self.state["lon"]
            alt = self.state["entry"]
            insert_at = 0
        else:
            ref_idx = max(0, min(idx, len(self._mission_wps) - 1)) if idx >= 0 else len(self._mission_wps) - 1
            ref = self._mission_wps[ref_idx]
            lat, lon, alt = ref.lat, ref.lon, ref.alt_agl
            frm = ref.frame
            insert_at = ref_idx + 1
        if not self._mission_wps:
            frm = int(self.state.get("alt_frame", 3))
        hold_wp = WaypointItem(0, int(cmd), self._cmd_name(int(cmd)), lat, lon, alt, p1=float(p1), p2=float(radius), frame=frm)
        self._mission_wps.insert(insert_at, hold_wp)
        self._recompute(recenter=False)

    def find_best_heading(self) -> None:
        s = self.state
        ga = s["glide_angle"] if s["glide_angle"] > 0 else None
        best_hdg = find_best_heading(
            td_lat=s["lat"],
            td_lon=s["lon"],
            tecs_land_arspd=s["arspd"],
            tecs_sink_max=s["smax"],
            entry_agl=s["entry"],
            pseudo_base_agl=s["base"],
            glide_angle_deg=ga,
            loiter_radius_m=s["loiter"],
            corridor_half_w_m=float(s.get("corridor_w", 60.0)),
            clearance_margin_m=s["margin"],
            wind_speed_ms=float(s.get("wind_spd", 0.0)),
            wind_dir_deg=float(s.get("wind_dir", 0.0)),
            runway_len_m=float(s.get("rwy_len", 100.0)),
            runway_width_m=float(s.get("rwy_w", 20.0)),
            obstacles=self._obstacles,
        )
        self.state["hdg"] = best_hdg
        self.schedule_dem()
        self._recompute(recenter=False)

    def schedule_dem(self) -> None:
        self._terrain_msl = []
        self._terrain_src = "Fetching DEM..."
        self._dem_timer.start()

    def _fetch_terrain(self) -> None:
        if self._plan is None:
            return
        self._dem_req_id += 1
        req_id = self._dem_req_id
        corr_w = float(self.state.get("corridor_w", 60.0))
        th = _DemWorker(req_id, list(self._plan.sample_coords), self._plan.approach_bearing_deg, corr_w)
        self._active_threads.append(th)
        th.done.connect(self._on_dem_done)
        th.finished.connect(lambda t=th: self._active_threads.remove(t) if t in self._active_threads else None)
        th.start()

    def _on_dem_done(self, req_id: int, elevs: list, src: str) -> None:
        if req_id != self._dem_req_id:
            return
        self._terrain_msl = elevs
        self._terrain_src = src
        self._recompute(recenter=False)

    def _fetch_mission_terrain(self, combined_wps: list, td_msl: float) -> None:
        if len(combined_wps) < 2:
            self._mission_prof = {}
            return
        self._mission_dem_req_id += 1
        req_id = self._mission_dem_req_id
        th = _MissionDemWorker(req_id, combined_wps, td_msl)
        self._active_threads.append(th)
        th.done.connect(self._on_mission_dem_done)
        th.finished.connect(lambda t=th: self._active_threads.remove(t) if t in self._active_threads else None)
        th.start()

    def _on_mission_dem_done(self, req_id: int, prof: dict) -> None:
        if req_id != self._mission_dem_req_id:
            return
        self._mission_prof = prof
        self.web.page().runJavaScript(
            f"if (typeof updateMissionProfile === 'function') updateMissionProfile({json.dumps(prof)});"
        )

    def _recompute(self, recenter: bool = False) -> None:
        s = self.state
        ga = s["glide_angle"] if s["glide_angle"] > 0 else None
        corridor_w = float(s.get("corridor_w", 60.0))
        self._plan = compute_autoland_plan(
            td_lat=s["lat"],
            td_lon=s["lon"],
            landing_hdg_deg=s["hdg"],
            tecs_land_arspd=s["arspd"],
            tecs_sink_max=s["smax"],
            entry_agl=s["entry"],
            pseudo_base_agl=s["base"],
            glide_angle_deg=ga,
            loiter_radius_m=s["loiter"],
            corridor_half_w_m=corridor_w,
            clearance_margin_m=s["margin"],
            wind_speed_ms=float(s.get("wind_spd", 0.0)),
            wind_dir_deg=float(s.get("wind_dir", 0.0)),
            pattern_enabled=bool(s.get("pattern_on", False)),
            pattern_side=str(s.get("pattern_side", "left")),
            pattern_width_m=float(s.get("pattern_w", 150.0)),
            runway_len_m=float(s.get("rwy_len", 100.0)),
            runway_width_m=float(s.get("rwy_w", 20.0)),
            flare_alt_m=float(s.get("flare_alt", 3.0)),
            flare_sec=float(s.get("flare_sec", 2.0)),
            rngfnd_landing=bool(s.get("rngfnd_landing", False)),
            tecs_pitch_min_deg=float(s.get("tecs_pitch_min", -15.0)),
            use_loiter=bool(s.get("use_loiter", True)),
            obstacles=self._obstacles,
            terrain_msl=self._terrain_msl if len(self._terrain_msl) == 41 else None,
        )
        p = self._plan
        dists = p.sample_dists_m
        if len(self._terrain_msl) == len(dists):
            raw_terr = np.array(self._terrain_msl, dtype=float) - self._terrain_msl[0]
            if len(raw_terr) >= 3:
                sm = raw_terr.copy()
                sm[1:-1] = 0.25 * raw_terr[:-2] + 0.5 * raw_terr[1:-1] + 0.25 * raw_terr[2:]
                sm[0] = 0.0
                terr = sm.tolist()
            else:
                terr = raw_terr.tolist()
            td_msl = self._terrain_msl[0]
        else:
            terr = [0.0] * len(dists)
            td_msl = 0.0

        # Surrounding height above terrain (e.g. uniform trees/houses canopy)
        surr_h = float(s.get("surrounding_h", 0.0))
        surr_terr = [t + (surr_h if d > 20.0 else 0.0) for d, t in zip(dists, terr)]

        obs_bars = []
        obs_profile = list(surr_terr)
        for obs in self._obstacles:
            along, cross = along_and_cross_m(s["lat"], s["lon"], p.approach_bearing_deg, obs.lat, obs.lon)
            if 0.0 <= along <= p.loiter_dist_m and cross <= (corridor_w + obs.radius_m):
                idx = int(np.argmin(np.abs(dists - along)))
                obs_bars.append({"name": obs.name, "along": along, "base_h": terr[idx], "height": obs.height_agl})
                for j, d in enumerate(dists):
                    if abs(d - along) <= max(15.0, obs.radius_m):
                        obs_profile[j] = max(obs_profile[j], terr[j] + obs.height_agl)

        clearance = [round(float(g - op), 2) for g, op in zip(p.glide_agl, obs_profile)]
        min_clr = min(clearance) if clearance else p.min_clearance_m
        conflict_msg = p.conflict_msg
        if min_clr < s["margin"] and "CONFLICT" not in conflict_msg:
            conflict_msg = f"CONFLICT: Min clearance {min_clr:.1f}m < {s['margin']:.0f}m margin"

        offset = len(self._mission_wps)
        mission_rows = []
        for i, mw in enumerate(self._mission_wps):
            leg_dist, leg_brg = 0.0, 0.0
            if i > 0:
                pm = self._mission_wps[i - 1]
                dn, de = local_xy_m(pm.lat, pm.lon, mw.lat, mw.lon)
                leg_dist = math.hypot(dn, de)
                if leg_dist > 0.5:
                    leg_brg = (math.degrees(math.atan2(de, dn)) + 360.0) % 360.0
            mission_rows.append({
                "idx": i, "seq": i + 1, "cmd": mw.cmd, "frame": mw.frame, "name": mw.cmd_name, "lat": mw.lat, "lon": mw.lon,
                "alt": mw.alt_agl, "p1": mw.p1, "p2": mw.p2, "p3": mw.p3, "p4": mw.p4,
                "leg_dist": leg_dist, "leg_brg": leg_brg, "is_mission": True,
            })

        alt_frame = int(s.get("alt_frame", 3))
        wp_rows = []
        for i, w in enumerate(p.waypoints):
            w.frame = alt_frame
            if alt_frame == 0:
                w.alt_agl = round(w.alt_agl + td_msl, 2)
            leg_dist, leg_brg = 0.0, 0.0
            if i > 0:
                pw = p.waypoints[i - 1]
                dn, de = local_xy_m(pw.lat, pw.lon, w.lat, w.lon)
                leg_dist = math.hypot(dn, de)
                if leg_dist > 0.5:
                    leg_brg = (math.degrees(math.atan2(de, dn)) + 360.0) % 360.0
            elif self._mission_wps:
                pm = self._mission_wps[-1]
                dn, de = local_xy_m(pm.lat, pm.lon, w.lat, w.lon)
                leg_dist = math.hypot(dn, de)
                if leg_dist > 0.5:
                    leg_brg = (math.degrees(math.atan2(de, dn)) + 360.0) % 360.0
            wp_rows.append({
                "seq": offset + i + 1, "cmd": w.cmd, "frame": w.frame, "name": w.cmd_name, "lat": w.lat, "lon": w.lon,
                "alt": w.alt_agl, "p1": w.p1, "p2": w.p2, "p3": w.p3, "p4": w.p4,
                "leg_dist": leg_dist, "leg_brg": leg_brg, "is_mission": False,
            })

        rwy_end = dest_point(s["lat"], s["lon"], s["hdg"], float(s.get("rwy_len", 100.0)))
        sim_track, sim_r_min, sim_tight = simulate_flight_track(
            self._mission_wps + p.waypoints,
            airspeed_ms=float(s.get("arspd", 16.0)),
            max_bank_deg=float(s.get("max_bank", 35.0)),
        )

        payload = {
            "td": [s["lat"], s["lon"]],
            "rwy_end": [rwy_end[0], rwy_end[1]],
            "hdg": s["hdg"],
            "arspd": s["arspd"],
            "smax": s["smax"],
            "entry": s["entry"],
            "base": s["base"],
            "margin": s["margin"],
            "surrounding_h": surr_h,
            "loiter_radius": s["loiter"],
            "wind_spd": float(s.get("wind_spd", 0.0)),
            "wind_dir": float(s.get("wind_dir", 0.0)),
            "groundspeed": p.groundspeed_ms,
            "headwind": p.headwind_ms,
            "crosswind": p.crosswind_ms,
            "pattern_on": bool(s.get("pattern_on", False)),
            "pattern_side": str(s.get("pattern_side", "left")),
            "pattern_w": float(s.get("pattern_w", 150.0)),
            "rwy_len": float(s.get("rwy_len", 100.0)),
            "rwy_w": float(s.get("rwy_w", 20.0)),
            "corridor_w": corridor_w,
            "runway_poly": [[pt[0], pt[1]] for pt in p.runway_poly],
            "corridor_poly": [[pt[0], pt[1]] for pt in p.corridor_poly],
            "flare_alt": float(s.get("flare_alt", 3.0)),
            "flare_sec": float(s.get("flare_sec", 2.0)),
            "rngfnd_landing": bool(s.get("rngfnd_landing", False)),
            "tecs_pitch_min": float(s.get("tecs_pitch_min", -15.0)),
            "use_loiter": bool(s.get("use_loiter", True)),
            "alt_frame": alt_frame,
            "max_bank": float(s.get("max_bank", 35.0)),
            "sim_track": [[pt[0], pt[1]] for pt in sim_track],
            "sim_r_min": sim_r_min,
            "sim_tight": sim_tight,
            "flare_start_agl": p.flare_start_agl,
            "flare_dist_m": p.flare_dist_m,
            "flare_point": [p.flare_point[0], p.flare_point[1]],
            "undershoot_m": p.undershoot_m,
            "overshoot_m": p.overshoot_m,
            "dispersion_poly": [[pt[0], pt[1]] for pt in p.dispersion_poly],
            "recenter": recenter,
            "slope_deg": p.slope_deg,
            "glide_ratio": p.glide_ratio,
            "target_sink": p.target_sink_ms,
            "approach_dist": p.approach_dist_m,
            "min_clear": min_clr,
            "conflict_msg": conflict_msg,
            "td_msl": td_msl,
            "dem_src": self._terrain_src,
            "dists": dists.tolist(),
            "terr": terr,
            "surr_terr": surr_terr,
            "glide": p.glide_agl.tolist(),
            "clearance": clearance,
            "obs_bars": obs_bars,
            "wps": wp_rows,
            "mission_wps": mission_rows,
            "mission_prof": self._mission_prof,
            "sky_ref_strokes": self._sky_ref_strokes,
            "sky_summary": self._sky_summary,
            "obstacles": [{"idx": i, "lat": o.lat, "lon": o.lon, "height": o.height_agl, "radius": o.radius_m, "name": o.name} for i, o in enumerate(self._obstacles)],
        }
        self.web.page().runJavaScript(f"if (typeof syncFromPython === 'function') syncFromPython({json.dumps(payload)});")
        self._fetch_mission_terrain(mission_rows + wp_rows, td_msl)

    def save_site(self) -> None:
        out, _ = QFileDialog.getSaveFileName(self, "Save Landing Area & Obstacles", "landing_site.json", "Landing Site (*.json)")
        if not out:
            return
        data = {
            "state": self.state,
            "obstacles": [
                {"name": o.name, "lat": o.lat, "lon": o.lon, "height_agl": o.height_agl, "radius_m": o.radius_m}
                for o in self._obstacles
            ],
        }
        Path(out).write_text(json.dumps(data, indent=2), encoding="utf-8")
        QMessageBox.information(self, "Site Saved", f"Saved landing area + {len(self._obstacles)} obstacle(s) to:\n{out}")

    def load_site(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "Load Landing Area & Obstacles", "", "Landing Site (*.json)")
        if not path:
            return
        self.load_site_file(path)

    def load_site_file(self, path: str) -> None:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        self.state.update(data.get("state", {}))
        self._obstacles = [
            Obstacle(float(o["lat"]), float(o["lon"]), float(o["height_agl"]), float(o.get("radius_m", 25.0)), o.get("name", "Obs"))
            for o in data.get("obstacles", [])
        ]
        self.schedule_dem()
        self._recompute(recenter=True)

    def import_waypoints(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "Import Mission Planner Waypoints", "", "Waypoints (*.waypoints *.txt);;All Files (*)")
        if not path:
            return
        self.import_waypoints_file(path)

    def import_waypoints_file(self, path: str) -> None:
        lines = Path(path).read_text(encoding="utf-8").splitlines()
        parsed: List[WaypointItem] = []
        for ln in lines[1:]:
            parts = ln.strip().split()
            if len(parts) < 11:
                continue
            seq = int(float(parts[0]))
            if seq == 0:
                continue
            frame = int(float(parts[2]))
            cmd = int(float(parts[3]))
            p1, p2, p3, p4 = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])
            lat, lon, alt = float(parts[8]), float(parts[9]), float(parts[10])
            parsed.append(WaypointItem(seq, cmd, self._cmd_name(cmd), lat, lon, alt, p1, p2, p3, p4, frame=frame))

        if not parsed:
            QMessageBox.warning(self, "Empty Waypoints", "No valid waypoints found in file.")
            return

        # Keep mission waypoints prior to any existing DO_LAND_START (189) or NAV_LAND (21)
        land_start_idx = next((i for i, w in enumerate(parsed) if w.cmd in (189, 21)), len(parsed))
        self._last_sky_cfg = None
        self._sky_ref_strokes.clear()
        self._sky_summary = {}
        self._mission_wps = [w for w in parsed[:land_start_idx] if w.lat != 0.0 or w.lon != 0.0]

        land_wp = next((w for w in reversed(parsed) if w.cmd == 21 and (w.lat != 0.0 or w.lon != 0.0)), None)
        if land_wp is not None:
            self.state["lat"] = land_wp.lat
            self.state["lon"] = land_wp.lon
            self.state["base"] = land_wp.alt_agl
            idx_land = parsed.index(land_wp)
            prev_wps = [w for w in parsed[:idx_land] if w.cmd in (16, 31) and (w.lat != 0.0 or w.lon != 0.0)]
            if prev_wps:
                prev = prev_wps[-1]
                dn, de = local_xy_m(prev.lat, prev.lon, land_wp.lat, land_wp.lon)
                if math.hypot(dn, de) > 5.0:
                    self.state["hdg"] = round((math.degrees(math.atan2(de, dn)) + 360.0) % 360.0, 1)
                self.state["entry"] = max(10.0, round(prev.alt_agl - land_wp.alt_agl, 1))
                if prev.cmd == 31 and abs(prev.p2) > 10.0:
                    self.state["loiter"] = abs(prev.p2)
        # If no NAV_LAND in file, keep current Touchdown & Auto-Land site intact so Mission links to Auto-Land!

        self.schedule_dem()
        self._recompute(recenter=True)

    def load_bin(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "Load TECS Params from .bin Log", "", "DataFlash Logs (*.bin *.BIN)")
        if not path:
            return
        try:
            from pymavlink import mavutil
            mlog = mavutil.mavlink_connection(path)
            params = {}
            lat, lon = None, None
            while True:
                msg = mlog.recv_match(type=["PARM", "GPS"], blocking=False)
                if msg is None:
                    break
                if msg.get_type() == "PARM":
                    params[msg.Name] = float(msg.Value)
                elif msg.get_type() == "GPS" and lat is None and getattr(msg, "Status", 0) >= 3 and getattr(msg, "Lat", 0) != 0:
                    lat, lon = float(msg.Lat), float(msg.Lng)
            if params.get("TECS_LAND_ARSPD", -1) > 0:
                self.state["arspd"] = params["TECS_LAND_ARSPD"]
            elif "AIRSPEED_CRUISE" in params:
                self.state["arspd"] = params["AIRSPEED_CRUISE"]
            if params.get("TECS_SINK_MAX", -1) > 0:
                self.state["smax"] = params["TECS_SINK_MAX"]
            if params.get("LAND_FLARE_ALT", -1) > 0:
                self.state["flare_alt"] = params["LAND_FLARE_ALT"]
            if params.get("LAND_FLARE_SEC", -1) > 0:
                self.state["flare_sec"] = params["LAND_FLARE_SEC"]
            if "RNGFND_LANDING" in params:
                self.state["rngfnd_landing"] = bool(int(params["RNGFND_LANDING"]))
            if "TECS_PITCH_MIN" in params and params["TECS_PITCH_MIN"] < 0:
                self.state["tecs_pitch_min"] = float(params["TECS_PITCH_MIN"])
            if lat is not None and lon is not None:
                self.state["lat"] = lat
                self.state["lon"] = lon
                self.schedule_dem()
                self._recompute(recenter=True)
            else:
                self._recompute(recenter=False)
        except Exception as exc:
            QMessageBox.critical(self, "Log Load Error", str(exc))

    def export_waypoints(self) -> None:
        if self._plan is None:
            return
        out, _ = QFileDialog.getSaveFileName(self, "Export Mission Planner Waypoints", "autoland.waypoints", "Waypoints (*.waypoints);;All Files (*)")
        if not out:
            return
        td_msl = self._terrain_msl[0] if self._terrain_msl else 0.0
        n = export_qgc_waypoints(self.state["lat"], self.state["lon"], self._plan.waypoints, out, self._mission_wps, home_msl=td_msl)
        QMessageBox.information(self, "Export Complete", f"Saved {n} waypoints (including {len(self._mission_wps)} mission WPs) to:\n{out}")


def main() -> None:
    qt_app = QApplication(sys.argv)
    win = AutoLandPlannerWindow()
    win.show()
    sys.exit(qt_app.exec())


if __name__ == "__main__":
    main()
