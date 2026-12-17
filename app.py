"""ArduPlane Map-Based Auto-Land & Terrain Planner — Black/Grey/Green UI."""

from __future__ import annotations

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

from planner import Obstacle, PlanResult, compute_autoland_plan, export_qgc_waypoints
from terrain import along_and_cross_m, fetch_terrain_profile, local_xy_m

BASE_DIR = Path(__file__).resolve().parent
DEFAULT_LAT = 8.310135007359301
DEFAULT_LON = 77.31299391847618


class _DemWorker(QThread):
    done = Signal(int, list, str)

    def __init__(self, req_id: int, coords: List[tuple[float, float]]) -> None:
        super().__init__()
        self.req_id = req_id
        self.coords = coords

    def run(self) -> None:
        elevs, src = fetch_terrain_profile(self.coords, default_msl=0.0)
        self.done.emit(self.req_id, elevs, src)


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

    @Slot(int)
    def deleteObstacle(self, idx: int) -> None:
        self.win.delete_obstacle(idx)

    @Slot()
    def clearObstacles(self) -> None:
        self.win.clear_obstacles()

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
        }
        self._obstacles: List[Obstacle] = []
        self._terrain_msl: List[float] = []
        self._terrain_src: str = "Fetching DEM..."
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

    def on_js_params(self, data: dict) -> None:
        fetch_dem = bool(data.pop("fetch_dem", False))
        self.state.update(data)
        if fetch_dem:
            self.schedule_dem()
        self._recompute(recenter=False)

    def add_obstacle(self, lat: float, lon: float, h: float, r: float, name: str = "Obs") -> None:
        lbl = f"{name}{len(self._obstacles) + 1}" if name in ("Tree", "House", "Tower", "Obs") else name
        self._obstacles.append(Obstacle(lat, lon, h, r, lbl))
        self._recompute(recenter=False)

    def update_obstacle(self, idx: int, name: str, h: float, r: float) -> None:
        if 0 <= idx < len(self._obstacles):
            self._obstacles[idx].name = name
            self._obstacles[idx].height_agl = max(0.0, float(h))
            self._obstacles[idx].radius_m = max(1.0, float(r))
            self._recompute(recenter=False)

    def delete_obstacle(self, idx: int) -> None:
        if 0 <= idx < len(self._obstacles):
            self._obstacles.pop(idx)
            self._recompute(recenter=False)

    def clear_obstacles(self) -> None:
        self._obstacles.clear()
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
        th = _DemWorker(req_id, list(self._plan.sample_coords))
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

    def _recompute(self, recenter: bool = False) -> None:
        s = self.state
        ga = s["glide_angle"] if s["glide_angle"] > 0 else None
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
            clearance_margin_m=s["margin"],
            obstacles=self._obstacles,
            terrain_msl=self._terrain_msl if len(self._terrain_msl) == 41 else None,
        )
        p = self._plan
        dists = p.sample_dists_m
        if len(self._terrain_msl) == len(dists):
            terr = (np.array(self._terrain_msl, dtype=float) - self._terrain_msl[0]).tolist()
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
            if 0.0 <= along <= p.loiter_dist_m and cross <= (60.0 + obs.radius_m):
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

        payload = {
            "td": [s["lat"], s["lon"]],
            "hdg": s["hdg"],
            "arspd": s["arspd"],
            "smax": s["smax"],
            "entry": s["entry"],
            "base": s["base"],
            "margin": s["margin"],
            "surrounding_h": surr_h,
            "loiter_radius": s["loiter"],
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
            "wps": [{"seq": w.seq, "cmd": w.cmd, "name": w.cmd_name, "lat": w.lat, "lon": w.lon, "alt": w.alt_agl} for w in p.waypoints],
            "obstacles": [{"idx": i, "lat": o.lat, "lon": o.lon, "height": o.height_agl, "radius": o.radius_m, "name": o.name} for i, o in enumerate(self._obstacles)],
        }
        self.web.page().runJavaScript(f"if (typeof syncFromPython === 'function') syncFromPython({json.dumps(payload)});")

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
        wps = []
        for ln in lines[1:]:
            parts = ln.strip().split("\t")
            if len(parts) < 11:
                continue
            cmd = int(float(parts[3]))
            lat, lon, alt = float(parts[8]), float(parts[9]), float(parts[10])
            p2 = float(parts[5])
            if lat != 0.0 or lon != 0.0:
                wps.append((cmd, lat, lon, alt, p2))
        land_wp = next((w for w in reversed(wps) if w[0] == 21), None)
        if land_wp is None:
            QMessageBox.warning(self, "No LAND Waypoint", "No MAV_CMD_NAV_LAND (21) found in file.")
            return
        self.state["lat"] = land_wp[1]
        self.state["lon"] = land_wp[2]
        self.state["base"] = land_wp[3]

        # Find final approach waypoint before LAND to infer heading & entry alt
        idx_land = wps.index(land_wp)
        prev_wps = [w for w in wps[:idx_land] if w[0] in (16, 31)]
        if prev_wps:
            prev = prev_wps[-1]
            dn, de = local_xy_m(prev[1], prev[2], land_wp[1], land_wp[2])
            if math.hypot(dn, de) > 5.0:
                self.state["hdg"] = round((math.degrees(math.atan2(de, dn)) + 360.0) % 360.0, 1)
            self.state["entry"] = max(10.0, round(prev[3] - land_wp[3], 1))
            if prev[0] == 31 and prev[4] > 10.0:
                self.state["loiter"] = prev[4]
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
        n = export_qgc_waypoints(self.state["lat"], self.state["lon"], self._plan.waypoints, out)
        QMessageBox.information(self, "Export Complete", f"Saved {n} Auto-Land waypoints to:\n{out}")


def main() -> None:
    qt_app = QApplication(sys.argv)
    win = AutoLandPlannerWindow()
    win.show()
    sys.exit(qt_app.exec())


if __name__ == "__main__":
    main()
