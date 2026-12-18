# ArduPlane Auto-Land & Terrain Planner

Cross-platform (**Windows & Linux**) ArduPlane Auto-Land & Mission Planner with live satellite maps, DEM terrain elevation profile, wind/flare/dispersion modeling, obstacle clearance analysis, and Mission Planner `.waypoints` (`QGC WPL 110`) import/export.

## Features
- **Interactive Satellite & Hybrid Maps:** Default **Esri Satellite** (`maxZoom: 18`), **Google Hybrid**, **Google Satellite**, and **OpenStreetMap**. Left-click to add Mission Waypoints, `Ctrl + Click` to mark Obstacles, right-click for quick actions, `Delete` to remove selected items, and click the Runway to edit dimensions/heading (`RWY XX/YY`).
- **TECS, Wind & Flare Physics:** Computes glide geometry from `TECS_LAND_ARSPD`, `TECS_SINK_MAX` (`0.70 × TECS_SINK_MAX`), or custom angle, with headwind/crosswind groundspeed correction, `LAND_FLARE_ALT` / `LAND_FLARE_SEC` flare curve, `RNGFND_LANDING` (LiDAR vs Baro), and `TECS_PITCH_MIN` check.
- **Touchdown Dispersion & Landing Analysis:** Computes expected **Undershoot / Overshoot** box on the runway, **Groundspeed**, and **Runway Adequacy** in the **Landing Analysis** popup, plus a live **Compass & Wind Rose** and **Draggable Distance/Bearing Measure** tool.
- **Traffic Pattern & Unified Mission Waypoints:** Supports **Straight-In**, **Left/Right Traffic Pattern**, **Loiter-to-Alt / Direct Entry**, **Traffic Hold Presets** (`LOITER_TURNS`, `LOITER_TO_ALT`, `LOITER_TIME`, `LOITER_UNLIM`), and global/per-waypoint **Altitude Frame** (`Relative`, `Absolute`, `Terrain`).
- **Elevation & Clearance Profile:** Fetches Open-Meteo DEM elevation (with caching & offline fallback), models uniform canopy height and surveyed **Tree / Building / Tower / Custom** obstacles across runway, approach, and pattern legs.
- **Site Sessions & Logs:** Save/Load sites (`.json`), load TECS/Flare/Sensor params from `.bin` logs, and import/export combined `.waypoints` (`QGC WPL 110`) in **Dark** or **Light** mode.
- **Engineering Reference:** Includes [ArduPlane_AutoLand_Reference.tex](ArduPlane_AutoLand_Reference.tex) and [ArduPlane_AutoLand_Reference.pdf](ArduPlane_AutoLand_Reference.pdf).

## Quick Start (Windows & Linux)
```bash
python -m venv .venv
# Windows:
.venv\Scripts\pip install -r requirements.txt
.venv\Scripts\python app.py

# Linux:
.venv/bin/pip install -r requirements.txt
.venv/bin/python app.py
```
