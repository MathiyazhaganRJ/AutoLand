# ArduPlane Auto-Land & Terrain Planner

Cross-platform (**Windows & Linux**) ArduPlane Auto-Land mission planner with live satellite map, DEM terrain elevation profile, surrounding canopy/obstacle clearance analysis, and Mission Planner `.waypoints` (`QGC WPL 110`) import/export.

## Features
- **Interactive Satellite / Street Map:** Click to set Touchdown `(Lat, Lon)`, rotate Landing Heading (`0–359°`), and place editable **Tree / House / Tower / Custom** obstacles.
- **TECS & Custom Glide Slope:** Computes approach geometry from `TECS_LAND_ARSPD` & `TECS_SINK_MAX` (`0.70 × TECS_SINK_MAX`) or custom glide angle (`°`), plus **Pseudo-Land Base** altitude support.
- **Terrain & Clearance Profile:** Fetches Open-Meteo DEM elevation (with offline fallback), models uniform **Surrounding Height (Trees/Houses m AGL)**, and plots **Terrain + Obstacles vs TECS Glide Path** alongside a **Clearance (m)** margin graph.
- **Site Sessions & Mission Planner Integration:** Save/Load landing sites (`.json`), load TECS parameters from `.bin` logs, and import/export `.waypoints` (`QGC WPL 110`).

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
