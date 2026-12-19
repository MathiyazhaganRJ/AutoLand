# Future Feature Roadmap (On Hold)

To implement these in a future session, say: **"Read `ROADMAP.md` and implement..."**

---

## 1. Minimalist Map-First UI (Shearwater-Style Layout)
- **Full-Bleed Map Canvas** (~85–90% of screen) with `2D / 3D` toggle (bottom-left) and `Overlay` switcher + live cursor `Lat | Lon | Elevation | Scale` bar (bottom-right).
- **Floating Top-Center Pill:** Search (`Lat, Lon` / place jump) + quick actions (`Import`, `Export`, `.bin`, `Measure`, `Theme`).
- **Slim Pure-Black Left Rail (~180 px):**
  - Top: `Tasking +` (active Mission / Auto-Land / Obstacles summary).
  - Bottom `Setup` menu in logical order, where clicking each item opens a clean **~300 px slide-out side drawer** (`×` to close):
    1. `Obstacles` (Surveyed Trees / Buildings / Towers / Canopy / Margin)
    2. `Altitude` (Global `Rel / Abs / Terrain` frame, Entry Alt, Base Alt, 3-Ray DEM)
    3. `Weather` (Wind Speed, Wind From, Gusts)
    4. `Comms / RF` (GCS location, RF Range, Antenna Height, LOS coverage)
    5. `Aircraft` (TECS params, Flare params, LiDAR, Mass, Drag Polar, Battery)
    6. `Tasks / Waypoints` (Runway, Traffic Pattern, Unified WPL 110 table, Mission Simulation Report)

---

## 2. RF Range & Terrain-Masked Line-of-Sight (LOS)
- Draw configurable **RF Range Perimeter** circle around Home / GCS.
- Compute **360° Terrain-Masked Radio LOS Polygon** using the cached Open-Meteo DEM (`dem_cache.json`) and GCS antenna height, highlighting shaded/blocked zones on the map and flagging any waypoint outside RF range or LOS.

---

## 3. Mission Energy & Battery Simulation (`energy.py`)
- **Aircraft & Battery Inputs:** Mass (`kg`), Wing Area `S`, Aspect Ratio `AR`, `CD0`, Oswald `e`, Propulsion Efficiency `η`, Battery capacity (`mAh` / `Cells` / `Wh`), and optional measured Cruise / Climb / Idle power (`W`) or `.bin` `BAT` log calibration.
- **Leg-by-Leg Simulation (Home → Takeoff → Mission WPs → Auto-Land → Touchdown):**
  - Wind-corrected groundspeed & crab angle (`V_gnd`, leg duration `t = D / V_gnd`)
  - Climb / descent power (`P_total = P_aero + m * g * h_dot / η`)
  - Cumulative `Wh`, `mAh`, and remaining Battery `%` at every waypoint
- **Outputs:** **Simulated Mission Report** popup (Total Distance, Flight Time, Energy Used, Reserve `%` at Touchdown, `PASS / LOW BATTERY` status) + **Battery `%` curve** on the `Mission Terrain` graph.

