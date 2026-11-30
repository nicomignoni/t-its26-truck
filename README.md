# Delivery-route experiments

From the repository root, instantiate the Julia environment once and run the supplied example.

```sh
julia --project=src/julia -e 'using Pkg; Pkg.instantiate()'
src/julia/run
```

The default run writes PDFs, CSV data, a run configuration JSON and LaTeX table bodies to `src/julia/results`. To change the inputs, pass the following positional arguments in order. Paths are relative to the calling directory.

```sh
src/julia/run path/to/road.csv path/to/truck.json path/to/output 1.2 0 360 14
```

The optional arguments specify initial fuel in liters, initial clock time in seconds, departure sweep span in seconds and the delivery endpoint to track. An eighth positional argument sets the maximum traversal time per segment in seconds. The default tracked delivery has the narrowest window relative to its period. The Julia entry point `Simulation.main(; road, truck, out, initial_fuel, start, sweep_span, sweep_points, focus, settings)` also accepts a `Simulation.Settings` object for costs, smoothing widths and operational limits.

## Input data

Use a CSV with a header and one row per endpoint in travel order. The required columns are numeric, use decimal points, and can appear in any order. CSV.jl handles quoted fields. Additional columns, such as location names, are ignored. The origin has distance zero and has no row.

| Column | Meaning |
|---|---|
| distance_m | Cumulative distance in meters on an equally spaced grid |
| speed_limit_m_s | Endpoint speed limit in m/s |
| slope_rad | Road angle on the incoming segment in radians, positive uphill |
| station | 1 if refueling is available at the endpoint, otherwise 0 |
| payload_kg | Mass delivered at the endpoint in kg |
| unload_s | Unloading duration in seconds |
| opening_s, closing_s, period_s | Opening and inclusive closing within a repeating cycle, and cycle duration in seconds |

Set all five delivery fields to zero for an ordinary endpoint. A positive period identifies a delivery and enforces a stop, including when its payload is zero. A station can coincide with a delivery. Initial velocity and acceleration are zero. The segment entering a delivery carries that delivery's payload.

Truck JSON files follow the parameter names and units in `data/truck/heavy_delivery_truck.json`. Both consumption coefficients apply to power in watts. The nonlinear solver evaluates the positive-part surrogate in kW and converts back to watts for fuel flow. The same numerical positive-part width applies to waiting times in seconds. The default time cost is 30 currency units per hour and the objective applies 1.70 currency units per liter to both fuel purchased and fuel consumed.

The default spatial velocity-change bound is 0.01 (m/s)/m, corresponding to at most 36 km/h per kilometer. Set `velocity_change_per_m` in `Simulation.Settings` to adjust it. The bound, stopping pattern, speed limits and maximum segment time must be mutually compatible.

The supplied road is a synthetic 9 km delivery run with a station at the first delivery and a second standalone station. The 1.2 L starting inventory deliberately makes refueling relevant on a short route. Select an appropriate initial inventory for other routes and tanks.

## Downloading a truck route

From the repository root, use Python 3 with NumPy and Requests. Supply origin and destination as WGS84 latitude,longitude in travel order. A CSV filename selects the Julia schema. Without a delivery file, all endpoints have zero delivery fields. The original JSON export remains available by using a JSON output filename.

```sh
python3 src/python/route_data.py 41.130411,16.81098 41.9353764,12.658369 \
  src/julia/data/road/bari_roma.csv \
  --deliveries src/julia/data/road/bari_roma.deliveries.json --step-m 1000
```

Each optional delivery in the JSON array specifies its coordinates and the five delivery fields from the CSV schema. The router visits those coordinates **in order**, including road access to intermediate sites. A final job at the destination uses the destination coordinates. Jobs snap to the closest distance-grid endpoint; overlapping or adjacent mandatory stops require a finer grid. Use `--cache-dir DIR` to reuse successful public API responses across runs; a fresh directory retrieves a new snapshot.

- **Road and speed.** Valhalla routes a 40 t, 16.5 m truck on OpenStreetMap. The limit for each cell is the lowest reported limit on its constituent edges, subject to the experiment's 80 km/h cap. Unknown limits use 50 km/h. Both speeds are configurable with `--speed-cap-kmh` and `--fallback-kmh`. The sidecar lists cells containing any fallback. [Valhalla](https://valhalla.github.io/valhalla/) · [OpenStreetMap attribution and ODbL](https://www.openstreetmap.org/copyright)
- **Slope.** Sample elevation at the origin and each endpoint and calculate the angle from net elevation change over along-route distance. The result is a cell-average terrain grade. Bridges, tunnels and short climbs within a cell can differ from this estimate. [Open-Meteo elevation API and Copernicus GLO-90](https://open-meteo.com/en/docs/elevation-api) · [CC BY 4.0 attribution](https://open-meteo.com/en/license)
- **Stations.** Overpass supplies mapped fuel sites within `--station-radius-m` (default 150 m) of the full polyline. Explicit diesel/HGV exclusions and private access are filtered. A local truck route visits each remaining site from up to 2 km upstream and rejoins up to 2 km downstream. The station flag requires a waypoint close to the pump and a routed distance within −150 to +800 m of the original path. This screens out many opposite-carriageway stations. The model snaps each accepted site to one endpoint and omits the short detour. Unknown diesel/HGV tags, pump availability and map errors remain sources of uncertainty. [Overpass API](https://overpass-api.de/)
- **Provenance.** The adjacent `.sources.json` records routing parameters, snapped waypoints, grid coordinates, source elevations, speed fallback, pump IDs, route-access checks and delivery assumptions. The CSV has exactly the nine columns expected by the Julia loader.

### Bari–Nola–Roma

The trip starts at Interporto Regionale della Puglia in Bari, makes one delivery at Interporto Campano in Nola, and finishes at Centro Agroalimentare Roma in Guidonia Montecelio. Bari and Nola coordinates come from the transport regulator's open 2023 freight-terminal dataset (CC BY 4.0). Rome's destination is taken from the market operator's published site location. The two loads, service times and Nola appointment are scenario inputs. The Roma window uses the produce market's weekday opening hours as a proxy for receipt. The periodic model represents repeated weekdays. [ART freight-terminal data](https://bdt.autorita-trasporti.it/catalogo-opendata/dataset/?id=10) · [Roma market location](https://agroalimroma.it/contatti/) · [Roma market hours](https://agroalimroma.it/orari-di-apertura/)

The target 1 km step is a compromise for intercity experiments. The generator divides the entire polyline into equal cells and includes the destination exactly. Halving the requested step roughly doubles the number of speed, time and fuel states. At the example's origin, the first cell includes a 20 km/h limit. Starting from rest with the manuscript's average-speed equation requires at least 359 s to traverse this cell. The example uses a 480 s bound per cell, 200 L initial fuel, and a 06:00 local departure.

Run the existing comparison suite on this CSV with a separate output directory. Endpoint 244 is Nola. The sweep moves departure from 06:00 to 07:00.

```sh
src/julia/run src/julia/data/road/bari_roma.csv src/julia/data/truck/heavy_delivery_truck.json \
  src/julia/results/bari_roma 200 21600 3600 244 480
```

## Experiments and interpretation

- **Route.** The first paired instance supplies the speed, fuel and clock profiles. The exact clock includes driving, waiting, unloading and refilling. Availability constrains the start of unloading.
- **Operational comparison.** Three departure times and two starting inventories are paired across methods. The joint planner uses two deterministic velocity initializations, a relaxed station product, threshold-based stop selection, a fixed-stop re-solve and exact recovery. If the selected stops fail, it tries allowing refills at all stations and stopping at each. The window-blind planner follows the same procedure with waiting omitted from its planning objective. Both are scored with exact waiting.
- **Sequential baseline.** First minimize driving fuel for three travel-time budgets (1.05, 1.25 and 1.60 times the speed-limit travel time with mandatory stops). Then fit a refueling schedule, testing the mandatory stations, individual additional stations and all stations. Only endpoint speeds at and adjacent to added stops may change. Keep the feasible candidate with the lowest exact cost. The candidate station sets form a heuristic on routes with many stations.
- **Operational table.** Feasible counts cover every attempted instance. Mean physical quantities and relative cost use the paired successes of that method and the joint planner. A positive relative cost means that the comparator cost more. The CSV of individual attempts includes objective values, elapsed time, waiting, liters purchased and liters consumed, with failed attempts marked explicitly.
- **Sensitivity.** At each new departure time the joint planner solves again. The figure shows the selected relaxed plan's predicted duration, the recovered trip's exact duration, and a time-only replay of the recovered speeds and refills with smooth waiting. The latter isolates the time recursion and is omitted if replay leaves the surrogate time or fuel bounds. Cycle zero is the first availability window.
- **Computational table.** Compare the first 12 segments (or the full route when shorter), the full route and a twice-refined grid. The prefix preserves the payload originally carried for later deliveries. Runtime includes both initializations and any stop restoration or retry, after warm-up. The reported median and 95th percentile include failures. On the prefix, enumerate optional refueling branches and window cycles that could improve the incumbent within its time-cost bound. Each subproblem permits service within its assigned window and uses exact consumption. Replay applies the earliest eligible service rule. The reference is the best exact cost among the incumbent and locally solved branches. Branch counts show successful over attempted solves. The gap is averaged only when at least one reference branch was solved. Enumeration is skipped above 512 branches per instance.

For inclusion in LaTeX, load `booktabs` and `tabularx` and input each table body inside a full-width IEEE `table*` float. The bodies use the manuscript's `\CH` macro.

The 200 L Bari–Roma case produces no refueling in the recovered solutions. The solver may fail for other starting fuel levels or departure times. Failed solves are reported as missing results and do not establish infeasibility. The objective includes both purchased and consumed fuel at the same coefficient.
