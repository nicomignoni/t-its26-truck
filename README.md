# Delivery-route experiments

From the repository root, instantiate the Julia environment once and run the supplied example.

```sh
julia --project=src/julia -e 'using Pkg; Pkg.instantiate()'
src/julia/run
```

The default run writes PDFs, CSV data and LaTeX table bodies to `src/julia/results`. To change the inputs, pass the following positional arguments in order. Paths are relative to the calling directory.

```sh
src/julia/run path/to/road.csv path/to/truck.json path/to/output 1.2 0 360 14
```

The last four arguments specify initial fuel in liters, initial clock time in seconds, departure sweep span in seconds and the delivery endpoint to track. They are optional. The default tracked delivery has the narrowest window relative to its period. The Julia entry point `Simulation.main(; road, truck, out, initial_fuel, start, sweep_span, sweep_points, focus, settings)` also accepts a `Simulation.Settings` object for costs, smoothing widths and operational limits.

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

Truck JSON files follow the parameter names and units in `data/truck/heavy_delivery_truck.json`. Both consumption coefficients apply to power in watts. The nonlinear solver evaluates the positive-part surrogate in kW and converts back to watts for fuel flow. The same numerical positive-part width applies to waiting times in seconds. The default time cost is 30 currency units per hour and fuel costs 1.70 per liter.

The supplied road is a synthetic 9 km delivery run with a station at the first delivery and a second standalone station. The 1.2 L starting inventory deliberately makes refueling relevant on a short route. Select an appropriate initial inventory for other routes and tanks.

## Experiments and interpretation

- **Route.** The first paired instance supplies the speed, fuel and clock profiles. The exact clock includes driving, waiting, unloading and refilling. Availability constrains the start of unloading.
- **Operational comparison.** Three departure times and two starting inventories are paired across methods. The joint planner uses two deterministic velocity initializations, a relaxed station product, threshold-based stop selection, a fixed-stop re-solve and exact recovery. If the selected stops fail, it tries allowing refills at all stations and stopping at each. The window-blind planner follows the same procedure with waiting omitted from its planning objective. Both are scored with exact waiting.
- **Sequential baseline.** First minimize driving fuel for three travel-time budgets (1.05, 1.25 and 1.60 times the speed-limit travel time with mandatory stops). Then fit a refueling schedule, testing the mandatory stations, individual additional stations and all stations. Only endpoint speeds at and adjacent to added stops may change. Keep the feasible candidate with the lowest exact cost. The candidate station sets form a heuristic on routes with many stations.
- **Operational table.** Feasible counts cover every attempted instance. Mean physical quantities and relative cost use the paired successes of that method and the joint planner. A positive relative cost means that the comparator cost more. The CSV of individual attempts includes objective values, elapsed time, waiting, liters purchased and liters consumed, with failed attempts marked explicitly.
- **Sensitivity.** At each new departure time the joint planner solves again. The figure shows the selected relaxed plan's predicted duration, the recovered trip's exact duration, and a time-only replay of the recovered speeds and refills with smooth waiting. The latter isolates the time recursion and is omitted if replay leaves the surrogate time or fuel bounds. Cycle zero is the first availability window.
- **Computational table.** Compare the first 12 segments (or the full route when shorter), the full route and a twice-refined grid. The prefix preserves the payload originally carried for later deliveries. Runtime includes both initializations and any stop restoration or retry, after warm-up. The reported median and 95th percentile include failures. On the prefix, enumerate optional refueling branches and window cycles that could improve the incumbent within its time-cost bound. Each subproblem permits service within its assigned window and uses exact consumption. Replay applies the earliest eligible service rule. The reference is the best exact cost among the incumbent and locally solved branches. Branch counts show successful over attempted solves. The gap is averaged only when at least one reference branch was solved. Enumeration is skipped above 512 branches per instance.

For inclusion in LaTeX, load `booktabs` and `tabularx` and input each table body inside a full-width IEEE `table*` float. The bodies use the manuscript's `\CH` macro.
