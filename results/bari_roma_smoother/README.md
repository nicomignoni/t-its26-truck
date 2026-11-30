# Bari–Roma refueling and tighter speed-change bound

Run from `src/julia` with `julia --project=. results/bari_roma_smoother/reproduce.jl`.
The script regenerates the files in this directory; it does not write to `results/bari_roma`.
The input is the existing Bari–Roma road and heavy truck, with 80 L initially, departure at 04:30, a 30-minute departure sweep, a 480 s segment-time limit, and a 0.0042 (m/s)/m speed-change bound.
All other model settings are defaults; `run_config.json` records the complete configuration.

The first joint case purchases approximately 41.18 L and consumes 121.17 L; both delivery windows are met without waiting.
The operational comparison varies initial inventory between 80 L and 120 L and departure between 04:30 and 05:00.
The three departures yield identical solutions here, so they are not independent evidence of a general advantage.
Only the three 120 L sequential cases recovered; their paired average cost is 3.76% above the joint result.
The 80 L sequential failures indicate failure to recover, not proven infeasibility.
Window-blind and joint solutions coincide, because no recovered case waits.
The truck and delivery assumptions in the input files are illustrative.

The sum of absolute changes in successive endpoint speeds is 1023.4 m/s for the first joint case.
A fresh run with the current solver using 200 L, 06:00, 480 s and the default 0.01 (m/s)/m bound yielded 1320.5 m/s; this is a 22.5% reduction on that metric, with different fuel and departure conditions.
That fresh run is not the historical result in `results/bari_roma`: it produced a different fuel consumption and route profile.
The tighter bound limits individual changes but does not penalize oscillations; the new profile remains visibly bumpy and should not be claimed to be smoother than the historical joint profile.
The route is discretized into approximately 1 km segments, and neither interpolation nor averaging has been applied to the saved speeds.
