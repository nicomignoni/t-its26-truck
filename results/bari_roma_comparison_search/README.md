# Bari–Roma planner comparison: exploratory search

This is an exploratory search, not a pre-registered test or a statistical estimate of general superiority. It uses the existing Bari–Roma road and heavy truck, with the same physical settings as `bari_roma_smoother`: 480 s maximum per segment and a velocity-change bound of 0.0042 (m/s)/m; all other settings are defaults. The CSV inputs, Julia 1.12.6, and the implementation hashes are recorded in `input_sha256.txt`. The road's Nola window is 08:00–12:00 and Roma's is 12:00–18:00, repeating every 24 hours. Fuel and delivery parameters are illustrative.

## Search and reproduction

From `src/julia`, run:

```sh
julia --project=. results/bari_roma_comparison_search/screen.jl
julia --project=. results/bari_roma_comparison_search/nearby.jl
julia --project=. results/bari_roma_comparison_search/plot.jl
```

These scripts overwrite their outputs in this folder. `screen.csv` records all 18 joint and window-blind attempts for departures 06:00, 07:00 and 08:00, crossed with initial inventories 80, 120 and 160 L. `nearby.csv` records all three methods at 07:55, 08:00 and 08:05 with 120 L, plus sequential attempts at 07:00/80 L, 08:00/80 L and 06:00/120 L. All selected 120 L plans are saved as JSON; the 08:00 figures label the sequential and window-blind curves `Seq.` and `Blind`. The plotting script also creates `route_data.json` and `cost_comparison.pdf` from these saved plans without re-solving. The hashes record the implementation used for the original solves; the plotting code in `experiments.jl` was subsequently extended. The focused departures were chosen after seeing the first screen, so they are follow-up cases, not independent validation. Runtime includes compilation in the first invocation and is not a benchmark.

Each method is assessed by the same exact replay and cost: time price times elapsed time plus fuel price times the sum of purchased and consumed fuel. Purchased and consumed fuel are both charged under this existing objective, so cost should be interpreted according to that model. A `false` result is failure to recover a route, not proof of infeasibility. This search did not change the planners, the road, or the delivery windows.

## Selected case: 08:00, 120 L

| Method | Exact cost | Trip time (h) | Waiting (h) | Fuel bought (L) | Nola arrival |
|---|---:|---:|---:|---:|---|
| Joint | 542.83 | 9.25 | 0.00 | 18.08 | 11:59:42 |
| Window-blind | 1083.46 | 29.32 | 19.22 | 0.00 | 12:46:39 |
| Sequential | 1085.96 | 29.76 | 18.67 | 0.00 | 13:19:46 |

The joint plan accelerates to reach Nola before closing, stops to refuel, and finishes both deliveries on the same day. The other two arrive after closing and wait for the next daily opening. This illustrates a situation in which the joint solution outperforms both recovered baselines, with a cost 49.9% lower than the window-blind solution and 50.0% lower than the sequential solution. These are local solver results, not proof of global optimality or general superiority.

The joint solution arrives only about 18 seconds before closing and finishes with almost no fuel. The model has no uncertainty, safety buffer, driver rest, queueing or day-of-week variation; the next opening is assumed to occur exactly 24 hours later. Real-life robustness is therefore not established and this case should not be presented as a realistic guaranteed schedule.

At 08:05, joint again arrives before closing by about 14 seconds, while both baselines miss it. At 07:55, all three reach the following day's opening; the joint solution costs 2.7% less than window-blind and 2.8% less than sequential, but its trip lasts about 28.8 hours. At 07:00 with 80 L, the joint solver finds a cost of 1136.19 while the window-blind solver finds 582.88 and reaches the original window about 6 seconds before closing; the sequential solver fails to recover. At 08:00 with 160 L, joint also costs more than window-blind. These counterexamples and all other screened outcomes remain in the CSV files. The arrival margins and sudden changes across adjacent cases expose sensitivity to local optimization and the window discontinuity.
