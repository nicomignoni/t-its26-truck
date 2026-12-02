include(joinpath(@__DIR__, "..", "..", "src", "Simulation.jl"))
using .Simulation
import JSON
road = Simulation.load_road(joinpath(Simulation.ROOT, "data", "road", "bari_roma.csv"))
function trip(name)
    p = JSON.parsefile(joinpath(@__DIR__, "trip_28800_120_$(name).json"))
    (; elapsed = p["elapsed"], (key => Float64.(p[string(key)]) for key in (:v, :remaining, :refill, :arrival, :wait, :burn))...)
end
Simulation.plot_theme()
plans = (("Joint", trip("joint"), "#162d50", :solid),
     ("Seq.", trip("sequential"), "#aa0000", :dash),
     ("Blind", trip("blind"), "#31744a", :dot))
settings = Simulation.Settings(max_segment_s=480.0, velocity_change_per_m=0.0042)
Simulation.save_route(@__DIR__, road, 28800.0, 120.0, plans, settings)
Simulation.route_figure(joinpath(@__DIR__, "comparison_0800.pdf"), road, 28800.0, 120.0, plans)
Simulation.cost_comparison_figure(joinpath(@__DIR__, "cost_comparison.pdf"), road, settings, 28800.0, plans)
