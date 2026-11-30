include(joinpath(@__DIR__, "..", "..", "src", "Simulation.jl"))
using .Simulation
import CSV

root = Simulation.ROOT
road = joinpath(root, "data", "road", "bari_roma.csv")
truck = joinpath(root, "data", "truck", "heavy_delivery_truck.json")
out = @__DIR__
s = Simulation.Settings(max_segment_s = 480.0, velocity_change_per_m = 0.0042)
Simulation.main(; road, truck, out, initial_fuel = 80.0, start = 16200.0,
                sweep_span = 1800.0, focus = 244, settings = s)

# Export representative speeds so profile smoothness can be checked numerically.
r, t = Simulation.load_road(road), Simulation.load_truck(truck)
p = Simulation.plan_trip(r, t, s, 16200.0, 80.0)
isnothing(p) && error("Representative route could not be recovered")
CSV.write(joinpath(out, "speed_profile.csv"),
          (; distance_m = (0:length(r.limit)) .* r.d, speed_m_s = p.v))
