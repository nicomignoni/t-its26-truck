include(joinpath(@__DIR__, "..", "..", "src", "Simulation.jl"))
using .Simulation
root = Simulation.ROOT
road = Simulation.load_road(joinpath(root, "data", "road", "bari_roma.csv"))
truck = Simulation.load_truck(joinpath(root, "data", "truck", "heavy_delivery_truck.json"))
settings = Simulation.Settings(max_segment_s = 480.0, velocity_change_per_m = 0.0042)
open(joinpath(@__DIR__, "screen.csv"), "w") do io
    println(io, "start_s,initial_L,method,success,cost,elapsed_s,wait_s,purchased_L,consumed_L,nola_arrival_s,roma_arrival_s,solve_s")
    flush(io)
    for start in (21600.0, 25200.0, 28800.0), fuel in (80.0, 120.0, 160.0), mode in (:joint, :blind)
        timed = @timed Simulation.plan_trip(road, truck, settings, start, fuel; mode)
        p = timed.value
        values = isnothing(p) ? fill("NA", 7) :
            (p.cost, p.elapsed, sum(p.wait), sum(p.refill), sum(p.burn), p.arrival[244], p.arrival[end])
        println(io, join((start, fuel, mode, !isnothing(p), values..., timed.time), ','))
        flush(io)
        println((start, fuel, mode, !isnothing(p), values..., timed.time))
        flush(stdout)
    end
end
