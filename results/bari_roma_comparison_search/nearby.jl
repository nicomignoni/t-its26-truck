include(joinpath(@__DIR__, "..", "..", "src", "Simulation.jl"))
using .Simulation
import JSON
root = Simulation.ROOT
road = Simulation.load_road(joinpath(root, "data", "road", "bari_roma.csv"))
truck = Simulation.load_truck(joinpath(root, "data", "truck", "heavy_delivery_truck.json"))
settings = Simulation.Settings(max_segment_s = 480.0, velocity_change_per_m = 0.0042)
cases = [(28500.0, 120.0), (28800.0, 120.0), (29100.0, 120.0), (25200.0, 80.0), (28800.0, 80.0), (21600.0, 120.0)]
open(joinpath(@__DIR__, "nearby.csv"), "w") do io
    println(io, "start_s,initial_L,method,success,cost,elapsed_s,wait_s,purchased_L,consumed_L,nola_arrival_s,nola_wait_s,roma_arrival_s,roma_wait_s,solve_s")
    flush(io)
    for (start, fuel) in cases, mode in (:joint, :blind, :sequential)
        if (start, fuel) in cases[4:end] && mode != :sequential
            continue
        end
        timed = @timed mode == :sequential ? Simulation.sequential(road, truck, settings, start, fuel) : Simulation.plan_trip(road, truck, settings, start, fuel; mode)
        p = timed.value
        values = isnothing(p) ? fill("NA", 9) :
            (p.cost, p.elapsed, sum(p.wait), sum(p.refill), sum(p.burn), p.arrival[244], p.wait[244], p.arrival[end], p.wait[end])
        println(io, join((start, fuel, mode, !isnothing(p), values..., timed.time), ','))
        flush(io)
        if !isnothing(p)
            open(joinpath(@__DIR__, "trip_$(Int(start))_$(Int(fuel))_$(mode).json"), "w") do saved
                JSON.print(saved, p)
            end
        end
        println((start, fuel, mode, !isnothing(p), values..., timed.time))
        flush(stdout)
    end
end
