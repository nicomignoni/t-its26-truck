include("Simulation.jl")
using .Simulation
length(ARGS) <= 6 || error("Usage: run [road.csv [truck.json [output_dir [initial_L [start_s [max_segment_s]]]]]]")
arg(i, default) = length(ARGS) >= i ? ARGS[i] : default
println(Simulation.main(
    road = arg(1, Simulation.DEFAULT_ROAD),
    truck = arg(2, Simulation.DEFAULT_TRUCK),
    out = arg(3, joinpath(Simulation.ROOT, "results")),
    initial_fuel = parse(Float64, arg(4, "1.2")),
    start = parse(Float64, arg(5, "0")),
    settings = length(ARGS) >= 6 ? Simulation.Settings(max_segment_s = parse(Float64, ARGS[6])) : Simulation.Settings(),
))
