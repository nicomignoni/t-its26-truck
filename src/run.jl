include("Simulation.jl")
using .Simulation
length(ARGS)<=8 || error(
    "Usage: run [road.csv [truck.json [output_dir [initial_L [start_s [sweep_span_s [focus_endpoint [max_segment_s]]]]]]]]",
)
arg(i, default)=length(ARGS)>=i ? ARGS[i] : default
println(
    Simulation.main(
        road = arg(1, Simulation.DEFAULT_ROAD),
        truck = arg(2, Simulation.DEFAULT_TRUCK),
        out = arg(3, joinpath(Simulation.ROOT, "results")),
        initial_fuel = parse(Float64, arg(4, "1.2")),
        start = parse(Float64, arg(5, "0")),
        sweep_span = parse(Float64, arg(6, "360")),
        focus = length(ARGS)>=7 ? parse(Int, ARGS[7]) : nothing,
        settings = length(ARGS)>=8 ? Simulation.Settings(max_segment_s=parse(Float64, ARGS[8])) : Simulation.Settings(),
    ),
)
