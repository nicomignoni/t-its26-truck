include("Simulation.jl")
length(ARGS) == 1 || error("Usage: julia --project=src/julia src/julia/src/plot.jl OUTPUT_DIR")
Simulation.replot(only(ARGS))
