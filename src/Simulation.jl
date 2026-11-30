module Simulation

import CSV
using JuMP, Ipopt, JSON, Statistics
using CairoMakie

const ROOT = dirname(@__DIR__)
const DEFAULT_ROAD = joinpath(ROOT, "data", "road", "synthetic.csv")
const DEFAULT_TRUCK = joinpath(ROOT, "data", "truck", "heavy_delivery_truck.json")

"""One row per segment endpoint. Distances are cumulative from zero."""
function load_road(path)
    required = (:distance_m, :speed_limit_m_s, :slope_rad, :station, :payload_kg,
                :unload_s, :opening_s, :closing_s, :period_s)
    # Inspect the original header before CSV.File disambiguates duplicate names.
    headers = CSV.Rows(path; header=false, delim=',', limit=1, stripwhitespace=true)
    isempty(headers) && error("Road CSV needs a header")
    row = first(headers)
    names = [row[key] for key in propertynames(row)]
    for key in required
        count(isequal(string(key)), names) == 1 || error("Expected one column named $key")
    end
    table = CSV.File(path; delim=',', select=collect(required), types=Float64,
                     strict=true, stripwhitespace=true)
    isempty(table) && error("Road CSV needs at least one endpoint")
    length(propertynames(table)) == length(required) || error("Road row exceeds header width")
    columns = map(required) do key
        column = getproperty(table, key)
        all(x -> !ismissing(x) && isfinite(x), column) || error("Missing or nonfinite value in $key")
        convert(Vector{Float64}, column)
    end
    distance, limit, slope, station, payload, unload, opening, closing, period = columns
    d = first(distance)
    d > 0 && all(x -> isapprox(x, d), diff(distance)) ||
        error("Expected equal segment lengths from zero")
    all(>(0), limit) && all(in((0, 1)), station) || error("Invalid speed limit or station flag")
    for j in eachindex(period)
        if period[j] == 0
            all(iszero, (payload[j], unload[j], opening[j], closing[j])) ||
                error("Unexpected delivery data at $j")
        else
            0 <= opening[j] < closing[j] < period[j] && min(payload[j], unload[j]) >= 0 ||
                error("Invalid delivery at $j")
        end
    end
    (; d, distance, limit, slope, station = Bool.(station), payload, unload, opening, closing, period)
end

function load_truck(path)
    data = JSON.parsefile(path)["parameters"]
    function parameter(key, unit)
        p = data[key]
        p["unit"] == unit || error("Expected $unit for $key")
        v = Float64(p["value"])
        isfinite(v) && (key == "minimum_acceleration" ? v < 0 : v > 0) || error("Invalid $key")
        v
    end
    (;
        mass = parameter("empty_truck_mass", "kg"),
        amin = parameter("minimum_acceleration", "m/s^2"),
        amax = parameter("maximum_acceleration", "m/s^2"),
        capacity = parameter("fuel_tank_capacity", "L"),
        rolling = parameter("rolling_resistance_coefficient", "1"),
        drag = parameter("drag_coefficient", "1"),
        area = parameter("frontal_area", "m^2"),
        linear = parameter("fuel_rate_linear_coefficient", "L/(s W)"),
        quadratic = parameter("fuel_rate_quadratic_coefficient", "L/(s W^2)"),
    )
end

Base.@kwdef struct Settings
    max_segment_s::Float64 = 240
    accel_change_per_m::Float64 = 0.006
    velocity_change_per_m::Float64 = 0.01
    seconds_per_liter::Float64 = 2
    time_price::Float64 = 30/3600
    fuel_price::Float64 = 1.7
    positive_width::Float64 = 0.25  # scaled arguments in seconds and kW
    indicator_s::Float64 = 2
    floor_width::Float64 = 0.002
    product_tolerance::Float64 = 0.001
    refill_threshold::Float64 = 0.01
end

segment_mass(r, t) = t.mass .+ reverse(cumsum(reverse(r.payload)))
function power(v, a, m, slope, t)
    force = m*(a + 9.81*(t.rolling + sin(slope))) + (0.5*1.1839*t.drag*t.area)*v^2
    v*force
end
positive(x, e) = x < 0 ? e^2/(2*(hypot(x, e)-x)) : (x+hypot(x, e))/2
fuel_rate(p, t) = t.linear*p + t.quadratic*p^2

function exact_wait(arrival, opening, closing, period)
    phase = mod(arrival, period)
    phase > closing ? period+opening-phase : max(opening-phase, 0)
end

function smooth_wait(a, lo, hi, k, max_index, s)
    # The floor kernels have disjoint interiors. At most one term is fractional.
    x = a/k
    i = clamp(round(Int, x), 0, max_index)
    f = if i == 0
        zero(x)
    else
        y = clamp(((x-i)/s.floor_width+1)/2, 0, 1)
        i-1 + y^3*(10+y*(-15+6y))
    end
    phase = a-k*f
    z = (phase-hi)/s.indicator_s
    sigmoid = z >= 0 ? inv(1+exp(-z)) : exp(z)/(1+exp(z))
    positive(lo-phase, s.positive_width) + sigmoid*(k+lo-phase)
end
horizon(r, t, s, start) =
    start +
    length(r.limit)*s.max_segment_s +
    count(r.station)*t.capacity*s.seconds_per_liter +
    sum(r.period-r.closing+r.opening+r.unload)

include("planner.jl")
include("experiments.jl")

end
