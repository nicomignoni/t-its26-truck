module Simulation

import CSV
using JuMP, Ipopt, JSON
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
        entry = data[key]
        entry["unit"] == unit || error("Expected $unit for $key")
        value = Float64(entry["value"])
        isfinite(value) && (key == "minimum_acceleration" ? value < 0 : value > 0) || error("Invalid $key")
        value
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

segment_mass(road_data, truck_data) = truck_data.mass .+ reverse(cumsum(reverse(road_data.payload)))
function power(velocity, acceleration, mass, slope, truck_data)
    force = mass*(acceleration + 9.81*(truck_data.rolling + sin(slope))) +
        (0.5*1.1839*truck_data.drag*truck_data.area)*velocity^2
    velocity*force
end
positive(x, e) = x < 0 ? e^2/(2*(hypot(x, e)-x)) : (x+hypot(x, e))/2
fuel_rate(power, truck_data) = truck_data.linear*power + truck_data.quadratic*power^2

function exact_wait(arrival, opening, closing, period)
    phase = mod(arrival, period)
    phase > closing ? period+opening-phase : max(opening-phase, 0)
end

function smooth_wait(arrival, opening, closing, period, max_index, settings)
    # The floor kernels have disjoint interiors. At most one term is fractional.
    cycle_position = arrival/period
    nearest_cycle = clamp(round(Int, cycle_position), 0, max_index)
    smoothed_cycle = if nearest_cycle == 0
        zero(cycle_position)
    else
        transition = clamp(((cycle_position-nearest_cycle)/settings.floor_width+1)/2, 0, 1)
        nearest_cycle-1 + transition^3*(10+transition*(-15+6transition))
    end
    phase = arrival-period*smoothed_cycle
    scaled_closing = (phase-closing)/settings.indicator_s
    sigmoid = scaled_closing >= 0 ? inv(1+exp(-scaled_closing)) : exp(scaled_closing)/(1+exp(scaled_closing))
    positive(opening-phase, settings.positive_width) + sigmoid*(period+opening-phase)
end
horizon(road_data, truck_data, settings, start) =
    start +
    length(road_data.limit)*settings.max_segment_s +
    count(road_data.station)*truck_data.capacity*settings.seconds_per_liter +
    sum(road_data.period-road_data.closing+road_data.opening+road_data.unload)

include("planner.jl")
include("experiments.jl")

end
