module TITS26_SI

using Infiltrator
using StaticArrays
using Random, Distributions, StatsBase
using JuMP

pos_part(x) = max(0.0, x)
pos_part(x, ϵ=1e-3) = ϵ * log(1 + exp(x/ϵ))

const GRAVIT_ACCEL = 9.81 # m/s^2
const AIR_DENSITY = 1.1839 # kg/m^3 at 25 °C 

abstract type Position end

struct Point{T} <: Position
    slope::T
    max_velocity::T
end

struct FuelStation{T} <: Position
    slope::T
    max_velocity::T
end

struct Location{T} <: Position
    slope::T
    max_velocity::T
    unload_time::T
    delivery_mass::T
    opening_interval::T
    opening_total_time::T
    opening_init_hour::T
end

slope(p::Position) = p.slope
max_velocity(p::Position) = p.max_velocity

opening_interval(::Position) = 0.0
opening_total_time(::Position) = 0.0
opening_init_hour(::Position) = 0.0
unload_time(::Position) = 0.0
delivery_mass(::Position) = 0.0

opening_interval(x::Location) = x.opening_interval
opening_total_time(x::Location) = x.opening_total_time
opening_init_hour(x::Location) = x.opening_init_hour
unload_time(x::Location) = x.unload_time
delivery_mass(x::Location) = x.delivery_mass

waiting_time(::Position, ::State) = 0.0
function waiting_time(p::Location, s::State)
    return (p.opening_interval + p.opening_total_time) * (1.0 - )
end

struct State{T}
    energy::T
    fuel_level::T
    travel_time::T
    truck_mass::T
end

Base.@kwdef struct Constants{F}
    step_length::F
    drag_coeff::F
    rolling_resist_coeff::F
    frontal_area::F
    refill_speed::F
    max_accel::F
    max_break::F
    max_fuel_level::F
    empty_truck_mass::F
    tradeoff_coeff::F
    cons_coeff::SVector{T, 3}
end

function quantity_from_profile!(quantity_profile, output)
    length_output = length(output)
    sum_quantity_fractions = sum(fraction for (fraction, _) in quantity_profile)
    current_index = 1
    for (fraction, quantity) in quantity_profile
        fraction /= sum_quantity_fractions 
        new_index = max(0, Int(ceil(length_output * fraction)))
        output[current_index:new_index] = quantity
        current_index = new_index
    end
end

# Random parameters generation
function Params(
    steps::UnitRange,
    rel_location_dist::Vector,
    rel_fuel_station_dist::Vector,
    slope_profile::Vector,
    max_velocity_profile::Vector,
    location_unload_time::Vector,
    location_delivery_mass::Vector, 
)
    @assert length(location_unload_time) == length(location_delivery_mass) == length(rel_location_dist)
    num_steps = length(steps)

    # Create the masks for locations and fuel stations
    rel_location_dist = cumsum(rel_location_dist ./ sum(rel_location_dist))
    rel_fuel_station_dist = cumsum(rel_fuel_station_dist ./ sum(rel_fuel_station_dist))

    location_indices = Int.(floor.(rel_location_dist * num_steps))
    fuel_stations_indices = Int.(floor.(rel_fuel_station_dist * num_steps))

    is_location, is_fuel_station = falses(num_steps), falses(num_steps)
    is_location[location_indices] = true 
    is_fuel_station[fuel_stations_indices] = true 

    # Steps that are not locations have 0 unload time and delivery mass
    unload_time, delivery_mass = zeros(num_steps), zeros(num_steps)
    unload_time[location_indices] = location_unload_time
    delivery_mass[fuel_stations_indices] = location_delivery_mass

    # Create the slope and velocity limit vectors
    slope, max_velocity = zeros(num_steps), zeros(num_steps)
    quantity_from_profile(slope_profile, slope)
    quantity_from_profile(max_velocity_profile, max_velocity)
end


function state_update(accel, refill, fuel_cons, s::State, p::Position, c::Constants)
    next_energy = s.energy + 2c.step_length * accel
    next_travel_time = s.travel_time
                     + 2c.step_length / (sqrt(next_energy) + sqrt(s.energy))
                     + refill / c.refill_speed + waiting_time(p, s) + unload_time(p)
    delta_travel_time = next_travel_time - s.travel_time
    next_fuel_level = s.fuel_level
                    + refill - fuel_cons * delta_travel_time
    return State(next_energy, next_travel_time, next_fuel_level)
end

function traction_force(accel, s::State, p::Position, c::Constants)
    truck_weight = c.truck_mass * accel
    rolling_resistance = c.drag_coeff * c.truck_mass * GRAVIT_ACCEL
    slope_resistance = sin(p.slope) * c.truck_mass * GRAVIT_ACCEL 
    drag = 0.5AIR_DENSITY * c.drag_coeff * c.frontal_area * s.energy
    return truck_weight + rolling_resistance + slope_resistance + drag 
end

function traction_power(traction_force, s::State)
    return traction_force * sqrt(s.energy)
end

function fuel_consumption(traction_power, c::Constants)
    pos_part_traction_power = pos_part(traction_power)
    baseline = c.cons_coeff[1]
    linear = c.cons_coeff[2] * pos_part_traction_power
    quadratic = c.cons_coeff[3] * pos_part_traction_power^2
    return baseline + linear + quadratic
end

function opt_model(init_state::State; solver)
    model = Model()
    @variable(model, accel[steps], lower_bound=max_break, upper_bound=max_accel)
    @variable(model, refill[steps], lower_bound=0.0)
    @variable(model, )
    energy = energy_dynamics(init_velocity^2, step_length, accel) 
end

function main()
    constants = Constants(
        step_length = 0.5 # meters
        drag_coeff = 0.8  
        rolling_resist_coeff = 0.01
        frontal_area = 10.0 # meters^2
        refill_speed = 0.3 # liters/sec
        max_accel = 3.0 # meters/sec
        max_break = -5.0 # meters/sec
        max_fuel_level = 300.0 # liters
        empty_truck_mass = 3000.0 # kg
        tradeoff_coeff = 0.5
    )

    # Location
    num_locations = 6
    num_steps = 10
    num_fuel_stations = 5
    max_slope = π/6 # radians
    step_length = 0.5 # meters
    opening_interval = 24.0 # hours
    opening_total_time = 10.0 # hours
    opening_init_hour = 0.0 # hours
    drag_coeff = 0.0
    rolling_resist_coeff = 0.0

    # Vehicle
    max_velocity = 120.0 # km/h
    max_parcel_mass = 50.0 # kg
    max_unload_time = 0.5 # hours

    # Derived parameters
    steps = 1:num_steps
    locations = sample(steps, num_locations, replace=false)
    fuel_stations = sample(steps, num_fuel_stations, replace=false)
    slope = rand.(Uniform(0.0, max_slope), num_steps)
    parcel_mass = rand.(Uniform(0.0, max_parcel_mass), num_locations) 

    unload_time = Vector{Float32}(undef, num_steps)
    truck_mass = Vector{Float32}(undef, num_steps)

    unload_time[1] = 1 in locations ? rand(Uniform(0.0, max_unload_time)) : 0.0 
    truck_mass[1] = empty_truck_mass + sum(parcel_mass)

    for i in steps[2:end]
        if i in locations
            unload_time[i] = rand(Uniform(0.0, max_unload_time))
            truck_mass[i] = truck_mass[i-1] - parcel_mass[findfirst(==(i), locations)]
        else 
            unload_time[i] = 0.0
            truck_mass[i] = truck_mass[i-1]
        end
    end

    @infiltrate
end

end # module TITS26_SI
