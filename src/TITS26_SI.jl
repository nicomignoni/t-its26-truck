module TITS26_SI

using Infiltrator
using StaticArrays
using Random, Distributions, StatsBase
using JuMP

pos(x) = max(zero(x), x)
pos_part(x) = max(0.0, x)
pos_part(x, ϵ=1e-3) = ϵ * log(1 + exp(x/ϵ))

const g = 9.81 # m/s^2
const ρ = 1.1839 # kg/m^3 at 25 °C 

abstract type Position end

struct Point{T} <: Position
    ϕ::T
    v̄::T
end

struct FuelStation{T} <: Position
    ϕ::T
    v̄::T
end

struct Location{T} <: Position
    ϕ::T
    v̄::T
    τ::T
    p::T
    K::T
    Δδ::T
end

ϕ(p::Position) = p.ϕ
v̄(p::Position) = p.v̄

K(::Position) = 0.0
Δδ(::Position) = 0.0
τ(::Position) = 0.0
p(::Position) = 0.0

K(x::Location) = x.K
Δδ(x::Location) = x.Δδ
τ(x::Location) = x.τ
p(x::Location) = x.p

struct State{T}
    E::T
    S::T
    t::T
    m::T
end

Base.@kwdef struct Constants{T}
    Δd::T
    C::T
    c::T
    A::T
    θ::T
    ū::T
    u̲::T
    S̄::T
    m̲::T
    β::T
    α::SVector{3, T}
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
    ϕ_profile::Vector,
    max_velocity_profile::Vector,
    location_τ::Vector,
    location_p::Vector, 
)
    @assert length(location_τ) == length(location_p) == length(rel_location_dist)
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
    τ, p = zeros(num_steps), zeros(num_steps)
    τ[location_indices] = location_τ
    p[fuel_stations_indices] = location_p

    # Create the ϕ and velocity limit vectors
    ϕ, max_velocity = zeros(num_steps), zeros(num_steps)
    quantity_from_profile(ϕ_profile, ϕ)
    quantity_from_profile(max_velocity_profile, max_velocity)
end


function state_update(u, r, γ, s::State, p::Position, c::Constants)
    E⁺ = s.E + 2c.Δd * u
    t⁺ = s.t + 2c.Δd / (v(E⁺) + v(s.E)) + r / c.θ + w(p, s) + τ(p)
    Δt = t⁺ - s.t
    S⁺ = s.S + r - γ * Δt
    m⁺ = c.m̲ - p(p)
    return State(E⁺, S⁺, t⁺, m⁺)
end

v(E) = √E
F(u, s::State, p::Position, c::Constants) = c.m̲ * (u + g * c.c + g * sin(ϕ(p))) + 0.5ρ * c.C * c.A * s.E
P(F, s::State) = F * v(s)
γ(P, c::Constants) = c.α[1] + c.α[2] * pos(P) + c.α[3] * pos(P)^2

w(::Position, ::State) = 0.0
w(p::Location, s::State) = (K(p) + Δδ(p)) * pos(1.0 - (s.t - K(p) * floor(s.t / s.K)) / Δδ(p))

J(s_end::State, c::Constants) = c.β * s_end.t + (1 - c.β) * 

function opt_model(s₀::State, 𝓠::Vector{Position}, c::Constants; solver)
    model = Model()
    @variable(model, u[1:Q], lower_bound=u̲, upper_bound=ū)
    @variable(model, r[1:Q], lower_bound=0.0)

    s = s₀
    for (i, p) in enumerate(𝓠)
        Fᵢ = F(u[i], s, p, c)
        Pᵢ = P(F, s)
        γᵢ = γ(P, c)
        s⁺ = state_update(u[i], r[i], γᵢ, s, p, c)

        @constraint(model, 0.0 <= s⁺.S <= c.S̄)

        if p isa FuelStation
            @constraint(model, r[i] * v(s⁺.E) == 0.0)
        else 
            @constraint(model, r[i] == 0.0)
        end

        if p isa Location 
            @constraint(model, v(s⁺.E) == 0.0)
        else 
            @constraint(model, 0.0 <= v(s⁺.E) <= v̄(p))
        end

        s = s⁺
    end

    return model
end

function main()
    constants = Constants(
        Δd = 0.5, # meters
        C = 0.8,  
        c = 0.01,
        A = 10.0, # meters^2
        θ = 0.3, # liters/sec
        ū = 3.0, # meters/sec
        u̲ = -5.0, # meters/sec
        S̄ = 300.0, # liters
        m̲ = 3000.0, # kg
        β = 0.5,
        α = SVector(0.4, 0.3, 0.1)
    )

    #=# Location=#
    #=num_locations = 6=#
    #=num_steps = 10=#
    #=num_fuel_stations = 5=#
    #=max_ϕ = π/6 # radians=#
    #=Δd = 0.5 # meters=#
    #=K = 24.0 # hours=#
    #=Δδ = 10.0 # hours=#
    #=opening_init_hour = 0.0 # hours=#
    #=C = 0.0=#
    #=c = 0.0=#
    #==#
    #=# Vehicle=#
    #=max_velocity = 120.0 # km/h=#
    #=max_parcel_mass = 50.0 # kg=#
    #=max_τ = 0.5 # hours=#
    #==#
    #=# Derived parameters=#
    #=steps = 1:num_steps=#
    #=locations = sample(steps, num_locations, replace=false)=#
    #=fuel_stations = sample(steps, num_fuel_stations, replace=false)=#
    #=ϕ = rand.(Uniform(0.0, max_ϕ), num_steps)=#
    #=parcel_mass = rand.(Uniform(0.0, max_parcel_mass), num_locations) =#
    #==#
    #=τ = Vector{Float32}(undef, num_steps)=#
    #=truck_mass = Vector{Float32}(undef, num_steps)=#
    #==#
    #=τ[1] = 1 in locations ? rand(Uniform(0.0, max_τ)) : 0.0 =#
    #=truck_mass[1] = m̲ + sum(parcel_mass)=#
    #==#
    #=for i in steps[2:end]=#
    #=    if i in locations=#
    #=        τ[i] = rand(Uniform(0.0, max_τ))=#
    #=        truck_mass[i] = truck_mass[i-1] - parcel_mass[findfirst(==(i), locations)]=#
    #=    else =#
    #=        τ[i] = 0.0=#
    #=        truck_mass[i] = truck_mass[i-1]=#
    #=    end=#
    #=end=#

    @infiltrate
end

end # module TITS26_SI
