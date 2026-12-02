const FIGURE_SIZE = (252, 300) # 3.5 × 4 inches at 72 points per inch
const ROUTE_STYLES = (("Joint", "#162d50", :solid), ("Sequential", "#aa0000", :dash),
                      ("Window-blind", "#31744a", :dot))

function route_figure(path, road_data, start, fuel, plans)
    fig=Figure(size = FIGURE_SIZE, figure_padding = 2)
    colsize!(fig.layout, 1, Relative(1))
    axes = [Axis(fig[i, 1], ylabel = label) for (i, label) in
            enumerate(("Speed (km/h)", "Fuel (L)", "Clock time (min)"))]
    distance = [0; road_data.distance]/1000
    lines!(axes[1], distance[2:end], 3.6*road_data.limit; color = :gray, linestyle = :dot, label = "Endpoint limit")
    for (method, trip, color, style) in plans
        isnothing(trip) && continue
        lines!(axes[1], distance, 3.6*trip.v; color, linestyle = style, label = method)
        twice=repeat(distance[2:end]; inner = 2)
        tank=vec(permutedims(hcat(trip.remaining, trip.remaining+trip.refill)))
        lines!(axes[2], [0; twice], [fuel; tank]; color, linestyle = style)
        departure=[
            trip.arrival[2:end] .- 2*road_data.d ./ (trip.v[2:(end - 1)]+trip.v[3:end]);
            start+trip.elapsed
        ]
        times=vec(permutedims(hcat(trip.arrival, departure)))
        lines!(axes[3], [0; twice], [start; times]/60; color, linestyle = style)
        loc=findall(>(0), road_data.period)
        scatter!(axes[3], distance[loc .+ 1], trip.arrival[loc]/60; color, marker = :circle, markersize = 5)
        scatter!(axes[3], distance[loc .+ 1], (trip.arrival + trip.wait)[loc]/60;
                 color, marker = :xcross, markersize = 9)
    end
    for j in findall(road_data.station)
        vlines!(axes[2], distance[j + 1]; color = (:gray, 0.5), linestyle = :dot)
    end
    lasttime=maximum(start+p.elapsed for (_, p, _, _) in plans if !isnothing(p))
    for j in findall(>(0), road_data.period),
        cycle in floor(Int, start / road_data.period[j]):floor(Int, lasttime / road_data.period[j])

        opening=max(start, road_data.opening[j]+cycle*road_data.period[j])
        closing=min(lasttime, road_data.closing[j]+cycle*road_data.period[j])
        closing>=opening && lines!(axes[3], fill(distance[j + 1], 2), [opening, closing]/60;
                                   color = (:green, 0.25), linewidth = 3)
    end
    Legend(fig[0, 1], axes[1]; orientation = :horizontal)
    axes[3].xlabel="Distance (km)"
    linkxaxes!(axes...)
    save(path, fig; pt_per_unit = 1)
end

"""Cumulative exact time and fuel costs on arrival and departure at each endpoint."""
function cumulative_costs(trip, road_data, settings, start)
    arrival_time = trip.arrival .- start
    departure_time = arrival_time .+ trip.wait .+ road_data.unload .+
                     settings.seconds_per_liter .* trip.refill
    arrival_fuel = cumsum(trip.burn) .+ cumsum(trip.refill) .- trip.refill
    departure_fuel = arrival_fuel .+ trip.refill
    interleave(a, b) = [0; vec(permutedims(hcat(a, b)))]
    (; time = settings.time_price .* interleave(arrival_time, departure_time),
       fuel = settings.fuel_price .* interleave(arrival_fuel, departure_fuel))
end

"""Compare each available baseline with the joint plan along the route."""
function cost_comparison_figure(path, road_data, settings, start, plans)
    joint = plans[1][2]
    if isnothing(joint) || all(p -> isnothing(p[2]), plans[2:end])
        rm(path; force = true)
        return nothing
    end
    reference = cumulative_costs(joint, road_data, settings, start)
    distance = [0; repeat(road_data.distance ./ 1000; inner = 2)]
    fig = Figure(size = (252, 220), figure_padding = 2)
    colsize!(fig.layout, 1, Relative(1))
    axes = [Axis(fig[i, 1], ylabel = label) for (i, label) in
            enumerate(("Time cost difference", "Fuel cost difference"))]
    deliveries = road_data.distance[road_data.period .> 0] ./ 1000
    refills = road_data.distance[joint.refill .> settings.refill_threshold] ./ 1000
    for ax in axes
        hlines!(ax, [0]; color = (:black, 0.5), linewidth = 0.6)
        isempty(deliveries) || vlines!(ax, deliveries; color = (:gray, 0.5), linestyle = :dash, linewidth = 0.6)
        isempty(refills) || vlines!(ax, refills; color = (:gray, 0.5), linestyle = :dot, linewidth = 0.6)
    end
    for (method, trip, color, style) in plans[2:end]
        isnothing(trip) && continue
        costs = cumulative_costs(trip, road_data, settings, start)
        lines!(axes[1], distance, costs.time .- reference.time; color, linestyle = style, label = method)
        lines!(axes[2], distance, costs.fuel .- reference.fuel; color, linestyle = style)
    end
    Legend(fig[0, 1], axes[1]; orientation = :horizontal)
    axes[2].xlabel = "Distance (km)"
    linkxaxes!(axes...)
    save(path, fig; pt_per_unit = 1)
end

function plot_theme()
    set_theme!(merge(theme_latexfonts(), Theme(fontsize = 7,
        Axis = (xlabelsize = 7, ylabelsize = 7, xticklabelsize = 6, yticklabelsize = 6),
        Legend = (framevisible = false, labelsize = 6, patchsize = (14, 6)))))
end

"""Recreate figures from saved route data without running a planner."""
function replot(out)
    plot_theme()
    route_path = joinpath(out, "route_data.json")
    if isfile(route_path)
        data = JSON.parsefile(route_path)
        road = data["road"]
        road_data = (; d = road["d"], (key => Float64.(road[string(key)]) for key in
            (:distance, :limit, :opening, :closing, :period))...,
            unload = Float64.(get(road, "unload", zeros(length(road["distance"])))),
            station = Bool.(road["station"]))
        plans = map(zip(ROUTE_STYLES, data["trips"])) do ((name, color, style), saved)
            trip = isnothing(saved) ? nothing : (; elapsed = saved["elapsed"],
                (key => Float64.(saved[string(key)]) for key in (:v, :remaining, :refill, :arrival, :wait))...,
                burn = haskey(saved, "burn") ? Float64.(saved["burn"]) : nothing)
            (name, trip, color, style)
        end
        if any(p -> !isnothing(p[2]), plans)
            route_figure(joinpath(out, "route.pdf"), road_data, data["start"], data["fuel"], plans)
        else
            rm(joinpath(out, "route.pdf"); force = true)
        end
        if haskey(data, "cost_settings") && haskey(road, "unload") &&
           all(p -> isnothing(p[2]) || !isnothing(p[2].burn), plans)
            cost = data["cost_settings"]
            settings = Settings(time_price=cost["time_price"], fuel_price=cost["fuel_price"],
                                seconds_per_liter=cost["seconds_per_liter"],
                                refill_threshold=cost["refill_threshold"])
            cost_comparison_figure(joinpath(out, "cost_comparison.pdf"), road_data, settings, data["start"], plans)
        else
            @warn "Saved route data lacks cost components; cost comparison cannot be recreated" route_path
            rm(joinpath(out, "cost_comparison.pdf"); force = true)
        end
    else
        @warn "No saved route data; route figure cannot be recreated" route_path
    end
    out
end

function save_route(out, road_data, start, fuel, plans, settings)
    road = (; (key => getproperty(road_data, key) for key in
        (:d, :distance, :limit, :station, :opening, :closing, :period, :unload))...)
    trips = [isnothing(trip) ? nothing : (; (key => getproperty(trip, key) for key in
        (:v, :remaining, :refill, :arrival, :wait, :elapsed, :burn))...) for (_, trip, _, _) in plans]
    cost_settings = (; (key => getproperty(settings, key) for key in
        (:time_price, :fuel_price, :seconds_per_liter, :refill_threshold))...)
    open(joinpath(out, "route_data.json"), "w") do io
        JSON.print(io, (; road, start, fuel, trips, cost_settings))
    end
end

"""Run the three methods for one departure and initial fuel level."""
function main(; road = DEFAULT_ROAD, truck = DEFAULT_TRUCK,
              out = joinpath(ROOT, "results"), initial_fuel = 1.2,
              start = 0.0, settings = Settings())
    road_data, truck_data = load_road(road), load_truck(truck)
    all(k -> isfinite(getfield(settings, k)), fieldnames(Settings)) || error("Settings must be finite")
    min(settings.time_price, settings.fuel_price, settings.seconds_per_liter) >= 0 ||
        error("Costs and refill time must be nonnegative")
    max(settings.time_price, settings.fuel_price) > 0 || error("Specify a positive objective weight")
    min(settings.max_segment_s, settings.accel_change_per_m, settings.velocity_change_per_m,
        settings.positive_width, settings.indicator_s, settings.product_tolerance,
        settings.refill_threshold) > 0 && 0 < settings.floor_width < 0.5 ||
        error("Invalid smoothing or physical bounds")
    isfinite(start) && isfinite(initial_fuel) && start >= 0 && 0 <= initial_fuel <= truck_data.capacity ||
        error("Invalid initial state")
    mkpath(out)
    config = (; road = abspath(road), truck = abspath(truck), initial_fuel_L = initial_fuel,
              departure_s = start, settings, julia_version = string(VERSION))
    open(joinpath(out, "run_config.json"), "w") do io
        JSON.print(io, config, 2)
    end
    trips = (plan_trip(road_data, truck_data, settings, start, initial_fuel),
             sequential(road_data, truck_data, settings, start, initial_fuel),
             plan_trip(road_data, truck_data, settings, start, initial_fuel; mode = :blind))
    plans = [(name, trip, color, style) for ((name, color, style), trip) in zip(ROUTE_STYLES, trips)]
    rows = [(; method = name, feasible = !isnothing(trip),
             cost = isnothing(trip) ? missing : trip.cost,
             elapsed_s = isnothing(trip) ? missing : trip.elapsed,
             wait_s = isnothing(trip) ? missing : sum(trip.wait),
             purchased_L = isnothing(trip) ? missing : sum(trip.refill),
             consumed_L = isnothing(trip) ? missing : sum(trip.burn)) for (name, trip, _, _) in plans]
    CSV.write(joinpath(out, "trials.csv"), rows)
    plot_theme()
    save_route(out, road_data, start, initial_fuel, plans, settings)
    replot(out)
end
