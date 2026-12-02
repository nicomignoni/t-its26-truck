"""Solve one local NLP. A fixed stop mask enforces the exact station branches."""
function solve_plan(
    road_data,
    truck_data,
    settings,
    start,
    fuel;
    mode = :joint,
    stops = nothing,
    warm = nothing,
    driving_budget = Inf,
    cruise = nothing,
    initial_speed_fraction = 0.8,
)
    segment_count = length(road_data.limit)
    model = Model(Ipopt.Optimizer)
    set_silent(model)
    set_optimizer_attribute(model, "tol", 1e-8)
    set_optimizer_attribute(model, "bound_relax_factor", 0.0)
    set_optimizer_attribute(model, "max_iter", 400)
    time_horizon = horizon(road_data, truck_data, settings, start)
    mass = segment_mass(road_data, truck_data)
    @variable(model, 0 <= velocity[j = 0:segment_count] <= (j==0 ? 0.0 : road_data.limit[j]))
    @variable(model, truck_data.amin <= acceleration[0:segment_count] <= truck_data.amax)
    fix(acceleration[0], 0; force = true)
    @variable(model, 0 <= segment_time[1:segment_count] <= settings.max_segment_s)
    @variable(model, 0 <= refill[1:segment_count] <= truck_data.capacity)
    @expression(model, average_speed[j = 1:segment_count], (velocity[j - 1]+velocity[j])/2)
    @constraint(model, [j=1:segment_count], velocity[j]^2-velocity[j - 1]^2 == 2*road_data.d*acceleration[j])
    @constraint(model, [j=1:segment_count], -settings.accel_change_per_m*road_data.d <= acceleration[j]-acceleration[j - 1] <= settings.accel_change_per_m*road_data.d)
    @constraint(model, [j=1:segment_count], -settings.velocity_change_per_m*road_data.d <= velocity[j]-velocity[j - 1] <= settings.velocity_change_per_m*road_data.d)
    @constraint(model, [j=1:segment_count], segment_time[j]*average_speed[j] == road_data.d)
    @expression(model, traction_power[j = 1:segment_count], power(average_speed[j], acceleration[j], mass[j], road_data.slope[j], truck_data)/1000)
    # kW keeps the nonlinear power terms well scaled.
    positive_power = add_nonlinear_operator(model, 1, x->positive(x, settings.positive_width); name = :positive_kw)
    @expression(
        model,
        burn[j = 1:segment_count],
        segment_time[j]*fuel_rate(1000*(positive_power(traction_power[j])), truck_data)
    )
    set_start_value(velocity[0], 0.0)
    added_stops = isnothing(cruise) ? falses(segment_count) : stops .& (road_data.period .== 0)
    for j in 1:segment_count
        halt = road_data.period[j]>0 || (!isnothing(stops) && stops[j])
        if halt
            fix(velocity[j], 0; force = true)
        elseif !isnothing(cruise) && !any(@view added_stops[max(1, j - 1):min(segment_count, j + 1)])
            fix(velocity[j], cruise[j + 1]; force = true)
        end
        if mode == :drive || !road_data.station[j] || (!isnothing(stops) && !stops[j])
            fix(refill[j], 0; force = true)
        elseif isnothing(stops)
            @constraint(model, refill[j]*velocity[j] <= settings.product_tolerance)
        end
        initial_velocity = isnothing(warm) ? initial_speed_fraction*road_data.limit[j] : warm.v[j + 1]
        speed = is_fixed(velocity[j]) ? fix_value(velocity[j]) : initial_velocity
        previous = start_value(velocity[j - 1])
        set_start_value(velocity[j], speed)
        set_start_value(acceleration[j], (speed^2-previous^2)/(2*road_data.d))
        set_start_value(segment_time[j], road_data.d/max(road_data.d/settings.max_segment_s, (previous+speed)/2))
    end
    if mode == :drive
        @constraint(model, sum(segment_time) <= driving_budget)
        @objective(model, Min, sum(burn))
    else
        @variable(model, 0 <= tank[0:segment_count] <= truck_data.capacity)
        fix(tank[0], fuel; force = true)
        @constraint(model, [j=1:segment_count], tank[j - 1]>=burn[j])
        @constraint(model, [j=1:segment_count], tank[j]==tank[j - 1]-burn[j]+refill[j])
        @variable(model, 0 <= arrival[1:segment_count] <= time_horizon)
        @variable(model, dep[0:segment_count]>=0)
        fix(dep[0], start; force = true)
        clock, inventory = start, fuel
        set_start_value(tank[0], fuel)
        set_start_value(dep[0], start)
        for j in 1:segment_count
            clock += start_value(segment_time[j])
            set_start_value(arrival[j], clock)
            @constraint(model, arrival[j]==dep[j - 1]+segment_time[j])
            avg_speed = (start_value(velocity[j])+start_value(velocity[j - 1]))/2
            watts = power(avg_speed, start_value(acceleration[j]), mass[j], road_data.slope[j], truck_data)
            draw = fuel_rate(1000*positive(watts/1000, settings.positive_width), truck_data)*start_value(segment_time[j])
            inventory -= draw
            bought = if is_fixed(refill[j])
                0.0
            elseif !isnothing(warm)
                warm.refill[j]
            else
                # Seed accessible stations with fuel for the remaining drive.
                max(0.0, (segment_count-j)*road_data.d*0.00025-inventory)
            end
            bought = clamp(bought, 0, truck_data.capacity)
            inventory = clamp(inventory+bought, 0, truck_data.capacity)
            set_start_value(tank[j], inventory)
            set_start_value(refill[j], bought)
            service = arrival[j]
            if road_data.period[j]>0 && mode != :blind
                opening, closing, period = road_data.opening[j], road_data.closing[j], road_data.period[j]
                max_cycle = floor(Int, time_horizon/period)
                waitop = add_nonlinear_operator(
                    model, 1, x->smooth_wait(x, opening, closing, period, max_cycle, settings);
                    name = Symbol(:wait_, j),
                )
                service = arrival[j]+waitop(arrival[j])
                clock += exact_wait(clock, opening, closing, period)
            end
            @constraint(model, dep[j]==service+road_data.unload[j]+settings.seconds_per_liter*refill[j])
            clock += road_data.unload[j]+settings.seconds_per_liter*bought
            set_start_value(dep[j], clock)
        end
        @objective(model, Min, settings.time_price*(dep[segment_count]-start)+settings.fuel_price*(sum(refill)+sum(burn)))
    end
    optimize!(model)
    is_solved_and_feasible(model) || return nothing
    (;
        v = collect(value.(velocity)),
        refill = value.(refill),
    )
end

"""Replay restored controls, clip refills to capacity, and independently check physical constraints."""
function recover(road_data, truck_data, settings, start, fuel, plan, stops)
    isnothing(plan) && return nothing
    tolerance = 1e-6
    velocity = copy(plan.v)
    segment_count = length(road_data.limit)
    velocity[1] = 0
    for j in 1:segment_count
        (stops[j] || road_data.period[j]>0) && (velocity[j + 1]=0)
    end
    average_speed = (velocity[1:(end - 1)]+velocity[2:end])/2
    all(>(0), average_speed) || return nothing
    segment_time = road_data.d ./ average_speed
    acceleration = diff(velocity .^ 2)/(2*road_data.d)
    all((0 .- tolerance .<= velocity[2:end]) .& (velocity[2:end] .<= road_data.limit .+ tolerance)) &&
    maximum(segment_time)<=settings.max_segment_s+tolerance &&
    maximum(abs, diff(velocity))<=settings.velocity_change_per_m*road_data.d+tolerance &&
    minimum(acceleration)>=truck_data.amin-tolerance &&
    maximum(acceleration)<=truck_data.amax+tolerance &&
    maximum(abs, diff([0; acceleration]))<=settings.accel_change_per_m*road_data.d+tolerance || return nothing
    traction_power = power.(average_speed, acceleration, segment_mass(road_data, truck_data), road_data.slope, Ref(truck_data))
    burn = segment_time .* fuel_rate.(max.(traction_power, 0), Ref(truck_data))
    tank, clock = fuel, start
    arrival, wait, remaining, refill = (zeros(segment_count) for _ in 1:4)
    for j in 1:segment_count
        remaining[j] = tank-burn[j]
        remaining[j] >= -tolerance || return nothing
        refill[j] = stops[j] ? clamp(plan.refill[j], 0, truck_data.capacity-remaining[j]) : 0
        tank = remaining[j]+refill[j]
        arrival[j] = clock+segment_time[j]
        if road_data.period[j]>0
            opening, closing, period=road_data.opening[j], road_data.closing[j], road_data.period[j]
            wait[j]=exact_wait(arrival[j], opening, closing, period)
        end
        dwell = road_data.unload[j]+settings.seconds_per_liter*refill[j]
        clock = arrival[j]+wait[j]+dwell
    end
    elapsed = clock-start
    (;
        v = velocity,
        arrival,
        wait,
        remaining,
        refill,
        burn,
        elapsed,
        cost = settings.time_price*elapsed+settings.fuel_price*(sum(refill)+sum(burn)),
    )
end

function plan_trip(road_data, truck_data, settings, start, fuel; mode = :joint)
    best = nothing
    best_score = Inf
    for fraction in (0.8, 1.0)
        raw = solve_plan(road_data, truck_data, settings, start, fuel; mode, initial_speed_fraction = fraction)
        isnothing(raw) && continue
        stops = road_data.station .& (raw.refill .>= settings.refill_threshold)
        for selected in (stops, road_data.station)
            restored = solve_plan(road_data, truck_data, settings, start, fuel; mode, stops = selected, warm = raw)
            trip = recover(road_data, truck_data, settings, start, fuel, restored, selected)
            if !isnothing(trip)
                score = mode == :blind ? trip.cost-settings.time_price*sum(trip.wait) : trip.cost
                if score < best_score
                    best_score = score
                    best = trip
                end
                break
            end
            selected == road_data.station && break
        end
    end
    best
end

function sequential(road_data, truck_data, settings, start, fuel)
    cruise = [0; ifelse.(road_data.period .> 0, 0, road_data.limit)]
    fastest = sum(2*road_data.d ./ (cruise[1:(end - 1)]+cruise[2:end]))
    isfinite(fastest) || return nothing
    best = nothing
    for factor in (1.05, 1.25, 1.6)
        drive = solve_plan(road_data, truck_data, settings, start, fuel; mode = :drive, driving_budget = factor*fastest)
        isnothing(drive) && continue
        # Try filling at mandatory stops, adding individual standalone stations,
        # and finally allowing all stations. Keep cruising speeds elsewhere.
        mandatory = road_data.station .& (road_data.period .> 0)
        masks = [mandatory, road_data.station]
        for j in findall(road_data.station .& .!mandatory)
            mask=copy(mandatory)
            mask[j]=true
            push!(masks, mask)
        end
        for mask in unique(masks)
            plan = solve_plan(road_data, truck_data, settings, start, fuel; stops = mask, warm = drive, cruise = drive.v)
            trip = recover(road_data, truck_data, settings, start, fuel, plan, mask)
            if !isnothing(trip) && (isnothing(best) || trip.cost<best.cost)
                best = trip
            end
        end
    end
    best
end
