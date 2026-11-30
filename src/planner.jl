"""Solve one local NLP. A fixed stop mask enforces the exact station branches."""
function solve_plan(
    r,
    t,
    s,
    start,
    fuel;
    mode = :joint,
    stops = nothing,
    warm = nothing,
    driving_budget = Inf,
    cruise = nothing,
    occurrences = Int[],
    initial_speed_fraction = 0.8,
)
    n = length(r.limit)
    m = Model(Ipopt.Optimizer)
    set_silent(m)
    set_optimizer_attribute(m, "tol", 1e-8)
    set_optimizer_attribute(m, "bound_relax_factor", 0.0)
    set_optimizer_attribute(m, "max_iter", 400)
    T = horizon(r, t, s, start)
    delivery = findall(>(0), r.period)
    mass = segment_mass(r, t)
    @variable(m, 0 <= v[j = 0:n] <= (j==0 ? 0.0 : r.limit[j]))
    @variable(m, t.amin <= a[0:n] <= t.amax)
    fix(a[0], 0; force = true)
    @variable(m, 0 <= dt[1:n] <= s.max_segment_s)
    @variable(m, 0 <= refill[1:n] <= t.capacity)
    @expression(m, avg[j = 1:n], (v[j - 1]+v[j])/2)
    @constraint(m, [j=1:n], v[j]^2-v[j - 1]^2 == 2*r.d*a[j])
    @constraint(m, [j=1:n], -s.accel_change_per_m*r.d <= a[j]-a[j - 1] <= s.accel_change_per_m*r.d)
    @constraint(m, [j=1:n], -s.velocity_change_per_m*r.d <= v[j]-v[j - 1] <= s.velocity_change_per_m*r.d)
    @constraint(m, [j=1:n], dt[j]*avg[j] == r.d)
    @expression(m, p[j = 1:n], power(avg[j], a[j], mass[j], r.slope[j], t)/1000)
    # kW keeps the nonlinear power terms well scaled.
    pos = add_nonlinear_operator(m, 1, x->positive(x, s.positive_width); name = :positive_kw)
    @expression(
        m,
        burn[j = 1:n],
        dt[j]*fuel_rate(1000*(mode == :reference ? max(p[j], 0) : pos(p[j])), t)
    )
    set_start_value(v[0], 0.0)
    added_stops = isnothing(cruise) ? falses(n) : stops .& (r.period .== 0)
    for j in 1:n
        halt = r.period[j]>0 || (!isnothing(stops) && stops[j])
        if halt
            fix(v[j], 0; force = true)
        elseif !isnothing(cruise) && !any(@view added_stops[max(1, j - 1):min(n, j + 1)])
            fix(v[j], cruise[j + 1]; force = true)
        end
        if mode == :drive || !r.station[j] || (!isnothing(stops) && !stops[j])
            fix(refill[j], 0; force = true)
        elseif isnothing(stops)
            @constraint(m, refill[j]*v[j] <= s.product_tolerance)
        end
        initial_v = isnothing(warm) ? initial_speed_fraction*r.limit[j] : warm.v[j + 1]
        speed = is_fixed(v[j]) ? fix_value(v[j]) : initial_v
        previous = start_value(v[j - 1])
        set_start_value(v[j], speed)
        set_start_value(a[j], (speed^2-previous^2)/(2*r.d))
        set_start_value(dt[j], r.d/max(r.d/s.max_segment_s, (previous+speed)/2))
    end
    if mode == :drive
        @constraint(m, sum(dt) <= driving_budget)
        @objective(m, Min, sum(burn))
    else
        @variable(m, 0 <= tank[0:n] <= t.capacity)
        fix(tank[0], fuel; force = true)
        @constraint(m, [j=1:n], tank[j - 1]>=burn[j])
        @constraint(m, [j=1:n], tank[j]==tank[j - 1]-burn[j]+refill[j])
        @variable(m, 0 <= arrival[1:n] <= T)
        @variable(m, dep[0:n]>=0)
        fix(dep[0], start; force = true)
        clock, inventory = start, fuel
        set_start_value(tank[0], fuel)
        set_start_value(dep[0], start)
        for j in 1:n
            clock += start_value(dt[j])
            set_start_value(arrival[j], clock)
            @constraint(m, arrival[j]==dep[j - 1]+dt[j])
            avg_speed = (start_value(v[j])+start_value(v[j - 1]))/2
            watts = power(avg_speed, start_value(a[j]), mass[j], r.slope[j], t)
            draw = fuel_rate(1000*positive(watts/1000, s.positive_width), t)*start_value(dt[j])
            inventory -= draw
            bought = if is_fixed(refill[j])
                0.0
            elseif !isnothing(warm)
                warm.refill[j]
            else
                # Seed accessible stations with fuel for the remaining drive.
                max(0.0, (n-j)*r.d*0.00025-inventory)
            end
            bought = clamp(bought, 0, t.capacity)
            inventory = clamp(inventory+bought, 0, t.capacity)
            set_start_value(tank[j], inventory)
            set_start_value(refill[j], bought)
            service = arrival[j]
            if r.period[j]>0 && mode != :blind
                lo, hi, k = r.opening[j], r.closing[j], r.period[j]
                if mode == :reference
                    cycle = occurrences[findfirst(==(j), delivery)]
                    service = @variable(m, lower_bound=lo+k*cycle, upper_bound=hi+k*cycle)
                    set_start_value(service, clamp(clock, lo+k*cycle, hi+k*cycle))
                    @constraint(m, service>=arrival[j])
                else
                    M = floor(Int, T/k)
                    waitop = add_nonlinear_operator(
                        m,
                        1,
                        x->smooth_wait(x, lo, hi, k, M, s);
                        name = Symbol(:wait_, j),
                    )
                    service = arrival[j]+waitop(arrival[j])
                end
                clock += exact_wait(clock, lo, hi, k)
            end
            @constraint(m, dep[j]==service+r.unload[j]+s.seconds_per_liter*refill[j])
            clock += r.unload[j]+s.seconds_per_liter*bought
            set_start_value(dep[j], clock)
        end
        @objective(m, Min, s.time_price*(dep[n]-start)+s.fuel_price*(sum(refill)+sum(burn)))
    end
    optimize!(m)
    is_solved_and_feasible(m) || return nothing
    (;
        v = collect(value.(v)),
        refill = value.(refill),
        predicted = mode==:drive ? NaN : value(m[:dep][n])-start,
    )
end

"""Replay restored controls, clip refills to capacity, and independently check physical constraints."""
function recover(r, t, s, start, fuel, plan, stops)
    isnothing(plan) && return nothing
    tol = 1e-6
    v = copy(plan.v)
    n = length(r.limit)
    v[1] = 0
    for j in 1:n
        (stops[j] || r.period[j]>0) && (v[j + 1]=0)
    end
    avg = (v[1:(end - 1)]+v[2:end])/2
    all(>(0), avg) || return nothing
    dt = r.d ./ avg
    a = diff(v .^ 2)/(2*r.d)
    all((0 .- tol .<= v[2:end]) .& (v[2:end] .<= r.limit .+ tol)) &&
    maximum(dt)<=s.max_segment_s+tol &&
    maximum(abs, diff(v))<=s.velocity_change_per_m*r.d+tol &&
    minimum(a)>=t.amin-tol &&
    maximum(a)<=t.amax+tol &&
    maximum(abs, diff([0; a]))<=s.accel_change_per_m*r.d+tol || return nothing
    p = power.(avg, a, segment_mass(r, t), r.slope, Ref(t))
    burn = dt .* fuel_rate.(max.(p, 0), Ref(t))
    tank, clock, smooth_clock = fuel, start, start
    smooth_tank = fuel
    T = horizon(r, t, s, start)
    arrival, wait, remaining, refill = (zeros(n) for _ in 1:4)
    for j in 1:n
        remaining[j] = tank-burn[j]
        remaining[j] >= -tol || return nothing
        refill[j] = stops[j] ? clamp(plan.refill[j], 0, t.capacity-remaining[j]) : 0
        tank = remaining[j]+refill[j]
        smooth_tank -= dt[j]*fuel_rate(1000*positive(p[j]/1000, s.positive_width), t)
        smooth_tank < -tol && (smooth_clock=NaN)
        smooth_tank += refill[j]
        smooth_tank > t.capacity+tol && (smooth_clock=NaN)
        arrival[j] = clock+dt[j]
        smooth_clock += dt[j]
        smooth_clock > T && (smooth_clock=NaN)
        if r.period[j]>0
            lo, hi, k=r.opening[j], r.closing[j], r.period[j]
            wait[j]=exact_wait(arrival[j], lo, hi, k)
            if isfinite(smooth_clock)
                smooth_clock+=smooth_wait(smooth_clock, lo, hi, k, floor(Int, T/k), s)
            end
        end
        dwell = r.unload[j]+s.seconds_per_liter*refill[j]
        clock = arrival[j]+wait[j]+dwell
        smooth_clock += dwell
    end
    elapsed = clock-start
    (;
        v,
        arrival,
        wait,
        remaining,
        refill,
        burn,
        elapsed,
        predicted = plan.predicted,
        smooth = smooth_clock-start,
        cost = s.time_price*elapsed+s.fuel_price*(sum(refill)+sum(burn)),
    )
end

function plan_trip(r, t, s, start, fuel; mode = :joint)
    best = nothing
    best_score = Inf
    for fraction in (0.8, 1.0)
        raw = solve_plan(r, t, s, start, fuel; mode, initial_speed_fraction = fraction)
        isnothing(raw) && continue
        stops = r.station .& (raw.refill .>= s.refill_threshold)
        for selected in (stops, r.station)
            restored = solve_plan(r, t, s, start, fuel; mode, stops = selected, warm = raw)
            trip = recover(r, t, s, start, fuel, restored, selected)
            if !isnothing(trip)
                score = mode == :blind ? trip.cost-s.time_price*sum(trip.wait) : trip.cost
                if score < best_score
                    best_score = score
                    best = merge(trip, (predicted = raw.predicted,))
                end
                break
            end
            selected == r.station && break
        end
    end
    best
end

function sequential(r, t, s, start, fuel)
    cruise = [0; ifelse.(r.period .> 0, 0, r.limit)]
    fastest = sum(2*r.d ./ (cruise[1:(end - 1)]+cruise[2:end]))
    isfinite(fastest) || return nothing
    best = nothing
    for factor in (1.05, 1.25, 1.6)
        drive = solve_plan(r, t, s, start, fuel; mode = :drive, driving_budget = factor*fastest)
        isnothing(drive) && continue
        # Try filling at mandatory stops, adding individual standalone stations,
        # and finally allowing all stations. Keep cruising speeds elsewhere.
        mandatory = r.station .& (r.period .> 0)
        masks = [mandatory, r.station]
        for j in findall(r.station .& .!mandatory)
            mask=copy(mandatory)
            mask[j]=true
            push!(masks, mask)
        end
        for mask in unique(masks)
            plan = solve_plan(r, t, s, start, fuel; stops = mask, warm = drive, cruise = drive.v)
            trip = recover(r, t, s, start, fuel, plan, mask)
            if !isnothing(trip) && (isnothing(best) || trip.cost<best.cost)
                best = trip
            end
        end
    end
    best
end
