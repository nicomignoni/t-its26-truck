function write_table(out, name, headers, rows; latex = false)
    fmt(x) = x isa AbstractFloat ? (isfinite(x) ? string(round(x; digits = 4)) : "NA") : string(x)
    open(joinpath(out, name*".csv"), "w") do io
        println(io, join(headers, ","))
        for row in rows
            println(io, join(fmt.(row), ","))
        end
    end
    if latex
        open(joinpath(out, name*".tex"), "w") do io
            println(io, raw"\begin{tabularx}{\linewidth}{X", repeat("r", length(headers)-1), "}")
            println(io, raw"\toprule")
            emit(row) = println(
                io,
                join(
                    [raw"\CH{"*replace(fmt(x), "%" => raw"\%", "_" => raw"\_")*"}" for x in row],
                    " & ",
                ),
                " ",
                repeat(Char(92), 2),
            )
            emit(headers)
            println(io, raw"\midrule")
            foreach(emit, rows)
            println(io, raw"\bottomrule")
            println(io, raw"\end{tabularx}")
        end
    end
end

function route_figure(path, r, start, fuel, plans)
    fig=Figure(size = (680, 660))
    axes=[
        Axis(fig[i, 1], ylabel = y) for
        (i, y) in enumerate(("Speed (km/h)", "Fuel (L)", "Clock time (min)"))
    ]
    x=[0; r.distance]/1000
    lines!(axes[1], x[2:end], 3.6*r.limit; color = :gray, linestyle = :dot, label = "Endpoint limit")
    for (method, trip, color, style) in plans
        isnothing(trip) && continue
        lines!(axes[1], x, 3.6*trip.v; color, linestyle = style, label = method)
        twice=repeat(x[2:end]; inner = 2)
        tank=vec(permutedims(hcat(trip.remaining, trip.remaining+trip.refill)))
        lines!(axes[2], [0; twice], [fuel; tank]; color, linestyle = style)
        departure=[
            trip.arrival[2:end] .- 2*r.d ./ (trip.v[2:(end - 1)]+trip.v[3:end]);
            start+trip.elapsed
        ]
        times=vec(permutedims(hcat(trip.arrival, departure)))
        lines!(axes[3], [0; twice], [start; times]/60; color, linestyle = style)
        loc=findall(>(0), r.period)
        scatter!(axes[3], x[loc .+ 1], trip.arrival[loc]/60; color, marker = :circle, markersize = 5)
        scatter!(
            axes[3],
            x[loc .+ 1],
            (trip.arrival + trip.wait)[loc]/60;
            color,
            marker = :xcross,
            markersize = 9,
        )
    end
    for j in findall(r.station)
        vlines!(axes[2], x[j + 1]; color = (:gray, 0.5), linestyle = :dot)
    end
    lasttime=maximum(start+p.elapsed for (_, p, _, _) in plans if !isnothing(p))
    for j in findall(>(0), r.period),
        cycle in floor(Int, start / r.period[j]):floor(Int, lasttime / r.period[j])

        lo=max(start, r.opening[j]+cycle*r.period[j])
        hi=min(lasttime, r.closing[j]+cycle*r.period[j])
        hi>=lo && lines!(axes[3], fill(x[j + 1], 2), [lo, hi]/60; color = (:green, 0.25), linewidth = 8)
    end
    Legend(fig[0, 1], axes[1]; orientation = :horizontal)
    Label(
        fig[4, 1],
        "Dotted verticals: stations     Green: availability     ● arrival     × unloading starts";
        fontsize = 12,
    )
    axes[3].xlabel="Distance (km)"
    linkxaxes!(axes...)
    save(path, fig)
end

function sensitivity_figure(path, rows)
    fig=Figure(size = (640, 520))
    ax=Axis(fig[1, 1], ylabel = "Trip time (min)")
    ax2=Axis(fig[2, 1], ylabel = "Opening served (cycle)", xlabel = "Departure time (min)")
    x=first.(rows)/60
    for (i, label, style) in (
        (2, "Relaxed prediction", :dash),
        (3, "Recovered exact", :solid),
        (4, "Smoothed, recovered controls", :dot),
    )
        scatterlines!(ax, x, [row[i]/60 for row in rows]; label, linestyle = style, markersize = 5)
    end
    scatter!(ax2, x, [row[5] for row in rows]; color = "#162d50")
    Legend(fig[0, 1], ax; orientation = :horizontal)
    linkxaxes!(ax, ax2)
    save(path, fig)
end

function prefix_road(r, n)
    merge(r, (; (k=>v[1:n] for (k, v) in pairs(r) if k!=:d)...))
end

function refine(r, factor)
    expand(v) = [i%factor==0 ? v[i ÷ factor] : zero(eltype(v)) for i in 1:(factor * length(v))]
    d=r.d/factor
    (;
        d,
        distance = d .* collect(1:(factor * length(r.limit))),
        limit = repeat(r.limit; inner = factor),
        slope = repeat(r.slope; inner = factor),
        (k=>expand(r[k]) for k in (:station, :payload, :unload, :opening, :closing, :period))...,
    )
end

"""Enumerate small-instance branches that can improve the feasible incumbent."""
function reference(r, t, s, start, fuel, incumbent; budget = 512)
    isnothing(incumbent) && return (NaN, 0, 0)
    ceiling_time=horizon(r, t, s, start)
    if s.time_price > 0
        ceiling_time=min(ceiling_time, start+incumbent.cost/s.time_price)
    end
    loc=findall(>(0), r.period)
    optional=findall(r.station .& (r.period .== 0))
    ranges=[
        max(
            0,
            ceil(Int, (start - r.closing[j]) / r.period[j]),
        ):floor(Int, (ceiling_time - r.opening[j]) / r.period[j]) for j in loc
    ]
    branches=big(2)^length(optional)*prod(big(length(v)) for v in ranges; init = big(1))
    branches>budget && return (NaN, 0, 0)
    best=incumbent.cost
    solved=0
    for bits in 0:(2 ^ length(optional) - 1), cycles in Iterators.product(ranges...)
        mask=r.station .& (r.period .> 0)
        for (i, j) in enumerate(optional)
            mask[j]=!iszero(bits & (1<<(i-1)))
        end
        raw=solve_plan(
            r,
            t,
            s,
            start,
            fuel;
            mode = :reference,
            stops = mask,
            occurrences = cycles,
            warm = incumbent,
        )
        trip=recover(r, t, s, start, fuel, raw, mask)
        if !isnothing(trip)
            solved+=1
            best=min(best, trip.cost)
        end
    end
    (solved > 0 ? best : NaN, Int(branches), solved)
end

"""Run the paired comparisons, boundary sweep and mesh-size study."""
function main(;
    road = DEFAULT_ROAD,
    truck = DEFAULT_TRUCK,
    out = joinpath(ROOT, "results"),
    initial_fuel = 1.2,
    start = 0.0,
    sweep_span = 360.0,
    sweep_points = 13,
    settings = Settings(),
    focus = nothing,
)
    r, t, s=load_road(road), load_truck(truck), settings
    all(k -> isfinite(getfield(s, k)), fieldnames(Settings)) || error("Settings must be finite")
    min(s.time_price, s.fuel_price, s.seconds_per_liter) >= 0 ||
        error("Costs and refill time must be nonnegative")
    max(s.time_price, s.fuel_price) > 0 || error("Specify a positive objective weight")
    min(
        s.max_segment_s,
        s.accel_change_per_m,
        s.velocity_change_per_m,
        s.positive_width,
        s.indicator_s,
        s.product_tolerance,
        s.refill_threshold,
    ) > 0 && 0 < s.floor_width < 0.5 || error("Invalid smoothing or physical bounds")
    all(isfinite, (start, sweep_span)) || error("Clock inputs must be finite")
    0<=initial_fuel<=t.capacity && start>=0 && sweep_span>0 && sweep_points>=2 ||
        error("Invalid initial state or sweep")
    loc=findall(>(0), r.period)
    isnothing(focus) &&
        (focus=isempty(loc) ? nothing : loc[argmin((r.closing[loc]-r.opening[loc]) ./ r.period[loc])])
    isnothing(focus) || focus in loc || error("Focus must be a delivery endpoint")
    mkpath(out)
    config = Dict(
        "road" => abspath(road),
        "truck" => abspath(truck),
        "initial_fuel_L" => initial_fuel,
        "departure_s" => start,
        "sweep_span_s" => sweep_span,
        "sweep_points" => sweep_points,
        "focus_endpoint" => focus,
        "settings" => Dict(string(k) => getfield(s, k) for k in fieldnames(Settings)),
        "julia_version" => string(VERSION),
    )
    open(joinpath(out, "run_config.json"), "w") do io
        JSON.print(io, config, 2)
        println(io)
    end
    set_theme!(
        merge(
            Theme(fontsize = 13, Legend = (framevisible = false, labelsize = 12)),
            theme_latexfonts(),
        ),
    )
    methods=("Joint", "Sequential", "Window-blind")
    compare(
        method,
        f,
        g,
    )=method=="Sequential" ? sequential(r, t, s, g, f) :
      plan_trip(r, t, s, g, f; mode = method=="Joint" ? :joint : :blind)
    cases=[
        (g, f) for g in (start, start+sweep_span/2, start+sweep_span) for
        f in unique([initial_fuel, min(t.capacity, initial_fuel*1.5)])
    ]
    plans=[compare(method, f, g) for (g, f) in cases, method in methods]
    paths=(("Joint", plans[1, 1], "#162d50", :solid), ("Sequential", plans[1, 2], "#aa0000", :dash))
    if any(p->!isnothing(p[2]), paths)
        route_figure(joinpath(out, "route.pdf"), r, start, initial_fuel, paths)
    else
        @warn "Neither planner recovered a representative route"
        rm(joinpath(out, "route.pdf"); force = true)
    end
    ops=Tuple[]
    trials=Tuple[]
    for (k, method) in enumerate(methods)
        col=plans[:, k]
        paired=findall(i->!isnothing(col[i])&&!isnothing(plans[i, 1]), eachindex(col))
        for (i, (g, f)) in enumerate(cases)
            p=col[i]
            values =
                isnothing(p) ? (NaN, NaN, NaN, NaN, NaN) :
                (p.cost, p.elapsed, sum(p.wait), sum(p.refill), sum(p.burn))
            push!(trials, (method, g, f, !isnothing(p), values...))
        end
        summary(fn)=isempty(paired) ? NaN : mean(fn(col[i]) for i in paired)
        delta=isempty(paired) ? NaN : mean(100*(col[i].cost/plans[i, 1].cost-1) for i in paired)
        push!(
            ops,
            (
                method,
                "$(count(!isnothing,col))/$(length(col))",
                length(paired),
                summary(p->p.elapsed/60),
                summary(p->sum(p.wait)/60),
                summary(p->sum(p.refill)),
                summary(p->sum(p.burn)),
                delta,
            ),
        )
    end
    write_table(
        out,
        "trials",
        (
            "method",
            "start_s",
            "initial_L",
            "feasible",
            "objective",
            "elapsed_s",
            "wait_s",
            "purchased_L",
            "consumed_L",
        ),
        trials,
    )
    write_table(
        out,
        "operations",
        ("Method", "Feasible", "Paired", "Trip min", "Wait min", "Buy L", "Burn L", "Cost %"),
        ops;
        latex = true,
    )
    sweep=Tuple[]
    for g in range(start, start+sweep_span; length = sweep_points)
        trip=plan_trip(r, t, s, g, initial_fuel)
        vals=isnothing(trip) ? (NaN, NaN, NaN, NaN) :
             (
            trip.predicted,
            trip.elapsed,
            trip.smooth,
            isnothing(focus) ? NaN : floor(Int, (trip.arrival[focus]+trip.wait[focus])/r.period[focus]),
        )
        push!(sweep, (g, vals...))
    end
    write_table(
        out,
        "sweep",
        ("start_s", "relaxed_s", "exact_s", "same_controls_smooth_s", "cycle_at_$(focus)"),
        sweep,
    )
    sensitivity_figure(joinpath(out, "sensitivity.pdf"), sweep)
    sizes=Tuple[]
    for sizecase in (:small, :base, :fine)
        n=min(12, length(r.limit))
        roadcase=sizecase==:small ? prefix_road(r, n) : sizecase==:base ? r : refine(r, 2)
        truckcase=sizecase==:small ? merge(t, (mass = t.mass+sum(r.payload[(n + 1):end]),)) : t
        # Warm up this solver path before timing. Include failed attempts in timings.
        plan_trip(roadcase, truckcase, s, start, initial_fuel)
        times=Float64[]
        gaps=Float64[]
        totalbranches=0
        solvedbranches=0
        successes=0
        for (g, f) in cases
            timed=@timed plan_trip(roadcase, truckcase, s, g, f)
            push!(times, timed.time)
            if !isnothing(timed.value)
                successes+=1
                if sizecase==:small
                    ref, num, solved=reference(roadcase, truckcase, s, g, f, timed.value)
                    totalbranches+=num
                    solvedbranches+=solved
                    isfinite(ref) && push!(gaps, 100*(timed.value.cost/ref-1))
                end
            end
        end
        push!(
            sizes,
            (
                length(roadcase.limit),
                count(>(0), roadcase.period),
                count(roadcase.station),
                "$successes/$(length(cases))",
                median(times),
                quantile(times, 0.95),
                "$solvedbranches/$totalbranches",
                isempty(gaps) ? NaN : mean(gaps),
            ),
        )
    end
    write_table(
        out,
        "computation",
        ("Segments", "Drops", "Stations", "Feasible", "Median s", "P95 s", "Branches", "Gap %"),
        sizes;
        latex = true,
    )
    out
end
