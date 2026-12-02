using Test
include("../src/Simulation.jl")
const S = Simulation
prefix_road(road, n) = merge(road, (; (k => v[1:n] for (k, v) in pairs(road) if k != :d)...))

@testset "Closed windows and centered floor transitions" begin
    settings = S.Settings()
    @test S.exact_wait(100.0, 20., 100., 200.) == 0
    @test S.exact_wait(nextfloat(100.), 20., 100., 200.) ≈ 120
    @test S.exact_wait(200., 20., 100., 200.) == 20
    # At the reset the centered floor produces phase 100, exactly at closing.
    @test S.smooth_wait(200., 20., 100., 200., 2, settings) ≈
        S.positive(-80., settings.positive_width) + 60
end

@testset "Saved plot data can be replayed" begin
    mktempdir() do dir
        road = merge(prefix_road(S.load_road(S.DEFAULT_ROAD), 5), (; unload=zeros(5)))
        settings = S.Settings(time_price=0.01, fuel_price=2.)
        trip = (; v=[0., 10., 10., 10., 10., 0.], remaining=fill(1., 5),
                  refill=[0., 1., 0., 0., 0.], burn=fill(0.2, 5),
                  arrival=collect(60.:60.:300.), wait=zeros(5), elapsed=300.)
        baseline = merge(trip, (; refill=zeros(5), burn=fill(0.1, 5),
                                  arrival=[60., 120., 190., 250., 310.],
                                  wait=[0., 0., 30., 0., 0.], elapsed=310.))
        plans = [("Joint", trip, "#162d50", :solid), ("Sequential", baseline, "#aa0000", :dash),
                 ("Window-blind", nothing, "#31744a", :dot)]
        S.save_route(dir, road, 0., 1.2, plans, settings)
        costs = S.cumulative_costs(trip, road, settings, 0.)
        @test last(costs.time) ≈ settings.time_price * trip.elapsed
        @test last(costs.fuel) ≈ settings.fuel_price * (sum(trip.burn) + sum(trip.refill))
        @test costs.fuel[5] - costs.fuel[4] ≈ 2.0
        base_costs = S.cumulative_costs(baseline, road, settings, 0.)
        @test base_costs.time[7] - base_costs.time[6] ≈ 0.3
        @test last(base_costs.fuel) - last(costs.fuel) ≈ -3.0
        @test S.JSON.parsefile(joinpath(dir, "route_data.json"))["trips"][1]["v"] == trip.v
        @test S.replot(dir) == dir
        @test all(name -> isfile(joinpath(dir, name)), ("route.pdf", "cost_comparison.pdf"))
        saved = S.JSON.parsefile(joinpath(dir, "route_data.json"))
        delete!(saved, "cost_settings")
        delete!(saved["road"], "unload")
        for entry in filter(!isnothing, saved["trips"])
            delete!(entry, "burn")
        end
        open(joinpath(dir, "route_data.json"), "w") do io
            S.JSON.print(io, saved)
        end
        @test_logs (:warn, r"lacks cost components") S.replot(dir)
        @test isfile(joinpath(dir, "route.pdf"))
        @test !isfile(joinpath(dir, "cost_comparison.pdf"))
        no_events = merge(road, (; period=zeros(5)))
        no_refill = merge(trip, (; refill=zeros(5)))
        S.cost_comparison_figure(joinpath(dir, "cost_comparison.pdf"), no_events, settings, 0.,
                                 [("Joint", no_refill, "#162d50", :solid), plans[2]])
        @test isfile(joinpath(dir, "cost_comparison.pdf"))
        S.cost_comparison_figure(joinpath(dir, "cost_comparison.pdf"), road, settings, 0.,
                                 [("Joint", nothing, "#162d50", :solid), plans[2]])
        @test !isfile(joinpath(dir, "cost_comparison.pdf"))
        S.save_route(dir, road, 0., 1.2,
                     [("Joint", nothing, "#162d50", :solid), ("Sequential", nothing, "#aa0000", :dash),
                      ("Window-blind", baseline, "#31744a", :dot)], settings)
        @test S.replot(dir) == dir
        @test isfile(joinpath(dir, "route.pdf"))
        @test !isfile(joinpath(dir, "cost_comparison.pdf"))
    end
end

@testset "Fuel reconstruction at a capacity-limited delivery station" begin
    road = prefix_road(S.load_road(S.DEFAULT_ROAD), 5)
    truck = S.load_truck(S.DEFAULT_TRUCK)
    settings = S.Settings(velocity_change_per_m=0.03)
    speeds = [0., 12., 12., 12., 12., 0.]
    # The positive-part surrogate makes the conservative trajectory need a
    # larger refill to reach capacity than the exact trajectory at the stop.
    avg = (speeds[1:end-1] + speeds[2:end]) / 2
    accel = diff(speeds.^2) / (2*road.d)
    power = S.power.(avg, accel, S.segment_mass(road,truck), road.slope, Ref(truck))
    smooth_burn = sum((road.d ./ avg) .* S.fuel_rate.(
        1000 .* S.positive.(power ./ 1000, settings.positive_width), Ref(truck)))
    raw = (; v=speeds, refill=[0.,0.,0.,0.,smooth_burn], predicted=NaN)
    trip = S.recover(road,truck,settings,0.,truck.capacity,raw,road.station)
    @test !isnothing(trip)
    @test isnothing(S.recover(road,truck,S.Settings(velocity_change_per_m=0.01),0.,truck.capacity,raw,road.station))
    @test 0 < last(trip.refill) < smooth_burn
    @test last(trip.remaining + trip.refill) ≈ truck.capacity
    @test sum(trip.refill) ≈ sum(trip.burn)
    @test trip.cost ≈ settings.time_price*trip.elapsed +
        settings.fuel_price*(sum(trip.refill) + sum(trip.burn))
    @test trip.elapsed ≈ sum(road.d ./ avg) + sum(trip.wait) + sum(road.unload) +
        settings.seconds_per_liter * sum(trip.refill)
end

@testset "Spatial velocity-change constraint" begin
    road = prefix_road(S.load_road(S.DEFAULT_ROAD), 5)
    truck = S.load_truck(S.DEFAULT_TRUCK)
    settings = S.Settings(velocity_change_per_m=0.01)
    plan = S.solve_plan(road, truck, settings, 0., truck.capacity;
                        mode=:drive, driving_budget=1200.)
    @test !isnothing(plan)
    if !isnothing(plan)
        @test maximum(abs, diff(plan.v)) <= settings.velocity_change_per_m*road.d + 1e-6
        @test !isnothing(S.recover(road, truck, settings, 0., truck.capacity, plan, falses(5)))
    end
end

@testset "Road CSV schema and quoted fields" begin
    mktempdir() do dir
        path = joinpath(dir, "route.csv")
        header = "note,period_s,closing_s,opening_s,unload_s,payload_kg,station,slope_rad,speed_limit_m_s,distance_m"
        row = "\"Depot, west\",100,80,20,5,10,1,-0.01,15,\"500\""
        write(path, "$header\n$row\n")
        road = S.load_road(path)
        @test road.distance == [500.0]
        @test road.slope == [-0.01]
        @test road.station == [true]
        for bad_header in (replace(header, "note" => "station"), replace(header, "station" => "other"))
            write(path, "$bad_header\n$row\n")
            @test_throws ErrorException S.load_road(path)
        end
        write(path, "$header\n" * replace(row, "-0.01" => "") * "\n")
        @test_throws ErrorException S.load_road(path)
    end
end
