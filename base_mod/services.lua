local function service(name, label, service_kind, asset, radius_m, capacity, n_workers, upkeep_per_day)
    return {
        type = "service",
        name = name,
        label = label,
        service_kind = service_kind,
        kind = "store",
        n_trucks = 0,
        n_workers = n_workers,
        radius_m = radius_m,
        capacity = capacity,
        upkeep_per_day = upkeep_per_day,
        bgen = {kind = "centered_door", vertical_factor = 1.0},
        size = 20,
        asset = asset,
        price = 1000,
        power_consumption = "1kW",
    }
end

local pump = service("water-pump", "Water Pump", "water_pump", "assets/sprites/water_pump.png", 1000, 2000, 4, 30)
pump.water_production = 2000

local outlet = service("sewage-outlet", "Sewage Outlet", "sewage_outlet", "assets/sprites/sewage_outlet.png", 1000, 2000, 4, 30)
outlet.power_consumption = nil
outlet.sewage_capacity = 2000

local fire = service("fire-station", "Fire Station", "fire", "assets/sprites/fire_station.png", 900, 400, 14, 45)
fire.fleet = {
    bays = 2,
    crew_per_trip = 2,
    crews_per_shift = 2,
    shift_count = 3,
    max_response_m = 1500,
    ignition_hourly_denominator = 20000,
}

local clinic = service("clinic", "Clinic", "health", "assets/sprites/clinic.png", 800, 400, 8, 45)
clinic.care = {beds = 8, treat_minutes = 30, ambulance_bays = 1}

local police = service("police-station", "Police Station", "police", "assets/sprites/police_station.png", 800, 400, 8, 45)
police.patrol = {cars = 1}

local garbage = service("garbage-depot", "Garbage Depot", "garbage", "assets/sprites/garbage_depot.png", 1200, 400, 6, 35)
garbage.waste = {
    vehicles = 1,
    payload_units = 50,
    stops_max = 8,
    storage_units = 200,
    process_per_hour = 50,
    max_stop_dwell_s = 90,
}

data:extend {
    clinic,
    fire,
    police,
    service("school", "School", "school", "assets/sprites/school.png", 600, 360, 6, 45),
    garbage,
    service("park", "Park", "park", "assets/sprites/park.png", 300, 200, 2, 25),
    pump,
    outlet,
}
