-- Industrial fleets cover nominal daily output in four trips (see companies.lua).
local function low_shop_recipe()
    return {
        consumption = {{"goods", 2}},
        -- One freight unit stocks many household purchases.
        production = {{"retail-goods", 1}, {"shop-delivery", 12}},
        duration = "360s",
        storage_multiplier = 12,
    }
end

local growables = {
    {
        type = "growable-company",
        name = "industrial-l1",
        pollution = 6,
        label = "Industrial Workshop",
        zone_kind = "industrial",
        density = "low",
        level = 1,
        lot_size_min = 400,
        growable = true,
        kind = "factory",
        n_trucks = 1,
        cargo_capacity_units = 18,
        dispatch_min_units = 8,
        n_workers = 18,
        water_consumption = 12,
        recipe = {
            consumption = {},
            production = {{"goods", 4}},
            duration = "480s",
            -- Hold a truckload for local stores plus a dispatchable batch for a depot.
            storage_multiplier = 5,
        },
        bgen = {kind = "centered_door", vertical_factor = 1.0},
        size = 20,
        asset = "flour_factory.glb",
        price = 0,
        power_consumption = "2kW",
    },
    {
        type = "growable-company",
        name = "commercial-l1",
        label = "Retail Store",
        zone_kind = "commercial",
        density = "low",
        level = 1,
        lot_size_min = 400,
        growable = true,
        kind = "store",
        n_workers = 12,
        water_consumption = 8,
        recipe = low_shop_recipe(),
        bgen = {kind = "centered_door", vertical_factor = 1.0},
        size = 20,
        asset = "bakery.glb",
        price = 0,
        power_consumption = "1kW",
    },
    {
        type = "growable-company",
        name = "office-l1",
        label = "Services Office",
        zone_kind = "office",
        density = "low",
        level = 1,
        lot_size_min = 400,
        growable = true,
        kind = "factory",
        n_workers = 6,
        water_consumption = 6,
        recipe = {
            consumption = {},
            production = {{"services", 4}},
            duration = "100s",
            storage_multiplier = 1,
        },
        bgen = {kind = "centered_door", vertical_factor = 1.0},
        size = 20,
        asset = "bakery.glb",
        price = 0,
        power_consumption = "1kW",
    },
    {
        type = "growable-company",
        name = "industrial-medium-l1",
        pollution = 7.5,
        label = "Industrial Mill",
        zone_kind = "industrial",
        density = "medium",
        level = 1,
        lot_size_min = 400,
        growable = true,
        kind = "factory",
        n_trucks = 1,
        cargo_capacity_units = 27,
        dispatch_min_units = 8,
        n_workers = 27,
        water_consumption = 18,
        recipe = {
            consumption = {},
            production = {{"goods", 6}},
            duration = "480s",
            -- Hold a truckload for local stores plus a dispatchable batch for a depot.
            storage_multiplier = 3,
        },
        bgen = {kind = "centered_door", vertical_factor = 1.25},
        size = 20,
        asset = "flour_factory.glb",
        price = 0,
        power_consumption = "3kW",
    },
    {
        type = "growable-company",
        name = "commercial-medium-l1",
        label = "Retail Market",
        zone_kind = "commercial",
        density = "medium",
        level = 1,
        lot_size_min = 400,
        growable = true,
        kind = "store",
        n_workers = 18,
        water_consumption = 12,
        recipe = {
            consumption = {{"goods", 4}},
            production = {{"retail-goods", 2}, {"shop-delivery", 16}},
            duration = "360s",
            storage_multiplier = 12,
        },
        bgen = {kind = "centered_door", vertical_factor = 1.25},
        size = 20,
        asset = "bakery.glb",
        price = 0,
        power_consumption = "1.5kW",
    },
    {
        type = "growable-company",
        name = "office-medium-l1",
        label = "Services Building",
        zone_kind = "office",
        density = "medium",
        level = 1,
        lot_size_min = 400,
        growable = true,
        kind = "factory",
        n_workers = 9,
        water_consumption = 9,
        recipe = {
            consumption = {},
            production = {{"services", 6}},
            duration = "100s",
            storage_multiplier = 1,
        },
        bgen = {kind = "centered_door", vertical_factor = 1.25},
        size = 20,
        asset = "bakery.glb",
        price = 0,
        power_consumption = "1.5kW",
    },
    {
        type = "growable-company",
        name = "industrial-high-l1",
        pollution = 9,
        label = "Industrial Works",
        zone_kind = "industrial",
        density = "high",
        level = 1,
        lot_size_min = 900,
        growable = true,
        kind = "factory",
        n_trucks = 1,
        cargo_capacity_units = 36,
        dispatch_min_units = 8,
        n_workers = 36,
        water_consumption = 24,
        recipe = {
            consumption = {},
            production = {{"goods", 8}},
            duration = "480s",
            -- Hold a truckload for local stores plus a dispatchable batch for a depot.
            storage_multiplier = 2,
        },
        bgen = {kind = "centered_door", vertical_factor = 1.25},
        size = 30,
        asset = "flour_factory.glb",
        price = 0,
        power_consumption = "4kW",
    },
    {
        type = "growable-company",
        name = "commercial-high-l1",
        label = "Retail Center",
        zone_kind = "commercial",
        density = "high",
        level = 1,
        lot_size_min = 900,
        growable = true,
        kind = "store",
        n_workers = 24,
        water_consumption = 16,
        recipe = {
            consumption = {{"goods", 4}},
            production = {{"retail-goods", 2}, {"shop-delivery", 20}},
            duration = "300s",
            storage_multiplier = 12,
        },
        bgen = {kind = "centered_door", vertical_factor = 1.25},
        size = 30,
        asset = "bakery.glb",
        price = 0,
        power_consumption = "2kW",
    },
    {
        type = "growable-company",
        name = "office-high-l1",
        label = "Office Center",
        zone_kind = "office",
        density = "high",
        level = 1,
        lot_size_min = 900,
        growable = true,
        kind = "factory",
        n_workers = 12,
        water_consumption = 12,
        recipe = {
            consumption = {},
            production = {{"services", 8}},
            duration = "100s",
            storage_multiplier = 1,
        },
        bgen = {kind = "centered_door", vertical_factor = 1.25},
        size = 30,
        asset = "bakery.glb",
        price = 0,
        power_consumption = "2kW",
    },
}

-- The profiled registry includes both Mixed Use storefronts.
if zones2_profiles_enabled == true then
    local floors = {
        low = {1, 2, 2, 2, 2},
        medium = {4, 5, 6, 7, 8},
        high = {12, 15, 18, 21, 24},
    }
    local max_floors = {low = 2, medium = 10, high = 28}
    for _, company in ipairs(growables) do
        local density = company.density
        local style = density == "high" and "tower" or "block"
        if company.zone_kind == "industrial" then
            style = "industrial"
        end
        if density == "high" then
            company.parking = {kind = "garage", spaces = 8}
            company.parking_by_level = {}
            for level = 2, 5 do
                company.parking_by_level[level] = {kind = "garage", spaces = 8 + 4 * (level - 1)}
            end
        else
            local fallback
            if density == "low" and company.zone_kind == "commercial" then
                fallback = 2
                company.parking = {kind = "surface", spaces = 2}
            end
            company.parking_by_level = {
                [4] = {kind = "garage", spaces = 4, fallback_surface_spaces = fallback},
                [5] = {kind = "garage", spaces = 8, fallback_surface_spaces = fallback},
            }
            if density == "medium" then
                -- Medium blocks park on their lot from level 2, like the level-4 garage.
                company.parking_by_level[2] = {kind = "garage", spaces = 4}
                company.parking_by_level[3] = {kind = "garage", spaces = 4}
            end
        end
        company.massing = {
            style = style,
            floors_by_level = floors[density],
            max_floors = max_floors[density],
            min_plot_width_m = 20,
            min_plot_depth_m = 20,
        }
    end

    for _, density in ipairs({"medium", "high"}) do
        table.insert(growables, {
            type = "growable-company",
            name = "mixed-" .. density .. "-l1",
            label = "Mixed-use shop (" .. density .. ")",
            zone_kind = "mixed-use",
            density = density,
            level = 1,
            lot_size_min = 400,
            growable = true,
            kind = "store",
            n_workers = 12,
            water_consumption = 8,
            recipe = low_shop_recipe(),
            massing = {
                style = "block",
                floors_by_level = {1, 1, 1, 1, 1},
                max_floors = 1,
                min_plot_width_m = 20,
                min_plot_depth_m = 20,
            },
            bgen = {kind = "centered_door", vertical_factor = 1.0},
            size = 20,
            asset = "bakery.glb",
            price = 0,
            power_consumption = "1kW",
        })
    end
end

data:extend(growables)
