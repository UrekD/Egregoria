use crate::validation::ValidationError;
use crate::{
    validation, BuildingPrototype, BuildingPrototypeID, GoodsCompanyID, GoodsCompanyPrototype,
    GrowableCompanyID, GrowableParking, Money, Power, Prototypes, ResidencePrototypeID, ServiceID,
    SolarPanelID, PROTOTYPES,
};
use common::error::MultiError;
use mlua::{Lua, Table};
use std::io;
use std::sync::atomic::Ordering;
use thiserror::Error;

pub fn test_prototypes(lua: &str) {
    let l = Lua::new();

    unsafe { load_prototypes_str(l, lua).unwrap() };
}

/// Loads the prototypes from the data.lua file
/// # Safety
/// This function is not thread safe, and should only be called once at the start of the program.
pub unsafe fn load_prototypes(base: &str) -> Result<(), PrototypeLoadError> {
    log::info!("loading prototypes from {}", base);
    let l = Lua::new();

    let base = base.to_string();

    l.globals()
        .get::<_, Table>("package")?
        .set("path", base.clone() + "base_mod/?.lua")?;

    load_prototypes_str(
        l,
        &common::saveload::load_string(base + "base_mod/data.lua")?,
    )
}

unsafe fn load_prototypes_str(l: Lua, main: &str) -> Result<(), PrototypeLoadError> {
    l.load(include_str!("prototype_init.lua")).exec()?;

    l.load(main).exec()?;

    let mut p = Box::<Prototypes>::default();

    let mut errors = Vec::new();

    let data_table = l.globals().get::<_, Table>("data")?;

    let _ = data_table.for_each(|_: String, t: Table| {
        let r = p.parse_prototype(t);
        if let Err(e) = r {
            errors.push(e);
        }
        Ok(())
    });

    if !errors.is_empty() {
        return Err(PrototypeLoadError::MultiError(MultiError(errors)));
    }

    validation::validate(&p)?;

    p.fingerprint = p
        .compute_fingerprint()
        .map_err(PrototypeLoadError::Fingerprint)?;
    p.compute_solar_legacy_fingerprints()
        .map_err(PrototypeLoadError::Fingerprint)?;

    p.compute_orderings();
    p.print_stats();
    PROTOTYPES.store(Box::into_raw(p), Ordering::Release);

    Ok(())
}

impl Prototypes {
    fn compute_solar_legacy_fingerprints(&mut self) -> io::Result<()> {
        let solar_id = SolarPanelID::new("solar-panel");
        let company_id = GoodsCompanyID::from(solar_id);
        let building_id = BuildingPrototypeID::new("solar-panel");
        let stock_building = |building: &BuildingPrototype| {
            building.label == "Solar farm"
                && building.price == Money::new_bucks(1_000)
                && building.power_production == Some(Power::new(3_000_000))
        };
        let stock_company = |company: &GoodsCompanyPrototype| {
            stock_building(&company.base)
                && company.zone.as_ref().is_some_and(|zone| {
                    zone.filler == "props/solar_panel_row_tile/solar_panel_row_tile.glb"
                        && zone.price_per_area == Money::new_bucks(10_000)
                        && zone.filler_step == Some([4.104, 9.6])
                })
        };
        let (Some(solar), Some(company), Some(building)) = (
            self.solar
                .get_mut(&solar_id)
                .filter(|solar| stock_company(&solar.base)),
            self.goods_company
                .get_mut(&company_id)
                .filter(|company| stock_company(company)),
            self.building
                .get_mut(&building_id)
                .filter(|building| stock_building(building)),
        ) else {
            return self.compute_legacy_fingerprints();
        };
        let live = (solar.clone(), company.clone(), building.clone());
        let project_building = |building: &mut BuildingPrototype| {
            building.base.label = "Solar Panelm".into();
            building.price = Money::ZERO;
            building.power_production = Some(Power::new(10_000));
        };
        let project_company = |company: &mut GoodsCompanyPrototype| {
            project_building(&mut company.base);
            let zone = company.zone.as_mut().unwrap();
            zone.filler = "solarpanel.glb".into();
            zone.price_per_area = Money::new_bucks(10);
            zone.filler_step = None;
        };
        project_company(&mut solar.base);
        project_company(company);
        project_building(building);

        // The v0.16.0 parent already has the current fire recipe. Project it
        // separately for the older layouts below.
        let result = self.compute_fingerprint().and_then(|fingerprint| {
            self.pre_solar_fingerprint = Some(fingerprint);
            self.compute_legacy_fingerprints()
        });
        *self.solar.get_mut(&solar_id).unwrap() = live.0;
        *self.goods_company.get_mut(&company_id).unwrap() = live.1;
        *self.building.get_mut(&building_id).unwrap() = live.2;
        result
    }

    fn compute_legacy_fingerprints(&mut self) -> io::Result<()> {
        let station = ServiceID::new("fire-station");
        let company = GoodsCompanyID::from(station);
        // Only project the v0.16 stock recipe to the old one. Any other
        // differences in the old fields remain visible in the legacy digest.
        let stock_recipe = self.service.get(&station).is_some_and(|service| {
            service.n_workers == 14
                && service.fire.is_some_and(|fleet| {
                    fleet.bays == 2 && fleet.crews_per_shift == 2 && !fleet.patrol
                })
        });
        if stock_recipe {
            self.service.get_mut(&station).unwrap().base.n_workers = 8;
            self.service
                .get_mut(&station)
                .unwrap()
                .fire
                .as_mut()
                .unwrap()
                .bays = 1;
            self.goods_company.get_mut(&company).unwrap().n_workers = 8;
        }
        let projected = self.project_legacy_fingerprints();
        if stock_recipe {
            self.service.get_mut(&station).unwrap().base.n_workers = 14;
            self.service
                .get_mut(&station)
                .unwrap()
                .fire
                .as_mut()
                .unwrap()
                .bays = 2;
            self.goods_company.get_mut(&company).unwrap().n_workers = 14;
        }
        projected
    }

    fn project_legacy_fingerprints(&mut self) -> io::Result<()> {
        (_, _, self.pre_tram_fingerprint) = self.legacy_fingerprints()?;
        (self.pathpark_fingerprint, self.pre_passenger_fingerprint) =
            self.parking_migration_fingerprints()?;
        // The v0.14.x registry gate (P9): after the registry bump that moved the stock
        // parking declarations into base_mod, that encoding is the parking projection
        // with the fire services folded in — the registry the released v0.14.0 build
        // recorded. Keep the field identifying that state, not the live registry.
        self.fire_fingerprint = self.pre_passenger_fingerprint;
        // Match the layout used before parking was authored, for snapshot imports.
        let residences: Vec<_> = self
            .residence
            .values_mut()
            .map(|p| (p.id, p.parking.take()))
            .collect();
        let companies: Vec<_> = self
            .growable_company
            .values_mut()
            .map(|p| (p.id, p.parking.take(), p.parking_by_level.take()))
            .collect();
        let fingerprints = self.legacy_fingerprints();
        for (id, parking) in residences {
            self.residence.get_mut(&id).unwrap().parking = parking;
        }
        for (id, parking, by_level) in companies {
            let company = self.growable_company.get_mut(&id).unwrap();
            company.parking = parking;
            company.parking_by_level = by_level;
        }
        (self.pre_fire_fingerprint, self.pre_parking_fingerprint, _) = fingerprints?;
        Ok(())
    }

    /// These stock declarations used to be supplied by code at runtime. Project
    /// them out of the historical registry encoding for snapshot imports.
    fn parking_migration_fingerprints(&mut self) -> io::Result<(u64, u64)> {
        let garage = Some(GrowableParking::Garage {
            spaces: 4,
            fallback_surface_spaces: 0,
        });
        let mut residences = Vec::new();
        for name in [
            "residence-medium-l2",
            "residence-medium-l3",
            "residence-mixed-medium-l2",
            "residence-mixed-medium-l3",
        ] {
            let id = ResidencePrototypeID::new(name);
            if let Some(home) = self.residence.get_mut(&id) {
                if home.parking == garage {
                    residences.push((id, home.parking.take()));
                }
            }
        }
        let mut companies = Vec::new();
        for name in [
            "commercial-medium-l1",
            "industrial-medium-l1",
            "office-medium-l1",
        ] {
            let id = GrowableCompanyID::new(name);
            if let Some(levels) = self
                .growable_company
                .get_mut(&id)
                .and_then(|company| company.parking_by_level.as_mut())
            {
                companies.push((id, *levels));
                for level in &mut levels[..2] {
                    if *level == garage {
                        *level = None;
                    }
                }
            }
        }
        let projected = self
            .legacy_fingerprints()
            .map(|(pathpark, passenger, _)| (pathpark, passenger));
        for (id, parking) in residences {
            self.residence.get_mut(&id).unwrap().parking = parking;
        }
        for (id, levels) in companies {
            self.growable_company.get_mut(&id).unwrap().parking_by_level = Some(levels);
        }
        projected
    }

    /// Identifies the effective prototype data in this registry.
    pub fn pre_parking_fingerprint(&self) -> u64 {
        self.pre_parking_fingerprint
    }

    /// Identifies the registry used by v0.14.x before waste, care and patrol fleets.
    pub fn fire_fingerprint(&self) -> u64 {
        self.fire_fingerprint
    }

    pub fn fingerprint(&self) -> u64 {
        self.fingerprint
    }

    /// Registry encoding used by snapshots before passenger stock policy was added.
    pub fn pre_passenger_fingerprint(&self) -> u64 {
        self.pre_passenger_fingerprint
    }

    /// Registry encoding used by v0.15 saves before the v0.16 service changes.
    pub fn pre_tram_fingerprint(&self) -> u64 {
        self.pre_tram_fingerprint
    }

    /// Full v0.16 registry with the stock solar balance projected back for city imports.
    pub fn pre_solar_fingerprint(&self) -> Option<u64> {
        self.pre_solar_fingerprint
    }
}

#[derive(Error, Debug)]
pub enum PrototypeLoadError {
    #[error("loading data.lua: {0}")]
    LoadingDataLua(#[from] io::Error),
    #[error("encoding prototype fingerprint: {0}")]
    Fingerprint(io::Error),
    #[error("lua error: {0}")]
    LuaError(#[from] mlua::Error),
    #[error("lua error for {0} {1}: {2}")]
    PrototypeLuaError(String, String, mlua::Error),
    #[error("service {0} shares its name with a {1} prototype")]
    ConflictingServiceName(String, &'static str),
    #[error("multiple errors: {0}")]
    MultiError(MultiError<PrototypeLoadError>),
    #[error("validation errors: {0}")]
    ValidationErrors(#[from] MultiError<ValidationError>),
}
