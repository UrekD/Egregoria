use crate::validation::ValidationError;
use crate::{
    validation, GrowableCompanyID, GrowableParking, Prototypes, ResidencePrototypeID, PROTOTYPES,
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

    (p.pathpark_fingerprint, _, p.fingerprint) = p
        .compute_fingerprints()
        .map_err(PrototypeLoadError::Fingerprint)?;
    (p.pathpark_fingerprint, p.pre_passenger_fingerprint) = p
        .parking_migration_fingerprints()
        .map_err(PrototypeLoadError::Fingerprint)?;
    // The v0.14.x registry gate (P9): after the registry bump that moved the stock
    // parking declarations into base_mod, that encoding is the parking projection
    // with the fire services folded in — the registry the released v0.14.0 build
    // recorded. Keep the field identifying that state, not the live registry.
    p.fire_fingerprint = p.pre_passenger_fingerprint;
    // Match the layout used before parking was authored, for snapshot imports.
    let residences: Vec<_> = p
        .residence
        .values_mut()
        .map(|p| (p.id, p.parking.take()))
        .collect();
    let companies: Vec<_> = p
        .growable_company
        .values_mut()
        .map(|p| (p.id, p.parking.take(), p.parking_by_level.take()))
        .collect();
    (p.pre_fire_fingerprint, p.pre_parking_fingerprint, _) = p
        .compute_fingerprints()
        .map_err(PrototypeLoadError::Fingerprint)?;
    for (id, parking) in residences {
        p.residence.get_mut(&id).unwrap().parking = parking;
    }
    for (id, parking, by_level) in companies {
        let company = p.growable_company.get_mut(&id).unwrap();
        company.parking = parking;
        company.parking_by_level = by_level;
    }
    p.compute_orderings();
    p.print_stats();

    PROTOTYPES.store(Box::into_raw(p), Ordering::Release);

    Ok(())
}

impl Prototypes {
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
            .compute_fingerprints()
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
