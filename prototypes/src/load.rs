use crate::validation::ValidationError;
use crate::{
    validation, FireServiceSpec, GoodsCompanyID, GrowableCompanyID, GrowableParking, Prototypes,
    ResidencePrototypeID, ServiceID, ServicePrototype, PROTOTYPES,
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
        .set("path", lua_package_path(&base))?;

    load_prototypes_str(
        l,
        &common::saveload::load_string(base + "base_mod/data.lua")?,
    )
}

/// Build a Lua `package.path` template for the prototype directory.
///
/// Windows canonical paths can begin with the verbatim prefix `\\?\` (and
/// `\\?\UNC\`). Lua replaces every `?` in a package path template with the
/// module name, so that prefix would corrupt `require("items")`. The prefix is
/// removed for the Lua template only; `data.lua` itself is still read through
/// the original path, preserving long-path support where the file APIs allow it.
fn lua_package_path(base: &str) -> String {
    format!("{}base_mod/?.lua", lua_safe_base(base))
}

fn lua_safe_base(base: &str) -> String {
    const FORWARD_UNC: &str = "//?/UNC/";
    const BACKWARD_UNC: &str = r"\\?\UNC\";
    const FORWARD_VERBATIM: &str = "//?/";
    const BACKWARD_VERBATIM: &str = r"\\?\";

    if let Some(rest) = base.strip_prefix(FORWARD_UNC) {
        format!("//{rest}")
    } else if let Some(rest) = base.strip_prefix(BACKWARD_UNC) {
        format!(r"\\{rest}")
    } else if let Some(rest) = base.strip_prefix(FORWARD_VERBATIM) {
        rest.to_owned()
    } else if let Some(rest) = base.strip_prefix(BACKWARD_VERBATIM) {
        rest.to_owned()
    } else {
        base.to_owned()
    }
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
    p.compute_legacy_fingerprints()
        .map_err(PrototypeLoadError::Fingerprint)?;

    p.compute_orderings();
    p.print_stats();
    PROTOTYPES.store(Box::into_raw(p), Ordering::Release);

    Ok(())
}

impl Prototypes {
    /// The v0.16 stock fire station eligible for the legacy staffing conversion.
    pub fn expanded_stock_fire_station(&self) -> Option<(&ServicePrototype, FireServiceSpec)> {
        let station = self.service.get(&ServiceID::new("fire-station"))?;
        let fleet = station.fire.filter(|fleet| {
            station.n_workers == 14 && fleet.bays == 2 && fleet.crews_per_shift == 2 && !fleet.patrol
        })?;
        Some((station, fleet))
    }

    fn compute_legacy_fingerprints(&mut self) -> io::Result<()> {
        // Other differences in the old fields remain visible in the legacy digest.
        let Some((stock, fleet)) = self.expanded_stock_fire_station() else {
            return self.project_legacy_fingerprints();
        };
        let station = stock.id;
        let workers = stock.n_workers;
        let company = GoodsCompanyID::from(station);
        let service = self.service.get_mut(&station).unwrap();
        service.base.n_workers = 8;
        service.fire.as_mut().unwrap().bays = 1;
        self.goods_company.get_mut(&company).unwrap().n_workers = 8;

        let projected = self.project_legacy_fingerprints();

        let service = self.service.get_mut(&station).unwrap();
        service.base.n_workers = workers;
        service.fire.as_mut().unwrap().bays = fleet.bays;
        self.goods_company.get_mut(&company).unwrap().n_workers = workers;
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
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn package_path_strips_windows_verbatim_drive_prefix() {
        assert_eq!(
            lua_package_path(r"\\?\C:\Users\urekd\Downloads\windows (2)\"),
            r"C:\Users\urekd\Downloads\windows (2)\base_mod/?.lua"
        );
    }

    #[test]
    fn package_path_strips_forward_slash_verbatim_prefix() {
        assert_eq!(
            lua_package_path("//?/C:/Users/urekd/Downloads/windows (2)/"),
            "C:/Users/urekd/Downloads/windows (2)/base_mod/?.lua"
        );
    }

    #[test]
    fn package_path_converts_verbatim_unc_back_to_unc() {
        assert_eq!(
            lua_package_path("//?/UNC/server/share/egregoria/"),
            "//server/share/egregoria/base_mod/?.lua"
        );
        assert_eq!(
            lua_package_path(r"\\?\UNC\server\share\egregoria\"),
            r"\\server\share\egregoria\base_mod/?.lua"
        );
    }

    #[test]
    fn package_path_leaves_ordinary_bases_alone() {
        assert_eq!(lua_package_path("./"), "./base_mod/?.lua");
        assert_eq!(lua_package_path("../"), "../base_mod/?.lua");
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
