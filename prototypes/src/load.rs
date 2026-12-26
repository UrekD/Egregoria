use crate::validation::ValidationError;
use crate::{validation, Prototypes, PROTOTYPES};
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
    p.compute_orderings();
    p.print_stats();
    PROTOTYPES.store(Box::into_raw(p), Ordering::Release);

    Ok(())
}

impl Prototypes {
    /// Identifies the effective prototype data in this registry.
    pub fn fingerprint(&self) -> u64 {
        self.fingerprint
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
