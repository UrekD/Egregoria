use std::path::{Path, PathBuf};

/// Environment override for the packaged resource root (development convenience).
pub const RESOURCE_ROOT_ENV: &str = "EGREGORIA_RESOURCE_ROOT";

/// Resolve the directory holding `assets/`, `base_mod/` and friends.
///
/// Order: explicit env override, then the directory next to the running
/// executable (packaged installs), then the current directory (dev runs from
/// the repo root). Keeping this separate from save-location logic means a
/// missing resource file is diagnosed as a resource problem, not a save one.
pub fn resource_root() -> PathBuf {
    resource_root_from(
        std::env::var_os(RESOURCE_ROOT_ENV)
            .as_deref()
            .map(Path::new),
        std::env::current_exe().ok().as_deref(),
    )
}

pub fn resource_root_from(env_root: Option<&Path>, exe: Option<&Path>) -> PathBuf {
    if let Some(root) = env_root {
        return root.to_path_buf();
    }
    if let Some(dir) = exe.and_then(|exe| exe.parent()) {
        if dir.join("assets").is_dir() {
            return dir.to_path_buf();
        }
    }
    PathBuf::from(".")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resource_root_prefers_env_override() {
        assert_eq!(
            resource_root_from(Some(Path::new("/opt/egr")), Some(Path::new("/usr/bin/egr"))),
            PathBuf::from("/opt/egr")
        );
    }

    #[test]
    fn resource_root_uses_exe_dir_when_assets_beside_it() {
        let dir = std::env::temp_dir().join("egr-resource-root-test");
        std::fs::create_dir_all(dir.join("assets")).unwrap();
        let exe = dir.join("egr");
        assert_eq!(resource_root_from(None, Some(&exe)), dir);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn resource_root_falls_back_to_current_dir() {
        // No override and no assets beside the exe: dev layout (cwd = repo root).
        assert_eq!(
            resource_root_from(None, Some(Path::new("/usr/bin/egr"))),
            PathBuf::from(".")
        );
    }
}
