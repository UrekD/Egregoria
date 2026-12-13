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

/// Resolve a repo-relative resource path against the resource root.
/// Absolute paths pass through unchanged. Every asset read and directory
/// walk must resolve through this so a packaged binary started from an
/// empty directory still finds its resources (audit: gfx.rs:521-523,1307;
/// meshload.rs:553; native_app/src/gui/textures.rs:16-21).
pub fn resource_path(p: impl AsRef<Path>) -> PathBuf {
    resource_path_from(&resource_root(), p.as_ref())
}

pub fn resource_path_from(root: &Path, p: &Path) -> PathBuf {
    if p.is_absolute() {
        p.to_path_buf()
    } else {
        root.join(p)
    }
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

    #[test]
    fn resource_path_joins_relative_paths_to_the_root() {
        assert_eq!(
            resource_path_from(Path::new("/opt/egr"), Path::new("assets/ui")),
            PathBuf::from("/opt/egr/assets/ui")
        );
    }

    #[test]
    fn resource_path_passes_absolute_paths_through() {
        assert_eq!(
            resource_path_from(Path::new("/opt/egr"), Path::new("/data/other/assets")),
            PathBuf::from("/data/other/assets")
        );
    }

    /// Smoke test of both scenarios from an empty temporary working directory:
    /// with EGREGORIA_RESOURCE_ROOT pointing at the repo, every asset read
    /// resolves; without it, the cwd fallback finds nothing (the packaged
    /// failure mode the resolver exists to prevent).
    #[test]
    fn smoke_empty_cwd_with_and_without_resource_root() {
        let repo = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap().to_path_buf();
        let empty_cwd = std::env::temp_dir().join("egr-resource-root-smoke-empty-cwd");
        std::fs::create_dir_all(&empty_cwd).unwrap();

        // With the override: assets resolve and read from the empty cwd.
        let root = resource_root_from(Some(&repo), None);
        let palette = resource_path_from(&root, Path::new("assets/sprites/palette.png"));
        assert!(palette.exists(), "palette missing under override root");
        assert!(std::fs::read(&palette).is_ok());
        let ui_dir = resource_path_from(&root, Path::new("assets/ui/icons"));
        assert!(ui_dir.is_dir(), "UI icon dir missing under override root");

        // Without the override the root falls back to cwd ("."), so an
        // empty working directory resolves nothing: the packaged failure
        // mode the resolver exists to prevent.
        let root = resource_root_from(None, None);
        assert_eq!(root, PathBuf::from("."));
        assert!(
            !empty_cwd.join("assets/sprites/palette.png").exists(),
            "empty cwd must not resolve assets without the override"
        );

        std::fs::remove_dir_all(&empty_cwd).unwrap();
    }
}
