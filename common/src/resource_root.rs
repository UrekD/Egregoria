use std::path::{Path, PathBuf};

/// Environment override for the packaged resource root (development convenience).
pub const RESOURCE_ROOT_ENV: &str = "EGREGORIA_RESOURCE_ROOT";

/// Resolve the directory holding `assets/`, `base_mod/` and friends.
///
/// Order: explicit env override, then the directory next to the running
/// executable (packaged installs), then the current directory (dev runs from
/// the repo root). The resolved root is made absolute exactly once here so
/// callers can join freely: a relative override such as `pack` used to
/// double-prefix lookups (`pack/pack/assets/…`) when the relative root was
/// joined onto cwd-relative paths again (audit: gfx.rs blue-noise/UI walks).
/// Keeping this separate from save-location logic means a missing resource
/// file is diagnosed as a resource problem, not a save one.
pub fn resource_root() -> PathBuf {
    absolutise(resource_root_from(
        std::env::var_os(RESOURCE_ROOT_ENV)
            .as_deref()
            .map(Path::new),
        std::env::current_exe().ok().as_deref(),
    ))
}

/// Make a resolved root absolute once, before any caller joins onto it.
/// Canonicalise when possible (resolves symlinked override dirs); fall back
/// to prefixing the cwd so a broken override still cannot double-prefix.
fn absolutise(root: PathBuf) -> PathBuf {
    if let Ok(abs) = root.canonicalize() {
        return abs;
    }
    match std::env::current_dir() {
        Ok(cwd) => cwd.join(root),
        Err(_) => root,
    }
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
    use std::sync::Mutex;

    /// Guards the tests that mutate process state (cwd/env) so they run
    /// serialised with respect to each other; restore happens even on panic
    /// via the poison-tolerant lock.
    static PROCESS_STATE_LOCK: Mutex<()> = Mutex::new(());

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

    /// Smoke test of both scenarios from an empty temporary working directory
    /// (an actual `set_current_dir`, restored afterwards): with
    /// EGREGORIA_RESOURCE_ROOT pointing at the repo, every asset read
    /// resolves; without it, the cwd fallback finds nothing (the packaged
    /// failure mode the resolver exists to prevent).
    #[test]
    fn smoke_empty_cwd_with_and_without_resource_root() {
        let _guard = PROCESS_STATE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let repo = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap().to_path_buf();
        let empty_cwd = std::env::temp_dir().join("egr-resource-root-smoke-empty-cwd");
        std::fs::create_dir_all(&empty_cwd).unwrap();
        let original_cwd = std::env::current_dir().unwrap();
        std::env::set_current_dir(&empty_cwd).unwrap();

        // With the override: assets resolve and read from the empty cwd.
        let root = resource_root_from(Some(&repo), None);
        let palette = resource_path_from(&root, Path::new("assets/sprites/palette.png"));
        assert!(palette.exists(), "palette missing under override root");
        assert!(std::fs::read(&palette).is_ok());
        let ui_dir = resource_path_from(&root, Path::new("assets/ui/icons"));
        assert!(ui_dir.is_dir(), "UI icon dir missing under override root");
        std::env::set_var(RESOURCE_ROOT_ENV, &repo);
        let root = resource_root();
        assert!(root.is_absolute(), "resolved root must be absolute: {root:?}");
        assert!(
            std::fs::read(root.join("assets/sprites/palette.png")).is_ok(),
            "override root must resolve from the empty cwd"
        );

        // Without the override the root falls back to the (empty) cwd, so an
        // empty working directory resolves nothing: the packaged failure
        // mode the resolver exists to prevent.
        std::env::remove_var(RESOURCE_ROOT_ENV);
        let root = resource_root();
        assert_eq!(root, empty_cwd.canonicalize().unwrap());
        assert!(
            !root.join("assets/sprites/palette.png").exists(),
            "empty cwd must not resolve assets without the override"
        );

        std::env::set_current_dir(original_cwd).unwrap();
        std::fs::remove_dir_all(&empty_cwd).unwrap();
    }

    /// A relative override (e.g. `pack` next to the cwd) must resolve exactly
    /// once: the old code double-prefixed lookups (`pack/pack/assets/…`) and
    /// panicked at startup on the first blue-noise read (audit: gfx.rs).
    #[cfg(unix)]
    #[test]
    fn relative_resource_root_override_resolves_once() {
        let _guard = PROCESS_STATE_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let repo = Path::new(env!("CARGO_MANIFEST_DIR")).parent().unwrap().to_path_buf();
        let sandbox = std::env::temp_dir().join("egr-resource-root-relative");
        let _ = std::fs::remove_dir_all(&sandbox);
        std::fs::create_dir_all(&sandbox).unwrap();
        std::os::unix::fs::symlink(&repo, sandbox.join("pack")).unwrap();
        let original_cwd = std::env::current_dir().unwrap();
        std::env::set_current_dir(&sandbox).unwrap();
        std::env::set_var(RESOURCE_ROOT_ENV, "pack");

        let root = resource_root();
        assert!(root.is_absolute(), "resolved root must be absolute: {root:?}");
        let palette = resource_path("assets/sprites/palette.png");
        assert!(palette.is_absolute());
        assert!(
            !palette.to_string_lossy().contains("pack/pack"),
            "relative override double-prefixed: {palette:?}"
        );
        assert!(
            std::fs::read(&palette).is_ok(),
            "relative override must resolve: {palette:?}"
        );
        // Directory-walk results (absolute, under the root) pass through unchanged.
        assert_eq!(resource_path(palette.clone()), palette);

        std::env::remove_var(RESOURCE_ROOT_ENV);
        std::env::set_current_dir(original_cwd).unwrap();
        std::fs::remove_dir_all(&sandbox).unwrap();
    }
}
