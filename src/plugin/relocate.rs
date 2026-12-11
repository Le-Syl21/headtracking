//! Moves the plugin out of VPX's own `plugins` folder into the per-user one.
//!
//! VPX 10.9 also scans `<prefs>/plugins` (vpinball 81f615359,
//! `FileLocator::GetPluginFolders`), which survives a VPX update or
//! reinstall, while `<VPX>/plugins` does not. VPX scans its own folder first
//! and keeps the first plugin it finds for an id (`MsgPluginManager::
//! ScanPluginFolder`), so a copy left there silently hides a newer one in
//! the per-user folder.
//!
//! At load, a copy running from `<VPX>/plugins` therefore:
//! - when the per-user folder already holds a copy: disables itself, so the
//!   per-user copy loads at the next start;
//! - otherwise: copies itself to the per-user folder, then disables itself.
//!
//! "Disables" means renaming its `plugin.cfg` to `plugin.cfg.disabled`: VPX
//! no longer discovers it, the loaded library is not touched (Windows locks
//! it), and renaming the file back undoes everything. The running session is
//! not affected either way.

use std::path::{Path, PathBuf};

/// The suffix given to `plugin.cfg` of a disabled copy.
pub const DISABLED_SUFFIX: &str = ".disabled";

/// What [`relocate`] did, for the player-facing note and the log.
#[derive(Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Nothing to do: already in the per-user folder, a host without one,
    /// or a plugin path we cannot tell.
    Nothing,
    /// Copied to the per-user folder and the old copy disabled.
    Moved { to: PathBuf },
    /// A per-user copy existed: the old copy is disabled.
    OldCopyDisabled { kept: PathBuf },
    /// The move could not be done (read-only install, inside a macOS app
    /// bundle, ...): the player has to do it.
    NeedsManualMove {
        from: PathBuf,
        to: PathBuf,
        why: String,
    },
}

/// `true` when the preferences folder belongs to VPX 10.9 or later, the
/// first version that scans `<prefs>/plugins`. VPX names that folder after
/// its major.minor version (`FileLocator::SetupPrefPath`).
pub fn host_scans_user_plugins(pref_path: &Path) -> bool {
    let Some(name) = pref_path.file_name().and_then(|n| n.to_str()) else {
        return false;
    };
    let mut parts = name.split('.');
    let (Some(major), Some(minor), None) = (parts.next(), parts.next(), parts.next()) else {
        return false;
    };
    match (major.parse::<u32>(), minor.parse::<u32>()) {
        (Ok(major), Ok(minor)) => (major, minor) >= (10, 9),
        _ => false,
    }
}

/// Moves or disables the copy in `plugin_dir` (the folder of the loaded
/// library) when it is not the per-user one. `pref_path` is VPX's
/// preferences folder.
pub fn relocate(plugin_dir: &Path, pref_path: &Path) -> Outcome {
    if !host_scans_user_plugins(pref_path) {
        return Outcome::Nothing;
    }
    let Some(id_dir) = plugin_dir.file_name() else {
        return Outcome::Nothing;
    };
    let user_dir = pref_path.join("plugins").join(id_dir);
    if same_dir(plugin_dir, &user_dir) || !plugin_dir.join("plugin.cfg").is_file() {
        return Outcome::Nothing;
    }
    // Writing inside a signed macOS app bundle breaks its signature.
    if plugin_dir
        .components()
        .any(|c| c.as_os_str().to_string_lossy().ends_with(".app"))
    {
        return Outcome::NeedsManualMove {
            from: plugin_dir.to_owned(),
            to: user_dir,
            why: "inside the VPX app bundle".into(),
        };
    }
    let manual = |why: std::io::Error| Outcome::NeedsManualMove {
        from: plugin_dir.to_owned(),
        to: user_dir.clone(),
        why: why.to_string(),
    };
    if user_dir.join("plugin.cfg").is_file() {
        return match disable(plugin_dir) {
            Ok(()) => Outcome::OldCopyDisabled { kept: user_dir },
            Err(e) => manual(e),
        };
    }
    if let Err(e) = copy_files(plugin_dir, &user_dir) {
        // Leave no half copy behind: without plugin.cfg it is ignored, but
        // it would make the next start take the "already there" branch.
        let _ = std::fs::remove_file(user_dir.join("plugin.cfg"));
        return manual(e);
    }
    match disable(plugin_dir) {
        Ok(()) => Outcome::Moved { to: user_dir },
        Err(e) => manual(e),
    }
}

fn same_dir(a: &Path, b: &Path) -> bool {
    match (a.canonicalize(), b.canonicalize()) {
        (Ok(a), Ok(b)) => a == b,
        _ => a == b,
    }
}

/// Copies the files of `from` (not its sub-folders) into `to`, `plugin.cfg`
/// last so a failed copy is never discovered by VPX.
fn copy_files(from: &Path, to: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(to)?;
    let mut cfg = None;
    for entry in std::fs::read_dir(from)? {
        let entry = entry?;
        if !entry.file_type()?.is_file() {
            continue;
        }
        let name = entry.file_name();
        if name == "plugin.cfg" {
            cfg = Some(entry.path());
            continue;
        }
        std::fs::copy(entry.path(), to.join(&name))?;
    }
    if let Some(cfg) = cfg {
        std::fs::copy(cfg, to.join("plugin.cfg"))?;
    }
    Ok(())
}

fn disable(plugin_dir: &Path) -> std::io::Result<()> {
    let cfg = plugin_dir.join("plugin.cfg");
    let mut disabled = cfg.clone().into_os_string();
    disabled.push(DISABLED_SUFFIX);
    std::fs::rename(cfg, disabled)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A fresh temporary folder, removed when dropped.
    struct TempDir(PathBuf);
    impl TempDir {
        fn new(name: &str) -> Self {
            let p = std::env::temp_dir().join(format!("ht-relocate-{name}-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&p);
            std::fs::create_dir_all(&p).unwrap();
            Self(p)
        }
        fn path(&self) -> &Path {
            &self.0
        }
    }
    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = std::fs::remove_dir_all(&self.0);
        }
    }

    fn install(dir: &Path) {
        std::fs::create_dir_all(dir).unwrap();
        std::fs::write(
            dir.join("plugin.cfg"),
            "[configuration]\nid = \"HeadTracking\"\n",
        )
        .unwrap();
        std::fs::write(dir.join("libheadtracking.so"), "lib").unwrap();
    }

    #[test]
    fn only_10_9_and_later_scan_user_plugins() {
        assert!(host_scans_user_plugins(Path::new(
            "/home/p/.local/share/VPinballX/10.9"
        )));
        #[cfg(windows)]
        assert!(host_scans_user_plugins(Path::new(
            r"C:\Users\p\AppData\Roaming\VPinballX\10.9\"
        )));
        assert!(host_scans_user_plugins(Path::new("/x/VPinballX/11.0")));
        assert!(!host_scans_user_plugins(Path::new("/x/VPinballX/10.8")));
        assert!(!host_scans_user_plugins(Path::new("/x/VPinballX")));
        assert!(!host_scans_user_plugins(Path::new("/x/10.9.1")));
    }

    #[test]
    fn moves_an_old_copy_to_the_user_folder() {
        let t = TempDir::new("moves");
        let old = t.path().join("vpx/plugins/headtracking");
        let prefs = t.path().join("prefs/10.9");
        install(&old);
        let to = prefs.join("plugins/headtracking");
        assert_eq!(relocate(&old, &prefs), Outcome::Moved { to: to.clone() });
        assert!(to.join("plugin.cfg").is_file());
        assert!(to.join("libheadtracking.so").is_file());
        assert!(!old.join("plugin.cfg").exists());
        assert!(old.join("plugin.cfg.disabled").is_file());
        // The library itself stays (Windows keeps it locked).
        assert!(old.join("libheadtracking.so").is_file());
        // Next start loads from the user folder: nothing more to do.
        assert_eq!(relocate(&to, &prefs), Outcome::Nothing);
    }

    #[test]
    fn disables_an_old_copy_hiding_a_user_one() {
        let t = TempDir::new("disables");
        let old = t.path().join("vpx/plugins/headtracking");
        let prefs = t.path().join("prefs/10.9");
        let user = prefs.join("plugins/headtracking");
        install(&old);
        install(&user);
        std::fs::write(user.join("libheadtracking.so"), "newer").unwrap();
        assert_eq!(
            relocate(&old, &prefs),
            Outcome::OldCopyDisabled { kept: user.clone() }
        );
        // The user copy is not overwritten.
        assert_eq!(
            std::fs::read_to_string(user.join("libheadtracking.so")).unwrap(),
            "newer"
        );
        assert!(old.join("plugin.cfg.disabled").is_file());
    }

    #[test]
    fn leaves_10_8_and_app_bundles_alone() {
        let t = TempDir::new("leaves");
        let old = t.path().join("vpx/plugins/headtracking");
        install(&old);
        assert_eq!(
            relocate(&old, &t.path().join("prefs/10.8")),
            Outcome::Nothing
        );
        assert!(old.join("plugin.cfg").is_file());
        let bundled = t.path().join("VPinballX.app/Contents/PlugIns/headtracking");
        install(&bundled);
        assert!(matches!(
            relocate(&bundled, &t.path().join("prefs/10.9")),
            Outcome::NeedsManualMove { .. }
        ));
        assert!(bundled.join("plugin.cfg").is_file());
    }
}
