//! The "About" window: the project, its community, and its updates.
//!
//! A newer release is looked up once, when the demo opens, and offered. It is
//! never installed without a click.

use app_update::{App, Release, State, Updater};
use egui::{Color32, RichText};

const PROJECT: &str = env!("CARGO_PKG_REPOSITORY");

pub struct About {
    updater: Updater,
    pub open: bool,
    restart_error: Option<String>,
}

impl About {
    /// Starts looking for a newer release.
    pub fn new() -> Self {
        // The archive holds the plugin too, and on Windows the driver setup:
        // what is beside the demo is replaced with it.
        let mut app = App::new("Le-Syl21/headtracking", env!("CARGO_PKG_VERSION"))
            .asset(asset())
            .binary("headtracking-demo")
            .companion(plugin_file());
        for file in ["plugin.cfg", "setup", "README.md", "LICENSE"] {
            app = app.companion(file);
        }
        // The window is drawn at the camera's rate anyway: no need to wake it.
        let updater = Updater::new(app, || {});
        updater.check();
        Self {
            updater,
            open: false,
            restart_error: None,
        }
    }

    /// The way in: "About", or the newer version when there is one.
    pub fn button(&mut self, ui: &mut egui::Ui) {
        let text = match self.updater.state().release() {
            Some(release) => RichText::new(format!("{} is out", release.version))
                .strong()
                .color(Color32::from_rgb(0x90, 0xee, 0x90)),
            None => RichText::new("About"),
        };
        ui.toggle_value(&mut self.open, text)
            .on_hover_text("Version, project page, Discord, updates");
    }

    /// Draws the window when it is open. True when the new version has been
    /// started and this one has to close.
    pub fn show(&mut self, ctx: &egui::Context) -> bool {
        if !self.open {
            return false;
        }
        let mut quit = false;
        let modal = egui::Modal::new(egui::Id::unique("about")).show(ctx, |ui| {
            ui.set_width(420.0);
            ui.heading("Head tracking for Visual Pinball X");
            ui.label(
                RichText::new(format!(
                    "{} · {}",
                    env!("CARGO_PKG_VERSION"),
                    env!("CARGO_PKG_LICENSE")
                ))
                .weak(),
            );
            ui.add_space(8.0);
            ui.hyperlink_to("The project on GitHub", PROJECT);
            ui.hyperlink_to(
                "Questions, ideas and captures: #headtracking on Discord",
                crate::contribute::DISCORD_INVITE,
            );
            ui.add_space(8.0);
            ui.separator();
            ui.add_space(6.0);
            quit = self.update(ui);
            ui.add_space(12.0);
            if ui.button("Close").clicked() {
                self.open = false;
            }
        });
        if modal.should_close() {
            self.open = false;
        }
        quit
    }

    fn update(&mut self, ui: &mut egui::Ui) -> bool {
        match self.updater.state() {
            State::Idle | State::Checking => {
                ui.label("Looking for a newer version…");
            }
            State::UpToDate => {
                ui.label("This is the latest version.");
            }
            State::CheckFailed(error) => {
                ui.label(
                    "GitHub does not answer, so it is not known whether there is a newer version.",
                )
                .on_hover_text(error);
                if ui.button("Try again").clicked() {
                    self.updater.check();
                }
            }
            State::Available(release) => {
                ui.label(RichText::new(format!("Version {} is out", release.version)).strong());
                self.offer(ui, &release);
            }
            State::Downloading(release, share) => {
                ui.label(format!("Downloading version {}…", release.version));
                let bar = egui::ProgressBar::new(share.unwrap_or(0.0));
                ui.add(match share {
                    Some(_) => bar.show_percentage(),
                    None => bar.animate(true),
                });
            }
            State::Installing(release) => {
                ui.label(format!("Installing version {}…", release.version));
            }
            State::Installed(release) => {
                ui.label(format!(
                    "Version {} is in place, for the demo and for the {} beside it. If Visual \
                     Pinball loads the plugin from another folder, copy it there. If it is \
                     running, restart it.",
                    release.version,
                    plugin_file()
                ));
                if let Some(error) = &self.restart_error {
                    ui.colored_label(ui.visuals().error_fg_color, error);
                }
                if ui.button("Restart the demo").clicked() {
                    match self.updater.restart() {
                        Ok(()) => return true,
                        Err(e) => self.restart_error = Some(e.to_string()),
                    }
                }
            }
            State::InstallFailed(release, error) => {
                ui.colored_label(
                    ui.visuals().error_fg_color,
                    format!("The update did not go through, nothing was changed: {error}"),
                );
                self.offer(ui, &release);
            }
        }
        false
    }

    /// Install it here, or get it from its page when that cannot work (a
    /// folder of the administrator, no file for this system).
    fn offer(&self, ui: &mut egui::Ui, release: &Release) {
        ui.horizontal_wrapped(|ui| {
            if release.installable {
                if ui.button("Update").clicked() {
                    self.updater.install();
                }
                ui.hyperlink_to("What's new", &release.page);
            } else {
                ui.hyperlink_to("Download it", &release.page);
            }
        });
    }
}

/// The archive of the release for this system, as release.yml names it.
///
/// On macOS it holds an application since 0.0.55, and says so in its name: the
/// updater of 0.0.54 looks for the old name and would not know what to do with
/// a bundle. It finds nothing, and sends to the release page.
fn asset() -> String {
    format!(
        "headtracking-{{version}}-{}{}-{}.{}",
        if cfg!(target_os = "macos") {
            "app-"
        } else {
            ""
        },
        std::env::consts::OS,
        match std::env::consts::ARCH {
            "aarch64" => "arm64",
            arch => arch,
        },
        if cfg!(windows) { "zip" } else { "tar.gz" }
    )
}

fn plugin_file() -> &'static str {
    if cfg!(windows) {
        "headtracking.dll"
    } else if cfg!(target_os = "macos") {
        "libheadtracking.dylib"
    } else {
        "libheadtracking.so"
    }
}
