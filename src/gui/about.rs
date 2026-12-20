//! The About window, one design for KinetusLab (Help ▸ About, also in the Analysis window) and for
//! Julia Editor (Help ▸ About Julia Editor): the program, its version, the author and the licence,
//! the parts it is built with, and buttons to copy the version information or open the licence texts.

use eframe::egui::{self, RichText, Ui, vec2};

use super::Icon;
use super::theme::{on_fill, pal};

/// The program an About window is for.
pub struct Program {
    pub name: &'static str,
    pub icon: Icon,
    pub tagline: &'static str,
    /// its own version (the programs are released separately: crate::update)
    pub version: &'static str,
}

pub const KINETUSLAB: Program = Program {
    name: "KinetusLab",
    icon: Icon::KinetusLab,
    tagline: "Interactive labs for System Modelling and Analysis",
    version: env!("CARGO_PKG_VERSION"),
};

pub const JULIA_EDITOR: Program = Program {
    name: "Julia Editor",
    icon: Icon::JuliaLab,
    tagline: "The Julia IDE of KinetusLab: editor, command window, debugger and Pluto notebooks",
    version: crate::update::EDITOR_VERSION,
};

/// The author(s), from Cargo.toml (`authors`), several joined by ':'.
pub fn author() -> String {
    env!("CARGO_PKG_AUTHORS").split(':').map(str::trim).collect::<Vec<_>>().join(", ")
}

/// The first year of the copyright notice.
pub const YEAR: &str = "2026";

/// The parts every copy contains: (name, what it does here, by, licence).
const PARTS: [(&str, &str, &str, &str); 8] = [
    ("MuJoCo", "physics engine", "Google DeepMind", "Apache-2.0"),
    ("Julia", "scripting language", "the Julia contributors", "MIT"),
    ("egui / eframe", "user interface", "Emil Ernerfeldt and contributors", "MIT or Apache-2.0"),
    ("nalgebra", "linear algebra", "dimforge", "Apache-2.0"),
    ("Makie", "plots in Julia", "the Makie authors", "MIT"),
    ("ControlSystemsBase.jl", "control in Julia", "the JuliaControl authors", "MIT"),
    ("JuliaInterpreter.jl", "the debugger", "the JuliaDebug authors", "MIT"),
    ("Pluto.jl", "notebooks", "the Pluto.jl authors", "MIT"),
];

/// The folder with the licence texts beside the program (made by the installer), if any.
fn licence_folder() -> Option<std::path::PathBuf> {
    let dir = std::env::current_exe().ok()?.parent()?.join("licenses");
    dir.is_dir().then_some(dir)
}

/// The MuJoCo version this program was built with (from the folder name, e.g. "4.1.0"), when the
/// caller does not know the one in use.
fn built_mujoco() -> String {
    let d = env!("MUJOCO_DIR").replace('\\', "/");
    d.rsplit('/').find(|s| !s.is_empty()).and_then(|s| s.strip_prefix("mujoco-")).unwrap_or("").to_string()
}

/// The version of the Julia installed beside the program (its julia_version.h), if any.
fn bundled_julia() -> String {
    let Some(dir) = std::env::current_exe().ok().and_then(|e| e.parent().map(|d| d.join("julia/include/julia/julia_version.h")))
    else { return String::new() };
    let text = std::fs::read_to_string(dir).unwrap_or_default();
    text.lines().find_map(|l| l.strip_prefix("#define JULIA_VERSION_STRING ")).map(|v| v.trim().trim_matches('"').to_string())
        .unwrap_or_default()
}

/// What "Copy version information" puts on the clipboard (for a question or a bug report).
pub fn version_info(p: &Program, mujoco: &str, julia: &str) -> String {
    let mut s = format!("{} {} ({} licence)\nMuJoCo {}\n", p.name, p.version, env!("CARGO_PKG_LICENSE"),
        if mujoco.is_empty() { "?" } else { mujoco });
    // the other parts, as installed (they are updated separately)
    if let Some(dir) = crate::update::install_dir() {
        for (k, v) in crate::update::installed(&dir) {
            if k != p.name && k != "Julia" && k != "MuJoCo" {
                s += &format!("{k} {v}\n");
            }
        }
    }
    if !julia.is_empty() {
        s += &format!("Julia {julia}\n");
    }
    s += &format!("{} {}\n", std::env::consts::OS, std::env::consts::ARCH);
    s
}

/// The program's icon, loaded once.
fn logo(ctx: &egui::Context, icon: Icon) -> Option<egui::TextureHandle> {
    let id = egui::Id::new(("about_logo", icon));
    if let Some(t) = ctx.data(|d| d.get_temp::<egui::TextureHandle>(id)) {
        return Some(t);
    }
    let t = super::icon_texture(ctx, icon)?;
    ctx.data_mut(|d| d.insert_temp(id, t.clone()));
    Some(t)
}

/// A small heading over a section ("AUTHOR", "BUILT WITH").
fn section(ui: &mut Ui, text: &str) {
    ui.label(RichText::new(text).small().strong().color(pal().muted).extra_letter_spacing(1.2));
}

/// The About window of `p`, in the middle of the window that opened it. `mujoco` and `julia` are the
/// versions in use ("" when not known).
pub fn window(ctx: &egui::Context, open: &mut bool, p: &Program, mujoco: &str, julia: &str) {
    let mujoco = if mujoco.is_empty() { built_mujoco() } else { mujoco.to_string() };
    let julia = if julia.is_empty() { bundled_julia() } else { julia.to_string() };
    let (mujoco, julia) = (mujoco.as_str(), julia.as_str());
    let mut close = false;
    egui::Window::new(format!("About {}", p.name)).id(egui::Id::new(("about", p.name))).open(open)
        .collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| body(ui, p, mujoco, julia, &mut close));
    if close {
        *open = false;
    }
}

fn body(ui: &mut Ui, p: &Program, mujoco: &str, julia: &str, close: &mut bool) {
    let width = 540.0_f32.min(ui.ctx().content_rect().width() - 60.0);
    ui.set_width(width);
    // the program: icon, name, what it is for, version
    egui::Frame::new().fill(pal().mj.gamma_multiply(0.10)).corner_radius(8.0).inner_margin(egui::Margin::same(14))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                if let Some(t) = logo(ui.ctx(), p.icon) {
                    ui.add(egui::Image::new(&t).fit_to_exact_size(vec2(80.0, 80.0)));
                    ui.add_space(8.0);
                }
                ui.vertical(|ui| {
                    ui.label(RichText::new(p.name).size(28.0).strong().color(pal().heading));
                    ui.add(egui::Label::new(RichText::new(p.tagline).size(15.0)).wrap());
                    ui.add_space(2.0);
                    ui.label(RichText::new(format!("Version {}", p.version)).strong().color(pal().mj));
                    // the other parts' versions (each is updated on its own: Help ▸ Updates…)
                    if let Some(dir) = crate::update::install_dir() {
                        let others: Vec<String> = crate::update::installed(&dir).into_iter()
                            .filter(|(k, _)| k != p.name && k != "Julia" && k != "MuJoCo").map(|(k, v)| format!("{k} {v}")).collect();
                        if !others.is_empty() {
                            ui.label(RichText::new(format!("with {}", others.join(" · "))).small().color(pal().muted));
                        }
                    }
                });
            });
        });
    ui.add_space(10.0);

    // the author and the licence
    section(ui, "AUTHOR");
    ui.label(RichText::new(author()).size(18.0).strong());
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        ui.label(format!("© {YEAR} {}. Free software under the", author()));
        ui.label(RichText::new(format!("{} licence;", env!("CARGO_PKG_LICENSE"))).strong());
        ui.label("the manual, labs and examples under");
        ui.label(RichText::new("CC BY 4.0").strong()).on_hover_text("Creative Commons Attribution 4.0: share and adapt \
            them for any purpose, crediting \"KinetusLab by Sudchai Boonto\"");
        ui.label("(see Licence texts).");
    });
    ui.add_space(10.0);

    // what it is built with
    section(ui, "BUILT WITH");
    egui::Frame::new().stroke(egui::Stroke::new(1.0, pal().tile_stroke)).corner_radius(6.0)
        .inner_margin(egui::Margin::symmetric(10, 6)).show(ui, |ui| {
            ui.set_width(ui.available_width());
            egui::Grid::new(("about_parts", p.name)).num_columns(3).spacing(vec2(14.0, 6.0)).show(ui, |ui| {
                for (name, what, by, lic) in PARTS {
                    let ver = match name {
                        "MuJoCo" if !mujoco.is_empty() => format!(" {mujoco}"),
                        "Julia" if !julia.is_empty() => format!(" {julia}"),
                        _ => String::new(),
                    };
                    ui.label(RichText::new(format!("{name}{ver}")).strong()).on_hover_text(format!("by {by}"));
                    ui.label(RichText::new(what).color(pal().muted));
                    // right-aligned, against the frame
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.label(RichText::new(lic).small()));
                    ui.end_row();
                }
            });
        });
    ui.add_space(12.0);

    // actions
    ui.horizontal(|ui| {
        if ui.button("📋 Copy version information").on_hover_text("For a question or a bug report: the versions of \
            this program, MuJoCo and Julia, and the system").clicked() {
            ui.ctx().copy_text(version_info(p, mujoco, julia));
        }
        let folder = licence_folder();
        let b = ui.add_enabled(folder.is_some(), egui::Button::new("📄 Licence texts"))
            .on_hover_text("Open the folder with the full licence texts of this program and of its parts")
            .on_disabled_hover_text("The installed program has them in its licenses folder");
        if b.clicked() {
            if let Some(dir) = folder {
                if std::env::var_os("MUJOCO_LAB_NO_BROWSER").is_some() {
                    eprintln!("OPEN {}", dir.display());
                } else {
                    let _ = std::process::Command::new("explorer").arg(&dir).spawn();
                }
            }
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let ok = egui::Button::new(RichText::new("Close").strong().color(on_fill(pal().mj))).fill(pal().mj)
                .min_size(vec2(80.0, 0.0));
            if ui.add(ok).clicked() {
                *close = true;
            }
        });
    });
}
