//! Shared widgets: system/parameter panel, signal selectors, state table, results panel, helpers.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use eframe::egui::{self, Color32, RichText, Ui, vec2};
use egui_plot::{GridInput, GridMark, Plot, PlotPoints};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};

use super::tex;
pub use super::theme::pal;
use crate::builder::{Design, Kind};
use crate::scape::LabCard;
use crate::core::{self, Plant, fmt, fmt_c};
use crate::models::{self, Params};


// ---------------------------------------------------------------------------
// Custom model registry (shared with the Python edition: ../user_models)
// ---------------------------------------------------------------------------

#[derive(Clone)]
pub struct CustomModel {
    pub name: String,
    pub xml: String,
    pub base_dir: Option<PathBuf>,
    /// set when the model was made in the System Builder (`<name>.design.json`)
    pub design: Option<Design>,
}

#[derive(Serialize, Deserialize, Default)]
struct IndexEntry {
    base_dir: Option<String>,
}

/// Rename `f` to `f.bak` (`f.bak2`, … when that exists): out of the way, not lost.
pub fn set_aside(f: &std::path::Path) -> std::io::Result<PathBuf> {
    let name = f.file_name().unwrap_or_default().to_string_lossy().to_string();
    let to = (1..).map(|k| f.with_file_name(if k == 1 { format!("{name}.bak") } else { format!("{name}.bak{k}") }))
        .find(|p| !p.exists()).unwrap();
    std::fs::rename(f, &to)?;
    Ok(to)
}

/// " · its diagram is kept as x.kinetus.bak", or nothing.
pub fn kept_text(kept: &[PathBuf]) -> String {
    if kept.is_empty() {
        return String::new();
    }
    format!(" · the diagram saved under that name is kept as {}", kept.iter().map(|p| p.display().to_string()).collect::<Vec<_>>().join(", "))
}

pub struct Registry {
    pub dir: PathBuf,
    pub entries: Vec<CustomModel>,
    pub version: u64,
    /// the Model Builder's current (valid) model: name and MJCF; tabs can follow it live
    pub live: Option<(String, String)>,
    /// increments whenever `live` changes
    pub live_version: u64,
    /// the Model Builder's signal blocks as a Julia controller (`scape::Diagram::julia_controller`)
    pub live_controller: Option<String>,
    /// the Model Builder's stop time and time step [s]
    pub live_timing: Option<(f64, f64)>,
    /// the Model Builder's signal blocks (F180: the main window analyses the mechanics only)
    pub live_signals: Vec<String>,
    /// (actuator, note) for the live model's inputs that carry more than the controller's command
    /// (F277: "Car_f" also carries the hill: "controller + disturbance")
    pub live_input_notes: Vec<(String, String)>,
    /// WP2: the KinetusLab diagram itself (the Response page runs it with a test step), and a
    /// counter that increments whenever it changes
    pub live_diagram: Option<crate::scape::Diagram>,
    pub live_diagram_version: u64,
    /// the last finished ▶ Run of the KinetusLab diagram, and a counter that increments with it (the
    /// Response page draws it behind its curve)
    pub last_run: Option<std::sync::Arc<super::last_run::LastRun>>,
    pub last_run_no: u64,
}

/// Folder for custom models:
/// * `MUJOCO_LAB_MODELS` if set;
/// * when run from the source tree (`cargo run`): `../user_models`, shared with the Python edition;
/// * when installed: `%APPDATA%\KinetusLab\user_models` (the install folder may be read-only).
pub fn models_dir() -> PathBuf {
    if let Some(d) = std::env::var_os("MUJOCO_LAB_MODELS") {
        return PathBuf::from(d);
    }
    let src = Path::new(env!("CARGO_MANIFEST_DIR"));
    let from_source_tree = std::env::current_exe().ok().is_some_and(|e| e.starts_with(src));
    match std::env::var_os("APPDATA") {
        Some(app) if !from_source_tree => crate::app_folder(&PathBuf::from(app), true).join("user_models"),
        _ => src.join("..").join("user_models"),
    }
}

impl Registry {
    /// An empty registry stored in `dir` (nothing is read).
    pub fn new(dir: PathBuf) -> Registry {
        Registry { dir, entries: vec![], version: 0, live: None, live_version: 0, live_controller: None, live_timing: None,
                   live_signals: vec![], live_input_notes: vec![], live_diagram: None, live_diagram_version: 0,
                   last_run: None, last_run_no: 0 }
    }

    /// Publish the Model Builder's model to the tabs that follow it. Returns true when the model
    /// (name or MJCF) changed.
    pub fn set_live(&mut self, name: &str, xml: &str) -> bool {
        if self.live.as_ref().is_some_and(|(n, x)| n == name && x == xml) {
            return false;
        }
        self.live = Some((name.to_string(), xml.to_string()));
        self.live_version += 1;
        true
    }

    pub fn load() -> Registry {
        let mut r = Registry::new(models_dir());
        let index: std::collections::HashMap<String, IndexEntry> = std::fs::read_to_string(r.dir.join("index.json"))
            .ok()
            .and_then(|s| serde_json::from_str(&s).ok())
            .unwrap_or_default();
        if let Ok(rd) = std::fs::read_dir(&r.dir) {
            let mut files: Vec<_> = rd.flatten().map(|e| e.path()).filter(|p| p.extension().is_some_and(|e| e == "xml")).collect();
            files.sort();
            for f in files {
                let name = f.file_stem().unwrap().to_string_lossy().to_string();
                if let Ok(xml) = std::fs::read_to_string(&f) {
                    let base_dir = index.get(&name).and_then(|e| e.base_dir.clone()).map(PathBuf::from);
                    let design = std::fs::read_to_string(r.dir.join(format!("{name}.design.json"))).ok()
                        .and_then(|s| serde_json::from_str(&s).ok());
                    r.entries.push(CustomModel { name, xml, base_dir, design });
                }
            }
        }
        r
    }

    fn save_index(&self) {
        let idx: std::collections::HashMap<String, IndexEntry> = self.entries.iter()
            .map(|e| (e.name.clone(), IndexEntry { base_dir: e.base_dir.as_ref().map(|p| p.to_string_lossy().to_string()) }))
            .collect();
        let _ = std::fs::write(self.dir.join("index.json"), serde_json::to_string_pretty(&idx).unwrap());
    }

    /// Store a model written by hand. A diagram saved under that name no longer describes it: it is
    /// set aside as `<name>.kinetus.bak`, never deleted. Returns the diagrams set aside.
    pub fn add(&mut self, name: &str, xml: &str, base_dir: Option<PathBuf>) -> std::io::Result<Vec<PathBuf>> {
        std::fs::create_dir_all(&self.dir)?;
        let kept = self.set_diagrams_aside(name)?;
        std::fs::write(self.dir.join(format!("{name}.xml")), xml)?;
        self.entries.retain(|e| e.name != name);
        self.entries.push(CustomModel { name: name.into(), xml: xml.into(), base_dir, design: None });
        self.save_index();
        self.version += 1;
        Ok(kept)
    }

    /// Rename the saved diagrams and designs of `name` to `….bak` (`….bak2`, … when there is one).
    fn set_diagrams_aside(&self, name: &str) -> std::io::Result<Vec<PathBuf>> {
        let mut kept = vec![];
        for suffix in [crate::scape::FILE_SUFFIX, crate::scape::OLD_SUFFIX, ".design.json"] {
            let f = self.dir.join(format!("{name}{suffix}"));
            if f.is_file() {
                kept.push(set_aside(&f)?);
            }
        }
        Ok(kept)
    }

    /// Store a System Builder design: the generated MJCF plus the design itself.
    pub fn add_design(&mut self, name: &str, design: &Design) -> std::io::Result<()> {
        let xml = design.to_mjcf(name);
        std::fs::create_dir_all(&self.dir)?;
        std::fs::write(self.dir.join(format!("{name}.xml")), &xml)?;
        std::fs::write(self.dir.join(format!("{name}.design.json")), serde_json::to_string_pretty(design).unwrap())?;
        self.entries.retain(|e| e.name != name);
        self.entries.push(CustomModel { name: name.into(), xml, base_dir: None, design: Some(design.clone()) });
        self.entries.sort_by(|a, b| a.name.cmp(&b.name));
        self.save_index();
        self.version += 1;
        Ok(())
    }

    /// Take `name` off the list. A diagram saved under that name is set aside, not deleted; returns
    /// the files set aside.
    pub fn remove(&mut self, name: &str) -> std::io::Result<Vec<PathBuf>> {
        let kept = self.set_diagrams_aside(name)?;
        self.entries.retain(|e| e.name != name);
        let _ = std::fs::remove_file(self.dir.join(format!("{name}.xml")));
        self.save_index();
        self.version += 1;
        Ok(kept)
    }

    /// A model for this run only (shown by Julia with `show_model!`): listed, not stored.
    pub fn add_temp(&mut self, name: &str, xml: &str, base_dir: Option<PathBuf>) {
        self.entries.retain(|e| e.name != name);
        self.entries.push(CustomModel { name: name.into(), xml: xml.into(), base_dir, design: None });
        self.version += 1;
    }

    pub fn get(&self, name: &str) -> Option<&CustomModel> {
        self.entries.iter().find(|e| e.name == name)
    }
}

/// Open the model in MuJoCo's own interactive simulator (`simulate.exe`).
pub fn launch_external_viewer(xml: &str, base_dir: Option<&Path>) -> Result<(), String> {
    let folder = base_dir.filter(|d| d.is_dir()).map(Path::to_path_buf).unwrap_or_else(std::env::temp_dir);
    let stamp = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_millis()).unwrap_or(0);
    let path = folder.join(format!("mujoco_lab_{stamp}.xml"));
    std::fs::write(&path, xml).map_err(|e| e.to_string())?;
    let exe_dir = std::env::current_exe().ok().and_then(|p| p.parent().map(Path::to_path_buf));
    let candidates = [
        exe_dir.map(|d| d.join("simulate.exe")),
        Some(PathBuf::from(concat!(env!("MUJOCO_DIR"), "/bin/simulate.exe"))),
    ];
    let sim = candidates.into_iter().flatten().find(|p| p.exists()).ok_or("simulate.exe not found")?;
    let child = std::process::Command::new(sim).arg(&path).spawn().map_err(|e| e.to_string())?;
    VIEWERS.lock().unwrap_or_else(|e| e.into_inner()).push(child);
    Ok(())
}

/// The MuJoCo viewers (simulate.exe) KinetusLab started: closed with KinetusLab.
static VIEWERS: std::sync::Mutex<Vec<std::process::Child>> = std::sync::Mutex::new(Vec::new());

/// Close the MuJoCo viewers KinetusLab started (when KinetusLab closes).
pub fn close_viewers() {
    for mut c in VIEWERS.lock().unwrap_or_else(|e| e.into_inner()).drain(..) {
        if matches!(c.try_wait(), Ok(None)) {
            let _ = c.kill();
        }
        let _ = c.wait();
    }
}

/// Ask where to save, then write the columns as CSV, starting with `meta`'s `#` header lines (model,
/// its SHA-1, h, Ts, integrator, date: see [`crate::export`]).
pub fn export_csv(default_name: &str, meta: Option<&crate::export::RunMeta>, cols: &[(String, Vec<f64>)]) -> Option<String> {
    if cols.is_empty() {
        return Some("Run an experiment first.".into());
    }
    save_text(default_name, &crate::export::csv_text(meta.map(|m| m.header()).as_deref(), cols))
}

/// Ask where to save a CSV text, then write it; the status message, or None when cancelled.
pub fn save_text(default_name: &str, s: &str) -> Option<String> {
    let path = rfd::FileDialog::new().set_file_name(default_name).add_filter("CSV", &["csv"]).save_file()?;
    Some(match std::fs::write(&path, s) {
        Ok(_) => format!("Saved {}", path.display()),
        Err(e) => format!("Could not save: {e}"),
    })
}

// ---------------------------------------------------------------------------
// System selection panel
// ---------------------------------------------------------------------------

thread_local! {
    /// the task card of the Model Builder's model (set by the Builder every frame it draws)
    static BUILDER_CARD: std::cell::RefCell<Option<LabCard>> = const { std::cell::RefCell::new(None) };
}

pub fn set_builder_card(c: Option<&LabCard>) {
    BUILDER_CARD.with(|b| {
        if b.borrow().as_ref() != c {
            *b.borrow_mut() = c.cloned();
        }
    });
}

pub fn builder_card() -> Option<LabCard> {
    BUILDER_CARD.with(|b| b.borrow().clone())
}

thread_local! {
    /// What the SYSTEM card's buttons asked for: (back to the KinetusLab diagram, open KinetusLab),
    /// and a built-in system picked in its drop-down.
    static LINK_ACT: std::cell::Cell<(bool, bool)> = const { std::cell::Cell::new((false, false)) };
    static CARD_PICK: std::cell::RefCell<Option<SysSel>> = const { std::cell::RefCell::new(None) };
}

/// The SYSTEM card's (↩ Back to the KinetusLab diagram, Open KinetusLab ↗) clicks since the last call.
pub fn take_link_actions() -> (bool, bool) {
    LINK_ACT.with(|a| a.replace((false, false)))
}

/// Bring KinetusLab to the front (as the SYSTEM card's Open KinetusLab ↗).
pub fn ask_kinetuslab() {
    LINK_ACT.with(|a| a.set((a.get().0, true)));
}

/// The system picked in the SYSTEM card's drop-down since the last call.
pub fn take_card_pick() -> Option<SysSel> {
    CARD_PICK.with(|p| p.borrow_mut().take())
}

/// A lab's task card: a collapsible "Lab task" panel with goal, what to change, what to observe
/// and the numbers to expect (open at first).
pub fn card_ui(ui: &mut Ui, card: &LabCard, salt: &str) {
    card_ui_open(ui, card, salt, None)
}

/// [`card_ui`], opened or closed by the caller this frame (`open`: Some).
pub fn card_ui_open(ui: &mut Ui, card: &LabCard, salt: &str, open: Option<bool>) {
    let accent = pal().heading;
    egui::Frame::new().fill(accent.gamma_multiply(0.08)).stroke(egui::Stroke::new(1.0, accent.gamma_multiply(0.6)))
        .corner_radius(6.0).inner_margin(egui::Margin::symmetric(8, 4)).show(ui, |ui| {
        ui.set_width(ui.available_width());
        // folded, the header still says the goal on one line (the whole goal on hover, F258)
        let id = ui.make_persistent_id(("lab_card", salt));
        let mut st = egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, true);
        if let Some(o) = open {
            st.set_open(o);
        }
        let folded = !st.is_open();
        st.show_header(ui, |ui| {
            ui.label(RichText::new(if folded { "Lab task:" } else { "Lab task" }).strong().color(accent));
            if folded {
                let goal = card.goal.lines().next().unwrap_or("").trim();
                ui.add(egui::Label::new(goal).truncate()).on_hover_text(card.goal.as_str());
            }
        }).body(|ui| {
            egui::Grid::new(("lab_card_grid", salt)).num_columns(2).spacing([8.0, 3.0]).striped(false).show(ui, |ui| {
                for (k, v) in [("Goal", &card.goal), ("Change", &card.change), ("Observe", &card.observe), ("Expect", &card.expect)] {
                    ui.label(RichText::new(k).strong());
                    ui.add(egui::Label::new(v.as_str()).wrap());
                    ui.end_row();
                }
            });
        });
    });
}

/// The lab task as one collapsed strip (main window): "▸ Lab task (runs in the Model Builder): <goal>".
/// Open/closed is remembered per lab. Returns true when "Open Builder ↗" was clicked.
pub fn card_strip(ui: &mut Ui, card: &LabCard, lab: &str) -> bool {
    let accent = pal().heading;
    let mut open_builder = false;
    let goal = card.goal.lines().next().unwrap_or("").trim();
    egui::Frame::new().fill(accent.gamma_multiply(0.06)).stroke(egui::Stroke::new(1.0, accent.gamma_multiply(0.5)))
        .corner_radius(6.0).inner_margin(egui::Margin::symmetric(8, 2)).show(ui, |ui| {
        ui.set_width(ui.available_width());
        let id = ui.make_persistent_id(("lab_strip", lab));
        egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, false)
            .show_header(ui, |ui| {
                ui.label(RichText::new("Lab task").strong().color(accent));
                ui.label(RichText::new("(runs in KinetusLab):").small().weak());
                ui.add(egui::Label::new(goal).truncate()).on_hover_text(goal);
            })
            .body(|ui| {
                egui::Grid::new(("lab_strip_grid", lab)).num_columns(2).spacing([8.0, 3.0]).show(ui, |ui| {
                    for (k, v) in [("Goal", &card.goal), ("Change", &card.change), ("Observe", &card.observe), ("Expect", &card.expect)] {
                        ui.label(RichText::new(k).strong());
                        ui.add(egui::Label::new(v.as_str()).wrap());
                        ui.end_row();
                    }
                });
                if ui.button("Open KinetusLab ↗").on_hover_text("Do the task in KinetusLab").clicked() {
                    open_builder = true;
                }
            });
    });
    open_builder
}

/// `s` shortened to `n` characters with "…".
pub fn clip_chars(s: &str, n: usize) -> String {
    if s.chars().count() <= n { s.to_string() } else { format!("{}…", s.chars().take(n.saturating_sub(1)).collect::<String>()) }
}

#[derive(Clone, PartialEq)]
pub enum SysSel {
    Builtin(&'static str),
    Custom(String),
    /// follows the Model Builder window (updates whenever the model is edited)
    Builder,
}

/// Display name of a system selection.
pub fn sel_label(sel: &SysSel, reg: &Registry) -> String {
    match sel {
        SysSel::Builtin(k) => models::system(k).unwrap().name.to_string(),
        SysSel::Custom(n) => format!("Custom: {n}"),
        SysSel::Builder => match &reg.live {
            Some((n, _)) => format!("⚙ KinetusLab: {n}"),
            None => "⚙ KinetusLab (live)".into(),
        },
    }
}

/// WP1 (2026-12-14): the drop-down of the built-in systems (and the models in the system list), in the
/// SYSTEM card and in the empty Analysis window: the Analysis window otherwise analyses the KinetusLab
/// diagram. `text` is the button's label. Returns the choice.
pub fn builtin_combo(ui: &mut Ui, salt: &str, text: &str, cur: &SysSel, reg: &Registry) -> Option<SysSel> {
    let mut new_sel = None;
    egui::ComboBox::from_id_salt(("builtin_systems", salt)).height(460.0).selected_text(text)
        .show_ui(ui, |ui| {
        ui.label(RichText::new("Built-in systems (hand-derived equations)").small().weak());
        for sd in models::systems() {
            if ui.selectable_label(*cur == SysSel::Builtin(sd.key), sd.name).clicked() {
                new_sel = Some(SysSel::Builtin(sd.key));
            }
        }
        if !reg.entries.is_empty() {
            ui.separator();
            ui.label(RichText::new("Saved in the system list").small().weak());
            for e in &reg.entries {
                let s = SysSel::Custom(e.name.clone());
                if ui.selectable_label(*cur == s, format!("Custom: {}", e.name)).clicked() {
                    new_sel = Some(s);
                }
            }
        }
    }).response.on_hover_text("Analyse one of these instead of the KinetusLab diagram (KinetusLab is not changed)");
    new_sel.filter(|s| s != cur)
}

/// The mathematical model of a plant: the hand-derived equations and state-space model when the
/// system has them, otherwise MuJoCo's equations of motion linearised about the initial state.
pub fn math_model_items(p: &Plant) -> Vec<Item> {
    let mut it = vec![];
    let i_in = p.default_input.min(p.nu().saturating_sub(1));
    let out = p.outputs.get(p.default_output).or(p.outputs.first()).map(|o| o.name.clone());
    let us: Vec<String> = p.inputs.iter().map(|n| tex::symbol(n)).collect();
    let state_vec = |names: &[String]| {
        let xs: Vec<String> = names.iter().map(|n| tex::symbol(n)).collect();
        Item::Tex(format!(r"\mathbf{{x}} = {}{}", tex::column(&xs),
            if us.is_empty() { String::new() } else { format!(r",\qquad \mathbf{{u}} = {}", tex::column(&us)) }))
    };
    let tf_head = |o: &str| Item::P(format!("Transfer function from ${}$ to ${}$:",
                                           tex::symbol(p.inputs.get(i_in).map(|s| s.as_str()).unwrap_or("u")), tex::symbol(o)));
    if let Some(th) = &p.theory {
        it.push(Item::P("Governing equations:".into()));
        for e in &th.equations {
            it.push(if tex::is_prose(e) { Item::P(e.clone()) } else { Item::Tex(e.clone()) });
        }
        if th.a.nrows() > 0 {
            it.push(Item::P("State-space model:".into()));
            it.push(state_vec(&th.state_names));
            it.push(Item::Tex(r"\dot{\mathbf{x}} = \mathbf{A}\,\mathbf{x} + \mathbf{B}\,\mathbf{u}, \qquad y = \mathbf{C}\,\mathbf{x}".into()));
            it.push(matrix_tex(r"\mathbf{A}", &th.a));
            if th.b.ncols() > 0 {
                it.push(matrix_tex(r"\mathbf{B}", &th.b));
            }
            if let Some((o, crow)) = out.as_ref().and_then(|o| th.output(o).map(|c| (o, c))) {
                let c = nalgebra::DMatrix::from_row_slice(1, crow.len(), crow);
                it.push(Item::Tex(format!(r"y = {}:\qquad \mathbf{{C}} = {}", tex::symbol(o), tex::matrix(&c))));
                if i_in < th.b.ncols() {
                    let b = th.b.column(i_in).into_owned();
                    let c = nalgebra::DVector::from_column_slice(crow);
                    let (num, den) = crate::linalg::ss2tf_min(&th.a, &b, &c, 0.0);
                    it.push(tf_head(o));
                    it.push(tf_item("G(s)", &crate::linalg::clean_num(&num, &den), &den));
                }
            }
        }
        if !th.info.is_empty() {
            let rows = th.info.iter().map(|(k, v)| {
                let name = match *k {
                    "wn" => r"$\omega_n$  natural frequency [rad/s]",
                    "zeta" => r"$\zeta$  damping ratio",
                    "tau" => r"$\tau$  time constant [s]",
                    "tau_e" => r"$\tau_e$  electrical time constant [s]",
                    "K" => r"$K$  static gain",
                    "wd" => r"$\omega_d$  damped frequency [rad/s]",
                    o => o,
                };
                vec![Cell::from(name), Cell::from(fmt(*v))]
            }).collect();
            it.push(table(&["characteristic", "value"], rows));
        }
        return it;
    }
    it.push(Item::P("No hand-derived model: MuJoCo integrates the multibody equations of motion".into()));
    it.push(Item::Tex(r"\mathbf{M}(\mathbf{q})\,\ddot{\mathbf{q}} + \mathbf{c}(\mathbf{q}, \dot{\mathbf{q}}) = \boldsymbol{\tau}(\mathbf{u})".into()));
    if p.nx == 0 {
        return it;
    }
    let zeros = vec![0.0; p.joints.len()];
    let x0 = p.make_state(&zeros, &zeros);
    let lin = core::linearize(p, &x0, &vec![0.0; p.nu()], 1e-6, true);
    it.push(Item::P(if crate::closed::is_closed(&p.model) {
        "A closed mechanism: its joints are tied together by the loop, $\\boldsymbol{\\varphi}(\\mathbf{q}) = 0$, so only the \
         independent joints are states. Linearised about the assembled start position at rest ($\\mathbf{u} = 0$):".into()
    } else { "Linearised with MuJoCo's derivatives about all joint positions and velocities zero ($\\mathbf{q} = \\dot{\\mathbf{q}} = 0$, $\\mathbf{u} = 0$; the joints' starting values are not used):".into() }));
    if lin.qacc_norm > 1e-6 {
        it.push(Item::Note("This is not an equilibrium of the model (it accelerates there): the linear model only describes small deviations from that point, not a resting state.".into()));
    }
    it.push(Item::Tex(r"\dot{\mathbf{x}} = \mathbf{A}\,\mathbf{x} + \mathbf{B}\,\mathbf{u}, \qquad y = \mathbf{C}\,\mathbf{x} + \mathbf{D}\,\mathbf{u}".into()));
    if lin.a.nrows() <= 8 {
        it.push(state_vec(&lin.state_names));
        it.push(matrix_tex(r"\mathbf{A}", &lin.a));
        if lin.b.ncols() > 0 && lin.b.ncols() <= 6 {
            it.push(matrix_tex(r"\mathbf{B}", &lin.b));
        }
    } else {
        it.push(Item::Note(format!("{} states and {} inputs: the full matrices are on the Linearisation tab.",
                                   lin.a.nrows(), lin.b.ncols())));
    }
    if let (Some(o), true) = (out.as_ref(), p.nu() > 0) {
        let io = p.output_index(o).unwrap_or(0);
        let (num, den) = lin.tf_min(i_in, io);
        it.push(tf_head(o));
        it.push(tf_item("G(s)", &crate::linalg::clean_num(&num, &den), &den));
    }
    it.push(Item::P("Poles (eigenvalues of $\\mathbf{A}$):".into()));
    it.push(poles_table(&lin.poles()));
    it
}

/// The one system that all analysis tabs run. A tab's [`SystemPanel`] copies it when another tab
/// changed it, and publishes its own changes (selection, parameters) back here.
pub struct SharedModel {
    pub sel: SysSel,
    pub params: Params,
    pub design: Option<Design>,
    pub plant: Option<Arc<Plant>>,
    pub error: Option<String>,
    reg_version: u64,
    live_version: u64,
    /// increments whenever a tab changes the model (0 = not set yet)
    pub version: u64,
}

impl SharedModel {
    pub fn new() -> Self {
        SharedModel { sel: SysSel::Builtin("msd"), params: models::system("msd").unwrap().defaults(), design: None,
                      plant: None, error: None, reg_version: 0, live_version: 0, version: 0 }
    }
}

pub struct SystemPanel {
    pub id: &'static str,
    pub sel: SysSel,
    pub params: Params,
    pub plant: Option<Arc<Plant>>,
    pub error: Option<String>,
    /// increments every time a new plant is built
    pub generation: u64,
    reg_version: u64,
    live_version: u64,
    pub viewer_msg: Option<String>,
    /// working copy of a System Builder design (parameter sliders edit this)
    design: Option<Design>,
    /// version of the [`SharedModel`] this panel last copied or published
    model_version: u64,
    /// the mathematical model shown in the right pane, for plant `generation` .0
    math: (u64, Vec<Item>),
    /// the signal blocks of a Model Builder model, for plant `generation` .0 (F180)
    sig_blocks: (u64, Vec<String>),
}

impl SystemPanel {
    pub fn new(id: &'static str, key: &'static str) -> Self {
        let sd = models::system(key).unwrap();
        SystemPanel { id, sel: SysSel::Builtin(key), params: sd.defaults(), plant: None, error: None,
                      generation: 0, reg_version: 0, live_version: 0, viewer_msg: None, design: None, model_version: 0,
                      math: (u64::MAX, vec![]), sig_blocks: (u64::MAX, vec![]) }
    }

    /// F180: under the SYSTEM card, for a Model Builder model with signal blocks, one line saying
    /// that the page leaves them out (`whole`: the whole diagram could be chosen instead).
    pub fn mechanics_note(&mut self, ui: &mut Ui, reg: &Registry, whole: bool) {
        let Some(p) = self.plant.clone() else { return };
        if self.sig_blocks.0 != self.generation {
            let names = match &self.sel {
                SysSel::Builder => reg.live_signals.clone(),
                SysSel::Custom(n) => crate::scape::load_file(&crate::scape::model_path(&reg.dir, n))
                    .map(|(_, d)| d.signal_block_names()).unwrap_or_default(),
                SysSel::Builtin(_) => vec![],
            };
            self.sig_blocks = (self.generation, names);
        }
        let names = &self.sig_blocks.1;
        // the KinetusLab diagram's picture says it (`super::pick::Pick::picture`)
        if self.sel == SysSel::Builder || names.is_empty() || p.inputs.is_empty() {
            return;
        }
        let list = if names.len() > 4 { format!("{}, …", names[..4].join(", ")) } else { names.join(", ") };
        let include = if whole { " Choose Whole diagram above to include them." } else { "" };
        ui.label(RichText::new(format!("Plant only: the other blocks ({list}) are left out.{include}")).small().color(pal().warn));
    }

    /// The System Builder design behind the current system, if it came from the builder.
    pub fn design(&self) -> Option<&Design> {
        if matches!(self.sel, SysSel::Builtin(_)) { None } else { self.design.as_ref() }
    }

    /// Take over the shared model (another tab changed it).
    fn pull(&mut self, m: &SharedModel) {
        self.sel = m.sel.clone();
        self.params = m.params.clone();
        self.design = m.design.clone();
        self.plant = m.plant.clone();
        self.error = m.error.clone();
        self.reg_version = m.reg_version;
        self.live_version = m.live_version;
        self.model_version = m.version;
        self.generation += 1;
    }

    /// Make this panel's system the one all tabs run.
    pub fn push(&mut self, m: &mut SharedModel) {
        m.sel = self.sel.clone();
        m.params = self.params.clone();
        m.design = self.design.clone();
        m.plant = self.plant.clone();
        m.error = self.error.clone();
        m.reg_version = self.reg_version;
        m.live_version = self.live_version;
        m.version += 1;
        self.model_version = m.version;
    }

    pub fn select(&mut self, sel: SysSel, reg: &Registry) {
        match &sel {
            SysSel::Builtin(k) => self.params = models::system(k).unwrap().defaults(),
            SysSel::Custom(n) => self.design = reg.get(n).and_then(|e| e.design.clone()),
            SysSel::Builder => {
                self.design = None;
                self.live_version = reg.live_version;
            }
        }
        self.sel = sel;
        self.rebuild(reg);
    }

    pub fn rebuild(&mut self, reg: &Registry) {
        let res = match &self.sel {
            SysSel::Builtin(k) => Plant::from_system(models::system(k).unwrap(), &self.params),
            SysSel::Custom(n) => match (reg.get(n), &self.design) {
                (Some(e), Some(d)) => Plant::new(&d.to_mjcf(&e.name), &e.name, Some(d.theory()), None, d.default_output().as_deref()),
                (Some(e), None) => Plant::new(&e.xml, &e.name, None, e.base_dir.clone(), None),
                (None, _) => Err(format!("custom model '{n}' no longer exists")),
            },
            SysSel::Builder => match &reg.live {
                Some((n, xml)) => Plant::new(xml, n, None, None, None),
                None => Err("KinetusLab has no valid model yet".into()),
            },
        };
        match res {
            Ok(p) => {
                self.plant = Some(Arc::new(p));
                self.error = None;
                self.generation += 1;
            }
            Err(e) => self.error = Some(e),
        }
    }

    /// Returns true when the plant changed (built here or taken from another tab).
    pub fn ui(&mut self, ui: &mut Ui, reg: &Registry, model: &mut SharedModel) -> bool {
        let gen_start = self.generation;
        self.sync(reg, model);
        let err0 = self.error.clone();
        let rebuilt = self.panel_ui(ui, reg);
        if rebuilt || self.error != err0 {
            self.push(model);
        }
        self.generation != gen_start
    }

    /// Keep up with the shared model and the registry without drawing the card (pages that show
    /// the card only some of the time call this every frame). Returns true when the plant changed.
    pub fn sync(&mut self, reg: &Registry, model: &mut SharedModel) -> bool {
        let gen_start = self.generation;
        if model.version != 0 && model.version != self.model_version {
            self.pull(model);
        }
        let (err0, gen0) = (self.error.clone(), self.generation);
        self.background(reg);
        if self.generation != gen0 || self.error != err0 || (model.version == 0 && self.plant.is_some()) {
            self.push(model);
        }
        self.generation != gen_start
    }

    fn background(&mut self, reg: &Registry) {
        if self.plant.is_none() && self.error.is_none() {
            self.rebuild(reg);
        }
        if reg.version != self.reg_version {
            self.reg_version = reg.version;
            if let SysSel::Custom(n) = self.sel.clone() {
                if reg.get(&n).is_some() { self.select(SysSel::Custom(n), reg) } else { self.select(SysSel::Builtin("msd"), reg) }
            }
        }
        // follow the Model Builder: rebuild whenever its model changed
        if self.sel == SysSel::Builder && reg.live_version != self.live_version {
            self.select(SysSel::Builder, reg);
        }
    }

    /// Show the system's mathematical model (rebuilt when the plant changes).
    /// WP3: the other pages point to the ∑ section, which lives on the Linearisation page.
    pub fn math_link(&mut self, ui: &mut Ui) {
        if self.plant.is_none() {
            return;
        }
        math_link_row(ui);
    }

    pub fn math_ui(&mut self, ui: &mut Ui) {
        if self.math.0 != self.generation {
            self.math = (self.generation, self.plant.as_deref().map(math_model_items).unwrap_or_default());
        }
        if self.math.1.is_empty() {
            return;
        }
        // open the first time a system is shown in this session, collapsed afterwards (the results
        // box above it is what a page is for; the derivation is one click away)
        let name = self.plant.as_ref().map(|p| p.name.clone()).unwrap_or_default();
        let first = MATH_SEEN.with(|m| m.borrow_mut().insert(name.clone()));
        let id = ui.make_persistent_id((self.id, "math", &name));
        let mut state = egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, first);
        if first {
            state.set_open(true);
        }
        let open = state.is_open();
        let title = RichText::new(if open { "∑  Mathematical model".to_string() }
                                  else { "∑  Mathematical model (hand derivation: click to open)".to_string() })
            .size(15.0).strong().color(pal().heading);
        state.show_header(ui, |ui| {
            if ui.add(egui::Label::new(title).sense(egui::Sense::click())).clicked() {
                let mut s = egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, open);
                s.toggle(ui);
                s.store(ui.ctx());
            }
        }).body(|ui| {
            show_info(ui, &self.math.1, &format!("{}_math", self.id));
        });
    }

    /// The SYSTEM card: first in the left column of every page (F105), and the one place that says
    /// which model the pages run (F211): its name (wrapped, never clipped) and, for a model followed
    /// from the Model Builder, "↩ Back", the Linked line and the lab task. Its body (parameters)
    /// folds; the open state is shared by the pages. The plant block in a page's diagram opens it.
    fn panel_ui(&mut self, ui: &mut Ui, reg: &Registry) -> bool {
        let gen0 = self.generation;
        let accent = pal().heading;
        let fill = super::theme::card_fill(ui.visuals());
        let linked = self.sel == SysSel::Builder;
        let name = match (&self.sel, &reg.live) {
            (SysSel::Builder, Some((n, _))) => format!("⚙ {n}"),
            (SysSel::Builder, None) => "⚙ KinetusLab (no valid model yet)".into(),
            (SysSel::Custom(n), _) => n.clone(),
            _ => sel_label(&self.sel, reg),
        };
        egui::Frame::new().fill(fill).stroke(egui::Stroke::new(2.0, accent)).corner_radius(8.0)
            .inner_margin(egui::Margin::symmetric(9, 5)).show(ui, |ui| {
            ui.set_width(ui.available_width());
            // the hints on the card fill at 4.5 : 1 at least (F273)
            let (cw, ct) = (super::theme::card_weak(ui.visuals()), super::theme::card_text(ui.visuals()));
            ui.visuals_mut().weak_text_color = Some(cw);
            if ct != ui.visuals().text_color() {
                ui.visuals_mut().override_text_color = Some(ct);
            }
            let mut state = egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), system_card_id(), true);
            let head = ui.horizontal(|ui| {
                state.show_toggle_button(ui, egui::collapsing_header::paint_default_icon);
                let what = match &self.sel {
                    SysSel::Builder => "SYSTEM · the KinetusLab diagram",
                    SysSel::Custom(_) => "SYSTEM · a saved model",
                    SysSel::Builtin(_) => "SYSTEM · a built-in system",
                };
                if ui.add(egui::Label::new(RichText::new(what).size(14.0).strong().color(accent)).sense(egui::Sense::click()))
                    .on_hover_text("The same model on every page: the KinetusLab diagram, or a built-in system \
                                    picked below. Click to show or hide its settings.").clicked() {
                    state.toggle(ui);
                }
            });
            ui.add(egui::Label::new(RichText::new(&name).size(16.0).strong().color(accent)).wrap());
            if linked {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("Follows every edit in KinetusLab").small().weak())
                        .on_hover_text("The strip at the top of this window says what the pages analyse: the whole diagram with its \
                                        controller, or the plant only, and from which input to which output.");
                });
                if let Some(s) = builtin_combo(ui, "card", "Analyse a built-in system instead", &self.sel, reg) {
                    CARD_PICK.with(|p| *p.borrow_mut() = Some(s));
                }
                if let Some(c) = builder_card() {
                    if card_strip(ui, &c, &name) {
                        LINK_ACT.with(|a| a.set((a.get().0, true)));
                    }
                }
            } else {
                // a built-in system or a saved model: the way back to the diagram, or another one
                ui.horizontal_wrapped(|ui| {
                    if let Some((n, _)) = &reg.live {
                        if ui.button(RichText::new(format!("↩ Back to the KinetusLab diagram ({})", clip_chars(n, 24))).strong())
                            .on_hover_text("Analyse the model in KinetusLab again (an edit there does it too)").clicked() {
                            LINK_ACT.with(|a| a.set((true, a.get().1)));
                        }
                    }
                    if let Some(s) = builtin_combo(ui, "card", "Another system", &self.sel, reg) {
                        CARD_PICK.with(|p| *p.borrow_mut() = Some(s));
                    }
                });
            }
            state.show_body_indented(&head.response, ui, |ui| self.panel_body(ui, reg));
        });
        self.generation != gen0
    }

    fn panel_body(&mut self, ui: &mut Ui, reg: &Registry) {
        match &self.sel {
            SysSel::Builtin(k) => {
                let sd = models::system(k).unwrap();
                ui.label(RichText::new(sd.description).small().weak());
                let mut changed = false;
                for p in &sd.params {
                    let v = self.params.get_mut(p.key).unwrap();
                    if p.integer {
                        ui.label(p.label);
                        changed |= ui.add(egui::Slider::new(v, p.lo..=p.hi).step_by(1.0).max_decimals(0)).changed();
                        continue;
                    }
                    ui.label(format!("{}  [{}]", p.label, p.unit));
                    let log = p.lo > 0.0 && p.hi / p.lo >= 50.0;
                    let r = ui.add(egui::Slider::new(v, p.lo..=p.hi).logarithmic(log).max_decimals(4));
                    changed |= r.changed();
                }
                if changed {
                    self.rebuild(reg);
                }
            }
            SysSel::Builder => {
                ui.label(RichText::new("Edit its blocks in KinetusLab: every page updates.").small().weak());
            }
            SysSel::Custom(_) if self.design.is_some() => {
                ui.label(RichText::new("Built with KinetusLab. The sliders change this tab's copy; \
                                        edit the parts in KinetusLab.").small().weak());
                if design_sliders(ui, self.design.as_mut().unwrap()) {
                    self.rebuild(reg);
                }
            }
            SysSel::Custom(_) => {
                ui.label(RichText::new("Custom MJCF model (edit it in the Model Editor window).").small().weak());
            }
        }
        if let Some(e) = &self.error {
            ui.colored_label(pal().bad, format!("Model error: {e}"));
        }
        ui.horizontal(|ui| {
            if let SysSel::Builtin(k) = self.sel {
                if ui.button("Reset parameters").clicked() {
                    self.params = models::system(k).unwrap().defaults();
                    self.rebuild(reg);
                }
            }
            if ui.button("Open in MuJoCo viewer").on_hover_text("Launch MuJoCo's interactive simulate.exe with this model").clicked() {
                if let Some(p) = &self.plant {
                    self.viewer_msg = launch_external_viewer(&p.xml, p.base_dir.as_deref()).err();
                }
            }
        });
        if let Some(m) = &self.viewer_msg {
            ui.colored_label(pal().bad, m);
        }
    }
}

fn system_card_id() -> egui::Id {
    egui::Id::new("system_card")
}

/// Call every frame with whether the plant block of a page's diagram is selected: selecting it
/// opens the SYSTEM card (once; the user may close it again), and the right pane says where it is.
pub fn plant_block_selected(ui: &mut Ui, selected: bool) {
    let id = egui::Id::new("plant_block_was_selected");
    let was = ui.ctx().data(|d| d.get_temp::<bool>(id)).unwrap_or(false);
    if selected && !was {
        open_system_card(ui.ctx());
    }
    ui.ctx().data_mut(|d| d.insert_temp(id, selected));
    if selected {
        ui.label(RichText::new("The plant's settings are in the SYSTEM card, first in the left column.").small().weak());
    }
}

/// Open the SYSTEM card in the left column (clicking the plant block in a diagram does this).
pub fn open_system_card(ctx: &egui::Context) {
    let mut s = egui::collapsing_header::CollapsingState::load_with_default_open(ctx, system_card_id(), true);
    s.set_open(true);
    s.store(ctx);
}

/// Parameter sliders for every part of a builder design. Returns true when something changed.
pub fn design_sliders(ui: &mut Ui, d: &mut Design) -> bool {
    let mut changed = false;
    let mut slider = |ui: &mut Ui, label: String, v: &mut f64, lo: f64, hi: f64, log: bool| {
        ui.label(label);
        changed |= ui.add(egui::Slider::new(v, lo..=hi).logarithmic(log).max_decimals(4)).changed();
    };
    for p in &mut d.parts {
        let n = p.name.clone();
        match &mut p.kind {
            Kind::Mass { m, .. } => slider(ui, format!("{n}: mass  [kg]"), m, 0.01, 50.0, true),
            Kind::Spring { k, .. } => slider(ui, format!("{n}: stiffness  [N/m]"), k, 0.0, 2000.0, true),
            Kind::Damper { c, .. } => slider(ui, format!("{n}: damping  [N·s/m]"), c, 0.0, 200.0, true),
            Kind::Pendulum { m, l, c, k, .. } => {
                slider(ui, format!("{n}: bob mass  [kg]"), m, 0.01, 20.0, true);
                slider(ui, format!("{n}: length  [m]"), l, 0.05, 2.0, false);
                slider(ui, format!("{n}: hinge damping  [N·m·s]"), c, 0.0, 10.0, false);
                slider(ui, format!("{n}: torsional spring  [N·m/rad]"), k, 0.0, 100.0, false);
            }
            Kind::Rotor { j, r, b, k, .. } => {
                slider(ui, format!("{n}: arm inertia  [kg·m²]"), j, 0.0005, 1.0, true);
                slider(ui, format!("{n}: arm length  [m]"), r, 0.05, 1.5, false);
                slider(ui, format!("{n}: arm friction  [N·m·s]"), b, 0.0, 2.0, false);
                slider(ui, format!("{n}: torsional spring  [N·m/rad]"), k, 0.0, 50.0, false);
            }
            _ => {}
        }
    }
    changed
}

// ---------------------------------------------------------------------------
// Input/output selection
// ---------------------------------------------------------------------------

#[derive(Default, Clone)]
pub struct IoSelect {
    pub i_in: usize,
    pub i_out: usize,
    names: (Vec<String>, Vec<String>),
    /// chosen by the user: kept by name when the model changes
    picked: bool,
}

impl IoSelect {
    pub fn sync(&mut self, p: &Plant) {
        let names = (p.inputs.clone(), p.output_names());
        if names != self.names {
            let find = |list: &[String], old: Option<&String>| old.and_then(|o| list.iter().position(|n| n == o));
            let kept = (find(&names.0, self.names.0.get(self.i_in)), find(&names.1, self.names.1.get(self.i_out)));
            match kept {
                (Some(i), Some(o)) if self.picked => (self.i_in, self.i_out) = (i, o),
                _ => (self.i_in, self.i_out, self.picked) = (p.default_input, p.default_output, false),
            }
            self.names = names;
        }
        self.i_in = self.i_in.min(p.nu().saturating_sub(1));
        self.i_out = self.i_out.min(p.outputs.len().saturating_sub(1));
    }

    pub fn names(&self) -> (Vec<String>, Vec<String>) {
        self.names.clone()
    }

    pub fn out_name(&self) -> Option<&str> {
        self.names.1.get(self.i_out).map(String::as_str)
    }

    pub fn find_out(&self, name: &str) -> Option<usize> {
        self.names.1.iter().position(|n| n == name)
    }

    /// The user's choice.
    pub fn choose(&mut self, i_in: usize, i_out: usize) {
        self.picked |= (i_in, i_out) != (self.i_in, self.i_out);
        (self.i_in, self.i_out) = (i_in, i_out);
    }

    /// A page takes over the window's choice (`super::pick::Pick`); true when it changed.
    pub fn take(&mut self, from: &IoSelect) -> bool {
        let new = (self.i_in, self.i_out) != (from.i_in, from.i_out) || self.names != from.names;
        if new {
            *self = from.clone();
        }
        new
    }
}

// ---------------------------------------------------------------------------
// Joint initial conditions / operating point
// ---------------------------------------------------------------------------

#[derive(Default)]
pub struct StateTable {
    pub names: Vec<String>,
    pub q: Vec<f64>,
    pub v: Vec<f64>,
    /// the values came from the KinetusLab diagram's joints (said under the table)
    pub from_diagram: bool,
    /// the diagram's start values taken last
    taken: Vec<(String, f64, f64)>,
}

impl StateTable {
    pub fn sync(&mut self, p: &Plant) {
        let names: Vec<String> = p.joints.iter().map(|j| j.name.clone()).collect();
        if names != self.names {
            self.q = vec![0.0; names.len()];
            self.v = vec![0.0; names.len()];
            self.names = names;
        }
    }

    /// For the KinetusLab diagram's model (`builder`): start at its joints' initial positions and speeds,
    /// as ▶ Run does (Dyad review M1: an upright pendulum was linearised hanging). Call when the plant changes.
    pub fn seed_from_builder(&mut self, p: &Plant, reg: &Registry, builder: bool) {
        (self.from_diagram, self.taken) = (false, vec![]);
        if builder {
            self.seed_if_new(p, reg);
        }
    }

    /// The same when a page shows the plant of the diagram again: what was typed on it stays, unless the
    /// diagram starts elsewhere now.
    pub fn seed_if_new(&mut self, p: &Plant, reg: &Registry) {
        let (Some(d), Some((name, _))) = (&reg.live_diagram, &reg.live) else { return };
        let Ok(ph) = d.physics(name) else { return };
        let start: Vec<(String, f64, f64)> = ph.joints.iter().map(|(_, jn, q0, v0)| (jn.clone(), *q0, *v0)).collect();
        if start == self.taken {
            return;
        }
        (self.from_diagram, self.taken) = (false, start);
        self.sync(p);
        for (_, jn, q0, v0) in &ph.joints {
            if let Some(i) = self.names.iter().position(|n| n == jn) {
                self.q[i] = *q0;
                self.v[i] = *v0;
                self.from_diagram |= *q0 != 0.0 || *v0 != 0.0;
            }
        }
    }

    pub fn ui(&mut self, ui: &mut Ui, id: &str, title: &str) -> bool {
        let mut changed = false;
        ui.heading(title);
        egui::Grid::new((id, "ic")).striped(true).num_columns(3).show(ui, |ui| {
            ui.strong("Joint");
            ui.strong("q₀ (offset)");
            ui.strong("q̇₀");
            ui.end_row();
            for i in 0..self.names.len() {
                ui.label(&self.names[i]);
                changed |= ui.add(egui::DragValue::new(&mut self.q[i]).speed(0.01).max_decimals(4)).changed();
                changed |= ui.add(egui::DragValue::new(&mut self.v[i]).speed(0.01).max_decimals(4)).changed();
                ui.end_row();
            }
        });
        ui.label(RichText::new("Hinge angles in rad, slides in m; velocities per second.").small().weak());
        if self.from_diagram {
            ui.label(RichText::new("Starts at the joints' initial positions and speeds in the KinetusLab diagram, as ▶ Run does.")
                .small().weak());
        }
        changed
    }
}

// ---------------------------------------------------------------------------
// Results panel
// ---------------------------------------------------------------------------

#[derive(Clone)]
pub struct Cell {
    pub text: String,
    pub color: Option<Color32>,
}

impl From<String> for Cell {
    fn from(text: String) -> Self { Cell { text, color: None } }
}
impl From<&str> for Cell {
    fn from(text: &str) -> Self { Cell { text: text.into(), color: None } }
}
pub fn colored(text: impl Into<String>, c: Color32) -> Cell {
    Cell { text: text.into(), color: Some(c) }
}

#[derive(Clone)]
pub enum Item {
    H(String),
    P(String),
    Note(String),
    Good(String),
    Bad(String),
    Warn(String),
    /// `numeric`: the cells after the first column are numbers: one font, right-aligned (F271)
    Table { header: Vec<String>, rows: Vec<Vec<Cell>>, row_header: bool, numeric: bool },
    /// a display equation in LaTeX math syntax
    Tex(String),
}

pub fn table(header: &[&str], rows: Vec<Vec<Cell>>) -> Item {
    Item::Table { header: header.iter().map(|s| s.to_string()).collect(), rows, row_header: false, numeric: false }
}

/// A [`table`] of numbers: the first column names the rows, the others are right-aligned in one
/// font, header included (F271).
pub fn num_table(header: &[&str], rows: Vec<Vec<Cell>>) -> Item {
    Item::Table { header: header.iter().map(|s| s.to_string()).collect(), rows, row_header: true, numeric: true }
}

pub fn matrix(m: &nalgebra::DMatrix<f64>, rows: &[String], cols: &[String]) -> Item {
    let mut header = vec![String::new()];
    header.extend(cols.iter().cloned());
    let rows = (0..m.nrows()).map(|i| {
        let mut r: Vec<Cell> = vec![rows.get(i).cloned().unwrap_or_default().into()];
        r.extend((0..m.ncols()).map(|j| Cell::from(fmt(m[(i, j)]))));
        r
    }).collect();
    Item::Table { header, rows, row_header: true, numeric: false }
}

/// The page's key results in a framed box at the top of the right pane, so they are visible
/// without scrolling (step metrics, poles and the stability verdict, or why the page cannot
/// measure). The full derivation and tables follow further down.
pub fn results_box(ui: &mut Ui, items: &[Item], id: &str) {
    if items.is_empty() {
        return;
    }
    let accent = pal().heading;
    egui::Frame::new().fill(ui.visuals().faint_bg_color).stroke(egui::Stroke::new(1.0, accent.gamma_multiply(0.6)))
        .corner_radius(6.0).inner_margin(egui::Margin::symmetric(8, 5)).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.label(RichText::new("Results").size(14.0).strong().color(accent));
        show_info(ui, items, id);
    });
    ui.add_space(4.0);
}

/// One line of key numbers for [`results_box`]: `label value · label value …` (None values skipped).
pub fn summary_line(pairs: &[(&str, Option<String>)]) -> Option<Item> {
    let parts: Vec<String> = pairs.iter().filter_map(|(l, v)| v.as_ref().map(|v| format!("{l} {v}"))).collect();
    if parts.is_empty() { None } else { Some(Item::P(parts.join("  ·  "))) }
}

/// The verdict on a measured step response `m` (window `window` s) and, from its linear model,
/// `lin` = `core::linear_step(..)`. Returns the verdict and the lines for the results box when the
/// measured metrics cannot be trusted (empty when the response has settled). `track_end`: the run ended
/// at the end of a track, so a longer simulation time cannot help.
pub fn step_verdict(m: &core::Metrics, lin: Option<&(core::Settle, Option<core::Metrics>, Option<f64>)>, window: f64,
                    track_end: bool, lin_name: &str) -> (core::Settle, Vec<Item>) {
    use core::Settle;
    let settle = match lin {
        Some((s @ (Settle::Unstable | Settle::Integrator), _, _)) => *s,
        _ => m.settle,
    };
    let mut it = vec![];
    match settle {
        Settle::Settled => {}
        Settle::Unstable => it.push(Item::Warn("No step metrics: the response grows without bound (unstable; MATLAB's \
                                                 stepinfo gives NaN).".into())),
        Settle::Integrator => it.push(Item::Warn("No step metrics: the output does not settle (an integrator, a pole at \
                                                   s = 0), so overshoot, rise and settling time do not apply.".into())),
        Settle::NotSettled => {
            let need = lin.and_then(|l| l.2).map(|t| format!(" (its slowest pole needs ≈ {} s)", fmt(t))).unwrap_or_default();
            it.push(Item::Warn(format!("Not settled in {} s{need}: overshoot and settling time cannot be measured yet. \
                                        {}", fmt(window),
                                       if track_end { "Use a smaller input: the track is too short for this one." }
                                       else { "Increase Simulation time." })));
            it.extend(linear_model_line(lin, lin_name));
        }
    }
    (settle, it)
}

/// "Linear model G(s): overshoot … · settling … · rise … · final value G(0)·u (as MATLAB
/// stepinfo(G))", from [`core::linear_step`]'s metrics; None without them.
pub fn linear_model_line(lin: Option<&(core::Settle, Option<core::Metrics>, Option<f64>)>, lin_name: &str) -> Option<Item> {
    let f = |v: Option<f64>| v.filter(|x| x.is_finite()).map(fmt);
    let ml = lin.and_then(|l| l.1.as_ref())?;
    match summary_line(&[("overshoot", f(ml.overshoot_pct).map(|v| format!("{v} %"))),
                         ("settling (2 %)", f(ml.settling_time).map(|v| format!("{v} s"))),
                         ("rise (10–90 %)", f(ml.rise_time).map(|v| format!("{v} s"))),
                         ("final value G(0)·u", f(ml.final_value))]) {
        Some(Item::P(s)) => Some(Item::P(format!("Linear model {lin_name}: {s} (as MATLAB stepinfo({}))",
                                                 lin_name.split('(').next().unwrap_or("G")))),
        _ => None,
    }
}

/// [`stability_summary`] for one input/output pair (F179): when the state model has a pole at
/// s = 0 that the pair's minimal G(s) (denominator `g_den`) does not have, and no other marginal
/// or unstable pole, the verdict is "STABLE (pair); the pole at s = 0 belongs to θ, which this
/// output does not see" (the state named from A's null vector, `a` and `names`).
pub fn pair_stability(poles: &[Complex64], g_den: Option<&[f64]>, a: Option<(&nalgebra::DMatrix<f64>, &[String])>, pair: &str,
                      what: &str) -> Vec<Item> {
    let mut v = stability_summary(poles, what);
    let tol = core::marginal_tol(poles);
    let at_zero = poles.iter().any(|z| z.norm() <= tol);
    let other = poles.iter().any(|z| z.re > tol || (z.re.abs() <= tol && z.norm() > tol));
    let Some(den) = g_den.filter(|_| at_zero && !other && !v.is_empty()) else { return v };
    let r = crate::linalg::roots(den);
    let scale = r.iter().map(|z| z.norm()).fold(1.0, f64::max);
    if r.iter().any(|z| z.norm() <= 1e-6 * scale) {
        return v; // the output sees the integrator
    }
    let mode = a.and_then(|(a, names)| null_state(a, names));
    let mode = mode.map(|m| format!("belongs to {m}")).unwrap_or_else(|| "is a mode".into());
    v[0] = Item::Good(format!("Stable ({pair}); the pole at s = 0 {mode}, which this output does not see"));
    v
}

/// The state the s = 0 mode of `a` belongs to (the largest entry of A's null vector): the cart
/// position of a cart-pole, the arm angle of a Furuta pendulum.
pub fn null_state(a: &nalgebra::DMatrix<f64>, names: &[String]) -> Option<String> {
    if a.nrows() == 0 || names.len() != a.nrows() {
        return None;
    }
    let svd = crate::linalg::svd(a.clone(), false, true);
    let vt = svd.v_t?;
    let k = svd.singular_values.iter().enumerate().min_by(|x, y| x.1.total_cmp(y.1))?.0;
    let row = vt.row(k);
    let i = (0..row.len()).max_by(|x, y| row[*x].abs().total_cmp(&row[*y].abs()))?;
    Some(names[i].clone())
}

/// The stability verdict and a compact pole list (`a ± jb (ζ, ωn)`, `p (τ)`) for [`results_box`].
pub fn stability_summary(poles: &[Complex64], what: &str) -> Vec<Item> {
    stability_summary_drift(poles, what, None)
}

/// [`stability_summary`] from A itself: a repeated pole on the imaginary axis without enough
/// eigenvectors (a Jordan block) makes it UNSTABLE, not marginally stable (review F1).
pub fn stability_summary_a(a: &nalgebra::DMatrix<f64>, what: &str) -> Vec<Item> {
    let poles = crate::linalg::eig(a);
    let mut v = stability_summary(&poles, what);
    if let (Some((l, m)), false) = (core::defective_marginal(a), v.is_empty()) {
        let at = if l.norm() < 1e-9 { "s = 0".to_string() } else { format!("s = ±j{}", fmt(l.im.abs())) };
        let mult = if m == 2 { "double" } else { "repeated" };
        v[0] = Item::Bad(format!("Unstable {what}: a {mult} pole at {at} with one eigenvector (a Jordan block), so the response grows like t"));
        if l.norm() < 1e-9 {
            for it in v.iter_mut().skip(1) {
                if let Item::P(s) = it {
                    *s = s.replace("0 (integrator), 0 (integrator)", "0, 0 (double: grows like t)");
                }
            }
        }
    }
    v
}

/// The verdict of a whole-diagram linear model (WP54, F312): imaginary-axis modes that no output
/// sees (PBH) do not decide it. When every marginal mode is hidden and nothing is unstable, the
/// verdict is "Stable … · hidden pole at s = 0 (block: no output sees it)", the pole listed as
/// "0 (hidden: block)". `owner`: the block (or "the mechanics") each state belongs to.
pub fn stability_summary_loop(g: &crate::lti::Lti, owner: &[String], what: &str) -> Vec<Item> {
    let poles = g.poles();
    if poles.is_empty() {
        return vec![];
    }
    let tol = core::marginal_tol(&poles);
    let modes = g.modes();
    let marginal: Vec<_> = modes.iter().filter(|m| m.pole.re.abs() <= tol && m.pole.im >= -tol).collect();
    let hidden: Vec<_> = marginal.iter().filter(|m| !m.observable).collect();
    let unstable = poles.iter().any(|z| z.re > tol);
    if hidden.is_empty() || hidden.len() < marginal.len() || unstable || core::defective_marginal(&g.a).is_some() {
        return stability_summary_a(&g.a, what);
    }
    // name each hidden mode by the state that carries most of its eigenvector
    let n = g.a.nrows();
    let who = |l: Complex64, nth: usize| -> String {
        let li = nalgebra::DMatrix::<Complex64>::from_fn(n, n, |i, j| {
            Complex64::new(if i == j { l.re } else { 0.0 }, if i == j { l.im } else { 0.0 }) - g.a[(i, j)]
        });
        let svd = crate::linalg::svd(li, false, true);
        let Some(vt) = svd.v_t else { return "a block".into() };
        // (a repeated hidden pole: the nth mode takes the nth smallest singular vector)
        let mut order: Vec<usize> = (0..svd.singular_values.len()).collect();
        order.sort_by(|p, q| svd.singular_values[*p].total_cmp(&svd.singular_values[*q]));
        let row = vt.row(order.get(nth).copied().unwrap_or(0));
        let i = (0..n).max_by(|p, q| row[*p].norm().total_cmp(&row[*q].norm())).unwrap_or(0);
        owner.get(i).cloned().unwrap_or_else(|| "a block".into())
    };
    let mut names: Vec<String> = hidden.iter().enumerate()
        .map(|(i, m)| who(m.pole, hidden[..i].iter().filter(|o| (o.pole - m.pole).norm() <= 10.0 * tol).count())).collect();
    names.dedup();
    let at = |l: Complex64| if l.norm() <= tol { "s = 0".to_string() } else { format!("s = ±j{}", fmt(l.im.abs())) };
    let mut v = stability_summary(&poles, what);
    let where_ = hidden.iter().map(|m| at(m.pole)).collect::<Vec<_>>();
    let one = where_.iter().all(|w| *w == where_[0]);
    v[0] = Item::Good(format!("Stable {what} · hidden pole{} at {} ({}: no output sees it)", if hidden.len() > 1 { "s" } else { "" },
                              if one { where_[0].clone() } else { where_.join(", ") }, names.join(", ")));
    let label = format!("0 (hidden: {})", names.join(", "));
    for it in v.iter_mut().skip(1) {
        if let Item::P(s) = it {
            *s = s.replace("0 (integrator)", &label);
        }
    }
    v
}

/// [`stability_summary`] of a loop whose only marginal pole is a drift mode at s = 0 the output
/// does not see: `drift` = (output, state). The verdict is then "STABLE … for output · drift mode
/// at s = 0 (state)" and the pole is listed as "0 (drift: state)" (WP41, F263).
pub fn stability_summary_drift(poles: &[Complex64], what: &str, drift: Option<(&str, &str)>) -> Vec<Item> {
    if poles.is_empty() {
        return vec![];
    }
    let tol = core::marginal_tol(poles);
    let verdict = if let Some((out, st)) = drift {
        Item::Good(format!("Stable {what} for {out} · drift mode at s = 0 ({st})"))
    } else if poles.iter().any(|z| z.re > tol) {
        Item::Bad(format!("Unstable {what}"))
    } else if poles.iter().any(|z| z.re.abs() <= tol) {
        Item::Warn(format!("Marginally stable {what}: a pole on the imaginary axis"))
    } else {
        Item::Good(format!("Stable {what}"))
    };
    let d = core::describe_poles(poles);
    let mut parts: Vec<String> = d.iter().take(6).map(|p| {
        if p.pair {
            format!("{} (ζ {}, ωn {} rad/s)", fmt_c(p.pole).replace("+ j", "± j"), fmt(p.zeta), fmt(p.wn))
        } else if p.pole.re.abs() <= tol {
            match drift {
                Some((_, st)) => format!("0 (drift: {st})"),
                None => "0 (integrator)".to_string(),
            }
        } else if p.stable {
            format!("{} (τ {} s)", fmt(p.pole.re), fmt(p.tau))
        } else {
            format!("{} (unstable)", fmt(p.pole.re))
        }
    }).collect();
    if d.len() > 6 {
        parts.push("…".into());
    }
    vec![verdict, Item::P(format!("Poles: {}", parts.join(",  ")))]
}

/// The one-line link to the ∑ Mathematical model on the Linearisation page.
pub fn math_link_row(ui: &mut Ui) {
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("∑").strong().color(pal().heading));
        ui.label(RichText::new("Mathematical model: the equations, x, A, B, C, D and G(s) are on the Linearisation page.").small());
        if ui.link("Open it").on_hover_text("Analysis ▸ ∂ Linearisation (Ctrl+3)").clicked() {
            GOTO_LINEAR.store(true, std::sync::atomic::Ordering::Relaxed);
        }
    });
}

/// set by [`SystemPanel::math_link`]: the Analysis window switches to the Linearisation page
pub static GOTO_LINEAR: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

pub fn poles_table(poles: &[Complex64]) -> Item {
    let rows = core::describe_poles(poles).into_iter().map(|p| {
        let label = if p.pair { fmt_c(p.pole).replace("+ j", "± j") } else { fmt_c(p.pole) };
        let tag = if p.stable { colored("stable", pal().ok) } else if p.marginal { colored("marginal", pal().warn) } else { colored("unstable", pal().bad) };
        vec![label.into(), fmt(p.wn).into(),
             if p.pair { fmt(p.zeta).into() } else { "–".into() },
             if p.pair { "–".into() } else { fmt(p.tau).into() }, tag]
    }).collect();
    table(&["pole $p$", r"$|p| = \omega_n$", r"$\zeta$", r"$\tau = -1/p$", ""], rows)
}

/// Transfer function `lhs = num(s)/den(s)` as a LaTeX display equation.
pub fn tf_item(lhs: &str, num: &[f64], den: &[f64]) -> Item {
    Item::Tex(tex::tf(lhs, num, den))
}

/// `name = [matrix]` as a LaTeX display equation.
pub fn matrix_tex(name: &str, m: &nalgebra::DMatrix<f64>) -> Item {
    Item::Tex(format!("{name} = {}", tex::matrix(m)))
}

pub fn show_info(ui: &mut Ui, items: &[Item], id: &str) {
    // text wraps at the width the column had before a wide equation or table stretched it (review:
    // notes after G(s) lost their last words at the right edge)
    let wrap_w = ui.available_width();
    let text = |ui: &mut Ui, s: &str, size: f32, c: egui::Color32, strong: bool| {
        ui.allocate_ui_with_layout(vec2(wrap_w, 0.0), egui::Layout::top_down(egui::Align::Min), |ui| {
            ui.set_max_width(wrap_w);
            tex::rich(ui, s, size, c, strong);
        });
    };
    for (k, it) in items.iter().enumerate() {
        match it {
            Item::H(s) => {
                ui.add_space(4.0);
                text(ui, s, 15.0, pal().heading, true);
            }
            Item::P(s) => { text(ui, s, 14.0, ui.visuals().text_color(), false); }
            Item::Note(s) => { text(ui, s, 12.0, ui.visuals().weak_text_color(), false); }
            Item::Good(s) => { text(ui, s, 14.0, pal().ok, true); }
            Item::Bad(s) => { text(ui, s, 14.0, pal().bad, true); }
            Item::Warn(s) => { text(ui, s, 14.0, pal().warn, true); }
            Item::Tex(s) => {
                ui.add_space(2.0);
                tex::display(ui, s, 17.0);
                ui.add_space(2.0);
            }
            Item::Table { header, rows, row_header, numeric } => {
                // the columns share the pane's width and their text wraps, so a wide table does not
                // push the pane into sideways scrolling (F271)
                let n = header.len().max(1) as f32;
                let colw = ((ui.available_width() - 12.0 * (n - 1.0)) / n).max(90.0);
                // a numeric table is all monospace: right-align by padding each column to its widest
                // text (and the names on the left)
                let width = |j: usize| -> usize {
                    rows.iter().filter_map(|r| r.get(j)).map(|c| c.text.chars().count())
                        .chain(header.get(j).map(|h| h.chars().count())).max().unwrap_or(0)
                };
                let pad = |j: usize, s: &str| -> String {
                    let w = width(j);
                    let n = s.chars().count();
                    if j == 0 { format!("{s}{}", " ".repeat(w.saturating_sub(n))) } else { format!("{}{s}", " ".repeat(w.saturating_sub(n))) }
                };
                let right = |ui: &mut Ui, t: RichText| {
                    ui.add(egui::Label::new(t).extend());
                };
                egui::Grid::new((id, "tbl", k)).striped(true).num_columns(header.len()).spacing([12.0, 2.0])
                    .max_col_width(if *numeric { f32::INFINITY } else { colw }).show(ui, |ui| {
                    for (j, h) in header.iter().enumerate() {
                        if h.contains('$') {
                            tex::rich_line(ui, h, 14.0, ui.visuals().strong_text_color(), true);
                        } else if *numeric {
                            right(ui, RichText::new(pad(j, h)).strong().monospace());
                        } else {
                            ui.add(egui::Label::new(RichText::new(h).strong()).wrap());
                        }
                    }
                    ui.end_row();
                    for r in rows {
                        for (j, c) in r.iter().enumerate() {
                            if c.text.contains('$') {
                                tex::rich_line(ui, &c.text, 14.0, c.color.unwrap_or(ui.visuals().text_color()), false);
                                continue;
                            }
                            let mut t = RichText::new(if *numeric { pad(j, &c.text) } else { c.text.clone() });
                            if j > 0 || !row_header { t = t.monospace(); } else { t = t.strong(); }
                            if *numeric && j == 0 { t = t.monospace(); }
                            if let Some(col) = c.color { t = t.color(col).strong(); }
                            if *numeric {
                                right(ui, t);
                            } else {
                                ui.add(egui::Label::new(t).wrap());
                            }
                        }
                        ui.end_row();
                    }
                });
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Plot helpers
// ---------------------------------------------------------------------------

/// Line points, decimated to at most ~4000 points for drawing.
pub fn pts(x: &[f64], y: &[f64]) -> PlotPoints<'static> {
    let n = x.len().min(y.len());
    let step = (n / 4000).max(1);
    PlotPoints::from((0..n).step_by(step).map(|i| [x[i], y[i]]).collect::<Vec<_>>())
}

// ---- Plot axes: every axis gets readable numbers ------------------------------------------

/// A DragValue that shows "−" (U+2212) for a negative value and reads it back (F272).
pub fn signed_drag(v: &mut f64) -> egui::DragValue<'_> {
    egui::DragValue::new(v)
        .custom_formatter(|x, dec| {
            let s = egui::emath::format_with_decimals_in_range(x, dec);
            if s.trim_start_matches('-').chars().all(|c| c == '0' || c == '.') { s.trim_start_matches('-').to_string() } else { s.replacen('-', "−", 1) }
        })
        .custom_parser(|s| s.trim().replace('−', "-").parse::<f64>().ok())
}

/// Width reserved for the y tick labels, so stacked plots share one left edge.
pub const Y_AXIS_W: f32 = 58.0;

/// The smallest 1-2-5 × 10^k step that is ≥ `min`.
pub fn nice_step(min: f64) -> f64 {
    if !(min.is_finite() && min > 0.0) {
        return 1.0;
    }
    let p = 10f64.powf(min.log10().floor());
    [1.0, 2.0, 5.0, 10.0].iter().map(|m| m * p).find(|s| *s >= min * (1.0 - 1e-9)).unwrap_or(10.0 * p)
}

/// Grid marks with a labelled (major) line at least `px` points apart: a 1-2-5 step, so a short
/// panel still gets 3–5 numbers instead of egui's power-of-ten steps (which often leave two).
fn nice_marks(input: GridInput, px: f64, family: &[f64]) -> Vec<GridMark> {
    nice_marks_hit(input, px, family, &[])
}

/// Is `v` a whole multiple of `step`?
fn on_step(v: f64, step: f64) -> bool {
    ((v / step).round() * step - v).abs() <= 1e-9 * step.max(v.abs())
}

/// As `nice_marks`, but among the steps up to 3× the smallest readable one, prefer the first that
/// puts a labelled tick on every value of `hit` (the data's extremes: a 0…5 N step is labelled
/// 0, 2.5, 5 rather than 0, 2, 4).
fn nice_marks_hit(input: GridInput, px: f64, family: &[f64], hit: &[f64]) -> Vec<GridMark> {
    let per_px = input.base_step_size / 8.0; // egui passes 8 px worth of plot units
    if !(per_px.is_finite() && per_px > 0.0) {
        return vec![];
    }
    let want = per_px * px;
    let first = family.iter().copied().find(|s| *s >= want).unwrap_or_else(|| nice_step(want));
    let major = if hit.is_empty() || !family.is_empty() {
        first
    } else {
        let p = 10f64.powf(want.log10().floor());
        [1.0, 2.0, 2.5, 5.0, 10.0, 20.0, 25.0, 50.0].iter().map(|m| m * p)
            .filter(|st| *st >= want * (1.0 - 1e-9) && *st <= 3.0 * first)
            .find(|st| hit.iter().all(|v| on_step(*v, *st)))
            .unwrap_or(first)
    };
    let mant = major / 10f64.powf(major.log10().floor());
    let minor = if (mant - 2.0).abs() < 1e-6 || (mant - 2.5).abs() < 1e-6 { major / 4.0 }
                else if (mant - 1.0).abs() < 1e-6 || (mant - 5.0).abs() < 1e-6 { major / 5.0 }
                else { major / 3.0 };
    let (lo, hi) = input.bounds;
    let mut out = vec![];
    for (step, keep_major) in [(major, true), (minor, false)] {
        // (a step lost in the rounding of the values, on a curve that is flat but for noise: k + 1 would
        // be k, for ever)
        if (hi - lo) / step > 2000.0 || step < 1e-12 * lo.abs().max(hi.abs()) {
            continue;
        }
        let mut k = (lo / step).ceil();
        while k * step <= hi {
            let v = k * step;
            let on_major = ((v / major).round() * major - v).abs() < 1e-6 * major;
            if keep_major || !on_major {
                out.push(GridMark { value: if v.abs() < 1e-12 * major { 0.0 } else { v }, step_size: step });
            }
            k += 1.0;
        }
    }
    out.sort_by(|a, b| a.value.total_cmp(&b.value));
    out
}

/// Tick label with as many decimals as the step needs (0.5 → "0.5", not egui's "1"), "−" for a
/// negative value; on an axis whose step is below 10⁻³ or whose values reach 10⁶ every label
/// carries the axis's common exponent ("2×10⁻⁵", "3.45×10³⁶"; F214), never 37 digits or "0.00001".
pub fn tick_fmt(mark: GridMark, r: &std::ops::RangeInclusive<f64>) -> String {
    tick_label(mark.value, mark.step_size, *r.start(), *r.end())
}

fn tick_label(value: f64, st: f64, lo: f64, hi: f64) -> String {
    let v = if value.abs() < 1e-12 * st.max(1e-300) { 0.0 } else { value };
    let top = lo.abs().max(hi.abs()).max(v.abs());
    let minus = |s: String| if let Some(r) = s.strip_prefix('-') { format!("−{r}") } else { s };
    if st > 0.0 && (st < 1e-3 || top >= 1e6) {
        if v == 0.0 {
            return "0".into();
        }
        let e = top.log10().floor() as i32;
        let (m, ms) = (v / 10f64.powi(e), st / 10f64.powi(e));
        let d = (0..9).find(|d| on_step(ms * 10f64.powi(*d), 1.0)).unwrap_or(4) as usize;
        let m = format!("{m:.d$}");
        // F270: the common factor once per axis, on its last (top or right) non-zero tick, as
        // MATLAB writes it once at the axis end; the other ticks show the mantissa only
        let next = v + st;
        let last = next > hi + 1e-9 * st || (next.abs() < 1e-9 * st && next + st > hi + 1e-9 * st);
        return if last { minus(format!("{m}×10{}", core::superscript(e))) } else { minus(m) };
    }
    let d = (0..9).find(|d| on_step(st * 10f64.powi(*d), 1.0)).unwrap_or(9) as usize;
    minus(format!("{v:.d$}"))
}

/// Degree tick label for phase axes.
pub fn deg_fmt(mark: GridMark, r: &std::ops::RangeInclusive<f64>) -> String {
    format!("{}°", tick_fmt(mark, r))
}

/// The axes every plot in the app uses.
pub trait PlotAxes: Sized {
    /// 1-2-5 ticks on both axes with readable labels, and the fixed left edge (call before the
    /// axis labels, which this resets).
    fn axes(self) -> Self;
    /// The same on the y axis only (for log-frequency x axes).
    fn axes_y(self) -> Self;
    /// Phase in degrees: ticks at 15/30/45/90/180°.
    fn phase_axis(self) -> Self;
    /// x ticks that land on the values `hit` when a readable step allows it (a Scope's stop
    /// time, F267; call after `axes`).
    fn x_ticks_hit(self, hit: &[f64]) -> Self;
    /// A constant signal gets a ±10 % (±1 when it is 0) band instead of a collapsed axis, and the
    /// y ticks land on the data's extremes when a readable step allows it (call after `axes`).
    fn pad_flat(self, ys: &[&[f64]]) -> Self;
    /// A Bode plot: a curve flat to 0.01 dB (or degrees) is drawn in a band of ±1, not in its noise.
    fn pad_bode(self, y: &[f64]) -> Self;
}

const LIN: [f64; 0] = [];
/// Labelled y ticks at least this far apart [points]: one text line plus a gap.
const Y_TICK_PX: f64 = 19.0;

/// egui hides y labels closer than 20 points and fades them up to 30: show them from 14 to 19
/// (it also skips a label taller than the spacing, ~18 points for the body font)
/// (call before `y_axis_label`, which this resets).
/// The y label of a plot `h` points high: a long signal name loses its middle, so the labels of stacked plots
/// do not run into each other. `tail` (the unit) always stays.
pub fn y_name(name: &str, tail: &str, h: f32) -> String {
    let (chars, room) = (name.chars().collect::<Vec<_>>(), (h / 7.0) as usize);
    let keep = room.saturating_sub(tail.chars().count()).max(7);
    if chars.len() <= keep {
        return format!("{name}{tail}");
    }
    let end = (keep - 1) / 2;
    let start = keep - 1 - end;
    format!("{}…{}{tail}", chars[..start].iter().collect::<String>(), chars[chars.len() - end..].iter().collect::<String>())
}

#[test]
fn a_long_name_fits_its_plot() {
    assert_eq!(y_name("Scope.x", " [m]", 90.0), "Scope.x [m]");
    let s = y_name("Pendulum on a cart.angle of the pole", " [rad]", 91.0);
    assert_eq!(s, "Pen…ole [rad]");
    assert_eq!(s.chars().count(), 13);
}

fn y_hints(p: Plot<'_>) -> Plot<'_> {
    p.custom_y_axes(vec![egui_plot::AxisHints::new_y().label_spacing(egui::Rangef::new(14.0, 19.0))])
}
const DEG: [f64; 8] = [5.0, 10.0, 15.0, 30.0, 45.0, 90.0, 180.0, 360.0];

impl PlotAxes for Plot<'_> {
    fn axes(self) -> Self {
        // egui hides x labels closer than 60 points (fading up to 80): numbers are rarely that wide
        self.axes_y().custom_x_axes(vec![egui_plot::AxisHints::new_x().label_spacing(egui::Rangef::new(42.0, 52.0))])
            .x_grid_spacer(|i| nice_marks(i, 55.0, &LIN)).x_axis_formatter(tick_fmt)
    }
    fn axes_y(self) -> Self {
        y_hints(self).y_grid_spacer(|i| nice_marks(i, Y_TICK_PX, &LIN)).y_axis_formatter(tick_fmt).y_axis_min_width(Y_AXIS_W)
    }
    fn x_ticks_hit(self, hit: &[f64]) -> Self {
        let hit: Vec<f64> = hit.iter().copied().filter(|v| v.is_finite() && *v != 0.0).collect();
        self.x_grid_spacer(move |i| nice_marks_hit(i, 55.0, &LIN, &hit))
    }
    fn phase_axis(self) -> Self {
        y_hints(self).y_grid_spacer(|i| nice_marks(i, Y_TICK_PX, &DEG)).y_axis_formatter(deg_fmt).y_axis_min_width(Y_AXIS_W)
    }
    fn pad_bode(self, y: &[f64]) -> Self {
        let (lo, hi) = y.iter().filter(|v| v.is_finite()).fold((f64::INFINITY, f64::NEG_INFINITY), |a, v| (a.0.min(*v), a.1.max(*v)));
        if hi - lo < 0.01 { self.include_y(lo - 1.0).include_y(hi + 1.0) } else { self }
    }
    fn pad_flat(self, ys: &[&[f64]]) -> Self {
        // ticks that land on the data's extremes when a readable step allows it
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for v in ys.iter().flat_map(|y| y.iter()).filter(|v| v.is_finite()) {
            lo = lo.min(*v);
            hi = hi.max(*v);
        }
        let hit: Vec<f64> = [lo, hi].into_iter().filter(|v| v.is_finite() && *v != 0.0).collect();
        let p = self.y_grid_spacer(move |i| nice_marks_hit(i, Y_TICK_PX, &LIN, &hit));
        match flat_band(ys) {
            Some((lo, hi)) => p.include_y(lo).include_y(hi),
            None => p,
        }
    }
}

/// The legend every plot uses: entries in the order the signals were drawn (port order), not sorted.
pub fn plot_legend() -> egui_plot::Legend {
    egui_plot::Legend::default().follow_insertion_order(true)
}

/// [`plot_legend`] in the corner of the plot where the data are fewest (F213), so it covers as
/// little of the curves as possible: `series` are (x, y) pairs (x may be shared).
pub fn legend_for(series: &[(&[f64], &[f64])]) -> egui_plot::Legend {
    plot_legend().position(emptiest_corner(series))
}

/// The corner (the outer 40 % × 40 % of the data's box) that holds the fewest samples; ties go to
/// the top right, then the top left, bottom right, bottom left.
pub fn emptiest_corner(series: &[(&[f64], &[f64])]) -> egui_plot::Corner {
    emptiest_corner_share(series).0
}

/// Signal names cut to the part after the last dot ("RotaryPendulum.ArmAngle" → "ArmAngle"), for
/// places too narrow for the full name. Two different signals that would then read alike keep
/// more of their path ("Hinge.q", "Slider.q"). A name with a space is prose and stays whole.
pub fn short_names(full: &[String]) -> Vec<String> {
    let tail = |name: &str, k: usize| -> String {
        if name.contains(' ') {
            return name.to_string();
        }
        match name.rmatch_indices('.').nth(k - 1) {
            // "0.5" is a number, not a path
            Some((i, _)) if name[i + 1..].starts_with(char::is_alphabetic) => name[i + 1..].to_string(),
            _ => name.to_string(),
        }
    };
    let mut k = vec![1; full.len()];
    loop {
        let out: Vec<String> = full.iter().zip(&k).map(|(n, &k)| tail(n, k)).collect();
        let grow: Vec<usize> = (0..full.len()).filter(|&i| out[i] != full[i]
            && (0..full.len()).any(|j| full[j] != full[i] && out[j] == out[i])).collect();
        if grow.is_empty() {
            return out;
        }
        grow.into_iter().for_each(|i| k[i] += 1);
    }
}

/// `text`, cut with "…" when it is wider than `max` (`width` measures a text).
pub fn elide(text: &str, max: f32, width: impl Fn(&str) -> f32) -> String {
    if width(text) <= max {
        return text.to_string();
    }
    let mut t: String = text.to_string();
    while t.pop().is_some() {
        let cut = format!("{}…", t.trim_end());
        if width(&cut) <= max {
            return cut;
        }
    }
    "…".into()
}

/// A computed font size rounded to 0.5 px (WP57, F315): epaint keeps a glyph set per exact size,
/// so text that scales with the zoom would rasterise new glyphs at every zoom step and fill the
/// font atlas. Use it for every size that is computed, not written as a constant.
pub fn font_px(size: f32) -> f32 {
    if size.is_finite() { (size * 2.0).round() / 2.0 } else { 12.0 }
}

#[cfg(test)]
mod font_px_tests {
    #[test]
    fn sizes_are_half_pixels() {
        for s in [6.9_f32, 7.0, 7.26, 9.5 * 1.37, 14.0 * 0.83, 100.01] {
            let v = super::font_px(s);
            assert_eq!((v * 2.0).fract(), 0.0, "{s} → {v}");
            assert!((v - s).abs() <= 0.25 + 1e-6);
        }
        assert_eq!(super::font_px(f32::NAN), 12.0);
    }
}

/// [`emptiest_corner`] and the share of the samples in it (0 = the corner is empty; WP56: a figure
/// puts the legend outside the axes when even the emptiest corner holds data).
pub fn emptiest_corner_share(series: &[(&[f64], &[f64])]) -> (egui_plot::Corner, f64) {
    use egui_plot::Corner;
    let (mut x0, mut x1, mut y0, mut y1) = (f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for (x, y) in series {
        for (a, b) in x.iter().zip(y.iter()).filter(|(a, b)| a.is_finite() && b.is_finite()) {
            x0 = x0.min(*a);
            x1 = x1.max(*a);
            y0 = y0.min(*b);
            y1 = y1.max(*b);
        }
    }
    if !(x1 > x0) {
        return (Corner::RightTop, 0.0);
    }
    let (dx, dy) = ((x1 - x0) * 0.4, (y1 - y0).max(1e-12) * 0.4);
    let mut total = 0usize;
    let mut count = [0usize; 4];
    for (x, y) in series {
        let n = x.len().min(y.len());
        let step = (n / 2000).max(1);
        for i in (0..n).step_by(step) {
            let (a, b) = (x[i], y[i]);
            if !(a.is_finite() && b.is_finite()) {
                continue;
            }
            total += 1;
            let (right, left, top, bottom) = (a >= x1 - dx, a <= x0 + dx, b >= y1 - dy, b <= y0 + dy);
            count[0] += (right && top) as usize;
            count[1] += (left && top) as usize;
            count[2] += (right && bottom) as usize;
            count[3] += (left && bottom) as usize;
        }
    }
    let corners = [Corner::RightTop, Corner::LeftTop, Corner::RightBottom, Corner::LeftBottom];
    let best = (0..4).min_by_key(|&k| count[k]).unwrap_or(0);
    (corners[best], count[best] as f64 / total.max(1) as f64)
}

/// A legend marker drawn with its real shape (F213): egui_plot's legend shows a dot for every entry.
#[derive(Clone, Copy, PartialEq)]
pub enum Mark {
    Line,
    Dashed,
    Cross,
    Circle,
    Square,
    Plus,
}

/// One row of legend entries above a marker plot (root locus, pole–zero map, Nyquist), drawn with
/// the plot's own ×, ○, ■ shapes and outside the plot, so it never covers the data.
pub fn marker_legend(ui: &mut Ui, items: &[(Mark, Color32, &str)]) {
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        for (m, c, label) in items {
            let (r, _) = ui.allocate_exact_size(vec2(18.0, 14.0), egui::Sense::hover());
            let p = ui.painter();
            let (o, k) = (r.center(), 4.5);
            let st = egui::Stroke::new(1.6, *c);
            match m {
                Mark::Line => { p.line_segment([o - vec2(8.0, 0.0), o + vec2(8.0, 0.0)], egui::Stroke::new(2.0, *c)); }
                Mark::Dashed => {
                    for i in 0..3 {
                        let x = o.x - 8.0 + i as f32 * 6.0;
                        p.line_segment([egui::pos2(x, o.y), egui::pos2(x + 3.5, o.y)], egui::Stroke::new(1.6, *c));
                    }
                }
                Mark::Cross => {
                    p.line_segment([o - vec2(k, k), o + vec2(k, k)], st);
                    p.line_segment([o + vec2(-k, k), o + vec2(k, -k)], st);
                }
                Mark::Plus => {
                    p.line_segment([o - vec2(k, 0.0), o + vec2(k, 0.0)], st);
                    p.line_segment([o - vec2(0.0, k), o + vec2(0.0, k)], st);
                }
                Mark::Circle => { p.circle_stroke(o, k, st); }
                Mark::Square => { p.rect_filled(egui::Rect::from_center_size(o, vec2(7.0, 7.0)), 0.0, *c); }
            }
            ui.label(RichText::new(*label).small());
            ui.add_space(8.0);
        }
    });
}

/// When all finite values in `ys` are (nearly) equal: the band to show around them.
pub fn flat_band(ys: &[&[f64]]) -> Option<(f64, f64)> {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for v in ys.iter().flat_map(|y| y.iter()).filter(|v| v.is_finite()) {
        lo = lo.min(*v);
        hi = hi.max(*v);
    }
    if !lo.is_finite() {
        return None;
    }
    let mid = 0.5 * (lo + hi);
    if hi - lo > 1e-9 * mid.abs().max(1.0) {
        return None;
    }
    let pad = if mid.abs() > 1e-9 { 0.1 * mid.abs() } else { 1.0 };
    Some((mid - pad, mid + pad))
}

/// One colour per signal name, the same on every page for the whole session: names get palette
/// slots in the order they first appear, so two signals on one plot never share a colour
/// (until more than 8 names have been seen).
pub fn signal_color(name: &str) -> egui::Color32 {
    thread_local! {
        static SLOTS: std::cell::RefCell<Vec<String>> = const { std::cell::RefCell::new(Vec::new()) };
    }
    let runs = &pal().runs;
    let k = SLOTS.with(|s| {
        let mut s = s.borrow_mut();
        match s.iter().position(|n| n == name) {
            Some(k) => k,
            None => {
                s.push(name.to_string());
                s.len() - 1
            }
        }
    });
    runs[k % runs.len()]
}

/// Hover text on a pole-zero map: the value, and for a pole its ωn and ζ.
pub fn pz_hover(h: &egui_plot::HoverPosition<'_>) -> Option<String> {
    use egui_plot::HoverPosition as H;
    match h {
        H::NearDataPoint { plot_name, position, .. } if !plot_name.is_empty() => {
            let (re, im) = (position.x, position.y);
            let what = if plot_name.starts_with("zero") { "zero" } else { "pole" };
            let val = if im.abs() < 1e-12 { fmt(re) } else { format!("{} {} {}j", fmt(re), if im < 0.0 { "−" } else { "+" }, fmt(im.abs())) };
            let wn = re.hypot(im);
            if what == "pole" && wn > 0.0 {
                Some(format!("{what} {val}
ωn = {} rad/s, ζ = {}", fmt(wn), fmt(-re / wn)))
            } else {
                Some(format!("{what} {val}"))
            }
        }
        H::NearDataPoint { position, .. } | H::Elsewhere { position } => {
            Some(format!("Re = {}, Im = {}", fmt(position.x), fmt(position.y)))
        }
    }
}

/// Grid for an axis that plots log10(x): lines at 1…9 × 10^k; decades are labelled, and 2 and 5
/// are labelled too once a decade is wide enough (their step_size tells egui how far apart they are).
pub fn log_marks(input: GridInput) -> Vec<GridMark> {
    let (lo, hi) = input.bounds;
    if !(lo.is_finite() && hi.is_finite()) || hi - lo > 60.0 {
        return vec![];
    }
    let mut out = vec![];
    for k in (lo.floor() as i32)..=(hi.ceil() as i32) {
        for m in 1..=9 {
            let v = k as f64 + (m as f64).log10();
            if v < lo || v > hi {
                continue;
            }
            let step_size = match m { 1 => 1.0, 2 | 5 => 0.3, _ => 0.05 };
            out.push(GridMark { value: v, step_size });
        }
    }
    out
}

/// Tick label for a log10 axis: the value itself at labelled marks.
pub fn log_fmt(mark: GridMark, _r: &std::ops::RangeInclusive<f64>) -> String {
    let v = 10f64.powf(mark.value);
    if mark.step_size >= 0.29 { fmt(v) } else { String::new() }
}

pub fn opt_fmt(x: Option<f64>) -> String {
    x.map(fmt).unwrap_or_else(|| "–".into())
}

pub fn small_hint(ui: &mut Ui, s: &str) {
    ui.label(RichText::new(s).small().weak());
}

// ---------------------------------------------------------------------------
// Tab layout
// ---------------------------------------------------------------------------

/// Left, scrollable, resizable control column.
/// Why a page cannot analyse plant `p` (None = it can): no moving parts, no outputs, or (when the
/// page drives the plant, `need_input`) no actuator. The text says what to do about it.
pub fn io_problem(p: &Plant, need_input: bool) -> Option<String> {
    if p.nx == 0 {
        return Some(format!("'{}' has no moving parts (no joints), so there is nothing to simulate or analyse on \
                             this page. In KinetusLab, connect a joint between the World Frame and a Solid. \
                             A model with only signal blocks has no plant: with a source block and a Scope, choose Whole \
                             diagram at the top.", p.name));
    }
    if p.outputs.is_empty() {
        return Some(format!("'{}' has no outputs to plot. In KinetusLab, tick a joint's Sensing (angle / rate) \
                             or add a Transform Sensor; in MJCF, add a <sensor>.", p.name));
    }
    if need_input && p.nu() == 0 {
        return Some(format!("'{}' has no actuator, so this page cannot drive it. In KinetusLab, tick a joint's \
                             Actuation (torque / force input); in MJCF, add an <actuator>. The Response and Linearisation \
                             pages still work: they show the free motion and the linear model without inputs.", p.name));
    }
    None
}

/// Draw a page that cannot analyse the current plant: the shared header and system card on the
/// left, the graph-tab strip and the reason (from [`io_problem`]) where the plots would be.
/// Returns true when it drew the page (the caller then returns).
pub fn io_guard(ui: &mut Ui, shared: &mut super::Shared, sys: &mut SystemPanel, need_input: bool,
                deco: &mut dyn FnMut(&mut Ui, Slot)) -> bool {
    let Some(msg) = sys.plant.as_deref().and_then(|p| io_problem(p, need_input)) else { return false };
    controls_panel(ui, "work_controls", |ui| {
        deco(ui, Slot::Header);
        sys.ui(ui, &shared.registry, &mut shared.model);
    });
    egui::CentralPanel::default().show(ui, |ui| {
        ui.add_space(48.0);
        ui.vertical_centered(|ui| {
            ui.set_max_width(620.0);
            ui.label(RichText::new("Nothing to show on this page for this model").size(18.0).strong());
            ui.add_space(8.0);
            ui.label(RichText::new(msg).size(14.5));
            ui.add_space(8.0);
            ui.label(RichText::new("Pick another system in the SYSTEM card on the left, or change this model and the page updates.").weak());
        });
    });
    true
}

pub fn controls_panel(ui: &mut Ui, id: &'static str, add: impl FnOnce(&mut Ui)) {
    controls_panel_w(ui, id, 0.24, 290.0, 360.0, add)
}

/// [`controls_panel`] with its own default width: `frac` of the window, kept in `lo..=hi`.
pub fn controls_panel_w(ui: &mut Ui, id: &'static str, frac: f32, lo: f32, hi: f32, add: impl FnOnce(&mut Ui)) {
    let w = ui.available_width();
    // Drag the panel's right edge to resize it. Content is laid out at the panel's width and anything
    // wider (code, wide rows) scrolls sideways, so it can never hold the panel open.
    egui::Panel::left(id).resizable(true).default_size((w * frac).clamp(lo, hi)).min_size(220.0)
        .max_size((w * 0.6).max(260.0)).show(ui, |ui| {
        // solid bars, not floating ones that appear only on hover: more below is always visible (F112)
        ui.spacing_mut().scroll = egui::style::ScrollStyle::solid();
        egui::ScrollArea::both().auto_shrink(false).show_viewport(ui, |ui, vp| {
            ui.set_max_width(vp.width());
            ui.add_space(4.0);
            add(ui);
            ui.add_space(10.0);
        });
    });
}

/// Id under which the panes' split fractions are kept (cleared by View ▸ Reset layout).
pub fn layout_id() -> egui::Id {
    egui::Id::new("mujoco_lab_layout")
}

/// A split fraction kept in egui memory.
fn split_frac(ui: &Ui, key: &str, default: f32) -> f32 {
    let id = layout_id().with(key);
    ui.ctx().data(|d| d.get_temp::<f32>(id)).unwrap_or(default)
}

/// Draggable divider over `bar`. `vertical` = a vertical bar dragged sideways.
/// Updates the fraction `key` of `total` (kept in `lo..=hi`); double-click restores `default`.
fn splitter(ui: &mut Ui, key: &str, bar: egui::Rect, vertical: bool, total: f32, lo: f32, hi: f32, default: f32) {
    let id = layout_id().with(key);
    let resp = ui.interact(bar, id.with("bar"), egui::Sense::click_and_drag());
    let mut f = split_frac(ui, key, default);
    if resp.dragged() {
        let d = if vertical { resp.drag_delta().x } else { resp.drag_delta().y };
        f = (f + d / total.max(1.0)).clamp(lo, hi.max(lo));
        ui.ctx().data_mut(|m| m.insert_temp(id, f));
    }
    if resp.double_clicked() {
        ui.ctx().data_mut(|m| m.remove::<f32>(id));
    }
    let active = resp.hovered() || resp.dragged();
    if active {
        ui.ctx().set_cursor_icon(if vertical { egui::CursorIcon::ResizeHorizontal } else { egui::CursorIcon::ResizeVertical });
    }
    let v = ui.visuals();
    let stroke = if active { egui::Stroke::new(3.0, v.selection.bg_fill) } else { v.widgets.noninteractive.bg_stroke };
    let c = bar.center();
    let line = if vertical {
        [egui::pos2(c.x, bar.top()), egui::pos2(c.x, bar.bottom())]
    } else {
        [egui::pos2(bar.left(), c.y), egui::pos2(bar.right(), c.y)]
    };
    ui.painter().line_segment(line, stroke);
    resp.on_hover_text("Drag to resize · double-click to reset");
}

const GAP: f32 = 9.0;

thread_local! {
    /// Systems whose mathematical model has been shown open once in this session.
    static MATH_SEEN: std::cell::RefCell<std::collections::HashSet<String>> = Default::default();
}

/// Upper band of the central area: 3-D view on the left, scrolling results on the right.
/// Both the band height and the left/right split can be dragged.
pub fn top_split(ui: &mut Ui, id: &str, frac: f32, left: impl FnOnce(&mut Ui, f32), right: impl FnOnce(&mut Ui)) {
    top_split_w(ui, id, frac, 0.5, left, right)
}

/// Bumped on a page or system change: the right pane starts at the top again (F99).
static INFO_GEN: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
pub fn reset_info_scroll() {
    INFO_GEN.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
}

/// [`top_split`] with the 3-D view's default share of the width (`wfrac`).
pub fn top_split_w(ui: &mut Ui, id: &str, frac: f32, wfrac: f32, left: impl FnOnce(&mut Ui, f32), right: impl FnOnce(&mut Ui)) {
    let avail = ui.available_size();
    let origin = ui.cursor().min;
    // a narrow window (1100 px): the 3-D view gives the Results more room by default (WP4)
    let wfrac = if avail.x < 900.0 { wfrac.min(0.32) } else { wfrac };
    let (kh, kw) = (format!("{id}/band"), format!("{id}/3d"));
    let h_lo = (150.0 / avail.y).min(0.9);
    let h_hi = ((avail.y - 130.0) / avail.y).max(h_lo);
    let h = (avail.y * split_frac(ui, &kh, frac).clamp(h_lo, h_hi)).max(120.0);
    let w_lo = (200.0 / avail.x).min(0.9);
    let w_hi = ((avail.x - 220.0) / avail.x).max(w_lo);
    let w_left = avail.x * split_frac(ui, &kw, wfrac).clamp(w_lo, w_hi);

    let r_left = egui::Rect::from_min_size(origin, vec2(w_left, h));
    let r_right = egui::Rect::from_min_max(egui::pos2(origin.x + w_left + GAP, origin.y), egui::pos2(origin.x + avail.x, origin.y + h));
    let mut cl = ui.new_child(egui::UiBuilder::new().max_rect(r_left).layout(egui::Layout::top_down(egui::Align::Min)));
    cl.set_clip_rect(r_left.intersect(cl.clip_rect()));
    left(&mut cl, h);
    let mut cr = ui.new_child(egui::UiBuilder::new().max_rect(r_right).layout(egui::Layout::top_down(egui::Align::Min)));
    let info_gen = INFO_GEN.load(std::sync::atomic::Ordering::Relaxed);
    cr.spacing_mut().scroll = egui::style::ScrollStyle::solid();
    // text wraps at the column's width; a wide table or equation still scrolls sideways (review: notes were cut off)
    let wrap_w = (r_right.width() - 30.0).max(120.0); // the solid vertical scroll bar and its margin
    egui::ScrollArea::both().id_salt((id, "info", info_gen)).auto_shrink(false).max_height(h).show(&mut cr, |ui| {
        ui.set_max_width(wrap_w);
        right(ui)
    });
    let band = egui::Rect::from_min_size(origin, vec2(avail.x, h + GAP));
    ui.allocate_rect(band, egui::Sense::hover());
    splitter(ui, &kw, egui::Rect::from_min_size(egui::pos2(origin.x + w_left, origin.y), vec2(GAP, h)),
             true, avail.x, w_lo, w_hi, wfrac);
    splitter(ui, &kh, egui::Rect::from_min_size(egui::pos2(origin.x, origin.y + h), vec2(avail.x, GAP)),
             false, avail.y, h_lo, h_hi, frac);
}

/// Split `ui`'s remaining width into two side-by-side areas with a draggable divider.
pub fn side_split(ui: &mut Ui, key: &str, frac: f32, height: f32, left: impl FnOnce(&mut Ui, f32), right: impl FnOnce(&mut Ui, f32)) {
    let w = ui.available_width();
    let origin = ui.cursor().min;
    let lo = (160.0 / w).min(0.9);
    let hi = ((w - 160.0) / w).max(lo);
    let wl = w * split_frac(ui, key, frac).clamp(lo, hi);
    let rl = egui::Rect::from_min_size(origin, vec2(wl, height));
    let rr = egui::Rect::from_min_size(egui::pos2(origin.x + wl + GAP, origin.y), vec2((w - wl - GAP).max(10.0), height));
    left(&mut ui.new_child(egui::UiBuilder::new().max_rect(rl).layout(egui::Layout::top_down(egui::Align::Min))), wl);
    right(&mut ui.new_child(egui::UiBuilder::new().max_rect(rr).layout(egui::Layout::top_down(egui::Align::Min))), rr.width());
    ui.allocate_rect(egui::Rect::from_min_size(origin, vec2(w, height)), egui::Sense::hover());
    splitter(ui, key, egui::Rect::from_min_size(egui::pos2(origin.x + wl, origin.y), vec2(GAP, height)), true, w, lo, hi, frac);
}

/// Height for each of `n` stacked plots filling the remaining space.
pub fn plot_height(ui: &Ui, n: usize) -> f32 {
    ((ui.available_height() - 8.0 * (n as f32 - 1.0)) / n as f32).max(110.0)
}

/// The local time of day, "hh:mm:ss" (UTC with " UTC" where the local time is not known).
pub fn local_hms() -> String {
    #[cfg(windows)]
    {
        #[repr(C)]
        struct SystemTime([u16; 8]);
        unsafe extern "system" {
            fn GetLocalTime(st: *mut SystemTime);
        }
        let mut st = SystemTime([0; 8]);
        // SAFETY: GetLocalTime fills the SYSTEMTIME it is given (8 WORDs)
        unsafe { GetLocalTime(&mut st) };
        format!("{:02}:{:02}:{:02}", st.0[4], st.0[5], st.0[6])
    }
    #[cfg(not(windows))]
    {
        let s = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0) % 86400;
        format!("{:02}:{:02}:{:02} UTC", s / 3600, s / 60 % 60, s % 60)
    }
}

/// Bold primary action button.
pub fn big_button(ui: &mut Ui, text: &str) -> bool {
    ui.add(egui::Button::new(RichText::new(text).strong().size(14.5)).min_size(vec2(130.0, 30.0))).clicked()
}

/// The page's "▶ Run" button; `tip` says what runs. F5 in the main window presses it (F108).
/// The look of every window's toolbar row (under the program row): 15 pt text and 30 px targets, so
/// it matches the program row above it (user note 2026-12-14: "the second row is too small"; then
/// "check for all programs"). Call it at the start of the row's closure.
pub fn toolbar_style(ui: &mut Ui) {
    let s = ui.style_mut();
    for ts in [egui::TextStyle::Body, egui::TextStyle::Button] {
        if let Some(f) = s.text_styles.get_mut(&ts) {
            f.size = f.size.max(15.0);
        }
    }
    s.spacing.interact_size.y = s.spacing.interact_size.y.max(30.0);
    s.spacing.button_padding = vec2(9.0, 4.0);
    s.spacing.item_spacing.x = s.spacing.item_spacing.x.max(7.0);
}

/// A Scope's *Edit plot* and *Export plot* buttons: as large as the toolbar's, bold, outlined and tinted in
/// the title blue, so they are found at once beside the plot (user note 2026-12-23).
pub fn plot_button(text: &str) -> egui::Button<'static> {
    let c = super::theme::pal().heading;
    egui::Button::new(RichText::new(text).strong().size(15.0).color(c)).fill(c.gamma_multiply(0.12))
        .stroke(egui::Stroke::new(1.5, c)).min_size(vec2(0.0, 30.0))
}

pub fn run_button(ui: &mut Ui, tip: &str) -> bool {
    // the same green primary button as KinetusLab's ▶ Run (audit 2026-12-11 #10)
    let fill = super::theme::pal().ok;
    let c = ui.add(egui::Button::new(RichText::new("▶ Run").strong().size(16.0).color(super::theme::on_fill(fill)))
            .fill(fill).min_size(vec2(130.0, 30.0)))
        .on_hover_text(format!("{tip}  ·  F5")).clicked();
    c || take_run_key(ui)
}

/// [`run_button`] when the page cannot run: the same size, grey, the reason on hover; F5 does nothing.
pub fn run_button_off(ui: &mut Ui, why: &str) {
    let _ = take_run_key(ui);
    let v = ui.visuals();
    let (fill, text) = (v.widgets.inactive.bg_fill, v.weak_text_color());
    ui.add_enabled(false, egui::Button::new(RichText::new("▶ Run").strong().size(14.5).color(text))
            .fill(fill).min_size(vec2(130.0, 30.0)))
        .on_disabled_hover_text(why);
}

/// F5 in the main window (F108): set once per frame; the page's run button takes it.
pub fn set_run_key(ctx: &egui::Context, on: bool) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::new("f5_run"), on));
}

pub fn take_run_key(ui: &Ui) -> bool {
    ui.ctx().data_mut(|d| d.remove_temp::<bool>(egui::Id::new("f5_run")).unwrap_or(false))
}

/// Every keyboard shortcut, by window: Help ▸ Keyboard shortcuts in the main window and Julia Editor,
/// ⌨ Keys in the Model Builder (F108).
pub const SHORTCUTS: &[(&str, &[(&str, &str)])] = &[
    ("Analysis window", &[
        ("F5", "Run the page shown (▶ Run, ∂ Linearise or ▶ Run in Julia)"),
        ("Ctrl+1 … Ctrl+5", "Response, Frequency response, Linearisation, Control (Julia), Mechanics"),
        ("Ctrl+O", "Open a model (MJCF XML)"),
        ("Ctrl + / Ctrl − / Ctrl 0", "Zoom in, zoom out, actual size (View ▸ Zoom)"),
    ]),
    ("KinetusLab", &[
        ("F5 or Ctrl+T", "Run from the start (clears the run before and restarts)"),
        ("Esc", "Stop the run"),
        ("Ctrl+O / Ctrl+S", "Open / save a model (.kinetus)"),
        ("Ctrl+Shift+O / Ctrl+Shift+N", "Open a model / start a new one in a new window, beside this one"),
        ("Ctrl+Z / Ctrl+Y", "Undo / redo (redo also Ctrl+Shift+Z)"),
        ("Ctrl+A", "Select every block"),
        ("Delete", "Delete the selection"),
        ("← ↑ → ↓ / Shift+arrow", "Move the selected blocks by one grid step / five steps"),
        ("Ctrl+X / Ctrl+C / Ctrl+V", "Cut / copy / paste blocks, also into another KinetusLab window"),
        ("Ctrl+D", "Duplicate the selected blocks (next to them)"),
        ("Ctrl+E", "Model settings (stop time, gravity, integrator, parameters)"),
        ("Ctrl+I", "Flip the selected blocks"),
        ("Ctrl+G / Ctrl+Shift+G", "Group into a subsystem / ungroup"),
        ("Ctrl+M / Ctrl+U", "Mask a subsystem / look under its mask"),
        ("F1", "Help for the selected block (no block selected: Help ▸ Block reference)"),
        ("Space / Space+F", "Fit the diagram / the selection in the window (as in Simulink); not while typing in a field"),
        ("Ctrl + / Ctrl − (or Space + / −)", "Zoom in / out"),
        ("Ctrl+0, Alt+1 or Space+0", "Zoom to 100 %"),
        ("Space+drag / middle-drag", "Pan the canvas"),
        ("Wheel / Shift+wheel", "Zoom about the pointer / pan sideways"),
        ("Space+arrow / Shift+Space+arrow", "Pan a little / by a page"),
        ("Shift while dragging a block", "Move it horizontally or vertically only"),
        ("Ctrl+drag or right-drag a block", "Copy it (or the selection it is in) and place the copy"),
        ("Type on the empty canvas / double-click it", "Quick insert: type a block name (or tf, pid …), ↑ ↓, Enter adds it there"),
        ("Drag the background", "Select the blocks in a rectangle (Shift/Ctrl: add to the selection)"),
        ("Drag from a port, release on the canvas", "Draw a wire with bends: each click places one, a click on a port or a line ends it"),
        ("Backspace / Esc while drawing", "Remove the last bend / cancel the wire"),
        ("Drop a wire on a line", "Join that line (an input takes the line's signal)"),
        ("Ctrl+drag or right-drag on a line", "Branch a new wire off the line"),
        ("Double-click a Scope block", "Bring the Scopes window to the front"),
        ("Right-drag on the empty canvas", "Pan (Simulink has no action there)"),
        ("Right-click or Shift+F10", "Menu for the block, the selection, a wire or the background"),
        ("Simulink users", "Mouse and view keys work as in Simulink (R2026b list)"),
    ]),
    ("Model Editor", &[
        ("Ctrl+O", "Open a model (MJCF XML)"),
    ]),
    ("Julia Editor", &[
        ("F5", "Save and run the file"),
        ("Ctrl+Enter", "Run the ## section the cursor is in"),
        ("F9", "Run the selection, or the current line"),
        ("F12", "Red dot (breakpoint) on or off at the cursor's line"),
        ("F5 / F10 / F11 / Shift+F11 / Shift+F5", "While paused: continue / step / step in / step out / stop"),
        ("Ctrl+N / Ctrl+O / Ctrl+S / Ctrl+W", "New, open, save, close a script"),
        ("Ctrl+F / Ctrl+H", "Find / Find and replace in the script"),
        ("F3 / Shift+F3 (Enter / Shift+Enter in Find)", "Next / previous match; Esc closes the Find bar"),
        ("Double-click a variable", "Open it in the variable viewer (Workspace)"),
        ("Enter / Shift+Enter", "Command window: run / new line"),
        ("Tab / ↑ ↓ / Ctrl+R", "Command window: complete / history / search the history"),
        ("Ctrl+C", "Command window: copy the selection; with none, stop the running code"),
        ("? / ] / ;", "Command window: help / packages / shell (Backspace goes back)"),
    ]),
];

/// The [`SHORTCUTS`] as tables.
pub fn shortcuts_ui(ui: &mut Ui) {
    for (win, keys) in SHORTCUTS {
        ui.label(RichText::new(*win).strong().size(15.0));
        egui::Grid::new(("keys", *win)).num_columns(2).spacing(vec2(18.0, 4.0)).striped(true).show(ui, |ui| {
            for (k, what) in keys.iter() {
                ui.label(RichText::new(*k).monospace());
                ui.label(*what);
                ui.end_row();
            }
        });
        ui.add_space(8.0);
    }
}

/// The line an error message points at (F110): with `file`, the `file:n` of a Julia stack trace
/// ("…try.jl:7"); without, MuJoCo's "… line 5 …".
pub fn error_line(msg: &str, file: Option<&str>) -> Option<usize> {
    let digits = |s: &str| -> Option<usize> {
        let d: String = s.chars().take_while(|c| c.is_ascii_digit()).collect();
        d.parse().ok().filter(|&n| n > 0)
    };
    match file {
        Some(f) => {
            let key = format!("{f}:");
            msg.match_indices(&key).find_map(|(i, _)| {
                // a whole file name: not the end of a longer one ("mytry.jl" for "try.jl")
                let before = msg[..i].chars().next_back();
                if before.is_some_and(|c| c.is_alphanumeric() || c == '_') {
                    return None;
                }
                digits(&msg[i + key.len()..])
            })
        }
        None => msg.match_indices("line ").find_map(|(i, _)| digits(&msg[i + 5..])),
    }
}

/// One format for times everywhere (F103): "5.0 s", "0.25 s" from 0.1 s up, "1.00 ms", "50.0 ms" below.
pub fn fmt_time(s: f64) -> String {
    if !s.is_finite() {
        return format!("{s} s");
    }
    if s.abs() >= 0.1 || s == 0.0 {
        let t = format!("{s:.3}");
        let t = t.trim_end_matches('0');
        let t = if t.ends_with('.') { format!("{t}0") } else { t.to_string() };
        format!("{t} s")
    } else {
        let ms = s * 1e3;
        let d = if ms.abs() >= 100.0 { 0 } else if ms.abs() >= 10.0 { 1 } else if ms.abs() >= 1.0 { 2 } else { 3 };
        format!("{ms:.d$} ms")
    }
}

/// Parse a time typed into a field: "2 ms", "0.5 s", "1e-3", "2*pi" (seconds without a unit).
pub fn parse_time(t: &str) -> Option<f64> {
    let t = t.trim();
    if let Some(v) = t.strip_suffix("ms") {
        return crate::scape::eval_expr(v.trim()).ok().map(|v| v / 1e3);
    }
    crate::scape::eval_expr(t.strip_suffix('s').unwrap_or(t).trim()).ok()
}

/// A DragValue for a time in seconds, shown with [`fmt_time`] and typed as "2 ms" or "0.5 s".
pub fn time_drag(v: &mut f64) -> egui::DragValue<'_> {
    let speed = (v.abs() * 0.01).max(1e-5);
    exact(egui::DragValue::new(v).speed(speed), |x, _| fmt_time(x), parse_time)
}

/// The text of a number field: the decimals the field asks for, or 6 significant digits when those
/// would lose the value (4.7e-6 F, not 0.00000 F).
pub fn num_text(x: f64, decimals: std::ops::RangeInclusive<usize>) -> String {
    let t = egui::emath::format_with_decimals_in_range(x, decimals);
    let shown = parse_num(&t).unwrap_or(f64::NAN);
    if !x.is_finite() || (shown - x).abs() <= 2e-5 * x.abs() {
        return t;
    }
    let trim = |s: &str| if s.contains('.') { s.trim_end_matches('0').trim_end_matches('.').to_string() } else { s.to_string() };
    if (1e-3..1e6).contains(&x.abs()) {
        let d = (5 - x.abs().log10().floor() as i32).max(0) as usize;
        trim(&format!("{x:.d$}"))
    } else {
        let s = format!("{x:.5e}");
        let (m, e) = s.split_once('e').unwrap_or((&s, "0"));
        format!("{}e{e}", trim(m))
    }
}

/// A plain number as typed ("−" is a minus sign too).
pub fn parse_num(t: &str) -> Option<f64> {
    t.chars().filter(|c| !c.is_whitespace()).map(|c| if c == '−' { '-' } else { c }).collect::<String>().parse().ok()
}

/// A number field that never changes a value just by being clicked: egui reads the text shown back
/// when the field is left, and that text is rounded. Unchanged text gives the value itself.
pub fn exact<'a>(dv: egui::DragValue<'a>, show: impl 'a + Fn(f64, std::ops::RangeInclusive<usize>) -> String,
                 parse: impl 'a + Fn(&str) -> Option<f64>) -> egui::DragValue<'a> {
    let shown = std::rc::Rc::new(std::cell::RefCell::new((String::new(), f64::NAN)));
    let s2 = shown.clone();
    dv.custom_formatter(move |x, r| {
        let t = show(x, r);
        *shown.borrow_mut() = (t.clone(), x);
        t
    }).custom_parser(move |t| {
        let (text, x) = &*s2.borrow();
        if t == text { Some(*x) } else { parse(t) }
    })
}

/// [`exact`] for a plain number.
pub fn exact_num(dv: egui::DragValue<'_>) -> egui::DragValue<'_> {
    exact(dv, num_text, parse_num)
}

#[cfg(test)]
mod fmt_tests {
    /// A curve that is flat but for rounding noise (a pure gain's Bode plot) must not hang the ticks.
    #[test]
    fn ticks_of_a_flat_curve() {
        for (v, d) in [(9.542425094, 1e-15), (9.542425094, 1e-11), (1e9, 1e-7), (0.0, 1e-300), (3.0, 0.0)] {
            for fam in [&super::LIN[..], &super::DEG[..]] {
                let m = super::nice_marks(egui_plot::GridInput { bounds: (v - d, v + d), base_step_size: 2.0 * d / 60.0 }, 40.0, fam);
                assert!(m.len() <= 4002, "{v} ± {d}: {} ticks", m.len());
            }
        }
    }

    #[test]
    fn fmt_time_formats() {
        assert_eq!(super::fmt_time(0.001), "1.00 ms");
        assert_eq!(super::fmt_time(6.0), "6.0 s");
        assert_eq!(super::fmt_time(0.05), "50.0 ms");
        assert_eq!(super::fmt_time(0.25), "0.25 s");
        assert_eq!(super::fmt_time(10.0), "10.0 s");
        assert_eq!(super::fmt_time(0.0005), "0.500 ms");
        assert_eq!(super::parse_time("2 ms"), Some(0.002));
        assert_eq!(super::parse_time("0.5 s"), Some(0.5));
        assert_eq!(super::parse_time("0.004"), Some(0.004));
    }
}

/// Labelled numeric entry in a two-column grid row.
pub fn num_row(ui: &mut Ui, label: &str, v: &mut f64, speed: f64, range: std::ops::RangeInclusive<f64>, suffix: &str) -> bool {
    ui.label(label);
    let r = ui.add(exact_num(egui::DragValue::new(v).speed(speed).range(range).suffix(suffix).max_decimals(5))).changed();
    ui.end_row();
    r
}

/// Where the workspace draws its shared parts into an analysis page (see `deco` in the pages' `ui`).
/// The page tabs are a strip at the top of the window (D4), not a slot.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Slot {
    /// top of the controls panel
    Header,
}

#[cfg(test)]
mod tests {
    #[test]
    fn tick_labels() {
        use super::tick_label;
        assert_eq!(tick_label(0.5, 0.5, 0.0, 2.0), "0.5");
        assert_eq!(tick_label(-26.0, 2.0, -30.0, 0.0), "−26");
        // one ×10ⁿ per axis, on the last tick (F270)
        assert_eq!(tick_label(2e-5, 1e-5, -3e-5, 3e-5), "2");
        assert_eq!(tick_label(3e-5, 1e-5, -3e-5, 3e-5), "3×10⁻⁵");
        assert_eq!(tick_label(-1e-5, 1e-5, -3e-5, 3e-5), "−1");
        assert_eq!(tick_label(3.45e36, 0.05e36, 3.4e36, 3.6e36), "3.45");
        assert_eq!(tick_label(3.6e36, 0.05e36, 3.4e36, 3.6e36), "3.60×10³⁶");
        // an axis that ends at 0: the factor goes on the last tick below it
        assert_eq!(tick_label(-0.05e10, 0.05e10, -1.0e10, 0.0), "−0.05×10¹⁰");
        assert_eq!(tick_label(-0.5e10, 0.05e10, -1.0e10, 0.0), "−0.50");
        assert_eq!(tick_label(0.0, 1e-5, -3e-5, 3e-5), "0");
    }

    #[test]
    fn error_line_parser() {
        use super::error_line;
        assert_eq!(error_line("Error: XML Error: bad attribute (line 5)", None), Some(5));
        assert_eq!(error_line("Error in 'geom', line 12, column 3", None), Some(12));
        assert_eq!(error_line("no number here", None), None);
        assert_eq!(error_line("  [1] top-level scope @ C:\\work\\try.jl:7", Some("try.jl")), Some(7));
        assert_eq!(error_line("in expression starting at /home/u/try.jl:12", Some("try.jl")), Some(12));
        assert_eq!(error_line("@ C:\\work\\mytry.jl:3", Some("try.jl")), None);
        assert_eq!(error_line("@ other.jl:3", Some("try.jl")), None);
    }

    use super::*;

    /// WP6: 1-2-5 ticks, labels with the decimals the step needs, constant signals padded.
    #[test]
    fn plot_ticks() {
        assert_eq!(nice_step(0.3), 0.5);
        assert_eq!(nice_step(1.0), 1.0);
        assert_eq!(nice_step(1.1), 2.0);
        assert_eq!(nice_step(30.0), 50.0);
        let m = |v, s| GridMark { value: v, step_size: s };
        let r = 0.0..=1.0;
        assert_eq!(tick_fmt(m(1.5, 0.5), &r), "1.5");
        assert_eq!(tick_fmt(m(5.0, 1.0), &r), "5");
        assert_eq!(tick_fmt(m(0.02, 0.01), &r), "0.02");
        assert_eq!(tick_fmt(m(-1e-17, 0.2), &r), "0.0");
        // a 120-px panel showing 0…5 gets at least 4 labelled marks
        let marks = nice_marks(GridInput { bounds: (-0.25, 5.25), base_step_size: 5.5 / 120.0 * 8.0 }, Y_TICK_PX, &[]);
        let major = marks.iter().map(|g| g.step_size).fold(0.0, f64::max);
        assert!(marks.iter().filter(|g| g.step_size == major).count() >= 4, "{marks:?}");
        assert_eq!(tick_fmt(m(2.5, 2.5), &r), "2.5");
        // a 0…5 step in a 95-point panel: 0, 2.5, 5 rather than 0, 2, 4
        let marks = nice_marks_hit(GridInput { bounds: (-0.25, 5.25), base_step_size: 5.5 / 95.0 * 8.0 }, Y_TICK_PX, &[], &[5.0]);
        let major = marks.iter().map(|g| g.step_size).fold(0.0, f64::max);
        assert_eq!(major, 2.5, "{marks:?}");
        assert_eq!(flat_band(&[&[5.0, 5.0]]), Some((4.5, 5.5)));
        assert_eq!(flat_band(&[&[0.0, 0.0]]), Some((-1.0, 1.0)));
        assert_eq!(flat_band(&[&[0.0, 1.0]]), None);
    }

    /// A model with no hand derivation gets MuJoCo's linearised model (A, B, G(s), poles).
    #[test]
    fn math_model_of_custom_pendulum() {
        let xml = r#"<mujoco><worldbody><body name="arm" pos="0 0 1"><joint name="hinge" type="hinge" axis="0 1 0" damping="0.1"/>
            <geom type="capsule" fromto="0 0 0 0 0 -0.5" size="0.02" mass="1"/></body></worldbody>
            <actuator><motor name="torque" joint="hinge"/></actuator></mujoco>"#;
        let p = Plant::new(xml, "pend", None, None, None).unwrap();
        let it = math_model_items(&p);
        let tex: Vec<&String> = it.iter().filter_map(|i| if let Item::Tex(s) = i { Some(s) } else { None }).collect();
        assert!(tex.iter().any(|s| s.starts_with(r"\mathbf{A} =")), "no A matrix");
        assert!(tex.iter().any(|s| s.starts_with("G(s)")), "no transfer function");
        assert!(it.iter().any(|i| matches!(i, Item::Table { .. })), "no poles table");
        for s in tex {
            assert!(tex::parses(s), "does not typeset: {s}");
        }
    }

    /// Every built-in system's model typesets.
    #[test]
    fn math_model_of_builtins() {
        for sd in models::systems() {
            let p = Plant::from_system(sd, &sd.defaults()).unwrap();
            let it = math_model_items(&p);
            assert!(it.len() > 3, "{}", sd.key);
            for i in &it {
                if let Item::Tex(s) = i {
                    assert!(tex::is_prose(s) || tex::parses(s), "{}: {s}", sd.key);
                }
            }
        }
    }
}
