//! Help ▸ Updates…, in KinetusLab and in Julia Editor: the installed version of each part (KinetusLab,
//! Julia Editor, KinetusLab.jl, and Julia and MuJoCo, which change only with the full setup), Check for
//! updates (an index, updates.json, at an https address or in a folder) and Install update file…
//! (a .kinetusupdate file from the lecturer). See [`crate::update`].

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, TryRecvError, channel};

use eframe::egui::{self, RichText, Ui, vec2};

use super::theme::{on_fill, pal};
use crate::update::{self, Applied, Index, Part};

/// Start the program again when its window has closed (Restart now, after an update of itself).
pub static RESTART: AtomicBool = AtomicBool::new(false);

/// At start: remove what an earlier update moved aside, and note the running program's version.
pub fn at_start(me: Part, version: &str) {
    if let Some(dir) = update::install_dir().filter(|_| std::env::var_os("MUJOCO_LAB_UPDATE_DIR").is_none()) {
        update::cleanup(&dir);
        update::note_running(&dir, me, version);
    }
}

/// After the window closed: start a new copy if Restart now was clicked.
pub fn restart_if_asked() {
    if RESTART.load(Ordering::Relaxed) {
        if let Ok(exe) = std::env::current_exe() {
            let _ = std::process::Command::new(exe).spawn();
        }
    }
}

pub struct Updates {
    pub open: bool,
    /// the program this window is in
    me: Part,
    /// the install folder (None: a development build)
    dir: Option<PathBuf>,
    source: String,
    checking: Option<Receiver<Result<Index, String>>>,
    index: Option<Index>,
    /// what is being installed, and its result
    working: Option<(String, Receiver<Result<Applied, String>>)>,
    done: Vec<Applied>,
    error: Option<String>,
}

impl Updates {
    pub fn new(me: Part) -> Self {
        let dir = update::install_dir();
        let source = std::env::var("MUJOCO_LAB_UPDATE_URL").ok()
            .or_else(|| dir.as_ref().map(|d| update::read_versions(d).update_source)).unwrap_or_default();
        let mut u = Updates { open: false, me, dir, source, checking: None, index: None, working: None, done: vec![], error: None };
        // test hooks: MUJOCO_LAB_UPDATES=1 opens it (and checks, when there is a source); =<file> installs that file
        if let Ok(v) = std::env::var("MUJOCO_LAB_UPDATES") {
            u.open = true;
            if v.ends_with(update::EXT) {
                u.install_file(PathBuf::from(v));
            } else if !u.source.is_empty() {
                u.check();
            }
        }
        u
    }

    fn check(&mut self) {
        let (tx, rx) = channel();
        let s = self.source.clone();
        std::thread::spawn(move || {
            let _ = tx.send(update::check(&s));
        });
        self.error = None;
        self.checking = Some(rx);
    }

    fn install_file(&mut self, file: PathBuf) {
        let Some(dir) = self.dir.clone() else { return };
        let (tx, rx) = channel();
        let name = file.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
        std::thread::spawn(move || {
            let r = std::fs::read(&file).map_err(|e| format!("{}: {e}", file.display())).and_then(|b| update::apply(&dir, &b));
            let _ = tx.send(r);
        });
        self.error = None;
        self.working = Some((format!("Installing {name}…"), rx));
    }

    /// Download and install `list`, one after another: KinetusLab.jl first (the programs may need its
    /// new version), stopping at the first failure.
    fn install_entries(&mut self, mut list: Vec<update::Entry>) {
        let Some(dir) = self.dir.clone() else { return };
        list.sort_by_key(|e| match Part::from_name(&e.part) { Some(Part::Package) => 0, Some(Part::App) => 1, _ => 2 });
        let (tx, rx) = channel();
        let s = self.source.clone();
        let what = format!("Downloading and installing {}…",
            list.iter().map(|e| format!("{} {}", e.part, e.version)).collect::<Vec<_>>().join(", "));
        std::thread::spawn(move || {
            for e in list {
                let r = update::download_and_apply(&dir, &s, &e);
                let bad = r.is_err();
                let _ = tx.send(r);
                if bad {
                    break;
                }
            }
        });
        self.error = None;
        self.working = Some((what, rx));
    }

    fn poll(&mut self, ctx: &egui::Context) {
        if let Some(rx) = &self.checking {
            match rx.try_recv() {
                Ok(r) => {
                    self.checking = None;
                    match r {
                        Ok(i) => {
                            self.index = Some(i);
                            // remember a source that works (versions.json beside the programs)
                            if let Some(d) = &self.dir {
                                let mut v = update::read_versions(d);
                                if v.update_source != self.source {
                                    v.update_source = self.source.clone();
                                    let _ = update::write_versions(d, &v);
                                }
                            }
                        }
                        Err(e) => self.error = Some(e),
                    }
                }
                Err(_) => ctx.request_repaint_after(std::time::Duration::from_millis(100)),
            }
        }
        while let Some((_, rx)) = &self.working {
            match rx.try_recv() {
                Ok(r) => {
                    match r {
                        Ok(a) => {
                            eprintln!("UPDATE {}", a.summary());
                            self.done.push(a);
                        }
                        Err(e) => {
                            eprintln!("UPDATE error: {e}");
                            self.error = Some(e);
                        }
                    }
                }
                Err(TryRecvError::Disconnected) => self.working = None,
                Err(TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(100));
                    break;
                }
            }
        }
    }

    pub fn show(&mut self, ctx: &egui::Context) {
        if !self.open {
            return;
        }
        self.poll(ctx);
        let mut open = true;
        egui::Window::new("⬆ Updates").id(egui::Id::new(("updates", self.me.name()))).open(&mut open)
            .collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .show(ctx, |ui| self.body(ui));
        self.open = open;
    }

    fn body(&mut self, ui: &mut Ui) {
        ui.set_width(620.0_f32.min(ui.ctx().content_rect().width() - 60.0));
        ui.add(egui::Label::new("KinetusLab, Julia Editor and the KinetusLab.jl package are updated one at a time, from a small \
            update file: there is no need to run the whole setup again. Julia and MuJoCo change only with a full setup.").wrap());
        if self.dir.is_none() {
            ui.add_space(4.0);
            ui.label(RichText::new("⚠ This is a development build (not an installed copy): updates change only an installed KinetusLab.")
                .color(pal().warn));
        }
        ui.add_space(8.0);
        let have = self.dir.as_ref().map(|d| update::installed(d)).unwrap_or_else(|| {
            let mut m = std::collections::BTreeMap::new();
            m.insert(Part::App.name().to_string(), env!("CARGO_PKG_VERSION").to_string());
            m.insert(Part::Editor.name().to_string(), update::EDITOR_VERSION.to_string());
            m
        });
        let busy = self.working.is_some() || self.checking.is_some();
        let mut install: Option<Vec<update::Entry>> = None;
        // what can be updated now (a newer version; what it needs is installed or comes with it)
        let offered: Vec<update::Entry> = Part::ALL.iter().filter_map(|p| {
            let e = self.index.as_ref()?.newest(*p)?;
            update::newer(&e.version, have.get(p.name()).map_or("", |s| s.as_str())).then(|| e.clone())
        }).collect();
        egui::Frame::new().stroke(egui::Stroke::new(1.0, pal().tile_stroke)).corner_radius(6.0)
            .inner_margin(egui::Margin::symmetric(10, 6)).show(ui, |ui| {
            ui.set_width(ui.available_width());
            egui::Grid::new(("updates_grid", self.me.name())).num_columns(4).spacing(vec2(16.0, 8.0)).show(ui, |ui| {
                for h in ["Part", "Installed", "Available", ""] {
                    ui.label(RichText::new(h).small().color(pal().muted));
                }
                ui.end_row();
                for p in Part::ALL {
                    let cur = have.get(p.name()).cloned().unwrap_or_default();
                    ui.vertical(|ui| {
                        ui.set_min_width(150.0);
                        ui.label(RichText::new(p.name()).strong());
                        ui.label(RichText::new(p.what()).small().color(pal().muted));
                    });
                    ui.label(if cur.is_empty() { "—".to_string() } else { cur.clone() });
                    let e = self.index.as_ref().and_then(|i| i.newest(p)).cloned();
                    match e {
                        Some(e) if update::newer(&e.version, &cur) => {
                            ui.label(RichText::new(&e.version).strong().color(pal().ok));
                            // met by what is installed, or by an update offered here (Update all installs it first)
                            let unmet: Vec<String> = e.requires.iter().filter(|(o, r)| !update::meets(have.get(*o).map_or("", |s| s.as_str()), r)
                                && !offered.iter().any(|x| &x.part == *o && update::meets(&x.version, r)))
                                .map(|(o, r)| format!("{o} {r}")).collect();
                            let first: Vec<update::Entry> = offered.iter().filter(|x| e.requires.iter()
                                .any(|(o, r)| &x.part == o && !update::meets(have.get(o).map_or("", |s| s.as_str()), r))).cloned().collect();
                            if !unmet.is_empty() {
                                ui.label(RichText::new(format!("needs {} first", unmet.join(", "))).small().color(pal().warn));
                            } else {
                                let tip = format!("{}{}{} KB, checked with its SHA-256 before it is installed",
                                    e.notes, if e.notes.is_empty() { "" } else { "\n\n" }, e.size / 1024);
                                let b = egui::Button::new(RichText::new(format!("⬇ Update to {}", e.version)).color(on_fill(pal().mj))).fill(pal().mj);
                                let tip = if first.is_empty() { tip } else {
                                    format!("{tip}\n\nInstalls {} first, which it needs", first.iter().map(|x| format!("{} {}", x.part, x.version)).collect::<Vec<_>>().join(", "))
                                };
                                if ui.add_enabled(!busy && self.dir.is_some(), b).on_hover_text(tip).clicked() {
                                    let mut l = first;
                                    l.push(e.clone());
                                    install = Some(l);
                                }
                            }
                        }
                        Some(_) => {
                            ui.label(RichText::new("—").color(pal().muted));
                            ui.label(RichText::new("✓ up to date").color(pal().ok));
                        }
                        None => {
                            ui.label(RichText::new("—").color(pal().muted));
                            ui.label("");
                        }
                    }
                    ui.end_row();
                }
                for (n, built) in [("Julia", ""), ("MuJoCo", "")] {
                    let v = have.get(n).cloned().unwrap_or_else(|| built.to_string());
                    ui.label(RichText::new(n).strong());
                    ui.label(if v.is_empty() { "—".to_string() } else { v });
                    ui.label(RichText::new("full setup only").small().color(pal().muted));
                    ui.label("");
                    ui.end_row();
                }
            });
        });
        if offered.len() > 1 {
            ui.add_space(4.0);
            let b = egui::Button::new(RichText::new(format!("⬇ Update all ({})", offered.len())).color(on_fill(pal().mj))).fill(pal().mj);
            if ui.add_enabled(!busy && self.dir.is_some(), b).on_hover_text("Every part with a newer version, KinetusLab.jl first").clicked() {
                install = Some(offered.clone());
            }
        }
        if let Some(l) = install {
            self.install_entries(l);
        }
        if let Some(s) = self.index.as_ref().and_then(|i| i.setup.clone()).filter(|s| update::newer(&s.version, env!("CARGO_PKG_VERSION"))) {
            ui.add_space(6.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(format!("A full setup, KinetusLab {}, is available{}", s.version,
                    if s.notes.is_empty() { String::new() } else { format!(": {}", s.notes) })).color(pal().warn));
                let at = update::resolve(&self.source, &s.file);
                if ui.link("Get it").on_hover_text(&at).clicked() {
                    if std::env::var_os("MUJOCO_LAB_NO_BROWSER").is_some() {
                        eprintln!("OPEN {at}");
                    } else {
                        let _ = std::process::Command::new("explorer").arg(&at).spawn();
                    }
                }
            });
        }
        ui.add_space(10.0);
        ui.horizontal(|ui| {
            ui.label("Update source");
            ui.add(egui::TextEdit::singleline(&mut self.source).desired_width(330.0)
                .hint_text("https://…/updates.json or a folder"))
                .on_hover_text("Where updates.json is: an https address from your lecturer, or a folder (a shared drive in the lab). \
                                Saved once a check works.");
            if ui.add_enabled(!busy && !self.source.trim().is_empty(), egui::Button::new("🔄 Check for updates")).clicked() {
                self.check();
            }
        });
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            if ui.add_enabled(!busy && self.dir.is_some(), egui::Button::new("📦 Install update file…"))
                .on_hover_text("A .kinetusupdate file you were given (from the course page or a USB stick)").clicked() {
                if let Some(f) = rfd::FileDialog::new().add_filter("KinetusLab update", &[update::EXT]).pick_file() {
                    self.install_file(f);
                }
            }
            if let Some((what, _)) = &self.working {
                ui.spinner();
                ui.label(what.as_str());
            } else if self.checking.is_some() {
                ui.spinner();
                ui.label("Checking…");
            }
        });
        if let Some(e) = &self.error {
            ui.add_space(6.0);
            ui.add(egui::Label::new(RichText::new(format!("✖ {e}")).color(pal().bad)).wrap());
        }
        let mut restart = false;
        for a in &self.done {
            ui.add_space(6.0);
            ui.add(egui::Label::new(RichText::new(format!("✔ {}", a.summary())).color(pal().ok)).wrap());
            if !a.notes.is_empty() {
                ui.add(egui::Label::new(RichText::new(&a.notes).small().color(pal().muted)).wrap());
            }
            if a.part == self.me && ui.button(format!("Restart {} now", self.me.name())).clicked() {
                restart = true;
            }
        }
        if restart {
            RESTART.store(true, Ordering::Relaxed);
            ui.ctx().send_viewport_cmd_to(egui::ViewportId::ROOT, egui::ViewportCommand::Close);
        }
    }
}
