//! Tab 5 — MJCF model editor: write/load a model, compile it, preview it and add it to the system list.

use std::path::{Path, PathBuf};
use std::sync::Arc;

use eframe::egui::{self, Color32, FontId, RichText, Ui, text::LayoutJob};

use super::Shared;
use super::common::*;
use super::view3d::View3D;
use crate::core::{Plant, fmt};
use crate::models;

const STARTER: &str = r#"<mujoco model="my_system">
  <!-- A minimal template: one actuated joint with a sensor.
       Inputs = <actuator> entries, outputs = <sensor> entries (plus every hinge/slide joint). -->
  <option timestep="0.001" integrator="implicitfast"/>
  <asset>
    <!-- the sky behind the model -->
    <texture name="sky" type="skybox" builtin="gradient" rgb1=".96 .97 1" rgb2=".78 .82 .9" width="256" height="256"/>
  </asset>
  <worldbody>
    <light pos="0 -1 3" dir="0 0.3 -1"/>
    <geom type="plane" size="2 2 .1" rgba=".9 .9 .9 1"/>
    <body name="link" pos="0 0 1">
      <joint name="hinge" type="hinge" axis="0 1 0" damping="0.2" stiffness="0"/>
      <geom type="capsule" fromto="0 0 0 0.5 0 0" size="0.03" mass="0.5" rgba=".2 .4 .8 1"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="torque" joint="hinge" gear="1"/>
  </actuator>
  <sensor>
    <jointpos name="angle" joint="hinge"/>
    <jointvel name="rate" joint="hinge"/>
  </sensor>
</mujoco>
"#;

#[derive(Clone, PartialEq)]
enum Template {
    Blank,
    Builtin(&'static str),
    Custom(String),
}

/// What would take the editor's unsaved text away: the question comes first.
#[derive(Clone, Debug, PartialEq)]
pub enum Ask {
    Template,
    Open,
    /// (name, MJCF) sent from KinetusLab's diagram
    Text(String, String),
    Quit,
}

pub struct EditorTab {
    text: String,
    /// the text as last loaded or saved: another one is work that must not be lost
    saved: String,
    /// the Save question now open, and what it is for
    pub ask: Option<Ask>,
    ask_new: bool,
    name: String,
    base_dir: Option<PathBuf>,
    template: Template,
    plant: Option<Arc<Plant>>,
    info: Vec<Item>,
    view: View3D,
    msg: Option<(bool, String)>,
    /// the status line a failed compile leaves ("Compile failed (line 3)"), set on the next frame
    fail_status: Option<String>,
}

/// The "Open model (MJCF)" file dialog (tests never open a real one).
pub(super) fn pick_mjcf() -> Option<PathBuf> {
    if cfg!(test) {
        return None;
    }
    rfd::FileDialog::new().add_filter("MuJoCo MJCF", &["xml"]).pick_file()
}

/// Simple MJCF syntax colouring: tags, attribute names, strings, comments.
fn highlight(text: &str) -> LayoutJob {
    let font = FontId::monospace(13.5);
    let mut job = LayoutJob::default();
    let p = pal();
    let (tag, attr, string, comment, plain) = (p.code_tag, p.code_attr, p.code_string, p.code_comment, p.code_plain);
    let mut push = |s: &str, c: Color32, italic: bool| {
        if !s.is_empty() {
            let fmt = egui::TextFormat { font_id: font.clone(), color: c, italics: italic, ..Default::default() };
            job.append(s, 0.0, fmt);
        }
    };
    let mut rest = text;
    while !rest.is_empty() {
        if rest.starts_with("<!--") {
            let end = rest.find("-->").map(|i| i + 3).unwrap_or(rest.len());
            push(&rest[..end], comment, true);
            rest = &rest[end..];
        } else if rest.starts_with('<') {
            // tag name
            let start = if rest.starts_with("</") { 2 } else { 1 };
            let n = rest[start..].find(|c: char| c.is_whitespace() || c == '>' || c == '/').map(|i| i + start).unwrap_or(rest.len());
            push(&rest[..n], tag, false);
            rest = &rest[n..];
            // attributes until '>'
            while !rest.is_empty() && !rest.starts_with('>') && !rest.starts_with("/>") && !rest.starts_with('<') {
                if rest.starts_with('"') {
                    let end = rest[1..].find('"').map(|i| i + 2).unwrap_or(rest.len());
                    push(&rest[..end], string, false);
                    rest = &rest[end..];
                } else {
                    let end = rest.find(['"', '>', '/', '<']).unwrap_or(rest.len()).max(1);
                    let chunk = &rest[..end];
                    push(chunk, if chunk.trim().is_empty() { plain } else { attr }, false);
                    rest = &rest[end..];
                }
            }
            if rest.starts_with("/>") {
                push("/>", tag, false);
                rest = &rest[2..];
            } else if rest.starts_with('>') {
                push(">", tag, false);
                rest = &rest[1..];
            }
        } else {
            let end = rest.find('<').unwrap_or(rest.len());
            push(&rest[..end], plain, false);
            rest = &rest[end..];
        }
    }
    job
}

impl EditorTab {
    pub fn new() -> Self {
        let mut ed = EditorTab {
            text: STARTER.into(),
            saved: STARTER.into(),
            ask: None,
            ask_new: false,
            name: "my_system".into(),
            base_dir: None,
            template: Template::Blank,
            plant: None,
            info: vec![Item::Note("Press ⚙ Compile & preview to check the model.".into())],
            view: View3D::new("edit3d"),
            msg: None,
            fail_status: None,
        };
        ed.compile();
        ed.msg = None;
        ed
    }

    /// The text differs from the one last loaded or saved (screenshot runs never ask).
    pub fn unsaved(&self) -> bool {
        self.text != self.saved && std::env::var_os("MUJOCO_LAB_SCREENSHOT").is_none()
    }

    /// Ask Save… / Don't save / Cancel before `a` loses unsaved text: true when asked (`a` waits).
    pub fn guard(&mut self, a: Ask) -> bool {
        if !self.unsaved() {
            return false;
        }
        self.ask = Some(a);
        self.ask_new = true;
        true
    }

    /// Text sent from KinetusLab's diagram: true when it is shown now, false when the question comes first.
    pub fn send(&mut self, name: &str, xml: String) -> bool {
        if xml != self.text && self.guard(Ask::Text(name.to_string(), xml.clone())) {
            return false;
        }
        self.load_text(name, xml);
        true
    }

    /// The Save changes? question, as KinetusLab's for the diagram. True when the answer lets the
    /// program quit.
    pub fn ask_ui(&mut self, ctx: &egui::Context, shared: &mut Shared) -> bool {
        let Some(a) = self.ask.clone() else { return false };
        // the code editor must not get the Enter or Escape that answers
        if std::mem::take(&mut self.ask_new) {
            ctx.memory_mut(|m| if let Some(f) = m.focused() { m.surrender_focus(f) });
        }
        let mut answer = None;
        egui::Modal::new(egui::Id::new("ask_save_mjcf")).show(ctx, |ui| {
            ui.set_max_width(440.0);
            ui.label(RichText::new(format!("Save changes to '{}' in the Model Editor?", self.name)).strong().size(16.0));
            ui.add_space(4.0);
            ui.label(match a {
                Ask::Quit => "KinetusLab is closing: the Model Editor's text is lost if it is not saved.",
                Ask::Text(..) => "The MJCF of the diagram replaces the text in the Model Editor: changes that are not saved are lost.",
                _ => "The model you load next replaces the text in the Model Editor: changes that are not saved are lost.",
            });
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                let save = egui::Button::new(RichText::new("💾 Save…").strong().color(super::theme::on_fill(pal().ok))).fill(pal().ok);
                if ui.add(save).clicked() || ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                    answer = Some(1);
                }
                if ui.button("Don't save").clicked() {
                    answer = Some(2);
                }
                if ui.button("Cancel").clicked() || ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                    answer = Some(0);
                }
            });
        });
        let Some(answer) = answer else { return false };
        self.ask = None;
        match answer {
            1 if self.save_dialog(shared) => self.proceed(a, shared),
            2 => self.proceed(a, shared),
            // Cancel, or nothing was saved: the text stays
            _ => false,
        }
    }

    /// Do what was asked for; true: quit.
    fn proceed(&mut self, a: Ask, shared: &mut Shared) -> bool {
        match a {
            Ask::Template => self.load_template(&shared.registry),
            Ask::Open => self.open_dialog(shared),
            Ask::Text(name, xml) => {
                self.load_text(&name, xml);
                shared.status = format!("KinetusLab: opened the generated MJCF of '{name}' here");
            }
            Ask::Quit => return true,
        }
        false
    }

    fn open_dialog(&mut self, shared: &mut Shared) {
        if let Some(p) = pick_mjcf() {
            match self.load_file(&p) {
                Ok(()) => shared.status = format!("Loaded {}", p.display()),
                Err(e) => shared.status = format!("Could not open: {e}"),
            }
        }
    }

    /// 💾 Save XML…; true when the file was written.
    fn save_dialog(&mut self, shared: &mut Shared) -> bool {
        let dialog = rfd::FileDialog::new().set_file_name(format!("{}.xml", self.name)).add_filter("MuJoCo MJCF", &["xml"]);
        dialog.save_file().is_some_and(|p| self.save_to(&p, shared))
    }

    fn save_to(&mut self, p: &Path, shared: &mut Shared) -> bool {
        match std::fs::write(p, &self.text) {
            Ok(()) => {
                self.saved = self.text.clone();
                shared.status = format!("Saved {}", p.display());
                true
            }
            Err(e) => {
                shared.status = format!("Could not save: {e}");
                false
            }
        }
    }

    /// Show MJCF text (e.g. generated by the System Builder) and compile it.
    pub fn load_text(&mut self, name: &str, xml: String) {
        self.saved = xml.clone();
        self.text = xml;
        self.name = name.to_string();
        self.base_dir = None;
        self.compile();
    }

    pub fn load_file(&mut self, path: &Path) -> Result<(), String> {
        let xml = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
        self.saved = xml.clone();
        self.text = xml;
        // the name the XML gives the model (<mujoco model="…">), else the file's name
        self.name = model_attr(&self.text).or_else(|| path.file_stem().map(|s| s.to_string_lossy().to_string()))
            .unwrap_or("model".into());
        self.base_dir = path.parent().map(Path::to_path_buf);
        self.compile();
        Ok(())
    }

    fn load_template(&mut self, reg: &Registry) {
        match &self.template {
            Template::Blank => {
                self.text = STARTER.into();
                self.saved = self.text.clone();
                self.name = "my_system".into();
                self.base_dir = None;
            }
            Template::Builtin(k) => {
                let sd = models::system(k).unwrap();
                self.text = (sd.build_xml)(&sd.defaults());
                self.saved = self.text.clone();
                self.name = format!("my_{k}");
                self.base_dir = None;
            }
            Template::Custom(n) => {
                if let Some(e) = reg.get(n) {
                    self.text = e.xml.clone();
                    self.saved = self.text.clone();
                    self.name = e.name.clone();
                    self.base_dir = e.base_dir.clone();
                }
            }
        }
        self.compile();
    }

    fn compile(&mut self) {
        match Plant::new(&self.text, &self.name, None, self.base_dir.clone(), None) {
            Ok(p) => {
                let p = Arc::new(p);
                self.view.set_plant(&p);
                self.info = summary(&p);
                self.msg = Some((true, "Compiled successfully.".into()));
                self.plant = Some(p);
            }
            Err(e) => {
                // the message is shown once, above the editor (F97)
                // F217: the preview says it once ("No preview: fix the error shown above (line 3)")
                self.fail_status = Some(match error_line(&e) {
                    Some(n) => format!("Compile failed (line {n})"),
                    None => "Compile failed".into(),
                });
                self.msg = Some((false, e));
                self.info = vec![];
                // the 3-D preview would still show the last model that compiled: clear it
                self.plant = None;
            }
        }
    }

    pub fn ui(&mut self, ui: &mut Ui, shared: &mut Shared) {
        if let Some(s) = self.fail_status.take() {
            shared.status = s;
        }
        let reg_names: Vec<String> = shared.registry.entries.iter().map(|e| e.name.clone()).collect();
        egui::Panel::top("editor_tools").show(ui, |ui| {
            ui.add_space(3.0);
            ui.horizontal_wrapped(|ui| {
                super::common::toolbar_style(ui);
                ui.label("Start from:");
                let label = match &self.template {
                    Template::Blank => "Blank template".to_string(),
                    Template::Builtin(k) => format!("Built-in: {}", models::system(k).unwrap().name),
                    Template::Custom(n) => format!("Custom: {n}"),
                };
                egui::ComboBox::from_id_salt("ed_tpl").width(240.0).selected_text(label).show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.template, Template::Blank, "Blank template");
                    for sd in models::systems() {
                        ui.selectable_value(&mut self.template, Template::Builtin(sd.key), format!("Built-in: {}", sd.name));
                    }
                    for n in &reg_names {
                        ui.selectable_value(&mut self.template, Template::Custom(n.clone()), format!("Custom: {n}"));
                    }
                });
                if ui.button("Load template").clicked() && !self.guard(Ask::Template) {
                    self.load_template(&shared.registry);
                }
                ui.separator();
                if ui.button("📂 Open model (MJCF)…").clicked() && !self.guard(Ask::Open) {
                    self.open_dialog(shared);
                }
                if ui.button("💾 Save XML…").clicked() {
                    self.save_dialog(shared);
                }
                ui.separator();
                if big_button(ui, "⚙ Compile & preview") {
                    self.compile();
                }
            });
            ui.horizontal_wrapped(|ui| {
                super::common::toolbar_style(ui);
                ui.label("Name:");
                ui.add(egui::TextEdit::singleline(&mut self.name).desired_width(170.0));
                let valid = !self.name.is_empty() && self.name.chars().all(|c| c.is_alphanumeric() || c == '_' || c == '-');
                if ui.add_enabled(valid, egui::Button::new("➕ Add to system list")).on_hover_text(
                    "Compile and store the model in user_models; it then appears in the Analysis window's SYSTEM card list").clicked() {
                    self.compile();
                    if self.msg.as_ref().is_some_and(|m| m.0) {
                        shared.status = match shared.registry.add(&self.name, &self.text, self.base_dir.clone()) {
                            Ok(kept) => { self.saved = self.text.clone(); format!("Added '{}' to the system list ({}){}", self.name, shared.registry.dir.display(), super::common::kept_text(&kept)) }
                            Err(e) => format!("Could not store model: {e}"),
                        };
                    }
                }
                let exists = shared.registry.get(&self.name).is_some();
                if ui.add_enabled(exists, egui::Button::new("🗑 Remove from list")).clicked() {
                    shared.status = match shared.registry.remove(&self.name) {
                        Ok(kept) => format!("Removed '{}'{}", self.name, super::common::kept_text(&kept)),
                        Err(e) => format!("Could not remove '{}': {e}", self.name),
                    };
                }
                if ui.button("Open in MuJoCo viewer").clicked() {
                    shared.status = match launch_external_viewer(&self.text, self.base_dir.as_deref()) {
                        Ok(()) => "Launched MuJoCo simulate".into(),
                        Err(e) => format!("Viewer: {e}"),
                    };
                }
                if let Some(d) = &self.base_dir {
                    ui.label(RichText::new(format!("assets relative to {}", d.display())).small().weak());
                }
            });
            if let Some((ok, m)) = &self.msg {
                ui.colored_label(if *ok { pal().ok } else { pal().bad }, m);
            }
            ui.add_space(3.0);
        });

        let w = ui.available_width();
        egui::Panel::right("editor_preview").resizable(true).default_size((w * 0.45).clamp(300.0, 600.0))
            .min_size(260.0).max_size((w - 260.0).max(260.0)).show(ui, |ui| {
            let h = (ui.available_height() * 0.5).max(220.0);
            if self.plant.is_some() {
                self.view.ui(ui, h, false);
            } else {
                let (r, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), h), egui::Sense::hover());
                ui.painter().rect_filled(r, 4.0, ui.visuals().extreme_bg_color);
                let line = self.msg.as_ref().filter(|m| !m.0).and_then(|m| error_line(&m.1));
                let text = match line {
                    Some(n) => format!("No preview: fix the error shown above (line {n})"),
                    None => "No preview: fix the error shown above".to_string(),
                };
                ui.painter().text(r.center(), egui::Align2::CENTER_CENTER, text, FontId::proportional(14.0), pal().bad);
            }
            ui.separator();
            egui::ScrollArea::vertical().id_salt("ed_info").auto_shrink(false).show(ui, |ui| {
                show_info(ui, &self.info, "ed_info");
            });
        });

        egui::CentralPanel::default().show(ui, |ui| {
            // line numbers, and the line a compile error points at tinted (F110)
            let mark = self.msg.as_ref().filter(|m| !m.0).and_then(|m| error_line(&m.1));
            super::jl_syntax::code_editor_ex(ui, &mut self.text, "ed_scroll", 13.5, &highlight, mark, &Default::default());
        });
    }
}

/// The XML line a MuJoCo compile error points at ("… line 12 …"), if any.
pub fn error_line(e: &str) -> Option<usize> {
    super::common::error_line(e, None)
}

/// The model attribute of `<mujoco model="…">`, if the XML has one.
fn model_attr(xml: &str) -> Option<String> {
    let i = xml.find("<mujoco")?;
    let tag = &xml[i..i + xml[i..].find('>')?];
    let j = tag.find("model")? + 5;
    let rest = tag[j..].trim_start().strip_prefix('=')?.trim_start();
    let q = rest.chars().next().filter(|c| *c == '"' || *c == '\'')?;
    let v = &rest[1..1 + rest[1..].find(q)?];
    (!v.trim().is_empty()).then(|| v.trim().to_string())
}

fn summary(p: &Plant) -> Vec<Item> {
    let m = &p.model;
    let mut it = vec![Item::H(format!("Model '{}'", p.name))];
    it.push(table(&["quantity", "value"], vec![
        vec!["bodies".into(), (m.nbody() - 1).to_string().into()],
        vec!["nq (positions) / nv (DoF)".into(), format!("{} / {}", m.nq(), m.nv()).into()],
        vec!["nu (actuators) / na (activations)".into(), format!("{} / {}", m.nu(), m.na()).into()],
        vec!["state dimension nx = 2nv + na".into(), p.nx.to_string().into()],
        vec!["sensors (scalar outputs)".into(), m.nsensordata().to_string().into()],
        vec!["timestep / integrator".into(), format!("{} s / {}", fmt(m.timestep()), m.integrator_name()).into()],
    ]));
    it.push(Item::P(format!("Inputs: {}", if p.inputs.is_empty() { "(none — add an <actuator>)".into() } else { p.inputs.join(", ") })));
    it.push(Item::P(format!("Outputs: {}", p.output_names().join(", "))));
    let j: Vec<String> = p.joints.iter().map(|j| format!("{} ({})", j.name, if j.hinge { "hinge" } else { "slide" })).collect();
    it.push(Item::P(format!("1-DoF joints: {}", if j.is_empty() { "none".into() } else { j.join(", ") })));
    if p.inputs.is_empty() {
        it.push(Item::Warn("Without actuators only free responses can be studied.".into()));
    }
    it.push(Item::Note("Add the model to the system list to analyse it in the Analysis window.".into()));
    it
}

#[cfg(test)]
impl EditorTab {
    /// The text, as typing changes it.
    pub(super) fn text_mut(&mut self) -> &mut String {
        &mut self.text
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// B5: the preview of a new model has a sky (a black or white background otherwise).
    #[test]
    fn the_blank_template_has_a_sky() {
        let ed = EditorTab::new();
        assert!(ed.plant.as_ref().unwrap().model.has_skybox());
        let bare = Plant::new("<mujoco><worldbody><body><joint/><geom size=\".1\"/></body></worldbody></mujoco>", "bare", None, None, None).unwrap();
        assert!(!bare.model.has_skybox());
    }

    /// B2: what is loaded or saved is not asked about; a changed text is, until it is saved.
    #[test]
    fn only_unsaved_text_is_asked_about() {
        let dir = std::env::temp_dir().join(format!("kl_editor_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let reg = Registry::new(dir.join("list"));
        let mut ed = EditorTab::new();
        for t in [Template::Blank, Template::Builtin(models::systems()[0].key)] {
            ed.template = t;
            ed.load_template(&reg);
            assert!(!ed.guard(Ask::Quit), "an untouched template asks");
        }
        ed.text.push_str("<!-- typed -->");
        for a in [Ask::Template, Ask::Open, Ask::Quit, Ask::Text("d".into(), STARTER.into())] {
            assert!(ed.guard(a.clone()) && ed.ask == Some(a));
        }
        let file = dir.join("m.xml");
        assert!(!ed.save_to(&dir, &mut shared_stub(&dir)), "a folder is not a file");
        assert!(ed.unsaved(), "a failed save must not count");
        assert!(ed.save_to(&file, &mut shared_stub(&dir)));
        assert!(!ed.unsaved() && std::fs::read_to_string(&file).unwrap() == ed.text);
        // a file as it was opened
        std::fs::write(&file, "<mujoco>\r\n</mujoco>\r\n").unwrap();
        ed.load_file(&file).unwrap();
        assert!(!ed.unsaved());
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn shared_stub(dir: &Path) -> Shared {
        Shared { registry: Registry::new(dir.join("list")), status: String::new(), to_editor: None, follow_builder: false, analysis_empty: true,
                 model: SharedModel::new(), pick: Default::default(), loop_spec: super::super::loop_diagram::LoopSpec::new(), julia: super::super::julia_run::JuliaHost::new(),
                 timing: Default::default(), link: Default::default(), app_req: vec![], open: [false; 3] }
    }
}
