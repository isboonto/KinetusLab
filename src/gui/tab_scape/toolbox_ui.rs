//! Toolboxes in the window: their blocks in the Library and in Quick insert, Save to Library on a
//! subsystem, and their examples in the New model / Examples window (the files: `crate::toolbox`).
use super::*;
use crate::toolbox::{self, ToolBlock, Toolbox};
use std::path::{Path, PathBuf};

/// The toolboxes as last read, and what the user is doing with them.
pub struct Tools {
    /// also those that come with the program
    pub built_in: bool,
    pub user: PathBuf,
    /// where earlier versions saved them, read too
    pub old: Vec<PathBuf>,
    pub list: Vec<Toolbox>,
    read: bool,
    focused: bool,
    /// a block clicked in the Library, for the canvas to add at the middle of the view
    pub add: Option<PathBuf>,
    pub save: Option<SaveBlock>,
    /// the toolbox folder saved to last
    last: Option<PathBuf>,
}

/// The Save to Library window.
#[derive(Clone)]
pub struct SaveBlock {
    path: Vec<u32>,
    id: u32,
    pub name: String,
    pub about: String,
    masked: bool,
    /// None: a new toolbox called `new_box`
    pub to: Option<PathBuf>,
    pub new_box: String,
    err: Option<String>,
}

/// What is dragged from the Library: the block's file and name.
#[derive(Clone)]
pub struct ToolDrag(pub PathBuf, pub String);

impl Default for Tools {
    fn default() -> Self {
        let (user, old) = toolbox::user_places();
        Tools { built_in: true, user, old, list: vec![], read: false, focused: true,
                add: None, save: None, last: None }
    }
}

impl Tools {
    pub fn refresh(&mut self) {
        self.list = if self.built_in { toolbox::built_in() } else { vec![] };
        self.list.extend(toolbox::load_all(&self.user, &self.old));
        self.read = true;
    }

    /// Where the toolbox called `name` is saved to: a folder of that name that is already there
    /// (also in an earlier version's place), else a new one in the user's folder.
    fn box_dir(&self, name: &str) -> PathBuf {
        let new = self.user.join(name.trim());
        if new.is_dir() {
            return new;
        }
        let same = |d: &Path| d.file_name().is_some_and(|n| n.to_string_lossy().to_lowercase() == name.trim().to_lowercase());
        self.list.iter().find(|t| !t.built_in && same(&t.dir)).map(|t| t.dir.clone()).unwrap_or(new)
    }

    /// Read the folders the first time, and again when the user comes back to the window (from
    /// Explorer, say, where a toolbox was just copied into the folder).
    pub fn keep_fresh(&mut self, ctx: &egui::Context) {
        let focused = ctx.input(|i| i.focused);
        if !self.read || (focused && !self.focused) {
            self.refresh();
        }
        self.focused = focused;
    }

    pub fn block(&self, path: &Path) -> Option<&ToolBlock> {
        self.list.iter().flat_map(|t| &t.blocks).find(|b| b.path == path)
    }

    pub fn with_examples(&self) -> Vec<&Toolbox> {
        self.list.iter().filter(|t| !t.examples.is_empty()).collect()
    }

    /// The blocks Quick insert offers for `q`: those with a word of their name that starts so.
    pub fn quick(&self, q: &str) -> Vec<(PathBuf, String, String, String)> {
        let q = q.trim().to_lowercase();
        self.list.iter().flat_map(|t| t.blocks.iter().map(move |b| (t, b)))
            .filter(|(_, b)| q.is_empty() || b.name.to_lowercase().split(|c: char| !c.is_alphanumeric()).any(|w| w.starts_with(&q))
                             || b.name.to_lowercase().starts_with(&q))
            .map(|(t, b)| (b.path.clone(), b.name.clone(), b.about.clone(), t.info.name.clone())).collect()
    }
}

fn open_folder(dir: &Path) {
    if std::env::var_os("MUJOCO_LAB_NO_BROWSER").is_some() {
        eprintln!("OPEN {}", dir.display());
    } else {
        let _ = std::process::Command::new("explorer").arg(dir).spawn();
    }
}

impl ScapeTab {
    /// The Library's Toolboxes section; returns whether it showed a block (for "No block matches").
    pub(super) fn toolbox_section(&mut self, ui: &mut Ui, q: &str, two: bool) -> bool {
        let shown: Vec<&Toolbox> = self.tools.list.iter()
            .filter(|t| q.is_empty() || t.blocks.iter().any(|b| b.matches(q))).collect();
        if shown.is_empty() && !q.is_empty() {
            return false;
        }
        let col = sub_colour();
        let head = egui::Frame::NONE.inner_margin(egui::Margin { left: 8, right: 4, top: 3, bottom: 3 }).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.label(RichText::new("Toolboxes").strong().size(15.0).color(col));
                ui.label(RichText::new("ready-made and your own").small().weak());
            });
        }).response;
        ui.painter().rect_filled(Rect::from_min_size(head.rect.min, vec2(3.0, head.rect.height())), 1.0, col);
        head.on_hover_text("Folders of blocks, as MATLAB's toolboxes: the ones that come with KinetusLab, and your own. A model keeps \
                            its own copy of a block, so it also opens where the toolbox is not installed.");
        ui.add_space(2.0);
        let (mut add, mut show_file) = (None, None);
        for t in shown {
            let title = egui::CollapsingHeader::new(RichText::new(&t.info.name).strong()).id_salt(("toolbox", &t.dir))
                .default_open(true).open(if q.is_empty() { None } else { Some(true) }).show(ui, |ui| {
                let full = ui.available_width();
                let half = ((full - 4.0) / 2.0 - 1.0).floor();
                let blocks: Vec<&ToolBlock> = t.blocks.iter().filter(|b| b.matches(q)).collect();
                let painter = ui.painter().clone();
                let wide = |b: &ToolBlock| !two || widest_word(&painter, &b.name, 11.5) > half - 39.0;
                let mut rows: Vec<Vec<&ToolBlock>> = vec![];
                for b in blocks {
                    match rows.last_mut() {
                        Some(r) if r.len() == 1 && !wide(r[0]) && !wide(b) => r.push(b),
                        _ => rows.push(vec![b]),
                    }
                }
                if t.blocks.is_empty() && t.problems.is_empty() {
                    ui.label(RichText::new("No blocks in it yet.").small().weak());
                }
                for row in rows {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        for b in row {
                            let w = if !two { full.min(200.0) } else if wide(b) { full } else { half };
                            let r = tool_tile(ui, b, w);
                            if r.clicked() {
                                add = Some(b.path.clone());
                            }
                            if t.built_in {
                                continue;
                            }
                            r.context_menu(|ui| {
                                if ui.button("📂 Show its file").on_hover_text("A block is one .kinetus file: delete the file to remove \
                                                                                it from the Library").clicked() {
                                    show_file = b.path.parent().map(|p| p.to_path_buf());
                                    ui.close();
                                }
                            });
                        }
                    });
                }
                if q.is_empty() && !t.problems.is_empty() {
                    let n = t.problems.len();
                    ui.label(RichText::new(format!("⚠ {n} file{} could not be used", if n == 1 { "" } else { "s" })).small().color(pal().warn))
                        .on_hover_text(t.problems.join("\n"));
                }
            });
            let i = &t.info;
            let mut tip = vec![format!("{}{}", i.name, if i.version.is_empty() { String::new() } else { format!("  {}", i.version) })];
            tip.extend([&i.description, &i.author, &i.licence].into_iter().filter(|s| !s.trim().is_empty()).cloned());
            tip.push(if t.built_in { "Comes with KinetusLab".into() } else { t.dir.display().to_string() });
            title.header_response.on_hover_text(tip.join("\n"));
        }
        if q.is_empty() {
            if !self.tools.list.iter().any(|t| !t.built_in) {
                ui.label(RichText::new("Your own: right-click a subsystem on the canvas ▸ Save to Library…").small().weak());
            }
            ui.horizontal(|ui| {
                let mut tip = format!("Open the folder with your toolboxes. To add one, copy its folder here:\n{}", self.tools.user.display());
                let earlier: Vec<String> = self.tools.old.iter().filter(|d| self.tools.list.iter().any(|t| t.dir.parent() == Some(d.as_path())))
                    .map(|d| d.display().to_string()).collect();
                if !earlier.is_empty() {
                    tip += &format!("\nAlso read, as an earlier version saved them there:\n{}", earlier.join("\n"));
                }
                if ui.small_button("📂 My toolboxes").on_hover_text(tip).clicked() {
                    match std::fs::create_dir_all(&self.tools.user) {
                        Ok(()) => show_file = Some(self.tools.user.clone()),
                        Err(e) => self.msg = Some((false, format!("Could not make {}: {e}", self.tools.user.display()))),
                    }
                }
                if ui.small_button("⟳ Refresh").on_hover_text("Read the toolbox folders again").clicked() {
                    self.tools.refresh();
                }
            });
        }
        if let Some(d) = show_file {
            open_folder(&d);
        }
        if add.is_some() {
            self.tools.add = add;
        }
        ui.add_space(6.0);
        true
    }

    /// Add the toolbox block in `file`, its middle at `at` (diagram coordinates); what the status bar says.
    pub fn add_tool(&mut self, file: &Path, at: Vec2) -> Option<String> {
        if self.locked() {
            return Some(self.refuse_edit());
        }
        let path = self.path.clone();
        let (clip, label) = self.tools.block(file).map(|b| (b.clip_for(&self.diagram, &path), b.name.clone()))?;
        let b = clip.blocks.first()?;
        let c = at - vec2(b.width(), b.height()) / 2.0;
        let off = [(c.x / 10.0).round() * 10.0 - b.pos[0], (c.y / 10.0).round() * 10.0 - b.pos[1]];
        let done = self.diagram.paste_copied(&path, &clip, off);
        let id = *done.ids.first()?;
        self.sel = Some(Sel::Block(id));
        self.multi.clear();
        self.dirty = true;
        let mut said = format!("Added {} ({label})", self.cur().block(id)?.name);
        if !done.added.is_empty() {
            said += &format!("  ·  added model parameter{} {}", if done.added.len() == 1 { "" } else { "s" }, done.added.join(", "));
        }
        if !done.differ.is_empty() {
            let l: Vec<String> = done.differ.iter().map(|(n, x, y)| format!("{n} = {} (the toolbox has {})", crate::core::fmt_num(*x),
                                                                              crate::core::fmt_num(*y))).collect();
            let m = format!("Check the added block: it uses this model's {}", l.join(", "));
            said += &format!("  ·  ⚠ {m}");
            self.msg = Some((false, m));
        }
        Some(said)
    }

    /// Save to Library… on the selected subsystem.
    pub fn ask_save_block(&mut self) {
        let Some((id, _)) = self.selected_sub() else {
            self.msg = Some((false, "Select one subsystem first: Ctrl+G groups the selected blocks into one".into()));
            return;
        };
        self.tools.refresh();
        let Some(b) = self.cur().block(id) else { return };
        let mask = match &b.kind { BKind::Subsystem { mask, .. } => mask.clone(), _ => None };
        if let Some(j) = toolbox::julia_block(&Diagram { blocks: vec![b.clone()], ..Default::default() }) {
            self.msg = Some((false, format!("'{}' cannot go in the Library yet: its Julia Function block '{j}' keeps its code in a separate file",
                                            b.name)));
            return;
        }
        let own: Vec<&Toolbox> = self.tools.list.iter().filter(|t| !t.built_in).collect();
        let to = self.tools.last.clone().filter(|l| own.iter().any(|t| t.dir == *l)).or_else(|| own.first().map(|t| t.dir.clone()));
        self.tools.save = Some(SaveBlock { path: self.path.clone(), id, name: b.name.clone(), masked: mask.is_some(),
                                           about: mask.map(|m| m.description).unwrap_or_default(), to, new_box: "My blocks".into(), err: None });
    }

    pub(super) fn save_block_window(&mut self, ctx: &egui::Context) {
        let Some(mut s) = self.tools.save.take() else { return };
        if self.diagram.at_path(&s.path).and_then(|d| d.block(s.id)).is_none() {
            return;
        }
        let boxes: Vec<(PathBuf, String)> = self.tools.list.iter().filter(|t| !t.built_in).map(|t| (t.dir.clone(), t.info.name.clone())).collect();
        let (mut open, mut go, mut cancel) = (true, false, false);
        egui::Window::new("Save to Library").id(Id::new("save_to_library")).open(&mut open).collapsible(false).resizable(false)
            .default_width(400.0).pivot(Align2::CENTER_CENTER).default_pos(ctx.content_rect().center()).show(ctx, |ui| {
            ui.label("Keep this subsystem in a toolbox, to use it in every model.");
            ui.add_space(4.0);
            egui::Grid::new("save_to_library_grid").num_columns(2).spacing([10.0, 8.0]).show(ui, |ui| {
                ui.label("Block name");
                ui.add(egui::TextEdit::singleline(&mut s.name).desired_width(280.0));
                ui.end_row();
                ui.label("Toolbox");
                let at = s.to.as_ref().and_then(|d| boxes.iter().find(|b| b.0 == *d)).map(|b| b.1.clone()).unwrap_or_else(|| "New toolbox…".into());
                egui::ComboBox::from_id_salt("save_to_library_box").width(280.0).selected_text(at).show_ui(ui, |ui| {
                    for (d, n) in &boxes {
                        ui.selectable_value(&mut s.to, Some(d.clone()), n).on_hover_text(d.display().to_string());
                    }
                    ui.selectable_value(&mut s.to, None, "New toolbox…");
                });
                ui.end_row();
                if s.to.is_none() {
                    ui.label("New toolbox name");
                    ui.add(egui::TextEdit::singleline(&mut s.new_box).desired_width(280.0));
                    ui.end_row();
                }
                if s.masked {
                    ui.label("Description");
                    ui.add(egui::TextEdit::multiline(&mut s.about).desired_width(280.0).desired_rows(3)
                        .hint_text("What it is, its inputs and outputs with units"));
                    ui.end_row();
                }
            });
            if !s.masked {
                ui.label(RichText::new("Tip: give it a mask first (Ctrl+M), and it gets an icon, a description and its own parameters.").small().weak());
            }
            let dir = s.to.clone().unwrap_or_else(|| self.tools.box_dir(&s.new_box));
            let bad = toolbox::name_problem(&s.name).map(|w| format!("Block name: {w}"))
                .or_else(|| toolbox::name_problem(&s.new_box).filter(|_| s.to.is_none()).map(|w| format!("Toolbox name: {w}")));
            let there = bad.is_none() && toolbox::block_path(&dir, &s.name).exists();
            if let Some(w) = bad.as_ref().or(s.err.as_ref()) {
                ui.label(RichText::new(format!("⚠ {w}")).color(pal().bad));
            } else if there {
                ui.label(RichText::new("⚠ The toolbox has a block with this name: it will be replaced. Models that use it keep their copy.").color(pal().warn));
            }
            ui.add_space(4.0);
            ui.separator();
            ui.horizontal(|ui| {
                let text = RichText::new(if there { "Replace" } else { "💾 Save" }).strong().color(crate::gui::theme::on_fill(pal().ok));
                go = ui.add_enabled(bad.is_none(), egui::Button::new(text).fill(pal().ok)).clicked();
                cancel = ui.button("Cancel").clicked();
            });
        });
        if go {
            match self.save_block_now(&s) {
                Ok(m) => {
                    self.msg = Some((true, m));
                    return;
                }
                Err(e) => s.err = Some(e),
            }
        }
        if open && !cancel && !ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.tools.save = Some(s);
        }
    }

    pub fn save_block_now(&mut self, s: &SaveBlock) -> Result<String, String> {
        let dir = match &s.to {
            Some(d) => d.clone(),
            None => match toolbox::name_problem(&s.new_box) {
                Some(w) => return Err(format!("Toolbox name: {w}")),
                None => self.tools.box_dir(&s.new_box),
            },
        };
        toolbox::save_block(&self.diagram, &s.path, s.id, &dir, &s.name, &s.about)?;
        self.tools.refresh();
        self.tools.last = Some(dir.clone());
        let boxed = self.tools.list.iter().find(|t| t.dir == dir).map(|t| t.info.name.clone()).unwrap_or_default();
        Ok(format!("Saved '{}' in the Library: Toolboxes ▸ {boxed}", s.name.trim()))
    }

    /// Open a toolbox's example: read-only, as the built-in ones (Save as… makes a copy to edit).
    pub fn open_tool_example(&mut self, file: &Path) {
        self.gallery = None;
        if self.guard(Pending::ToolExample(file.to_path_buf())) {
            return;
        }
        // one that comes with the program is not a file
        if let Some(x) = self.tools.list.iter().filter(|t| t.built_in).flat_map(|t| &t.examples).find(|x| x.path == file).cloned() {
            self.load(x.diagram);
            self.name = x.model;
            self.set_read_only(&x.name);
            self.msg = Some((true, format!("{}: press ▶ Run", x.name)));
            return;
        }
        self.open_path(file);
        if self.file.as_deref() == Some(file) {
            self.file = None;
            let name = file.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_default();
            self.set_read_only(&name);
            if self.load_notes.is_empty() {
                self.msg = Some((true, format!("{name}: press ▶ Run")));
            }
        }
    }

    /// Test hook MUJOCO_LAB_TOOL_EXAMPLE=<name>: open that toolbox example.
    pub fn hook_tool_example(&mut self, name: &str) {
        self.tools.refresh();
        match self.tools.list.iter().flat_map(|t| &t.examples).find(|x| x.name == name).map(|x| x.path.clone()) {
            Some(p) => self.open_tool_example(&p),
            None => eprintln!("MUJOCO_LAB_TOOL_EXAMPLE: no example '{name}'"),
        }
    }

    /// Test hook MUJOCO_LAB_TOOL_ADD=<name>[,<name>…]: add these toolbox blocks, one below the other.
    pub fn hook_tool_add(&mut self, names: &str) {
        self.tools.refresh();
        for (k, n) in names.split(',').enumerate() {
            let f = self.tools.list.iter().flat_map(|t| &t.blocks).find(|b| b.name == n.trim()).map(|b| b.path.clone());
            let said = f.and_then(|f| self.add_tool(&f, vec2(200.0, 120.0 + 180.0 * k as f32)));
            eprintln!("MUJOCO_LAB_TOOL_ADD: {}", said.unwrap_or_else(|| format!("no toolbox block '{n}'")));
        }
        self.fit_pending = true;
    }
}

/// A tile of the Library: it can be dragged (with `payload`), clicked and right-clicked. egui's own
/// `dnd_drag_source` only senses drags, so a click on a tile did nothing.
pub(super) fn lib_tile<P: std::any::Any + Send + Sync>(ui: &mut Ui, id: Id, payload: P, add: impl FnOnce(&mut Ui)) -> egui::Response {
    if ui.ctx().is_being_dragged(id) {
        egui::DragAndDrop::set_payload(ui.ctx(), payload);
        let layer = egui::LayerId::new(egui::Order::Tooltip, id);
        let r = ui.scope_builder(egui::UiBuilder::new().layer_id(layer), add).response;
        if let Some(p) = ui.ctx().pointer_interact_pos() {
            ui.ctx().transform_layer_shapes(layer, egui::emath::TSTransform::from_translation(p - r.rect.center()));
        }
        r
    } else {
        let r = ui.scope(add).response;
        ui.interact(r.rect, id, Sense::click_and_drag()).on_hover_cursor(egui::CursorIcon::Grab)
    }
}

/// A toolbox block in the Library: drag it to the canvas or click it.
fn tool_tile(ui: &mut Ui, b: &ToolBlock, w: f32) -> egui::Response {
    let id = Id::new(("toolbox_tile", &b.path));
    let r = lib_tile(ui, id, ToolDrag(b.path.clone(), b.name.clone()), |ui| {
        let (r, _) = ui.allocate_exact_size(vec2(w, 32.0), Sense::hover());
        let p = ui.painter_at(r);
        let kc = sub_colour();
        p.rect_filled(r, 4.0, blend(pal().canvas, kc, 0.13));
        p.rect_stroke(r, 4.0, Stroke::new(1.0, kc), StrokeKind::Inside);
        let icon = Rect::from_min_size(r.min + vec2(3.0, 4.0), vec2(28.0, 24.0));
        glyph(&p.with_clip_rect(icon.intersect(p.clip_rect())), &BType::Subsystem.default_kind(), icon, 0.62, false);
        let g = tile_name(&p, &b.name, 11.5, r.right() - icon.right() - 8.0);
        p.galley(pos2(icon.right() + 5.0, r.center().y - g.size().y / 2.0), g, pal().ink);
    });
    let about = if b.about.is_empty() { "A subsystem from a toolbox".to_string() } else { b.about.clone() };
    r.on_hover_text(format!("{}: {about}", b.name))
}
