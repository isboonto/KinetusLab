//! egui desktop application: one analysis workspace (graph tabs Time | Frequency | Linearisation |
//! Control around an embedded MuJoCo view) plus the Model Builder (Simscape style) and the Model Editor in their own windows.

pub mod about;
pub mod updates;
pub mod common;
pub mod diagram_pic;
pub mod ide;
pub mod ide_link;
pub mod ide_term;
pub mod jl_syntax;
pub mod julia_run;
pub mod last_run;
pub mod loop_diagram;
pub mod splash;
mod code_names;
mod tab_scape;
mod tab_editor;
mod tab_freq;
pub mod tab_julia;
pub mod taskbar;
mod tab_linear;
mod tab_mechanics;
mod tab_time;
pub mod pick;
pub mod response;
pub mod linear_model;
pub mod block_help;
pub mod tex;
pub mod theme;
pub mod view3d;
pub mod wire_route;

use std::sync::Arc;

use eframe::egui::{self, RichText, Ui, vec2};

use common::Registry;

/// State shared by all tabs.
pub struct Shared {
    pub registry: Registry,
    pub status: String,
    /// (name, MJCF) to open in the Model Editor (set by the Model Builder)
    pub to_editor: Option<(String, String)>,
    /// set by the Model Builder: switch the analysis tabs to follow its model
    pub follow_builder: bool,
    /// the Analysis window has no model yet (it starts empty until KinetusLab has one that builds,
    /// or a system is picked)
    pub analysis_empty: bool,
    /// the system all analysis tabs run
    pub model: common::SharedModel,
    /// what they analyse of it: the whole diagram or the plant, from which input to which output
    pub pick: pick::Pick,
    /// the Control page's loop (inputs, outputs, references, disturbances, Ts), shared by PID and Julia
    pub loop_spec: loop_diagram::LoopSpec,
    /// the Julia process the Control pages share (the PID runs in Julia too)
    pub julia: julia_run::JuliaHost,
    /// physics time step and record interval, for every page
    pub timing: loop_diagram::Timing,
    /// the Julia link (Julia drives the app through KinetusLab.jl's `connect_lab`)
    pub link: tab_julia::LinkInfo,
    /// KinetusLab's program buttons and Windows/Help menus ask the app for these ("analysis", "editor",
    /// "scopes", "julia", "guide", "keys", "about", "quit"; "time", "freq", "linear", "mechanics": that page)
    pub app_req: Vec<&'static str>,
    /// the Analysis window, the Model Editor and the Scopes are open (their buttons are highlighted)
    pub open: [bool; 3],
}

/// The graph tabs of the one analysis workspace.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Graph {
    Time,
    Freq,
    Linear,
    Control,
    Mechanics,
}

const GRAPHS: [(Graph, &str); 5] = [
    (Graph::Time, "⏱ Response"),
    (Graph::Freq, "〰 Frequency response"),
    (Graph::Linear, "∂ Linearisation"),
    (Graph::Control, "⨍ Control (Julia)"),
    // the last one, so Ctrl+4 stays the Control page
    (Graph::Mechanics, "⚖ Mechanics"),
];

/// Who computes the control on the Control tab: a Julia Editor script (the PID page was removed,
/// user 2026-12-14: the Analysis window is about the response from inputs to outputs).
#[derive(Clone, Copy, PartialEq, Eq)]
enum CtrlMode {
    Julia,
}

/// What the screenshot driver (MUJOCO_LAB_SCREENSHOT) captures, in order: tab0.png, tab1.png, …
#[derive(Clone, Copy, PartialEq, Eq)]
enum Shot {
    Page(Graph, CtrlMode),
    Builder,
    Editor,
    Scopes,
}

const SHOTS: [Shot; 8] = [
    Shot::Page(Graph::Time, CtrlMode::Julia),
    Shot::Page(Graph::Freq, CtrlMode::Julia),
    Shot::Page(Graph::Linear, CtrlMode::Julia),
    Shot::Page(Graph::Control, CtrlMode::Julia),
    Shot::Builder,
    Shot::Editor,
    Shot::Scopes,
    Shot::Page(Graph::Mechanics, CtrlMode::Julia),
];

fn scopes_vp() -> egui::ViewportId {
    egui::ViewportId::from_hash_of("mujoco_lab_scopes_window")
}

fn analysis_vp() -> egui::ViewportId {
    egui::ViewportId::from_hash_of("mujoco_lab_analysis_window")
}

fn editor_vp() -> egui::ViewportId {
    egui::ViewportId::from_hash_of("mujoco_lab_editor_window")
}

struct App {
    /// each window has its own status line (F96); `shared.status` is the Analysis window's while it
    /// draws, and is swapped with these while KinetusLab (the Builder) and the Editor draw
    status_builder: String,
    status_editor: String,
    graph: Graph,
    ctrl: CtrlMode,
    shared: Shared,
    time: tab_time::TimeTab,
    freq: tab_freq::FreqTab,
    /// the whole KinetusLab diagram on the Response and Frequency response pages
    diagram: response::DiagramResponse,
    linear: tab_linear::LinearTab,
    mechanics: tab_mechanics::MechanicsTab,
    builder: tab_scape::ScapeTab,
    editor: tab_editor::EditorTab,
    julia: tab_julia::JuliaTab,
    /// the Analysis window and the Model Editor open in their own OS windows (KinetusLab, the Builder,
    /// is the main window)
    show_analysis: bool,
    show_editor: bool,
    /// WP58 (U4): last autosave, and the autosaved models offered for recovery at start
    autosaved: std::time::Instant,
    /// the last try to take over the Julia link from a KinetusLab window that had it
    link_try: std::time::Instant,
    /// the main window's title as last set
    title: String,
    recover: Option<Vec<std::path::PathBuf>>,
    /// autosaves put off (Later): kept for the next start
    put_off: Vec<std::path::PathBuf>,
    /// a model was recovered in this window: the next one gets a window of its own
    recovered: bool,
    recover_err: Option<String>,
    /// bring a window to the front on its next frame
    focus_analysis: bool,
    focus_editor: bool,
    /// Ctrl+O in any window
    open_model_requested: bool,
    /// camera handed from the page just left to the page shown (same model, same viewpoint)
    cam_hand: Option<(String, crate::ffi::mjvCamera)>,
    /// the system shown before the main window started following the Model Builder (↩ back)
    show_guide: bool,
    show_about: bool,
    /// Help ▸ Updates…
    updates: updates::Updates,
    mj_version: String,
    /// debugging aid: MUJOCO_LAB_SCREENSHOT=<dir> saves one PNG per page/window and exits
    shot: Option<ShotState>,
    /// the physics time step the models were last built with (Shared::timing.physics_dt)
    applied_dt: f64,
    /// window geometry to save on exit (None while testing with a fixed size)
    geom: Option<WindowGeom>,
    remember_geom: bool,
    /// the Model Builder's (0) and Model Editor's (1) last geometry, and where they open (F109)
    geom_child: [Option<WindowGeom>; 2],
    child_init: [Option<(Option<[f32; 2]>, [f32; 2], bool)>; 2],
    show_keys: bool,
    /// the window whose Help menu opened the guide, the shortcuts or About
    help_vp: egui::ViewportId,
    /// File ▸ Quit in KinetusLab
    quit: bool,
    /// the close is confirmed (or nothing to ask): the next close request goes through
    close_ok: bool,
    /// ✕ on KinetusLab while other windows are open: the open windows, asking whether to close all
    close_ask: Option<Vec<&'static str>>,
    /// listens for Julia sessions
    link: crate::link::LinkServer,
    /// Julia sessions seen ending so far (the Julia page says when the last one ended)
    link_ended: usize,
    /// the shared model's name last seen (a change offers a new Julia script)
    seen_model: Option<String>,
    /// the model Julia itself loaded (no offer for it)
    julia_loaded: Option<String>,
    /// "Open a new Julia control script for <model>?" is shown for this model
    ask_script: Option<String>,
    /// the Model Builder's timing last copied to T / Ts, and the controller file last written
    builder_timing: Option<(f64, f64)>,
    builder_ctrl: Option<(std::path::PathBuf, String)>,
    /// the shared model's selection last seen (a saved Model Builder model opens in the Builder)
    seen_sel: Option<common::SysSel>,
    focus_scopes: bool,
    /// bring the main window to the front (Julia Editor's KinetusLab button, `SHOW main`)
    focus_main: bool,
}

struct ShotState {
    dir: std::path::PathBuf,
    idx: usize,
    frames: u32,
    requested: bool,
    image: Option<Arc<egui::ColorImage>>,
}

/// A screenshot that arrived for the viewport `ui` belongs to.
fn screenshot_event(ui: &Ui) -> Option<Arc<egui::ColorImage>> {
    ui.input(|i| i.raw.events.iter().find_map(|e| match e {
        egui::Event::Screenshot { image, .. } => Some(image.clone()),
        _ => None,
    }))
}

impl App {
    fn new(ctx: &egui::Context) -> App {
        setup_fonts(ctx);
        let theme = std::env::var("MUJOCO_LAB_THEME").ok().and_then(|t| theme::Theme::from_key(&t))
            .or_else(load_theme).unwrap_or(theme::Theme::Light);
        theme::apply(ctx, theme);
        // our own Ctrl+ / Ctrl− / Ctrl 0 (in the Builder Ctrl 0 is Fit), and the zoom is saved (F111)
        ctx.options_mut(|o| o.zoom_with_keyboard = false);
        if std::env::var_os("MUJOCO_LAB_SCREENSHOT").is_none() {
            if let Some(z) = read_settings().get("zoom").and_then(|v| v.as_f64()) {
                ctx.set_zoom_factor((z as f32).clamp(0.5, 2.5));
            }
        }
        // MUJOCO_LAB_SHOT_FROM=<n> starts the screenshots at tab<n>.png
        let first = std::env::var("MUJOCO_LAB_SHOT_FROM").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(0);
        let shot = std::env::var_os("MUJOCO_LAB_SCREENSHOT").map(|d| ShotState {
            dir: d.into(), idx: first.min(SHOTS.len() - 1), frames: 0, requested: false, image: None,
        });
        App {
            // the app opens on the Control page (block diagram + Julia)
            graph: Graph::Control,
            ctrl: CtrlMode::Julia,
            shared: Shared { registry: Registry::load(), status: "Ready".into(), to_editor: None, follow_builder: false, analysis_empty: true,
                             model: common::SharedModel::new(), pick: Default::default(), loop_spec: loop_diagram::LoopSpec::new(),
                             julia: julia_run::JuliaHost::new(), timing: loop_diagram::Timing::default(),
                             link: Default::default(), app_req: vec![], open: [false; 3] },
            time: tab_time::TimeTab::new(),
            freq: tab_freq::FreqTab::new(),
            diagram: response::DiagramResponse::new(),
            linear: tab_linear::LinearTab::new(),
            mechanics: tab_mechanics::MechanicsTab::new(),
            builder: tab_scape::ScapeTab::new(),
            editor: tab_editor::EditorTab::new(),
            julia: tab_julia::JuliaTab::new(),
            show_analysis: false,
            autosaved: std::time::Instant::now(),
            link_try: std::time::Instant::now(),
            title: String::new(),
            recover: start_session(),
            put_off: vec![],
            recovered: false,
            recover_err: None,
            status_builder: "Ready".into(),
            status_editor: "Ready".into(),
            show_editor: false,
            focus_analysis: false,
            focus_editor: false,
            open_model_requested: false,
            cam_hand: None,
            applied_dt: 0.0,
            show_guide: false,
            // MUJOCO_LAB_ABOUT=1 opens it at the start (screenshots)
            show_about: std::env::var_os("MUJOCO_LAB_ABOUT").is_some(),
            updates: updates::Updates::new(crate::update::Part::App),
            mj_version: crate::mj::version(),
            // N3: no memory of the windows' size and place; each start is full screen
            remember_geom: false,
            geom: None,
            geom_child: [None, None],
            child_init: [None, None],
            show_keys: false,
            help_vp: egui::ViewportId::ROOT,
            quit: false,
            close_ok: false,
            close_ask: std::env::var_os("MUJOCO_LAB_CLOSE_ASK").map(|_| vec!["Analysis", "Scopes"]),
            shot,
            seen_model: None,
            julia_loaded: None,
            ask_script: None,
            builder_timing: None,
            builder_ctrl: None,
            seen_sel: None,
            focus_scopes: false,
            focus_main: false,
            link: start_link(ctx),
            link_ended: 0,
        }
        .with_scenario()
        .with_first_shot()
    }

    /// Show what the first screenshot captures.
    fn with_first_shot(mut self) -> App {
        self.builder.name_first_model();
        if let Some(s) = &self.shot {
            match SHOTS[s.idx] {
                Shot::Page(g, c) => {
                    (self.graph, self.ctrl) = (g, c);
                    self.show_analysis = true;
                }
                Shot::Builder => {}
                Shot::Editor => self.open_editor(),
                Shot::Scopes => self.open_scopes(),
            }
        }
        self
    }

    /// Test hooks: MUJOCO_LAB_SYSTEM=<key> selects a built-in system in every page, and the KinetusLab
    /// hooks below (docs/guide/development.md: Tests).
    fn with_scenario(mut self) -> App {
        self.builder.clip_file = Some(clip_path());
        let want = std::env::var("MUJOCO_LAB_SYSTEM").ok();
        // MUJOCO_LAB_BUILDER=<template index> loads a Model Builder template (MUJOCO_LAB_SCAPE_RUN=1 also runs it)
        if let Some(i) = std::env::var("MUJOCO_LAB_BUILDER").ok().and_then(|v| v.parse::<usize>().ok()) {
            self.builder.load_template(i);
            // as a model opened by hand: the Analysis window follows it (WP1)
            self.shared.follow_builder |= self.builder.publish(&mut self.shared.registry);
        }
        // MUJOCO_LAB_EXAMPLE=<index> loads a Model Builder example (scape::examples)
        if let Some(i) = std::env::var("MUJOCO_LAB_EXAMPLE").ok().and_then(|v| v.parse::<usize>().ok()) {
            self.builder.load_example(i);
            self.shared.follow_builder |= self.builder.publish(&mut self.shared.registry);
        }
        // MUJOCO_LAB_GALLERY=<section> opens the New model / Examples window
        if let Some(i) = std::env::var("MUJOCO_LAB_GALLERY").ok().and_then(|v| v.parse::<usize>().ok()) {
            self.builder.show_gallery(i);
        }
        // MUJOCO_LAB_GALLERY_MODEL=<name> opens the first model of the New model / Examples window whose name has it
        if let Ok(n) = std::env::var("MUJOCO_LAB_GALLERY_MODEL") {
            if let Some(k) = crate::scape::gallery().iter().position(|m| m.1.contains(n.as_str())) {
                self.builder.open_gallery_item(k);
                self.shared.follow_builder |= self.builder.publish(&mut self.shared.registry);
            }
        }
        // MUJOCO_LAB_LAB=<index> loads a Virtual controls lab model (scape::labs)
        if let Some(i) = std::env::var("MUJOCO_LAB_LAB").ok().and_then(|v| v.parse::<usize>().ok()) {
            self.builder.load_lab(i);
            // as a lab opened by hand: the Analysis window follows it (F330)
            self.shared.follow_builder |= self.builder.publish(&mut self.shared.registry);
        }
        // MUJOCO_LAB_BLOCK_HELP=<block label, e.g. PID> opens that block's help page; =list the block reference
        if let Ok(v) = std::env::var("MUJOCO_LAB_BLOCK_HELP") {
            if v == "list" {
                self.builder.help.show_reference();
            } else if let Some(t) = crate::scape::LIBRARY.iter().flat_map(|g| g.1.iter()).find(|t| t.label().eq_ignore_ascii_case(&v)) {
                self.builder.help.show(*t);
                self.builder.help.list = std::env::var("MUJOCO_LAB_BLOCK_HELP_LIST").is_ok();
            }
        }
        // MUJOCO_LAB_DESIGN=<file> opens a model (.kinetus) or an old design (.design.json) in the Model Builder
        if let Ok(p) = std::env::var("MUJOCO_LAB_DESIGN") {
            self.builder.open_path(std::path::Path::new(&p));
            self.shared.follow_builder |= self.builder.publish(&mut self.shared.registry);
        }
        // MUJOCO_LAB_SCAPE_GROUP=<name,name,…> groups those Model Builder blocks into a subsystem
        // (MUJOCO_LAB_SCAPE_GROUP_OPEN=1 also opens it in a tab)
        // MUJOCO_LAB_SCAPE_FLIP=<name,name,…> flips those Model Builder blocks (Ctrl+I);
        // MUJOCO_LAB_SCAPE_EXPR="<block>|<field label>|<expression>" types an expression into a field
        // MUJOCO_LAB_CANVAS_WINDOW=<subsystem name or "model"> opens it in a canvas window
        // (MUJOCO_LAB_WIN_SHOT=<file.png> saves that window's screenshot)
        if let Ok(name) = std::env::var("MUJOCO_LAB_CANVAS_WINDOW") {
            self.builder.hook_canvas_window(&name);
        }
        if let Ok(names) = std::env::var("MUJOCO_LAB_SCAPE_FLIP") {
            self.builder.hook_flip(&names);
        }
        // MUJOCO_LAB_SCAPE_PARAM="b=300;wn=sqrt(k/m)" adds or changes model parameters (WP44)
        if let Ok(spec) = std::env::var("MUJOCO_LAB_SCAPE_PARAM") {
            self.builder.hook_param(&spec);
        }
        if let Ok(spec) = std::env::var("MUJOCO_LAB_SCAPE_EXPR") {
            self.builder.hook_expr(&spec);
        }
        // MUJOCO_LAB_SAVE=<file> saves the KinetusLab model there (File ▸ Save as… without the dialog)
        if let Ok(p) = std::env::var("MUJOCO_LAB_SAVE") {
            let m = self.builder.save_to(std::path::Path::new(&p));
            eprintln!("MUJOCO_LAB_SAVE: {m}");
        }
        // MUJOCO_LAB_EXPORT_JULIA=<folder> writes File ▸ Export as Julia code into <folder>/<name>_julia
        if let Ok(p) = std::env::var("MUJOCO_LAB_EXPORT_JULIA") {
            let m = self.builder.export_julia_to(std::path::Path::new(&p), false);
            eprintln!("MUJOCO_LAB_EXPORT_JULIA: {m}");
        }
        // MUJOCO_LAB_EDITOR_XML=<file> loads that MJCF into the Model Editor (which compiles it)
        if let Ok(f) = std::env::var("MUJOCO_LAB_EDITOR_XML") {
            let _ = self.editor.load_file(std::path::Path::new(&f));
        }
        // MUJOCO_LAB_SCAPE_FILTER=<text> types that into the Model Builder's library search
        if let Ok(f) = std::env::var("MUJOCO_LAB_SCAPE_FILTER") {
            self.builder.lib_filter = f;
        }
        // MUJOCO_LAB_LIB_ONLY=<k> shows only library k (scape::LIBRARIES, then Toolboxes)
        if let Some(k) = std::env::var("MUJOCO_LAB_LIB_ONLY").ok().and_then(|v| v.parse::<usize>().ok()) {
            self.builder.lib_only = Some(k);
        }
        // MUJOCO_LAB_TOOL_EXAMPLE=<name> opens that example of a toolbox
        if let Ok(n) = std::env::var("MUJOCO_LAB_TOOL_EXAMPLE") {
            self.builder.hook_tool_example(&n);
            self.shared.follow_builder |= self.builder.publish(&mut self.shared.registry);
        }
        // MUJOCO_LAB_TOOL_ADD=<name,name> adds these toolbox blocks
        if let Ok(n) = std::env::var("MUJOCO_LAB_TOOL_ADD") {
            self.builder.hook_tool_add(&n);
        }
        // MUJOCO_LAB_SCAPE_SELECT=<name> selects that Model Builder block (<name,name,…>: several)
        if let Ok(n) = std::env::var("MUJOCO_LAB_SCAPE_SELECT") {
            self.builder.hook_select(&n);
            // MUJOCO_LAB_SCAPE_LQR="q1 … ; R" / MUJOCO_LAB_SCAPE_MPC=1 press that block's design helper
            let lqr = std::env::var("MUJOCO_LAB_SCAPE_LQR").ok();
            self.builder.hook_design(lqr.as_deref(), std::env::var_os("MUJOCO_LAB_SCAPE_MPC").is_some());
            // MUJOCO_LAB_TOOL_SAVE=1: Save to Library… on it
            if std::env::var_os("MUJOCO_LAB_TOOL_SAVE").is_some() {
                self.builder.ask_save_block();
            }
        }
        if let Ok(names) = std::env::var("MUJOCO_LAB_SCAPE_GROUP") {
            self.builder.hook_group(&names, std::env::var_os("MUJOCO_LAB_SCAPE_GROUP_OPEN").is_some());
            self.builder.publish(&mut self.shared.registry);
        }
        // MUJOCO_LAB_SCAPE_RECT="x0,y0,x1,y1" selects the Model Builder blocks a rectangle (diagram
        // coordinates) touches; MUJOCO_LAB_SCAPE_MENU="<block|wire:Block.port|background>|<item>"
        // then chooses that item of the canvas menu, after any SCAPE_SELECT (WP47, F262)
        if let Ok(spec) = std::env::var("MUJOCO_LAB_SCAPE_RECT") {
            self.builder.hook_rect(&spec);
        }
        if let Ok(spec) = std::env::var("MUJOCO_LAB_SCAPE_MENU") {
            match self.builder.hook_menu(&spec) {
                Ok(s) => self.shared.status = s,
                Err(e) => eprintln!("{e}"),
            }
        }
        // MUJOCO_LAB_SCAPE_MASK_UI=dialog:<name> | editor:<name> | under:<name> opens a masked
        // subsystem's parameter dialog, its mask editor, or looks under its mask
        if let Ok(spec) = std::env::var("MUJOCO_LAB_SCAPE_MASK_UI") {
            self.builder.hook_mask_ui(&spec);
        }
        let sel = want.and_then(|k| if k == "builder" { return Some(common::SysSel::Builder) } else { match k.strip_prefix("custom:") {
            Some(n) => self.shared.registry.get(n).map(|_| common::SysSel::Custom(n.to_string())),
            None => crate::models::system(&k).map(|s| common::SysSel::Builtin(s.key)),
        }});
        if let Some(sel) = sel {
            self.time.sys.select(sel, &self.shared.registry);
            self.time.sys.push(&mut self.shared.model);
            self.shared.analysis_empty = false;
        }
        // MUJOCO_LAB_SIM_TIME=<s> sets the simulation time of the Response and the Control page
        if let Some(t) = std::env::var("MUJOCO_LAB_SIM_TIME").ok().and_then(|v| v.parse::<f64>().ok()) {
            self.shared.loop_spec.duration = t;
            self.time.on_plant(&self.shared.registry);
            self.time.set_duration(t);
        }
        // MUJOCO_LAB_TS=<s> sets the controller's sampling time, MUJOCO_LAB_PHYSICS_DT=<s> the physics step
        if let Some(t) = std::env::var("MUJOCO_LAB_TS").ok().and_then(|v| v.parse::<f64>().ok()) {
            self.shared.loop_spec.ts = t;
        }
        if let Some(t) = std::env::var("MUJOCO_LAB_PHYSICS_DT").ok().and_then(|v| v.parse::<f64>().ok()) {
            self.shared.timing.physics_dt = t;
        }
        // MUJOCO_LAB_BLOCK=reference selects the reference block of the closed-loop diagram
        if std::env::var("MUJOCO_LAB_BLOCK").as_deref() == Ok("reference") {
            self.shared.loop_spec.sel = loop_diagram::Block::Reference;
        }
        // MUJOCO_LAB_PAGE=freq|linear|mechanics|pid|julia opens that page (testing)
        match std::env::var("MUJOCO_LAB_PAGE").as_deref() {
            Ok("freq") => self.graph = Graph::Freq,
            Ok("linear") => self.graph = Graph::Linear,
            Ok("time") => self.graph = Graph::Time,
            Ok("mechanics") => self.graph = Graph::Mechanics,
            Ok("pid" | "julia") => (self.graph, self.ctrl) = (Graph::Control, CtrlMode::Julia),
            // as if Controller ▸ Julia Editor script were clicked: the page runs its script (test hook)
            Ok("julia_pick") => {
                (self.graph, self.ctrl) = (Graph::Control, CtrlMode::Julia);
                self.julia.start_on_show = true;
            }
            _ => {}
        }
        if ["MUJOCO_LAB_SYSTEM", "MUJOCO_LAB_PAGE", "MUJOCO_LAB_BLOCK"]
            .iter().any(|v| std::env::var_os(v).is_some()) {
            self.show_analysis = true;
        }
        // `kinetuslab --show analysis` opens that window (Julia Editor's program buttons when the app is not running)
        let args: Vec<String> = std::env::args().collect();
        if let Some(w) = args.iter().position(|a| a == "--show").and_then(|i| args.get(i + 1)) {
            let _ = self.show_window(&w.to_lowercase());
            self.focus_main = false;
        }
        // `kinetuslab model.kinetus` (a double-click on the file) opens the diagram;
        // `kinetuslab model.xml` opens the model in the editor
        // `--new`: a new window at New model; `--recover <autosave>`: a model saved before a crash
        if args.iter().any(|a| a == "--new") {
            self.builder.show_gallery(0);
        }
        if args.get(1).is_some_and(|a| a == "--recover") {
            if let Some(p) = std::env::args_os().nth(2) {
                self.recovered = self.builder.recover(std::path::Path::new(&p));
            }
        }
        let path = std::env::args_os().nth(1).map(std::path::PathBuf::from).filter(|p| p.is_file());
        if let Some(path) = path.as_ref().filter(|p| crate::scape::is_model_file(p)) {
            self.builder.open_path(path);
            self.shared.follow_builder |= self.builder.publish(&mut self.shared.registry);
        } else if let Some(path) = path {
            match self.editor.load_file(&path) {
                Ok(()) => {
                    self.open_editor();
                    self.shared.status = format!("Loaded {}", path.display());
                }
                Err(e) => self.shared.status = format!("Could not open {}: {e}", path.display()),
            }
        }
        self
    }

    /// A new physics time step: rebuild the model (every page follows the shared model).
    fn apply_physics_dt(&mut self) {
        let dt = self.shared.timing.physics_dt;
        // the header limits the step to 0.05–20 ms (and says so); never build with more
        let dt = if dt > 0.0 { dt.clamp(0.05e-3, 0.02) } else { dt };
        if dt == self.applied_dt {
            return;
        }
        self.applied_dt = dt;
        crate::core::set_physics_dt((dt > 0.0).then_some(dt));
        let reg = &self.shared.registry;
        let sys = match (self.graph, self.ctrl) {
            (Graph::Time, _) => &mut self.time.sys,
            (Graph::Freq, _) => &mut self.freq.sys,
            (Graph::Linear, _) => &mut self.linear.sys,
            (Graph::Mechanics, _) => &mut self.mechanics.sys,
            (Graph::Control, CtrlMode::Julia) => &mut self.julia.sys,
        };
        // the page's system card may not have seen the shared model yet: take it over first
        sys.sync(reg, &mut self.shared.model);
        sys.rebuild(reg);
        sys.push(&mut self.shared.model);
        self.shared.status = if dt > 0.0 {
            format!("Physics time step {} ms for every model", crate::core::fmt(dt * 1e3))
        } else {
            "Every model uses its own physics time step".into()
        };
    }

    /// Answer what Julia sent through the link (see `crate::link`).
    fn handle_link(&mut self, ctx: &egui::Context) {
        // another KinetusLab window had the link: take it over once that one is closed
        if self.link.error.is_some() && self.link_try.elapsed().as_secs() >= 3 {
            self.link_try = std::time::Instant::now();
            let l = start_link(ctx);
            if l.error.is_none() {
                self.link = l;
                self.link_ended = 0;
                self.status_builder = "Julia and Julia Editor now work with this KinetusLab window".into();
            }
        }
        if self.link.error.is_some() {
            // look again also when nothing moves in this window
            ctx.request_repaint_after(std::time::Duration::from_millis(3100));
        }
        let ended = self.link.ended();
        let mut last_end = self.shared.link.last_end.take();
        if ended > self.link_ended {
            self.link_ended = ended;
            last_end = Some(common::local_hms());
        }
        let reqs = self.link.poll();
        let received = self.shared.link.received || !reqs.is_empty();
        self.shared.link = tab_julia::LinkInfo { port: self.link.port, clients: self.link.clients(), error: self.link.error.clone(),
                                                 last_end, received };
        for req in reqs {
            use crate::link::LinkCmd;
            let r = match req.cmd.clone() {
                // the process id and port let Julia say which copy of the app it reached (F154)
                // F203: and the model, so a script that reached another copy of the app can tell
                LinkCmd::Hello => Ok(format!("KinetusLab {} pid={} port={} model={}", env!("CARGO_PKG_VERSION"),
                                             std::process::id(), self.link.port,
                                             self.shared.model.plant.as_ref().map_or("none".to_string(), |p| p.name.clone()))),
                LinkCmd::Model => self.link_model(),
                LinkCmd::Load { name, path, keep } => self.link_load(&name, &path, keep),
                LinkCmd::Status(text) => {
                    self.shared.status = text;
                    Ok(String::new())
                }
                // the Julia page's simulation time and sampling time (animate! uses them)
                LinkCmd::Timing => Ok(format!("{} {}", self.shared.loop_spec.duration, self.shared.loop_spec.ts)),
                // animate! asks every 0.25 s whether ■ Stop was pressed
                LinkCmd::Poll => Ok(self.julia.poll()),
                LinkCmd::Show(w) => self.show_window(&w),
                cmd => {
                    // the run of the Builder's model also drives the Builder's 3-D view and Scopes
                    let follows = self.shared.model.sel == common::SysSel::Builder
                        && matches!(cmd, LinkCmd::LiveBegin { .. } | LinkCmd::Live { .. } | LinkCmd::Frame { .. } | LinkCmd::Traj { .. });
                    // the run is over (animate! now sends its plots): To File and To Workspace blocks
                    if matches!(cmd, LinkCmd::SeriesClear) {
                        self.builder.finish_julia_sinks();
                    }
                    if follows {
                        self.builder.on_julia(&cmd);
                    } else if !self.show_analysis && self.shot.is_none() {
                        // plots and runs of another model are shown on the Analysis window's Julia page
                        self.show_analysis = true;
                    }
                    // states, trajectories and plots go to the Julia page
                    self.julia.sync(&mut self.shared);
                    let r = self.julia.on_link(cmd);
                    self.show_julia_page();
                    r
                }
            };
            req.answer(r);
        }
    }

    fn show_julia_page(&mut self) {
        if (self.graph, self.ctrl) != (Graph::Control, CtrlMode::Julia) && self.shot.is_none() {
            self.switch_page(Graph::Control, CtrlMode::Julia);
        }
    }

    /// MODEL: write the shared model's MJCF to a file Julia can load: in the app's settings folder, or
    /// next to the model's own file when it refers to meshes or textures by relative path.
    fn link_model(&mut self) -> Result<String, String> {
        self.julia.sync(&mut self.shared);
        let p = self.shared.model.plant.clone().ok_or_else(|| {
            self.shared.model.error.clone().unwrap_or_else(|| "the app has no valid model".into())
        })?;
        let own = settings_dir().join("julia_link");
        let dir = p.base_dir.clone().filter(|d| d.is_dir() && p.xml.contains("file=")).unwrap_or(own);
        let _ = std::fs::create_dir_all(&dir);
        // the file is named after the model ("cartpole.kinetuslab.xml", also for "cartpole (changed)
        // (Julia)"), so Julia's show_model! of a changed copy names it "cartpole (changed)" (F278)
        let stem = sanitize(file_stem_name(&p.name));
        let mut file = dir.join(format!("{stem}.kinetuslab.xml"));
        if std::fs::write(&file, &p.xml).is_err() {
            // a read-only model folder: use ours (relative mesh paths may then not resolve)
            let d = settings_dir().join("julia_link");
            let _ = std::fs::create_dir_all(&d);
            file = d.join(format!("{stem}.kinetuslab.xml"));
            std::fs::write(&file, &p.xml).map_err(|e| format!("could not write {}: {e}", file.display()))?;
        }
        Ok(format!("{}\t{}", file.display(), p.name))
    }

    /// LOAD: show this MJCF file on every page (a model for this run only, not stored). `keep`: the
    /// Julia page keeps its plotted series (comparing runs of two models).
    fn link_load(&mut self, name: &str, path: &str, keep: bool) -> Result<String, String> {
        let path = std::path::Path::new(path);
        let xml = std::fs::read_to_string(path).map_err(|e| format!("could not read {}: {e}", path.display()))?;
        // F278: the name as Julia wrote it ("cartpole (changed)"), only control characters dropped
        let clean: String = name.chars().filter(|c| !c.is_control()).take(80).collect();
        let clean = clean.trim();
        let name = format!("{} (Julia)", if clean.is_empty() { "model" } else { clean });
        self.shared.registry.add_temp(&name, &xml, path.parent().map(|d| d.to_path_buf()));
        let reg = &self.shared.registry;
        self.julia.sys.sync(reg, &mut self.shared.model);
        self.julia.sys.select(common::SysSel::Custom(name.clone()), reg);
        self.shared.analysis_empty = false;
        if let Some(e) = self.julia.sys.error.clone() {
            return Err(format!("the app could not load the model: {e}"));
        }
        self.julia.sys.push(&mut self.shared.model);
        self.julia.keep_series = keep;
        self.julia.sync(&mut self.shared);
        self.julia.keep_series = false;
        self.show_julia_page();
        self.shared.status = format!("Julia: showing {name}");
        self.julia_loaded = self.shared.model.plant.as_ref().map(|p| p.name.clone());
        Ok(String::new())
    }

    /// A different model was selected: ask whether to open a new Julia control script for it in
    /// Julia Editor (a new tab). Not for the first model, a model Julia loaded itself, or while Julia
    /// animates; "Don't ask again" turns it off (setting ask_julia_script, also on the Julia page).
    fn model_change_dialog(&mut self, ui: &mut Ui) {
        let name = self.shared.model.plant.as_ref().map(|p| p.name.clone());
        if name.is_some() && name != self.seen_model {
            let first = self.seen_model.is_none();
            self.seen_model = name.clone();
            let by_julia = std::mem::take(&mut self.julia_loaded).is_some_and(|j| Some(j) == name);
            // screenshot runs ask only with MUJOCO_LAB_ASK_SCRIPT=1 (which also asks for the first model)
            let hook = std::env::var_os("MUJOCO_LAB_ASK_SCRIPT").is_some();
            let quiet = (self.shot.is_some() && !hook) || (first && !hook) || by_julia || self.julia.live();
            let enabled = read_settings().get("ask_julia_script").and_then(|v| v.as_bool()).unwrap_or(true);
            self.ask_script = if quiet || !enabled { None } else { name.clone() };
        }
        let Some(model) = self.ask_script.clone() else { return };
        let mut answer: Option<bool> = None;
        let mut never = false;
        egui::Modal::new(egui::Id::new("ask_julia_script")).show(ui.ctx(), |ui| {
            ui.set_max_width(440.0);
            ui.label(RichText::new("New model selected").strong().size(16.0));
            ui.add_space(4.0);
            ui.label(format!("Open a new Julia control script for \u{201c}{model}\u{201d} in Julia Editor (in a new tab)?"));
            common::small_hint(ui, "The script connects to KinetusLab, reads this model and the simulation time / sampling time \
                            set on the Control \u{25b8} Julia page, and runs a PID with animate!. Scripts you already have are kept.");
            ui.add_space(6.0);
            ui.checkbox(&mut never, "Don't ask again (turn it back on in Control \u{25b8} Julia)");
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                let yes = egui::Button::new(RichText::new("\u{2a0d} New script in Julia Editor").strong().color(theme::on_fill(theme::pal().ok)))
                    .fill(theme::pal().ok);
                if ui.add(yes).clicked() {
                    answer = Some(true);
                }
                if ui.button("Not now").clicked() || ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                    answer = Some(false);
                }
            });
        });
        if never {
            write_setting("ask_julia_script", serde_json::Value::from(false));
        }
        match answer {
            Some(true) => {
                self.ask_script = None;
                self.julia.sync(&mut self.shared);
                self.shared.status = self.julia.new_script();
                self.show_julia_page();
            }
            Some(false) => self.ask_script = None,
            None if never => self.ask_script = None,
            None => {}
        }
    }

    /// Keep the Model Builder, the main window and Julia Editor on one model and one controller:
    /// * while the main window runs the Builder's model, T / Ts follow its stop time and time step and
    ///   its signal blocks are written as `<name>_controller.jl` next to the Julia scripts;
    /// * a model saved from the Builder (the system list) that is picked in the main window opens in
    ///   the Builder when it is linked and open.
    fn sync_builder(&mut self) {
        let sel = self.shared.model.sel.clone();
        if self.seen_sel.as_ref() != Some(&sel) {
            self.seen_sel = Some(sel.clone());
            if let common::SysSel::Custom(n) = &sel {
                let f = crate::scape::model_path(&self.shared.registry.dir, n);
                if f.is_file() && self.builder.model_name() != n {
                    if self.builder.open_saved(&f, false) {
                        self.builder.publish(&mut self.shared.registry);
                        self.shared.follow_builder = true;
                    } else {
                        // changed work: the Save question comes first, in KinetusLab's window
                        self.focus_main = true;
                    }
                }
            }
        }
        if sel != common::SysSel::Builder {
            return;
        }
        let reg = &self.shared.registry;
        if let Some(t) = reg.live_timing {
            if self.builder_timing != Some(t) {
                self.builder_timing = Some(t);
                self.shared.loop_spec.duration = t.0;
                self.shared.loop_spec.ts = t.1;
                // F277: the Open-loop page runs as long as the Builder model too
                self.time.set_duration(t.0);
            }
        }
        if let (Some((name, _)), Some(code)) = (&reg.live, &reg.live_controller) {
            let path = tab_julia::script_folder().join(format!("{name}_controller.jl"));
            if self.builder_ctrl.as_ref() != Some(&(path.clone(), code.clone())) {
                if std::fs::read_to_string(&path).ok().as_deref() != Some(code.as_str()) {
                    if let Err(e) = std::fs::write(&path, code) {
                        self.shared.status = format!("Could not write the Julia controller {}: {e}", path.display());
                    }
                }
                self.builder_ctrl = Some((path, code.clone()));
            }
        }
    }

    /// Open a window or main-window page by name (`SHOW <name>`, `--show <name>`).
    fn show_window(&mut self, what: &str) -> Result<String, String> {
        match what {
            // KinetusLab (the diagram) is the main window; "builder" is its old name
            "main" | "" | "builder" | "mujoco" => self.focus_main = true,
            "analysis" => self.open_analysis(),
            "editor" => self.open_editor(),
            "scopes" => self.open_scopes(),
            "time" | "freq" | "linear" | "mechanics" | "pid" | "julia" => {
                let (g, c) = match what {
                    "time" => (Graph::Time, self.ctrl),
                    "freq" => (Graph::Freq, self.ctrl),
                    "linear" => (Graph::Linear, self.ctrl),
                    "mechanics" => (Graph::Mechanics, self.ctrl),
                    _ => (Graph::Control, CtrlMode::Julia),
                };
                self.switch_page(g, c);
                self.open_analysis();
            }
            w => return Err(format!("SHOW: no window '{w}' (main, analysis, editor, scopes, time, freq, linear, mechanics, pid, julia)")),
        }
        Ok(String::new())
    }

    /// N2: run the diagram's model in Julia Editor (it has a Julia Function block): Julia and the Analysis
    /// pages take the model, the controller file is written, and Julia Editor runs `<name>_run.jl`; the
    /// diagram's 3-D view and Scopes follow the run.
    fn run_builder_in_julia(&mut self) {
        // Julia would take the other window's model
        if let Some(e) = &self.link.error {
            self.status_builder = format!("Not run: {e}");
            return;
        }
        let name = self.builder.model_name().to_string();
        self.shared.analysis_empty = false;
        self.time.sys.select(common::SysSel::Builder, &self.shared.registry);
        self.time.sys.push(&mut self.shared.model);
        self.builder_timing = None;
        self.sync_builder();
        let path = tab_julia::script_folder().join(format!("{name}_run.jl"));
        if let Err(e) = std::fs::write(&path, tab_julia::builder_script(&name)) {
            self.status_builder = format!("Could not write {}: {e}", path.display());
            return;
        }
        self.status_builder = match ide_link::send(&format!("RUN {}", path.display())) {
            Ok(_) => format!("'{name}' has a Julia Function block: it runs in Julia Editor ({}); the diagram follows the run",
                             path.file_name().unwrap_or_default().to_string_lossy()),
            Err(_) => launch_ide_args(&["--run"], Some(&path)),
        };
    }

    /// Bring Julia Editor to the front, or start it.
    fn open_julia_lab(&mut self) {
        self.shared.status = match ide_link::send("FOCUS") {
            Ok(_) => "Julia Editor is in front".into(),
            Err(_) => launch_ide(None),
        };
    }

    fn open_analysis(&mut self) {
        self.show_analysis = true;
        self.focus_analysis = true;
    }

    /// A program button or a Windows/Help menu item of KinetusLab or of the Analysis window.
    fn app_request(&mut self, req: &str, from: egui::ViewportId) {
        match req {
            "main" => self.focus_main = true,
            "analysis" => self.open_analysis(),
            // KinetusLab's 📈 Analyse ▾: the window on that page
            "time" | "freq" | "linear" | "mechanics" => {
                let _ = self.show_window(req);
            }
            "editor" => self.open_editor(),
            // open, or (already open) brought to the front; it is hidden by closing it or View ▸ Hide
            "scopes" => self.open_scopes(),
            "julia" => self.open_julia_lab(),
            "guide" => (self.show_guide, self.help_vp) = (true, from),
            "about" => (self.show_about, self.help_vp) = (true, from),
            "updates" => (self.updates.open, self.help_vp) = (true, from),
            "sponsor" | "arduino" => {
                let msg = if req == "sponsor" { open_sponsor() } else { save_arduino_sketch().1 };
                match from {
                    f if f == egui::ViewportId::ROOT || f == scopes_vp() => self.status_builder = msg,
                    f if f == editor_vp() => self.status_editor = msg,
                    _ => self.shared.status = msg,
                }
            }
            // the message goes to the status line of the window whose menu asked (requests run between draws)
            "manual" => {
                let msg = crate::julia::open_manual().unwrap_or_else(|e| e);
                match from {
                    f if f == egui::ViewportId::ROOT || f == scopes_vp() => self.status_builder = msg,
                    f if f == editor_vp() => self.status_editor = msg,
                    _ => self.shared.status = msg,
                }
            }
            // KinetusLab's shortcuts are the diagram's; the Analysis window's are the pages'
            "keys" if from == egui::ViewportId::ROOT => self.builder.show_keys = true,
            "blockref" => self.builder.help.show_reference(),
            "keys" => (self.show_keys, self.help_vp) = (true, from),
            "quit" => self.quit = true,
            _ => {}
        }
    }

    /// Quit, unless the Model Editor's text would be lost: then its question comes first.
    fn request_quit(&mut self, ctx: &egui::Context) {
        if self.shot.is_none() && self.editor.guard(tab_editor::Ask::Quit) {
            ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
        } else {
            self.close_ok = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }

    fn open_editor(&mut self) {
        self.show_editor = true;
        self.focus_editor = true;
    }

    fn export_csv(&mut self) {
        let whole = self.shared.pick.whole();
        if whole && self.graph == Graph::Linear {
            self.shared.status = "The linear model of the whole diagram: its A, B, C, D are in ⨍ Julia commands (📋 Copy)".into();
            return;
        }
        let (name, cols) = match (self.graph, self.ctrl) {
            (Graph::Time, _) if whole => self.diagram.csv_time(),
            (Graph::Freq, _) if whole => self.diagram.csv_bode(),
            (Graph::Time, _) => self.time.csv(),
            (Graph::Freq, _) => self.freq.csv(),
            (Graph::Linear, _) => self.linear.csv(),
            (Graph::Mechanics, _) => self.mechanics.csv(),
            (Graph::Control, CtrlMode::Julia) => self.julia.csv(),
        };
        // the header: model, its SHA-1, h, Ts (on the Control pages), integrator, how often samples were kept
        let meta = self.shared.model.plant.as_ref().map(|p| {
            let h = p.model.timestep();
            let record = match cols.first() {
                Some((n, t)) if n.starts_with('t') && t.len() >= 2 => {
                    let k = ((t[1] - t[0]) / h).round().max(1.0);
                    if k == 1.0 { "every step".to_string() } else { format!("every {k} steps") }
                }
                _ => "— (frequency data)".to_string(),
            };
            let page = match (self.graph, self.ctrl) {
                (Graph::Time, _) => "Open loop",
                (Graph::Freq, _) => "Frequency response",
                (Graph::Linear, _) => "Linearisation",
                (Graph::Mechanics, _) => "Mechanics",
                (Graph::Control, CtrlMode::Julia) => "Control: Julia",
            };
            crate::export::RunMeta {
                model: p.name.clone(),
                xml: p.xml.clone(),
                h,
                ts: matches!(self.graph, Graph::Control).then_some(self.shared.loop_spec.ts),
                integrator: p.model.integrator_name().to_string(),
                record,
                note: Some(format!("page: {page}{}", if whole && matches!(self.graph, Graph::Time | Graph::Freq) { ", the whole diagram" } else { "" })),
                columns: Some(format!("the {page} page's signals, as named (t [s] or ω [rad/s] first)")),
                ..Default::default()
            }
        });
        if let Some(msg) = common::export_csv(&name, meta.as_ref(), &cols) {
            self.shared.status = msg;
        }
    }

    fn open_model(&mut self) {
        // unsaved MJCF text: the Model Editor asks first
        if self.editor.guard(tab_editor::Ask::Open) {
            self.open_editor();
            return;
        }
        if let Some(path) = tab_editor::pick_mjcf() {
            match self.editor.load_file(&path) {
                Ok(()) => {
                    self.open_editor();
                    self.shared.status = format!("Loaded {}", path.display());
                }
                Err(e) => self.shared.status = format!("Could not open {}: {e}", path.display()),
            }
        }
    }

    /// The 3-D view of a page.
    fn page_view(&mut self, g: Graph, c: CtrlMode) -> &mut view3d::View3D {
        match (g, c) {
            (Graph::Time, _) => self.time.view_mut(),
            (Graph::Freq, _) => self.freq.view_mut(),
            (Graph::Linear, _) => self.linear.view_mut(),
            (Graph::Mechanics, _) => self.mechanics.view_mut(),
            (Graph::Control, CtrlMode::Julia) => self.julia.view_mut(),
        }
    }

    /// Show the page (g, c); the new page's 3-D view takes over the old one's camera.
    fn switch_page(&mut self, g: Graph, c: CtrlMode) {
        let (og, oc) = (self.graph, self.ctrl);
        if (g, c) == (og, oc) {
            return;
        }
        self.cam_hand = self.page_view(og, oc).camera();
        (self.graph, self.ctrl) = (g, c);
        if (g, c) != (Graph::Control, CtrlMode::Julia) {
            self.julia.start_on_show = false; // left before its model came: no surprise run later
        }
        // the old page's status ("Frequency sweep: …") does not describe the new one
        self.shared.status.clear();
        common::reset_info_scroll();
    }

    fn screenshot_driver(&mut self, ui: &mut Ui) {
        let Some(s) = &mut self.shot else { return };
        if s.idx >= SHOTS.len() {
            return;
        }
        ui.ctx().request_repaint();
        if s.image.is_none() && SHOTS[s.idx] == Shot::Builder {
            s.image = screenshot_event(ui);
        }
        if let Some(img) = s.image.take() {
            let path = s.dir.join(format!("tab{}.png", s.idx));
            if let Ok(f) = std::fs::File::create(&path) {
                let mut enc = png::Encoder::new(std::io::BufWriter::new(f), img.size[0] as u32, img.size[1] as u32);
                enc.set_color(png::ColorType::Rgba);
                enc.set_depth(png::BitDepth::Eight);
                if let Ok(mut w) = enc.write_header() {
                    let _ = w.write_image_data(img.as_raw());
                }
            }
            s.idx += 1;
            s.frames = 0;
            s.requested = false;
            if s.idx >= SHOTS.len() {
                ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                return;
            }
            match SHOTS[s.idx] {
                Shot::Page(g, c) => {
                    self.switch_page(g, c);
                    self.show_analysis = true;
                }
                Shot::Builder => {
                    self.show_analysis = false;
                    self.focus_main = true;
                }
                Shot::Editor => self.open_editor(),
                Shot::Scopes => {
                    self.show_editor = false;
                    self.open_scopes();
                }
            }
            return;
        }
        s.frames += 1;
        let cur = SHOTS[s.idx];
        // the frequency sweep needs a few seconds; windows need time to open; other pages settle quickly
        // MUJOCO_LAB_SHOT_WAIT=<frames> waits longer before each shot (e.g. for a live Julia run)
        let wait = std::env::var("MUJOCO_LAB_SHOT_WAIT").ok().and_then(|v| v.parse::<u32>().ok()).unwrap_or(match cur {
            Shot::Page(Graph::Freq, _) => 400,
            Shot::Builder | Shot::Editor | Shot::Scopes => 150,
            _ => 90,
        });
        // the Control pages wait for Julia to start and the run to get going (at most ~5 min)
        // (the page shown: a test hook may have switched it)
        let julia_wait = s.frames < 18_000 && matches!(cur, Shot::Page(..)) && match (self.graph, self.ctrl) {
            _ => false,
        };
        let vp = match cur {
            Shot::Builder => egui::ViewportId::ROOT,
            Shot::Editor => editor_vp(),
            Shot::Scopes => scopes_vp(),
            Shot::Page(..) => analysis_vp(),
        };
        if s.frames > wait && !s.requested && !julia_wait && has_size(ui.ctx(), vp) {
            s.requested = true;
            let cmd = egui::ViewportCommand::Screenshot(Default::default());
            match cur {
                Shot::Builder => ui.ctx().send_viewport_cmd(cmd),
                Shot::Editor => ui.ctx().send_viewport_cmd_to(editor_vp(), cmd),
                Shot::Scopes => ui.ctx().send_viewport_cmd_to(scopes_vp(), cmd),
                Shot::Page(..) => ui.ctx().send_viewport_cmd_to(analysis_vp(), cmd),
            }
        }
    }

    /// The analysis page of the current graph tab, with the shared header and graph-tab strip.
    fn workspace(&mut self, ui: &mut Ui) {
        let (g0, c0) = (self.graph, self.ctrl);
        let mut want = (g0, c0);
        // Ctrl+1 … Ctrl+5 open the page tabs (F108)
        let keys = [egui::Key::Num1, egui::Key::Num2, egui::Key::Num3, egui::Key::Num4, egui::Key::Num5];
        if let Some(n) = ui.input_mut(|i| keys.iter().position(|k| i.consume_key(egui::Modifiers::COMMAND, *k))) {
            want.0 = GRAPHS[n].0;
        }
        if common::GOTO_LINEAR.swap(false, std::sync::atomic::Ordering::Relaxed) {
            want.0 = Graph::Linear;
        }
        // following the Model Builder: the SYSTEM card says so and offers the way back (F211)
        common::set_builder_card(self.builder.card());
        // the page tabs: a strip at the top of the window, under the menu (D4); on the Control page
        // also the controller (F211)
        egui::Panel::top("page_tabs").show(ui, |ui| {
            ui.add_space(3.0);
            ui.horizontal(|ui| {
                for (k, (g, label)) in GRAPHS.into_iter().enumerate() {
                    let sel = want.0 == g;
                    // as big as the window strip above (user, 2026-12-14): its buttons are 28 px with 22 px icons
                    let txt = RichText::new(label).size(16.0);
                    let txt = if sel { txt.strong().color(theme::pal().heading) } else { txt };
                    if ui.add(egui::Button::selectable(sel, txt).frame_when_inactive(true).min_size(vec2(0.0, 32.0)))
                        .on_hover_text(match g {
                            Graph::Time => format!("Step response from the input to the output chosen below (Ctrl+{})", k + 1),
                            Graph::Freq => format!("Bode plot from the input to the output chosen below (Ctrl+{})", k + 1),
                            Graph::Mechanics => format!("The free-body diagram of each part, and the equations of motion (Ctrl+{})", k + 1),
                            _ => format!("Ctrl+{}", k + 1),
                        }).clicked() {
                        want.0 = g;
                    }
                }
            });
            ui.add_space(1.0);
        });
        // what every page analyses: the system, the whole diagram or the plant, input → output
        self.shared.pick.follow(&self.shared.registry, &self.shared.model);
        egui::Panel::top("pick_strip").show(ui, |ui| {
            ui.add_space(2.0);
            let name = match (&self.shared.model.sel, &self.shared.registry.live) {
                (common::SysSel::Builder, Some((n, _))) => n.clone(),
                (s, _) => common::sel_label(s, &self.shared.registry),
            };
            let page = match g0 {
                Graph::Mechanics => pick::PageUse::Mechanism,
                Graph::Control => pick::PageUse::Controller,
                _ => pick::PageUse::All,
            };
            self.shared.pick.strip(ui, &name, page);
            ui.add_space(2.0);
        });
        let mut deco = |_ui: &mut Ui, slot: common::Slot| match slot {
            common::Slot::Header => {}
        };
        match (g0, c0) {
            (Graph::Time, _) => self.time.ui(ui, &mut self.shared, &mut self.diagram, &mut deco),
            (Graph::Freq, _) => self.freq.ui(ui, &mut self.shared, &mut self.diagram, &mut deco),
            (Graph::Linear, _) => self.linear.ui(ui, &mut self.shared, &mut deco),
            (Graph::Mechanics, _) => self.mechanics.ui(ui, &mut self.shared, &mut deco),
            (Graph::Control, CtrlMode::Julia) => self.julia.ui(ui, &mut self.shared, &mut deco),
        }
        // the page shown this frame takes over the previous page's camera (when it shows the same model)
        if let Some((name, cam)) = self.cam_hand.take() {
            self.page_view(g0, c0).set_camera(&name, cam);
        }
        if want != (g0, c0) {
            self.switch_page(want.0, want.1);
            ui.ctx().request_repaint();
        }
        let (go_back, open_b) = common::take_link_actions();
        if go_back && self.shared.registry.live.is_some() {
            self.shared.follow_builder = true;
        }
        if let Some(s) = common::take_card_pick() {
            self.pick_system(s);
        }
        if open_b {
            self.focus_main = true;
        }
    }

    /// Make `s` the system of every page (the page shown publishes it; the others follow).
    fn pick_system(&mut self, s: common::SysSel) {
        self.shared.analysis_empty = false;
        let reg = &self.shared.registry;
        let sys = match (self.graph, self.ctrl) {
            (Graph::Time, _) => &mut self.time.sys,
            (Graph::Freq, _) => &mut self.freq.sys,
            (Graph::Linear, _) => &mut self.linear.sys,
            (Graph::Mechanics, _) => &mut self.mechanics.sys,
            (Graph::Control, CtrlMode::Julia) => &mut self.julia.sys,
        };
        sys.sync(reg, &mut self.shared.model);
        sys.select(s, reg);
        sys.push(&mut self.shared.model);
        self.shared.status = format!("System: {}", common::sel_label(&self.shared.model.sel, reg));
        common::reset_info_scroll();
    }

    /// Where the Model Builder (0) or the Model Editor (1) opens (F109): MUJOCO_LAB_SIZE while testing,
    /// else where it was last closed, else `default`; never more than 90 % of the screen.
    fn child_vb(&mut self, ctx: &egui::Context, k: usize, title: &str, default: [f32; 2], min: [f32; 2]) -> egui::ViewportBuilder {
        let remember = self.remember_geom;
        let init = *self.child_init[k].get_or_insert_with(|| {
            let test = std::env::var("MUJOCO_LAB_SIZE").ok().and_then(|v| v.split_once('x')
                .and_then(|(w, h)| Some([w.trim().parse::<f32>().ok()?, h.trim().parse::<f32>().ok()?])));
            let saved = if remember { WindowGeom::load(CHILD_KEYS[k]) } else { None };
            // full screen (maximized) unless a test sets the size or takes screenshots
            let full = test.is_none() && std::env::var_os("MUJOCO_LAB_SCREENSHOT").is_none();
            let mut size = test.or(saved.map(|g| [g.w, g.h])).unwrap_or(default);
            if test.is_none() {
                if let Some(m) = ctx.input(|i| i.viewport().monitor_size) {
                    size = [size[0].min(m.x * 0.9).max(min[0]), size[1].min(m.y * 0.9).max(min[1])];
                }
            }
            (saved.map(|g| [g.x, g.y]), size, full || saved.is_some_and(|g| g.maximized))
        });
        let mut vb = egui::ViewportBuilder::default().with_title(title).with_inner_size(init.1).with_min_inner_size(min);
        if let Some(p) = init.0 {
            vb = vb.with_position(p);
        }
        if init.2 {
            vb = vb.with_maximized(true);
        }
        // the Model Builder and the Model Editor have their own icons
        if let Some(icon) = program_icon(if k == 0 { Icon::Analysis } else { Icon::Editor }) {
            vb = vb.with_icon(icon);
        }
        vb
    }

    /// WP58 (U4): autosave the changed model every 2 min; at start, after a run that did not close
    /// properly, offer the autosaved models.
    fn autosave_and_recover(&mut self, ctx: &egui::Context) {
        if self.builder.modified() && self.autosaved.elapsed().as_secs() >= 120 && self.shot.is_none() {
            self.autosaved = std::time::Instant::now();
            let keep: Vec<_> = self.recover.iter().flatten().chain(&self.put_off).cloned().collect();
            match self.builder.autosave(&autosave_dir(), &keep) {
                Ok(p) => self.shared.status = format!("Autosaved a copy to {}", p.display()),
                Err(e) => log_line(&format!("autosave failed: {e}")),
            }
        }
        let Some(files) = self.recover.clone() else { return };
        // screenshots skip the question unless MUJOCO_LAB_SHOW_RECOVER=1 (to picture it)
        if (self.shot.is_some() && std::env::var_os("MUJOCO_LAB_SHOW_RECOVER").is_none()) || files.is_empty() {
            self.recover = None;
            return;
        }
        let mut pick: Option<Option<std::path::PathBuf>> = None;
        let (mut later, mut all) = (false, false);
        egui::Modal::new(egui::Id::new("recover")).show(ctx, |ui| {
            ui.set_max_width(480.0);
            ui.label(RichText::new("Recover your work?").strong().size(16.0));
            ui.add_space(4.0);
            ui.label(if files.len() == 1 { "KinetusLab did not close properly last time. It had autosaved a copy of the model you were changing:" }
                     else { "KinetusLab did not close properly last time. It had autosaved copies of the models you were changing:" });
            for f in &files {
                let when = std::fs::metadata(f).and_then(|m| m.modified()).ok()
                    .and_then(|t| t.elapsed().ok()).map(|e| format!(" (saved {} min ago)", e.as_secs() / 60)).unwrap_or_default();
                let n = f.file_name().and_then(|s| s.to_str()).unwrap_or("").trim_end_matches(crate::scape::FILE_SUFFIX).trim_end_matches(crate::scape::OLD_SUFFIX).to_string();
                ui.horizontal(|ui| {
                    if ui.button(format!("↺ Recover '{n}'")).clicked() {
                        pick = Some(Some(f.clone()));
                    }
                    common::small_hint(ui, &when);
                });
            }
            ui.add_space(6.0);
            if files.len() > 1 && ui.button("↺ Recover all").on_hover_text("The first opens here, each other one in a KinetusLab window of its own").clicked() {
                for f in &files[1..] {
                    if let Err(e) = open_kinetuslab(&["--recover".as_ref(), f.as_os_str()]) {
                        log_line(&format!("recover in a new window failed: {e}"));
                    }
                }
                all = true;
                pick = Some(Some(files[0].clone()));
            }
            if let Some(e) = &self.recover_err {
                ui.colored_label(theme::pal().bad, e);
            }
            ui.horizontal(|ui| {
                if ui.button("Later").on_hover_text("Keep the autosaved copies and ask again at the next start (Esc)").clicked()
                    || ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                    later = true;
                }
                if ui.button(if files.len() == 1 { "Discard the autosave" } else { "Discard the autosaves" })
                    .on_hover_text("Delete them: this cannot be undone").clicked() {
                    pick = Some(None);
                }
            });
        });
        if later {
            self.put_off.extend(self.recover.take().into_iter().flatten());
            return;
        }
        match pick {
            Some(Some(f)) => {
                // one window holds one model: a second one opens in a window of its own
                let ok = if self.recovered || self.builder.modified() {
                    open_kinetuslab(&["--recover".as_ref(), f.as_os_str()])
                } else if self.builder.recover(&f) {
                    self.recovered = true;
                    Ok(())
                } else {
                    Err(self.builder.open_error().unwrap_or("it could not be read").to_string())
                };
                self.recover_err = ok.as_ref().err().map(|e| format!("Not recovered: {e}. The autosaved file stays: {}", f.display()));
                // the others stay on offer until each is answered
                let left: Vec<_> = match (&ok, all) {
                    (Ok(()), true) => vec![],
                    (Ok(()), false) => files.into_iter().filter(|x| *x != f).collect(),
                    (Err(_), true) => vec![f],
                    (Err(_), false) => files,
                };
                self.recover = Some(left).filter(|l| !l.is_empty());
            }
            Some(None) => {
                for f in &files {
                    let _ = std::fs::remove_file(f);
                }
                self.recover = None;
            }
            None => {}
        }
    }

    /// Remember a child window's geometry; on close save it, so it reopens there.
    fn child_geom(&mut self, ui: &Ui, k: usize) {
        if !self.remember_geom {
            return;
        }
        self.geom_child[k] = WindowGeom::observe(ui.ctx(), self.geom_child[k]);
        if ui.input(|i| i.viewport().close_requested()) {
            if let Some(g) = self.geom_child[k] {
                g.save(CHILD_KEYS[k]);
            }
            self.child_init[k] = None;
        }
    }

    /// The Analysis window (the analysis pages) in its own OS window; closing it only closes it.
    fn analysis_window(&mut self, ctx: &egui::Context) {
        if !self.show_analysis {
            return;
        }
        if std::mem::take(&mut self.focus_analysis) {
            ctx.send_viewport_cmd_to(analysis_vp(), egui::ViewportCommand::Minimized(false));
            ctx.send_viewport_cmd_to(analysis_vp(), egui::ViewportCommand::Focus);
        }
        let vb = self.child_vb(ctx, 0, "Analysis — KinetusLab", [1560.0, 960.0], [820.0, 560.0]);
        ctx.show_viewport_immediate(analysis_vp(), vb, |ui, _class| {
            log_font_atlas(ui.ctx());
            taskbar::tag("Analysis — ", Some("KinetusLab.Analysis"), taskbar::ICON_ANALYSIS);
            self.child_geom(ui, 0);
            if ui.input(|i| i.viewport().close_requested()) {
                self.show_analysis = false;
            }
            if let Some(s) = &mut self.shot {
                if s.image.is_none() && matches!(SHOTS.get(s.idx), Some(Shot::Page(..))) {
                    s.image = screenshot_event(ui);
                }
            }
            self.analysis_ui(ui);
        });
    }

    /// The Model Builder's Scopes in their own OS window (shown from the Builder or the main window,
    /// also while the Builder window is closed).
    fn scopes_window(&mut self, ctx: &egui::Context) {
        if !(self.builder.scopes_float && self.builder.show_scopes) {
            return;
        }
        // each Scope in a window of its own
        if self.builder.scopes_are_split() {
            self.builder.scope_windows(ctx, std::mem::take(&mut self.focus_scopes));
            return;
        }
        let mut vb = egui::ViewportBuilder::default().with_title(self.builder.scope_title())
            .with_inner_size([900.0, 620.0]).with_min_inner_size([420.0, 300.0]);
        if let Some(icon) = program_icon(Icon::Scopes) {
            vb = vb.with_icon(icon);
        }
        if std::mem::take(&mut self.focus_scopes) {
            // to the front, also from minimised or behind another window
            ctx.send_viewport_cmd_to(scopes_vp(), egui::ViewportCommand::Minimized(false));
            ctx.send_viewport_cmd_to(scopes_vp(), egui::ViewportCommand::Focus);
        }
        ctx.show_viewport_immediate(scopes_vp(), vb, |ui, _class| {
            log_font_atlas(ui.ctx());
            taskbar::tag("Scopes — ", Some("KinetusLab.Scopes"), taskbar::ICON_SCOPES);
            if ui.input(|i| i.viewport().close_requested()) {
                self.builder.show_scopes = false;
            }
            if let Some(s) = &mut self.shot {
                if s.image.is_none() && SHOTS.get(s.idx) == Some(&Shot::Scopes) {
                    s.image = screenshot_event(ui);
                }
            }
            let open = [true, self.show_analysis, self.show_editor, true, false];
            let mut req = None;
            let mut dock = false;
            egui::Panel::top("scopes_menubar").show(ui, |ui| {
                req = window_menus(ui, |ui| {
                    self.builder.scope_plot_menu(ui);
                    ui.separator();
                    if ui.button("Dock in KinetusLab").on_hover_text("Show the Scopes below the canvas instead").clicked() {
                        ui.close();
                        dock = true;
                    }
                    if ui.button("Each Scope in its own window").on_hover_text("As in Simulink: put them side by side or on another monitor").clicked() {
                        ui.close();
                        self.builder.set_scopes_split(true);
                    }
                });
            });
            egui::Panel::top("scopes_windows").show(ui, |ui| {
                ui.add_space(2.0);
                req = req.or(window_strip(ui, "scopes", &open));
                ui.add_space(1.0);
            });
            if dock {
                self.builder.set_scopes_float(false);
            }
            if let Some(r) = req {
                self.app_request(r, ui.ctx().viewport_id());
            }
            egui::CentralPanel::default().show(ui, |ui| self.builder.scopes_ui(ui));
            self.help_windows(ui);
        });
    }

    fn open_scopes(&mut self) {
        if !self.builder.scopes_float {
            self.builder.set_scopes_float(true);
        }
        self.builder.show_all_scopes();
        self.focus_scopes = true;
    }

    /// Model Editor in its own OS window.
    fn editor_window(&mut self, ctx: &egui::Context) {
        if !self.show_editor {
            return;
        }
        if std::mem::take(&mut self.focus_editor) {
            ctx.send_viewport_cmd_to(editor_vp(), egui::ViewportCommand::Focus);
        }
        let vb = self.child_vb(ctx, 1, "Model Editor — KinetusLab", [1300.0, 860.0], [700.0, 480.0]);
        ctx.show_viewport_immediate(editor_vp(), vb, |ui, _class| {
            log_font_atlas(ui.ctx());
            taskbar::tag("Model Editor — ", Some("KinetusLab.ModelEditor"), taskbar::ICON_MODEL_EDITOR);
            self.child_geom(ui, 1);
            if ui.input(|i| i.viewport().close_requested()) {
                self.show_editor = false;
                // closing this window keeps its text: a waiting replacement is given up
                if self.editor.ask != Some(tab_editor::Ask::Quit) {
                    self.editor.ask = None;
                }
            }
            if let Some(s) = &mut self.shot {
                if s.image.is_none() && SHOTS.get(s.idx) == Some(&Shot::Editor) {
                    s.image = screenshot_event(ui);
                }
            }
            if ui.input_mut(|i| i.consume_key(egui::Modifiers::CTRL, egui::Key::O)) {
                self.open_model_requested = true;
            }
            let open = [true, self.show_analysis, true, self.builder.scopes_float && self.builder.show_scopes, false];
            let mut req = None;
            let mut open_model = false;
            egui::Panel::top("editor_menubar").show(ui, |ui| {
                req = window_menus(ui, |ui| {
                    if ui.add(egui::Button::new("Open model (MJCF)…").shortcut_text("Ctrl+O")).clicked() {
                        ui.close();
                        open_model = true;
                    }
                });
            });
            if open_model {
                self.open_model_requested = true;
            }
            egui::Panel::top("editor_windows").show(ui, |ui| {
                ui.add_space(2.0);
                req = req.or(window_strip(ui, "editor", &open));
                ui.add_space(1.0);
            });
            if let Some(r) = req {
                self.app_request(r, ui.ctx().viewport_id());
            }
            status_bar(ui, "editor_status", &self.mj_version, &self.status_editor, self.builder.integrator());
            std::mem::swap(&mut self.shared.status, &mut self.status_editor);
            self.editor.ui(ui, &mut self.shared);
            // (the question before quitting is asked in KinetusLab's window)
            if self.editor.ask != Some(tab_editor::Ask::Quit) {
                self.editor.ask_ui(ui.ctx(), &mut self.shared);
            }
            std::mem::swap(&mut self.shared.status, &mut self.status_editor);
            self.help_windows(ui);
        });
    }
}

fn status_bar(ui: &mut Ui, id: &'static str, mj_version: &str, status: &str, integ: crate::scape::Integrator) {
    egui::Panel::bottom(id).show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.label(RichText::new(format!("MuJoCo {mj_version}")).strong());
            ui.separator();
            // a model that cannot run: the status in the error colour, with ✖ (audit 2026-12-11)
            let r = if let Some(rest) = status.strip_prefix("Cannot run") {
                ui.label(RichText::new(format!("✖ Cannot run{rest}")).color(theme::pal().bad))
            } else {
                ui.label(status)
            };
            if status.ends_with('ⓘ') {
                r.on_hover_text(crate::scape::methods(integ));
            }
        });
    });
}

impl App {
    /// ✕ on KinetusLab quits the whole program: while other windows are open, ask first (user note
    /// 2026-12-13: KinetusLab was closed by mistake for Analysis). File ▸ Quit does not ask.
    fn confirm_close(&mut self, ctx: &egui::Context) {
        // unsaved work first (WP58): Save / Don't save / Cancel; either answer but Cancel closes
        // everything without the second question
        if ctx.input(|i| i.viewport().close_requested()) && !self.close_ok && self.shot.is_none() && self.builder.guard_quit() {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
            return;
        }
        // then the Model Editor's unsaved text, the same way
        if ctx.input(|i| i.viewport().close_requested()) && !self.close_ok && self.shot.is_none() && self.editor.guard(tab_editor::Ask::Quit) {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
            ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
            return;
        }
        if ctx.input(|i| i.viewport().close_requested()) && !self.close_ok {
            let mut open = vec![];
            if self.show_analysis {
                open.push("Analysis");
            }
            if self.show_editor {
                open.push("Model Editor");
            }
            if self.builder.scopes_float && self.builder.show_scopes {
                open.push("Scopes");
            }
            if self.builder.view_float {
                open.push("3-D view");
            }
            let ask = read_settings().get("ask_close").and_then(|v| v.as_bool()).unwrap_or(true);
            if !open.is_empty() && ask && self.shot.is_none() {
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                self.close_ask = Some(open);
                ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
            }
        }
        let Some(open) = self.close_ask.clone() else { return };
        let mut answer: Option<bool> = None;
        let mut never = false;
        egui::Modal::new(egui::Id::new("ask_close")).show(ctx, |ui| {
            ui.set_max_width(460.0);
            ui.label(RichText::new("Close KinetusLab?").strong().size(16.0));
            ui.add_space(4.0);
            let list = match open.len() {
                1 => open[0].to_string(),
                n => format!("{} and {}", open[..n - 1].join(", "), open[n - 1]),
            };
            if other_windows() {
                ui.label(format!("This closes '{}' with its {list} (open now). The other KinetusLab windows and Julia Editor \
                                  stay open.", self.builder.model_name()));
            } else {
                ui.label(format!("KinetusLab is the main window: closing it closes the whole program, \
                                  with {list} (open now) and Julia Editor if it is running."));
            }
            common::small_hint(ui, "To close only another window, use the ✕ on that window (its title bar has \
                                    its own colour; KinetusLab's is dark blue).");
            ui.add_space(6.0);
            ui.checkbox(&mut never, "Don't ask again");
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                let keep = egui::Button::new(RichText::new("Keep KinetusLab open").strong().color(theme::on_fill(theme::pal().ok)))
                    .fill(theme::pal().ok);
                if ui.add(keep).clicked() || ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                    answer = Some(false);
                }
                if ui.button(RichText::new("Close everything").color(theme::pal().bad)).clicked() {
                    answer = Some(true);
                }
            });
        });
        if never {
            write_setting("ask_close", serde_json::Value::from(false));
        }
        match answer {
            Some(true) => {
                self.close_ask = None;
                // (text typed in the Model Editor since the question came)
                self.request_quit(ctx);
            }
            Some(false) => self.close_ask = None,
            None => {}
        }
    }
}

impl eframe::App for App {
    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        // closing KinetusLab closes the whole program (user, 2026-12-12): Julia Editor (it asks first
        // about unsaved files), the MuJoCo viewers it opened, and its own Julia process
        // (with another KinetusLab window open, Julia Editor stays for that one)
        let last = !other_windows();
        if last {
            let _ = ide_link::send("QUIT");
            let _ = std::fs::remove_file(clip_path());
        }
        // an unanswered Recover question keeps the autosaves for the next start
        let keep: Vec<_> = self.recover.iter().flatten().chain(&self.put_off).cloned().collect();
        end_session(&keep);
        common::close_viewers();
        self.shared.julia.stop();
        if self.remember_geom {
            if let Some(g) = self.geom {
                g.save("window");
            }
            for (k, key) in CHILD_KEYS.iter().enumerate() {
                if let Some(g) = self.geom_child[k] {
                    g.save(key);
                }
            }
        }
    }

    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        // its own taskbar icon (the other windows get their own group and icon in their viewports)
        taskbar::tag("KinetusLab — ", None, taskbar::ICON_MUJOCO_LAB);
        log_font_atlas(ui.ctx());
        self.autosave_and_recover(ui.ctx());
        self.screenshot_driver(ui);
        if std::mem::take(&mut self.open_model_requested) {
            self.open_model();
        }
        // before the status bars: Julia may write in them
        self.handle_link(ui.ctx());
        self.shared.julia.poll(ui.ctx());
        self.apply_physics_dt();
        self.shared.open = [self.show_analysis, self.show_editor, self.builder.scopes_float && self.builder.show_scopes];
        let ctx = ui.ctx().clone();
        // N1/N7/N8: the main window is KinetusLab, the block diagram (the former Model Builder); it opens
        // the Analysis window, the Model Editor, the Scopes and Julia Editor. Closing it quits the app.
        status_bar(ui, "builder_status", &self.mj_version, &self.status_builder, self.builder.integrator());
        std::mem::swap(&mut self.shared.status, &mut self.status_builder);
        self.builder.ui(ui, &mut self.shared);
        std::mem::swap(&mut self.shared.status, &mut self.status_builder);
        for r in std::mem::take(&mut self.shared.app_req) {
            self.app_request(r, egui::ViewportId::ROOT);
        }
        if std::mem::take(&mut self.builder.run_in_julia) {
            self.run_builder_in_julia();
        }
        if std::mem::take(&mut self.quit) | std::mem::take(&mut self.builder.quit_now) {
            self.request_quit(&ctx);
        }
        self.confirm_close(&ctx);
        // the model's name in the title: two KinetusLab windows are told apart (also on the taskbar)
        let title = format!("KinetusLab — {}{}", self.builder.model_name(), if self.builder.modified() { " •" } else { "" });
        if title != self.title {
            ctx.send_viewport_cmd(egui::ViewportCommand::Title(title.clone()));
            self.title = title;
        }
        if std::mem::take(&mut self.focus_main) {
            ctx.send_viewport_cmd(egui::ViewportCommand::Minimized(false));
            ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
        }
        self.analysis_window(&ctx);
        self.editor_window(&ctx);
        self.scopes_window(&ctx);

        if std::mem::take(&mut self.shared.follow_builder) {
            self.shared.analysis_empty = false;
            self.time.sys.select(common::SysSel::Builder, &self.shared.registry);
            self.time.sys.push(&mut self.shared.model);
            self.builder_timing = None;
            self.shared.status = "The Analysis window and Julia Editor analyse the KinetusLab diagram again.".into();
        }
        self.sync_builder();
        if let Some((name, xml)) = self.shared.to_editor.take() {
            if self.editor.send(&name, xml) {
                self.status_editor = format!("KinetusLab: opened the generated MJCF of '{name}' here");
            }
            self.open_editor();
        }
        if self.editor.ask == Some(tab_editor::Ask::Quit) && self.editor.ask_ui(&ctx, &mut self.shared) {
            self.close_ok = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }

        self.help_windows(ui);
    }
}

impl App {
    /// The Analysis window: the analysis pages (open-loop, frequency response, linearisation, control)
    /// with their menus and status line (the main window before N1/N8).
    fn analysis_ui(&mut self, ui: &mut Ui) {
        if ui.input_mut(|i| i.consume_key(egui::Modifiers::CTRL, egui::Key::O)) {
            self.open_model_requested = true;
        }
        // F5 runs the page shown: its ▶ Run, ∂ Linearise or ▶ Run in Julia (F108)
        let f5 = ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::F5));
        common::set_run_key(ui.ctx(), f5);
        // Ctrl+= / Ctrl+− / Ctrl+0 zoom the main window (F111)
        let zoom = ui.input_mut(|i| {
            use egui::{Key, Modifiers as Md};
            if i.consume_key(Md::COMMAND, Key::Plus) || i.consume_key(Md::COMMAND, Key::Equals) {
                Some(1)
            } else if i.consume_key(Md::COMMAND, Key::Minus) {
                Some(-1)
            } else if i.consume_key(Md::COMMAND, Key::Num0) {
                Some(0)
            } else {
                None
            }
        });
        if let Some(z) = zoom {
            zoom_step(ui.ctx(), z);
        }

        let mut pick_system = None;
        let mut req: Option<&'static str> = None;
        egui::Panel::top("menu").show(ui, |ui| {
            egui::MenuBar::new().ui(ui, |ui| {
                ui.menu_button("File", |ui| {
                    if ui.button("Open model (MJCF)…   Ctrl+O").clicked() {
                        ui.close();
                        self.open_model();
                    }
                    if ui.button("Export current data to CSV…").clicked() {
                        ui.close();
                        self.export_csv();
                    }
                    ui.separator();
                    // only KinetusLab's own window quits the program (user, 2026-12-12): no Quit here
                    if ui.button("Close the Analysis window").on_hover_text("KinetusLab keeps running; quit it from \
                                                                            KinetusLab's own window").clicked() {
                        ui.close();
                        self.show_analysis = false;
                    }
                });
                // the same order as KinetusLab's menus: File · View · Windows · Help
                ui.menu_button("View", |ui| {
                    view_menu_extras(ui, true);
                    ui.separator();
                    if ui.button("Reset pane sizes").on_hover_text("Undo all dragged dividers").clicked() {
                        ui.ctx().data_mut(|d| d.clear());
                        ui.close();
                    }
                });
                ui.menu_button("Windows", |ui| {
                    // as Julia Editor's Apps menu: each program with its icon
                    if let Some(r) = program_menu(ui, &WINDOWS) {
                        req = Some(r);
                    }
                });
                ui.menu_button("Help", |ui| {
                    if ui.button("Teaching guide").clicked() {
                        ui.close();
                        self.show_guide = true;
                        self.help_vp = ui.ctx().viewport_id();
                    }
                    if ui.button("Keyboard shortcuts").clicked() {
                        ui.close();
                        self.show_keys = true;
                        self.help_vp = ui.ctx().viewport_id();
                    }
                    if ui.button("KinetusLab.jl manual").on_hover_text(MANUAL_TIP).clicked() {
                        ui.close();
                        self.shared.status = crate::julia::open_manual().unwrap_or_else(|e| e);
                    }
                    if ui.button("Updates…").on_hover_text(UPDATES_TIP).clicked() {
                        ui.close();
                        self.updates.open = true;
                        self.help_vp = ui.ctx().viewport_id();
                    }
                    if ui.button(SPONSOR_LABEL).on_hover_text(SPONSOR_TIP).clicked() {
                        ui.close();
                        self.shared.status = open_sponsor();
                    }
                    if ui.button("About").clicked() {
                        ui.close();
                        self.show_about = true;
                        self.help_vp = ui.ctx().viewport_id();
                    }
                });
            });
            // the other programs, as on KinetusLab's and Julia Editor's toolbars: each with its own icon
            let open = [true, true, self.show_editor, self.builder.scopes_float && self.builder.show_scopes, false];
            if let Some(r) = window_strip(ui, "analysis", &open) {
                req = Some(r);
            }
            ui.add_space(2.0);
        });
        if let Some(r) = req {
            self.app_request(r, ui.ctx().viewport_id());
        }

        status_bar(ui, "status", &self.mj_version, &self.shared.status, self.builder.integrator());
        // no model yet: say where one comes from instead of showing a default system's pages
        if self.shared.analysis_empty {
            let mut go_main = false;
            egui::CentralPanel::default().show(ui, |ui| {
                ui.vertical_centered(|ui| {
                    ui.add_space((ui.available_height() * 0.3).max(20.0));
                    ui.label(RichText::new("No model yet").size(22.0).strong().color(theme::pal().heading));
                    ui.add_space(8.0);
                    ui.label(RichText::new("The Analysis window analyses the model you build or open in KinetusLab.").size(15.0));
                    ui.label(RichText::new("Open one there (📚 Examples, File ▸ Open…, or drag blocks onto the canvas): \
                                            this window follows it.").size(15.0));
                    ui.add_space(12.0);
                    if ui.button(RichText::new("Go to KinetusLab").size(15.0)).clicked() {
                        go_main = true;
                    }
                    ui.add_space(16.0);
                    ui.label(RichText::new("Or analyse a system with hand-derived equations:").size(14.0));
                    ui.horizontal(|ui| {
                        ui.add_space(((ui.available_width() - 210.0) / 2.0).max(0.0));
                        pick_system = common::builtin_combo(ui, "empty", "Choose a built-in system", &self.shared.model.sel,
                                                            &self.shared.registry);
                    });
                });
            });
            if go_main {
                self.app_request("main", ui.ctx().viewport_id());
            }
            if let Some(s) = pick_system {
                self.pick_system(s);
            }
            self.help_windows(ui);
            return;
        }

        self.workspace(ui);
        self.model_change_dialog(ui);
        self.help_windows(ui);
    }

    /// The Teaching guide, the keyboard shortcuts and About, in the window whose menu opened them.
    fn help_windows(&mut self, ui: &mut Ui) {
        if ui.ctx().viewport_id() != self.help_vp {
            return;
        }

        if self.show_keys {
            egui::Window::new("Keyboard shortcuts").open(&mut self.show_keys).default_size([560.0, 560.0])
                .vscroll(true).show(ui.ctx(), common::shortcuts_ui);
        }
        if self.show_guide {
            egui::Window::new("Teaching guide").open(&mut self.show_guide).default_size([640.0, 560.0])
                .vscroll(true).show(ui.ctx(), |ui| {
                    let mut group = "";
                    for (h, body) in GUIDE {
                        // "Model Builder ▸ Blocks": one heading, then a folded section per part
                        if let Some((g, part)) = h.split_once(" ▸ ") {
                            if g != group {
                                ui.label(RichText::new(g).strong().size(15.0));
                                group = g;
                            }
                            egui::CollapsingHeader::new(RichText::new(part).strong()).id_salt(("guide", *h)).show(ui, |ui| {
                                ui.label(*body);
                            });
                            continue;
                        }
                        group = "";
                        ui.label(RichText::new(*h).strong().size(15.0));
                        ui.label(*body);
                        ui.add_space(6.0);
                    }
                });
        }
        if self.show_about {
            let v = self.mj_version.clone();
            about::window(ui.ctx(), &mut self.show_about, &about::KINETUSLAB, &v, "");
        }
        self.updates.show(ui.ctx());
    }
}

const GUIDE: &[(&str, &str)] = &[
    ("KinetusLab and its windows",
     "KinetusLab opens on the model's block diagram (Simscape and Simulink style): the MuJoCo library (physical blocks) and the Control library (signals).\nThe strip at the top of every window opens the others: KinetusLab, Analysis (the analysis pages), Model Editor (MJCF), Scopes and Julia Editor; the window you are in is the filled one. Closing KinetusLab quits the app; closing another window only closes it.\nEvery window opens full screen."),
    ("The Analysis window",
     "One frame for every page. At the top: the menus, then the page tabs: Response, Frequency response, Linearisation, Control (Julia) and Mechanics.\nUnder the tabs, the strip Analysing says what the pages analyse. You choose it once, for all pages.\nWhole diagram: the KinetusLab diagram with its controller, loops closed. The inputs are its source blocks, the outputs the signals on its Scopes. Tick several for a system with several inputs or outputs.\nIn KinetusLab, 📈 Analyse ▾ opens a page directly, and a right-click on a source block or a signal makes it the input or output.\nPlant only: the mechanism alone, from an actuator to a measurement. Mechanics and Control (Julia) are always about the plant alone, and the strip says so.\nLeft column: the SYSTEM card first (the model every page runs: the KinetusLab diagram, a saved model or a built-in system; click its header to fold its parameters), then the settings of the page.\nUnder the card, a small picture of the KinetusLab diagram: in marks the input, out the output. Filled blocks are what the page analyses, outlined blocks are not part of it. Point at it to see it large; click it to go to KinetusLab.\nTop right: the 3-D view, the Results box and the page header. Below: the plots.\nThe equations of the model are folded under ∑ Mathematical model (click to open).\nThe 3-D view keeps its camera when you switch pages."),
    ("1 · Response: the plant only",
     "Choose Plant only at the top. No controller: an input signal u(t) drives the plant. The block diagram is u(t) → (+ d_in) → G → (+ d_out) → y.\nClick u(t) for the input: step, impulse, ramp, sine, square or free response. Click d_in or d_out for a disturbance.\nPick the input and the output in the strip at the top, or on the plant block. Set the simulation time above the diagram.\nThe MuJoCo run (solid) is compared with the analytical or linearised model (dashed).\nRead rise time, overshoot and settling time. Use Free response with an initial condition to find the damping.\nKeep previous runs overlays results, so the effect of one parameter can be seen."),
    ("1 · Response: the whole diagram",
     "Choose Whole diagram at the top. The page runs the KinetusLab diagram as ▶ Run does, so a closed loop stays closed.\nInput: a source block (Constant, Step, Sine, Ramp, Signal Generator) becomes a test step; the other sources keep their value at t = 0. Its size and time are in the left column. Outputs: signals on the Scopes.\nKeep the step small: the response is about the operating point. When the model starts away from rest, the step comes after it has settled.\nThe Results table gives the value before the step, the end value, overshoot, rise and settling time. Still moving at the end means the end value is not the final value: lengthen the run.\nThe dotted curve is the last ▶ Run of KinetusLab. It often differs, because ▶ Run follows the diagram's own sources from t = 0 and this page steps one input. Compare with ▶ Run in the left column gives the reasons; untick it to hide the curve.\nSeveral inputs or outputs (MIMO): one run per input, shown as a step array (rows outputs, columns inputs).\n⨍ Julia commands shows the same run in KinetusLab.jl (Copy, or Open in Julia Editor)."),
    ("2 · Frequency response",
     "The Bode plots of KinetusLab are on this page: of the whole diagram or of the plant only, as chosen at the top.\nIt is a stepped-sine experiment: for every frequency the input is a sine until the transient has died out; then the gain and the phase are fitted. The points are measured on the simulation, the dashed curve is the linear model.\nWhole diagram: the curve comes at once, with the poles of the loop in the Results box; ▶ Run measures the points, one run of the diagram per frequency.\nPoints off the curve mean the amplitude is too large, or at high ω the step h shows (try a smaller h).\nPlant only: click a point to replay that experiment in 3-D.\nAn unstable system has no steady state, so it has no points. An upright pendulum is unstable alone: choose Whole diagram to measure the loop that balances it.\nSeveral inputs or outputs (MIMO): the Bode array (rows outputs, columns inputs) beside σ, the singular values of G(jω): the largest and smallest gain over all input directions."),
    ("3 · Linearisation",
     "MuJoCo's finite-difference derivatives (mjd_transitionFD) give the continuous A, B and the discrete Ad, Bd over the time step h.\nCompare A with the analytical model. Inspect the eigenvalues (ωn, ζ, τ), the controllability and observability ranks and G(s).\nCheck how far a perturbation can grow before the linear model stops predicting the nonlinear one.\nThe ∑ Mathematical model (the hand derivation) is on this page; Response and Frequency response link to it under their Results."),
    ("3 · Linearisation: the linear model",
     "Every input to every output at once: the transfer matrix G(s) entry by entry, the steady-state gain G(0), the poles and which modes the inputs can move and the outputs can see (PBH test).\nWith as many inputs as outputs: the transmission zeros (where G(s) loses rank) and the relative gain array (RGA) at ω = 0, for pairing inputs with outputs.\nFor the KinetusLab diagram, Whole diagram linearises the closed loop: the source blocks are the inputs, the Scope signals the outputs.\nDiscrete model: pick Ts and ZOH or Tustin (as MATLAB c2d) for G(z), the poles in z with the unit circle, the Bode plot up to π/Ts and the sampled step.\nThe Julia commands box gives the same results with ControlSystemsBase (ss, tf, dcgain, tzeros, c2d)."),
    ("4 · Control (Julia)",
     "The ⨍ Control (Julia) tab runs controllers written in Julia (PID, LQR, swing-up …); a PID is a block in KinetusLab or Julia code here (KinetusLab.jl's PID differentiates the measurement: no spike at a set-point step). Julia Editor is its own program: editor, command window and Pluto notebooks.\nIn Julia, lab = connect_lab() connects to this app, and m = lab_model(lab) loads the model every page runs.\nanimate!(lab, Plant(m), controller) simulates while this page shows it, paced to real time. Julia prints the factor achieved.\nshow!(lab, result) sends a finished run, lab_plot!(lab, t, v) any signal, status!(lab, text) the status bar.\nThe left column shows the connection, the simulation time and Ts (animate! uses them), and the page's Julia script.\n▶ Run in Julia runs the script in Julia Editor. ■ Stop ends a running animate! early."),
    ("5 · Mechanics: the free-body diagram",
     "The page runs the mechanism from the start position with constant inputs. The controller blocks do not act here.\nPick a part on the left. It is cut free from the rest, with an arrow for every force and a curved arrow for every moment on it: weight, joint reactions, motors, springs, dampers, friction and contacts. A dashed arrow shows m·a.\nMove the replay slider: the arrows and the tables follow. The arrows keep one scale during a run; a thin arrow is longer than the scale says, so read its value.\nSprings and dampers are always shown, with 0 when they give nothing (at rest length, no speed). If nothing moves, set a start position or speed.\nThe part it carries pushes back with the opposite force (action and reaction): choose the other part to see it.\nThe tables check ΣF = m·a and ΣM = Iα + ω × Iω about the centre of mass G.\nA part is a body with all that is fixed to it. Drag to turn the picture, use the wheel to zoom, double-click for the first view."),
    ("5 · Mechanics: the equations of motion",
     "The nonlinear equations of the model, read from MuJoCo without a small-angle approximation: one for each joint, then the matrices M(q), h(q, q̇), D, s(q), g(q) and B.\nThe coefficients are numbers for the present parameters: change a mass or a length and they change. A built-in system also has its hand derivation with letters below: put the numbers in and compare.\n📋 LaTeX copies them for a report. 📋 Julia copies functions that give the accelerations qdd(q, v, u).\n∂ Linearise opens the Linearisation page: the same model for small motions about a point.\nA free or ball joint has no equations of this form; its free-body diagram works."),
    ("KinetusLab ▸ Blocks",
     "KinetusLab's diagram is Simscape and Simulink style. Drag blocks from the Library onto the canvas, or click them.\nThe MuJoCo library (physical blocks, as Simscape Multibody): World Frame, Rigid Transform, Solid, the joints, Spring-Damper, External Force and Transform Sensor.\nThe Control library (signals, as Simulink): sources (Signal Generator: sine, square, sawtooth or triangle), Sum, Gain, Integrator, Transfer Fcn and Saturation.\nSinks: Scope, Display (the value on the block), To File (a CSV file after each run), To Workspace (simout.time and simout.data in Julia Editor after each run) and Stop Simulation (ends the run).\nControllers: PID, Lead-Lag, State Feedback (with ⚙ Design K (LQR)…), MPC Controller, State MPC, Relay and Julia Function (your own code).\nThe Electrical library (circuits, as Simscape Electrical): Resistor, Capacitor, Inductor, Electrical Reference, voltage and current sources (from an input signal or a constant), voltage and current sensors and the Electromechanical Converter (a DC motor's coupling to a joint). Terminals join into nodes without a direction; click a circuit block for the circuit's equations.\nThe Arduino library (a real board, as Simulink's Arduino Connected IO): Analog Input, Digital Input, Encoder, IMU, Digital Output, PWM and Motor Driver read and write the board's pins every sample time Ts while ▶ Run runs the model in real time.\n⚡ Build & run in the toolbar checks the board, uploads the sketch if it is missing, then runs. Model settings shows whether the board is connected and ready, what to do next, its port and Ts. Every output switches off when the run ends. Nine examples to start from are in New ▸ Examples… ▸ Arduino (Connected IO).\nEvery block has a help page (as Simulink's block reference): ? Help in its panel, F1, right-click ▸ Help (also on a Library block) or Help ▸ Block reference. It gives the equation, the ports and parameters, the MuJoCo element, the matching Simulink or Simscape block and models that use it.\nA Solid with mass 0 is look-only. A model of signal blocks only needs no World Frame.\nNumber fields take expressions such as 2*pi or 9.81*0.3^2.\nModel parameters (click the background ▸ Model settings) are names such as b = 150 that every field can use, e.g. b/2.237."),
    ("KinetusLab ▸ Two models at once",
     "File ▸ Open in new window… (Ctrl+Shift+O) opens a second model beside this one; File ▸ New model in new window (Ctrl+Shift+N) starts a new one.\nTo build a new model from parts of an old one: select the blocks in the old model, Ctrl+C, then Ctrl+V in the new one. Windows key + ← / → puts the two windows side by side.\nThe wires among the blocks and the model parameters they use come along. If the new model already has a parameter with that name, its value there is kept, and a message tells you when the two values differ.\nA model can have several World Frames: they are all the same frame. Parts copied without their World need a wire to one. A Rigid Transform after the World moves a pasted mechanism aside.\nJulia and Julia Editor work with the window you opened first."),
    ("KinetusLab ▸ Wiring",
     "Drag from a port to another port. Blue squares are frames: connected frames coincide.\nA joint moves its follower frame F relative to its base frame B. Triangles are signals, from an output to an input.\nTick a joint's Actuation for a force input, and its Sensing for angle and rate outputs.\nJoints can form a closed loop (a four-bar linkage, a slider-crank: New ▸ Closed mechanisms). One joint of the loop becomes a constraint, the start position is moved until the loop closes, and the linear model has only the independent joints as states.\nA joint can also have Coulomb friction, end stops and a torque/force limit. Linearisation leaves these out and says so.\nDrag a wire segment to move it. Double-click a wire to route it again. A dot marks a branch point.\nThe arrow keys move the selected blocks (Shift+arrow: five times further). Drag the background to select the blocks in a rectangle (Shift adds to the selection).\nAs in Simulink: the wheel zooms, Space+drag or middle-drag pans, Space fits the diagram, Ctrl+drag or right-drag on a block copies it, Shift while dragging keeps the move straight.\nQuick insert: type a block name on the empty canvas (or double-click it) and press Enter.\nRight-click a block, the selection, a wire or the background (or Shift+F10) for its menu (Block parameters, Create subsystem, Mask, Flip, Cut, Copy, Duplicate, Delete …).\nSubsystems: select blocks and press ⧉ Group (Ctrl+G), the ⧉ Group chip next to the selection, or right-click ▸ Create subsystem from selection. Double-click a subsystem to open it in a tab; ⧉ New window (or right-click ▸ Open in new window) shows a level in its own window.\n🎭 Mask (Ctrl+M) gives a subsystem its own icon and parameters. Ctrl+U looks under the mask."),
    ("KinetusLab ▸ Running",
     "▶ Run (F5) simulates with MuJoCo at the fixed time step h. It always starts over: a run in progress stops, the Scopes are cleared (⋯ More ▸ Keep previous runs keeps up to 8 earlier runs) and the 3-D view goes back to the start. ■ Stop or Esc ends the run and keeps the result so far.\nThe Scopes plot the signals, and the 3-D view replays the motion. Earlier runs are drawn pale and dotted, the current run solid.\nEach run is named by what changed, for example 'run 2 · Kd: k 0 → 0.05'; only the traces that changed carry it.\nBlocks see y(t_k); their outputs are held over the step h (a ZOH at h).\nTransfer Fcn/Lead-Lag integrate their state with RK4 under that held input, Integrator/PID with Euler.\nThe mechanics use implicitfast (first order, the default) or RK4 (fourth order, about 4× the cost): Model settings ▸ Integrator.\nThe PID block differentiates the error (Simulink's form); KinetusLab.jl's PID differentiates the measurement.\nProblems are listed on the right. Click one to select its block."),
    ("KinetusLab ▸ Toolboxes",
     "Your own blocks in the Library, as MATLAB's toolboxes. Group the blocks (Ctrl+G), give the subsystem a mask with its parameters (Ctrl+M), then right-click it ▸ 💾 Save to Library….\nIt is then under Toolboxes in the Library for every model: drag it, click it, or type its name on the canvas.\nThe model keeps its own copy: it opens on a computer without the toolbox, and an old model does not change when you save the block again.\nCourse rigs comes with KinetusLab: a DC motor, the MinSeg robot and the rotary pendulum. Its examples are in 📚 Examples.\nA toolbox is a folder: 📂 My toolboxes in the Library opens Documents\\KinetusLab\\toolboxes, where new ones are made (those an earlier version saved are still read). To give one to a student, copy its folder; to install one, put its folder there.\nA toolbox holds no code, so a subsystem with a Julia Function block cannot be saved in one yet."),
    ("KinetusLab ▸ Labs",
     "📚 Examples has worked models and the Virtual controls lab: cruise control, DC motor and PID labs, and four rigs.\nEach lab opens with a Lab task card: the goal, what to change, what to observe and the numbers to expect.\nEach lab canvas shows only its loop. The rig and its plant-side blocks are one masked block.\nExamples and labs open read-only: change values and ▶ Run freely; to add, move or wire blocks, 💾 Save as… your own copy first."),
    ("KinetusLab ▸ The Analysis window",
     "📈 Analyse ▾ beside ▶ Run opens the Analysis window on the page you want: step response, Bode plot, linear model, or forces and equations. Its first line says from which input to which output.\nTo choose them on the diagram: right-click a source block ▸ Use as analysis input. Right-click a signal or a block ▸ Use as analysis output. The signal needs no Scope, and the diagram stays as it is.\nThe Analysis window always analyses this diagram and follows every edit, so the diagram, the Analysis window and Julia Editor run one model and one controller.\nTo analyse a built-in system instead (pendulum, cart-pole, DC motor … with hand-derived equations), pick it in the Analysis window's SYSTEM card; ↩ Back to the KinetusLab diagram, the chip on KinetusLab's toolbar or any edit here brings the diagram back. Julia's T and Ts follow its stop time and time step h.\nThe signal blocks are written as <name>_controller.jl, so a Julia run gives the same motion as ▶ Run.\nWhile Julia runs the model, KinetusLab's 3-D view and Scopes show it live.\nSave (Ctrl+S) writes a .kinetus file (double-click it to open it in KinetusLab); models saved as .scape.json by earlier versions still open, and Save makes a .kinetus copy. Ctrl+Z and Ctrl+Y undo and redo."),
    ("Model Editor (own window)",
     "Write or load your own MJCF model (File ▸ Open model, Ctrl+O). Compile it to see its joints, actuators and \
      sensors, then Add to system list to analyse it in the Analysis window.\nModels are stored in the user_models \
      folder (%APPDATA%\\KinetusLab\\user_models when installed; shared with the Python edition when run from source).\n\
      Changed text that is not saved (Save XML or Add to system list) is asked about before it is replaced and before KinetusLab quits. Closing only this window keeps it."),
    ("Layout and themes",
     "Drag the dividers between the panels to resize them; double-click a divider to reset it.\n\
      View ▸ Theme: Light, Dark, High contrast (for projectors), Sepia (low glare), Midnight blue and Colour-blind safe.\n\
      View ▸ Zoom zooms every window. In the Analysis window the keys are Ctrl + / Ctrl − / Ctrl 0; in KinetusLab these keys zoom only the diagram. Every window opens full screen.\n\
      Help ▸ Keyboard shortcuts lists every key. F5 runs the page shown; Ctrl+1 … Ctrl+5 open the page tabs."),
    ("Mouse in the 3-D view",
     "Left-drag rotates, right-drag pans, the wheel zooms, double-click resets the camera."),
];

/// Small settings file next to the custom-model folder (only the theme for now).
fn settings_path() -> std::path::PathBuf {
    let p = settings_dir().join("kinetuslab_settings.json");
    // the settings of 0.9 ("MuJoCo Lab"), when they were not moved with the folder (source tree, tests)
    let old = settings_dir().join("mujoco_lab_settings.json");
    if !p.exists() && old.is_file() {
        let _ = std::fs::copy(&old, &p);
    }
    p
}

/// Folder of the settings file.
pub(super) fn settings_dir() -> std::path::PathBuf {
    let dir = common::models_dir();
    // tests (MUJOCO_LAB_MODELS set): the settings stay inside that folder, so two test folders side by
    // side never share a settings file (F391); the installed app keeps them beside user_models
    if std::env::var_os("MUJOCO_LAB_MODELS").is_some() {
        return dir.join("_settings");
    }
    dir.parent().map(|p| p.to_path_buf()).unwrap_or(dir)
}

/// WP58 (U4): the autosave folder of the first KinetusLab window, `settings\autosave`; another window
/// open at the same time has its own inside it (`window2`, `window3`, …).
fn autosave_root() -> std::path::PathBuf {
    settings_dir().join("autosave")
}

/// This window's autosave folder.
fn autosave_dir() -> std::path::PathBuf {
    SESSION.lock().unwrap().as_ref().map_or_else(autosave_root, |s| s.1.clone())
}

/// The blocks copied last in any KinetusLab window (Ctrl+C), for a paste in another one.
fn clip_path() -> std::path::PathBuf {
    settings_dir().join("copied_blocks.kinetus")
}

/// The most KinetusLab windows with an autosave folder of their own.
const MAX_WINDOWS: usize = 16;

fn slot_dir(root: &std::path::Path, k: usize) -> std::path::PathBuf {
    if k == 0 { root.to_path_buf() } else { root.join(format!("window{}", k + 1)) }
}

/// The open `session.lock` of this window and its autosave folder (see [`start_session`]).
static SESSION: std::sync::Mutex<Option<Session>> = std::sync::Mutex::new(None);
type Session = (std::fs::File, std::path::PathBuf);

/// Open the lock file so that no other program can open it; an error when one has it open.
fn open_lock(path: &std::path::Path, create: bool) -> std::io::Result<std::fs::File> {
    let mut o = std::fs::OpenOptions::new();
    o.write(true).create(create);
    #[cfg(windows)]
    std::os::windows::fs::OpenOptionsExt::share_mode(&mut o, 0);
    o.open(path)
}

fn autosaves_in(dir: &std::path::Path) -> Vec<std::path::PathBuf> {
    let mut v: Vec<std::path::PathBuf> = std::fs::read_dir(dir).map(|r| r.filter_map(|e| e.ok()).map(|e| e.path())
        .filter(|p| crate::scape::is_model_file(p)).collect()).unwrap_or_default();
    v.sort();
    v
}

/// Another KinetusLab window is open.
fn other_windows() -> bool {
    let own = SESSION.lock().unwrap().as_ref().map(|s| s.1.clone());
    (0..MAX_WINDOWS).map(|k| slot_dir(&autosave_root(), k)).filter(|d| Some(d) != own.as_ref())
        .map(|d| d.join("session.lock")).any(|l| l.exists() && open_lock(&l, false).is_err())
}

/// WP58: mark a session as running (a lock file, removed on a clean exit) and return the autosaved
/// models to offer when the last session did not end cleanly.
fn start_session() -> Option<Vec<std::path::PathBuf>> {
    let (s, files) = start_session_in(&autosave_root());
    *SESSION.lock().unwrap() = s;
    files
}

/// [`start_session`] with the autosave folder `root`. The lock file stays open, not shared, while the
/// window is open: the next KinetusLab window cannot open it and takes the next folder, so each keeps
/// its own autosaves. What windows that crashed left behind is moved into this one's folder.
fn start_session_in(root: &std::path::Path) -> (Option<Session>, Option<Vec<std::path::PathBuf>>) {
    let mut own = None;
    let mut crashed = false;
    for k in 0..MAX_WINDOWS {
        let dir = slot_dir(root, k);
        let lock = dir.join("session.lock");
        let was = lock.exists();
        if own.is_none() {
            let _ = std::fs::create_dir_all(&dir);
            let Ok(f) = open_lock(&lock, true) else { continue };
            crashed = was;
            if !was {
                // a clean last exit: old autosaves are not needed
                for f in autosaves_in(&dir) {
                    let _ = std::fs::remove_file(f);
                }
            }
            own = Some((f, dir));
        } else if was {
            let Ok(f) = open_lock(&lock, false) else { continue };
            let to = &own.as_ref().unwrap().1;
            for p in autosaves_in(&dir) {
                let stem = p.file_stem().and_then(|s| s.to_str()).unwrap_or("model").to_string();
                let free = (1..).map(|i| to.join(if i == 1 { format!("{stem}{}", crate::scape::FILE_SUFFIX) }
                                                 else { format!("{stem}_{i}{}", crate::scape::FILE_SUFFIX) })).find(|q| !q.exists()).unwrap();
                crashed |= std::fs::rename(&p, free).is_ok();
            }
            drop(f);
            let _ = std::fs::remove_file(&lock);
        }
    }
    let files = own.as_ref().map(|s| autosaves_in(&s.1)).unwrap_or_default();
    (own, if crashed && !files.is_empty() { Some(files) } else { None })
}

/// WP58: a clean exit: the session lock and the autosaves go (`keep`: these autosaves stay, and the
/// lock too, so the next start asks again).
fn end_session(keep: &[std::path::PathBuf]) {
    // closing the file lets it be removed
    let Some((lock, dir)) = SESSION.lock().unwrap().take() else { return };
    drop(lock);
    end_session_in(&dir, keep);
}

fn end_session_in(dir: &std::path::Path, keep: &[std::path::PathBuf]) {
    let mut kept = false;
    for p in autosaves_in(dir) {
        if keep.contains(&p) {
            kept = true;
        } else {
            let _ = std::fs::remove_file(p);
        }
    }
    if !kept {
        let _ = std::fs::remove_file(dir.join("session.lock"));
    }
}

#[cfg(all(test, windows))]
mod session_tests {
    use super::*;

    /// Two windows at once have an autosave folder each; after a crash of both the next start offers
    /// the models of both, also when they have the same name.
    #[test]
    fn each_window_has_its_own_autosaves() {
        let root = std::env::temp_dir().join(format!("kl_session_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let (a, fa) = start_session_in(&root);
        let (b, fb) = start_session_in(&root);
        let (a, b) = (a.unwrap(), b.unwrap());
        assert_eq!((fa, fb), (None, None));
        assert_eq!((&a.1, &b.1), (&root, &root.join("window2")));
        assert!(open_lock(&root.join("session.lock"), false).is_err(), "held by the first");
        std::fs::write(a.1.join("model.kinetus"), "a").unwrap();
        std::fs::write(b.1.join("model.kinetus"), "b").unwrap();
        // a third window leaves both alone
        let (c, fc) = start_session_in(&root);
        assert_eq!((&c.as_ref().unwrap().1, fc), (&root.join("window3"), None));
        // all three end without closing properly
        drop((a, b, c));
        let (d, fd) = start_session_in(&root);
        let fd = fd.unwrap();
        assert_eq!(fd, [root.join("model.kinetus"), root.join("model_2.kinetus")]);
        assert_eq!(std::fs::read_to_string(&fd[1]).unwrap(), "b");
        assert!(!root.join("window2/session.lock").exists());
        drop(d);
        // a clean exit leaves no lock: nothing is offered
        std::fs::remove_file(root.join("session.lock")).unwrap();
        let (e, fe) = start_session_in(&root);
        assert_eq!(fe, None);
        drop(e);
        std::fs::remove_dir_all(&root).unwrap();
    }

    /// Later: that autosave stays through a clean exit and is offered again; the others go.
    #[test]
    fn an_autosave_put_off_is_offered_again() {
        let root = std::env::temp_dir().join(format!("kl_session_later_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let (a, _) = start_session_in(&root);
        for n in ["a", "b"] {
            std::fs::write(root.join(format!("{n}.kinetus")), n).unwrap();
        }
        drop(a);
        end_session_in(&root, &[root.join("b.kinetus")]);
        let (b, fb) = start_session_in(&root);
        assert_eq!(fb, Some(vec![root.join("b.kinetus")]));
        drop(b);
        end_session_in(&root, &[]);
        assert!(!root.join("session.lock").exists() && !root.join("b.kinetus").exists());
        let (c, fc) = start_session_in(&root);
        assert_eq!(fc, None);
        drop(c);
        std::fs::remove_dir_all(&root).unwrap();
    }
}

/// Listen for Julia on the link's port.
fn start_link(ctx: &egui::Context) -> crate::link::LinkServer {
    let ctx = ctx.clone();
    let port = std::env::var("MUJOCO_LAB_LINK_PORT").ok().and_then(|v| v.parse().ok()).unwrap_or(crate::link::DEFAULT_PORT);
    crate::link::LinkServer::start(port, move || ctx.request_repaint())
}

/// Start another KinetusLab window (a program of its own: its own model, runs and windows).
/// `args`: the model to open, or `--recover <autosave>`, or `--new` (it starts at New model).
pub(super) fn open_kinetuslab(args: &[&std::ffi::OsStr]) -> Result<(), String> {
    let exe = std::env::current_exe().map_err(|e| e.to_string())?;
    std::process::Command::new(exe).args(args).env("MUJOCO_LAB_SPLASH", "0").spawn().map(|_| ()).map_err(|e| e.to_string())
}

/// WP57 (F315): log the font atlas when it gets full (over half) or is rebuilt (its fill drops).
/// Letters went missing when their uploads came in the wrong order (fixed in
/// `third_party/eframe-0.35.0-compat`); `MUJOCO_LAB_FONT_CHECK=<file>` checks every frame for it.
pub(crate) fn log_font_atlas(ctx: &egui::Context) {
    use std::sync::atomic::{AtomicU32, Ordering};
    static LAST: AtomicU32 = AtomicU32::new(0);
    static PPP: AtomicU32 = AtomicU32::new(0);
    // the fill is measured against the atlas's largest height (16 384 px), so a rebuild shows as
    // any drop, however small
    let r = ctx.fonts(|f| f.font_atlas_fill_ratio());
    let last = f32::from_bits(LAST.swap(r.to_bits(), Ordering::Relaxed));
    let ppp = ctx.pixels_per_point();
    let ppp0 = f32::from_bits(PPP.swap(ppp.to_bits(), Ordering::Relaxed));
    if ppp != ppp0 {
        log_line(&format!("pixels per point {ppp0} → {ppp} (viewport {:?})", ctx.viewport_id()));
    }
    if r < last {
        log_line(&format!("font atlas rebuilt: fill {:.3} % → {:.3} % (viewport {:?})", 100.0 * last, 100.0 * r, ctx.viewport_id()));
    } else if r > 0.5 && (r * 20.0).floor() > (last * 20.0).floor() {
        log_line(&format!("font atlas {:.0} % full", 100.0 * r));
    }
}

/// WP57 (F315): append a line to `kinetuslab_log.txt` in the settings folder (font-atlas
/// recreations, GL errors around MuJoCo's drawing). Kept under 1 MB: a bigger log starts again.
pub(crate) fn log_line(msg: &str) {
    use std::io::Write;
    let dir = settings_dir();
    let _ = std::fs::create_dir_all(&dir);
    let path = dir.join("kinetuslab_log.txt");
    let big = std::fs::metadata(&path).is_ok_and(|m| m.len() > 1 << 20);
    let f = std::fs::OpenOptions::new().create(true).write(true).append(!big).truncate(big).open(&path);
    if let Ok(mut f) = f {
        let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64());
        let _ = writeln!(f, "{t:.3} {msg}");
    }
}

/// A name safe for a file name.
/// A model's name without the app's and Julia's suffixes: "cartpole (changed) (Julia)" → "cartpole".
pub(super) fn file_stem_name(name: &str) -> &str {
    let mut n = name.trim();
    loop {
        let m = n.trim_end_matches(" (Julia)").trim_end_matches(" (changed)").trim();
        if m == n || m.is_empty() {
            return n;
        }
        n = m;
    }
}

pub(super) fn sanitize(name: &str) -> String {
    name.chars().map(|c| if c.is_alphanumeric() || c == '-' || c == '_' { c } else { '_' }).collect()
}

/// Start the Julia IDE (julia_editor.exe next to this program), opening `file` if given. Returns a
/// message for the status bar.
pub(super) fn launch_ide(file: Option<&std::path::Path>) -> String {
    launch_ide_args(&[], file)
}

/// [`launch_ide`] with extra arguments (`--run` runs the file once Julia is up).
pub(super) fn launch_ide_args(args: &[&str], file: Option<&std::path::Path>) -> String {
    try_launch_ide(args, file).unwrap_or_else(|e| e)
}

/// [`launch_ide_args`], telling a failure from a start.
pub(super) fn try_launch_ide(args: &[&str], file: Option<&std::path::Path>) -> Result<String, String> {
    let exe = std::env::current_exe().ok().and_then(|p| p.parent().map(|d| d.join("julia_editor.exe")));
    match exe.filter(|e| e.is_file()) {
        Some(exe) => {
            let mut cmd = std::process::Command::new(exe);
            cmd.args(args);
            if let Some(f) = file {
                cmd.arg(f);
            }
            match cmd.spawn() {
                Ok(_) => Ok(match file {
                    Some(f) => format!("Opened {} in Julia Editor", f.display()),
                    None => "Started Julia Editor".into(),
                }),
                Err(e) => Err(format!("Could not start Julia Editor: {e}")),
            }
        }
        None => Err(match file {
            Some(f) => format!("Julia Editor was not found; the script is in {}", f.display()),
            None => "Julia Editor (julia_editor.exe) was not found next to KinetusLab".into(),
        }),
    }
}


pub(super) fn read_settings() -> serde_json::Value {
    std::fs::read_to_string(settings_path()).ok()
        .and_then(|s| serde_json::from_str(&s).ok()).unwrap_or_else(|| serde_json::json!({}))
}

pub(super) fn write_setting(key: &str, value: serde_json::Value) {
    let p = settings_path();
    let mut v = read_settings();
    if !v.is_object() {
        v = serde_json::json!({});
    }
    v[key] = value;
    if let Some(d) = p.parent() {
        let _ = std::fs::create_dir_all(d);
    }
    let _ = std::fs::write(&p, serde_json::to_string_pretty(&v).unwrap_or_default());
}

fn load_theme() -> Option<theme::Theme> {
    theme::Theme::from_key(read_settings().get("theme")?.as_str()?)
}

/// Settings keys of the Model Builder's and the Model Editor's window geometry.
const CHILD_KEYS: [&str; 2] = ["window_analysis", "window_editor"];

/// View ▸ Zoom: one step in (1) or out (−1), or back to 100 % (0); saved for the next start (F111).
fn zoom_step(ctx: &egui::Context, dir: i32) {
    let z = if dir == 0 { 1.0 } else { ((ctx.zoom_factor() * 10.0).round() + dir as f32) / 10.0 };
    let z = z.clamp(0.5, 2.5);
    ctx.set_zoom_factor(z);
    write_setting("zoom", serde_json::Value::from(z as f64));
}

fn save_theme(t: theme::Theme) {
    write_setting("theme", serde_json::Value::from(t.key()));
}

/// Window position and size (in points) plus the maximised flag, remembered between runs.
#[derive(Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
struct WindowGeom {
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    maximized: bool,
}

impl WindowGeom {
    fn load(key: &str) -> Option<WindowGeom> {
        let g: WindowGeom = serde_json::from_value(read_settings().get(key)?.clone()).ok()?;
        // ignore nonsense (e.g. a window saved on a monitor that is no longer attached)
        let ok = g.w >= 400.0 && g.h >= 300.0 && g.w < 20000.0 && g.h < 20000.0
            && g.x > -g.w + 120.0 && g.y > -20.0 && g.x < 15000.0 && g.y < 10000.0;
        ok.then_some(g)
    }

    fn save(&self, key: &str) {
        if let Ok(v) = serde_json::to_value(self) {
            write_setting(key, v);
        }
    }

    /// Current geometry; while maximised keep the last normal position and size.
    fn observe(ctx: &egui::Context, prev: Option<WindowGeom>) -> Option<WindowGeom> {
        ctx.input(|i| {
            let vp = i.viewport();
            if vp.minimized == Some(true) || vp.fullscreen == Some(true) {
                return prev;
            }
            let maximized = vp.maximized == Some(true);
            if maximized {
                return prev.map(|g| WindowGeom { maximized: true, ..g });
            }
            let outer = vp.outer_rect?;
            let inner = vp.inner_rect?;
            Some(WindowGeom { x: outer.min.x.round(), y: outer.min.y.round(), w: inner.width().round(), h: inner.height().round(), maximized: false })
        })
    }
}

/// Monospace fonts Julia Editor offers for code (View ▸ Font size ▸ Code font): name and file. Only the
/// ones installed on this PC are listed (Windows has the first five; the rest if the user installed them).
pub(super) const CODE_FONTS: &[(&str, &str)] = &[
    ("Consolas", "consola.ttf"),
    ("Cascadia Mono", "CascadiaMono.ttf"),
    ("Cascadia Code", "CascadiaCode.ttf"),
    ("Lucida Console", "lucon.ttf"),
    ("Courier New", "cour.ttf"),
    ("JuliaMono", "JuliaMono-Regular.ttf"),
    ("JetBrains Mono", "JetBrainsMono-Regular.ttf"),
    ("Fira Code", "FiraCode-Regular.ttf"),
    ("Source Code Pro", "SourceCodePro-Regular.ttf"),
    ("DejaVu Sans Mono", "DejaVuSansMono.ttf"),
];

/// A font file in Windows' font folder or the user's own (fonts installed "for me only").
pub(super) fn font_file(file: &str) -> Option<std::path::PathBuf> {
    let user = std::env::var_os("LOCALAPPDATA").map(|d| std::path::PathBuf::from(d).join("Microsoft/Windows/Fonts"));
    [Some(std::path::PathBuf::from("C:/Windows/Fonts")), user].into_iter().flatten().map(|d| d.join(file)).find(|p| p.is_file())
}

/// The [`CODE_FONTS`] installed here.
pub(super) fn code_fonts() -> Vec<(&'static str, std::path::PathBuf)> {
    CODE_FONTS.iter().filter_map(|(n, f)| font_file(f).map(|p| (*n, p))).collect()
}

/// The file of a code font setting: a name from [`CODE_FONTS`] or the path of a .ttf / .otf file.
pub(super) fn code_font_path(setting: &str) -> Option<std::path::PathBuf> {
    let s = setting.trim();
    match CODE_FONTS.iter().find(|(n, _)| n.eq_ignore_ascii_case(s)) {
        Some((_, f)) => font_file(f),
        None => Some(std::path::PathBuf::from(s)).filter(|p| p.is_file()),
    }
}

/// Can egui draw code with this font file? (egui stops the program on a file it cannot read.)
pub(super) fn check_code_font(bytes: &[u8]) -> Result<(), String> {
    use skrifa::MetadataProvider;
    let f = skrifa::FontRef::from_index(bytes, 0).map_err(|_| "not a TrueType or OpenType font (.ttf / .otf)".to_string())?;
    let cm = f.charmap();
    if let Some(c) = "aZ09(){}=+".chars().find(|&c| cm.map(c).is_none()) {
        return Err(format!("the font has no '{c}': it cannot show code"));
    }
    Ok(())
}

/// The app's fonts: Segoe UI, Consolas for numbers and code (or `code`, a font file's bytes checked
/// by [`check_code_font`], in front of it), Segoe UI Symbol behind both, and the TeX fonts.
fn font_definitions(code: Option<Vec<u8>>) -> egui::FontDefinitions {
    let mut fonts = egui::FontDefinitions::default();
    let dir = std::path::Path::new("C:/Windows/Fonts");
    let mut add = |name: &str, file: &str, family: egui::FontFamily, front: bool| {
        if let Ok(bytes) = std::fs::read(dir.join(file)) {
            fonts.font_data.insert(name.into(), Arc::new(egui::FontData::from_owned(bytes)));
            let fam = fonts.families.entry(family).or_default();
            if front { fam.insert(0, name.into()) } else { fam.push(name.into()) }
        }
    };
    add("segoeui", "segoeui.ttf", egui::FontFamily::Proportional, true);
    add("seguisym", "seguisym.ttf", egui::FontFamily::Proportional, false);
    add("consola", "consola.ttf", egui::FontFamily::Monospace, true);
    add("seguisym_m", "seguisym.ttf", egui::FontFamily::Monospace, false);
    add("segoeui_m", "segoeui.ttf", egui::FontFamily::Monospace, false);
    if let Some(bytes) = code {
        fonts.font_data.insert("code".into(), Arc::new(egui::FontData::from_owned(bytes)));
        fonts.families.entry(egui::FontFamily::Monospace).or_default().insert(0, "code".into());
    }
    tex::install_fonts(&mut fonts);
    fonts
}

/// Use this font file for code (Julia Editor), or the default with `None`; Err (and nothing changed)
/// when the file cannot be read or is not a font for code.
pub(super) fn set_code_font(ctx: &egui::Context, file: Option<&std::path::Path>) -> Result<(), String> {
    let bytes = match file {
        Some(p) => {
            let b = std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?;
            check_code_font(&b).map_err(|e| format!("{}: {e}", p.file_name().and_then(|s| s.to_str()).unwrap_or("")))?;
            Some(b)
        }
        None => None,
    };
    ctx.set_fonts(font_definitions(bytes));
    Ok(())
}

fn setup_fonts(ctx: &egui::Context) {
    ctx.set_fonts(font_definitions(None));
    ctx.global_style_mut(|s| {
        s.spacing.item_spacing = vec2(8.0, 5.0);
        s.spacing.slider_width = 190.0;
    });
}

/// Window icon, decoded from the embedded assets/icon.png (made by tools/make_icon.py).
/// The programs' icons (assets/icons): window icons, Julia Editor's toolbar and Apps menu, the splash.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
pub enum Icon {
    KinetusLab,
    Analysis,
    JuliaLab,
    Builder,
    Editor,
    Scopes,
}

/// A program's icon as RGBA (256 × 256).
pub fn program_icon(icon: Icon) -> Option<egui::IconData> {
    let bytes: &[u8] = match icon {
        Icon::KinetusLab => include_bytes!("../../assets/icon.png"),
        Icon::Analysis => include_bytes!("../../assets/icons/analysis.png"),
        Icon::JuliaLab => include_bytes!("../../assets/icons/julia_editor.png"),
        Icon::Builder => include_bytes!("../../assets/icons/model_builder.png"),
        Icon::Editor => include_bytes!("../../assets/icons/model_editor.png"),
        Icon::Scopes => include_bytes!("../../assets/icons/scopes.png"),
    };
    png_rgba(bytes)
}

/// The programs KinetusLab (the diagram, the main window) opens: (request, icon, label, tooltip).
pub(super) const MAIN_PROGRAMS: [(&str, Icon, &str, &str); 4] = [
    ("analysis", Icon::Analysis, "Analysis", "Open-loop and frequency response, linearisation and control (PID, Julia) \
      of the model, with the 3-D view — in its own window"),
    ("editor", Icon::Editor, "Model Editor", "Write or load an MJCF model — in its own window"),
    ("scopes", Icon::Scopes, "Scopes", "The model's Scopes in their own floating window"),
    ("julia", Icon::JuliaLab, "Julia Editor", "The Julia IDE: scripts, command window and Pluto notebooks that drive this app"),
];

/// The five windows, in the order every window's strip shows them (audit 2026-12-11 #5).
pub(super) const WINDOWS: [(&str, Icon, &str, &str); 5] = [
    ("main", Icon::KinetusLab, "KinetusLab", "The model's block diagram — the main window (closing it quits)"),
    MAIN_PROGRAMS[0],
    MAIN_PROGRAMS[1],
    MAIN_PROGRAMS[2],
    MAIN_PROGRAMS[3],
];

/// A program's icon, made once.
pub(super) fn prog_tex(ctx: &egui::Context, icon: Icon) -> Option<egui::TextureHandle> {
    let id = egui::Id::new(("program_icon", icon));
    if let Some(t) = ctx.data(|d| d.get_temp::<Option<egui::TextureHandle>>(id)) {
        return t;
    }
    let t = icon_texture(ctx, icon);
    ctx.data_mut(|d| d.insert_temp(id, t.clone()));
    t
}

/// The window strip every window shows (audit 2026-12-11 #5): the five windows in one order; the
/// window you are in is a filled chip (not a button), and a dot under a name says that window is
/// open. `open` follows [`WINDOWS`]. Returns the request of the button clicked.
pub(super) fn window_strip(ui: &mut Ui, here: &str, open: &[bool]) -> Option<&'static str> {
    let mut out = None;
    ui.horizontal(|ui| {
        for (k, (req, icon, label, tip)) in WINDOWS.iter().enumerate() {
            let tex = prog_tex(ui.ctx(), *icon);
            if *req == here {
                let fill = theme::pal().select;
                egui::Frame::new().fill(fill).corner_radius(4.0).inner_margin(egui::Margin::symmetric(6, 2)).show(ui, |ui| {
                    ui.set_min_height(24.0);
                    ui.horizontal_centered(|ui| {
                        if let Some(t) = &tex {
                            ui.add(egui::Image::new(t).fit_to_exact_size(vec2(22.0, 22.0)));
                        }
                        ui.label(RichText::new(*label).size(14.0).strong().color(theme::on_fill(fill)));
                    });
                }).response.on_hover_text(format!("You are in {label}"));
                continue;
            }
            let text = RichText::new(*label).size(14.0);
            let btn = match tex {
                Some(t) => egui::Button::new((egui::Image::new(&t).fit_to_exact_size(vec2(22.0, 22.0)), text)),
                None => egui::Button::new(text),
            };
            let is_open = open.get(k).copied().unwrap_or(false);
            let r = ui.add(btn.min_size(vec2(0.0, 28.0)));
            if is_open {
                let c = r.rect.center_bottom() - vec2(0.0, 3.0);
                ui.painter().circle_filled(c, 2.5, theme::pal().ok);
            }
            let tip = if is_open { format!("{tip} (open: brings it to the front)") } else { tip.to_string() };
            if r.on_hover_text(tip).clicked() {
                out = Some(*req);
            }
        }
    });
    out
}

/// The Windows menu: each program with its 16 px icon.
pub(super) fn program_menu(ui: &mut Ui, progs: &[(&'static str, Icon, &'static str, &'static str)]) -> Option<&'static str> {
    let mut out = None;
    for (req, icon, label, tip) in progs {
        let b = match prog_tex(ui.ctx(), *icon) {
            Some(t) => egui::Button::new((egui::Image::new(&t).fit_to_exact_size(vec2(16.0, 16.0)), *label)),
            None => egui::Button::new(*label),
        };
        if ui.add(b).on_hover_text(*tip).clicked() {
            ui.close();
            out = Some(*req);
        }
    }
    out
}

/// The Help menu of every window (the Analysis window's adds the same items by hand).
const HELP_ITEMS: [(&str, &str); 7] = [("guide", "Teaching guide"), ("keys", "Keyboard shortcuts"), ("manual", "KinetusLab.jl manual"),
                                       ("arduino", "Arduino sketch…"), ("updates", "Updates…"), ("sponsor", SPONSOR_LABEL), ("about", "About")];
/// Help ▸ Sponsor: the author's GitHub Sponsors page, in the browser.
pub(super) const SPONSOR_URL: &str = "https://github.com/sponsors/isboonto";
pub(super) const SPONSOR_LABEL: &str = "♥ Sponsor KinetusLab";
pub(super) const SPONSOR_TIP: &str = "KinetusLab is free. If it helps your course, you can support it through GitHub Sponsors \
                                      (opens github.com/sponsors/isboonto in your browser)";
/// Open the Sponsors page; the status line's message.
pub(super) fn open_sponsor() -> String {
    match ide::open_url(SPONSOR_URL) {
        Ok(()) => "Opened the GitHub Sponsors page in your browser: thank you".into(),
        Err(e) => format!("Could not open the browser ({e}): the page is {SPONSOR_URL}"),
    }
}
pub(super) const UPDATES_TIP: &str = "Update KinetusLab, Julia Editor or KinetusLab.jl on its own, from an update file or the \
                                      update source: no need to run the whole setup again";
pub(super) const ARDUINO_TIP: &str = "Save the KinetusLab IO sketch for the Arduino blocks: upload it to the board once with the Arduino IDE";

/// Help ▸ Arduino sketch… and Model settings ▸ ⬇ Save the Arduino sketch…: ask for a folder and save the
/// KinetusLab IO sketch there (in its own KinetusLabIO folder, as the Arduino IDE wants). (ok, message)
pub(super) fn save_arduino_sketch() -> (bool, String) {
    let Some(dir) = rfd::FileDialog::new().set_title("Save the Arduino sketch in this folder").pick_folder() else {
        return (true, "The Arduino sketch was not saved".into());
    };
    match crate::arduino::save_sketch(&dir) {
        Ok(f) => (true, format!("Saved the Arduino sketch {}: open it in the Arduino IDE, choose your board and port, and Upload",
                                f.display())),
        Err(e) => (false, format!("Could not save the Arduino sketch in {}: {e}", dir.display())),
    }
}

pub(super) const MANUAL_TIP: &str = "The Julia package's manual (HTML, opens in your browser): simulate, linearise, controllers, identification, plots";

/// KinetusLab's Windows and Help menus (in the diagram's menu bar).
pub(super) fn app_menus(ui: &mut Ui, shared: &mut Shared) {
    ui.menu_button("Windows", |ui| {
        if let Some(r) = program_menu(ui, &WINDOWS) {
            shared.app_req.push(r);
        }
    });
    ui.menu_button("Help", |ui| {
        for (req, label) in HELP_ITEMS {
            if ui.button(label).on_hover_text(match req { "manual" => MANUAL_TIP, "updates" => UPDATES_TIP, "sponsor" => SPONSOR_TIP, "arduino" => ARDUINO_TIP, _ => "" }).clicked() {
                ui.close();
                shared.app_req.push(req);
            }
            // after the Teaching guide: every block's help page (as Simulink's block reference)
            if req == "guide" && ui.add(egui::Button::new("Block reference").shortcut_text(RichText::new("F1").weak()))
                .on_hover_text("A help page for every block: equation, ports, parameters, the matching Simulink block. \
                                F1 on a selected block opens its page.").clicked() {
                ui.close();
                shared.app_req.push("blockref");
            }
        }
    });
}

/// The menus of the Model Editor and Scopes windows (audit 2026-12-11 #5): File (the window's own
/// items, then Close window) · View · Windows · Help, in the order of the other windows. Returns
/// the request of a Windows or Help item.
pub(super) fn window_menus(ui: &mut Ui, file: impl FnOnce(&mut Ui)) -> Option<&'static str> {
    let mut out = None;
    egui::MenuBar::new().ui(ui, |ui| {
        let r = ui.menu_button("File", |ui| {
            file(ui);
            ui.separator();
            if ui.button("Close window").clicked() {
                ui.close();
                ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
            }
        });
        // test hook MUJOCO_LAB_WINDOW_MENU=File: keep it open (screenshots)
        if std::env::var("MUJOCO_LAB_WINDOW_MENU").ok().as_deref() == Some("File") {
            let id = egui::Popup::default_response_id(&r.response);
            if !egui::Popup::is_id_open(ui.ctx(), id) {
                egui::Popup::open_id(ui.ctx(), id);
            }
        }
        ui.menu_button("View", |ui| view_menu_extras(ui, false));
        ui.menu_button("Windows", |ui| {
            if let Some(r) = program_menu(ui, &WINDOWS) {
                out = Some(r);
            }
        });
        let h = ui.menu_button("Help", |ui| {
            for (req, label) in HELP_ITEMS {
                if ui.button(label).on_hover_text(match req { "manual" => MANUAL_TIP, "updates" => UPDATES_TIP, "sponsor" => SPONSOR_TIP, "arduino" => ARDUINO_TIP, _ => "" }).clicked() {
                    ui.close();
                    out = Some(req);
                }
            }
        });
        // test hook MUJOCO_LAB_WINDOW_MENU=Help: keep it open (screenshots)
        if std::env::var("MUJOCO_LAB_WINDOW_MENU").ok().as_deref() == Some("Help") {
            let id = egui::Popup::default_response_id(&h.response);
            if !egui::Popup::is_id_open(ui.ctx(), id) {
                egui::Popup::open_id(ui.ctx(), id);
            }
        }
    });
    out
}

/// View menu items every window shares: the theme, the splash screen and the zoom. `keys`: the window
/// zooms with Ctrl + / Ctrl − / Ctrl 0 (in KinetusLab these keys zoom the diagram, so they are not shown).
pub(super) fn view_menu_extras(ui: &mut Ui, keys: bool) {
    ui.label(RichText::new("Theme").strong());
    let cur = theme::current();
    for t in theme::Theme::ALL {
        if ui.radio(cur == t, t.label()).clicked() {
            theme::apply(ui.ctx(), t);
            save_theme(t);
            ui.close();
        }
    }
    ui.separator();
    let mut on = splash::setting_on("app_splash");
    if ui.checkbox(&mut on, "Show the splash screen at start").changed() {
        write_setting("app_splash", serde_json::Value::from(on));
    }
    ui.separator();
    ui.label(RichText::new(format!("Zoom ({:.0} %)", ui.ctx().zoom_factor() * 100.0)).strong());
    let item = |text: &'static str, key: &'static str| {
        let b = egui::Button::new(text);
        if keys { b.shortcut_text(RichText::new(key).weak()) } else { b }
    };
    if ui.add(item("Zoom in", "Ctrl +")).clicked() {
        zoom_step(ui.ctx(), 1);
    }
    if ui.add(item("Zoom out", "Ctrl −")).clicked() {
        zoom_step(ui.ctx(), -1);
    }
    if ui.add(item("Actual size", "Ctrl 0")).clicked() {
        zoom_step(ui.ctx(), 0);
        ui.close();
    }
}

/// A program's icon as a texture (Julia Editor's toolbar).
pub(super) fn icon_texture(ctx: &egui::Context, icon: Icon) -> Option<egui::TextureHandle> {
    let i = program_icon(icon)?;
    Some(ctx.load_texture(format!("icon_{icon:?}"),
        egui::ColorImage::from_rgba_unmultiplied([i.width as usize, i.height as usize], &i.rgba),
        egui::TextureOptions::LINEAR))
}

/// KinetusLab while its splash screen shows: the splash is drawn first, then the app loads (its
/// models, pages and windows), then the window becomes the app's (saved place and size).
struct Boot {
    splash: Option<splash::Splash>,
    app: Option<App>,
    frames: u32,
    /// the window after the splash: size, place, maximized
    after: ([f32; 2], Option<egui::Pos2>, bool),
}

impl eframe::App for Boot {
    fn on_exit(&mut self, gl: Option<&eframe::glow::Context>) {
        if let Some(a) = &mut self.app {
            a.on_exit(gl);
        }
    }

    fn ui(&mut self, ui: &mut Ui, frame: &mut eframe::Frame) {
        if let Some(sp) = &self.splash {
            self.frames += 1;
            // load once the splash is on the screen
            if self.app.is_none() && self.frames >= 3 {
                self.app = Some(App::new(ui.ctx()));
            }
            let t = sp.secs();
            let loaded = self.app.is_some();
            if !sp.hold && loaded && (t > 1.5 || splash::Splash::skipped(ui)) {
                let (size, pos, max) = self.after;
                splash::finish(ui.ctx(), size, [820.0, 560.0], pos, max);
                self.splash = None;
            } else {
                let (status, state) = if loaded {
                    (format!("Ready  ·  MuJoCo {}", crate::mj::version()), splash::State::Ready)
                } else {
                    (splash::dots("Loading the models", t), splash::State::Busy)
                };
                egui::CentralPanel::default().frame(egui::Frame::NONE).show(ui, |ui| sp.draw(ui, &status, state));
                // MUJOCO_LAB_SPLASH_SHOT=<png> (with MUJOCO_LAB_SPLASH=hold): save the splash and quit
                if let Some(path) = std::env::var_os("MUJOCO_LAB_SPLASH_SHOT").filter(|_| loaded && t > 2.0) {
                    if let Some(img) = screenshot_event(ui) {
                        let ok = std::fs::File::create(&path).ok().and_then(|f| {
                            let mut e = png::Encoder::new(std::io::BufWriter::new(f), img.size[0] as u32, img.size[1] as u32);
                            e.set_color(png::ColorType::Rgba);
                            e.set_depth(png::BitDepth::Eight);
                            e.write_header().ok()?.write_image_data(img.as_raw()).ok()
                        });
                        let _ = ok;
                        ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                    } else if self.frames % 30 == 0 && has_size(ui.ctx(), egui::ViewportId::ROOT) {
                        ui.ctx().send_viewport_cmd(egui::ViewportCommand::Screenshot(Default::default()));
                    }
                }
                return;
            }
        }
        let app = self.app.get_or_insert_with(|| App::new(ui.ctx()));
        app.ui(ui, frame);
    }
}

/// Let the program we are about to ask to come to the front take the focus. Windows lets only the
/// program in front hand it over: without this, a script KinetusLab opened in a running Julia Editor (or
/// a window Julia Editor asked KinetusLab for) stayed behind the other windows, as if nothing happened.
pub fn allow_foreground() {
    #[cfg(windows)]
    {
        #[link(name = "user32")]
        unsafe extern "system" {
            fn AllowSetForegroundWindow(pid: u32) -> i32;
        }
        // ASFW_ANY: whichever process asks next
        unsafe {
            AllowSetForegroundWindow(u32::MAX);
        }
    }
}

fn window_icon() -> Option<egui::IconData> {
    program_icon(Icon::KinetusLab)
}

fn png_rgba(bytes: &[u8]) -> Option<egui::IconData> {
    let dec = png::Decoder::new(std::io::Cursor::new(bytes));
    let mut reader = dec.read_info().ok()?;
    let mut buf = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buf).ok()?;
    (info.color_type == png::ColorType::Rgba && info.bit_depth == png::BitDepth::Eight).then(|| egui::IconData {
        rgba: buf[..info.buffer_size()].to_vec(),
        width: info.width,
        height: info.height,
    })
}

pub fn run() {
    let mut viewport = egui::ViewportBuilder::default();
    if let Some(icon) = window_icon() {
        viewport = viewport.with_icon(icon);
    }
    // MUJOCO_LAB_SIZE=<w>x<h> sets the initial window size (testing small screens)
    let test_size = std::env::var("MUJOCO_LAB_SIZE").ok()
        .and_then(|v| v.split_once('x').and_then(|(w, h)| Some([w.trim().parse::<f32>().ok()?, h.trim().parse::<f32>().ok()?])));
    let testing = test_size.is_some() || std::env::var_os("MUJOCO_LAB_SCREENSHOT").is_some();
    // N3: every start is full screen (maximized); the size and place are not remembered
    let saved: Option<WindowGeom> = None;
    let full = !testing;
    let size = test_size.or(saved.map(|g| [g.w, g.h])).unwrap_or([1560.0, 960.0]);
    // the splash screen while the app loads (View ▸ Show the splash screen at start;
    // MUJOCO_LAB_SPLASH=0/1/hold for tests); the window then takes its saved place and size
    let (show, hold) = splash::wanted("MUJOCO_LAB_SPLASH", "app_splash");
    let viewport = viewport.with_title("KinetusLab — System Modelling and Analysis");
    let viewport = if show {
        viewport.with_inner_size(splash::SIZE).with_decorations(false).with_resizable(false)
    } else {
        let mut v = viewport.with_inner_size(size).with_min_inner_size([820.0, 560.0]).with_resizable(true)
            .with_maximized(full);
        if let Some(g) = saved {
            v = v.with_position([g.x, g.y]).with_maximized(g.maximized);
        }
        v
    };
    let opts = eframe::NativeOptions {
        viewport,
        centered: show,
        depth_buffer: 24,
        multisampling: 4,
        ..Default::default()
    };
    let after = (size, saved.map(|g| egui::pos2(g.x, g.y)), full || saved.is_some_and(|g| g.maximized));
    let boot = move |cc: &eframe::CreationContext<'_>| -> Box<dyn eframe::App> {
        if show {
            setup_fonts(&cc.egui_ctx);
            Box::new(Boot {
                splash: Some(splash::Splash::new(&cc.egui_ctx, &splash::MUJOCO_LAB, Icon::KinetusLab, hold)),
                app: None,
                frames: 0,
                after,
            })
        } else {
            Box::new(App::new(&cc.egui_ctx))
        }
    };
    updates::at_start(crate::update::Part::App, env!("CARGO_PKG_VERSION"));
    let r = eframe::run_native("KinetusLab", opts, Box::new(move |cc| Ok(boot(cc))));
    updates::restart_if_asked();
    if let Err(e) = r {
        eprintln!("KinetusLab failed to start: {e}");
        // release builds have no console, so also show the error in a dialog
        let _ = rfd::MessageDialog::new()
            .set_level(rfd::MessageLevel::Error)
            .set_title("KinetusLab")
            .set_description(format!(
                "KinetusLab could not start:\n\n{e}\n\nIt needs OpenGL 2.1 or newer (compatibility profile). \
                 Updating the graphics driver usually fixes this."))
            .show();
    }
}

#[cfg(test)]
mod guide_tests {
    /// Julia Editor's code font: the Windows fonts are found and accepted; a file that is not a font,
    /// or a font without the letters of code, is refused before egui sees it.
    #[test]
    fn code_font_choices() {
        let fonts = super::code_fonts();
        assert!(fonts.iter().any(|(n, _)| *n == "Consolas"), "{fonts:?}");
        for (n, p) in &fonts {
            assert_eq!(super::check_code_font(&std::fs::read(p).unwrap()), Ok(()), "{n}");
            assert_eq!(super::code_font_path(n).as_ref(), Some(p));
        }
        assert!(super::code_font_path("cascadia mono").is_some() == fonts.iter().any(|(n, _)| *n == "Cascadia Mono"));
        assert!(super::code_font_path("No Such Font").is_none());
        assert!(super::check_code_font(b"not a font").unwrap_err().contains("not a TrueType"));
    }

    /// F278: the file the app gives Julia is named after the model, without "(changed)" / "(Julia)".
    #[test]
    fn model_file_stem() {
        assert_eq!(super::file_stem_name("cartpole (changed) (Julia)"), "cartpole");
        assert_eq!(super::file_stem_name("cartpole_rs (Julia)"), "cartpole_rs");
        assert_eq!(super::file_stem_name("Mass-spring-damper"), "Mass-spring-damper");
        assert_eq!(super::file_stem_name(" (changed)"), "(changed)");
    }

    #[test]
    fn guide_wording() {
        for (h, body) in super::GUIDE {
            for bad in ["Time response", "Julia IDE", "Julia (IDE)", "Physics step", "Simulate runs"] {
                assert!(!body.contains(bad) && !h.contains(bad), "{h}: '{bad}'");
            }
            for line in body.lines() {
                assert!(line.chars().count() <= 400, "{h}: a line of {} characters", line.chars().count());
            }
        }
    }
}

/// Whether viewport `id` has a size of at least 1×1 pixel: a screenshot of a window that is still 0 wide
/// (opening, minimised) panics inside egui_glow ("chunk size must be non-zero", Dyad retest N3).
pub fn has_size(ctx: &egui::Context, id: egui::ViewportId) -> bool {
    ctx.input_for(id, |i| i.viewport().inner_rect.is_some_and(|r| r.width() >= 1.0 && r.height() >= 1.0))
}

/// B2: the Model Editor's typed text is never taken without asking (the app driven frame by frame).
#[cfg(test)]
mod editor_work_tests {
    use super::*;

    struct Rig {
        ctx: egui::Context,
        app: App,
        time: f64,
        texts: Vec<(egui::Rect, String)>,
        commands: Vec<egui::ViewportCommand>,
    }

    fn texts(s: &egui::Shape, out: &mut Vec<(egui::Rect, String)>) {
        match s {
            egui::Shape::Text(t) => out.push((t.galley.rect.translate(t.pos.to_vec2()), t.galley.text().to_string())),
            egui::Shape::Vec(v) => v.iter().for_each(|s| texts(s, out)),
            _ => {}
        }
    }

    impl Rig {
        fn new() -> Rig {
            let ctx = egui::Context::default();
            let mut app = App::new(&ctx);
            ctx.set_embed_viewports(true);
            app.recover = None;
            let mut r = Rig { ctx, app, time: 0.0, texts: vec![], commands: vec![] };
            r.n(4);
            r
        }
        /// One frame; `close`: the ✕ of KinetusLab was pressed.
        fn f(&mut self, events: Vec<egui::Event>, close: bool) {
            self.time += 0.05;
            let mut raw = egui::RawInput { events, time: Some(self.time), focused: true,
                screen_rect: Some(egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(1900.0, 1100.0))), ..Default::default() };
            if close {
                raw.viewports.entry(egui::ViewportId::ROOT).or_default().events.push(egui::ViewportEvent::Close);
            }
            let app = &mut self.app;
            let mut frame = eframe::Frame::_new_kittest();
            let o = self.ctx.run_ui(raw, |ui| eframe::App::ui(app, ui, &mut frame));
            self.texts.clear();
            for c in &o.shapes {
                texts(&c.shape, &mut self.texts);
            }
            self.commands = o.viewport_output.get(&egui::ViewportId::ROOT).map(|v| v.commands.clone()).unwrap_or_default();
        }
        fn n(&mut self, k: usize) {
            for _ in 0..k {
                self.f(vec![], false);
            }
        }
        fn closed(&self) -> bool {
            self.commands.contains(&egui::ViewportCommand::Close)
        }
        /// Click the button that says `s`; true when KinetusLab was told to close in one of the frames.
        fn click(&mut self, s: &str) -> bool {
            let p = self.texts.iter().rfind(|t| t.1 == s).unwrap_or_else(|| panic!("no '{s}' in {:?}", self.texts)).0.center();
            let b = |pressed| egui::Event::PointerButton { pos: p, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
            self.f(vec![egui::Event::PointerMoved(p)], false);
            self.n(1);
            self.f(vec![b(true)], false);
            let mut closed = self.closed();
            self.f(vec![b(false)], false);
            closed |= self.closed();
            for _ in 0..4 {
                self.n(1);
                closed |= self.closed();
            }
            closed
        }
        fn asks(&self) -> bool {
            self.texts.iter().any(|t| t.1.starts_with("Save changes to ") && t.1.ends_with("in the Model Editor?"))
        }
        fn editor_text(&mut self) -> String {
            self.app.editor.text_mut().clone()
        }
    }

    /// The Model Editor open, with text typed into it.
    fn typed() -> (Rig, String) {
        let mut r = Rig::new();
        r.app.open_editor();
        r.app.editor.text_mut().push_str("<!-- typed -->");
        r.n(4);
        let text = r.editor_text();
        (r, text)
    }

    #[test]
    fn load_template_and_the_diagrams_mjcf_ask_first() {
        let (mut r, text) = typed();
        r.click("Load template");
        assert!(r.editor_text() == text, "Load template took the typed text");
        assert!(r.asks(), "{:?}", r.texts);
        r.click("Cancel");
        assert!(!r.asks() && r.editor_text() == text);
        // closing the Model Editor's window keeps the text
        r.app.show_editor = false;
        r.n(3);
        // the diagram's "Open the MJCF in the Model Editor"
        let sent = text.replace("typed", "from the diagram");
        r.app.shared.to_editor = Some(("diagram".into(), sent.clone()));
        r.n(4);
        assert!(r.editor_text() == text, "the diagram's MJCF took the typed text");
        assert!(r.app.show_editor && r.asks(), "{:?}", r.texts);
        r.click("Don't save");
        assert!(r.editor_text() == sent && !r.asks() && !r.app.editor.unsaved());
        // nothing typed since: no question
        r.app.shared.to_editor = Some(("diagram".into(), text.clone()));
        r.n(4);
        assert!(!r.asks() && r.editor_text() == text);
    }

    #[test]
    fn open_model_asks_before_the_file_dialog() {
        let (mut r, text) = typed();
        // File ▸ Open model / Ctrl+O of the Analysis window or the Model Editor
        r.app.open_model_requested = true;
        r.n(4);
        assert!(r.editor_text() == text && r.asks(), "{:?}", r.texts);
        r.click("Cancel");
        assert!(!r.asks() && r.editor_text() == text);
    }

    #[test]
    fn quitting_asks_about_the_editors_text() {
        // ✕ on KinetusLab, also with the Model Editor closed
        for open in [true, false] {
            let (mut r, text) = typed();
            r.app.show_editor = open;
            r.n(3);
            r.f(vec![], true);
            assert!(r.commands.contains(&egui::ViewportCommand::CancelClose), "open {open}: {:?}", r.commands);
            r.n(3);
            assert!(r.asks() && !r.texts.iter().any(|t| t.1 == "Close KinetusLab?"), "open {open}: {:?}", r.texts);
            assert!(!r.click("Cancel"), "Cancel must not quit");
            assert!(!r.asks() && r.editor_text() == text);
            // File ▸ Quit
            r.app.quit = true;
            r.f(vec![], false);
            assert!(!r.closed(), "File ▸ Quit dropped the typed text");
            r.n(3);
            assert!(r.asks());
            assert!(r.click("Don't save") && r.app.close_ok, "Don't save quits");
        }
        // untouched: File ▸ Quit goes at once
        let mut r = Rig::new();
        r.app.quit = true;
        r.f(vec![], false);
        assert!(r.closed() && !r.asks());
    }

    /// The diagram's question comes first, then the editor's; never the windows question after them.
    #[test]
    fn quitting_with_both_unsaved() {
        let (mut r, text) = typed();
        r.app.builder.recover(&{
            let p = std::env::temp_dir().join(format!("kl_both_{}.kinetus", std::process::id()));
            crate::scape::save_file(&p, "m", &crate::scape::blank()).unwrap();
            p
        });
        r.n(4);
        assert!(r.app.builder.modified());
        r.f(vec![], true);
        r.n(3);
        assert!(r.texts.iter().any(|t| t.1 == "Save changes to 'm'?") && !r.asks(), "{:?}", r.texts);
        assert!(!r.click("Don't save"), "the editor's text is still unsaved");
        assert!(r.asks() && r.editor_text() == text, "{:?}", r.texts);
        assert!(r.click("Don't save"));
    }
}
