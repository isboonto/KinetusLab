//! Model Builder window (Simscape style): drag multibody and signal blocks from the library onto a
//! canvas, wire frames to frames and outputs to inputs, set block parameters, then ▶ Run — MuJoCo
//! simulates the mechanism, the signal blocks run at every step, Scopes plot the results and the
//! 3-D view replays the motion. The model can drive the main window's graph tabs or be added to
//! the system list. Engine: [`crate::scape`].

mod toolbox_ui;
use toolbox_ui::{ToolDrag, lib_tile};
use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, mpsc};
use std::time::Instant;

use eframe::egui::{self, Align2, AtomExt, Color32, FontId, Id, Pos2, Rect, RichText, Sense, Shape as EShape, Stroke, StrokeKind, Ui, Vec2, pos2, vec2};
use egui_plot::{Line, Plot, VLine};

use super::Shared;
use super::common::*;
use super::view3d::View3D;
use crate::builder;
use crate::core::Plant;
use super::wire_route;
use crate::scape::{self, Axis, BKind, BType, Block, Diagram, Inertia, Issue, PortKind, PortRef, Shape, BLOCK_W};

#[derive(Clone, PartialEq)]
enum Sel {
    Block(u32),
    Wire(usize),
}

/// Quick insert (Simulink): typing on the empty canvas, or double-clicking it, opens a search box at
/// the pointer; Enter adds the chosen block there.
struct QuickInsert {
    /// where the block goes, in canvas coordinates
    at: [f32; 2],
    text: String,
    /// the highlighted match (↑ ↓)
    pick: usize,
    /// give the text field the keyboard focus (once, when the box opens)
    focus: bool,
}

/// Other names students and MATLAB users type for a block (lower case).
const QUICK_ALIASES: &[(&str, BType)] = &[
    ("tf", BType::TransferFcn), ("transfer function", BType::TransferFcn), ("pid", BType::Pid),
    ("slider", BType::Prismatic), ("hinge", BType::Revolute), ("ball joint", BType::Spherical),
    ("free joint", BType::Free), ("body", BType::Solid), ("mass", BType::Solid), ("spring", BType::SpringDamper),
    ("damper", BType::SpringDamper), ("add", BType::Sum), ("subtract", BType::Sum), ("plot", BType::Scope), ("number", BType::Display), ("csv", BType::ToFile), ("workspace", BType::ToWorkspace), ("simout", BType::ToWorkspace), ("stop", BType::StopSim), ("halt", BType::StopSim),
    ("limit", BType::Saturation), ("integral", BType::Integrator), ("sine", BType::Sine),
    ("square", BType::SigGen), ("sawtooth", BType::SigGen), ("triangle", BType::SigGen), ("function generator", BType::SigGen),
    ("battery", BType::VoltageSource), ("dc", BType::VoltageSource), ("in1", BType::Inport),
    ("out1", BType::Outport), ("lqr", BType::StateFeedback), ("bang-bang", BType::Relay), ("on-off", BType::Relay),
    ("julia", BType::JuliaFcn), ("matlab function", BType::JuliaFcn), ("ground", BType::World),
];

/// A line of Quick insert: a block of the Library, or a toolbox's (file, name, description, toolbox).
#[derive(Clone)]
enum QuickHit {
    Block(BType),
    Tool(std::path::PathBuf, String, String, String),
}

/// The library blocks that match `q`, best first: the name starts with it, then a word of the name
/// does, then an alias, then the name or the description contains it. An empty `q` lists them all.
fn quick_matches(q: &str) -> Vec<BType> {
    let q = q.trim().to_lowercase();
    let mut all: Vec<BType> = Vec::new();
    for (_, items) in scape::LIBRARY {
        for t in *items {
            if !all.contains(t) {
                all.push(*t);
            }
        }
    }
    if q.is_empty() {
        return all;
    }
    let rank = |t: &BType| -> Option<u8> {
        let name = t.label().to_lowercase();
        if name.starts_with(&q) {
            Some(0)
        } else if name.split(|c: char| !c.is_alphanumeric()).any(|w| w.starts_with(&q)) {
            Some(1)
        } else if QUICK_ALIASES.iter().any(|(a, b)| b == t && a.starts_with(&q)) {
            Some(2)
        } else if name.contains(&q) {
            Some(3)
        } else if t.tip().to_lowercase().contains(&q) {
            Some(4)
        } else {
            None
        }
    };
    let mut hits: Vec<(u8, usize, BType)> = all.iter().enumerate().filter_map(|(k, t)| rank(t).map(|r| (r, k, *t))).collect();
    hits.sort_by_key(|h| (h.0, h.1));
    hits.into_iter().map(|h| h.2).collect()
}

enum Drag {
    /// `start`: the block's position when the drag began (Shift keeps the move horizontal or vertical)
    Move { id: u32, off: Vec2, start: [f32; 2] },
    /// dragging the corner handle of block `id`: its size
    Resize { id: u32 },
    /// drag on the background (as in Simulink): select the blocks in a rectangle (canvas
    /// coordinates); with Shift/Ctrl they are added to the selection
    Select { from: Vec2, add: bool },
    /// drawing a wire from port `from`; `at`: where it was grabbed when it branches off a line
    /// (Ctrl+drag on a wire, N9), for the preview
    Wire { from: PortRef, at: Option<Vec2> },
    /// moving wire `i`: its vertical segment sideways, or (horizontal) up and down; `at`: for a
    /// wire drawn through bends (N9), the segment's current x (vertical) or y, whose bends move
    Route { i: usize, vertical: bool, at: Option<f32> },
    /// moving the branch point (dot) of the wires leaving output `src`: their shared vertical trunk
    Branch { src: PortRef },
    Pan,
}

/// A simulation running on a worker thread (the window stays responsive; ■ Stop cancels it).
struct Job {
    cancel: Arc<AtomicBool>,
    progress: Arc<AtomicU32>,
    rx: mpsc::Receiver<Result<scape::SimOut, Vec<Issue>>>,
    t0: Instant,
    name: String,
    /// the diagram that is simulated (for the staleness check)
    ran: Diagram,
    /// a run with Arduino blocks: the run so far (drawn while it runs) and the Scope signals' names
    /// as the canvas shows them (inside subsystems)
    live: Option<Arc<std::sync::Mutex<scape::Live>>>,
    live_names: HashMap<String, String>,
    /// a run with Arduino blocks in subsystems: each block of the run → its path on the canvas
    live_paths: HashMap<u32, Vec<u32>>,
}

/// ▶ Run of a model with Arduino blocks, on the worker thread: open the board (a pretend one with
/// MUJOCO_LAB_FAKE_ARDUINO), then run in real time.
fn run_on_board(d: &Diagram, name: &str, cancel: &AtomicBool, progress: &AtomicU32, live: Arc<std::sync::Mutex<scape::Live>>)
    -> Result<scape::SimOut, Vec<Issue>> {
    use crate::arduino::{Board, FakeBoard, SerialBoard};
    let (mut fake, mut real);
    // the previous run (▶ Run pressed again) lets go of the port within a sample time: wait for it
    let _port = crate::arduino::lock_board();
    if cancel.load(Ordering::Relaxed) {
        return Err(vec![Issue { block: None, msg: "stopped".into(), error: false, blocks: vec![], path: vec![] }]);
    }
    let board: &mut dyn Board = if std::env::var_os("MUJOCO_LAB_FAKE_ARDUINO").is_some() {
        fake = FakeBoard::new(d.arduino.ts.max(d.timestep));
        &mut fake
    } else {
        match SerialBoard::open(&d.arduino.port) {
            Ok(b) => {
                real = b;
                &mut real
            }
            Err(e) => return Err(vec![Issue { block: None, msg: format!("Arduino: {e}"), error: true, blocks: vec![], path: vec![] }]),
        }
    };
    let mut hw = scape::HwRun { board, real_time: true, live: Some(live) };
    d.simulate_hw(name, cancel, progress, &mut hw)
}

pub struct ScapeTab {
    diagram: Diagram,
    /// the shown diagram's wire routes (diagram coordinates) and the fingerprint they were made for
    route_cache: std::cell::RefCell<(u64, Vec<Option<Vec<wire_route::P>>>)>,
    name: String,
    sel: Option<Sel>,
    drag: Option<Drag>,
    pan: Vec2,
    zoom: f32,
    history: scape::History,
    file: Option<std::path::PathBuf>,
    /// WP58 (F317): the model as last opened or saved (name, diagram): the work is modified when it
    /// differs; taken at the end of the frame that loaded it
    clean: Option<(String, Diagram)>,
    clean_pending: bool,
    /// an action waiting for the Save / Don't save / Cancel answer, and the answer given
    ask: Option<Pending>,
    ask_bypass: bool,
    /// the user answered the Save question for a quit: the app may close now
    pub quit_now: bool,
    template: usize,
    /// the New model / Examples window: its section (None: closed) and the models it lists
    gallery: Option<usize>,
    gallery_models: Vec<(&'static str, &'static str, Diagram)>,
    msg: Option<(bool, String)>,
    issues: Vec<Issue>,
    /// which error the strip above the canvas shows
    strip_idx: usize,
    /// a wire being drawn click by click (N9): from this port through these bends (canvas units)
    drawing: Option<(PortRef, Vec<[f32; 2]>)>,
    /// the corrections made when the file was opened (kept in the issue list, F174)
    load_notes: Vec<String>,
    /// the last Open failed: the model shown is the previous one, this diagram (F174); cleared
    /// once the diagram changes
    open_failed: Option<Diagram>,
    /// why the last Open failed: listed with the issues until another file is opened (F285)
    open_error: Option<String>,
    dirty: bool,
    plant: Option<Arc<Plant>>,
    view: View3D,
    out: Option<scape::SimOut>,
    /// the diagram (positions zeroed) of the last run: results are stale when it differs
    ran: Option<Diagram>,
    fit_pending: bool,
    /// Space is held (Simulink: Space alone fits, Space + drag pans, Space + F / + / − / 0 / arrows)
    space_held: bool,
    /// something was done while Space was held, so its release does not fit
    space_used: bool,
    /// keyboard view requests, served where the canvas rectangle is known: a zoom factor (0 = 100 %),
    /// a pan in points and in pages, fit the selection
    key_zoom: Option<f32>,
    key_pan: Vec2,
    key_pan_pages: Vec2,
    fit_sel_pending: bool,
    /// Quick insert (Simulink): a search box on the canvas to add a block by typing its name
    quick: Option<QuickInsert>,
    /// close the lab card on the next frame (Fit needs the room), once per loaded model
    collapse_card: bool,
    card_folded: bool,
    /// whether a block was selected on the last frame (the 3-D preview folds while one is, F206)
    side_sel: Option<bool>,
    /// text being typed into a field that is applied only when valid (name, polynomials)
    edits: HashMap<(u32, &'static str), String>,
    /// the block `edits` is of: its path and type (another block can have the same id)
    edits_of: Option<(Vec<u32>, BType)>,
    /// the opened models an undo can go back to, by [`scape::History::doc`]
    docs: HashMap<u32, DocCtx>,
    doc_seq: u32,
    /// the code file of each Julia Function block, by its path, when `code_name` was the model's name
    code_seen: HashMap<Vec<u32>, std::path::PathBuf>,
    code_name: Option<String>,
    /// opened or without a file: its name (and so its code) is looked up once it has a Julia Function block
    code_open: bool,
    /// run once the next frame (test hook / toolbar)
    run_requested: bool,
    /// last valid MJCF (for the system list and the Model Editor)
    xml: Option<String>,
    /// the simulation in progress
    job: Option<Job>,
    /// the signal blocks as a Julia controller (None: the diagram does not build)
    jl_ctrl: Option<String>,
    /// the Scopes float in their own window (setting "scopes_float"; otherwise below the canvas)
    pub scopes_float: bool,
    /// height of the docked Scopes as a fraction of the space below the toolbar (setting
    /// "scopes_height"; user note 2026-12-14: the docked plots should be adjustable)
    scopes_frac: f32,
    /// signals switched off in the legend above a Scope plot: (Scope block, legend entry)
    scope_hidden: std::collections::HashSet<(u32, String)>,
    /// the fraction before ⬒ Maximise, to go back to
    scopes_frac_prev: Option<f32>,
    /// the 3-D preview floats in its own window (setting "view3d_float"; otherwise in the side panel)
    pub view_float: bool,
    /// the floating Scope window is open
    pub show_scopes: bool,
    /// each Scope in a window of its own, as in Simulink (setting "scopes_split"; only while they float)
    pub scopes_split: bool,
    /// of those windows, the ones closed by the user (by Scope name; ▶ Run leaves them closed)
    scope_closed: HashSet<String>,
    /// of those windows, the one to bring to the front
    scope_focus: Option<String>,
    /// the test hook MUJOCO_LAB_SCOPE_WIN_SHOT's frame counter
    scope_win_frames: u32,
    /// ▶ Run was pressed for this model: its Scopes' own windows stay, with or without a result
    split_run: bool,
    /// a Julia run is streaming into the Scopes: for each (scope, trace) where its samples come from
    julia: Option<Vec<(usize, usize, JlSrc)>>,
    /// where the sinks of a Julia run (its `out.sinks`) get their samples; None: no such run, or its
    /// files and variables are written already
    julia_sinks: Option<Vec<JlSrc>>,
    /// a To Workspace script waiting for Julia Editor to be free, its variables, and the last look
    ws_wait: Option<(std::path::PathBuf, String, Instant)>,
    /// when the last Julia sample arrived
    julia_seen: Option<Instant>,
    /// a new run started: the Scopes forget their zoom/pan and start from the full time axis
    scope_fresh: bool,
    /// the Scopes' mouse mode (as Simulink's Scope toolbar): pan, zoom box, zoom time, zoom y
    scope_mode: ScopeMode,
    /// keep each plot's y axis fitted to the data in the time span shown
    scope_auto_y: bool,
    /// a zoom box being dragged: the plot (Scope block, unit group) and where it started
    scope_box: Option<((u32, usize), Pos2)>,
    /// zoom asked for, set on the plots in the next frame: the time range (all plots, linked) and
    /// one plot's y range
    scope_set_x: Option<(f64, f64)>,
    scope_set_y: Option<((u32, usize), (f64, f64))>,
    /// the time range the plots showed last frame (for 🔍+ and 🔍−)
    scope_xr: Option<(f64, f64)>,
    /// the screenshot hooks MUJOCO_LAB_SCOPE_ZOOM=<t0>,<t1> and MUJOCO_LAB_SCOPE_AUTOY=1 were applied
    scope_hook: bool,
    /// the Scopes' data cursors (as Simulink's Cursor Measurements): 0 off, 1 or 2 vertical lines that
    /// read every signal's value; their times; the one being dragged (and the plot it started in);
    /// the pointer was on one last frame (the plot does not pan then)
    scope_cursors: u8,
    scope_ct: [f64; 2],
    scope_grab: Option<(usize, (u32, usize))>,
    scope_near: bool,
    /// the Scope whose ✎ Edit plot window is open
    scope_edit: Option<String>,
    /// set the fixed y limits of the plots that have them (a new run, or changed in Edit plot)
    scope_apply_lims: bool,
    /// each plot's shown range last frame (Scope name, plot) → [t0, t1, y0, y1]: the exported time range
    scope_bounds: HashMap<(String, usize), [f64; 4]>,
    /// test hooks MUJOCO_LAB_SCOPE_EXPORT / MUJOCO_LAB_SCOPE_EDIT: frames drawn (they run at 10)
    scope_export_hook: u32,
    /// a run was handed to Julia Editor and its first samples have not come yet (the Scopes wait empty)
    julia_wait: bool,
    /// a run with Arduino blocks is drawn as it runs (the Scopes show every sample so far)
    hw_live: bool,
    /// the run shown before a run with Arduino blocks started (kept as a previous run when it ends)
    hw_prev: Option<scape::SimOut>,
    /// the serial ports found (read every second while the model has Arduino blocks, and on ⟳)
    arduino_ports: Option<Vec<(String, String)>>,
    arduino_ports_at: Option<Instant>,
    /// the last board check, for this port setting; and the one running on a worker thread
    board: Option<(String, crate::arduino::BoardState)>,
    board_check: Option<(String, mpsc::Receiver<crate::arduino::BoardState>)>,
    /// check the board again (⟳, another port, a board plugged in or out, an upload, a failed run)
    board_ask: bool,
    /// ⚡ Build & run was pressed for the model of this name: check, upload if needed, then run
    board_go: Option<String>,
    /// test hook MUJOCO_LAB_BOARD_GO=1: press ⚡ Build & run once
    board_go_hook: bool,
    /// ⬆ Upload the sketch to the board: running on a worker thread (its result: the status message)
    upload: Option<mpsc::Receiver<Result<String, String>>>,
    /// the subsystem shown on the canvas (block ids from the top level down; empty: the model)
    path: Vec<u32>,
    /// the subsystems open in tabs next to the model's tab
    tabs: Vec<Vec<u32>>,
    /// pan and zoom of each tab
    views: HashMap<Vec<u32>, (Vec2, f32)>,
    /// the canvas windows (Open in new window): each its own level, view and selection
    windows: Vec<CanvasView>,
    /// numbers the canvas windows (their viewport ids)
    win_seq: u64,
    /// a canvas window is being drawn (no lab card or tabs on its canvas)
    in_window: bool,
    /// a built-in example or lab, opened read-only: its name and the diagram as opened. While the
    /// diagram keeps that structure only values may change; Save as… makes it the user's own file.
    read_only: Option<(String, Diagram)>,
    /// several selected blocks (Ctrl/Shift-click or drag a rectangle on the background), e.g. to ⧉ Group them
    multi: Vec<u32>,
    /// the library search (F70)
    pub lib_filter: String,
    /// the toolboxes: blocks and examples in folders
    pub tools: toolbox_ui::Tools,
    /// the one library shown (None: all)
    pub lib_only: Option<usize>,
    /// the libraries' icons (MuJoCo, Control, Subsystems), made once
    lib_icons: Vec<Option<egui::TextureHandle>>,
    pub show_keys: bool,
    /// the Block help window (? Help, F1, right-click ▸ Help, Help ▸ Block reference)
    pub help: super::block_help::BlockHelp,
    /// ▶ Run of a model with a Julia Function block: the app runs it in Julia Editor
    pub run_in_julia: bool,
    /// when the run being drawn in real time finished (the Scopes show it up to the time since)
    reveal: Option<Instant>,
    /// the run time drawn when `reveal` was set (a speed change restarts the clock from there)
    reveal_t0: f64,
    /// the Scopes follow the 3-D replay of this run (its clock and speed); else their own clock
    reveal_view: bool,
    /// the last time drawn while revealing (the replay going back, e.g. looping, ends the reveal)
    reveal_last: f64,
    /// the parameter dialog of a masked subsystem is open (its tab path, block id)
    mask_dialog: Option<(Vec<u32>, u32)>,
    /// the masked block as it was when its parameter dialog opened (Cancel restores it, F207)
    mask_orig: Option<((Vec<u32>, u32), BKind)>,
    /// the mask editor is open (tab path, block id, the mask being edited)
    mask_edit: Option<(Vec<u32>, u32, scape::Mask)>,
    /// the State Feedback block's LQR design panel (open for this block)
    lqr: Option<LqrUi>,
    /// the last design helper result for a block: (block, ok, message)
    design_msg: Option<(u32, bool, String)>,
    /// Ctrl+C: copied blocks and the wires among them (Ctrl+V pastes them, also into another model)
    clip: Option<Clip>,
    /// the file that holds the last copy of any KinetusLab window (None: this window only, as in tests),
    /// and its time when last read or written here
    pub clip_file: Option<std::path::PathBuf>,
    clip_time: Option<std::time::SystemTime>,
    /// the canvas as last drawn (a paste lands where it can be seen)
    canvas_rect: Option<Rect>,
    /// how many times the clipboard was pasted (each paste lands a little further away)
    pastes: u32,
    /// where the canvas menu shows (right-click: the pointer; Shift+F10: the selection's centre),
    /// and that point in diagram coordinates (the menu's 📋 Paste puts the blocks there, F261)
    menu_pos: Option<(Pos2, Vec2)>,
    /// the canvas menu stays open (hook MUJOCO_LAB_SCAPE_MENU without an item)
    menu_show: bool,
    /// chosen in the canvas menu for the Analysis window
    analysis_ask: Option<AnalysisAsk>,
    /// scroll the side panel to the selection's parameters or the model settings (menu, F261)
    scroll_props: bool,
    /// Scopes: keep earlier runs to compare (at most 8)
    keep_runs: bool,
    /// the earlier runs, oldest first
    prev_runs: Vec<PrevRun>,
    /// the current run's name in the Scopes ("run 2 · Kd: k 0 → 0.05")
    cur_label: String,
    /// completed runs (numbers the runs in the legends)
    run_no: u32,
    /// the run that ended (None: forget the last one), until [`ScapeTab::publish`] hands it over
    run_out: Option<Option<std::sync::Arc<super::last_run::LastRun>>>,
    /// the (top-level) joints that close the mechanism's loops
    loops: Vec<String>,
    /// test hook MUJOCO_LAB_SCAPE_OVERLAY="Block.field=value": after the first run, set it and run again
    overlay_hook: Option<String>,
}

/// Copied blocks with their wires and the parameters they use ([`Diagram::copied`]).
#[derive(Clone)]
struct Clip {
    d: Diagram,
    /// the model they were copied from
    from: String,
    /// that model is still the one open here
    here: bool,
}

/// The view state of one canvas window ([`ScapeTab::swap_view`]).
#[derive(Default)]
struct CanvasView {
    id: u64,
    /// bring the window to the front on its next frame
    focus: bool,
    /// frames drawn (the screenshot hook MUJOCO_LAB_WIN_SHOT)
    frames: u32,
    path: Vec<u32>,
    pan: Vec2,
    zoom: f32,
    sel: Option<Sel>,
    multi: Vec<u32>,
    drag: Option<Drag>,
    drawing: Option<(PortRef, Vec<[f32; 2]>)>,
    fit_pending: bool,
    fit_sel_pending: bool,
    menu_pos: Option<(Pos2, Vec2)>,
    canvas_rect: Option<Rect>,
    quick: Option<QuickInsert>,
    key_zoom: Option<f32>,
    key_pan: Vec2,
    key_pan_pages: Vec2,
    space_held: bool,
    space_used: bool,
    routes: std::cell::RefCell<(u64, Vec<Option<Vec<wire_route::P>>>)>,
}

/// An earlier run kept for comparison in the Scopes.
struct PrevRun {
    label: String,
    t: Vec<f64>,
    scopes: Vec<scape::ScopeData>,
    /// its CSV header (F194: Export all kept runs)
    meta: crate::export::RunMeta,
    /// hidden from the plots with the Scopes' Runs ▾ list (still exported)
    hidden: bool,
}

/// The "Design K (LQR)…" panel of a State Feedback block.
struct LqrUi {
    block: u32,
    /// diagonal of Q, one weight per x input
    q: Vec<f64>,
    r: f64,
    /// the x input N makes follow r (None: keep N)
    track: Option<usize>,
    result: Option<Result<scape::LqrDesign, String>>,
    /// scroll the dialog to the result once
    scroll: bool,
}

/// An action that replaces the diagram, waiting for the Save question's answer (WP58).
#[derive(Clone, Debug)]
pub enum Pending {
    Open,
    Example(usize),
    Lab(usize),
    Gallery(usize),
    /// New ▸ Blank model
    Blank,
    /// an example of a toolbox (its file)
    ToolExample(std::path::PathBuf),
    /// a model of the system list; `true`: as a copy without a file (New ▸ Your models)
    Saved(std::path::PathBuf, bool),
    Quit,
}

/// What belongs to an opened model beside its diagram, kept while an undo can go back to it.
struct DocCtx {
    name: String,
    file: Option<std::path::PathBuf>,
    read_only: Option<(String, Diagram)>,
    clean: Option<(String, Diagram)>,
    load_notes: Vec<String>,
    code_open: bool,
}

/// What a canvas-menu item (or the multi-selection panel) does (F261); the test hook
/// MUJOCO_LAB_SCAPE_MENU runs one by its text (F262).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum MenuAct {
    Params,
    Group,
    Open,
    OpenWindow,
    LookUnder,
    Ungroup,
    Mask,
    Flip,
    Cut,
    Copy,
    Paste,
    Duplicate,
    Delete,
    SelectAll,
    Arrange,
    Fit,
    ModelSettings,
    ResetRoute,
    /// the selected block's help page (F1)
    Help,
    /// keep the selected subsystem in a toolbox
    ToLibrary,
    /// the selected source block is the Analysis window's input
    AnalysisIn,
    /// the k-th signal of [`ScapeTab::analysis_signals`] is its output
    AnalysisOut(usize),
}

/// The canvas menu's *Use as analysis input / output*: done by the frame, which has the window's choice.
#[derive(Clone, PartialEq, Debug)]
enum AnalysisAsk {
    /// (path of the diagram, the source block)
    Input(Vec<u32>, u32),
    /// (path of the diagram, the block outputs)
    Outputs(Vec<u32>, Vec<PortRef>),
}

/// The entries of 📈 Analyse ▾: the Analysis page, the text, what it shows.
const ANALYSES: [(&str, &str, &str); 4] = [
    ("time", "⏱ Step response", "Overshoot, rise and settling time from the input to the output (the page Response)"),
    ("freq", "〰 Bode plot", "Gain and phase over the frequency (the page Frequency response)"),
    ("linear", "∂ Linear model", "Poles, G(s) and the matrices A, B, C, D (the page Linearisation)"),
    ("mechanics", "⚖ Forces and equations", "Free-body diagrams and the equations of motion of the mechanism, without the controller (the page Mechanics)"),
];

/// A menu of the Builder's menu bar. The test hook MUJOCO_LAB_BUILDER_MENU=<its name> keeps it open
/// (screenshots).
fn bar_menu(ui: &mut Ui, name: &str, add: impl FnOnce(&mut Ui)) {
    let r = ui.menu_button(name, add);
    keep_open(name, &r.response);
}

fn keep_open(name: &str, r: &egui::Response) {
    if std::env::var("MUJOCO_LAB_BUILDER_MENU").ok().as_deref() == Some(name) {
        let id = egui::Popup::default_response_id(r);
        if !egui::Popup::is_id_open(&r.ctx, id) {
            egui::Popup::open_id(&r.ctx, id);
        }
    }
}

/// One line of the canvas menu: an icon column, the text, the shortcut; a separator above it.
pub struct MenuItem {
    pub icon: &'static str,
    pub label: String,
    pub key: &'static str,
    pub enabled: bool,
    pub act: MenuAct,
    pub sep: bool,
}

fn pole_list(p: &[num_complex::Complex64]) -> String {
    let mut v: Vec<_> = p.iter().filter(|z| z.im >= -1e-9).collect();
    v.sort_by(|a, b| a.re.partial_cmp(&b.re).unwrap_or(std::cmp::Ordering::Equal));
    v.iter().map(|z| if z.im.abs() > 1e-9 { format!("{} ± {}j", fmt3(z.re), fmt3(z.im)) } else { fmt3(z.re) }).collect::<Vec<_>>().join(",  ")
}

/// A designed gain with 3 decimals (what Apply writes is the full value).
fn gain_fmt(v: f64) -> String {
    if v.abs() >= 1e-3 || v == 0.0 { format!("{v:.3}") } else { format!("{v:.3e}") }
}

fn fmt3(v: f64) -> String {
    crate::core::fmt(if v.abs() < 1e-9 { 0.0 } else { v })
}

/// Where a Scope trace's samples come from in a Julia run.
#[derive(Clone, Copy)]
enum JlSrc {
    /// a signal the Builder controller reports (index into the probes)
    Probe(usize),
    /// a plant output or input (index into y / u)
    Y(usize),
    U(usize),
}

impl ScapeTab {
    /// How the Builder integrates the mechanics (for the status bar's ⓘ).
    pub fn integrator(&self) -> crate::scape::Integrator {
        self.diagram.integrator
    }

    pub fn new() -> Self {
        // a new my_model is blank (New ▸ templates and 📚 Examples give ready models)
        let d = scape::blank();
        ScapeTab {
            history: scape::History::new(&d),
            diagram: d,
            route_cache: Default::default(),
            name: "my_model".into(),
            sel: None,
            drag: None,
            pan: vec2(20.0, 20.0),
            zoom: 1.0,
            file: None,
            clean: None,
            clean_pending: true,
            ask: None,
            ask_bypass: false,
            quit_now: false,
            template: 0,
            gallery: None,
            gallery_models: vec![],
            msg: None,
            issues: vec![],
            strip_idx: 0,
            drawing: None,
            load_notes: vec![],
            open_failed: None,
            open_error: None,
            dirty: true,
            plant: None,
            view: View3D::new("scape_view"),
            out: None,
            ran: None,
            fit_pending: true,
            space_held: false,
            space_used: false,
            key_zoom: None,
            key_pan: Vec2::ZERO,
            key_pan_pages: Vec2::ZERO,
            fit_sel_pending: false,
            // screenshot hook: the box open with this text
            quick: std::env::var("MUJOCO_LAB_QUICK_INSERT").ok()
                .map(|text| QuickInsert { at: [200.0, 120.0], text, pick: 0, focus: true }),
            collapse_card: false,
            card_folded: false,
            side_sel: None,
            edits: HashMap::new(),
            edits_of: None,
            docs: HashMap::new(),
            doc_seq: 0,
            code_seen: HashMap::new(),
            code_name: None,
            code_open: true,
            run_requested: std::env::var_os("MUJOCO_LAB_SCAPE_RUN").is_some() || std::env::var_os("MUJOCO_LAB_SCAPE_OVERLAY").is_some(),
            xml: None,
            job: None,
            jl_ctrl: None,
            // MUJOCO_LAB_SCOPES_DOCK=1: docked, MUJOCO_LAB_SCOPES_HEIGHT=<fraction> (test hooks)
            scopes_float: std::env::var_os("MUJOCO_LAB_SCOPES_DOCK").is_none()
                && super::read_settings().get("scopes_float").and_then(|v| v.as_bool()).unwrap_or(true),
            scopes_frac: std::env::var("MUJOCO_LAB_SCOPES_HEIGHT").ok().and_then(|v| v.parse::<f64>().ok())
                .or_else(|| super::read_settings().get("scopes_height").and_then(|v| v.as_f64()))
                .map_or(SCOPES_FRAC_DEFAULT, |f| (f as f32).clamp(SCOPES_FRAC_MIN, SCOPES_FRAC_MAX)),
            scope_hidden: Default::default(),
            scopes_frac_prev: None,
            // MUJOCO_LAB_VIEW_FLOAT=1: floating (test hook)
            view_float: std::env::var_os("MUJOCO_LAB_VIEW_FLOAT").is_some()
                || super::read_settings().get("view3d_float").and_then(|v| v.as_bool()).unwrap_or(false),
            show_scopes: false,
            scopes_split: std::env::var("MUJOCO_LAB_SCOPES_SPLIT").map(|v| v == "1").unwrap_or_else(|_|
                super::read_settings().get("scopes_split").and_then(|v| v.as_bool()).unwrap_or(false)),
            scope_closed: HashSet::new(),
            scope_focus: None,
            scope_win_frames: 0,
            split_run: false,
            julia: None,
            julia_sinks: None,
            ws_wait: None,
            julia_seen: None,
            scope_fresh: false,
            scope_mode: ScopeMode::Pan,
            scope_auto_y: false,
            scope_box: None,
            scope_set_x: None,
            scope_set_y: None,
            scope_xr: None,
            scope_hook: false,
            scope_cursors: 0,
            scope_ct: [0.0; 2],
            scope_grab: None,
            scope_near: false,
            scope_edit: None,
            scope_apply_lims: false,
            scope_bounds: HashMap::new(),
            scope_export_hook: 0,
            julia_wait: false,
            hw_live: false,
            hw_prev: None,
            arduino_ports: None,
            arduino_ports_at: None,
            board: None,
            board_check: None,
            board_ask: false,
            board_go: None,
            board_go_hook: std::env::var_os("MUJOCO_LAB_BOARD_GO").is_some(),
            upload: None,
            path: vec![],
            tabs: vec![],
            views: HashMap::new(),
            windows: vec![],
            win_seq: 0,
            in_window: false,
            read_only: None,
            multi: vec![],
            tools: Default::default(),
            lib_filter: String::new(),
            lib_only: None,
            lib_icons: vec![],
            reveal: None,
            reveal_t0: 0.0,
            reveal_view: false,
            reveal_last: 0.0,
            run_in_julia: false,
            show_keys: false,
            help: Default::default(),
            mask_dialog: None,
            mask_orig: None,
            mask_edit: None,
            lqr: None,
            design_msg: None,
            clip: None,
            clip_file: None,
            clip_time: None,
            canvas_rect: None,
            pastes: 0,
            menu_pos: None,
            menu_show: false,
            analysis_ask: None,
            scroll_props: false,
            keep_runs: std::env::var_os("MUJOCO_LAB_SCAPE_OVERLAY").is_some(),
            prev_runs: vec![],
            run_out: None,
            cur_label: "run 1".into(),
            run_no: 0,
            loops: vec![],
            overlay_hook: std::env::var("MUJOCO_LAB_SCAPE_OVERLAY").ok(),
        }
    }

    /// The diagram on the canvas: the model, or the subsystem open in the current tab.
    fn cur(&self) -> &Diagram {
        self.diagram.at_path(&self.path).unwrap_or(&self.diagram)
    }

    fn cur_mut(&mut self) -> &mut Diagram {
        if self.diagram.at_path(&self.path).is_none() {
            self.path.clear();
        }
        let p = self.path.clone();
        self.diagram.at_path_mut(&p).unwrap()
    }

    /// Move blocks by (dx, dy) on the canvas, kept on the 5-unit grid (the arrow keys).
    fn nudge(&mut self, ids: &[u32], dx: f32, dy: f32) {
        for id in ids {
            if let Some(b) = self.cur_mut().block_mut(*id) {
                b.pos = [((b.pos[0] + dx) / 5.0).round() * 5.0, ((b.pos[1] + dy) / 5.0).round() * 5.0];
            }
        }
    }

    /// A Julia Function block anywhere in the model (also inside subsystems).
    pub fn has_julia_fcn(&self) -> bool {
        fn any(d: &scape::Diagram) -> bool {
            d.blocks.iter().any(|b| match &b.kind {
                BKind::JuliaFcn { .. } => true,
                BKind::Subsystem { inner, .. } => any(inner),
                _ => false,
            })
        }
        any(&self.diagram)
    }

    /// The code file of every Julia Function block (next to the model's Julia controller, which
    /// includes them by the blocks' names in the flattened diagram), by the block's path.
    fn code_files(&self) -> HashMap<Vec<u32>, std::path::PathBuf> {
        if !self.has_julia_fcn() {
            return HashMap::new();
        }
        let dir = super::tab_julia::script_folder();
        let (flat, paths) = self.diagram.flatten();
        flat.blocks.iter().filter(|b| matches!(b.kind, BKind::JuliaFcn { .. }))
            .filter_map(|b| Some((paths.get(&b.id)?.clone(), dir.join(scape::julia_fcn_file(self.model_name(), &b.name))))).collect()
    }

    /// The file of the code of Julia Function block `id` of the canvas shown.
    fn julia_fcn_path(&self, id: u32) -> Option<std::path::PathBuf> {
        let mut p = self.path.clone();
        p.push(id);
        self.code_files().remove(&p)
    }

    /// The code follows its block: after a rename of the model, the block or its subsystem (or Group
    /// and Ungroup) the file is copied to the new name. A file of that name that is there already is
    /// another model's: `saving_over` (its model was just replaced) keeps it as .bak, else it stays and
    /// a message says so.
    /// Returns that message.
    fn sync_code(&mut self, saving_over: bool) -> Option<String> {
        self.own_name();
        self.copy_code(saving_over)
    }

    /// Two model files of one name (week1\pendulum, week2\pendulum) would share their code: the second
    /// one opened gets a free name here, and a copy of the code ([`code_names`](super::code_names)).
    fn own_name(&mut self) {
        let Some(file) = self.file.clone().filter(|_| self.code_open && self.has_julia_fcn()) else { return };
        self.code_open = false;
        let asked = self.model_name().to_string();
        let Some(n) = super::code_names::opened(&file, &asked).filter(|n| n.name != asked) else { return };
        // the blocks it was opened with start from the shared code; one added since from a template
        if n.from != n.name && self.code_name.is_none() {
            self.name = n.from.clone();
            self.copy_code(false);
        }
        if let Some(c) = self.clean.as_mut().filter(|c| c.0 == asked) {
            c.0 = n.name.clone();
        }
        let said = self.msg.take().filter(|m| m.1.starts_with("Opened")).unwrap_or((true, String::new()));
        self.msg = Some((said.0, format!("{}{}{}", said.1, if said.1.is_empty() { "" } else { ". " }, name_note(&n, &asked))));
        self.name = n.name;
        self.dirty = true;
    }

    fn copy_code(&mut self, saving_over: bool) -> Option<String> {
        let now = self.code_files();
        let first = self.code_name.is_none();
        let was = std::mem::replace(&mut self.code_seen, now.clone());
        self.code_name = Some(self.name.clone());
        let plain = |id: &Vec<u32>| {
            let up = &id[..id.len() - 1];
            let b = self.diagram.at_path(up)?.block(*id.last()?)?;
            Some(super::tab_julia::script_folder().join(scape::julia_fcn_file(self.model_name(), &b.name)))
        };
        let mut note = None;
        for (id, to) in &now {
            let from = match was.get(id) {
                Some(f) => Some(f.clone()),
                // moved into or out of a subsystem: the file of a block that is gone, of the same name
                None if !to.is_file() => {
                    let ident = self.diagram.at_path(&id[..id.len() - 1]).and_then(|d| d.block(*id.last().unwrap()))
                        .map(|b| format!("_{}.jl", scape::julia_fcn_ident(&b.name)));
                    was.iter().filter(|(k, _)| !now.contains_key(*k)).map(|(_, f)| f)
                        .find(|f| ident.as_ref().is_some_and(|i| f.to_string_lossy().ends_with(i.as_str()))).cloned()
                        // up to 1.0.0-beta.9 the code of a block in a subsystem went to the plain name
                        .or_else(|| plain(id).filter(|p| first && id.len() > 1 && p != to && !now.values().any(|n| n == p)))
                }
                None => None,
            };
            let Some(from) = from.filter(|f| f != to && f.is_file()) else { continue };
            if to.is_file() {
                if std::fs::read(&from).ok() == std::fs::read(to).ok() {
                    continue;
                }
                if !saving_over || super::common::set_aside(to).is_err() {
                    note = Some(format!("{} is there already (another model's code): this block uses it now. Choose another name to \
                                         keep its own code, which is in {}", short(to), short(&from)));
                    continue;
                }
            }
            if let Err(e) = std::fs::copy(&from, to) {
                note = Some(format!("Could not copy the block's code to {}: {e}", to.display()));
            }
        }
        if let Some(n) = &note {
            self.msg = Some((false, n.clone()));
        }
        note
    }

    /// Open a Julia Function block's code in Julia Editor, writing it from the template first when it is
    /// new (or when `fresh`: the old file is kept as .bak).
    pub fn open_julia_fcn(&mut self, id: u32, n_in: u8, n_out: u8, fresh: bool) {
        let Some(path) = self.julia_fcn_path(id) else { return };
        let block = self.cur().block(id).map(|b| b.name.clone()).unwrap_or_default();
        let block = block.as_str();
        let model = self.model_name().to_string();
        if fresh && path.is_file() {
            let _ = std::fs::rename(&path, path.with_extension("jl.bak"));
        }
        if !path.is_file() {
            if let Err(e) = std::fs::write(&path, scape::julia_fcn_template(&model, block, n_in, n_out)) {
                self.msg = Some((false, format!("Could not write {}: {e}", path.display())));
                return;
            }
        }
        self.msg = Some((true, super::tab_julia::ide_open(&path)));
    }

    /// After a run: the To File blocks write their CSV files (a relative name in the model's folder, or
    /// the models folder for an unsaved model) and the To Workspace blocks' variables go to Julia
    /// Editor (a script it runs; it is started if needed). One status line per block or script.
    fn write_sinks(&mut self, out: &scape::SimOut) -> Vec<(bool, String)> {
        let dir = self.file.as_ref().and_then(|f| f.parent().map(|p| p.to_path_buf()))
            .unwrap_or_else(super::common::models_dir);
        let mut lines = scape::write_sink_files(out, &dir);
        self.ws_wait = None;
        match scape::workspace_script(out, &super::tab_julia::script_folder(), self.model_name()) {
            Ok(None) => {}
            Err(e) => lines.push((false, format!("To Workspace: {e}"))),
            Ok(Some(path)) => {
                let vars: Vec<&str> = out.sinks.iter().filter(|s| s.kind == Some(BType::ToWorkspace)).map(|s| s.target.as_str()).collect();
                lines.push(self.send_workspace(path, vars.join(", ")));
            }
        }
        lines
    }

    /// Have Julia Editor run the To Workspace script: now, or when what it runs is done
    /// ([`poll_workspace`](Self::poll_workspace)). (did it work, status line)
    fn send_workspace(&mut self, path: std::path::PathBuf, vars: String) -> (bool, String) {
        let file = path.file_name().unwrap_or_default().to_string_lossy().to_string();
        if std::env::var_os("MUJOCO_LAB_SCREENSHOT").is_some() {
            return (true, format!("To Workspace: {vars} in {file}"));
        }
        match super::ide_link::send("PING") {
            Ok(s) if s.contains("busy") => {
                let line = format!("To Workspace: {vars} follows when Julia Editor is free");
                self.ws_wait = Some((path, vars, Instant::now()));
                (true, line)
            }
            Ok(_) => match super::ide_link::send(&format!("RUN {}", path.display())) {
                Ok(_) => (true, format!("To Workspace: {vars} in Julia Editor")),
                Err(e) => (false, format!("To Workspace: Julia Editor did not take {file}: {e}")),
            },
            Err(_) => match super::try_launch_ide(&["--run"], Some(&path)) {
                Ok(m) => (true, format!("To Workspace: {vars} ({m})")),
                Err(e) => (false, format!("To Workspace: {vars} not loaded. {e}")),
            },
        }
    }

    /// Look every second whether Julia Editor is free for a waiting To Workspace script.
    fn poll_workspace(&mut self, shared: &mut Shared, ctx: &egui::Context) {
        let Some((_, _, at)) = &self.ws_wait else { return };
        ctx.request_repaint_after(std::time::Duration::from_secs(1));
        if at.elapsed().as_secs_f64() < 1.0 {
            return;
        }
        let (path, vars, _) = self.ws_wait.take().unwrap();
        // closed in the meantime: starting it again would surprise, the script is there to run
        if super::ide_link::send("PING").is_err() {
            shared.status = format!("To Workspace: Julia Editor was closed; {} loads {vars}", path.display());
            return;
        }
        let (ok, line) = self.send_workspace(path, vars);
        if self.ws_wait.is_none() {
            shared.status = line.clone();
            self.msg = Some((ok, line));
        }
    }

    /// A run in Julia has ended: its To File and To Workspace blocks, as after a run here.
    pub fn finish_julia_sinks(&mut self) {
        if self.julia_sinks.take().is_none() {
            return;
        }
        let Some(out) = self.out.take() else { return };
        if !out.t.is_empty() {
            let lines = self.write_sinks(&out);
            if !lines.is_empty() {
                let ok = lines.iter().all(|l| l.0);
                self.msg = Some((ok, format!("Julia's run: {}", lines.into_iter().map(|l| l.1).collect::<Vec<_>>().join(" · "))));
            }
        }
        self.out = Some(out);
        self.hand_over_run(super::last_run::By::Julia);
    }

    /// What Display block `id` of the canvas shown shows: the value of the last run (at the time the
    /// Scopes have drawn up to while they replay it), live during a run on an Arduino.
    fn sink_shown(&self, id: u32) -> Option<String> {
        let out = self.out.as_ref()?;
        let mut path = self.path.clone();
        path.push(id);
        let sk = out.sinks.iter().find(|s| s.path == path)?;
        let i = if self.reveal.is_some() && sk.values.len() == out.t.len() {
            out.t.partition_point(|t| *t <= self.reveal_last).max(1) - 1
        } else {
            sk.values.len().checked_sub(1)?
        };
        sk.values.get(i).map(|v| scape::fmt_digits(*v, sk.digits))
    }

    /// While a finished run is drawn: the time drawn up to (None: the whole run). The Scopes follow
    /// the 3-D replay (the same frame as the MuJoCo view, at its speed: 1× real time, or ⏩ 10×);
    /// without a 3-D replay they keep their own clock at that speed.
    fn reveal_time(&mut self) -> Option<f64> {
        let start = self.reveal?;
        let end = self.out.as_ref().and_then(|o| o.t.last().copied()).unwrap_or(0.0);
        let t = if self.reveal_view {
            let playing = self.view.advance();
            let t = self.view.time().unwrap_or(end);
            // stopped at the end, or looped back to the start: the whole run is shown
            if (!playing && t >= end - 1e-9) || t + 1e-9 < self.reveal_last { end } else { t }
        } else {
            self.reveal_t0 + self.reveal_speed() * start.elapsed().as_secs_f64()
        };
        if t >= end || self.julia.is_some() {
            self.reveal = None;
            return None;
        }
        self.reveal_last = t;
        Some(t)
    }

    /// How fast the Scopes draw a run: the 3-D replay's speed; without a 3-D replay to follow (a
    /// control-only model) at least fast enough to draw the whole run in [`REVEAL_MAX_S`] seconds
    /// (the on-off heater's 600 s would take 10 minutes at real time).
    fn reveal_speed(&self) -> f64 {
        let sp = self.view.speed();
        if self.reveal_view {
            return sp;
        }
        let end = self.out.as_ref().and_then(|o| o.t.last().copied()).unwrap_or(0.0);
        sp.max(end / REVEAL_MAX_S)
    }

    /// The replay speed for the 3-D view and the Scopes together (1× real time, or 10×).
    fn set_replay_speed(&mut self, s: f64) {
        if let (Some(t), false) = (self.reveal_time(), self.reveal_view) {
            self.reveal_t0 = t;
            self.reveal = Some(Instant::now());
        }
        self.view.set_speed(s);
    }

    /// The corner handle of the one selected block (bottom right; drag it to resize the block).
    fn resize_handle(&self, rect: Rect) -> Option<(u32, Rect)> {
        let Some(Sel::Block(id)) = self.sel else { return None };
        if self.multi.len() > 1 {
            return None;
        }
        let b = self.cur().block(id)?;
        let r = self.block_rect(rect, b);
        let k = (7.0 * self.zoom).clamp(6.0, 10.0);
        Some((id, Rect::from_center_size(r.max, vec2(k, k))))
    }

    fn hit_resize(&self, rect: Rect, p: Pos2) -> Option<u32> {
        self.resize_handle(rect).filter(|(_, h)| h.expand(3.0).contains(p)).map(|(id, _)| id)
    }

    /// The selected blocks (several, or the one clicked).
    fn selected_ids(&self) -> Vec<u32> {
        if !self.multi.is_empty() {
            return self.multi.clone();
        }
        match self.sel {
            Some(Sel::Block(id)) => vec![id],
            _ => vec![],
        }
    }

    /// Show tab `p` (a subsystem path; empty: the model), keeping each tab's pan and zoom.
    fn switch_to(&mut self, p: Vec<u32>) {
        if p == self.path {
            return;
        }
        self.views.insert(self.path.clone(), (self.pan, self.zoom));
        match self.views.get(&p) {
            Some(&(pan, zoom)) => (self.pan, self.zoom) = (pan, zoom),
            None => self.fit_pending = true,
        }
        self.path = p;
        self.sel = None;
        self.multi.clear();
        self.drag = None;
    }

    /// Open subsystem block `id` of the canvas in a tab (double-click or Open).
    fn open_sub(&mut self, id: u32) {
        let mut p = self.path.clone();
        p.push(id);
        if self.diagram.at_path(&p).is_none() {
            return;
        }
        if !self.tabs.contains(&p) {
            self.tabs.push(p.clone());
        }
        self.switch_to(p);
    }

    /// Test hook: group the named top-level blocks, and open the subsystem in a tab when `open`.
    /// The State Feedback "Design K (LQR)…" panel and the MPC "Model from linearisation" button.
    /// Returns true when it changed the block (`kind`).
    fn design_panel(&mut self, ui: &mut Ui, id: u32, kind: &mut BKind) -> bool {
        let mut changed = false;
        match kind {
            BKind::StateFeedback { k: gains, nbar } => {
                let open = self.lqr.as_ref().is_some_and(|l| l.block == id);
                let n = gains.len();
                if ui.selectable_label(open, "⚙ Design K (LQR)…")
                    .on_hover_text("Linearise the model (as the Linearisation page) in the order of the wired states and solve the \
                                    continuous Riccati equation for K = lqr(A, B, Q, R)").clicked() {
                    self.lqr = if open { None } else {
                        // N follows the first wired position
                        let track = self.diagram.position_input_at(&self.path, id);
                        Some(LqrUi { block: id, q: vec![1.0; n], r: 1.0, track, result: None, scroll: false })
                    };
                }
                let inputs = self.diagram.at_path(&self.path).map(|d| d.state_inputs(id)).unwrap_or_default();
                let Some(l) = self.lqr.as_mut().filter(|l| l.block == id) else { return false };
                if l.q.len() != n {
                    l.q.resize(n, 1.0);
                    l.track = l.track.filter(|i| *i < n);
                    l.result = None;
                }
                let name = |i: usize| inputs.get(i).cloned().flatten().unwrap_or_else(|| "not connected".into());
                // long names ("RotaryPendulum.ArmAngle") widened the grid past the panel, which then
                // lost its left edge: the rows show short names, cut to fit, with the full one on hover
                let short = super::common::short_names(&(0..n).map(name).collect::<Vec<_>>());
                egui::Frame::group(ui.style()).show(ui, |ui| {
                    // the number boxes' column, and the space between the columns
                    let label_w = (ui.available_width() - 90.0).max(80.0);
                    let row = |ui: &mut Ui, text: String, full: String| {
                        let cut = fit_text(ui, &text, label_w);
                        let r = ui.label(&cut);
                        if cut != full {
                            r.on_hover_text(full);
                        }
                    };
                    ui.label(RichText::new("Weights: J = ∫ (Σ qᵢ·xᵢ² + R·u²) dt").small());
                    egui::Grid::new(("lqr_w", id)).num_columns(2).spacing([10.0, 4.0]).show(ui, |ui| {
                        for i in 0..n {
                            row(ui, format!("q{}  (x{} = {})", i + 1, i + 1, short[i]), format!("q{}  (x{} = {})", i + 1, i + 1, name(i)));
                            if ui.add(super::common::exact_num(egui::DragValue::new(&mut l.q[i]).speed(0.1).range(0.0..=1e9).max_decimals(4))).changed() {
                                l.result = None;
                            }
                            ui.end_row();
                        }
                        ui.label("R  (input u)");
                        if ui.add(super::common::exact_num(egui::DragValue::new(&mut l.r).speed(0.01).range(1e-9..=1e9).max_decimals(5))).changed() {
                            l.result = None;
                        }
                        ui.end_row();
                    });
                    // on a row of its own, as wide as the panel
                    ui.label("N makes follow r");
                    let w = ui.available_width() - 8.0;
                    let cur = l.track.map(|i| format!("x{} = {}", i + 1, short[i])).unwrap_or_else(|| "(keep N)".into());
                    let shown = egui::ComboBox::from_id_salt(("lqr_t", id)).width(w.min(230.0)).wrap_mode(egui::TextWrapMode::Truncate)
                        .selected_text(cur).show_ui(ui, |ui| {
                            if ui.selectable_value(&mut l.track, None, "(keep N)").changed() { l.result = None; }
                            for i in 0..n {
                                if ui.selectable_value(&mut l.track, Some(i), format!("x{} = {}", i + 1, name(i))).changed() { l.result = None; }
                            }
                        });
                    if let Some(i) = l.track {
                        shown.response.on_hover_text(format!("x{} = {}", i + 1, name(i)));
                    }
                    if ui.button("Design").clicked() {
                        l.result = Some(self.diagram.lqr_design_at(&self.path, id, &l.q, l.r, l.track));
                        l.scroll = true;
                    }
                    match &l.result {
                        Some(Ok(d)) => {
                            ui.label(RichText::new(format!("K = [{}]", d.k.iter().map(|v| gain_fmt(*v)).collect::<Vec<_>>().join(", "))).monospace());
                            if let Some(nb) = d.nbar {
                                ui.label(RichText::new(format!("N = {}  (= −1/(C(A−BK)⁻¹B) for x{})", gain_fmt(nb), l.track.unwrap_or(0) + 1)).monospace());
                            }
                            ui.label(RichText::new(format!("Closed-loop poles: {}", pole_list(&d.poles))).small());
                            ui.label(RichText::new(format!("Open-loop poles: {}", pole_list(&d.open_poles))).small().weak());
                            ui.label(RichText::new(format!("Input u = {}; linearised exactly about the initial-position-zero state.", d.input)).small().weak());
                            if let Some(note) = &d.note {
                                ui.label(RichText::new(format!("⚠ {note}")).small().color(pal().warn));
                            }
                            if ui.button("Apply K and N to the block").clicked() {
                                *gains = d.k.clone();
                                if let Some(nb) = d.nbar { *nbar = nb; }
                                changed = true;
                            }
                        }
                        Some(Err(e)) => { ui.label(RichText::new(format!("✖ {e}")).small().color(pal().bad)); }
                        None => { ui.label(RichText::new("Wire every state of the plant (each joint's position and speed) to an x input, \
                                                         set the weights and press Design.").small().weak()); }
                    }
                    // show the result just designed (the dialog is short)
                    if std::mem::take(&mut l.scroll) {
                        ui.scroll_to_cursor(Some(egui::Align::BOTTOM));
                    }
                });
            }
            BKind::Mpc(m) => {
                if ui.button("⚙ Model from linearisation")
                    .on_hover_text("Set the model G(s) to the linearised plant: from the input the MPC drives to the signal wired to mo").clicked() {
                    self.design_msg = Some(match self.diagram.mpc_model_at(&self.path, id) {
                        Ok(mm) => {
                            m.num = mm.num.clone();
                            m.den = mm.den.clone();
                            self.edits.remove(&(id, "mnum"));
                            self.edits.remove(&(id, "mden"));
                            changed = true;
                            let mut t = format!("G(s) from {} to {}: num {}, den {} (exact linearisation about the initial-position-zero state).",
                                                mm.input, mm.output, poly_text(&mm.num), poly_text(&mm.den));
                            if let Some(n) = mm.note { t += &format!(" ⚠ {n}"); }
                            self.msg = Some((true, t.clone()));
                            (id, true, t)
                        }
                        Err(e) => (id, false, e),
                    });
                }
                if let Some((b, ok, t)) = &self.design_msg {
                    if *b == id {
                        ui.label(RichText::new(if *ok { t.clone() } else { format!("✖ {t}") }).small().color(if *ok { pal().muted } else { pal().bad }));
                    }
                }
            }
            _ => {}
        }
        changed
    }

    /// The task card of the model (labs and controller templates).
    pub fn card(&self) -> Option<&scape::LabCard> {
        self.diagram.card.as_ref()
    }

    /// Test hook MUJOCO_LAB_SCAPE_LQR="q1 q2 … ; R": open the selected State Feedback block's LQR
    /// panel with these weights (N for the first input) and press Design. MUJOCO_LAB_SCAPE_MPC=1:
    /// press the selected MPC block's "Model from linearisation".
    pub fn hook_design(&mut self, lqr: Option<&str>, mpc: bool) {
        let Some(Sel::Block(id)) = self.sel else { return };
        if let Some(spec) = lqr {
            let mut parts = spec.split(';');
            let q: Vec<f64> = parts.next().unwrap_or("").split_whitespace().filter_map(|v| v.parse().ok()).collect();
            let r = parts.next().and_then(|v| v.trim().parse().ok()).unwrap_or(1.0);
            let result = Some(self.diagram.lqr_design(id, &q, r, Some(0)));
            self.lqr = Some(LqrUi { block: id, q, r, track: Some(0), result, scroll: true });
        }
        if mpc {
            if let Ok(mm) = self.diagram.mpc_model(id) {
                if let Some(BKind::Mpc(m)) = self.diagram.block_mut(id).map(|b| &mut b.kind) {
                    m.num = mm.num.clone();
                    m.den = mm.den.clone();
                }
                let t = format!("G(s) from {} to {}: num {}, den {} (exact linearisation about the initial-position-zero state).",
                                mm.input, mm.output, poly_text(&mm.num), poly_text(&mm.den));
                self.msg = Some((true, t.clone()));
                self.design_msg = Some((id, true, t));
            }
        }
    }

    /// Test hook MUJOCO_LAB_SCAPE_SELECT=<name>: select a top-level block (its dialog opens on the
    /// right); <name,name,…> selects several (they get the ⧉ Group chip and the multi-selection panel).
    pub fn hook_select(&mut self, name: &str) {
        let ids: Vec<u32> = name.split(',').filter_map(|n| self.diagram.blocks.iter().find(|b| b.name == n.trim()).map(|b| b.id)).collect();
        self.sel = ids.first().map(|&id| Sel::Block(id));
        self.multi = if ids.len() > 1 { ids } else { vec![] };
    }

    /// Test hook MUJOCO_LAB_SCAPE_RECT="x0,y0,x1,y1": select the top-level blocks a rectangle in
    /// diagram coordinates touches, as dragging one on the background does (F262).
    pub fn hook_rect(&mut self, spec: &str) {
        let v: Vec<f32> = spec.split(',').filter_map(|s| s.trim().parse().ok()).collect();
        if v.len() != 4 {
            eprintln!("SCAPE_RECT: x0,y0,x1,y1 in diagram coordinates");
            return;
        }
        self.switch_to(vec![]);
        let r = Rect::from_two_pos(pos2(v[0], v[1]), pos2(v[2], v[3]));
        let ids: Vec<u32> = self.diagram.blocks.iter()
            .filter(|b| r.intersects(Rect::from_min_size(pos2(b.pos[0], b.pos[1]), vec2(b.width(), b.height()))))
            .map(|b| b.id).collect();
        self.sel = ids.first().map(|&b| Sel::Block(b));
        self.multi = if ids.len() > 1 { ids } else { vec![] };
    }

    /// Test hook MUJOCO_LAB_SCAPE_MENU="<block name | wire:Block.port | background>|<item>": right-click
    /// that target (a block of the selection keeps the selection) and choose the menu item whose
    /// text (without its icon and "…") is, or starts with, <item> (F262). Returns the status line.
    pub fn hook_menu(&mut self, spec: &str) -> Result<String, String> {
        let (target, item) = spec.rsplit_once('|').ok_or_else(|| "SCAPE_MENU: <target>|<item>".to_string())?;
        let (target, item) = (target.trim(), item.trim());
        // no item: the menu is shown (screenshots)
        self.menu_show = item.is_empty();
        if target == "background" {
            self.sel = None;
            self.multi.clear();
        } else if let Some(w) = target.strip_prefix("wire:") {
            let (bn, port) = w.split_once('.').ok_or_else(|| "SCAPE_MENU: wire:<block>.<port>".to_string())?;
            let bid = self.cur().by_name(bn.trim()).map(|b| b.id).ok_or_else(|| format!("SCAPE_MENU: no block '{bn}'"))?;
            let i = self.cur().wires.iter().position(|x| x.a.block == bid && x.a.port == port.trim())
                .ok_or_else(|| format!("SCAPE_MENU: no wire from {w}"))?;
            self.multi.clear();
            self.sel = Some(Sel::Wire(i));
        } else {
            let id = self.cur().by_name(target).map(|b| b.id).ok_or_else(|| format!("SCAPE_MENU: no block '{target}'"))?;
            if !self.multi.contains(&id) {
                self.multi.clear();
            }
            self.sel = Some(Sel::Block(id));
        }
        if self.menu_show {
            return Ok(String::new());
        }
        let (_, items) = self.menu_items();
        let norm = |s: &str| s.trim().trim_end_matches('…').trim().to_lowercase();
        let want = norm(item);
        let it = items.iter().find(|i| norm(&i.label) == want).or_else(|| items.iter().find(|i| norm(&i.label).starts_with(&want)))
            .ok_or_else(|| format!("SCAPE_MENU: no item '{item}' (items: {})", items.iter().map(|i| i.label.as_str()).collect::<Vec<_>>().join(", ")))?;
        if !it.enabled {
            return Err(format!("SCAPE_MENU: '{}' is disabled", it.label));
        }
        let (act, label) = (it.act, it.label.clone());
        let st = self.menu_act(act).unwrap_or(format!("Menu ▸ {label}"));
        self.history.commit(&self.diagram);
        Ok(st)
    }

    /// Test hook MUJOCO_LAB_SCAPE_OVERLAY="Block.field=value": set a top-level block's field (keys as
    /// in `scape::mask_fields`, e.g. Kp.k) and run again, keeping the first run in the Scopes.
    fn hook_overlay(&mut self, spec: &str) {
        let Some((lhs, v)) = spec.split_once('=') else { return };
        let Some((name, key)) = lhs.split_once('.') else { return };
        let Ok(v) = scape::eval_expr(v) else { return };
        if let Some(b) = self.diagram.blocks.iter_mut().find(|b| b.name == name.trim()) {
            if scape::set_field(&mut b.kind, key.trim(), v) {
                self.dirty = true;
                self.run_requested = true;
            }
        }
    }

    /// Test hook MUJOCO_LAB_SCAPE_FLIP=<name,…>: flip those top-level blocks.
    pub fn hook_flip(&mut self, names: &str) {
        for n in names.split(',') {
            if let Some(b) = self.diagram.blocks.iter_mut().find(|b| b.name == n.trim()) {
                b.flip = !b.flip;
                self.dirty = true;
            }
        }
    }

    /// Test hook MUJOCO_LAB_SCAPE_EXPR="block|field label|expression": as if typed into that field.
    /// The block may be a path through subsystems ("Car/Engine"); the expression may use the model
    /// parameters and the enclosing masks' parameters (F252). One that does not evaluate is stored
    /// as typed, so the model reports it, and the error goes to stderr.
    pub fn hook_expr(&mut self, spec: &str) {
        let v: Vec<&str> = spec.splitn(3, '|').map(|x| x.trim()).collect();
        let [name, label, text] = v[..] else { return };
        let mut vars = self.diagram.param_vars();
        let parts: Vec<&str> = name.split('/').collect();
        let mut d = &mut self.diagram;
        for sub in &parts[..parts.len() - 1] {
            let Some(b) = d.blocks.iter_mut().find(|b| b.name == *sub) else { eprintln!("SCAPE_EXPR: no block {sub}"); return };
            let BKind::Subsystem { inner, mask } = &mut b.kind else { eprintln!("SCAPE_EXPR: {sub} is not a subsystem"); return };
            if let Some(m) = mask {
                let mut mv = m.vars();
                mv.extend(vars);
                vars = mv;
            }
            d = inner;
        }
        let last = parts[parts.len() - 1];
        let Some(b) = d.blocks.iter_mut().find(|b| b.name == last) else { eprintln!("SCAPE_EXPR: no block {name}"); return };
        let Some(key) = scape::mask_fields(&b.kind).into_iter().find(|f| f.label == label).map(|f| f.key) else {
            eprintln!("SCAPE_EXPR: {name} has no field '{label}'");
            return;
        };
        match scape::eval_expr_with(text, &vars) {
            Ok(x) => {
                scape::set_field(&mut b.kind, &key, x);
            }
            Err(e) => eprintln!("SCAPE_EXPR: {name} {label} = '{text}': {e}"),
        }
        b.exprs.insert(label.to_string(), text.to_string());
        self.diagram.apply_params();
        self.dirty = true;
    }

    /// Test hook MUJOCO_LAB_SCAPE_PARAM="b=300;wn=sqrt(k/m)": add or change model parameters (a
    /// number sets the value, anything else makes it derived).
    pub fn hook_param(&mut self, spec: &str) {
        for one in spec.split(';').filter(|s| !s.trim().is_empty()) {
            let Some((n, v)) = one.split_once('=') else { eprintln!("SCAPE_PARAM: '{one}' is not name=value"); continue };
            let (n, v) = (n.trim().to_string(), v.trim().to_string());
            let k = match self.diagram.params.iter().position(|p| p.name == n) {
                Some(k) => k,
                None => {
                    self.diagram.params.push(scape::MaskParam { name: n.clone(), ..Default::default() });
                    self.diagram.params.len() - 1
                }
            };
            let p = &mut self.diagram.params[k];
            match v.parse::<f64>() {
                Ok(x) => {
                    p.value = x;
                    p.expr.clear();
                }
                Err(_) => p.expr = v,
            }
        }
        for e in self.diagram.derived_param_errors() {
            eprintln!("SCAPE_PARAM: {e}");
        }
        self.diagram.apply_params();
        self.dirty = true;
    }

    /// Ctrl+C: copy the selected blocks (and the wires among them).
    fn copy_selected(&mut self) -> usize {
        let ids = self.selected_ids();
        let d = self.diagram.copied(&self.path, &ids);
        let n = d.blocks.len();
        if n > 0 {
            // the other KinetusLab windows paste it too
            if let Some(f) = &self.clip_file {
                if let Err(e) = scape::save_file(f, self.model_name(), &d) {
                    super::log_line(&format!("copy for the other windows failed: {e}"));
                }
                self.clip_time = file_time(f);
            }
            self.clip = Some(Clip { d, from: self.model_name().to_string(), here: true });
            self.pastes = 0;
        }
        n
    }

    /// Take the blocks copied in another KinetusLab window, when that copy is newer than ours.
    fn sync_clip(&mut self) {
        let Some(f) = &self.clip_file else { return };
        let t = file_time(f);
        if t.is_none() || t == self.clip_time {
            return;
        }
        // a file half written by the other window does not read: try again at the next paste
        let Some((from, d)) = std::fs::read_to_string(f).ok().and_then(|s| scape::from_json(&s, "model").ok()) else { return };
        self.clip_time = t;
        self.clip = Some(Clip { d, from, here: false });
        self.pastes = 0;
    }

    /// There is something to paste, copied here or in another window.
    fn can_paste(&self) -> bool {
        self.clip.is_some() || self.clip_file.as_ref().is_some_and(|f| f.is_file())
    }

    /// Ctrl+V: paste the copied blocks a little below right of where they were, selected; from the
    /// menu (`at`: the point right-clicked, diagram coordinates) with their top left corner there.
    /// Blocks from another model land below this one's when they would cover them, and in view.
    /// Returns what the status bar says.
    fn paste(&mut self) -> Option<String> {
        self.paste_at(None)
    }

    fn paste_at(&mut self, at: Option<Vec2>) -> Option<String> {
        self.sync_clip();
        let Clip { d: clip, from, here } = self.clip.clone()?;
        if self.locked() {
            return Some(self.refuse_edit());
        }
        let bounds = |v: &[Block]| v.iter().map(|b| Rect::from_min_size(pos2(b.pos[0], b.pos[1]), vec2(b.width(), b.height())))
            .reduce(|a, b| a.union(b));
        let r = bounds(&clip.blocks)?;
        let snap = |v: Vec2| [(v.x / 5.0).round() * 5.0, (v.y / 5.0).round() * 5.0];
        let off = match at {
            Some(p) => snap(p - r.min.to_vec2()),
            None => {
                self.pastes += 1;
                let d = 30.0 * self.pastes as f32;
                let mut off = vec2(d, d);
                if let Some(all) = bounds(&self.cur().blocks).filter(|_| !here) {
                    let covers = |o: Vec2| self.cur().blocks.iter().any(|b| bounds(std::slice::from_ref(b)).is_some_and(|b| b.intersects(r.translate(o))));
                    if covers(off) {
                        off = vec2(all.min.x - r.min.x, all.max.y + 60.0 - r.min.y);
                    }
                }
                if let Some(c) = self.canvas_rect {
                    let to = r.translate(off);
                    if !c.contains(self.to_screen(c, [to.center().x, to.center().y])) {
                        self.fit_pending = true;
                    }
                }
                snap(off)
            }
        };
        let path = self.path.clone();
        let done = self.diagram.paste_copied(&path, &clip, off);
        let n = done.ids.len();
        let mut said = format!("Pasted {n} block{}", if n == 1 { "" } else { "s" });
        if !here {
            said += &format!(" from '{from}'");
        }
        if !done.added.is_empty() {
            said += &format!("  ·  added model parameter{} {}", if done.added.len() == 1 { "" } else { "s" }, done.added.join(", "));
        }
        if !done.differ.is_empty() {
            let l: Vec<String> = done.differ.iter().map(|(n, x, y)| format!("{n} = {} (it was {})", crate::core::fmt_num(*x), crate::core::fmt_num(*y))).collect();
            let m = format!("Check the pasted blocks: they now use this model's {}", l.join(", "));
            said += &format!("  ·  ⚠ {m}");
            self.msg = Some((false, m));
        }
        let ids = done.ids;
        self.multi = if ids.len() > 1 { ids.clone() } else { vec![] };
        self.sel = ids.first().map(|&id| Sel::Block(id));
        self.dirty = true;
        Some(said)
    }

    /// ⎘ Duplicate: copies of the selected blocks (and the wires among them) a little below right,
    /// selected; the clipboard is left as it was.
    fn duplicate_selected(&mut self) -> usize {
        let ids = self.selected_ids();
        let (blocks, wires) = self.cur().copy_of(&ids);
        if blocks.is_empty() {
            return 0;
        }
        let new = self.cur_mut().paste(&blocks, &wires, [25.0, 25.0]);
        self.multi = if new.len() > 1 { new.clone() } else { vec![] };
        self.sel = new.first().map(|&id| Sel::Block(id));
        self.dirty = true;
        new.len()
    }

    /// Ctrl+drag or a right drag on block `id` (Simulink): copies of it, or of the selection it is in,
    /// placed on the originals, selected, and the drag moves the copies.
    fn start_copy_drag(&mut self, rect: Rect, origin: Pos2, id: u32) -> Option<Drag> {
        let sel = self.selected_ids();
        let ids = if sel.contains(&id) { sel } else { vec![id] };
        let (blocks, wires) = self.cur().copy_of(&ids);
        let k = blocks.iter().position(|b| b.id == id)?;
        let new = self.cur_mut().paste(&blocks, &wires, [0.0, 0.0]);
        let nid = *new.get(k)?;
        self.multi = if new.len() > 1 { new.clone() } else { vec![] };
        self.sel = Some(Sel::Block(nid));
        self.dirty = true;
        let b = self.cur().block(nid)?;
        Some(Drag::Move { id: nid, off: self.to_canvas(rect, origin) - vec2(b.pos[0], b.pos[1]), start: b.pos })
    }

    /// The mouse wheel over the canvas, as in Simulink: it zooms about the pointer (Ctrl+wheel too);
    /// Shift+wheel pans sideways; a touchpad's sideways scroll pans.
    fn wheel(&mut self, ui: &Ui, rect: Rect, p: Pos2) {
        let (d, zd, shift) = ui.input(|i| (i.smooth_scroll_delta, i.zoom_delta(), i.modifiers.shift));
        let zoom_about = |s: &mut Self, k: f32| {
            let before = s.to_canvas(rect, p);
            s.zoom = (s.zoom * k).clamp(MIN_ZOOM, 2.5);
            s.pan = p - rect.min - before * s.zoom;
        };
        if shift {
            self.pan.x += d.x + d.y;
        } else {
            if d.y != 0.0 {
                zoom_about(self, (d.y * 0.0015).exp());
            }
            self.pan.x += d.x;
        }
        if zd != 1.0 {
            zoom_about(self, zd);
        }
    }

    /// Space+F (Simulink: fit selection to window): zoom and pan so the selected blocks fill `rect`.
    fn fit_selection(&mut self, rect: Rect) {
        let ids = self.selected_ids();
        let (mut lo, mut hi) = (vec2(f32::MAX, f32::MAX), vec2(f32::MIN, f32::MIN));
        for b in self.cur().blocks.iter().filter(|b| ids.contains(&b.id)) {
            lo = lo.min(vec2(b.pos[0], b.pos[1]));
            hi = hi.max(vec2(b.pos[0] + b.width(), b.pos[1] + b.height() + 22.0));
        }
        if lo.x > hi.x {
            self.fit_pending = true;
            return;
        }
        let size = hi - lo + vec2(60.0, 60.0);
        self.zoom = (rect.width() / size.x).min(rect.height() / size.y).clamp(MIN_ZOOM, 2.5);
        let c = (lo + hi) / 2.0;
        self.pan = rect.center() - rect.min - c * self.zoom;
    }

    /// Ctrl+I: mirror the selected blocks left to right (inputs on the right, outputs on the left).
    fn flip_selected(&mut self) {
        for id in self.selected_ids() {
            if let Some(b) = self.cur_mut().block_mut(id) {
                b.flip = !b.flip;
                self.dirty = true;
            }
        }
    }

    pub fn hook_group(&mut self, names: &str, open: bool) {
        self.switch_to(vec![]);
        self.multi = names.split(',').filter_map(|n| self.diagram.by_name(n.trim()).map(|b| b.id)).collect();
        self.group_selected();
        if let (true, Some(Sel::Block(id))) = (open, self.sel.clone()) {
            self.open_sub(id);
        }
        self.history.commit(&self.diagram);
    }

    /// Drop tabs of subsystems that no longer exist (deleted, ungrouped, undone).
    fn check_tabs(&mut self) {
        let d = &self.diagram;
        self.tabs.retain(|p| d.at_path(p).is_some());
        if d.at_path(&self.path).is_none() {
            self.path.clear();
            self.sel = None;
            self.multi.clear();
            self.fit_pending = true;
        }
        let cur = self.cur();
        let alive: Vec<u32> = self.multi.iter().copied().filter(|id| cur.block(*id).is_some()).collect();
        self.multi = alive;
    }

    /// Display name of a tab: the subsystems' names from the top down.
    fn tab_label(&self, p: &[u32]) -> String {
        (0..p.len()).filter_map(|k| self.diagram.at_path(&p[..k]).and_then(|d| d.block(p[k])).map(|b| b.name.clone()))
            .collect::<Vec<_>>().join(" ▸ ")
    }

    /// What the selection offers the Analysis window: the source block that can be its input, and the signals
    /// that can be its output, as (text, block outputs). A Scope offers the signals on it.
    fn analysis_signals(&self) -> (Option<u32>, Vec<(String, Vec<PortRef>)>) {
        let cur = self.cur();
        let source = |id: u32| cur.block(id).is_some_and(|b| scape::source_value(&b.kind).is_some());
        let signal = |r: &PortRef| cur.port(r).is_some_and(|p| p.kind == PortKind::Out);
        match self.sel {
            Some(Sel::Wire(i)) => {
                let Some(a) = cur.wires.get(i).map(|w| &w.a).filter(|a| signal(a)) else { return (None, vec![]) };
                if source(a.block) { (Some(a.block), vec![]) } else { (None, vec![(cur.signal_name(a), vec![a.clone()])]) }
            }
            Some(Sel::Block(id)) if self.selected_ids().len() == 1 => {
                let Some(b) = cur.block(id) else { return (None, vec![]) };
                if source(id) {
                    return (Some(id), vec![]);
                }
                let ports = b.kind.ports();
                if b.kind.btype() == BType::Scope {
                    let all: Vec<PortRef> = ports.iter().filter_map(|p| cur.source_of(&PortRef::new(id, &p.name)).cloned()).collect();
                    let y: Vec<PortRef> = all.iter().filter(|r| !cur.is_reference(r)).cloned().collect();
                    let v = if y.is_empty() { all } else { y };
                    return (None, if v.is_empty() { vec![] } else { vec![(b.name.clone(), v)] });
                }
                (None, ports.iter().filter(|p| p.kind == PortKind::Out).map(|p| {
                    let u = if p.unit.is_empty() { String::new() } else { format!(" [{}]", p.unit) };
                    (format!("{}{u}", p.name), vec![PortRef::new(id, &p.name)])
                }).collect())
            }
            _ => (None, vec![]),
        }
    }

    /// The canvas menu's lines for them.
    fn analysis_items(&self) -> Vec<MenuItem> {
        let on = self.xml.is_some();
        let (input, outs) = self.analysis_signals();
        let line = |label: String, act: MenuAct, sep: bool| MenuItem { icon: "📈", label, key: "", enabled: on, act, sep };
        let mut v: Vec<MenuItem> = input.iter().map(|_| line("Use as analysis input".into(), MenuAct::AnalysisIn, true)).collect();
        if let [(_, r)] = &outs[..] {
            v.push(line(if r.len() > 1 { format!("Use its {} signals as analysis outputs", r.len()) } else { "Use as analysis output".into() }, MenuAct::AnalysisOut(0), true));
        } else {
            v.extend(outs.iter().enumerate().map(|(k, o)| line(format!("Use {} as analysis output", o.0), MenuAct::AnalysisOut(k), k == 0)));
        }
        v
    }

    /// The canvas menu (F261) for the selected blocks, a wire, or the background: its heading and items.
    fn menu_items(&self) -> (Option<String>, Vec<MenuItem>) {
        let (head, mut v) = self.menu_items_all();
        if self.locked() {
            // a read-only example: values only (Save as… first)
            for i in v.iter_mut() {
                let grouping = matches!(i.act, MenuAct::Mask) && i.label.starts_with("Group");
                if grouping || matches!(i.act, MenuAct::Group | MenuAct::Ungroup | MenuAct::Flip | MenuAct::Cut
                    | MenuAct::Paste | MenuAct::Duplicate | MenuAct::Delete | MenuAct::Arrange | MenuAct::ResetRoute) {
                    i.enabled = false;
                }
            }
        }
        (head, v)
    }

    fn menu_items_all(&self) -> (Option<String>, Vec<MenuItem>) {
        let it = |icon: &'static str, label: &str, key: &'static str, enabled: bool, act: MenuAct, sep: bool| {
            MenuItem { icon, label: label.to_string(), key, enabled, act, sep }
        };
        if let Some(Sel::Wire(_)) = self.sel {
            let mut v = vec![it("↺", "Reset route", "Double-click", true, MenuAct::ResetRoute, false)];
            v.extend(self.analysis_items());
            v.push(it("🗑", "Delete connection", "Delete", true, MenuAct::Delete, true));
            // a signal's connection is named by its signal
            let head = match self.analysis_signals() {
                (Some(id), _) => self.cur().block(id).map(|b| b.name.clone()),
                (_, o) => o.first().map(|o| o.0.clone()),
            };
            return (Some(head.map_or("Connection".into(), |h| format!("Connection · {h}"))), v);
        }
        let ids = self.selected_ids();
        let clip = self.can_paste();
        if ids.is_empty() {
            return (None, vec![
                it("📋", "Paste here", "Ctrl+V", clip, MenuAct::Paste, false),
                it("☐", "Select all", "Ctrl+A", !self.cur().blocks.is_empty(), MenuAct::SelectAll, false),
                it("⊞", "Arrange", "", true, MenuAct::Arrange, true),
                it("⤢", "Fit to view", "Space", true, MenuAct::Fit, false),
                it("⚙", "Model settings…", "", true, MenuAct::ModelSettings, true),
            ]);
        }
        let n = ids.len();
        let what = if n == 1 { "the block".to_string() } else { format!("the {n} blocks") };
        let head = match n {
            1 => self.cur().block(ids[0]).map(|b| b.name.clone()).unwrap_or_default(),
            _ => format!("{n} blocks selected"),
        };
        let mut v = vec![
            it("✎", "Block parameters…", "", true, MenuAct::Params, false),
            it("?", "Help", "F1", n == 1, MenuAct::Help, false),
        ];
        v.extend(self.analysis_items());
        v.push(it("⧉", "Create subsystem from selection", "Ctrl+G", true, MenuAct::Group, true));
        match self.selected_sub().filter(|_| n == 1) {
            Some((_, masked)) => {
                v.push(if masked { it("↘", "Look under mask", "Ctrl+U", true, MenuAct::LookUnder, false) }
                       else { it("↘", "Open subsystem", "Double-click", true, MenuAct::Open, false) });
                v.push(it("⧉", "Open in new window", "", true, MenuAct::OpenWindow, false));
                v.push(it("⧈", "Ungroup (expand subsystem)", "Ctrl+Shift+G", true, MenuAct::Ungroup, false));
                v.push(it("🎭", if masked { "Edit mask…" } else { "Create mask…" }, "Ctrl+M", true, MenuAct::Mask, false));
                v.push(it("💾", "Save to Library…", "", true, MenuAct::ToLibrary, false));
            }
            None => v.push(it("🎭", "Group and mask…", "Ctrl+M", true, MenuAct::Mask, false)),
        }
        v.push(it("⇄", &format!("Flip {what}"), "Ctrl+I", true, MenuAct::Flip, true));
        v.push(it("✂", "Cut", "Ctrl+X", true, MenuAct::Cut, false));
        v.push(it("❐", "Copy", "Ctrl+C", true, MenuAct::Copy, false));
        v.push(it("📋", "Paste here", "Ctrl+V", clip, MenuAct::Paste, false));
        v.push(it("⎘", "Duplicate", "", true, MenuAct::Duplicate, false));
        v.push(it("🗑", &format!("Delete {what}"), "Delete", true, MenuAct::Delete, true));
        (Some(head), v)
    }

    /// The canvas's right-click menu: [`menu_items`](Self::menu_items) with an icon column.
    fn context_menu(&mut self, ui: &mut Ui, shared: &mut Shared) {
        ui.set_min_width(270.0);
        let (head, items) = self.menu_items();
        if let Some(h) = head {
            ui.label(RichText::new(h).weak().small());
        }
        let h = ui.text_style_height(&egui::TextStyle::Button);
        let mut act = None;
        // a block with several outputs: one line that opens their list
        let outs = self.analysis_signals().1;
        for i in &items {
            if i.sep {
                ui.separator();
            }
            if let (MenuAct::AnalysisOut(k), true) = (i.act, outs.len() > 1) {
                if k == 0 {
                    let b = egui::Button::new((RichText::new(i.icon).atom_size(vec2(22.0, h)), "Use as analysis output")).right_text("⏵");
                    ui.add_enabled_ui(i.enabled, |ui| egui::containers::menu::SubMenuButton::from_button(b).ui(ui, |ui| {
                        for (k, o) in outs.iter().enumerate() {
                            if ui.button(&o.0).clicked() {
                                act = Some(MenuAct::AnalysisOut(k));
                                ui.close();
                            }
                        }
                    }));
                }
                continue;
            }
            let b = egui::Button::new((RichText::new(i.icon).atom_size(vec2(22.0, h)), i.label.as_str()))
                .shortcut_text(RichText::new(i.key).weak());
            if ui.add_enabled(i.enabled, b).clicked() {
                act = Some(i.act);
                ui.close();
            }
        }
        if let Some(a) = act {
            if let Some(s) = self.menu_act(a) {
                shared.status = s;
            }
        }
    }

    /// Run a menu or multi-selection panel action on the selection; the status line's text, if any.
    pub fn menu_act(&mut self, a: MenuAct) -> Option<String> {
        let s = |n: usize| if n == 1 { "" } else { "s" };
        match a {
            MenuAct::Params | MenuAct::ModelSettings => {
                if a == MenuAct::ModelSettings {
                    self.sel = None;
                    self.multi.clear();
                }
                self.scroll_props = true;
            }
            MenuAct::Help => {
                if let Some(t) = self.selected_ids().first().and_then(|&id| self.cur().block(id)).map(|b| b.kind.btype()) {
                    self.help.show(t);
                }
            }
            MenuAct::AnalysisIn => self.analysis_ask = self.analysis_signals().0.map(|id| AnalysisAsk::Input(self.path.clone(), id)),
            MenuAct::AnalysisOut(k) => {
                self.analysis_ask = self.analysis_signals().1.into_iter().nth(k).map(|o| AnalysisAsk::Outputs(self.path.clone(), o.1));
            }
            MenuAct::Group => self.group_selected(),
            MenuAct::Open => {
                if let Some((id, _)) = self.selected_sub() {
                    self.open_sub(id);
                }
            }
            MenuAct::OpenWindow => {
                if let Some((id, _)) = self.selected_sub() {
                    let mut p = self.path.clone();
                    p.push(id);
                    self.open_window(p);
                }
            }
            MenuAct::LookUnder => self.look_under_mask(),
            MenuAct::Ungroup => self.ungroup_selected(),
            MenuAct::Mask => self.mask_selected(),
            MenuAct::ToLibrary => self.ask_save_block(),
            MenuAct::Flip => self.flip_selected(),
            MenuAct::Copy => {
                let n = self.copy_selected();
                return Some(format!("Copied {n} block{}  ·  Ctrl+V pastes", s(n)));
            }
            MenuAct::Cut => {
                let n = self.copy_selected();
                if n > 0 {
                    self.delete_selected();
                }
                return Some(format!("Cut {n} block{}  ·  Ctrl+V pastes", s(n)));
            }
            MenuAct::Paste => {
                return self.paste_at(self.menu_pos.map(|(_, c)| c));
            }
            MenuAct::Duplicate => {
                let n = self.duplicate_selected();
                return Some(format!("Duplicated {n} block{}", s(n)));
            }
            MenuAct::Delete => {
                let n = if matches!(self.sel, Some(Sel::Wire(_))) { 0 } else { self.selected_ids().len() };
                self.delete_selected();
                if n > 0 {
                    return Some(format!("Deleted {n} block{}  ·  Ctrl+Z undoes", s(n)));
                }
            }
            MenuAct::SelectAll => {
                self.multi = self.cur().blocks.iter().map(|b| b.id).collect();
                self.sel = self.multi.first().map(|&id| Sel::Block(id));
                if self.multi.len() < 2 {
                    self.multi.clear();
                }
            }
            MenuAct::Arrange => {
                self.cur_mut().auto_layout();
                self.dirty = true;
                self.fit_pending = true;
            }
            MenuAct::Fit => self.fit_pending = true,
            MenuAct::ResetRoute => {
                if let Some(Sel::Wire(i)) = self.sel {
                    if let Some(w) = self.cur_mut().wires.get_mut(i) {
                        w.reset_route();
                        self.dirty = true;
                    }
                }
            }
        }
        None
    }

    /// The names of the Scopes and their signals, when the model has Edit plot settings (kept by these names).
    fn styled_plots(&self) -> Option<std::collections::HashMap<Vec<u32>, scape::PlotNames>> {
        (!self.diagram.scope_styles.is_empty()).then(|| self.diagram.plot_names())
    }

    /// After a rename, Group or Ungroup: the Edit plot settings follow their Scopes, and so do the names of the
    /// run on show.
    fn carry_plots(&mut self, before: Option<std::collections::HashMap<Vec<u32>, scape::PlotNames>>, moved: impl Fn(&[u32]) -> Vec<u32>) {
        let Some(before) = before else { return };
        let pairs = self.diagram.carry_styles(&before, moved);
        let runs = self.out.iter_mut().map(|o| &mut o.scopes).chain(self.prev_runs.iter_mut().map(|p| &mut p.scopes));
        for sd in runs.flatten() {
            if let Some((b, n)) = pairs.iter().find(|(b, _)| b.scope == sd.name) {
                sd.name = n.scope.clone();
                for t in sd.traces.iter_mut() {
                    t.0 = b.renamed(n, &t.0);
                }
            }
        }
    }

    /// ⧉ Group: the selected blocks become a subsystem (wires through its boundary become its ports).
    fn group_selected(&mut self) {
        let ids = self.selected_ids();
        let n = ids.len();
        let plots = self.styled_plots();
        let was: Vec<(u32, String)> = self.cur().blocks.iter().filter(|b| ids.contains(&b.id)).map(|b| (b.id, b.name.clone())).collect();
        self.msg = Some(match self.cur_mut().group(&ids) {
            Ok(sid) => {
                let k = self.path.len();
                let mut inside = self.path.clone();
                inside.push(sid);
                let new: std::collections::HashMap<u32, u32> = self.diagram.at_path(&inside).map(|d| was.iter()
                    .filter_map(|(id, n)| Some((*id, d.by_name(n)?.id))).collect()).unwrap_or_default();
                let at = self.path.clone();
                self.carry_plots(plots, |p| match p.get(k).and_then(|id| new.get(id)).filter(|_| p.starts_with(&at)) {
                    Some(id) => [&inside[..], &[*id], &p[k + 1..]].concat(),
                    None => p.to_vec(),
                });
                self.multi.clear();
                self.sel = Some(Sel::Block(sid));
                self.dirty = true;
                let name = self.cur().block(sid).map(|b| b.name.clone()).unwrap_or_default();
                (true, format!("Grouped {n} block{} into '{name}': double-click it to open it in a tab", if n == 1 { "" } else { "s" }))
            }
            Err(e) => (false, format!("Cannot group: {e}")),
        });
    }

    /// ⧈ Ungroup: the selected subsystem is replaced by its blocks.
    fn ungroup_selected(&mut self) {
        let Some(Sel::Block(id)) = self.sel else { return };
        if !matches!(self.cur().block(id).map(|b| &b.kind), Some(BKind::Subsystem { .. })) {
            return;
        }
        let name = self.cur().block(id).unwrap().name.clone();
        let plots = self.styled_plots();
        let new = self.cur_mut().expand(id, false);
        let (at, k) = (self.path.clone(), self.path.len());
        self.carry_plots(plots, |p| match p.get(k + 1).and_then(|i| new.iter().find(|n| n.0 == *i)).filter(|_| p.starts_with(&at) && p[k] == id) {
            Some(n) => [&at[..], &[n.1], &p[k + 2..]].concat(),
            None => p.to_vec(),
        });
        self.multi = new.iter().map(|x| x.1).collect();
        self.sel = self.multi.first().map(|&b| Sel::Block(b));
        self.dirty = true;
        self.check_tabs();
        self.msg = Some((true, format!("Ungrouped '{name}' ({} blocks)", new.len())));
    }

    /// The selected block, if it is a subsystem: (id, it has a mask).
    fn selected_sub(&self) -> Option<(u32, bool)> {
        let Some(Sel::Block(id)) = self.sel else { return None };
        match &self.cur().block(id)?.kind {
            BKind::Subsystem { mask, .. } => Some((id, mask.is_some())),
            _ => None,
        }
    }

    /// 🎭 Mask (Ctrl+M): edit the mask of the selected subsystem, or create one. Selected blocks
    /// that are not one subsystem are grouped first.
    fn mask_selected(&mut self) {
        if self.selected_sub().is_none() || self.multi.len() > 1 {
            if self.selected_ids().is_empty() {
                self.msg = Some((false, "Select a subsystem, or the blocks to put under a mask".into()));
                return;
            }
            self.group_selected();
        }
        let Some((id, _)) = self.selected_sub() else { return };
        let name = self.cur().block(id).map(|b| b.name.clone()).unwrap_or_default();
        let m = self.cur().mask_of(id).cloned().unwrap_or_else(|| scape::Mask::new_for(&name));
        self.mask_dialog = None;
        self.mask_edit = Some((self.path.clone(), id, m));
    }

    /// Look under mask (Ctrl+U): open the masked subsystem in a tab.
    fn look_under_mask(&mut self) {
        if let Some((id, true)) = self.selected_sub() {
            self.open_sub(id);
        }
    }

    /// Test hook: `dialog:<name>` opens the parameter dialog of masked subsystem `name`,
    /// `editor:<name>` its mask editor, `under:<name>` looks under its mask.
    pub fn hook_mask_ui(&mut self, spec: &str) {
        let (what, name) = spec.split_once(':').unwrap_or(("dialog", spec));
        let Some(id) = self.diagram.by_name(name.trim()).map(|b| b.id) else { return };
        self.switch_to(vec![]);
        self.sel = Some(Sel::Block(id));
        match what {
            "editor" => self.mask_selected(),
            "under" => self.look_under_mask(),
            _ => self.mask_dialog = Some((vec![], id)),
        }
    }

    /// The parameters of a masked subsystem as a grid (dialog and parameter panel). The values go
    /// into the promoted fields at once. Returns true if one changed.
    fn mask_params_grid(ui: &mut Ui, id_salt: impl std::hash::Hash + std::fmt::Debug, kind: &mut BKind) -> bool {
        let BKind::Subsystem { inner, mask: Some(m) } = kind else { return false };
        let mut changed = false;
        if m.params.is_empty() {
            ui.label(RichText::new("This mask has no parameters yet: 🎭 Edit mask… promotes block fields to it.").small().weak());
            return false;
        }
        // a long prompt ("Motor_Armature resistance of the winding") is cut to leave the number its room
        let label_w = (ui.available_width() - 120.0).max(90.0);
        egui::Grid::new(id_salt).num_columns(2).spacing([10.0, 6.0]).show(ui, |ui| {
            for p in m.params.iter_mut() {
                let label = if p.prompt.is_empty() { p.name.clone() } else { p.prompt.clone() };
                let targets = p.targets.iter().map(|t| format!("{}.{}", t.block, t.field)).collect::<Vec<_>>().join(", ");
                let sets = format!("Parameter {}; sets {}", p.name, if targets.is_empty() { "nothing yet".into() } else { targets });
                let cut = fit_text(ui, &label, label_w);
                let tip = if cut == label { sets } else { format!("{label}\n{sets}") };
                ui.label(cut).on_hover_text(tip);
                let unit = if p.unit.is_empty() { String::new() } else { format!(" {}", p.unit) };
                let sp = (p.value.abs() * 0.01).max(0.001);
                changed |= ui.add(super::common::exact_num(egui::DragValue::new(&mut p.value).speed(sp).max_decimals(6).suffix(unit))).changed();
                ui.end_row();
            }
        });
        if changed {
            m.apply(inner);
        }
        changed
    }

    /// Model settings ▸ Arduino: the board's port, the sample time, the sketch to upload.
    fn arduino_settings_ui(&mut self, ui: &mut Ui) -> bool {
        let mut changed = false;
        ui.label(RichText::new("Arduino (Connected IO)").strong());
        if self.arduino_ports.is_none() {
            self.arduino_ports = Some(crate::arduino::list_ports());
        }
        let ports = self.arduino_ports.clone().unwrap_or_default();
        let cfg = &mut self.diagram.arduino;
        ui.horizontal(|ui| {
            ui.label("Port");
            let shown = if cfg.port.is_empty() { "Automatic".to_string() } else { cfg.port.clone() };
            egui::ComboBox::from_id_salt("arduino_port").selected_text(shown).show_ui(ui, |ui| {
                changed |= ui.selectable_value(&mut cfg.port, String::new(), "Automatic")
                    .on_hover_text("The first serial port where a board with the KinetusLab IO sketch answers").changed();
                for (p, dev) in &ports {
                    let kind = crate::arduino::port_kind(dev);
                    let text = if kind.is_empty() { p.clone() } else { format!("{p}  ({kind})") };
                    changed |= ui.selectable_value(&mut cfg.port, p.clone(), text).changed();
                }
            }).response.on_hover_text("The board's serial port. Windows names it COM3, COM4 …; the Arduino IDE's Tools ▸ Port \
                                       shows which one is the board");
            if ui.add_enabled(self.job.is_none() && self.upload.is_none(), egui::Button::new("⟳").small())
                .on_hover_text("Check the board again").on_disabled_hover_text("The board is in use now").clicked() {
                self.arduino_ports = Some(crate::arduino::list_ports());
                self.board_ask = true;
            }
        });
        self.board_status_ui(ui);
        let cfg = &mut self.diagram.arduino;
        ui.horizontal(|ui| {
            ui.label("Sample time Ts");
            let mut ms = cfg.ts * 1e3;
            if ui.add(egui::DragValue::new(&mut ms).speed(1.0).range(scape::ArduinoCfg::MIN_TS * 1e3..=1000.0).suffix(" ms"))
                .on_hover_text("The pins are read and written every Ts. A sample is a read and a write over USB (about 2 … 4 ms): \
                                10 ms (100 Hz) suits motors, tanks and ball and beam. A multiple of the time step h.").changed() {
                cfg.ts = (ms / 1e3).max(scape::ArduinoCfg::MIN_TS);
                changed = true;
            }
        });
        ui.label(RichText::new("▶ Run reads and writes the board in real time for the stop time (■ Stop ends it sooner); every output \
                                is switched off when the run ends. Analyses that simulate the model (linear model, design helpers) \
                                cannot use the board.").small().weak());
        ui.horizontal(|ui| {
            ui.label("Board");
            egui::ComboBox::from_id_salt("arduino_board").selected_text(crate::arduino::board_name(&cfg.board)).show_ui(ui, |ui| {
                for (name, fqbn) in crate::arduino::BOARDS {
                    let tip = if fqbn.is_empty() { "The board the Arduino tools recognise on the port (an original Uno, Mega, Nano …)" }
                              else { "Choose it for a clone the tools do not recognise" };
                    changed |= ui.selectable_value(&mut cfg.board, fqbn.to_string(), *name).on_hover_text(tip).changed();
                }
            }).response.on_hover_text("The board type: which pins the Arduino blocks offer, and for uploading the sketch. A MinSegMega or \
                                            MinSeg M2V5 is an Arduino Mega 2560");
        });
        let mut upload = false;
        ui.horizontal_wrapped(|ui| {
            let busy = self.upload.is_some();
            let running = self.job.is_some();
            let b = ui.add_enabled(!busy && !running, egui::Button::new(if busy { "⏳ Uploading…" } else { "⬆ Upload the sketch to the board" }))
                .on_hover_text("Compile the KinetusLab IO sketch and put it on the board with the Arduino IDE's tools (it must be \
                                installed; the Arduino IDE itself can stay closed). Do it once per board; it takes about 20 s.")
                .on_disabled_hover_text(if running { "Stop the run first: it is using the board" } else { "Uploading…" });
            if b.clicked() {
                upload = true;
            }
            if ui.small_button("⬇ Save the sketch…").on_hover_text("Save the KinetusLab IO sketch, to open it in the Arduino IDE \
                    and upload it yourself").clicked() {
                self.msg = Some(super::save_arduino_sketch());
            }
        });
        if upload {
            self.start_upload(ui.ctx());
        }
        changed
    }

    /// Build the KinetusLab IO sketch and put it on the board, on a worker thread
    /// ([`poll_upload`](Self::poll_upload) picks up the result).
    fn start_upload(&mut self, ctx: &egui::Context) {
        let (tx, rx) = mpsc::channel();
        let (port, board, ctx) = (self.diagram.arduino.port.clone(), self.diagram.arduino.board.clone(), ctx.clone());
        std::thread::spawn(move || {
            let work = std::env::temp_dir().join("KinetusLab");
            let _port = crate::arduino::lock_board();
            let _ = tx.send(crate::arduino::upload_sketch(&port, &board, &work));
            ctx.request_repaint();
        });
        self.upload = Some(rx);
        self.msg = Some((true, "Building the KinetusLab IO sketch and uploading it to the board… (about 20 s)".into()));
    }

    /// ⚡ Build & run: check the board, build and upload the sketch if the board does not have it, then
    /// run the model. A model with errors goes no further, so the board keeps what it has.
    fn build_and_run(&mut self) {
        if self.dirty {
            self.rebuild();
        }
        if self.issues.iter().any(|i| i.error && !i.msg.starts_with("Arduino: ")) {
            self.msg = Some((false, "Not started: fix the model's problems listed below first.".into()));
            return;
        }
        self.board_go = Some(self.name.clone());
        self.board_ask = true;
        self.msg = Some((true, "Checking the board…".into()));
    }

    /// The toolbar's button for a model with Arduino blocks: a dot in the board's colour, the words for
    /// what it is doing, and the board's state in the tooltip.
    fn board_button(&mut self, ui: &mut Ui) {
        let state = self.board.as_ref().filter(|(p, _)| *p == self.diagram.arduino.port).map(|(_, s)| s.report());
        let busy = self.board_go.is_some() || self.upload.is_some();
        // a run shows its progress here, so the toolbar stays one row
        let text = match &self.job {
            Some(j) => format!("⚡ Running {} %", j.progress.load(Ordering::Relaxed) / 10),
            None if self.upload.is_some() => "⏳ Uploading…".into(),
            None if busy => "⏳ Checking…".into(),
            None => "⚡ Build & run".into(),
        };
        let col = match &state {
            _ if self.hw_live => pal().ok,
            Some(r) if r.ready.0 => pal().ok,
            Some(r) if r.connected.0 => pal().warn,
            Some(_) => pal().bad,
            None => pal().muted,
        };
        let board = state.map_or("The board is being checked.".to_string(),
                                 |r| format!("Connected: {}\nReady to run: {}\nNext step: {}", r.connected.1, r.ready.1, r.next));
        let tip = format!("Run the model on the Arduino in one press: checks the board, builds and uploads the KinetusLab IO sketch if \
                           the board does not have it (this replaces the sketch on the board), then runs. The model itself runs \
                           on this PC, so leave the cable in.\n\n{board}");
        let b = egui::Button::new(RichText::new(text).strong().size(16.0)).min_size(vec2(118.0, 30.0))
            .stroke(Stroke::new(1.5, arduino_colour()));
        let r = ui.add_enabled(!busy && !self.running(), b).on_hover_text(&tip)
            .on_disabled_hover_text(if busy { "Preparing the board…" } else { "The model is running: ■ Stop ends it" });
        // the state's colour, as a dot on the button's corner
        ui.painter().circle(r.rect.right_top() + vec2(-3.0, 3.0), 5.0, col, Stroke::new(1.0, pal().canvas));
        if r.clicked() {
            self.build_and_run();
        }
    }

    /// The board's state under the Port field: connected? ready to run? what to do next?
    fn board_status_ui(&self, ui: &mut Ui) {
        // (sign and colour, text) of the two answers, and the next step
        let (yes, no, wait) = (("✔", pal().ok), ("✖", pal().warn), ("⏳", pal().muted));
        let same = |t: &str| (wait, t.to_string());
        let (conn, ready, next) = if self.upload.is_some() {
            (same("Uploading the sketch…"), same("Not yet"), "Wait about 20 s and leave the cable in.".to_string())
        } else if self.job.is_some() {
            ((yes, "In use by this run".to_string()), (yes, "Running".to_string()), "Press ■ Stop to end the run and switch the outputs off.".to_string())
        } else if let Some((_, st)) = self.board.as_ref().filter(|(p, _)| self.board_check.is_none() && !self.board_ask && *p == self.diagram.arduino.port) {
            let r = st.report();
            let sign = |ok: bool| if ok { yes } else { no };
            // the board is ready, the model may not be
            let bad = r.ready.0 && self.issues.iter().any(|i| i.error && !i.msg.starts_with("Arduino: "));
            let next = if bad { "The board is ready. Fix the model's problems listed below, then press ▶ Run.".to_string() } else { r.next };
            ((sign(r.connected.0), r.connected.1), (sign(r.ready.0), r.ready.1), next)
        } else {
            (same("Checking…"), same("Checking…"), "Wait a few seconds.".to_string())
        };
        egui::Frame::group(ui.style()).inner_margin(6.0).show(ui, |ui| {
            ui.set_width(ui.available_width());
            for (label, ((sign, col), text)) in [("Connected", conn), ("Ready to run", ready)] {
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 4.0;
                    ui.label(RichText::new(sign).color(col));
                    ui.label(RichText::new(format!("{label}:")).strong());
                    ui.label(text);
                });
            }
            ui.horizontal_wrapped(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                ui.label(RichText::new("➡").color(pal().heading));
                ui.label(RichText::new("Next step:").strong());
                ui.label(next);
            });
        });
    }

    /// Watch for the board while the model has Arduino blocks: list the serial ports every second (this
    /// opens none), and check the board when one comes or goes, the port setting changes or
    /// [`board_ask`](Self::board_ask) is set. A change is told in the status bar.
    fn poll_board(&mut self, shared: &mut Shared, ctx: &egui::Context) {
        if let Some((port, rx)) = &self.board_check {
            match rx.try_recv() {
                Err(mpsc::TryRecvError::Empty) => ctx.request_repaint_after(std::time::Duration::from_millis(100)),
                res => {
                    let port = port.clone();
                    self.board_check = None;
                    if let Ok(st) = res {
                        let new = (port, st);
                        if self.board.as_ref() != Some(&new) && new.0 == self.diagram.arduino.port && self.job.is_none() {
                            let r = new.1.report();
                            shared.status = format!("Arduino: {} · ready to run: {} · {}", r.connected.1, r.ready.1, r.next);
                        }
                        // ⚡ Build & run goes on from here (a check asked for later comes first)
                        if self.board_go.is_some() && !self.board_ask && new.0 == self.diagram.arduino.port {
                            if self.board_go.as_ref() != Some(&self.name) || !self.diagram.has_arduino() {
                                self.board_go = None; // another model was opened
                            } else {
                                match new.1.go() {
                                    crate::arduino::Go::Run => {
                                        self.board_go = None;
                                        self.run_requested = true;
                                    }
                                    crate::arduino::Go::Upload => self.start_upload(ctx),
                                    crate::arduino::Go::Tell => {
                                        self.board_go = None;
                                        let r = new.1.report();
                                        self.msg = Some((false, format!("Not started. {}. {}", r.connected.1, r.next)));
                                    }
                                }
                            }
                        }
                        self.board = Some(new);
                    } else {
                        self.board_go = None;
                    }
                }
            }
        }
        if !self.diagram.has_arduino() {
            return;
        }
        if std::mem::take(&mut self.board_go_hook) {
            self.build_and_run();
        }
        ctx.request_repaint_after(std::time::Duration::from_secs(1));
        if self.arduino_ports_at.is_none_or(|t| t.elapsed().as_secs_f64() >= 1.0) {
            self.arduino_ports_at = Some(Instant::now());
            let now = crate::arduino::list_ports();
            if self.arduino_ports.as_ref().is_some_and(|old| *old != now) {
                self.board_ask = true;
            }
            self.arduino_ports = Some(now);
        }
        // never while a run or an upload has the board
        if self.job.is_some() || self.run_requested || self.upload.is_some() || self.board_check.is_some() {
            return;
        }
        let port = self.diagram.arduino.port.clone();
        if self.board_ask || self.board.as_ref().is_none_or(|(p, _)| *p != port) {
            self.board_ask = false;
            let (tx, rx) = mpsc::channel();
            let (p, ctx) = (port.clone(), ctx.clone());
            std::thread::spawn(move || {
                let _port = crate::arduino::lock_board();
                let _ = tx.send(crate::arduino::check_board(&p));
                ctx.request_repaint();
            });
            self.board_check = Some((port, rx));
        }
    }

    /// ⬆ Upload the sketch: its result, when the worker thread has it.
    fn poll_upload(&mut self, shared: &mut Shared, ctx: &egui::Context) {
        let Some(rx) = &self.upload else { return };
        let res = match rx.try_recv() {
            Ok(r) => r,
            Err(mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(std::time::Duration::from_millis(200));
                return;
            }
            Err(mpsc::TryRecvError::Disconnected) => Err("the upload stopped unexpectedly".into()),
        };
        self.upload = None;
        self.board_ask = true;
        let (ok, m) = match res {
            Ok(m) => (true, m),
            Err(e) => (false, format!("Upload: {e}")),
        };
        // ⚡ Build & run: the upload checked that the sketch answers, so run
        if self.board_go.take().is_some_and(|n| ok && n == self.name && self.diagram.has_arduino()) {
            self.board_ask = false;
            self.board = None;
            self.run_requested = true;
        }
        shared.status = m.clone();
        self.msg = Some((ok, m));
    }

    /// The model workspace (Model settings): named values every field expression can use, as in the
    /// Mask Editor. A change re-evaluates the expressions at once. Returns true if one changed.
    fn model_params_ui(&mut self, ui: &mut Ui) -> bool {
        let mut changed = false;
        ui.horizontal(|ui| {
            ui.label(RichText::new("Model parameters").strong());
            if ui.button("➕ Add").on_hover_text("A named value that any field can use, e.g. b, then type b/2.237 into a gain").clicked() {
                let name = (1..).map(|i| format!("p{i}")).find(|n| !self.diagram.params.iter().any(|q| &q.name == n)).unwrap();
                self.diagram.params.push(scape::MaskParam { name, ..Default::default() });
                changed = true;
            }
        });
        if self.diagram.params.is_empty() {
            ui.label(RichText::new("None yet. A parameter is a name with a value (b = 150): type it in any field, \
                                    e.g. b/2.237, and change it in one place.").small().weak());
            return changed;
        }
        // the fields that use each name: "Car ▸ Damping" (blocks under subsystems with their path)
        fn uses(d: &scape::Diagram, pre: &str, name: &str, out: &mut Vec<String>) {
            for b in &d.blocks {
                for (f, e) in &b.exprs {
                    if scape::expr_names(e).iter().any(|n| n == name) {
                        // "Car ▸ Damping", not "Car ▸ Car ▸ Damping" for the joint named as its subsystem (F294)
                        let f = scape::shown_label(f);
                        if pre.ends_with(&format!("{} ▸ ", b.name)) {
                            out.push(format!("{pre}{f}"));
                        } else {
                            out.push(format!("{pre}{} ▸ {f}", b.name));
                        }
                    }
                }
                if let BKind::Subsystem { inner, .. } = &b.kind {
                    uses(inner, &format!("{pre}{} ▸ ", b.name), name, out);
                }
            }
        }
        // F283: the name column as wide as its longest name (at least 8 characters)
        let cw = ui.fonts_mut(|f| f.glyph_width(&egui::TextStyle::Body.resolve(ui.style()), '0'));
        let longest = self.diagram.params.iter().map(|p| p.name.chars().count()).max().unwrap_or(0).max(8);
        let (wn, wv, wu) = (cw * (longest as f32 + 1.5), 96.0, 52.0);
        if self.diagram.params.len() >= 2 {
            ui.horizontal(|ui| {
                for (t, w) in [("Name", wn), ("Value", wv + 14.0), ("Unit", wu)] {
                    ui.add_sized([w, 14.0], egui::Label::new(RichText::new(t).small().strong()));
                }
            });
        }
        let vars = self.diagram.param_vars();
        let mut remove = None;
        for k in 0..self.diagram.params.len() {
            let mut used = vec![];
            uses(&self.diagram, "", &self.diagram.params[k].name, &mut used);
            let above: Vec<(String, f64)> = vars[..k].to_vec();
            let shown = vars[k].1;
            let prm = &mut self.diagram.params[k];
            ui.group(|ui| {
                ui.horizontal(|ui| {
                    changed |= ui.add(egui::TextEdit::singleline(&mut prm.name).desired_width(wn))
                        .on_hover_text("The name the fields use (letters, digits and _)").changed();
                    if prm.expr.trim().is_empty() {
                        // a number, or an expression of the parameters above: it becomes derived (F282)
                        let typed = std::cell::RefCell::new(None::<String>);
                        let sp = (prm.value.abs() * 0.01).max(0.001);
                        let dv = egui::DragValue::new(&mut prm.value).speed(sp).max_decimals(6);
                        let r = ui.add_sized([wv, 18.0], super::common::exact(dv, super::common::num_text, |t| {
                                let x = scape::eval_expr_with(t, &above).ok();
                                if x.is_some() && scape::names_value(t, &above) {
                                    *typed.borrow_mut() = Some(t.trim().to_string());
                                }
                                x
                            }))
                            .on_hover_text("A number, or an expression of the parameters above (e.g. sqrt(k/m)): then it follows them");
                        changed |= r.changed();
                        if let Some(t) = typed.into_inner() {
                            prm.expr = t;
                            changed = true;
                        }
                    } else {
                        // a derived parameter: its expression, and the value it gives (read-only)
                        let r = ui.add(egui::TextEdit::singleline(&mut prm.expr).desired_width(wv - 2.0).font(egui::TextStyle::Monospace))
                            .on_hover_text("Derived from the parameters above it; clear it to type a plain value");
                        changed |= r.changed();
                        ui.label(RichText::new(format!("= {}", crate::core::fmt_num(shown))).color(pal().heading))
                            .on_hover_text("The value it gives (read-only)");
                        if prm.expr.trim().is_empty() {
                            prm.value = shown;
                        }
                    }
                    changed |= ui.add(egui::TextEdit::singleline(&mut prm.unit).desired_width(wu).hint_text("unit")).changed();
                    if ui.button("🗑").on_hover_text("Remove this parameter (fields that use it then report an error)").clicked() {
                        remove = Some(k);
                    }
                });
                changed |= ui.add(egui::TextEdit::singleline(&mut prm.prompt).desired_width(ui.available_width())
                    .hint_text("description, e.g. Rolling and drag friction")).changed();
                if used.is_empty() {
                    ui.label(RichText::new("not used yet: type its name in a field").small().weak());
                } else {
                    ui.label(RichText::new(format!("used in: {}", used.join(", "))).small().color(pal().heading));
                }
            });
        }
        if let Some(k) = remove {
            self.diagram.params.remove(k);
            changed = true;
        }
        if changed {
            self.diagram.apply_params();
        }
        for i in self.diagram.param_issues() {
            ui.colored_label(if i.error { pal().bad } else { pal().warn }, format!("{} {}", if i.error { "✖" } else { "⚠" }, i.msg));
        }
        changed
    }

    /// The masked subsystem's parameter dialog and the mask editor (floating windows).
    fn mask_windows(&mut self, ctx: &egui::Context) {
        // parameter dialog (double-click a masked block)
        if let Some((path, id)) = self.mask_dialog.clone() {
            let Some(b) = self.diagram.at_path(&path).and_then(|d| d.block(id)).cloned() else {
                self.mask_dialog = None;
                return;
            };
            let mut open = true;
            let mut kind = b.kind.clone();
            if self.mask_orig.as_ref().is_none_or(|(k, _)| *k != (path.clone(), id)) {
                self.mask_orig = Some(((path.clone(), id), b.kind.clone()));
            }
            let (mut changed, mut act) = (false, 0);
            egui::Window::new(format!("Block Parameters: {}", b.name)).id(Id::new("mask_dialog")).open(&mut open)
                .collapsible(false).resizable(false).default_width(340.0).show(ctx, |ui| {
                    if let BKind::Subsystem { mask: Some(m), .. } = &kind {
                        ui.label(RichText::new("Subsystem (mask)").strong());
                        if !m.description.trim().is_empty() {
                            ui.label(&m.description);
                        }
                        ui.separator();
                    }
                    changed = Self::mask_params_grid(ui, ("mask_dialog_grid", id), &mut kind);
                    ui.separator();
                    ui.horizontal(|ui| {
                        if ui.button("OK").clicked() { act = 1; }
                        if ui.button("Cancel").on_hover_text("Close and restore the values the dialog opened with").clicked() { act = 4; }
                        if ui.button("↘ Look under mask").on_hover_text("Open the blocks under the mask in a tab  ·  Ctrl+U").clicked() { act = 2; }
                        if ui.button("🎭 Edit mask…").on_hover_text("Icon, description and parameters  ·  Ctrl+M").clicked() { act = 3; }
                    });
                });
            if changed {
                if let Some(blk) = self.diagram.at_path_mut(&path).and_then(|d| d.block_mut(id)) {
                    blk.kind = kind;
                }
                self.dirty = true;
            }
            if act == 4 {
                if let (Some((_, orig)), Some(blk)) = (self.mask_orig.take(), self.diagram.at_path_mut(&path).and_then(|d| d.block_mut(id))) {
                    if let (BKind::Subsystem { mask: Some(was), .. }, BKind::Subsystem { mask: Some(m), inner }) = (orig, &mut blk.kind) {
                        // the parameters only: a block under the mask may have been edited in its own tab
                        let mut back = false;
                        for p in m.params.iter_mut() {
                            if let Some(w) = was.params.iter().find(|w| w.name == p.name && (w.value != p.value || w.expr != p.expr)) {
                                (p.value, p.expr) = (w.value, w.expr.clone());
                                back = true;
                            }
                        }
                        if back {
                            m.apply(inner);
                            self.dirty = true;
                        }
                    }
                }
                self.mask_dialog = None;
            }
            if !open || act == 1 {
                self.mask_dialog = None;
            }
            if act == 2 || act == 3 {
                self.mask_dialog = None;
                self.switch_to(path.clone());
                self.sel = Some(Sel::Block(id));
                if act == 2 { self.look_under_mask(); } else { self.mask_selected(); }
            }
        }
        if self.mask_dialog.is_none() {
            self.mask_orig = None;
        }
        // mask editor
        let Some((path, id, mut m)) = self.mask_edit.take() else { return };
        let Some(b) = self.diagram.at_path(&path).and_then(|d| d.block(id)).cloned() else { return };
        let BKind::Subsystem { inner, mask: had } = &b.kind else { return };
        let had_mask = had.is_some();
        // the fields a parameter can be promoted to: (block, key, label, unit)
        let mut fields: Vec<(String, String, String, String)> = vec![];
        for x in inner.blocks.iter().filter(|x| !x.kind.is_port()) {
            for f in scape::mask_fields(&x.kind) {
                fields.push((x.name.clone(), f.key, f.label, f.unit));
            }
        }
        let mut open = true;
        let mut act = 0; // 1 OK, 2 remove mask
        egui::Window::new(format!("Mask Editor: {}", b.name)).id(Id::new("mask_editor")).open(&mut open)
            .collapsible(false).resizable(true).default_width(560.0).show(ctx, |ui| {
                for l in ["• One block with its own icon and dialog", "• Promote a field: its value comes from the mask",
                          "• Or type an expression under the mask, e.g. z = −L/2"] {
                    ui.label(RichText::new(l).small().weak());
                }
                ui.add_space(4.0);
                egui::Grid::new("mask_ed_top").num_columns(2).spacing([10.0, 6.0]).show(ui, |ui| {
                    ui.label("Icon text");
                    ui.add(egui::TextEdit::multiline(&mut m.icon).desired_rows(2).desired_width(380.0)
                        .hint_text("e.g. DC motor\nR = {R} Ω   (empty: list the parameters)"))
                        .on_hover_text("Drawn on the block. {name} shows the value of parameter name; empty lists the parameters");
                    ui.end_row();
                    ui.label("Description");
                    ui.add(egui::TextEdit::multiline(&mut m.description).desired_rows(2).desired_width(380.0)
                        .hint_text("Shown at the top of the parameter dialog"));
                    ui.end_row();
                });
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Parameters").strong());
                    egui::ComboBox::from_id_salt("mask_promote").selected_text("➕ Promote a block field…").width(260.0).show_ui(ui, |ui| {
                        for (blk, key, label, unit) in &fields {
                            if ui.selectable_label(false, format!("{blk} · {label}")).clicked() {
                                let base: String = key.trim_start_matches('@').chars().filter(|c| c.is_ascii_alphanumeric() || *c == '_').collect();
                                let mut name = if base.chars().next().is_some_and(|c| c.is_ascii_alphabetic()) { base } else { format!("p{base}") };
                                if m.params.iter().any(|q| q.name == name) {
                                    name = (2..).map(|i| format!("{name}{i}")).find(|n| !m.params.iter().any(|q| &q.name == n)).unwrap();
                                }
                                let value = inner.by_name(blk).and_then(|x| scape::get_field(&x.kind, key)).unwrap_or(0.0);
                                m.params.push(scape::MaskParam { name, prompt: format!("{blk} {}", label.to_lowercase()), unit: unit.clone(), value,
                                                                 targets: vec![scape::MaskTarget { block: blk.clone(), field: key.clone() }],
                                                                 expr: String::new() });
                            }
                        }
                    });
                    if ui.button("➕ Empty parameter").clicked() {
                        let name = (1..).map(|i| format!("p{i}")).find(|n| !m.params.iter().any(|q| &q.name == n)).unwrap();
                        m.params.push(scape::MaskParam { name, ..Default::default() });
                    }
                });
                let mut remove = None;
                egui::ScrollArea::vertical().max_height(320.0).show(ui, |ui| {
                    for (k, prm) in m.params.iter_mut().enumerate() {
                        ui.group(|ui| {
                            ui.horizontal(|ui| {
                                ui.label("Name");
                                ui.add(egui::TextEdit::singleline(&mut prm.name).desired_width(70.0));
                                ui.label("Prompt");
                                ui.add(egui::TextEdit::singleline(&mut prm.prompt).desired_width(150.0));
                                ui.label("Value");
                                let sp = (prm.value.abs() * 0.01).max(0.001);
                                ui.add(super::common::exact_num(egui::DragValue::new(&mut prm.value).speed(sp).max_decimals(6)));
                                ui.label("Unit");
                                ui.add(egui::TextEdit::singleline(&mut prm.unit).desired_width(50.0));
                                if ui.button("🗑").on_hover_text("Remove this parameter (the block fields keep their values)").clicked() {
                                    remove = Some(k);
                                }
                            });
                            ui.horizontal_wrapped(|ui| {
                                ui.label(RichText::new("sets").small().weak());
                                let mut drop = None;
                                for (j, t) in prm.targets.iter().enumerate() {
                                    let ok = fields.iter().any(|f| f.0 == t.block && f.1 == t.field);
                                    let label = fields.iter().find(|f| f.0 == t.block && f.1 == t.field).map(|f| format!("{} · {}", f.0, f.2))
                                        .unwrap_or_else(|| format!("{}.{} (missing)", t.block, t.field));
                                    let txt = RichText::new(format!("{label} ✖")).small();
                                    if ui.button(if ok { txt } else { txt.color(pal().bad) }).on_hover_text("Click to unlink").clicked() {
                                        drop = Some(j);
                                    }
                                }
                                if let Some(j) = drop {
                                    prm.targets.remove(j);
                                }
                                // the fields under the mask whose expression uses this parameter
                                let used: Vec<String> = inner.blocks.iter().flat_map(|x| x.exprs.iter()
                                    .filter(|(_, e)| scape::expr_names(e).contains(&prm.name))
                                    .map(move |(f, _)| format!("{} {}", x.name, f))).collect();
                                if !used.is_empty() {
                                    ui.label(RichText::new(format!("used in: {}", used.join(", "))).small().color(pal().heading))
                                        .on_hover_text("These fields under the mask use the parameter in an expression");
                                }
                                egui::ComboBox::from_id_salt(("mask_link", k)).selected_text(RichText::new("+ link a field").small()).show_ui(ui, |ui| {
                                    for (blk, key, label, _) in &fields {
                                        if ui.selectable_label(false, format!("{blk} · {label}")).clicked()
                                            && !prm.targets.iter().any(|t| &t.block == blk && &t.field == key) {
                                            prm.targets.push(scape::MaskTarget { block: blk.clone(), field: key.clone() });
                                        }
                                    }
                                });
                            });
                        });
                    }
                });
                if let Some(k) = remove {
                    m.params.remove(k);
                }
                let problems = m.problems(inner);
                for pr in &problems {
                    ui.colored_label(pal().bad, format!("✖ {pr}"));
                }
                ui.separator();
                ui.horizontal(|ui| {
                    let ok = problems.iter().all(|p| !p.contains("must be") && !p.contains("two mask"));
                    if ui.add_enabled(ok, egui::Button::new(RichText::new("OK").strong())).clicked() { act = 1; }
                    if ui.button("Cancel").clicked() { act = 3; }
                    if had_mask && ui.button("Remove mask").on_hover_text("The subsystem becomes a plain subsystem again; its blocks keep the current values").clicked() {
                        act = 2;
                    }
                });
            });
        match act {
            1 | 2 => {
                if let Some(BKind::Subsystem { inner, mask }) = self.diagram.at_path_mut(&path).and_then(|d| d.block_mut(id)).map(|b| &mut b.kind) {
                    if act == 1 {
                        m.apply(inner);
                        *mask = Some(m);
                    } else if let Some(old) = mask.take() {
                        old.release(inner);
                    }
                }
                self.dirty = true;
                self.msg = Some((true, if act == 1 {
                    format!("Masked '{}': double-click it for its parameters, Ctrl+U to look under the mask", b.name)
                } else {
                    format!("Removed the mask of '{}'", b.name)
                }));
            }
            3 => {}
            _ if open => self.mask_edit = Some((path, id, m)),
            _ => {}
        }
    }

    /// Julia (Julia Editor or another session) runs this model through the link: the 3-D view and the
    /// Scopes follow it as it runs. A Model Builder controller reports every Scope signal; with another
    /// controller the Scopes show the plant outputs and inputs they share with the run.
    pub fn on_julia(&mut self, cmd: &crate::link::LinkCmd) {
        use crate::link::LinkCmd;
        let nq = self.plant.as_ref().map(|p| p.nq()).unwrap_or(0);
        match cmd {
            LinkCmd::LiveBegin { y, u, p, .. } => {
                let scopes = self.diagram.empty_scopes();
                let source = |name: &str| {
                    let plain = name.replace('.', "_");
                    p.iter().position(|n| n == name).map(JlSrc::Probe)
                        .or_else(|| y.iter().position(|n| *n == plain).map(JlSrc::Y))
                        .or_else(|| u.iter().position(|n| *n == plain).map(JlSrc::U))
                };
                // a sink whose signal this run does not report is left out: no file of blanks
                let (sinks, from): (Vec<_>, Vec<_>) = self.diagram.empty_sinks().into_iter()
                    .filter_map(|sk| source(&sk.signal).map(|s| (sk, s))).unzip();
                let mut map = vec![];
                for (si, s) in scopes.iter().enumerate() {
                    for (ti, (name, _, _)) in s.traces.iter().enumerate() {
                        if let Some(src) = source(name) {
                            map.push((si, ti, src));
                        }
                    }
                }
                self.out = Some(scape::SimOut { nq, scopes, sinks, ..Default::default() });
                self.julia_sinks = Some(from);
                self.reveal = None;
                self.scope_fresh = true;
                self.julia_wait = false;
                self.ran = Some(normalized(&self.diagram));
                self.julia = Some(map);
                self.julia_seen = Some(Instant::now());
                if self.scopes_float && self.out.as_ref().is_some_and(|o| !o.scopes.is_empty()) {
                    self.show_scopes = true;
                }
                self.view.stop();
                self.msg = Some((true, "Julia is running this model: the Scopes and the 3-D view follow it".into()));
            }
            LinkCmd::Live { t, y, u, p } => {
                let (Some(map), Some(out)) = (&self.julia, &mut self.out) else { return };
                let n = t.len();
                if n == 0 {
                    return;
                }
                let (ny, nu, np) = (y.len() / n, u.len() / n, p.len() / n);
                for k in 0..n {
                    out.t.push(t[k]);
                    let at = |src: JlSrc| match src {
                        JlSrc::Probe(i) if i < np => p[k * np + i],
                        JlSrc::Y(i) if i < ny => y[k * ny + i],
                        JlSrc::U(i) if i < nu => u[k * nu + i],
                        _ => f64::NAN,
                    };
                    for (sk, src) in out.sinks.iter_mut().zip(self.julia_sinks.iter().flatten()) {
                        sk.values.push(at(*src));
                    }
                    for &(si, ti, src) in map {
                        let v = at(src);
                        if let Some(tr) = out.scopes.get_mut(si).and_then(|s| s.traces.get_mut(ti)) {
                            tr.2.push(v);
                        }
                    }
                }
                self.julia_seen = Some(Instant::now());
            }
            LinkCmd::Frame { qpos, .. } if qpos.len() == nq && nq > 0 => {
                self.view.show_qpos(qpos);
                self.julia_seen = Some(Instant::now());
            }
            LinkCmd::Traj { t, qpos, .. } if nq > 0 && qpos.len() == t.len() * nq => {
                // the run is over: ▶ Play replays it (the Scopes' cursor follows)
                self.view.set_trajectory(t.clone(), qpos.clone(), false);
                self.julia = None;
                if let Some(o) = &mut self.out {
                    o.qpos = qpos.clone();
                }
                // (what the sinks wrote stays in the message)
                match &mut self.msg {
                    Some((_, m)) if m.starts_with("Julia's run: ") => m.push_str(" · ▶ Play replays it"),
                    m => *m = Some((true, "Julia's run is shown: ▶ Play replays it".into())),
                }
            }
            _ => {}
        }
    }

    /// A Julia run is streaming into the Scopes right now.
    pub fn julia_live(&self) -> bool {
        self.julia.is_some() && self.julia_seen.is_some_and(|t| t.elapsed().as_secs_f64() < 1.0)
    }

    /// The canvas keys (Delete, Ctrl+Z, Ctrl+C/V, arrows, Space …) for the canvas of this window: the
    /// main window or a canvas window (each viewport has its own keys).
    fn canvas_keys(&mut self, ui: &mut Ui, shared: &mut Shared, typing: bool) {
        if !typing && self.drag.is_none() {
            let (group, ungroup) = ui.input_mut(|i| {
                let ungroup = i.consume_key(egui::Modifiers::COMMAND | egui::Modifiers::SHIFT, egui::Key::G);
                (i.consume_key(egui::Modifiers::COMMAND, egui::Key::G), ungroup)
            });
            if group { self.group_selected(); }
            if ungroup { self.ungroup_selected(); }
            let (mask, under) = ui.input_mut(|i| (i.consume_key(egui::Modifiers::COMMAND, egui::Key::M), i.consume_key(egui::Modifiers::COMMAND, egui::Key::U)));
            if mask { self.mask_selected(); }
            if under { self.look_under_mask(); }
            // Ctrl+D duplicates the selection, Ctrl+E opens Model settings (Simulink: Configuration Parameters)
            let (dup, settings) = ui.input_mut(|i| (i.consume_key(egui::Modifiers::COMMAND, egui::Key::D), i.consume_key(egui::Modifiers::COMMAND, egui::Key::E)));
            if dup && (self.sel.is_some() || !self.multi.is_empty()) {
                if let Some(m) = self.menu_act(MenuAct::Duplicate) { shared.status = m; }
            }
            if settings { self.menu_act(MenuAct::ModelSettings); }
            let (undo, redo, del, run) = ui.input_mut(|i| {
                let redo = i.consume_key(egui::Modifiers::COMMAND | egui::Modifiers::SHIFT, egui::Key::Z)
                    || i.consume_key(egui::Modifiers::COMMAND, egui::Key::Y);
                let undo = i.consume_key(egui::Modifiers::COMMAND, egui::Key::Z);
                let del = i.key_pressed(egui::Key::Delete) || i.key_pressed(egui::Key::Backspace);
                let run = i.consume_key(egui::Modifiers::NONE, egui::Key::F5) || i.consume_key(egui::Modifiers::COMMAND, egui::Key::T);
                (undo, redo, del, run)
            });
            if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                if self.drawing.is_some() {
                    self.drawing = None;
                    shared.status = "Wire cancelled".into();
                } else if self.running() {
                    self.stop();
                }
            }
            if undo { self.undo(); }
            if redo { self.redo(); }
            if del {
                // while a wire is drawn: the last bend goes (the wire itself with the first)
                if let Some((_, b)) = self.drawing.as_mut() {
                    if b.pop().is_none() {
                        self.drawing = None;
                    }
                } else {
                    self.delete_selected();
                }
            }
            if run { self.run_requested = true; }
            // Ctrl+A selects every block on this level
            let all = ui.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::A));
            // the view keys of Simulink: Space fits the diagram (on release, when nothing else was done
            // while it was held), Space+F the selection, Ctrl or Space with + / − zooms, Ctrl+0, Alt+1 or
            // Space+0 is 100 %, Space+arrows pan (with Shift a page)
            let fit = self.view_keys(ui);
            if all {
                self.multi = self.cur().blocks.iter().map(|b| b.id).collect();
                self.sel = self.multi.first().map(|&id| Sel::Block(id));
                if self.multi.len() < 2 {
                    self.multi.clear();
                }
            }
            if fit { self.fit_pending = true; }
            // N4: the arrow keys move the selected blocks (their wires follow): one grid step (5), Shift 25
            let ids = self.selected_ids();
            if !ids.is_empty() && !self.space_held {
                let step = |i: &mut egui::InputState, k: egui::Key| {
                    if i.consume_key(egui::Modifiers::NONE, k) { 5.0 } else if i.consume_key(egui::Modifiers::SHIFT, k) { 25.0 } else { 0.0 }
                };
                let (l, r, u, d) = ui.input_mut(|i| (step(i, egui::Key::ArrowLeft), step(i, egui::Key::ArrowRight),
                                                     step(i, egui::Key::ArrowUp), step(i, egui::Key::ArrowDown)));
                let (dx, dy) = (r - l, d - u);
                if dx != 0.0 || dy != 0.0 {
                    self.nudge(&ids, dx, dy);
                }
            }
            // Ctrl+C / Ctrl+V arrive as Copy / Paste events (Paste only when the clipboard holds text),
            // sometimes also as keys: take either, once
            let (copy, paste, flip, cut) = ui.input_mut(|i| {
                let copy = i.events.iter().any(|e| matches!(e, egui::Event::Copy)) | i.consume_key(egui::Modifiers::COMMAND, egui::Key::C);
                let paste = i.events.iter().any(|e| matches!(e, egui::Event::Paste(_))) | i.consume_key(egui::Modifiers::COMMAND, egui::Key::V);
                let cut = i.events.iter().any(|e| matches!(e, egui::Event::Cut)) | i.consume_key(egui::Modifiers::COMMAND, egui::Key::X);
                (copy, paste, i.consume_key(egui::Modifiers::COMMAND, egui::Key::I), cut)
            });
            if cut && !self.selected_ids().is_empty() {
                if let Some(s) = self.menu_act(MenuAct::Cut) {
                    shared.status = s;
                }
            }
            if copy {
                let n = self.copy_selected();
                if n > 0 {
                    shared.status = format!("Copied {n} block{}  ·  Ctrl+V pastes", if n == 1 { "" } else { "s" });
                }
            }
            if paste {
                if let Some(s) = self.paste() {
                    shared.status = s;
                }
            }
            if flip { self.flip_selected(); }
        }
    }

    /// Test hook MUJOCO_LAB_CANVAS_WINDOW=<subsystem name, or "model">: open it in a canvas window.
    pub fn hook_canvas_window(&mut self, name: &str) {
        if name == "model" {
            self.open_window(vec![]);
        } else if let Some(id) = self.diagram.by_name(name).map(|b| b.id) {
            self.open_window(vec![id]);
        }
    }

    /// Open level `path` (empty: the whole model) in a canvas window of its own (Simulink: Open in New
    /// Window); a window already showing it comes to the front.
    pub fn open_window(&mut self, path: Vec<u32>) {
        if self.diagram.at_path(&path).is_none() {
            return;
        }
        if let Some(w) = self.windows.iter_mut().find(|w| w.path == path) {
            w.focus = true;
            return;
        }
        let (pan, zoom) = if path == self.path { (self.pan, self.zoom) } else { self.views.get(&path).copied().unwrap_or((Vec2::ZERO, 1.0)) };
        let fit_pending = path != self.path && !self.views.contains_key(&path);
        self.win_seq += 1;
        self.windows.push(CanvasView { path, pan, zoom, fit_pending, id: self.win_seq, focus: true, ..Default::default() });
    }

    /// Swap the canvas view state (level, pan and zoom, selection, drag, wire being drawn, routes)
    /// with `v`: a canvas window draws with its own, then swaps the main window's back.
    fn swap_view(&mut self, v: &mut CanvasView) {
        std::mem::swap(&mut self.path, &mut v.path);
        std::mem::swap(&mut self.pan, &mut v.pan);
        std::mem::swap(&mut self.zoom, &mut v.zoom);
        std::mem::swap(&mut self.sel, &mut v.sel);
        std::mem::swap(&mut self.multi, &mut v.multi);
        std::mem::swap(&mut self.drag, &mut v.drag);
        std::mem::swap(&mut self.drawing, &mut v.drawing);
        std::mem::swap(&mut self.fit_pending, &mut v.fit_pending);
        std::mem::swap(&mut self.fit_sel_pending, &mut v.fit_sel_pending);
        std::mem::swap(&mut self.menu_pos, &mut v.menu_pos);
        std::mem::swap(&mut self.canvas_rect, &mut v.canvas_rect);
        std::mem::swap(&mut self.quick, &mut v.quick);
        std::mem::swap(&mut self.key_zoom, &mut v.key_zoom);
        std::mem::swap(&mut self.key_pan, &mut v.key_pan);
        std::mem::swap(&mut self.key_pan_pages, &mut v.key_pan_pages);
        std::mem::swap(&mut self.space_held, &mut v.space_held);
        std::mem::swap(&mut self.space_used, &mut v.space_used);
        self.route_cache.swap(&v.routes);
    }

    /// The canvas windows: each its own OS window with the canvas of one level of the model and the
    /// selected block's parameters, on the same model as the main window (edits, undo and Run are
    /// shared). Closing one closes only that window.
    fn canvas_windows(&mut self, ctx: &egui::Context, shared: &mut Shared) {
        let mut wins = std::mem::take(&mut self.windows);
        wins.retain(|w| self.diagram.at_path(&w.path).is_some());
        let mut close = vec![];
        for (k, w) in wins.iter_mut().enumerate() {
            let title = if w.path.is_empty() { self.model_name().to_string() }
                        else { format!("{} ▸ {}", self.model_name(), self.tab_label(&w.path)) };
            let id = egui::ViewportId::from_hash_of(("scape_canvas_window", w.id));
            let mut vb = egui::ViewportBuilder::default().with_title(format!("{title} — KinetusLab"))
                .with_inner_size([1100.0, 720.0]).with_min_inner_size([480.0, 320.0]);
            if let Some(icon) = super::program_icon(super::Icon::KinetusLab) {
                vb = vb.with_icon(icon);
            }
            let focus = std::mem::take(&mut w.focus);
            self.swap_view(w);
            self.in_window = true;
            let mut changed = false;
            let mut closed = false;
            ctx.show_viewport_immediate(id, vb, |ui, _class| {
                super::taskbar::tag(&format!("{title} — "), None, super::taskbar::ICON_MUJOCO_LAB);
                if focus {
                    ui.ctx().send_viewport_cmd(egui::ViewportCommand::Focus);
                }
                if ui.input(|i| i.viewport().close_requested()) {
                    closed = true;
                }
                let typing = ui.ctx().text_edit_focused();
                self.canvas_keys(ui, shared, typing);
                egui::Panel::top(Id::new(("scape_win_bar", w.id))).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(format!("🏠 {title}")).strong().color(pal().heading));
                        ui.label(RichText::new("a second view of the same model: edits, undo and ▶ Run are shared").small().weak());
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.button("✕ Close window").clicked() {
                                closed = true;
                            }
                            if ui.button("⤢ Fit").on_hover_text("Show the whole diagram (Space)").clicked() {
                                self.fit_pending = true;
                            }
                            if !self.path.is_empty() && ui.button("⬆ Up").on_hover_text("Show the level that holds this subsystem").clicked() {
                                let mut p = self.path.clone();
                                p.pop();
                                self.path = p;
                                self.sel = None;
                                self.multi.clear();
                                self.fit_pending = true;
                            }
                        });
                    });
                });
                egui::Panel::right(Id::new(("scape_win_props", w.id))).resizable(true).default_size(300.0).show(ui, |ui| {
                    egui::ScrollArea::vertical().id_salt(("scape_win_props_scroll", w.id)).show(ui, |ui| {
                        changed = self.properties(ui, shared);
                    });
                });
                egui::CentralPanel::default().show(ui, |ui| {
                    self.canvas(ui, shared, None);
                });
                // test hook MUJOCO_LAB_WIN_SHOT=<file.png>: this window's own screenshot after 150 frames
                if let Some(file) = std::env::var_os("MUJOCO_LAB_WIN_SHOT") {
                    w.frames += 1;
                    if w.frames == 150 && !super::has_size(ui.ctx(), ui.ctx().viewport_id()) {
                        w.frames -= 1; // wait until the window has a size
                    }
                    window_shot(ui, w.frames, std::path::Path::new(&file));
                }
            });
            self.in_window = false;
            self.swap_view(w);
            if changed {
                self.dirty = true;
            }
            if closed {
                close.push(k);
            }
        }
        for k in close.into_iter().rev() {
            wins.remove(k);
        }
        // a window opened while drawing (Open in new window from a window's menu) is kept too
        wins.append(&mut self.windows);
        self.windows = wins;
    }

    /// Float the 3-D preview in its own window (true) or dock it in the side panel again.
    pub fn set_view_float(&mut self, float: bool) {
        self.view_float = float;
        super::write_setting("view3d_float", serde_json::Value::from(float));
    }

    /// The floating 3-D view: its own OS window with the playback bar; closing it docks the view in
    /// the side panel again.
    fn view_window(&mut self, ctx: &egui::Context) {
        if !self.view_float {
            return;
        }
        let id = egui::ViewportId::from_hash_of("scape_view3d");
        let mut vb = egui::ViewportBuilder::default().with_title(format!("3-D view — {} — KinetusLab", self.model_name()))
            .with_inner_size([900.0, 680.0]).with_min_inner_size([360.0, 280.0]);
        if let Some(icon) = super::program_icon(super::Icon::KinetusLab) {
            vb = vb.with_icon(icon);
        }
        let mut dock = false;
        ctx.show_viewport_immediate(id, vb, |ui, _class| {
            super::taskbar::tag("3-D view — ", None, super::taskbar::ICON_MUJOCO_LAB);
            if ui.input(|i| i.viewport().close_requested()) {
                dock = true;
            }
            egui::Panel::top("view3d_float_bar").show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new(self.model_name()).strong().color(pal().heading));
                    ui.label(RichText::new("drag: turn · right-drag: pan · wheel: zoom").small().weak());
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.button("⇲ Dock in KinetusLab").on_hover_text("Show the 3-D view in KinetusLab's side panel again").clicked() {
                            dock = true;
                        }
                    });
                });
            });
            egui::CentralPanel::default().show(ui, |ui| {
                let h = ui.available_height();
                self.view.ui(ui, h, true);
            });
        });
        if dock {
            self.set_view_float(false);
        }
    }

    /// Float the Scopes in their own window (true) or dock them below the canvas.
    pub fn set_scopes_float(&mut self, float: bool) {
        self.scopes_float = float;
        self.show_scopes = float;
        super::write_setting("scopes_float", serde_json::Value::from(float));
        if !float && self.scopes_split {
            self.scopes_split = false;
            super::write_setting("scopes_split", serde_json::Value::from(false));
        }
    }

    /// Each Scope in a window of its own (true), or all in one Scopes window.
    pub fn set_scopes_split(&mut self, split: bool) {
        if !self.scopes_float {
            self.set_scopes_float(true);
        }
        self.scopes_split = split;
        self.show_scopes = true;
        self.scope_closed.clear();
        // the plots are new ones there: fit them, and the fixed y limits again
        self.scope_fresh = true;
        super::write_setting("scopes_split", serde_json::Value::from(split));
    }

    /// Whether the Scopes are in windows of their own now (before a run there is nothing to separate).
    pub fn scopes_are_split(&self) -> bool {
        self.scopes_float && self.scopes_split && !self.window_scopes().is_empty()
    }

    /// The Scopes that have a window of their own (open or closed): those of the result that are still in
    /// the model; while a run has no result (▶ Run until it arrives, or it failed) those of the model, so
    /// that no window closes and opens again at another place.
    fn window_scopes(&self) -> Vec<String> {
        if self.out.is_none() && !self.split_run {
            return vec![];
        }
        let nested = self.diagram.needs_flatten();
        let flat = nested.then(|| self.diagram.flatten().0);
        let scopes = flat.as_ref().unwrap_or(&self.diagram).blocks.iter().filter(|b| b.kind.btype() == BType::Scope);
        match &self.out {
            // (without subsystems a block keeps its id: renamed since the run, it keeps the window until the next)
            Some(o) => o.scopes.iter().filter(|s| scopes.clone().any(|b| b.name == s.name || !nested && b.id == s.block))
                .map(|s| s.name.clone()).collect(),
            None => scopes.map(|b| b.name.clone()).collect(),
        }
    }

    /// The names of the Scopes whose own windows are open.
    fn split_shown(&self) -> Vec<String> {
        self.window_scopes().into_iter().filter(|n| !self.scope_closed.contains(n)).collect()
    }

    /// Open every Scope's own window again (Scopes in the program row).
    pub fn show_all_scopes(&mut self) {
        self.scope_closed.clear();
        self.show_scopes = true;
    }

    /// Open Scope `name` (its own window comes to the front; the others stay as they are).
    fn open_scope(&mut self, name: &str) {
        if self.scopes_are_split() {
            if !self.show_scopes {
                self.scope_closed = self.window_scopes().into_iter().collect();
            }
            self.scope_closed.remove(name);
            self.scope_focus = Some(name.to_string());
        }
        self.show_scopes = true;
    }

    /// ✕ on Scope `name`'s own window.
    fn close_scope(&mut self, name: &str) {
        self.scope_closed.insert(name.to_string());
        if self.split_shown().is_empty() {
            // the next ▶ Run opens them all again, as it opens the one Scopes window
            self.show_scopes = false;
            self.scope_closed.clear();
        }
    }

    /// The name in the results of the Scope block `id` of the canvas shown (in a subsystem it has the
    /// subsystem's name in front).
    fn scope_name_of(&self, id: u32) -> Option<String> {
        let mut p = self.path.clone();
        p.push(id);
        let name = if self.diagram.needs_flatten() {
            let (flat, paths) = self.diagram.flatten();
            flat.blocks.iter().find(|b| paths.get(&b.id) == Some(&p)).map(|b| b.name.clone())
        } else {
            self.cur().block(id).map(|b| b.name.clone())
        }?;
        self.out.as_ref()?.scopes.iter().any(|s| s.name == name).then_some(name)
    }

    /// The Scopes in windows of their own: each has the run buttons and the zoom tools, and time, zoom
    /// and cursors are the same in all of them. `focus`: bring all to the front.
    pub fn scope_windows(&mut self, ctx: &egui::Context, focus: bool) {
        let one = self.scope_focus.take();
        let shot = std::env::var_os("MUJOCO_LAB_SCOPE_WIN_SHOT").map(std::path::PathBuf::from);
        self.scope_win_frames += u32::from(shot.is_some());
        let mut f = self.scope_frame();
        for name in self.split_shown() {
            let id = egui::ViewportId::from_hash_of(("scope_window", &name));
            let mut vb = egui::ViewportBuilder::default().with_title(format!("Scope: {name} — {} — KinetusLab", self.model_name()))
                .with_inner_size([880.0, 520.0]).with_min_inner_size([380.0, 280.0]);
            if let Some(icon) = super::program_icon(super::Icon::Scopes) {
                vb = vb.with_icon(icon);
            }
            if focus || one.as_deref() == Some(name.as_str()) {
                ctx.send_viewport_cmd_to(id, egui::ViewportCommand::Minimized(false));
                ctx.send_viewport_cmd_to(id, egui::ViewportCommand::Focus);
            }
            let mut closed = false;
            ctx.show_viewport_immediate(id, vb, |ui, _class| {
                super::taskbar::tag(&format!("Scope: {name} — "), Some("KinetusLab.Scopes"), super::taskbar::ICON_SCOPES);
                closed = ui.input(|i| i.viewport().close_requested());
                egui::CentralPanel::default().show(ui, |ui| self.scopes_ui_of(ui, Some(&name), &mut f));
                // test hook MUJOCO_LAB_SCOPE_WIN_SHOT=<folder>: each window's screenshot as <Scope>.png
                if let Some(d) = &shot {
                    window_shot(ui, self.scope_win_frames, &d.join(format!("{name}.png")));
                }
            });
            if closed {
                self.close_scope(&name);
            }
        }
        self.scope_frame_end(f);
    }

    /// The name shown in the Scope window's title.
    pub fn scope_title(&self) -> String {
        format!("Scopes — {} — KinetusLab", self.model_name())
    }

    /// Load template `i` of [`scape::templates`] (test hook and the New menu).
    pub fn load_template(&mut self, i: usize) {
        let mut t = scape::templates();
        if i < t.len() {
            self.template = i;
            let (n, d) = t.swap_remove(i);
            self.load(d);
            self.msg = Some((true, format!("New model from the template '{n}'")));
        }
    }

    /// Load example `i` of [`scape::examples`] (Examples menu; hook MUJOCO_LAB_EXAMPLE=<i>).
    pub fn load_example(&mut self, i: usize) {
        if self.guard(Pending::Example(i)) {
            return;
        }
        let mut t = scape::examples();
        if i < t.len() {
            let (n, d) = t.swap_remove(i);
            self.load(d);
            self.name = example_name(n);
            self.set_read_only(n);
            self.msg = Some((true, format!("Example '{n}': press ▶ Run")));
        }
    }

    /// Load lab `i` of [`scape::labs`] (Examples ▸ Virtual controls lab; hook MUJOCO_LAB_LAB=<i>).
    pub fn load_lab(&mut self, i: usize) {
        if self.guard(Pending::Lab(i)) {
            return;
        }
        let mut t = scape::labs();
        if i < t.len() {
            let (n, d) = t.swap_remove(i);
            self.load(d);
            self.name = example_name(n.split('·').nth(1).unwrap_or(n));
            self.set_read_only(n);
            self.msg = Some((true, format!("{n}: press ▶ Run")));
        }
    }

    /// Forget the run of the model that goes: a run in progress is stopped (an Arduino's outputs go
    /// off), and nothing of it is drawn or written in the model that comes.
    fn drop_run(&mut self) {
        if let Some(j) = self.job.take() {
            j.cancel.store(true, Ordering::Relaxed);
        }
        self.hw_live = false;
        self.hw_prev = None;
        self.board_go = None;
        self.julia = None;
        self.julia_sinks = None;
        self.julia_wait = false;
        self.run_in_julia = false;
        self.reveal = None;
        self.view.stop();
        self.out = None;
        self.ran = None;
        self.run_out = Some(None);
        self.prev_runs.clear();
        // another model's Scope of the same name opens as usual
        self.scope_closed.clear();
        self.split_run = false;
    }

    fn doc_ctx(&self) -> DocCtx {
        DocCtx { name: self.name.clone(), file: self.file.clone(), read_only: self.read_only.clone(), clean: self.clean.clone(),
                 load_notes: self.load_notes.clone(), code_open: self.code_open }
    }

    /// The windows about one block of the model that goes: Save to Library, the masks, Design K. (Ids start
    /// at 1 in every model, so they would change another block of the next one.)
    fn close_block_windows(&mut self) {
        self.tools.save = None;
        (self.mask_dialog, self.mask_orig, self.mask_edit) = (None, None, None);
        (self.lqr, self.design_msg) = (None, None);
    }

    /// Replace the diagram by another model's. The caller sets its name and file after this.
    fn load(&mut self, d: Diagram) {
        self.drop_run();
        self.close_block_windows();
        self.history.commit(&self.diagram);
        // an undo can come back to this model: with its own name and file, so that Ctrl+S never
        // writes it over the next one's file
        self.docs.insert(self.history.doc, self.doc_ctx());
        self.doc_seq += 1;
        self.history.doc = self.doc_seq;
        self.file = None;
        self.load_notes.clear();
        self.code_name = None;
        self.code_open = true;
        self.code_seen.clear();
        self.diagram = d;
        if let Some(c) = &mut self.clip {
            c.here = false;
        }
        self.path.clear();
        self.tabs.clear();
        self.views.clear();
        self.multi.clear();
        self.sel = None;
        self.drag = None;
        self.edits.clear();
        self.dirty = true;
        self.fit_pending = true;
        self.card_folded = false;
        self.read_only = None;
        self.clean_pending = true;
    }

    /// The work differs from the file it was opened from or saved to (or the example as opened):
    /// a "•" after its name, and a Save question before anything replaces it (WP58).
    pub fn modified(&self) -> bool {
        self.clean.as_ref().is_some_and(|(n, d)| *n != self.name || *d != self.diagram)
    }

    /// Ask Save / Don't save / Cancel before `p` replaces modified work: true when asked (the
    /// action waits for the answer).
    fn guard(&mut self, p: Pending) -> bool {
        if std::mem::take(&mut self.ask_bypass) || !self.modified() || std::env::var_os("MUJOCO_LAB_SCREENSHOT").is_some() {
            return false;
        }
        self.ask = Some(p);
        true
    }

    /// Ask before a quit (✕ or File ▸ Quit); true when asked.
    pub fn guard_quit(&mut self) -> bool {
        self.guard(Pending::Quit)
    }

    fn run_pending(&mut self, p: Pending, shared: &mut Shared) {
        self.ask_bypass = true;
        match p {
            Pending::Open => self.open_file(shared),
            Pending::Example(i) => self.load_example(i),
            Pending::Lab(i) => self.load_lab(i),
            Pending::Gallery(k) => self.open_gallery_item(k),
            Pending::Blank => self.new_blank(),
            Pending::ToolExample(p) => self.open_tool_example(&p),
            Pending::Saved(p, copy) => {
                self.open_saved(&p, copy);
            }
            Pending::Quit => self.quit_now = true,
        }
        self.ask_bypass = false;
    }

    /// The Save changes? question (as Simulink's): Save (in place, or Save as for a new model or an
    /// example), Don't save, Cancel.
    fn ask_ui(&mut self, ctx: &egui::Context, shared: &mut Shared) {
        let Some(p) = self.ask.clone() else { return };
        let mut answer = None;
        egui::Modal::new(Id::new("ask_save")).show(ctx, |ui| {
            ui.set_max_width(440.0);
            ui.label(egui::RichText::new(format!("Save changes to '{}'?", self.name)).strong().size(16.0));
            ui.add_space(4.0);
            ui.label(match p {
                Pending::Quit => "KinetusLab is closing: changes that are not saved are lost.",
                _ => "The model you open next replaces this one: changes that are not saved are lost.",
            });
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                let save = egui::Button::new(egui::RichText::new("💾 Save").strong().color(super::theme::on_fill(pal().ok))).fill(pal().ok);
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
        match answer {
            Some(1) => {
                self.ask = None;
                if self.save_in_place(shared) {
                    self.run_pending(p, shared);
                }
            }
            Some(2) => {
                self.ask = None;
                self.run_pending(p, shared);
            }
            Some(_) => self.ask = None,
            None => {}
        }
    }

    /// WP58 (U4): write the model to `dir\<name>.kinetus` (the autosave folder, never the user's
    /// own file).
    /// Never over the files in `keep` (autosaves not recovered yet).
    pub fn autosave(&self, dir: &std::path::Path, keep: &[std::path::PathBuf]) -> std::io::Result<std::path::PathBuf> {
        std::fs::create_dir_all(dir)?;
        let name = if builder::valid_name(&self.name) { self.name.clone() } else { "model".into() };
        let p = (1..).map(|k| dir.join(if k == 1 { format!("{name}{}", scape::FILE_SUFFIX) } else { format!("{name}_{k}{}", scape::FILE_SUFFIX) }))
            .find(|p| !keep.contains(p)).unwrap();
        scape::save_file(&p, &name, &self.diagram)?;
        Ok(p)
    }

    /// Open an autosaved model after an unclean exit: it counts as modified and has no file yet, so
    /// Ctrl+S asks where to save it.
    /// False when the file cannot be read (nothing is replaced then).
    pub fn recover(&mut self, path: &std::path::Path) -> bool {
        self.open_path(path);
        if self.open_error.is_some() {
            return false;
        }
        self.file = None;
        self.clean_pending = false;
        self.clean = Some((String::new(), self.diagram.clone()));
        self.msg = Some((true, format!("Recovered '{}' from the autosave: 💾 Save it to keep it", self.name)));
        true
    }

    /// Why the last Open failed.
    pub fn open_error(&self) -> Option<&str> {
        self.open_error.as_deref()
    }

    /// Ctrl+S: save over the model's own file, or ask where (a new model, an example). True when saved.
    pub fn save_in_place(&mut self, shared: &mut Shared) -> bool {
        match self.file.clone().filter(|_| self.read_only.is_none()) {
            Some(f) => {
                // a .scape.json from an earlier version becomes .kinetus; never over another file unasked
                let to = scape::save_path(&f);
                if to != f && to.exists() {
                    self.save_file(shared);
                } else {
                    shared.status = self.save_to(&to);
                }
            }
            None => self.save_file(shared),
        }
        !self.modified()
    }

    /// Open a built-in model read-only (examples and labs): values and ▶ Run work, its blocks,
    /// places and wires stay as they are until it is saved as the user's own file.
    fn set_read_only(&mut self, name: &str) {
        self.read_only = Some((name.to_string(), self.diagram.clone()));
    }

    /// The diagram is a read-only example or lab (and still has its structure: an undo back to the
    /// model before it is not locked).
    fn locked(&self) -> bool {
        self.read_only.as_ref().is_some_and(|(_, d)| scape::same_structure(&self.diagram, d))
    }

    /// Take back an edit of a read-only example's blocks, places or wires (values stay as they were
    /// before the edit) and say how to make it editable.
    fn refuse_edit(&mut self) -> String {
        self.diagram = self.history.base().clone();
        self.multi.retain(|id| self.diagram.at_path(&self.path).is_some_and(|d| d.block(*id).is_some()));
        if let Some(Sel::Block(id)) = self.sel {
            if self.diagram.at_path(&self.path).is_none_or(|d| d.block(id).is_none()) {
                self.sel = None;
            }
        }
        if matches!(self.sel, Some(Sel::Wire(_))) {
            self.sel = None;
        }
        self.dirty = true;
        let m = "🔒 This example is read-only: change values and ▶ Run as you like; to add, move, wire or delete \
                 blocks, 💾 Save as… your own copy first".to_string();
        self.msg = Some((false, m.clone()));
        m
    }

    /// The strip above a read-only example's canvas: what is allowed and 💾 Save as….
    fn read_only_bar(&mut self, ui: &mut Ui, shared: &mut Shared) {
        let name = self.read_only.as_ref().map(|(n, _)| n.clone()).unwrap_or_default();
        let mut save = false;
        // red and bold, so a student sees it before trying to drag a block (user note 2026-12-18)
        let red = pal().bad;
        egui::Frame::new().fill(red.gamma_multiply(0.16)).stroke(egui::Stroke::new(2.0, red))
            .corner_radius(4.0).inner_margin(egui::Margin::symmetric(10, 5)).show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("🔒 READ-ONLY EXAMPLE").strong().size(15.0).color(red)).on_hover_text(format!("{name}: a built-in \
                        example or lab. Its values (gains, times, the model settings) can be changed and run; its blocks, \
                        places and wires stay as shipped, so the next student finds it unchanged."));
                    ui.label(RichText::new("Change values and ▶ Run freely. To add, move, wire or delete blocks, save \
                        your own copy.").strong());
                    let b = egui::Button::new(RichText::new("💾 Save as…").strong().color(super::theme::on_fill(red))).fill(red);
                    if ui.add(b).on_hover_text("Save this model as your own file; then every edit is allowed")
                        .clicked() {
                        save = true;
                    }
                });
            });
        ui.add_space(2.0);
        if save {
            self.save_file(shared);
        }
    }

    /// Hand the last finished run to the Analysis window.
    fn hand_over_run(&mut self, by: super::last_run::By) {
        let run = self.out.as_ref().zip(self.ran.as_ref())
            .and_then(|(o, d)| super::last_run::LastRun::new(&self.cur_label, o, d, by));
        self.run_out = Some(run.map(std::sync::Arc::new));
    }

    /// Offer the current model to the main window ("⚙ Model Builder (live)") when it builds, with
    /// its controller (for Julia) and timing. Returns true when the model changed.
    pub fn publish(&mut self, reg: &mut Registry) -> bool {
        if self.dirty {
            self.rebuild();
        }
        if let Some(r) = self.run_out.take() {
            reg.last_run = r;
            reg.last_run_no += 1;
        }
        let Some(x) = &self.xml else { return false };
        let name = if builder::valid_name(&self.name) { self.name.as_str() } else { "model" };
        reg.live_controller = self.jl_ctrl.clone();
        reg.live_timing = Some((self.diagram.stop_time, self.diagram.timestep));
        reg.live_signals = self.diagram.signal_block_names();
        reg.live_input_notes = self.diagram.input_notes();
        if reg.live_diagram.as_ref() != Some(&self.diagram) {
            reg.live_diagram = Some(self.diagram.clone());
            reg.live_diagram_version += 1;
        }
        reg.set_live(name, x)
    }

    /// The model's name as published (a valid name, or "model").
    pub fn model_name(&self) -> &str {
        if builder::valid_name(&self.name) { &self.name } else { "model" }
    }

    /// File ▸ Export as Julia code…: the model as a Julia program that runs without the app, in a
    /// folder `<name>_julia` inside the folder chosen, then opened in Julia Editor:
    /// the MJCF, the controller (the signal blocks) and a script that simulates and plots the Scopes.
    fn export_julia(&mut self, shared: &mut Shared) {
        let Some(base) = rfd::FileDialog::new().set_title("Folder for the Julia code (a subfolder is made in it)")
            .set_directory(super::tab_julia::script_folder()).pick_folder() else { return };
        shared.status = self.export_julia_to(&base, true);
    }

    /// Export as Julia code into `<base>/<name>_julia` (also the hook MUJOCO_LAB_EXPORT_JULIA); `open`:
    /// open the script in Julia Editor. Returns the status line.
    pub fn export_julia_to(&mut self, base: &std::path::Path, open: bool) -> String {
        let name = super::sanitize(self.model_name()).to_lowercase();
        let project = crate::julia::JuliaConfig::detect().project;
        let project = (!project.is_empty()).then_some(project.as_str());
        let dir = base.join(format!("{name}_julia"));
        let main = dir.join(format!("{name}.jl"));
        match scape::julia_program(&self.diagram, &name, project) {
            Err(e) => format!("Could not export the model as Julia code: {e}"),
            Ok(p) => {
                // the folder is a Julia environment: the versions it was made with (Dyad gap 4)
                let env = project.and_then(|pr| scape::julia_env(std::path::Path::new(pr)));
                match std::fs::create_dir_all(&dir)
                    .and_then(|_| std::fs::write(dir.join(format!("{name}.xml")), &p.xml))
                    .and_then(|_| std::fs::write(dir.join(format!("{name}_controller.jl")), &p.controller))
                    .and_then(|_| self.export_code(&p, &dir))
                    .and_then(|_| std::fs::write(&main, &p.script))
                    .and_then(|_| match &env {
                        Some(env) => scape::write_julia_env(env, &dir, crate::julia::mujoco_lib().as_deref()),
                        None => Ok(()),
                    }) {
                    Err(e) => format!("Could not write {}: {e}", dir.display()),
                    Ok(()) => format!("Wrote {name}.jl, {name}.xml, {name}_controller.jl{} in {}{}",
                                      if env.is_some() { ", its Project.toml/Manifest.toml and a copy of KinetusLab.jl (it runs on any PC)" } else { "" }, dir.display(),
                                      if open { format!(" · {}", super::tab_julia::ide_open(&main)) } else { String::new() }),
                }
            }
        }
    }

    /// The code of the Julia Function blocks beside the exported controller, which includes it (the
    /// template for a block whose code was never written).
    fn export_code(&self, p: &scape::JuliaProgram, dir: &std::path::Path) -> std::io::Result<()> {
        let from = super::tab_julia::script_folder();
        for (block, n_in, n_out, file) in &p.code {
            let src = from.join(scape::julia_fcn_file(self.model_name(), block));
            if src.is_file() {
                std::fs::copy(&src, dir.join(file))?;
            } else {
                std::fs::write(dir.join(file), scape::julia_fcn_template(self.model_name(), block, *n_in, *n_out))?;
            }
        }
        Ok(())
    }

    /// The kept runs and the current one as one CSV text (F194).
    fn all_runs_csv(&self) -> String {
        let Some(out) = &self.out else { return String::new() };
        let mut meta = scape::scope_meta(out, self.model_name(), self.ran.as_ref(), None);
        meta.label = None;
        meta.columns = Some("run (the run's label), t [s], then each Scope's signals in port order (empty where a run \
                             lacks one)".into());
        let mut head = meta.header();
        let mut runs = vec![];
        for pr in &self.prev_runs {
            let sha = pr.meta.diagram.as_deref().map(|d| crate::export::sha1_hex(d.as_bytes())).unwrap_or_default();
            head += &format!("# run: {} (diagram sha1 {sha}, model sha1 {})\n", pr.label, crate::export::sha1_hex(pr.meta.xml.as_bytes()));
            runs.push((pr.label.clone(), scape::scope_cols(&pr.t, &pr.scopes)));
        }
        let sha = meta.diagram.as_deref().map(|d| crate::export::sha1_hex(d.as_bytes())).unwrap_or_default();
        head += &format!("# run: {} (diagram sha1 {sha}, model sha1 {})\n", self.cur_label, crate::export::sha1_hex(out.xml.as_bytes()));
        runs.push((self.cur_label.clone(), scape::scope_csv(out)));
        crate::export::csv_runs_text(Some(&head), &runs)
    }

    fn rebuild(&mut self) {
        self.dirty = false;
        if self.open_failed.as_ref().is_some_and(|d| *d != self.diagram) {
            self.open_failed = None;
        }
        let name = if builder::valid_name(&self.name) { self.name.clone() } else { "model".into() };
        self.jl_ctrl = self.diagram.julia_controller(&name).ok();
        // the signal blocks' problems (algebraic loop, unconnected inputs) are listed even when the
        // mechanics do not build (F117)
        let sig = self.diagram.signal_issues();
        match self.diagram.physics(&name) {
            Ok(ph) => {
                self.issues = sig;
                // (a subsystem's open port can feed signal blocks and the mechanics: once)
                self.issues.extend(ph.warnings.iter().filter(|w| !self.issues.iter().any(|i| i.msg == w.msg)).cloned().collect::<Vec<_>>());
                self.loops = if self.diagram.needs_flatten() { vec![] } else {
                    ph.loops.iter().filter_map(|id| self.diagram.block(*id)).map(|b| b.name.clone()).collect()
                };
                // same mechanism (e.g. only a block moved or a gain changed): keep the 3-D replay
                let same = self.xml.as_deref() == Some(ph.xml.as_str()) && self.plant.is_some();
                match if same { Err(String::new()) } else { Plant::new(&ph.xml, &format!("scape:{name}"), None, None, None) } {
                    Err(e) if e.is_empty() => {}
                    Ok(p) => {
                        let p = Arc::new(p);
                        self.view.set_plant(&p);
                        self.plant = Some(p);
                        self.xml = Some(ph.xml);
                    }
                    Err(e) => {
                        self.issues.push(Issue { block: None, msg: format!("MuJoCo could not compile the model: {e}"), error: true, blocks: vec![], path: vec![] });
                        self.xml = None;
                    }
                }
            }
            Err(e) => {
                self.issues = sig;
                self.issues.extend(e);
                self.xml = None;
            }
        }
        // F172: a time step that is coarse for the model's fastest mode
        if let (Some(p), true) = (&self.plant, self.xml.is_some()) {
            if let Some(w) = self.diagram.coarse_step(p) {
                self.issues.push(Issue { block: None, msg: w, error: false, blocks: vec![], path: vec![] });
            }
        }
        self.push_load_notes();
    }

    /// The corrections made on Open, as warnings at the end of the issue list.
    fn push_load_notes(&mut self) {
        for n in &self.load_notes {
            self.issues.push(Issue { block: None, msg: format!("on opening the file: {n}"), error: false, blocks: vec![], path: vec![] });
        }
        if let Some(e) = &self.open_error {
            self.issues.push(Issue { block: None, msg: e.clone(), error: false, blocks: vec![], path: vec![] });
        }
        // F284: an expression error names the model too ("cruise/Controller: Gain k = …")
        let name = self.model_name().to_string();
        for i in self.issues.iter_mut().filter(|i| !i.path.is_empty() && !i.msg.starts_with(&format!("{name}/"))) {
            i.msg = format!("{name}/{}", i.msg);
        }
    }

    /// Start the simulation on a worker thread; [`poll_job`](Self::poll_job) picks up the result.
    /// N5: ▶ Run always starts again: a run in progress is cancelled, the Scopes are cleared (unless
    /// "Keep previous runs" is on: then the last run is kept, drawn thinner) and the 3-D view goes back to
    /// the start.
    fn run(&mut self, ctx: &egui::Context) {
        self.split_run = true;
        // N2: Julia Function blocks run in Julia: the app runs the model in Julia Editor, the diagram follows
        if self.has_julia_fcn() {
            if self.dirty {
                self.rebuild();
            }
            // the old plots go now, not when Julia's first samples come (that can take seconds)
            self.out = None;
            self.reveal = None;
            self.scope_fresh = true;
            self.julia_wait = true;
            self.julia_sinks = None;
            self.run_in_julia = true;
            return;
        }
        if let Some(j) = self.job.take() {
            j.cancel.store(true, Ordering::Relaxed);
            if j.live.is_some() {
                // what is drawn is the run just cancelled: the finished run before it is the one to keep
                self.out = self.hw_prev.take();
                self.hw_live = false;
            }
        }
        self.julia_sinks = None;
        if !self.keep_runs {
            self.out = None;
        }
        self.reveal = None;
        self.scope_fresh = true;
        self.julia_wait = false;
        self.view.rewind();
        if self.dirty {
            self.rebuild();
        }
        let name = if builder::valid_name(&self.name) { self.name.clone() } else { "model".into() };
        let (cancel, progress) = (Arc::new(AtomicBool::new(false)), Arc::new(AtomicU32::new(0)));
        let (tx, rx) = mpsc::channel();
        // Arduino blocks: the run reads and writes the board in real time, and is drawn as it runs
        let hw = self.diagram.has_arduino();
        let live = hw.then(|| Arc::new(std::sync::Mutex::new(scape::Live::default())));
        let live_names = if hw && self.diagram.needs_flatten() { self.diagram.flat_names().1 } else { HashMap::new() };
        let live_paths = if hw && self.diagram.needs_flatten() { self.diagram.flatten().1 } else { HashMap::new() };
        if hw {
            self.hw_prev = self.out.take();
        }
        let (d, n, c, pr, ctx, lv) = (self.diagram.clone(), name.clone(), cancel.clone(), progress.clone(), ctx.clone(), live.clone());
        std::thread::spawn(move || {
            let res = match lv {
                Some(lv) => run_on_board(&d, &n, &c, &pr, lv),
                None => d.simulate_with(&n, &c, &pr),
            };
            let _ = tx.send(res);
            ctx.request_repaint();
        });
        self.view.stop();
        self.msg = Some((true, if hw {
            let port = &self.diagram.arduino.port;
            format!("Connecting to the Arduino on {}…", if port.is_empty() { "the first port that answers" } else { port })
        } else {
            format!("Simulating '{name}'…")
        }));
        self.job = Some(Job { cancel, progress, rx, t0: Instant::now(), name, ran: normalized(&self.diagram), live, live_names, live_paths });
    }

    /// ■ Stop: end the running simulation (the result so far is kept) and the 3-D replay.
    fn stop(&mut self) {
        if let Some(j) = &self.job {
            j.cancel.store(true, Ordering::Relaxed);
        }
        self.reveal = None;
        self.view.stop();
    }

    fn running(&self) -> bool {
        self.job.is_some()
    }

    fn poll_job(&mut self, shared: &mut Shared, ctx: &egui::Context) {
        let Some(job) = &self.job else { return };
        // a run with Arduino blocks: draw it so far
        if let Some(lv) = &job.live {
            let snap = lv.lock().ok().filter(|l| l.started)
                .map(|l| (l.t.clone(), l.scopes.clone(), l.qpos.clone(), l.sinks.clone()));
            if let Some((t, mut scopes, qpos, mut sinks)) = snap {
                for sk in sinks.iter_mut() {
                    if let Some(p) = job.live_paths.get(&sk.block) {
                        sk.path = p.clone();
                    }
                }
                for tr in scopes.iter_mut().flat_map(|s| s.traces.iter_mut()) {
                    if let Some(n) = job.live_names.get(&tr.0) {
                        tr.0 = n.clone();
                    }
                }
                let nq = self.plant.as_ref().map(|p| p.nq()).unwrap_or(0);
                if nq > 0 && qpos.len() == nq {
                    self.view.show_qpos(&qpos);
                }
                let now = t.last().copied().unwrap_or(0.0);
                self.out = Some(scape::SimOut { t, scopes, nq, sinks, ..Default::default() });
                self.hw_live = true;
                self.msg = Some((true, format!("Running '{}' on the Arduino: t = {now:.1} s of {} s. ■ Stop ends it and switches \
                                                the outputs off", job.name, crate::core::fmt(self.diagram.stop_time))));
            }
        }
        let res = match job.rx.try_recv() {
            Ok(r) => r,
            Err(mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(std::time::Duration::from_millis(50));
                return;
            }
            Err(mpsc::TryRecvError::Disconnected) => Err(vec![Issue { block: None, msg: "the simulation thread failed".into(), error: true, blocks: vec![], path: vec![] }]),
        };
        let job = self.job.take().unwrap();
        let (name, t0) = (job.name, job.t0);
        let was_hw = job.live.is_some();
        if was_hw {
            // the live drawing goes: the finished run replaces it (and the run before is kept as before)
            self.hw_live = false;
            self.out = self.hw_prev.take();
            // the board failed the run: see what became of it
            let failed = match &res { Ok(o) => &o.warnings, Err(e) => e };
            self.board_ask |= failed.iter().any(|i| i.error && i.msg.starts_with("Arduino: "));
        }
        match res {
            Ok(out) => {
                self.reveal_view = false;
                if let Some(p) = &self.plant {
                    if p.nq() == out.nq {
                        self.view.set_trajectory(out.t.clone(), out.qpos.clone(), true);
                        // only a model with moving parts has a replay to follow (a control-only model
                        // has nq = 0: the Scopes keep their own clock)
                        self.reveal_view = out.nq > 0 && !out.t.is_empty();
                    }
                }
                // the run's warnings include the build's (mask, step size); the load notes stay too
                self.issues = out.warnings.clone();
                self.push_load_notes();
                let stop_msg = self.issues.iter().find(|i| i.msg.starts_with("the simulation became unstable")
                                                         || i.msg.starts_with("MuJoCo ignored the control")).map(|i| i.msg.clone());
                if out.unstable_at.is_some() {
                    self.issues.retain(|i| !i.msg.starts_with("the simulation became unstable") && !i.msg.starts_with("MuJoCo ignored the control"));
                }
                let ms = t0.elapsed().as_secs_f64() * 1e3;
                let simulated = out.t.last().copied().unwrap_or(0.0);
                shared.status = match (out.unstable_at, out.stopped_at) {
                    (Some(t), _) => match &stop_msg {
                        Some(m) => format!("'{name}': {m}. The result up to there is shown."),
                        None => format!("'{name}' became unstable at t = {t:.3} s: the result up to there is shown. Check the signs in the loop first, then try smaller gains or a smaller time step"),
                    },
                    (None, Some(t)) if out.stopped_by.is_some() => format!("'{name}' stopped at t = {t:.2} s by {}",
                                                                            out.stopped_by.as_deref().unwrap_or_default()),
                    (None, Some(t)) => format!("Stopped '{name}' at t = {t:.2} s (after {ms:.0} ms); the result so far is shown"),
                    // the methods are in the status bar's ⓘ tooltip (F106)
                    (None, None) => format!("Simulated {} of '{name}' in {ms:.0} ms (h = {}, mechanics {}) ⓘ",
                                            super::common::fmt_time(simulated), super::common::fmt_time(self.diagram.timestep),
                                            self.diagram.integrator.mjcf()),
                };
                if let Some(note) = &out.hw_note {
                    shared.status = match (out.unstable_at, out.stopped_at) {
                        (None, None) => format!("Ran {} of '{name}' in real time · {note}", super::common::fmt_time(simulated)),
                        _ => format!("{} · {note}", shared.status),
                    };
                }
                // To File and To Workspace blocks (as Simulink's, after the run)
                let mut sinks_ok = true;
                for (ok, line) in self.write_sinks(&out) {
                    sinks_ok &= ok;
                    shared.status = format!("{} · {line}", shared.status);
                    if !ok {
                        self.issues.push(Issue { block: None, msg: line, error: false, blocks: vec![], path: vec![] });
                    }
                }
                self.msg = Some((sinks_ok && out.unstable_at.is_none() && !out.warnings.iter().any(|w| w.error), shared.status.clone()));
                if self.scopes_float && !out.scopes.is_empty() {
                    self.show_scopes = true;
                }
                self.run_no += 1;
                // name the run by what changed since the last one (F102)
                let changes = self.ran.as_ref().map(|old| scape::field_diff(old, &job.ran)).unwrap_or_default();
                let old_label = std::mem::replace(&mut self.cur_label, scape::run_label(self.run_no, &changes));
                match self.out.take() {
                    Some(old) if self.keep_runs && self.julia.is_none() && !old.t.is_empty() && !old.scopes.is_empty() => {
                        let meta = scape::scope_meta(&old, self.model_name(), self.ran.as_ref(), Some(&old_label));
                        self.prev_runs.push(PrevRun { label: old_label, t: old.t, scopes: old.scopes, meta, hidden: false });
                        if self.prev_runs.len() > 8 {
                            self.prev_runs.remove(0);
                        }
                    }
                    _ => {}
                }
                if !self.keep_runs {
                    self.prev_runs.clear();
                }
                self.out = Some(out);
                self.ran = Some(job.ran);
                self.hand_over_run(if was_hw { super::last_run::By::Arduino } else { super::last_run::By::KinetusLab });
                // the Scopes draw the run as the 3-D view replays it, in step (1× real time, or ⏩ 10×)
                // (a run on the Arduino was drawn as it ran: no replay of the Scopes)
                self.reveal = if was_hw { None } else { Some(Instant::now()) };
                self.reveal_t0 = 0.0;
                self.reveal_last = 0.0;
                if let Some(spec) = self.overlay_hook.take() {
                    self.hook_overlay(&spec);
                }
            }
            Err(e) => {
                // the problems are listed right below: say so once instead of repeating the first one
                let n = e.len();
                self.msg = Some((false, if n == 1 { format!("Cannot run '{name}': the problem is listed below.") }
                                        else { format!("Cannot run '{name}': {n} problems are listed below.") }));
                self.issues = e;
                self.push_load_notes();
                shared.status = format!("Cannot run: {}", self.issues.first().map(|i| i.msg.as_str()).unwrap_or("?"));
            }
        }
    }

    // ------------------------------------------------------------------------------
    // files
    // ------------------------------------------------------------------------------

    pub fn save_file(&mut self, shared: &mut Shared) {
        let name = if builder::valid_name(&self.name) { self.name.clone() } else { "model".into() };
        let mut dlg = rfd::FileDialog::new().set_title("Save model")
            .add_filter("KinetusLab model", &["kinetus"]).set_file_name(format!("{name}{}", scape::FILE_SUFFIX));
        if let Some(dir) = self.file.as_ref().and_then(|f| f.parent()) {
            dlg = dlg.set_directory(dir);
        }
        let Some(path) = dlg.save_file() else { return };
        shared.status = self.save_to(&path);
    }

    /// Save the model to `path` (also the hook MUJOCO_LAB_SAVE). Returns the status line.
    pub fn save_to(&mut self, path: &std::path::Path) -> String {
        // a copy under another file name is a model of its own: its Julia Function code too
        let code = self.has_julia_fcn();
        let mut note = if code { self.sync_code(false) } else { None };
        let old_name = self.name.clone();
        let over = self.file.as_deref() != Some(path) && code;
        if over {
            let stem = path.file_name().and_then(|s| s.to_str()).unwrap_or("").trim_end_matches(scape::FILE_SUFFIX);
            if builder::valid_name(stem) {
                self.name = stem.to_string();
            }
        }
        // the name of another model file, whose code this one would share: a name of its own
        let asked = self.model_name().to_string();
        let mut named = None;
        if code {
            let n = super::code_names::saving(path, &asked, &old_name);
            if n.name != asked {
                self.name = n.name.clone();
                named = Some(name_note(&n, &asked));
                if !over && n.from == n.name {
                    self.code_seen.clear();
                }
            }
        }
        let name = self.model_name().to_string();
        let path = path.to_path_buf();
        self.msg = Some(match scape::save_file(&path, &name, &self.diagram) {
            Ok(()) => {
                let m = format!("Saved {}{}", short(&path), named.as_ref().map_or(String::new(), |n| format!(". {n}")));
                super::code_names::saved(&path, &name, code);
                self.code_open = !code;
                self.file = Some(path);
                self.read_only = None;
                self.clean = Some((self.name.clone(), self.diagram.clone()));
                self.clean_pending = false;
                if over || named.is_some() {
                    note = self.sync_code(over).or(note);
                }
                (note.is_none(), note.map_or(m.clone(), |n| format!("{m}. {n}")))
            }
            Err(e) => {
                self.name = old_name;
                (false, format!("Could not save {}: {e}", short(&path)))
            }
        });
        self.msg.as_ref().unwrap().1.clone()
    }

    pub fn open_file(&mut self, shared: &mut Shared) {
        if self.guard(Pending::Open) {
            return;
        }
        let mut dlg = rfd::FileDialog::new().set_title("Open model")
            .add_filter("KinetusLab model (.kinetus, or .json from earlier versions)", &["kinetus", "json"]);
        if let Some(dir) = self.file.as_ref().and_then(|f| f.parent()) {
            dlg = dlg.set_directory(dir);
        }
        if let Some(path) = dlg.pick_file() {
            self.open_path(&path);
            shared.status = self.msg.as_ref().unwrap().1.clone();
        }
    }

    /// File ▸ Open in new window…: a second model beside this one, in a KinetusLab window of its own;
    /// blocks copied in one paste in the other.
    fn open_file_window(&mut self, shared: &mut Shared) {
        let mut dlg = rfd::FileDialog::new().set_title("Open model in a new window")
            .add_filter("KinetusLab model (.kinetus, or .json from earlier versions)", &["kinetus", "json"]);
        if let Some(dir) = self.file.as_ref().and_then(|f| f.parent()) {
            dlg = dlg.set_directory(dir);
        }
        let Some(path) = dlg.pick_file() else { return };
        let same = |a: &std::path::Path, b: &std::path::Path| a.canonicalize().ok().is_some_and(|a| b.canonicalize().ok() == Some(a));
        shared.status = if self.file.as_ref().is_some_and(|f| same(f, &path)) {
            format!("{} is already open in this window (⧉ New window above the canvas shows it twice)", short(&path))
        } else {
            match super::open_kinetuslab(&[path.as_os_str()]) {
                Ok(()) => format!("Opening {} in a new window  ·  Ctrl+C in one window, Ctrl+V in the other  ·  Windows key + ← / → puts them side by side", short(&path)),
                Err(e) => format!("Could not open a new window: {e}"),
            }
        };
    }

    /// File ▸ New model in new window.
    fn new_model_window(&mut self, shared: &mut Shared) {
        shared.status = match super::open_kinetuslab(&["--new".as_ref()]) {
            Ok(()) => "Opening a new window  ·  Ctrl+C in one window, Ctrl+V in the other  ·  Windows key + ← / → puts them side by side".into(),
            Err(e) => format!("Could not open a new window: {e}"),
        };
    }

    /// Open a `.kinetus` (or older `.scape.json`) model or convert a `.design.json` design (also the MUJOCO_LAB_DESIGN hook).
    pub fn open_path(&mut self, path: &std::path::Path) {
        let stem = path.file_name().and_then(|s| s.to_str()).unwrap_or("model").to_string();
        let res = std::fs::read_to_string(path).map_err(|e| e.to_string()).and_then(|t| scape::from_json_notes(&t, &stem));
        self.msg = Some(match res {
            Ok((name, mut d, notes)) => {
                // F251: the stored field values follow their expressions (model parameters, masks);
                // which ones changed is listed with the issues, not as a correction
                let (_, changes) = d.apply_params_noted();
                self.load(d);
                self.name = name;
                self.load_notes = notes.clone();
                if !changes.is_empty() {
                    self.load_notes.push(format!("the model parameters set {}", changes.join("; ")));
                }
                self.open_failed = None;
                self.open_error = None;
                self.file = Some(path.to_path_buf());
                let conv = if path.to_string_lossy().ends_with(".design.json") { " (converted from a System Builder design)" } else { "" };
                if notes.is_empty() {
                    (true, format!("Opened {}{conv}", short(path)))
                } else {
                    (false, format!("Opened {}{conv}, corrected: {}", short(path), notes.join("; ")))
                }
            }
            Err(e) => {
                self.open_failed = Some(self.diagram.clone());
                self.open_error = Some(format!("could not open {}: {e}", short(path)));
                (false, format!("Could not open {}: {e}", short(path)))
            }
        });
    }

    fn undo(&mut self) {
        let doc = self.history.doc;
        if let Some(d) = self.history.undo(&self.diagram) {
            self.back_to_doc(doc);
            self.restore(d);
        }
    }

    fn redo(&mut self) {
        let doc = self.history.doc;
        if let Some(d) = self.history.redo(&self.diagram) {
            self.back_to_doc(doc);
            self.restore(d);
        }
    }

    /// An undo or redo went from model `from` to another one opened before or after it: that one's
    /// name, file and saved state come back with it.
    fn back_to_doc(&mut self, from: u32) {
        let to = self.history.doc;
        if to == from {
            return;
        }
        self.close_block_windows();
        self.docs.insert(from, self.doc_ctx());
        let Some(c) = self.docs.remove(&to) else { return };
        self.drop_run();
        (self.name, self.file, self.read_only, self.clean, self.load_notes, self.code_open) =
            (c.name, c.file, c.read_only, c.clean, c.load_notes, c.code_open);
        self.clean_pending = false;
        self.code_seen.clear();
        self.code_name = None;
        self.path.clear();
        self.tabs.clear();
        self.views.clear();
        self.sel = None;
        self.multi.clear();
        self.fit_pending = true;
        self.msg = Some((true, match &self.file {
            Some(p) => format!("Back to '{}' ({})", self.name, short(p)),
            None => format!("Back to '{}'", self.name),
        }));
    }

    fn restore(&mut self, d: Diagram) {
        self.diagram = d;
        self.diagram.apply_params();
        self.check_tabs();
        if let Some(Sel::Block(id)) = self.sel {
            if self.cur().block(id).is_none() {
                self.sel = None;
            }
        }
        if matches!(self.sel, Some(Sel::Wire(_))) {
            self.sel = None;
        }
        self.edits.clear();
        self.code_name = None;
        self.dirty = true;
    }

    fn delete_selected(&mut self) {
        if self.multi.len() > 1 {
            for id in std::mem::take(&mut self.multi) {
                self.cur_mut().remove(id);
            }
            self.sel = None;
            self.dirty = true;
            return;
        }
        self.multi.clear();
        match self.sel.take() {
            Some(Sel::Block(id)) => {
                self.cur_mut().remove(id);
                self.dirty = true;
            }
            Some(Sel::Wire(i)) if i < self.cur().wires.len() => {
                self.cur_mut().wires.remove(i);
                self.dirty = true;
            }
            _ => {}
        }
    }

    // ------------------------------------------------------------------------------
    // canvas geometry
    // ------------------------------------------------------------------------------

    fn to_screen(&self, rect: Rect, p: [f32; 2]) -> Pos2 {
        rect.min + self.pan + vec2(p[0], p[1]) * self.zoom
    }

    fn to_canvas(&self, rect: Rect, s: Pos2) -> Vec2 {
        (s - rect.min - self.pan) / self.zoom
    }

    fn block_rect(&self, rect: Rect, b: &Block) -> Rect {
        Rect::from_min_size(self.to_screen(rect, b.pos), vec2(b.width(), b.height()) * self.zoom)
    }

    /// Screen position of each port of `b` (see `wire_route::ports`).
    fn ports_at(&self, rect: Rect, b: &Block) -> Vec<(scape::Port, Pos2)> {
        wire_route::ports(b).into_iter().map(|(p, q)| (p, self.to_screen(rect, q))).collect()
    }

    fn port_pos(&self, rect: Rect, r: &PortRef) -> Option<(Pos2, bool)> {
        let b = self.cur().block(r.block)?;
        self.ports_at(rect, b).into_iter().find(|(p, _)| p.name == r.port).map(|(p, s)| (s, p.right))
    }

    fn hit_port(&self, rect: Rect, s: Pos2) -> Option<PortRef> {
        let rad = (8.0 * self.zoom).max(6.0);
        let mut best: Option<(f32, PortRef)> = None;
        for b in &self.cur().blocks {
            for (p, pos) in self.ports_at(rect, b) {
                let d = pos.distance(s);
                if d < rad && best.as_ref().is_none_or(|(bd, _)| d < *bd) {
                    best = Some((d, PortRef::new(b.id, &p.name)));
                }
            }
        }
        best.map(|b| b.1)
    }

    fn hit_block(&self, rect: Rect, s: Pos2) -> Option<u32> {
        self.cur().blocks.iter().rev().find(|b| self.block_rect(rect, b).contains(s)).map(|b| b.id)
    }

    /// Every wire's route on screen: `wire_route::routes` (in diagram coordinates: automatic
    /// routes keep clear of the blocks, their names and the frame wires, F205) mapped to the canvas.
    fn routes(&self, rect: Rect) -> Vec<Option<Vec<Pos2>>> {
        let fp = wire_route::fingerprint(self.cur());
        let mut c = self.route_cache.borrow_mut();
        if c.0 != fp || c.1.len() != self.cur().wires.len() {
            *c = (fp, wire_route::routes(self.cur()));
        }
        c.1.iter().map(|r| r.as_ref().map(|pts| pts.iter().map(|q| self.to_screen(rect, *q)).collect())).collect()
    }

    /// The branch points: where wires leaving the same output part (screen positions, with that output).
    fn branch_dots(&self, rect: Rect) -> Vec<(Pos2, PortRef)> {
        let wires = &self.cur().wires;
        let all = self.routes(rect);
        let mut dots: Vec<(Pos2, PortRef)> = vec![];
        let mut done: Vec<&PortRef> = vec![];
        for w in wires {
            if done.contains(&&w.a) {
                continue;
            }
            done.push(&w.a);
            let routes: Vec<Vec<Pos2>> = wires.iter().enumerate().filter(|(_, x)| x.a == w.a)
                .filter_map(|(i, _)| all[i].clone()).collect();
            for i in 0..routes.len() {
                for j in i + 1..routes.len() {
                    if let Some(d) = split_point(&routes[i], &routes[j]) {
                        let at_end = [&routes[i], &routes[j]].iter().any(|r| r.last().is_some_and(|e| e.distance(d) < 1.5));
                        if !at_end && !dots.iter().any(|(q, _)| q.distance(d) < 1.5) {
                            dots.push((d, w.a.clone()));
                        }
                    }
                }
            }
        }
        dots
    }

    /// The branch point under the pointer (the output its wires leave from).
    fn hit_dot(&self, rect: Rect, s: Pos2) -> Option<PortRef> {
        self.branch_dots(rect).into_iter().find(|(d, _)| d.distance(s) < 7.0).map(|(_, r)| r)
    }

    fn hit_wire(&self, rect: Rect, s: Pos2) -> Option<usize> {
        self.hit_wire_seg(rect, s).map(|h| h.0)
    }

    /// The wire under `s` and whether the segment hit there is vertical (None for the short stubs
    /// at the ports, which cannot be moved).
    fn hit_wire_seg(&self, rect: Rect, s: Pos2) -> Option<(usize, Option<bool>)> {
        let mut best: Option<(f32, usize, Option<bool>)> = None;
        for (i, pts) in self.routes(rect).into_iter().enumerate() {
            let Some(pts) = pts else { continue };
            let n = pts.len();
            for (k, seg) in pts.windows(2).enumerate() {
                let d = dist_seg(s, seg[0], seg[1]);
                if d < 6.0 && best.is_none_or(|(bd, _, _)| d < bd) {
                    let vertical = (seg[0].x - seg[1].x).abs() < 0.5;
                    // the first and last segments start at the ports: only horizontal ones of a
                    // plain route (no stubs) can be moved up or down, and then as a whole lane
                    let end = k == 0 || k == n - 2;
                    let movable = if end { vertical || n == 4 } else { true };
                    best = Some((d, i, movable.then_some(vertical)));
                }
            }
        }
        best.map(|b| (b.1, b.2))
    }

    /// Zoom and pan so the whole diagram fits `rect`, centred (F206: always all of it). Returns true
    /// when that zoom is below the one at which the block names (12 px × zoom) stay at least 11
    /// physical pixels high (`ppp`: pixels per point); the canvas then says the names are small.
    /// Fit the diagram (with the port names drawn outside masked blocks, F303) in `rect`. Returns
    /// (the names are too small to read, the fit is height-bound below the zoom cap: more height
    /// would make the diagram larger).
    fn fit(&mut self, rect: Rect, ppp: f32) -> (bool, bool) {
        if self.cur().blocks.is_empty() {
            return (false, false);
        }
        let (mut lo, mut hi) = (vec2(f32::MAX, f32::MAX), vec2(f32::MIN, f32::MIN));
        for b in &self.cur().blocks {
            lo = lo.min(vec2(b.pos[0], b.pos[1]));
            hi = hi.max(vec2(b.pos[0] + b.width(), b.pos[1] + b.height() + 22.0));
            for r in wire_route::port_label_rects(b) {
                lo = lo.min(vec2(r.min[0], r.min[1]));
                hi = hi.max(vec2(r.max[0], r.max[1]));
            }
        }
        let size = hi - lo + vec2(60.0, 60.0);
        let (zw, zh) = (rect.width() / size.x, rect.height() / size.y);
        let want = zw.min(zh);
        let min = min_legible_zoom(ppp);
        self.zoom = want.clamp(MIN_ZOOM, 1.3);
        let used = size * self.zoom;
        let gap = (rect.size() - used) / 2.0;
        self.pan = gap - (lo - vec2(30.0, 30.0)) * self.zoom;
        (want < min, zh < zw && zh < 1.3)
    }

    // ------------------------------------------------------------------------------
    // drawing
    // ------------------------------------------------------------------------------

    /// The labels inside a State Feedback block of screen rectangle `r`: for each wired x input
    /// "x1 ArmAngle", the signal's short name cut to the room beside the block's "y". None when
    /// no x is wired, or the block is too small or the zoom too low to read them: then the ports
    /// show x1 … xn only. They used to be written outside the block, across the wires.
    fn state_labels(&self, painter: &egui::Painter, r: Rect, b: &Block, z: f32) -> Option<Vec<(String, String)>> {
        let zc = z * b.content_scale();
        let size = font_px(10.0 * zc);
        let rows = b.kind.ports().iter().filter(|p| p.kind == PortKind::In).count();
        if z <= 0.55 || size < 7.0 || r.height() / ((rows + 1) as f32) < size * 1.15 {
            return None;
        }
        let wired: Vec<(String, String)> = b.kind.ports().into_iter().filter(|p| p.name.starts_with('x'))
            .filter_map(|p| self.cur().source_of(&PortRef::new(b.id, &p.name)).map(|src| (p.name, self.cur().signal_name(src))))
            .collect();
        let short = super::common::short_names(&wired.iter().map(|w| w.1.clone()).collect::<Vec<_>>());
        let width = |t: &str| painter.layout_no_wrap(t.to_string(), FontId::proportional(size), pal().ink).size().x;
        let room = r.width() - 7.0 * z - width("y") - 12.0 * z;
        let labels: Vec<(String, String)> = wired.into_iter().zip(short).filter_map(|((port, _), name)| {
            let text = super::common::elide(&format!("{port} {name}"), room, width);
            // at least a few letters of the name, else just the port's own
            (text.chars().count() >= port.chars().count() + 4 || text.ends_with(&name)).then_some((port, text))
        }).collect();
        (!labels.is_empty()).then_some(labels)
    }

    fn draw(&self, painter: &egui::Painter, rect: Rect, hover_port: Option<&PortRef>, hover_block: Option<u32>) {
        let z = self.zoom;
        painter.rect_filled(rect, 0.0, pal().canvas);
        // dotted grid every 20 canvas units
        let step = 20.0 * z;
        if step > 7.0 {
            let o = rect.min + self.pan;
            let (x0, y0) = (rect.left() + (o.x - rect.left()).rem_euclid(step), rect.top() + (o.y - rect.top()).rem_euclid(step));
            let mut y = y0;
            while y < rect.bottom() {
                let mut x = x0;
                while x < rect.right() {
                    painter.circle_filled(pos2(x, y), 0.9, pal().grid_major);
                    x += step;
                }
                y += step;
            }
        }
        // problems point at top-level blocks; one with a path (an expression error, F284) outlines
        // its block at every level on the way down
        let top = self.path.is_empty();
        let here = |i: &&Issue| -> Vec<u32> {
            if i.path.len() > self.path.len() && i.path.starts_with(&self.path) {
                vec![i.path[self.path.len()]]
            } else if top && i.path.is_empty() {
                i.block.into_iter().chain(i.blocks.iter().copied()).collect()
            } else {
                vec![]
            }
        };
        let err_blocks: Vec<u32> = self.issues.iter().filter(|i| i.error).flat_map(|i| here(&i)).collect();
        let warn_blocks: Vec<u32> = self.issues.iter().filter(|i| !i.error).flat_map(|i| here(&i)).collect();
        let frame_c = pal().mj;
        let sig_c = pal().ink;
        // wires under the blocks: the frame wires first, then the signal wires, which leave a gap
        // where they cross a frame wire (F259), so the two are not read as joined
        let routes = self.routes(rect);
        // physical wires (frames, electrical terminals): no direction, drawn first
        let is_frame = |w: &scape::Wire| self.cur().port(&w.a).is_some_and(|p| matches!(p.kind, PortKind::Frame | PortKind::Elec));
        let is_elec = |w: &scape::Wire| self.cur().port(&w.a).is_some_and(|p| p.kind == PortKind::Elec);
        let frame_segs: Vec<(Pos2, Pos2)> = self.cur().wires.iter().enumerate().filter(|(_, w)| is_frame(w))
            .filter_map(|(i, _)| routes[i].as_ref()).flat_map(|p| p.windows(2).map(|s| (s[0], s[1])).collect::<Vec<_>>()).collect();
        for pass in [true, false] {
            for (i, w) in self.cur().wires.iter().enumerate() {
                let frame = is_frame(w);
                if frame != pass {
                    continue;
                }
                let Some(pts) = routes[i].clone() else { continue };
                let selected = self.sel == Some(Sel::Wire(i));
                let elec = is_elec(w);
                let c = if selected { pal().select } else if elec { elec_colour() } else if frame { frame_c } else { sig_c };
                let width = if elec { 2.0 * z.max(0.6) } else if frame { 2.6 * z.max(0.6) } else { 1.5 * z.max(0.6) } + if selected { 1.5 } else { 0.0 };
                if frame {
                    painter.add(EShape::line(pts.clone(), Stroke::new(width, c)));
                } else {
                    let half = 1.3 * z.max(0.6) + 4.0;
                    for part in gap_at_crossings(&pts, &frame_segs, half) {
                        painter.add(EShape::line(part, Stroke::new(width, c)));
                    }
                    let n = pts.len();
                    arrow_head(painter, pts[n - 2], pts[n - 1], c, 8.0 * z.max(0.6));
                }
            }
        }
        // branch points: a dot where wires from one output part (drag it to move the branch)
        for (d, src) in self.branch_dots(rect) {
            let kind = self.cur().port(&src).map(|p| p.kind);
            let frame = matches!(kind, Some(PortKind::Frame | PortKind::Elec));
            let moving = matches!(&self.drag, Some(Drag::Branch { src: s }) if *s == src);
            let r = (if frame { 4.2 } else { 3.4 }) * z.max(0.7) * if moving { 1.4 } else { 1.0 };
            let c = if kind == Some(PortKind::Elec) { elec_colour() } else if frame { frame_c } else { sig_c };
            painter.circle_filled(d, r, if moving { pal().select } else { c });
        }
        // blocks
        for b in &self.cur().blocks {
            let r = self.block_rect(rect, b);
            let t = b.kind.btype();
            // the figure and the text inside a resized block grow and shrink with it (N10)
            let zc = z * b.content_scale();
            // the library's colour: MuJoCo blue, Control green, Subsystems purple
            let kc = lib_colour(t);
            let fill = blend(pal().canvas, kc, 0.13);
            let masked = matches!(&b.kind, BKind::Subsystem { mask: Some(_), .. });
            let (sc, sw) = if self.sel == Some(Sel::Block(b.id)) || self.multi.contains(&b.id) { (pal().select, 2.6) }
                else if err_blocks.contains(&b.id) { (pal().bad, 2.2) }
                else if warn_blocks.contains(&b.id) { (pal().warn, 1.8) }
                else if hover_block == Some(b.id) { (pal().hover, 1.8) }
                else { (kc, 1.2) };
            draw_body(painter, r, t, b.flip, z, fill, Stroke::new(sw, sc));
            if t == BType::Subsystem && !masked {
                // a subsystem: a double border (a masked one looks like a block of its own)
                painter.rect_stroke(r.shrink(3.0 * z), 4.0 * z, Stroke::new(1.0, kc.gamma_multiply(0.7)), StrokeKind::Inside);
            }
            // a Sum: leads from its ports to the circle, and each sign next to its input
            if let BKind::Sum { signs } = &b.kind {
                let (c, rad) = (r.center(), r.width().min(r.height()) / 2.0);
                let lead = Stroke::new(1.2 * z.max(0.6), sc);
                let signs = scape::sum_signs(signs);
                let mut k = 0;
                for (p, q) in self.ports_at(rect, b) {
                    let dy = (q.y - c.y).clamp(-rad * 0.92, rad * 0.92);
                    let dx = (rad * rad - dy * dy).sqrt();
                    let edge = pos2(if q.x < c.x { c.x - dx } else { c.x + dx }, c.y + dy);
                    painter.line_segment([q, edge], lead);
                    if p.kind == PortKind::In {
                        let s = if signs.get(k).copied().unwrap_or(1.0) > 0.0 { "+" } else { "−" };
                        let inward = if q.x < c.x { 9.0 } else { -9.0 } * zc;
                        painter.text(edge + vec2(inward, 0.0), Align2::CENTER_CENTER, s, FontId::proportional(font_px((14.0 * zc).max(7.0))), pal().ink);
                        k += 1;
                    }
                }
            }
            if t == BType::Subsystem && !masked {
                // the icon in the room between the port names, or none (F257: it covered "Hinge_q")
                let (mut wl, mut wr) = (0.0f32, 0.0f32);
                if z > 0.55 {
                    for (p, _) in self.ports_at(rect, b) {
                        let w = painter.layout_no_wrap(p.name.clone(), FontId::proportional(font_px(10.0 * zc)), pal().muted).size().x;
                        if p.right { wr = wr.max(w) } else { wl = wl.max(w) }
                    }
                }
                let (x0, x1) = (r.left() + 7.0 * z + wl + 5.0 * z, r.right() - 7.0 * z - wr - 5.0 * z);
                if x1 - x0 >= 26.0 * z {
                    glyph(painter, &b.kind, Rect::from_x_y_ranges(x0..=x1, r.y_range()), zc, b.flip);
                }
            } else if let BKind::Display { digits } = &b.kind {
                // the number fills the block; room for a sign, a "0." and the digits, so its size stays
                // the same while the value changes
                let v = self.sink_shown(b.id).unwrap_or_else(|| "0".into());
                display_box(painter, r.shrink(5.0 * z), z, &v, *digits as usize + 3);
            } else if t != BType::StateFeedback || self.state_labels(painter, r, b, z).is_none() {
                glyph(painter, &b.kind, r.shrink(if masked { 6.0 } else { 14.0 } * zc), zc, b.flip);
            }
            // name under the block
            let name_r = halo_text(painter, pos2(r.center().x, r.bottom() + 3.0 * z), Align2::CENTER_TOP, &b.name,
                                   FontId::proportional(font_px((12.0 * z).max(7.0))), pal().ink);
            // a Gain's value under its name (the triangle always says K, Simulink's convention)
            if let BKind::Gain { k } = &b.kind {
                if !masked && fmt_short(*k).chars().count() > 5 {
                    halo_text(painter, pos2(r.center().x, name_r.bottom()), Align2::CENTER_TOP,
                              format!("K = {}", fmt_short(*k)), FontId::proportional(font_px((11.0 * z).max(7.0))), pal().muted);
                }
            }
            // ports
            let states = if t == BType::StateFeedback { self.state_labels(painter, r, b, z) } else { None };
            // K·x in the r row, small, clear of the states' names
            if let (Some(_), Some((p, s))) = (&states, self.ports_at(rect, b).first()) {
                let (x, align) = if p.right { (r.left() + 6.0 * z, Align2::LEFT_CENTER) } else { (r.right() - 6.0 * z, Align2::RIGHT_CENTER) };
                painter.text(pos2(x, s.y), align, "−K·x", FontId::proportional(font_px((11.0 * zc).max(7.0))), pal().ink);
            }
            for (p, s) in self.ports_at(rect, b) {
                let hov = hover_port.is_some_and(|h| h.block == b.id && h.port == p.name);
                let k = (4.5 * z).max(3.0) * if hov { 1.5 } else { 1.0 };
                match p.kind {
                    PortKind::Frame => {
                        let q = Rect::from_center_size(s, vec2(2.0 * k, 2.0 * k));
                        painter.rect_filled(q, 1.0, if hov { pal().select } else { frame_c });
                    }
                    // an electrical terminal: a circle (no direction), as Simscape's conserving ports
                    PortKind::Elec => {
                        painter.circle_filled(s, k * 1.05, if hov { pal().select } else { elec_colour() });
                        painter.circle_stroke(s, k * 1.05, Stroke::new(1.0, pal().canvas));
                    }
                    // a connected input: the wire's arrowhead marks it (one arrowhead, not two)
                    PortKind::In if !hov && self.cur().source_of(&PortRef::new(b.id, &p.name)).is_some() => {}
                    PortKind::In => {
                        // triangle pointing into the block
                        let d = if p.right { -1.0 } else { 1.0 };
                        painter.add(EShape::convex_polygon(vec![s + vec2(d * k * 1.4, 0.0), s + vec2(0.0, -k), s + vec2(0.0, k)],
                                                           if hov { pal().select } else { sig_c }, Stroke::NONE));
                    }
                    PortKind::Out => {
                        let d = if p.right { 1.0 } else { -1.0 };
                        painter.add(EShape::convex_polygon(vec![s + vec2(d * k * 1.4, 0.0), s + vec2(0.0, -k), s + vec2(0.0, k)],
                                                           if hov { pal().select } else { sig_c }, Stroke::NONE));
                    }
                }
                // port label inside the block
                // a masked subsystem: its port names outside, above each wire (its title fills the block)
                if masked && z > 0.45 {
                    let (ax, off) = if p.right { (Align2::LEFT_BOTTOM, 4.0 * z) } else { (Align2::RIGHT_BOTTOM, -4.0 * z) };
                    halo_text(painter, s + vec2(off, -1.5 * z), ax, &p.name, FontId::proportional(font_px((9.5 * z).max(7.0))), pal().muted);
                    continue;
                }
                if z > 0.55 && !masked && !matches!(t, BType::World | BType::Transform | BType::Solid | BType::Inport | BType::Outport | BType::ConnPort) && !(matches!(t, BType::Sum | BType::Scope | BType::Display | BType::Gain | BType::Integrator | BType::TransferFcn
                                           | BType::Saturation | BType::Pid | BType::Relay | BType::LeadLag) && p.kind != PortKind::Frame)
                    && !matches!(t, BType::Constant | BType::Step | BType::Sine | BType::Ramp | BType::SigGen) {
                    let (ax, off) = if p.right { (Align2::RIGHT_CENTER, -7.0 * z) } else { (Align2::LEFT_CENTER, 7.0 * z) };
                    // an electrical terminal shows its polarity, as on a circuit diagram
                    let label = match (p.kind, p.name.as_str()) {
                        (PortKind::Elec, "p") => "+",
                        (PortKind::Elec, "n") => "−",
                        (PortKind::Elec, _) => "",
                        _ => p.name.as_str(),
                    };
                    // State Feedback: beside each x input, the signal wired to it (the order is K's order)
                    let named = states.as_ref().and_then(|l| l.iter().find(|x| x.0 == p.name));
                    match named {
                        Some((_, text)) => painter.text(s + vec2(off, 0.0), ax, text, FontId::proportional(font_px(10.0 * zc)), pal().heading),
                        None => painter.text(s + vec2(off, 0.0), ax, label, FontId::proportional(font_px(10.0 * zc)), pal().muted),
                    };
                }
            }
        }
        // the selected block's resize handle (drag the corner; the size is saved with the model)
        if let Some((id, h)) = self.resize_handle(rect) {
            // a triangle or a circle: its box, faint, so the handle has a corner to belong to
            if let Some(b) = self.cur().block(id) {
                if matches!(b.kind, BKind::Gain { .. } | BKind::Sum { .. }) {
                    painter.rect_stroke(self.block_rect(rect, b), 2.0, Stroke::new(1.0, pal().select.gamma_multiply(0.45)), StrokeKind::Inside);
                }
            }
            painter.rect_filled(h, 1.5, pal().select);
            painter.rect_stroke(h, 1.5, Stroke::new(1.0, pal().canvas), StrokeKind::Inside);
            if hover_block.is_some() || self.drag.is_none() {
                if let Some(p) = painter.ctx().pointer_hover_pos() {
                    if h.expand(3.0).contains(p) {
                        painter.ctx().set_cursor_icon(egui::CursorIcon::ResizeNwSe);
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------------------
    // panels
    // ------------------------------------------------------------------------------

    fn toolbar(&mut self, ui: &mut Ui, shared: &mut Shared) {
        ui.horizontal_wrapped(|ui| {
            // larger text and 30 px targets, so the row matches the program row above (user note 2026-12-14:
            // "the second row is too small")
            super::common::toolbar_style(ui);
            // a narrow window: the file buttons are icons (the words are in the tooltips and the File menu), so
            // the toolbar stays one row (1100 px)
            let narrow = ui.available_width() < 1300.0;
            // grouped drop-downs keep the toolbar short (user note 2026-12-13)
            ui.menu_button(RichText::new(if narrow { "📄 ▾" } else { "📄 New ▾" }).strong(), |ui| {
                if ui.button("📄 New model…  (blank or template, Ctrl+N)").clicked() {
                    self.show_gallery(0);
                    ui.close();
                }
                if ui.button("📚 Examples…  (control basics, process control, mechanisms, labs)").clicked() {
                    self.show_gallery(1);
                    ui.close();
                }
                ui.separator();
                if ui.button("⧉ New model in new window  (Ctrl+Shift+N)").on_hover_text("Build a new model beside this one: \
                    Ctrl+C copies blocks here, Ctrl+V pastes them there").clicked() {
                    self.new_model_window(shared);
                    ui.close();
                }
            }).response.on_hover_text("A new model: blank, from a template, or one of the ready examples (Ctrl+N)");
            if ui.button(if narrow { "📂" } else { "📂 Open…" }).on_hover_text("Open a model (.kinetus, or .scape.json from earlier versions)").clicked() {
                self.open_file(shared);
            }
            if ui.button(match (narrow, self.modified()) { (false, true) => "💾 Save •", (false, false) => "💾 Save", (true, true) => "💾 •", _ => "💾" })
                .on_hover_text("Save the model to its .kinetus file (a new model or an example: choose where)  ·  Ctrl+S\n\
                                Save as…: File menu, Ctrl+Shift+S").clicked() {
                self.save_in_place(shared);
            }
            // the model's name on the toolbar (audit 2026-12-11 #6: no Name row); as wide as its text (F206)
            ui.horizontal(|ui| {
                if !narrow {
                    ui.label("Name");
                }
                let w = name_width(&self.name).min(240.0);
                ui.add(egui::TextEdit::singleline(&mut self.name).desired_width(w))
                    .on_hover_text("The model's name: the saved files and the System list use it");
            });
            ui.separator();
            // big enough to hit (F108)
            let b = |t: &str| egui::Button::new(RichText::new(t).size(18.0)).min_size(vec2(32.0, 30.0));
            if ui.add_enabled(self.history.can_undo(&self.diagram), b("↶")).on_hover_text("Undo (Ctrl+Z)")
                .on_disabled_hover_text("Undo (Ctrl+Z): nothing to undo").clicked() {
                self.undo();
            }
            if ui.add_enabled(self.history.can_redo(&self.diagram), b("↷")).on_hover_text("Redo (Ctrl+Y)")
                .on_disabled_hover_text("Redo (Ctrl+Y): nothing to redo").clicked() {
                self.redo();
            }
            ui.separator();
            let running = self.running();
            let run = egui::Button::new(RichText::new("▶ Run").strong().size(16.0).color(super::theme::on_fill(pal().ok))).fill(pal().ok).min_size(vec2(80.0, 30.0));
            if ui.add(run).on_hover_text("Simulate the model with MuJoCo from the start; the Scopes plot the signals. \
                                          Pressed again, it clears the run and starts over  ·  F5 or Ctrl+T").clicked() {
                self.run_requested = true;
            }
            let stop = egui::Button::new(RichText::new("■ Stop").strong().size(16.0).color(if running { super::theme::on_fill(pal().bad) } else { ui.visuals().text_color() }))
                .fill(if running { pal().bad } else { ui.visuals().widgets.inactive.weak_bg_fill }).min_size(vec2(76.0, 30.0));
            let can_stop = running || self.view.is_playing() || self.reveal.is_some();
            if ui.add_enabled(can_stop, stop).on_hover_text("Stop the simulation (the result so far is kept) and the 3-D replay  ·  Esc")
                .on_disabled_hover_text("Nothing is running").clicked() {
                self.stop();
            }
            let r = ui.menu_button("📈 Analyse ▾", |ui| self.analyse_menu(ui, shared)).response
                .on_hover_text("Step response, Bode plot, linear model, or the forces and equations of this diagram: opens the Analysis window on that page");
            keep_open("📈 Analyse ▾", &r);
            if self.diagram.has_arduino() {
                self.board_button(ui);
            }
            if let Some(j) = self.job.as_ref().filter(|j| j.live.is_none()) {
                let f = j.progress.load(Ordering::Relaxed) as f32 / 1000.0;
                ui.add(egui::ProgressBar::new(f).desired_width(90.0).show_percentage());
            }
            ui.label("Stop time");
            ui.add(super::common::time_drag(&mut self.diagram.stop_time).range(0.01..=1e5).clamp_existing_to_range(false))
                .on_hover_text("The run ends here. A run has at most 2 million steps h: 2000 s at h = 1 ms");
            ui.label("Step h");
            ui.add(super::common::time_drag(&mut self.diagram.timestep).range(0.00001..=0.5).clamp_existing_to_range(false))
                .on_hover_text("Physics and controller time step (fixed step). A step that is too large for the model makes the run unstable; the run then stops and says so");
            ui.separator();
            let n_sel = self.selected_ids().len();
            // icons only (the words are in the tooltips, the Diagram menu and the right-click menu), so the
            // toolbar fits one row on a laptop (audit 2026-12-11 #6)
            let is_sub = matches!(self.sel, Some(Sel::Block(id)) if matches!(self.cur().block(id).map(|b| &b.kind), Some(BKind::Subsystem { .. })));
            // Group, Ungroup and Mask in one labelled drop-down (they were three icon-only buttons)
            // on a narrow window only the icon, so the toolbar stays one row (1100 px)
            let sub_label = if ui.available_size_before_wrap().x >= 175.0 { "⧉ Subsystem ▾" } else { "⧉ ▾" };
            ui.menu_button(sub_label, |ui| {
                if ui.add_enabled(n_sel > 0, egui::Button::new("⧉ Group into subsystem").shortcut_text("Ctrl+G"))
                    .on_disabled_hover_text("Select blocks first: drag a rectangle around them or Ctrl/Shift-click")
                    .on_hover_text("Put the selected blocks into a subsystem; the wires through its boundary become its \
                                    input, output and frame ports").clicked() {
                    self.group_selected();
                    ui.close();
                }
                if ui.add_enabled(is_sub, egui::Button::new("⧈ Ungroup").shortcut_text("Ctrl+Shift+G"))
                    .on_hover_text("Replace the selected subsystem by its blocks")
                    .on_disabled_hover_text("Select a subsystem first").clicked() {
                    self.ungroup_selected();
                    ui.close();
                }
                if ui.add_enabled(n_sel > 0, egui::Button::new("🎭 Mask…").shortcut_text("Ctrl+M"))
                    .on_disabled_hover_text("Select a subsystem or blocks first")
                    .on_hover_text("Mask the selected subsystem (or group the selected blocks and mask them), as in Simulink: \
                                    one small block with its own icon and parameter dialog. Double-click a masked block for its \
                                    parameters; Ctrl+U looks under the mask").clicked() {
                    self.mask_selected();
                    ui.close();
                }
                if ui.add_enabled(is_sub, egui::Button::new("💾 Save to Library…"))
                    .on_hover_text("Keep the selected subsystem in a toolbox: it is then in the Library, for every model")
                    .on_disabled_hover_text("Select a subsystem first").clicked() {
                    self.ask_save_block();
                    ui.close();
                }
            }).response.on_hover_text("Group the selected blocks into a subsystem, ungroup it, or mask it (as in Simulink)");
        });
    }

    /// 📈 Analyse ▾ (user, 2026-12-28: the link between KinetusLab and the Analysis window): what the pages
    /// analyse now, and one line per analysis, which opens the Analysis window on its page.
    fn analyse_menu(&mut self, ui: &mut Ui, shared: &mut Shared) {
        ui.set_min_width(290.0);
        let ok = self.xml.is_some() && builder::valid_name(&self.name);
        if shared.model.sel == SysSel::Builder && !shared.analysis_empty {
            shared.pick.follow(&shared.registry, &shared.model);
            if let Some(t) = shared.pick.now() {
                ui.label(RichText::new(super::common::clip_chars(&t, 56)).small().color(pal().muted)).on_hover_text(t);
                ui.separator();
            }
        }
        for (page, text, tip) in ANALYSES {
            if ui.add_enabled(ok, egui::Button::new(text)).on_hover_text(tip)
                .on_disabled_hover_text("Needs a model that builds: see the problems on the right").clicked() {
                self.analyse(shared, page);
                ui.close();
            }
        }
        ui.separator();
        ui.label(RichText::new("Another input or output: right-click a source\nblock or a signal ▸ Use as analysis input / output").small().color(pal().muted));
    }

    /// Show the Analysis window on `page`, for this diagram.
    fn analyse(&mut self, shared: &mut Shared, page: &'static str) {
        // a built-in system is shown there: back to the diagram
        if shared.model.sel != SysSel::Builder || shared.analysis_empty {
            shared.follow_builder = true;
        }
        shared.app_req.push(page);
    }

    /// One chip for "which model does the Analysis window use?" (audit 2026-12-11 #5), in place of the
    /// Linked tick box and the Show in Analysis toggle. Linked is a preference in the Simulation menu.
    fn analysis_chip(&mut self, ui: &mut Ui, shared: &mut Shared) {
        // left to right inside the right-aligned space
        ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| self.analysis_chip_inner(ui, shared));
    }

    /// WP1 (2026-12-14): the Analysis window always analyses this diagram, so KinetusLab says nothing
    /// about it, except while the Analysis window shows a built-in system someone picked in its SYSTEM
    /// card: then one warning chip, which brings it back (an edit here does too).
    fn analysis_chip_inner(&mut self, ui: &mut Ui, shared: &mut Shared) {
        let ok = self.xml.is_some() && builder::valid_name(&self.name);
        if shared.model.sel == SysSel::Builder || shared.analysis_empty {
            return;
        }
        let other = shared.model.plant.as_ref().map(|p| p.name.clone()).unwrap_or_default();
        let text = if other.is_empty() { "📈 Analysis shows another system ↩".to_string() }
                   else { format!("📈 Analysis shows {} ↩", super::common::clip_chars(&other, 22)) };
        if ui.add_enabled(ok, egui::Button::new(RichText::new(text).color(pal().warn)))
            .on_hover_text("The Analysis window and Julia Editor run a built-in system picked there, not this diagram. \
                            Click to analyse this diagram again (an edit here does it too)")
            .on_disabled_hover_text("Needs a model that builds: see the problems on the right").clicked() {
            shared.follow_builder = true;
            shared.app_req.push("analysis");
        }
    }

    /// 📄 New (toolbar) and File ▸ New: the templates and the models saved in the system list.
    /// The New model / Examples window (Simulink's Start Page and example browser in one): sections on
    /// the left, a card per model with a small picture of its diagram; a click opens it.
    fn gallery_window(&mut self, ctx: &egui::Context, shared: &mut Shared) {
        let Some(mut sec) = self.gallery else { return };
        if self.gallery_models.is_empty() {
            self.gallery_models = scape::gallery();
        }
        // after the built-in sections, one per toolbox with examples
        self.tools.keep_fresh(ctx);
        let tools: Vec<(String, String, Vec<crate::toolbox::ToolExample>)> = self.tools.with_examples().into_iter()
            .map(|t| (t.info.name.clone(), t.info.description.clone(), t.examples.clone())).collect();
        let n_built = GALLERY_SECTIONS.len();
        sec = sec.min(n_built + tools.len() - 1);
        let in_sec = |s: usize, m: &str| if s == 0 { m == "Templates" } else { GALLERY_SECTIONS.get(s).is_some_and(|g| m == g.0) };
        let mut tool_pick = None::<std::path::PathBuf>;
        let saved: Vec<String> = if sec == 0 {
            shared.registry.entries.iter().map(|e| e.name.clone())
                .filter(|n| scape::model_path(&shared.registry.dir, n).exists()).collect()
        } else {
            vec![]
        };
        let screen = ctx.content_rect();
        let size = vec2((screen.width() * 0.86).min(1120.0), (screen.height() * 0.82).min(720.0));
        let (mut open, mut pick, mut blank, mut saved_pick) = (true, None::<usize>, false, None::<String>);
        egui::Window::new("New model or example").id(Id::new("scape_gallery")).open(&mut open).collapsible(false)
            .resizable(true).default_size(size).pivot(Align2::CENTER_CENTER).default_pos(screen.center())
            .show(ctx, |ui| {
                ui.horizontal_top(|ui| {
                    ui.vertical(|ui| {
                        ui.set_width(200.0);
                        for (i, (n, hint)) in GALLERY_SECTIONS.iter().enumerate() {
                            let count = self.gallery_models.iter().filter(|m| in_sec(i, m.0)).count() + (i == 0) as usize;
                            let r = ui.selectable_label(sec == i, RichText::new(format!("{n}  ({count})")).size(14.5));
                            if r.on_hover_text(*hint).clicked() {
                                sec = i;
                            }
                        }
                        if !tools.is_empty() {
                            ui.add_space(6.0);
                            ui.label(RichText::new("Toolboxes").small().weak());
                        }
                        for (i, (n, about, ex)) in tools.iter().enumerate() {
                            let r = ui.selectable_label(sec == n_built + i, RichText::new(format!("{n}  ({})", ex.len())).size(14.5));
                            let r = if about.is_empty() { r } else { r.on_hover_text(about) };
                            if r.clicked() {
                                sec = n_built + i;
                            }
                        }
                        ui.add_space(10.0);
                        ui.label(RichText::new("Click a card, then ▶ Run. Labs open with a task card above the canvas; \
                                                examples and labs open read-only (💾 Save as… your own copy to edit them).").small().weak());
                    });
                    ui.separator();
                    ui.vertical(|ui| {
                        let (title, hint) = GALLERY_SECTIONS.get(sec).copied()
                            .unwrap_or_else(|| tools.get(sec.wrapping_sub(n_built)).map_or(("", ""), |t| (t.0.as_str(), t.1.as_str())));
                        ui.label(RichText::new(title).strong().size(16.0).color(pal().heading));
                        ui.label(RichText::new(hint).weak());
                        ui.add_space(4.0);
                        let mut sa = egui::ScrollArea::vertical().auto_shrink([false, false]);
                        // screenshot hook: MUJOCO_LAB_GALLERY_SCROLL=<px> scrolls the cards down
                        if let Some(y) = std::env::var("MUJOCO_LAB_GALLERY_SCROLL").ok().and_then(|v| v.parse::<f32>().ok()) {
                            sa = sa.vertical_scroll_offset(y);
                        }
                        sa.show(ui, |ui| {
                            ui.horizontal_wrapped(|ui| {
                                ui.spacing_mut().item_spacing = vec2(10.0, 10.0);
                                if sec == 0 && gallery_card(ui, "Blank model", "An empty canvas: drag blocks from the Library, \
                                                                 or click a line of the start help.", None, None).clicked() {
                                    blank = true;
                                }
                                for (k, (s, n, d)) in self.gallery_models.iter().enumerate() {
                                    if in_sec(sec, s) {
                                        let goal = d.card.as_ref().map(|c| c.goal.clone())
                                            .unwrap_or_else(|| gallery_blurb(n).to_string());
                                        if gallery_card(ui, n, &goal, Some(d), Some(uses_mujoco(d))).clicked() {
                                            pick = Some(k);
                                        }
                                    }
                                }
                                for x in tools.get(sec.wrapping_sub(n_built)).map(|t| t.2.as_slice()).unwrap_or(&[]) {
                                    if gallery_card(ui, &x.name, &x.about, Some(&x.diagram), Some(uses_mujoco(&x.diagram))).clicked() {
                                        tool_pick = Some(x.path.clone());
                                    }
                                }
                            });
                            if !saved.is_empty() {
                                ui.add_space(8.0);
                                ui.label(RichText::new("Your models in the system list").strong());
                                ui.horizontal_wrapped(|ui| {
                                    for n in &saved {
                                        if ui.button(n).on_hover_text("Open this saved model").clicked() {
                                            saved_pick = Some(n.clone());
                                        }
                                    }
                                });
                            }
                        });
                    });
                });
            });
        self.gallery = Some(sec);
        if !open || ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.gallery = None;
        }
        if blank {
            self.new_blank();
            self.gallery = None;
        }
        if let Some(k) = pick {
            self.open_gallery_item(k);
        }
        if let Some(p) = tool_pick {
            self.open_tool_example(&p);
        }
        if let Some(n) = saved_pick {
            let p = scape::model_path(&shared.registry.dir, &n);
            self.open_saved(&p, true);
            self.gallery = None;
        }
    }

    /// New ▸ Blank model.
    fn new_blank(&mut self) {
        if self.guard(Pending::Blank) {
            return;
        }
        self.load(scape::blank());
        self.free_name("my_model");
        self.msg = Some((true, "New blank model: drag blocks from the Library".into()));
    }

    /// Open a model of the system list (`copy`: without its file, so Save asks where). False when the
    /// Save question comes first.
    pub fn open_saved(&mut self, path: &std::path::Path, copy: bool) -> bool {
        if self.guard(Pending::Saved(path.to_path_buf(), copy)) {
            return false;
        }
        self.open_path(path);
        if copy {
            self.file = None;
        }
        true
    }

    /// Name a new model `name`, or `name2`, … when Julia Function code of an earlier model of that
    /// name is in the scripts folder.
    /// At start: the empty my_model the window opens with is a new model too.
    pub fn name_first_model(&mut self) {
        if self.file.is_none() && self.diagram.blocks.is_empty() && self.name == "my_model" {
            self.free_name("my_model");
        }
    }

    pub fn free_name(&mut self, name: &str) {
        let files: Vec<String> = std::fs::read_dir(super::tab_julia::script_folder()).map(|r| r.flatten()
            .map(|e| e.file_name().to_string_lossy().to_string()).collect()).unwrap_or_default();
        self.name = scape::free_model_name(name, &files);
    }

    /// Open model `k` of [`scape::gallery`] (a click on its card; hook MUJOCO_LAB_GALLERY_MODEL=<name>).
    pub fn open_gallery_item(&mut self, k: usize) {
        if self.guard(Pending::Gallery(k)) {
            self.gallery = None;
            return;
        }
        if self.gallery_models.is_empty() {
            self.gallery_models = scape::gallery();
        }
        let Some((s, n, d)) = self.gallery_models.get(k).cloned() else { return };
        self.load(d);
        self.name = example_name(n.split('·').last().unwrap_or(n).trim());
        if s != "Templates" {
            self.set_read_only(n);
        } else {
            self.free_name(&self.name.clone());
        }
        self.msg = Some((true, if s == "Templates" { format!("New model from the template '{n}'") } else { format!("{n}: press ▶ Run") }));
        self.gallery = None;
    }

    /// Open the New model / Examples window at section `i` (0: New model; hook MUJOCO_LAB_GALLERY=<i>).
    pub fn show_gallery(&mut self, i: usize) {
        self.gallery = Some(i); // the window keeps it within its sections
    }

    /// The Builder window's menu bar (File, Edit, View, Diagram, Simulation, Analyse), as in Simulink: every
    /// command of the toolbar, the canvas menu and the keyboard, with its shortcut.
    fn menu_bar(&mut self, ui: &mut Ui, shared: &mut Shared) {
        fn mi(ui: &mut Ui, enabled: bool, label: &str, key: &str) -> bool {
            let r = ui.add_enabled(enabled, egui::Button::new(label).shortcut_text(RichText::new(key).weak())).clicked();
            if r {
                ui.close();
            }
            r
        }
        let ids = self.selected_ids();
        let n_sel = ids.len();
        let wire = matches!(self.sel, Some(Sel::Wire(_)));
        let sub = self.selected_sub().filter(|_| n_sel == 1);
        let has_blocks = !self.cur().blocks.is_empty();
        let ok = self.xml.is_some() && builder::valid_name(&self.name);
        let running = self.running();
        // a read-only example: no structural edits until Save as…
        let ed = !self.locked();
        let mut act: Option<MenuAct> = None;
        egui::MenuBar::new().ui(ui, |ui| {
            bar_menu(ui, "File", |ui| {
                if mi(ui, true, "New…", "Ctrl+N") {
                    self.show_gallery(0);
                }
                if mi(ui, true, "Examples…", "") {
                    self.show_gallery(1);
                }
                ui.separator();
                if mi(ui, true, "Open…", "Ctrl+O") {
                    self.open_file(shared);
                }
                if mi(ui, true, "Open in new window…", "Ctrl+Shift+O") {
                    self.open_file_window(shared);
                }
                if mi(ui, true, "New model in new window", "Ctrl+Shift+N") {
                    self.new_model_window(shared);
                }
                ui.separator();
                if mi(ui, true, "Save", "Ctrl+S") {
                    self.save_in_place(shared);
                }
                if mi(ui, true, "Save as…", "Ctrl+Shift+S") {
                    self.save_file(shared);
                }
                ui.separator();
                if mi(ui, ok, "Add to system list", "") {
                    self.add_to_list(shared);
                }
                if mi(ui, ok, "Show in the Analysis window", "") {
                    shared.follow_builder = true;
                    shared.app_req.push("analysis");
                }
                if mi(ui, self.xml.is_some(), "Open the MJCF in the Model Editor", "") {
                    shared.to_editor = Some((self.name.clone(), self.xml.clone().unwrap()));
                }
                if mi(ui, ok, "Export as Julia code…", "") {
                    self.export_julia(shared);
                }
                ui.separator();
                self.scope_plot_menu(ui);
                // the one place that quits the program (as closing this window); the others only close themselves
                ui.separator();
                if mi(ui, true, "Quit KinetusLab", "") && !self.guard_quit() {
                    shared.app_req.push("quit");
                }
            });
            bar_menu(ui, "Edit", |ui| {
                if mi(ui, self.history.can_undo(&self.diagram), "Undo", "Ctrl+Z") {
                    self.undo();
                }
                if mi(ui, self.history.can_redo(&self.diagram), "Redo", "Ctrl+Y") {
                    self.redo();
                }
                ui.separator();
                if mi(ui, n_sel > 0 && ed, "Cut", "Ctrl+X") { act = Some(MenuAct::Cut); }
                if mi(ui, n_sel > 0, "Copy", "Ctrl+C") { act = Some(MenuAct::Copy); }
                if mi(ui, self.can_paste() && ed, "Paste", "Ctrl+V") {
                    if let Some(s) = self.paste() {
                        shared.status = s;
                    }
                }
                if mi(ui, n_sel > 0 && ed, "Duplicate", "Ctrl+D") { act = Some(MenuAct::Duplicate); }
                if mi(ui, (n_sel > 0 || wire) && ed, "Delete", "Delete") { act = Some(MenuAct::Delete); }
                ui.separator();
                if mi(ui, has_blocks, "Select all", "Ctrl+A") { act = Some(MenuAct::SelectAll); }
                if mi(ui, n_sel > 0 && ed, "Flip", "Ctrl+I") { act = Some(MenuAct::Flip); }
            });
            bar_menu(ui, "View", |ui| {
                if mi(ui, true, "Fit to view", "Space") { act = Some(MenuAct::Fit); }
                if mi(ui, has_blocks && ed, "Arrange the blocks", "") { act = Some(MenuAct::Arrange); }
                ui.separator();
                let scopes = self.scopes_float && self.show_scopes;
                if mi(ui, true, if scopes { "Hide the Scopes" } else { "Show the Scopes" }, "") {
                    if self.scopes_float { self.show_scopes = !self.show_scopes; } else { self.set_scopes_float(true); }
                }
                let split = self.scopes_float && self.scopes_split;
                if mi(ui, true, if split { "All Scopes in one window" } else { "Each Scope in its own window" }, "") {
                    self.set_scopes_split(!split);
                }
                let float = self.view_float;
                if mi(ui, true, if float { "Dock the 3-D view in the side panel" } else { "Float the 3-D view in its own window" }, "") {
                    self.set_view_float(!float);
                }
                if mi(ui, true, "Keyboard shortcuts", "") {
                    self.show_keys = true;
                }
                ui.separator();
                super::view_menu_extras(ui, false);
            });
            bar_menu(ui, "Diagram", |ui| {
                if mi(ui, n_sel > 0 && ed, "Create subsystem from selection", "Ctrl+G") { act = Some(MenuAct::Group); }
                if mi(ui, sub.is_some() && ed, "Ungroup (expand subsystem)", "Ctrl+Shift+G") { act = Some(MenuAct::Ungroup); }
                match sub {
                    Some((_, true)) => {
                        if mi(ui, true, "Edit mask…", "Ctrl+M") { act = Some(MenuAct::Mask); }
                        if mi(ui, true, "Look under mask", "Ctrl+U") { act = Some(MenuAct::LookUnder); }
                    }
                    Some((_, false)) => {
                        if mi(ui, true, "Create mask…", "Ctrl+M") { act = Some(MenuAct::Mask); }
                        if mi(ui, true, "Open subsystem", "Double-click") { act = Some(MenuAct::Open); }
                        if mi(ui, true, "Open in new window", "") { act = Some(MenuAct::OpenWindow); }
                    }
                    None => {
                        if mi(ui, n_sel > 0 && ed, "Group and mask…", "Ctrl+M") { act = Some(MenuAct::Mask); }
                    }
                }
                if mi(ui, sub.is_some(), "Save to Library…", "") { act = Some(MenuAct::ToLibrary); }
                ui.separator();
                if mi(ui, n_sel == 1, "Block parameters…", "") { act = Some(MenuAct::Params); }
                if mi(ui, true, "Model settings…", "Ctrl+E") { act = Some(MenuAct::ModelSettings); }
            });
            bar_menu(ui, "Simulation", |ui| {
                if mi(ui, !running, "Run", "F5") {
                    self.run_requested = true;
                }
                if mi(ui, running, "Stop", "Esc") {
                    self.stop();
                }
                ui.separator();
                if mi(ui, true, "Stop time, time step and solver…", "") { act = Some(MenuAct::ModelSettings); }
            });
            bar_menu(ui, "Analyse", |ui| self.analyse_menu(ui, shared));
            // N8: KinetusLab is the main window: it opens the other windows and programs
            super::app_menus(ui, shared);
        });
        if let Some(a) = act {
            if let Some(s) = self.menu_act(a) {
                shared.status = s;
            }
        }
    }

    fn add_to_list(&mut self, shared: &mut Shared) {
        let Some(xml) = self.xml.clone() else { return };
        let to = shared.registry.dir.join(format!("{}{}", self.name, scape::FILE_SUFFIX));
        let own = self.file.as_ref() == Some(&to)
            || std::fs::read_to_string(&to).ok().and_then(|t| scape::from_json_notes(&t, &self.name).ok()).is_some_and(|(_, d, _)| d == self.diagram);
        let res = shared.registry.add(&self.name, &xml, None).and_then(|kept| {
            scape::save_file(&to, &self.name, &self.diagram)?;
            // this model's own earlier copy needs no backup
            Ok(if own {
                kept.iter().for_each(|k| { let _ = std::fs::remove_file(k); });
                vec![]
            } else {
                kept
            })
        });
        self.msg = Some(match res {
            Ok(kept) => (true, format!("Added '{}' to the system list{}", self.name, super::common::kept_text(&kept))),
            Err(e) => (false, format!("Could not save: {e}")),
        });
        shared.status = self.msg.as_ref().unwrap().1.clone();
    }

    fn library(&mut self, ui: &mut Ui, add_at: &mut Option<BType>) {
        let mut open_help = None;
        ui.heading("Library");
        ui.label(RichText::new("Drag a block onto the canvas (or click it). Drag from a port to another port to connect: \
                                square ports carry frames (physical), triangles carry signals.").small().weak());
        // search by block name or description (F70)
        ui.add(egui::TextEdit::singleline(&mut self.lib_filter).hint_text("🔍 Search blocks").desired_width(f32::INFINITY));
        // show one library at a time (Control is otherwise below the fold on a laptop)
        // one row of short labels, so no option wraps alone and reads as a heading (audit 2026-12-11 #7)
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = vec2(2.0, 2.0);
            ui.selectable_value(&mut self.lib_only, None, RichText::new("All").size(13.0)).on_hover_text("Show every library");
            for (k, (lib, tip, _)) in scape::LIBRARIES.iter().enumerate() {
                let col = lib_band(lib).0;
                let on = self.lib_only == Some(k);
                let short = if *lib == "Subsystems" { "Subsys." } else { *lib };
                let text = RichText::new(short).size(13.0).color(if on { col } else { ui.visuals().text_color() });
                if ui.selectable_label(on, text).on_hover_text(*tip).clicked() {
                    self.lib_only = if on { None } else { Some(k) };
                }
            }
            let (k, on) = (scape::LIBRARIES.len(), self.lib_only == Some(scape::LIBRARIES.len()));
            let text = RichText::new("Toolboxes").size(13.0).color(if on { sub_colour() } else { ui.visuals().text_color() });
            if ui.selectable_label(on, text).on_hover_text("Blocks that come in folders: ready-made ones and your own").clicked() {
                self.lib_only = if on { None } else { Some(k) };
            }
        });
        self.tools.keep_fresh(ui.ctx());
        let q = self.lib_filter.trim().to_lowercase();
        let hit = |t: &BType| q.is_empty() || t.label().to_lowercase().contains(&q) || t.tip().to_lowercase().contains(&q);
        // N6: two libraries, as Simscape Multibody and Simulink: MuJoCo (physical) and Control (signals)
        if self.lib_icons.is_empty() {
            self.lib_icons = [super::Icon::KinetusLab, super::Icon::Builder].iter()
                .map(|i| super::icon_texture(ui.ctx(), *i)).collect();
        }
        let icons = self.lib_icons.clone();
        egui::ScrollArea::vertical().id_salt("scape_lib").show(ui, |ui| {
            let mut any = false;
            // two columns of tiles when the panel is wide enough (audit 2026-12-11 #7): about half the
            // height, so the Control blocks are in view on a laptop; a name wraps to two lines
            // (the width is taken where the tiles go, inside the group's indent: a tile wider than that
            // would widen the panel every frame)
            let two = ui.available_width() >= 225.0;
            let help_at = std::cell::Cell::new(None::<BType>);
            let tile = |ui: &mut Ui, t: &BType, add_at: &mut Option<BType>, salt: &str, tile_w: f32| {
                let id = Id::new(("scape_lib", salt, t.label()));
                let r = lib_tile(ui, id, *t, |ui| {
                    let (r, _) = ui.allocate_exact_size(vec2(tile_w, 32.0), Sense::hover());
                    let p = ui.painter_at(r);
                    let kc = lib_colour(*t);
                    p.rect_filled(r, 4.0, blend(pal().canvas, kc, 0.13));
                    p.rect_stroke(r, 4.0, Stroke::new(1.0, kc), StrokeKind::Inside);
                    let icon = Rect::from_min_size(r.min + vec2(3.0, 4.0), vec2(if two { 28.0 } else { 34.0 }, 24.0));
                    if matches!(t, BType::Gain | BType::Sum) {
                        draw_body(&p, icon.shrink2(vec2(3.0, 1.0)), *t, false, 0.62, Color32::TRANSPARENT, Stroke::new(1.2, kc));
                    }
                    glyph(&p.with_clip_rect(icon.intersect(p.clip_rect())), &t.default_kind(), icon, 0.62, false);
                    let size = if two { 11.5 } else { 13.0 };
                    let wrap = r.right() - icon.right() - 8.0;
                    let g = tile_name(&p, t.label(), size, wrap);
                    p.galley(pos2(icon.right() + 5.0, r.center().y - g.size().y / 2.0), g, pal().ink);
                });
                let r = r.on_hover_text(format!("{}: {}\n\nRight-click: Help", t.label(), t.tip()));
                if r.clicked() {
                    *add_at = Some(*t);
                }
                // as Simulink's Library Browser: right-click ▸ Help for the block
                let tt = *t;
                r.context_menu(|ui| {
                    if ui.button(format!("? Help for {}", tt.label())).clicked() {
                        help_at.set(Some(tt));
                        ui.close();
                    }
                });
            };
            for (k, (lib, tip, groups)) in scape::LIBRARIES.iter().enumerate() {
                if self.lib_only.is_some_and(|only| only != k) && q.is_empty() {
                    continue;
                }
                let mut lists: Vec<(&str, Vec<&BType>)> = scape::LIBRARY.iter().filter(|(g, _)| groups.contains(g))
                    .map(|(g, items)| (*g, items.iter().filter(|t| hit(t)).collect::<Vec<_>>())).collect();
                // the Control library also lists the blocks that link it to MuJoCo
                if *lib == "Control" {
                    lists.push(("Connections to MuJoCo", scape::BRIDGES.iter().filter(|t| hit(t)).collect()));
                }
                lists.retain(|(_, l)| !l.is_empty());
                if lists.is_empty() {
                    continue;
                }
                any = true;
                // the library's band: its icon, name and colour
                let (col, tag, icon) = lib_band(lib);
                // a section title, not a button: a 3-px bar in the library's colour, no fill (audit #7)
                let head = egui::Frame::NONE.inner_margin(egui::Margin { left: 8, right: 4, top: 3, bottom: 3 }).show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.horizontal(|ui| {
                        if let Some(Some(t)) = icon.and_then(|i| icons.get(i)) {
                            ui.add(egui::Image::new(t).fit_to_exact_size(vec2(20.0, 20.0)));
                        }
                        ui.label(RichText::new(*lib).strong().size(15.0).color(col));
                        ui.label(RichText::new(tag).small().weak());
                    });
                }).response;
                ui.painter().rect_filled(Rect::from_min_size(head.rect.min, vec2(3.0, head.rect.height())), 1.0, col);
                head.on_hover_text(*tip);
                ui.add_space(2.0);
                for (group, shown) in lists {
                    egui::CollapsingHeader::new(RichText::new(group).strong()).id_salt(("scape_lib_group", *lib, group))
                        .default_open(true).open(if q.is_empty() { None } else { Some(true) }).show(ui, |ui| {
                        if two {
                            let w = ((ui.available_width() - 4.0) / 2.0 - 1.0).floor();
                            // a name with a word too long for half the panel ("Electromechanical") gets a whole row
                            let wide = |t: &BType| widest_word(ui.painter(), t.label(), 11.5) > w - 39.0;
                            let mut rows: Vec<(Vec<&BType>, bool)> = Vec::new();
                            for t in shown {
                                if wide(t) {
                                    rows.push((vec![t], true));
                                } else if let Some((row, _)) = rows.last_mut().filter(|(r, full)| !full && r.len() < 2) {
                                    row.push(t);
                                } else {
                                    rows.push((vec![t], false));
                                }
                            }
                            for (row, full) in rows {
                                ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 4.0;
                                    for t in row {
                                        tile(ui, t, add_at, lib, if full { 2.0 * w + 4.0 } else { w });
                                    }
                                });
                            }
                        } else {
                            let w = ui.available_width().min(200.0);
                            for t in shown {
                                tile(ui, t, add_at, lib, w);
                            }
                        }
                    });
                }
                ui.add_space(6.0);
            }
            if self.lib_only.is_none_or(|k| k == scape::LIBRARIES.len()) || !q.is_empty() {
                any |= self.toolbox_section(ui, &q, two);
            }
            if !any {
                ui.label(RichText::new("No block matches.").weak());
            }
            if let Some(t) = help_at.get() {
                open_help = Some(t);
            }
        });
        if let Some(t) = open_help {
            self.help.show(t);
        }
    }

    fn properties(&mut self, ui: &mut Ui, shared: &mut Shared) -> bool {
        let mut changed = false;
        // menu ▸ Block parameters… / Model settings…: bring the panel's top into view
        if std::mem::take(&mut self.scroll_props) {
            ui.scroll_to_cursor(Some(egui::Align::TOP));
        }
        // several blocks (F256): what can be done to all of them, and their names to edit one
        if self.multi.len() > 1 {
            let n = self.multi.len();
            ui.heading(format!("{n} blocks selected"));
            ui.label(RichText::new("Click a name to edit only that block.").small().weak());
            let names: Vec<(u32, String)> = self.multi.iter().filter_map(|id| self.cur().block(*id).map(|b| (*id, b.name.clone()))).collect();
            let mut pick = None;
            ui.horizontal_wrapped(|ui| {
                for (id, name) in &names {
                    if ui.link(name).clicked() {
                        pick = Some(*id);
                    }
                }
            });
            ui.add_space(6.0);
            let mut act = None;
            ui.horizontal_wrapped(|ui| {
                if ui.button("⧉ Group into subsystem").on_hover_text("Ctrl+G").clicked() {
                    act = Some(MenuAct::Group);
                }
                if ui.button(format!("⇄ Flip {n}")).on_hover_text("Ctrl+I").clicked() {
                    act = Some(MenuAct::Flip);
                }
                if ui.button("❐ Copy").on_hover_text("Ctrl+C (Ctrl+V pastes, also into another model)").clicked() {
                    act = Some(MenuAct::Copy);
                }
                if ui.button("⎘ Duplicate").on_hover_text("Copies of the blocks and the wires among them, next to them").clicked() {
                    act = Some(MenuAct::Duplicate);
                }
            });
            ui.add_space(4.0);
            if ui.button(format!("🗑 Delete {n} blocks")).on_hover_text("Delete  ·  Ctrl+Z undoes").clicked() {
                act = Some(MenuAct::Delete);
            }
            if let Some(id) = pick {
                self.multi.clear();
                self.sel = Some(Sel::Block(id));
            }
            if let Some(a) = act {
                if let Some(s) = self.menu_act(a) {
                    shared.status = s;
                }
                changed = true;
            }
            return changed;
        }
        let Some(Sel::Block(id)) = self.sel.clone() else {
            if let Some(Sel::Wire(i)) = self.sel {
                if let Some(w) = self.cur().wires.get(i) {
                    let n = |r: &PortRef| format!("{}.{}", self.cur().block(r.block).map(|b| b.name.as_str()).unwrap_or("?"), r.port);
                    ui.heading("Connection");
                    ui.label(format!("{}  →  {}", n(&w.a), n(&w.b)));
                    if ui.button("🗑 Delete connection").clicked() {
                        self.delete_selected();
                        changed = true;
                    }
                }
                return changed;
            }
            ui.heading("Model settings");
            // first for a model that uses a board: is it connected, and what to do next
            if self.diagram.has_arduino() {
                changed |= self.arduino_settings_ui(ui);
                ui.separator();
            }
            ui.label("Gravity [m/s²] (World coordinates)");
            ui.horizontal(|ui| {
                for v in self.diagram.gravity.iter_mut() {
                    changed |= ui.add(signed_drag(v).speed(0.05)).changed();
                }
            });
            ui.label(RichText::new("Stop time and time step h: in the toolbar.").small().weak());
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label("Integrator (mechanics)");
                egui::ComboBox::from_id_salt("integrator").selected_text(self.diagram.integrator.mjcf()).show_ui(ui, |ui| {
                    for (i, tip) in [(scape::Integrator::ImplicitFast, "first order; robust with stiff springs and dampers (default)"),
                                     (scape::Integrator::Rk4, "fourth order: the error falls 16× when h is halved; about 4× the cost")] {
                        changed |= ui.selectable_value(&mut self.diagram.integrator, i, i.mjcf()).on_hover_text(tip).changed();
                    }
                });
            });
            ui.label(RichText::new(match self.diagram.integrator {
                scape::Integrator::ImplicitFast => "implicitfast: first order (error ∝ h), robust with stiff springs and dampers.",
                scape::Integrator::Rk4 => "RK4: fourth order (error ∝ h⁴), about 4× the cost of a step; signal blocks unchanged.",
            }).small().weak());
            ui.add_space(4.0);
            ui.separator();
            changed |= self.model_params_ui(ui);
            ui.add_space(4.0);
            egui::CollapsingHeader::new(RichText::new("Tips").small()).id_salt("scape_tips").default_open(true).show(ui, |ui| {
                for line in ["• Click a block to edit it; drag its corner to resize it",
                             "• Type a block name on the empty canvas (or double-click it) to add it: Quick insert",
                             "• Drag the background to select blocks; wheel zooms, Space+drag pans, Space fits (as in Simulink)",
                             "• Angles in settings: degrees; signals: SI units", "• Help ▸ Keyboard shortcuts (or Keys) lists the keys"] {
                    ui.label(RichText::new(line).small().weak());
                }
            });
            return changed;
        };
        let Some(b) = self.cur().block(id).cloned() else { return false };
        let t = b.kind.btype();
        // ids are per level: a block inside a subsystem can have the id of one outside
        let mut at = self.path.clone();
        at.push(id);
        if self.edits_of.as_ref() != Some(&(at.clone(), t)) {
            self.edits.clear();
            self.edits_of = Some((at, t));
        }
        ui.horizontal(|ui| {
            ui.heading(t.label());
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.button("? Help").on_hover_text(format!("The full help page of the {} block: equation, ports, \
                    parameters, the matching Simulink block, models that use it  ·  F1", t.label())).clicked() {
                    self.help.show(t);
                }
            });
        });
        ui.label(RichText::new(t.tip()).small().weak());
        // a block resized with its corner handle can go back to its default size
        if let Some(s) = b.size {
            let mut reset = false;
            ui.horizontal(|ui| {
                ui.label(RichText::new(format!("Size {} × {} (dragged)", s[0], s[1])).small().weak());
                reset = ui.small_button("Default size").clicked();
            });
            if reset {
                if let Some(bm) = self.cur_mut().block_mut(id) {
                    bm.size = None;
                }
            }
        }
        // name (applied when valid and unique)
        let key = (id, "name");
        let mut text = self.edits.get(&key).cloned().unwrap_or_else(|| b.name.clone());
        ui.horizontal(|ui| {
            ui.label("Name");
            let w = name_width(&text).min(ui.available_width() - 8.0);
            let ro = self.locked();
            let r = ui.add_enabled(!ro, egui::TextEdit::singleline(&mut text).desired_width(w));
            let r = if ro { r.on_disabled_hover_text("🔒 A read-only example: 💾 Save as… your own copy to rename blocks") } else { r };
            if r.changed() {
                let unique = self.cur().blocks.iter().all(|o| o.id == id || o.name != text);
                if builder::valid_name(&text) && unique {
                    let plots = self.styled_plots();
                    let old = std::mem::replace(&mut self.cur_mut().block_mut(id).unwrap().name, text.clone());
                    // the mask around it finds the fields it sets by the block's name
                    if let Some((sid, up)) = self.path.clone().split_last() {
                        if let Some(BKind::Subsystem { mask: Some(m), .. }) = self.diagram.at_path_mut(up).and_then(|d| d.block_mut(*sid)).map(|b| &mut b.kind) {
                            for t in m.params.iter_mut().flat_map(|p| &mut p.targets).filter(|t| t.block == old) {
                                t.block = text.clone();
                            }
                        }
                    }
                    if b.kind.is_port() && !self.path.is_empty() {
                        let (up, sid) = (self.path[..self.path.len() - 1].to_vec(), *self.path.last().unwrap());
                        if let Some(parent) = self.diagram.at_path_mut(&up) {
                            for w in parent.wires.iter_mut() {
                                for r in [&mut w.a, &mut w.b] {
                                    if r.block == sid && r.port == old {
                                        r.port = text.clone();
                                    }
                                }
                            }
                        }
                    }
                    self.carry_plots(plots, |p| p.to_vec());
                    changed = true;
                }
            }
        });
        let unique = self.cur().blocks.iter().all(|o| o.id == id || o.name != text);
        if !builder::valid_name(&text) || !unique {
            ui.colored_label(pal().bad, if unique { "letters, digits and _, starting with a letter" } else { "another block has this name" });
        }
        self.edits.insert(key, text);
        ui.separator();
        let mut kind = b.kind.clone();
        let mut unit = b.unit.clone();
        let ports_before = kind.ports();
        let mut poly_edit: Option<(&'static str, String)> = None;
        // what is wrong with a coefficient field as it is typed
        let mut poly_err: Option<String> = None;
        // 1 open the subsystem in a tab (look under mask), 2 ungroup it, 3 edit / create its mask
        let mut sub_act: Option<u8> = None;
        // a block under a mask: which of its fields the mask sets; its parameters can be used in expressions
        let mut vars: Vec<(String, f64)> = vec![];
        if !self.path.is_empty() {
            let up = &self.path[..self.path.len() - 1];
            if let Some(m) = self.diagram.at_path(up).and_then(|d| d.mask_of(*self.path.last().unwrap())) {
                vars = m.vars();
                if !vars.is_empty() {
                    let names: Vec<&str> = vars.iter().map(|(n, _)| n.as_str()).collect();
                    ui.label(RichText::new(format!("Fields can use the mask's parameters: {} (e.g. -{}/2).", names.join(", "), names[0]))
                        .small().weak());
                }
                let fields = scape::mask_fields(&b.kind);
                let mut set: Vec<String> = vec![];
                for p in &m.params {
                    for t in p.targets.iter().filter(|t| t.block == b.name) {
                        let l = fields.iter().find(|f| f.key == t.field).map(|f| f.label.clone()).unwrap_or_else(|| t.field.clone());
                        set.push(format!("{l} ← {}", p.name));
                    }
                }
                if !set.is_empty() {
                    ui.label(RichText::new(format!("🎭 Set by the mask: {}. Editing it here changes the mask parameter.", set.join(", ")))
                        .small().color(pal().warn));
                }
            }
            // the masks further out (an inner name wins over an outer one)
            for k in (1..self.path.len()).rev() {
                if let Some(m) = self.diagram.at_path(&self.path[..k - 1]).and_then(|d| d.mask_of(self.path[k - 1])) {
                    vars.extend(m.vars());
                }
            }
        }
        let model_vars = self.diagram.param_vars();
        let board = crate::arduino::pins(&self.diagram.arduino.board);
        if !model_vars.is_empty() && !scape::mask_fields(&b.kind).is_empty() {
            let names: Vec<&str> = model_vars.iter().map(|(n, _)| n.as_str()).collect();
            ui.label(RichText::new(format!("Fields can use the model parameters: {} (Model settings).", names.join(", "))).small().weak());
        }
        vars.extend(model_vars);
        let mut exprs = b.exprs.clone();
        let mut expr_err: Option<String> = None;
        // an Electrical block shows its circuit's equations (the whole model's circuit, as it runs)
        let circuit_eq: Option<Result<Vec<String>, String>> = b.kind.btype().is_electrical().then(|| {
            let d = &self.diagram;
            let flat = if d.needs_flatten() { d.flat_names().0 } else { d.clone() };
            match flat.circuit() {
                Ok(Some((c, _))) => {
                    let mut eq = c.equations();
                    // a constant source's value (its symbol above stands for that number)
                    for ((id, port, unit), name) in c.inputs.iter().zip(&c.input_names) {
                        if let Some(v) = flat.block(*id).and_then(|b| b.kind.fixed_source()) {
                            eq.push(format!("{name}.{port} = {} {unit} (constant)", crate::core::fmt(v)));
                        }
                    }
                    Ok(eq)
                }
                Ok(None) => Ok(vec![]),
                Err(e) => Err(e.msg),
            }
        });
        // the second column wraps inside the panel (a long line widened the panel past its edge, F257)
        let col_w = (ui.available_width() - 130.0).max(140.0);
        let mut edit_julia = None;
        let closes = self.path.is_empty() && self.loops.contains(&b.name);
        egui::Grid::new(("scape_props", id)).num_columns(2).spacing([10.0, 6.0]).max_col_width(col_w).show(ui, |ui| {
            let mut n = |ui: &mut Ui, label: &str, v: &mut f64, speed: f64, unit: &str| {
                ui.label(scape::shown_label(label));
                let r = expr_drag(ui, v, speed, unit, scape::expr_key(label), &mut exprs, &mut expr_err, &vars);
                ui.end_row();
                r
            };
            match &mut kind {
                BKind::World => {
                    ui.label(RichText::new("Fixed. Gravity is in the model settings (click the background).").small().weak());
                    ui.end_row();
                }
                BKind::Transform { t, axis, angle } => {
                    changed |= n(ui, "Translation x", &mut t[0], 0.01, "m");
                    changed |= n(ui, "Translation y", &mut t[1], 0.01, "m");
                    changed |= n(ui, "Translation z", &mut t[2], 0.01, "m");
                    ui.label("Rotation axis");
                    changed |= axis_combo(ui, ("tr_ax", id), axis);
                    ui.end_row();
                    changed |= n(ui, "Rotation angle", angle, 1.0, "°");
                }
                BKind::Solid { shape, size, mass, inertia, color } => {
                    ui.label("Shape");
                    egui::ComboBox::from_id_salt(("shape", id)).selected_text(shape.label()).show_ui(ui, |ui| {
                        for s in Shape::ALL {
                            changed |= ui.selectable_value(shape, s, s.label()).changed();
                        }
                    });
                    ui.end_row();
                    for (i, d) in shape.dims().iter().enumerate() {
                        changed |= n(ui, d, &mut size[i], 0.005, "m");
                    }
                    changed |= n(ui, "Mass", mass, 0.01, "kg");
                    if *mass == 0.0 {
                        ui.label("");
                        ui.label(RichText::new("0 kg: look only (adds no mass or inertia)").small().weak());
                        ui.end_row();
                    }
                    ui.label("Inertia");
                    let cur = match inertia { Inertia::FromShape => 0, Inertia::PointMass => 1, Inertia::Custom(_) => 2 };
                    let mut sel = cur;
                    egui::ComboBox::from_id_salt(("inertia", id)).selected_text(["From shape (uniform)", "Point mass", "Custom"][cur]).show_ui(ui, |ui| {
                        ui.selectable_value(&mut sel, 0, "From shape (uniform)");
                        ui.selectable_value(&mut sel, 1, "Point mass");
                        ui.selectable_value(&mut sel, 2, "Custom");
                    });
                    ui.end_row();
                    if sel != cur {
                        *inertia = match sel { 0 => Inertia::FromShape, 1 => Inertia::PointMass, _ => Inertia::Custom([0.01; 3]) };
                        changed = true;
                    }
                    if let Inertia::Custom(i) = inertia {
                        changed |= n(ui, "Ixx", &mut i[0], 0.0001, "kg·m²");
                        changed |= n(ui, "Iyy", &mut i[1], 0.0001, "kg·m²");
                        changed |= n(ui, "Izz", &mut i[2], 0.0001, "kg·m²");
                    }
                    ui.label("Colour");
                    changed |= egui::color_picker::color_edit_button_rgb(ui, color).changed();
                    ui.end_row();
                }
                BKind::Revolute(j) | BKind::Prismatic(j) => {
                    let rev = t == BType::Revolute;
                    if closes {
                        ui.label(RichText::new("Closes a loop").small().weak()).on_hover_text(
                            "This joint closes a loop of the mechanism: it is a constraint in MuJoCo, and its angle follows from \
                             the other joints. Its initial position and velocity are not used.");
                        ui.end_row();
                    }
                    let (pu, vu, ku, cu) = if rev { ("°", "°/s", "N·m/rad", "N·m·s/rad") } else { ("m", "m/s", "N/m", "N·s/m") };
                    ui.label(if rev { "Rotation axis (in B)" } else { "Motion axis (in B)" });
                    changed |= axis_combo(ui, ("j_ax", id), &mut j.axis);
                    ui.end_row();
                    changed |= n(ui, "Spring stiffness", &mut j.k, 0.1, ku);
                    changed |= n(ui, "Damping", &mut j.c, 0.01, cu);
                    changed |= n(ui, "Spring equilibrium", &mut j.q_eq, if rev { 1.0 } else { 0.01 }, pu);
                    changed |= n(ui, "Initial position", &mut j.q0, if rev { 1.0 } else { 0.01 }, pu);
                    changed |= n(ui, "Initial velocity", &mut j.v0, if rev { 1.0 } else { 0.01 }, vu);
                    let fu = if rev { "N·m" } else { "N" };
                    changed |= n(ui, "Coulomb friction", &mut j.friction, if rev { 0.01 } else { 0.1 }, fu);
                    ui.label("End stops");
                    if ui.checkbox(&mut j.limited, "limited").on_hover_text("The joint stops at the range (a MuJoCo joint limit, \
                        without contacts)").changed() {
                        if j.limited && j.range == [0.0, 0.0] {
                            j.range = if rev { [-90.0, 90.0] } else { [-0.5, 0.5] };
                        }
                        changed = true;
                    }
                    ui.end_row();
                    if j.limited {
                        changed |= n(ui, "Range from", &mut j.range[0], if rev { 1.0 } else { 0.01 }, pu);
                        changed |= n(ui, "Range to", &mut j.range[1], if rev { 1.0 } else { 0.01 }, pu);
                        if j.stops().is_none() {
                            ui.label("");
                            ui.label(RichText::new("'from' must be below 'to': no stops").small().color(pal().warn));
                            ui.end_row();
                        }
                    }
                    if !rev {
                        changed |= n(ui, "Track ends at ±", &mut j.track, 0.01, pu);
                        j.track = j.track.max(0.0);
                    }
                    ui.label("Actuation");
                    changed |= ui.checkbox(&mut j.actuated, if rev { "torque input t [N·m]" } else { "force input f [N]" }).changed();
                    ui.end_row();
                    if j.actuated {
                        ui.label(if rev { "Torque limit" } else { "Force limit" });
                        ui.horizontal(|ui| {
                            let mut on = j.force_limit.is_some();
                            if ui.checkbox(&mut on, "±").on_hover_text("The motor's output is clipped to ± this \
                                (MuJoCo forcerange); the input signal is not").changed() {
                                j.force_limit = on.then_some(if rev { 1.0 } else { 10.0 });
                                changed = true;
                            }
                            if let Some(f) = j.force_limit.as_mut() {
                                // an expression field too, so a mask parameter can set it (F168)
                                changed |= expr_drag(ui, f, 0.1, fu, if rev { "Torque limit" } else { "Force limit" },
                                                     &mut exprs, &mut expr_err, &vars);
                                *f = f.max(0.0);
                            }
                        });
                        ui.end_row();
                    }
                    ui.label("Sensing");
                    ui.vertical(|ui| {
                        changed |= ui.checkbox(&mut j.sense_q, if rev { "angle q [rad]" } else { "position p [m]" }).changed();
                        changed |= ui.checkbox(&mut j.sense_v, if rev { "rate w [rad/s]" } else { "velocity v [m/s]" }).changed();
                    });
                    ui.end_row();
                }
                BKind::Spherical { c } => changed |= n(ui, "Damping", c, 0.01, "N·m·s/rad"),
                BKind::Free => {
                    ui.label(RichText::new("No parameters: the follower moves freely under gravity and forces.").small().weak());
                    ui.end_row();
                }
                BKind::SpringDamper { k, c, l0 } => {
                    changed |= n(ui, "Stiffness", k, 0.5, "N/m");
                    changed |= n(ui, "Damping", c, 0.05, "N·s/m");
                    changed |= n(ui, "Rest length (0 = at q = 0)", l0, 0.01, "m");
                }
                BKind::Force { dir, body, torque } => {
                    ui.label("Applies");
                    ui.horizontal(|ui| {
                        changed |= ui.radio_value(torque, false, "Force [N]").changed();
                        changed |= ui.radio_value(torque, true, "Torque [N·m]").on_hover_text("A torque about the \
                            direction (right-hand rule), e.g. a rotor's drag torque on the drone body").changed();
                    });
                    ui.end_row();
                    ui.label(if *body { "Direction (frame)" } else { "Direction (World)" });
                    changed |= axis_combo(ui, ("f_dir", id), dir);
                    ui.end_row();
                    ui.label("");
                    changed |= ui.checkbox(body, "turns with the body").on_hover_text("Off: the force keeps its World \
                        direction however the body turns. On: it acts along the connected frame's own axis and turns with \
                        it, as a rotor's thrust (MuJoCo: a site motor without refsite).").changed();
                    ui.end_row();
                }
                BKind::Sensor { rotation } => {
                    ui.label("Orientation");
                    changed |= ui.checkbox(rotation, "roll, pitch, yaw [rad]").on_hover_text("Adds the outputs roll, \
                        pitch and yaw: the frame's orientation in the World as ZYX Euler angles (yaw about z, then pitch \
                        about the new y, then roll about the new x; MATLAB's quat2eul). Pitch must stay within ±90°.").changed();
                    ui.end_row();
                    ui.label("");
                    ui.label(RichText::new("Outputs x, y, z of the connected frame in World coordinates [m].").small().weak());
                    ui.end_row();
                }
                BKind::Constant { v } => changed |= n(ui, "Value", v, 0.01, &unit),
                BKind::Step { t0, y0, y1 } => {
                    changed |= n(ui, "Step time", t0, 0.05, "s");
                    changed |= n(ui, "Initial value", y0, 0.01, &unit);
                    changed |= n(ui, "Final value", y1, 0.01, &unit);
                }
                BKind::Sine { amp, freq, phase, bias } => {
                    changed |= n(ui, "Amplitude", amp, 0.01, &unit);
                    changed |= n(ui, "Frequency f", freq, 0.01, "Hz");
                    ui.label("");
                    ui.label(RichText::new(format!("ω = 2πf = {} rad/s (Simulink's Sine Wave takes ω in rad/s)",
                                                   crate::core::fmt(2.0 * std::f64::consts::PI * *freq))).small().weak());
                    ui.end_row();
                    changed |= n(ui, "Phase", phase, 1.0, "°");
                    ui.label("");
                    ui.label(RichText::new(format!("= {} rad", crate::core::fmt(phase.to_radians()))).small().weak());
                    ui.end_row();
                    changed |= n(ui, "Bias", bias, 0.01, &unit);
                }
                BKind::Ramp { t0, slope } => {
                    changed |= n(ui, "Start time", t0, 0.05, "s");
                    changed |= n(ui, "Slope", slope, 0.01, "/s");
                }
                BKind::SigGen { wave, amp, freq, bias } => {
                    ui.label("Wave");
                    egui::ComboBox::from_id_salt(("siggen_wave", id)).selected_text(wave.label()).show_ui(ui, |ui| {
                        for w in scape::Wave::ALL {
                            changed |= ui.selectable_value(wave, w, w.label()).changed();
                        }
                    });
                    ui.end_row();
                    changed |= n(ui, "Amplitude", amp, 0.01, &unit);
                    changed |= n(ui, "Frequency f", freq, 0.01, "Hz");
                    ui.label("");
                    ui.label(RichText::new(format!("period {} s, ω = 2πf = {} rad/s", crate::core::fmt(1.0 / *freq),
                                                   crate::core::fmt(2.0 * std::f64::consts::PI * *freq))).small().weak());
                    ui.end_row();
                    changed |= n(ui, "Bias", bias, 0.01, &unit);
                }
                BKind::Gain { k } => changed |= n(ui, "Gain k", k, 0.05, ""),
                BKind::Sum { signs } => {
                    ui.label("Signs");
                    changed |= ui.add(egui::TextEdit::singleline(signs).desired_width(80.0)).on_hover_text("One + or - per input, e.g. +- or ++-").changed();
                    ui.end_row();
                }
                BKind::Pid { kp, ki, kd, n: nf, lo, hi } => {
                    changed |= n(ui, "Proportional Kp", kp, 0.1, "");
                    changed |= n(ui, "Integral Ki", ki, 0.1, "");
                    changed |= n(ui, "Derivative Kd", kd, 0.05, "");
                    changed |= n(ui, "Filter coefficient N", nf, 1.0, "rad/s");
                    changed |= n(ui, "Output lower limit (equal = off)", lo, 0.1, "");
                    changed |= n(ui, "Output upper limit (equal = off)", hi, 0.1, "");
                    ui.label("");
                    // the block's description above already explains D on e (audit: the note was shown twice)
                    ui.label(RichText::new("ⓘ limits and filter").small().weak())
                        .on_hover_text("u = Kp·e + Ki∫e + Kd·N(e − filtered e), Simulink's parallel form. The output limits \
                                        apply when lower < upper (equal = off), with anti-windup.");
                    ui.end_row();
                }
                BKind::Integrator { x0 } => changed |= n(ui, "Initial condition", x0, 0.01, ""),
                BKind::Resistor { r } => changed |= n(ui, "Resistance", r, 1.0, "Ω"),
                BKind::Capacitor { c, v0 } => {
                    changed |= n(ui, "Capacitance", c, 1e-4, "F");
                    changed |= n(ui, "Initial voltage", v0, 0.1, "V");
                }
                BKind::Inductor { l, i0 } => {
                    changed |= n(ui, "Inductance", l, 1e-3, "H");
                    changed |= n(ui, "Initial current", i0, 0.01, "A");
                }
                BKind::ArduinoAnalogIn { pin } | BKind::ArduinoDigitalIn { pin } | BKind::ArduinoDigitalOut { pin } | BKind::ArduinoPwm { pin } => {
                    let pins: &[u8] = match t { BType::AnalogIn => board.analog, BType::Pwm => board.pwm, _ => board.digital };
                    let name = |p: u8| arduino_pin(t, p);
                    ui.label("Pin");
                    egui::ComboBox::from_id_salt(("arduino_pin", id)).selected_text(name(*pin)).show_ui(ui, |ui| {
                        for &p in pins {
                            changed |= ui.selectable_value(pin, p, name(p)).changed();
                        }
                    }).response.on_hover_text(match t {
                        BType::AnalogIn => format!("The analog inputs of {}", board.name),
                        BType::Pwm => format!("The pins with PWM, marked ~ on the board ({} on {})", crate::arduino::pin_list(board.pwm), board.name),
                        _ => format!("The digital pins of {} (0 and 1 carry the USB serial)", board.name),
                    } + ". Another board: Model settings ▸ Arduino ▸ Board");
                    ui.end_row();
                    ui.label("");
                    ui.label(RichText::new(arduino_note(t)).small().weak());
                    ui.end_row();
                }
                BKind::ArduinoMotor { pin_a, pin_b, supply } => {
                    let (a, b) = (*pin_a, *pin_b);
                    for (label, salt, pin, other) in [("Input A", "arduino_mot_a", pin_a, b), ("Input B", "arduino_mot_b", pin_b, a)] {
                        ui.label(label);
                        egui::ComboBox::from_id_salt((salt, id)).selected_text(format!("~{pin}")).show_ui(ui, |ui| {
                            for &p in board.pwm.iter().filter(|p| **p != other) {
                                changed |= ui.selectable_value(pin, p, format!("~{p}")).changed();
                            }
                        }).response.on_hover_text(format!("The driver's input: a pin with PWM ({} on {}). MinSegMega motor 1: A = 44, B = 45; \
                                                           MinSeg M2V5: A = 7, B = 6", crate::arduino::pin_list(board.pwm), board.name));
                        ui.end_row();
                    }
                    changed |= n(ui, "Supply voltage", supply, 0.1, "V");
                    ui.label("");
                    ui.label(RichText::new(arduino_note(t)).small().weak());
                    ui.end_row();
                }
                BKind::ArduinoImu { signal } => {
                    ui.label("Signal");
                    egui::ComboBox::from_id_salt(("arduino_imu", id)).selected_text(signal.label()).show_ui(ui, |ui| {
                        for s in crate::arduino::ImuSignal::ALL {
                            changed |= ui.selectable_value(signal, s, format!("{} [{}]", s.label(), s.unit())).changed();
                        }
                    }).response.on_hover_text("The axes x, y, z are printed on the sensor's board");
                    ui.end_row();
                    ui.label("");
                    ui.label(RichText::new(arduino_note(t)).small().weak());
                    ui.end_row();
                }
                BKind::ArduinoEncoder { pin_a, pin_b } => {
                    ui.label("Channel A");
                    egui::ComboBox::from_id_salt(("arduino_enc_a", id)).selected_text(format!("D{pin_a}")).show_ui(ui, |ui| {
                        for &p in board.interrupt {
                            changed |= ui.selectable_value(pin_a, p, format!("D{p}")).changed();
                        }
                    }).response.on_hover_text(format!("Channel A needs a pin with an interrupt: {} on {}", crate::arduino::pin_list(board.interrupt), board.name));
                    ui.end_row();
                    ui.label("Channel B");
                    egui::ComboBox::from_id_salt(("arduino_enc_b", id)).selected_text(format!("D{pin_b}")).show_ui(ui, |ui| {
                        for &p in board.digital.iter().filter(|p| **p != *pin_a) {
                            changed |= ui.selectable_value(pin_b, p, format!("D{p}")).changed();
                        }
                    }).response.on_hover_text("Channel B: any other digital pin. On an interrupt pin too it counts 4 per line, else 2");
                    ui.end_row();
                    if *pin_b == *pin_a {
                        *pin_b = if *pin_a == 2 { 3 } else { 2 };
                        changed = true;
                    }
                    ui.label("");
                    ui.label(RichText::new(arduino_note(t)).small().weak());
                    ui.end_row();
                }
                BKind::EmConverter { k } => {
                    changed |= n(ui, "Constant K", k, 0.005, "V·s/rad");
                    ui.label("");
                    ui.label(RichText::new("Back-EMF v = K·w, torque t = K·i (K in V·s/rad = N·m/A). Wire the joint's speed to w \
                                            and t to its torque input; the rotor's inertia and friction are the joint's.").small().weak());
                    ui.end_row();
                }
                BKind::VoltageSource { input, value } | BKind::CurrentSource { input, value } => {
                    let (sym, u) = if t == BType::VoltageSource { ("v", "V") } else { ("i", "A") };
                    ui.label("Value from");
                    egui::ComboBox::from_id_salt(("source_from", id))
                        .selected_text(if *input { format!("input {sym}") } else { "constant".to_string() }).show_ui(ui, |ui| {
                        changed |= ui.selectable_value(input, true, format!("input {sym}")).on_hover_text("A signal sets it: wire a Step, Signal Generator or controller to its input").changed();
                        changed |= ui.selectable_value(input, false, "constant").on_hover_text("A fixed value (a battery, a DC supply); no input port").changed();
                    });
                    ui.end_row();
                    if !*input {
                        changed |= n(ui, if u == "V" { "Voltage" } else { "Current" }, value, 0.1, u);
                    }
                }
                BKind::ElecRef | BKind::VoltageSensor | BKind::CurrentSensor => {}
                BKind::TransferFcn { num, den } => {
                    for (field, v) in [("num", &*num), ("den", &*den)] {
                        let key = (id, if field == "num" { "num" } else { "den" });
                        let mut s = self.edits.get(&key).cloned().unwrap_or_else(|| coef_text(&b, field, v, &vars));
                        ui.label(if field == "num" { "Numerator" } else { "Denominator" });
                        if ui.add(egui::TextEdit::singleline(&mut s).desired_width(150.0))
                            .on_hover_text("Coefficients in descending powers of s, e.g. 1 2 5 for s² + 2s + 5. A coefficient can be an expression \
                                            without spaces, also of parameters: 1 2*z*wn wn^2").changed() {
                            poly_edit = Some((key.1, s.clone()));
                        }
                        if let Err(e) = parse_coefs(&s, &vars) {
                            poly_err = Some(format!("{}: {e}; the block keeps {}", if field == "num" { "Numerator" } else { "Denominator" }, poly_text(v)));
                        }
                        ui.end_row();
                        self.edits.insert(key, s);
                    }
                }
                BKind::Saturation { lo, hi } => {
                    changed |= n(ui, "Lower limit", lo, 0.1, "");
                    changed |= n(ui, "Upper limit", hi, 0.1, "");
                }
                BKind::StopSim { limit } => {
                    changed |= n(ui, "Limit", limit, 0.05, "");
                    ui.label("");
                    ui.label(RichText::new("The run ends when |u| is above the limit (0: at any input that is not zero). On an Arduino run \
                                            every output is switched off.").small().weak());
                    ui.end_row();
                }
                BKind::Relay { on, off, y_on, y_off } => {
                    changed |= n(ui, "Switch-on point", on, 0.01, "");
                    changed |= n(ui, "Switch-off point", off, 0.01, "");
                    changed |= n(ui, "Output when on", y_on, 0.1, "");
                    changed |= n(ui, "Output when off", y_off, 0.1, "");
                    ui.label("");
                    ui.label(RichText::new("On when u ≥ switch-on point, off when u ≤ switch-off point, unchanged in between (hysteresis). Starts off.").small().weak());
                    ui.end_row();
                }
                BKind::LeadLag { k, z, p } => {
                    changed |= n(ui, "Gain k", k, 0.05, "");
                    changed |= n(ui, "Zero z", z, 0.1, "rad/s");
                    changed |= n(ui, "Pole p", p, 0.1, "rad/s");
                    ui.label("");
                    let what = if *z < *p { format!("lead: up to {:.1}° of phase at ω = {:.3} rad/s", (((*p / *z).sqrt() - (*z / *p).sqrt()) / 2.0).atan().to_degrees(), (*z * *p).sqrt()) }
                               else if *z > *p { format!("lag: low-frequency gain k, high-frequency gain k·p/z = {:.3}", *k * *p / *z) }
                               else { "z = p: a plain gain".to_string() };
                    ui.label(RichText::new(format!("C(s) = k·(s/z + 1)/(s/p + 1); {what}")).small().weak());
                    ui.end_row();
                }
                BKind::StateFeedback { k: gains, nbar } => {
                    changed |= n(ui, "Reference gain N", nbar, 0.1, "");
                    ui.label("States");
                    let mut cnt = gains.len() as u32;
                    if ui.add(egui::Slider::new(&mut cnt, 1..=8)).on_hover_text("Number of state inputs x1 … xn").changed() {
                        gains.resize(cnt as usize, 0.0);
                        changed = true;
                    }
                    ui.end_row();
                    for (i, g) in gains.iter_mut().enumerate() {
                        changed |= n(ui, &format!("Gain k{}", i + 1), g, 0.1, "");
                    }
                    ui.label("");
                    ui.label(RichText::new("u = N·r − (k1·x1 + … + kn·xn). The gains follow the order of the x inputs (the canvas shows the \
                                            signal at each). ⚙ Design K (LQR)… below computes K = lqr(A, B, Q, R) and N from the model.").small().weak());
                    ui.end_row();
                }
                BKind::Mpc(m) => {
                    for (field, v) in [("mnum", &m.num), ("mden", &m.den)] {
                        let key = (id, field);
                        let mut txt = self.edits.get(&key).cloned().unwrap_or_else(|| coef_text(&b, &field[1..], v, &vars));
                        ui.label(if field == "mnum" { "Model numerator" } else { "Model denominator" });
                        if ui.add(egui::TextEdit::singleline(&mut txt).desired_width(150.0))
                            .on_hover_text("The controller's model of the plant G(s), coefficients in descending powers of s").changed() {
                            poly_edit = Some((field, txt.clone()));
                        }
                        if let Err(e) = parse_coefs(&txt, &vars) {
                            poly_err = Some(format!("Model {}: {e}; the block keeps {}", if field == "mnum" { "numerator" } else { "denominator" }, poly_text(v)));
                        }
                        ui.end_row();
                        self.edits.insert(key, txt);
                    }
                    changed |= n(ui, "Sample time", &mut m.ts, 0.005, "s");
                    ui.label("Prediction horizon");
                    changed |= ui.add(egui::DragValue::new(&mut m.np).range(1..=2000).suffix(" samples")).changed();
                    ui.end_row();
                    ui.label("Control horizon");
                    changed |= ui.add(egui::DragValue::new(&mut m.nc).range(1..=50).suffix(" moves")).changed();
                    ui.end_row();
                    changed |= n(ui, "Tracking weight Q", &mut m.q, 0.1, "");
                    changed |= n(ui, "Move weight R", &mut m.r, 0.001, "");
                    changed |= n(ui, "Input lower limit", &mut m.lo, 0.1, "");
                    changed |= n(ui, "Input upper limit", &mut m.hi, 0.1, "");
                    ui.label("");
                    let horizon = m.np as f64 * m.ts;
                    ui.label(RichText::new(format!("Every {:.3} s: predict {:.2} s ahead with the model, choose {} moves minimising \
                                                    Q·Σ(ref − ŷ)² + R·ΣΔu² within the limits (none when lower ≥ upper), apply the first. \
                                                    The model's error now is treated as a constant output disturbance (no steady-state offset).",
                                                   m.ts, horizon, m.nc)).small().weak());
                    ui.end_row();
                }
                BKind::StateMpc(m) => {
                    let nst = m.b.len();
                    for (field, label, text, tip) in [
                        ("sA", "Model A", mat_text(&coef_texts(&b, "a", &m.a, &vars), nst), "x' = A x + B u: A row by row, rows separated by ; (e.g. 0 1; 0 -2)"),
                        ("sB", "Model B", coef_text(&b, "b", &m.b, &vars), "B: one number per state; the number of states n is its length"),
                        ("sQ", "State weights Q", coef_text(&b, "q", &m.q, &vars), "The diagonal of Q: one weight per state (the first state is taken to ref, the others to 0)"),
                    ] {
                        let key = (id, field);
                        let mut txt = self.edits.get(&key).cloned().unwrap_or(text);
                        ui.label(label);
                        if ui.add(egui::TextEdit::singleline(&mut txt).desired_width(170.0)).on_hover_text(tip).changed() {
                            poly_edit = Some((field, txt.clone()));
                        }
                        if let Err(e) = parse_nums(&txt.replace(';', " "), &vars) {
                            poly_err = Some(format!("{label}: {e}; the block keeps its last values"));
                        } else if field == "sA" && parse_matrix(&txt, &vars).is_none() {
                            poly_err = Some("Model A: every row needs the same number of entries; the block keeps its last values".into());
                        }
                        ui.end_row();
                        self.edits.insert(key, txt);
                    }
                    changed |= n(ui, "Sample time", &mut m.ts, 0.005, "s");
                    ui.label("Prediction horizon");
                    changed |= ui.add(egui::DragValue::new(&mut m.np).range(1..=500).suffix(" samples")).changed();
                    ui.end_row();
                    ui.label("Control horizon");
                    changed |= ui.add(egui::DragValue::new(&mut m.nc).range(1..=50).suffix(" moves")).changed();
                    ui.end_row();
                    changed |= n(ui, "Input weight r", &mut m.r, 0.01, "");
                    changed |= n(ui, "Move weight rd", &mut m.rd, 0.01, "");
                    changed |= n(ui, "Input lower limit", &mut m.lo, 0.1, "");
                    changed |= n(ui, "Input upper limit", &mut m.hi, 0.1, "");
                    ui.label("Tube MPC");
                    changed |= ui.checkbox(&mut m.tube, "plan for the nominal model, add −K(x − z)")
                        .on_hover_text("Robust (tube) MPC: the plan is made for the model's own nominal state z with the limits \
                                        tightened, and the feedback K = dlqr(A, B, Q, ρ·r) keeps the real state x near z").changed();
                    ui.end_row();
                    if m.tube {
                        changed |= n(ui, "Tube: limit tightening", &mut m.margin, 0.01, "");
                        changed |= n(ui, "Tube: feedback weight factor ρ", &mut m.rho, 0.01, "");
                    }
                    ui.label("");
                    let horizon = m.np as f64 * m.ts;
                    let mut t = format!("Every {} s: predict {} s ahead with the model and choose {} moves minimising \
                                         Σ(x − x_ref)ᵀQ(x − x_ref) + r·Σu² + rd·ΣΔu² (terminal weight from dlqr) within the limits \
                                         (none when lower ≥ upper); x_ref = (ref, 0, …, 0). The first move is applied.",
                                        crate::core::fmt(m.ts), crate::core::fmt(horizon), m.nc);
                    if m.tube {
                        match scape::smpc_design(m, self.diagram.timestep.max(1e-6)) {
                            Ok(d) => t += &format!(" Tube: the plan stays within [{}, {}]; u = v − K(x − z), K = [{}].",
                                                   crate::core::fmt(d.vlo), crate::core::fmt(d.vhi),
                                                   d.k.iter().map(|v| crate::core::fmt_sig4(*v)).collect::<Vec<_>>().join(", ")),
                            Err(e) => t += &format!(" ✖ {e}"),
                        }
                    }
                    ui.label(RichText::new(t).small().weak());
                    ui.end_row();
                }
                BKind::Subsystem { mask: Some(_), .. } => {
                    ui.end_row();
                }
                BKind::Subsystem { inner, mask: None } => {
                    let ports = b.kind.ports();
                    let list = |k: PortKind| ports.iter().filter(|p| p.kind == k).map(|p| p.name.as_str()).collect::<Vec<_>>().join(", ");
                    ui.label("Contains");
                    ui.label(format!("{} blocks", inner.blocks.iter().filter(|x| !x.kind.is_port()).count()));
                    ui.end_row();
                    for (k, what) in [(PortKind::In, "Inputs"), (PortKind::Out, "Outputs"), (PortKind::Frame, "Frame ports")] {
                        let l = list(k);
                        if !l.is_empty() {
                            ui.label(what);
                            ui.add(egui::Label::new(l).wrap());
                            ui.end_row();
                        }
                    }
                    ui.label("");
                    ui.horizontal(|ui| {
                        if ui.button("↘ Open").on_hover_text("Open it in a tab (or double-click the block)").clicked() {
                            sub_act = Some(1);
                        }
                        if ui.button("🎭 Mask…").on_hover_text("Give it its own icon and parameter dialog, as in Simulink  ·  Ctrl+M").clicked() {
                            sub_act = Some(3);
                        }
                        if ui.button("⧈ Ungroup").clicked() {
                            sub_act = Some(2);
                        }
                    });
                    ui.end_row();
                }
                BKind::Inport | BKind::Outport => {
                    ui.label(RichText::new(if t == BType::Inport {
                        "A signal entering the subsystem: an input port of the subsystem block, named after this block."
                    } else {
                        "A signal leaving the subsystem: an output port of the subsystem block, named after this block."
                    }).small().weak());
                    ui.end_row();
                }
                BKind::ConnPort { right, elec } => {
                    ui.label("Side");
                    changed |= ui.checkbox(right, "on the right of the subsystem block").changed();
                    ui.end_row();
                    ui.label("Domain");
                    changed |= ui.checkbox(elec, "electrical terminal (not a frame)")
                        .on_hover_text("An electrical terminal joins circuit nodes inside and outside the subsystem; a frame joins MuJoCo frames")
                        .changed();
                    ui.end_row();
                }
                BKind::Display { digits } => {
                    ui.label("Significant digits");
                    let mut c = *digits as u32;
                    if ui.add(egui::Slider::new(&mut c, 1..=10)).changed() {
                        *digits = c as u8;
                        changed = true;
                    }
                    ui.end_row();
                    ui.label("");
                    ui.label(RichText::new("Shows the last value of a run (following the replay), and the value as it changes \
                                            while a model runs on an Arduino. For a larger number, drag the \
                                            block's corner.").small().weak());
                    ui.end_row();
                }
                BKind::ToFile { file } => {
                    ui.label("File name");
                    changed |= ui.add(egui::TextEdit::singleline(file).desired_width(170.0))
                        .on_hover_text("A CSV file: a name (out.csv) or a full path. .csv is added to a name without one").changed();
                    ui.end_row();
                    ui.label("");
                    ui.label(RichText::new("After each ▶ Run: columns t and the signal, one row per time step. A name without a \
                                            folder goes in the model's folder (the models folder until the model is saved).").small().weak());
                    ui.end_row();
                }
                BKind::ToWorkspace { var } => {
                    ui.label("Variable name");
                    changed |= ui.add(egui::TextEdit::singleline(var).desired_width(120.0))
                        .on_hover_text("A Julia variable name, e.g. simout").changed();
                    ui.end_row();
                    if let Err(e) = scape::julia_var_ok(var) {
                        ui.label("");
                        ui.label(RichText::new(format!("⚠ {e}")).small().color(pal().bad));
                        ui.end_row();
                    } else if scape::julia_hides(var) {
                        ui.label("");
                        ui.label(RichText::new(format!("⚠ This hides Julia's own {var} in Julia Editor: another name is safer")).small().color(pal().warn));
                        ui.end_row();
                    }
                    ui.label("");
                    ui.label(RichText::new(format!("After each ▶ Run, Julia Editor has {v}.time [s] and {v}.data (as Simulink's \
                                                    timeseries); it is started if it is not open.", v = if var.is_empty() { "simout" } else { var.as_str() }))
                        .small().weak());
                    ui.end_row();
                }
                BKind::Scope { n: count } => {
                    ui.label("Inputs");
                    let mut c = *count as u32;
                    if ui.add(egui::Slider::new(&mut c, 1..=8)).changed() {
                        *count = c as u8;
                        changed = true;
                    }
                    ui.end_row();
                    ui.label("");
                    if ui.button("📈 Show the Scopes").on_hover_text("Bring the Scopes window to the front (or double-click the block)").clicked() {
                        shared.app_req.push("scopes");
                    }
                    ui.end_row();
                }
                BKind::JuliaFcn { n_in, n_out } => {
                    for (label, v) in [("Inputs", &mut *n_in), ("Outputs", &mut *n_out)] {
                        ui.label(label);
                        let mut c = *v as u32;
                        if ui.add(egui::Slider::new(&mut c, 1..=8)).changed() {
                            *v = c as u8;
                            changed = true;
                        }
                        ui.end_row();
                    }
                    ui.label("Code");
                    if ui.button(RichText::new("⨍ Edit in Julia Editor").strong())
                        .on_hover_text("Open the block's Julia function in Julia Editor (a new file starts from a template \
                                        with these inputs and outputs)").clicked() {
                        edit_julia = Some((*n_in, *n_out, false));
                    }
                    ui.end_row();
                }
            }
        });
        // the circuit's equations (states: capacitor voltages and inductor currents)
        match &circuit_eq {
            Some(Ok(eq)) if !eq.is_empty() => {
                egui::CollapsingHeader::new("⚡ Circuit equations").id_salt(("circ_eq", id)).default_open(true).show(ui, |ui| {
                    for l in eq {
                        ui.label(RichText::new(l).monospace().small());
                    }
                    ui.label(RichText::new("The whole circuit as KinetusLab solves it: x' = A x + B u, y = C x + D u, with the \
                        capacitor voltages and inductor currents as states (v = v(p) − v(n), i from p to n). Each step is exact \
                        for inputs held over the step.").small().weak());
                });
            }
            Some(Err(e)) => { ui.label(RichText::new(format!("⚠ {e}")).small().color(pal().bad)); }
            _ => {}
        }
        // N2: the Julia Function block's file, and whether it was written for these ports
        if let BKind::JuliaFcn { n_in, n_out } = &kind {
            let path = self.julia_fcn_path(id).unwrap_or_default();
            ui.label(RichText::new(format!("Code: {}", path.display())).small().weak());
            if let Ok(code) = std::fs::read_to_string(&path) {
                let (ni, no) = ((*n_in).max(1), (*n_out).max(1));
                let ports = format!("# {ni} input{} (", if ni == 1 { "" } else { "s" });
                let outs = format!("and {no} output{} (", if no == 1 { "" } else { "s" });
                if code.lines().take(3).any(|l| l.starts_with("# ") && l.contains("input") && !(l.starts_with(&ports) && l.contains(&outs))) {
                    ui.label(RichText::new(format!("The file was written for other ports: make its function take {ni} input{} and \
                        return {no} number{}.", if ni == 1 { "" } else { "s" }, if no == 1 { "" } else { "s" })).small().color(pal().warn));
                    if ui.button("Write a new template (the old file is kept as .bak)").clicked() {
                        edit_julia = Some((*n_in, *n_out, true));
                    }
                }
            } else {
                ui.label(RichText::new("No code yet: ⨍ Edit in Julia Editor writes it from a template.").small().weak());
            }
        }
        if let Some((ni, no, fresh)) = edit_julia {
            self.open_julia_fcn(id, ni, no, fresh);
        }
        if let BKind::Subsystem { mask: Some(m), .. } = &kind {
            ui.label(RichText::new("🎭 Masked subsystem").strong());
            if !m.description.trim().is_empty() {
                ui.label(&m.description);
            }
            changed |= Self::mask_params_grid(ui, ("mask_props", id), &mut kind);
            ui.horizontal(|ui| {
                if ui.button("↘ Look under mask").on_hover_text("Open the blocks under the mask in a tab  ·  Ctrl+U").clicked() {
                    sub_act = Some(1);
                }
                if ui.button("🎭 Edit mask…").on_hover_text("Icon, description and parameters  ·  Ctrl+M").clicked() {
                    sub_act = Some(3);
                }
                if ui.button("⧈ Ungroup").on_hover_text("Replace it by its blocks (with the mask's values)").clicked() {
                    sub_act = Some(2);
                }
            });
        }
        // design helpers (F39, F40): they linearise the whole model, so only at the top level
        if matches!(kind, BKind::StateFeedback { .. } | BKind::Mpc(_)) {
            if !self.path.is_empty() {
                ui.label(RichText::new("The design helpers work on a block at the top level of the model.").small().weak());
            } else {
                changed |= self.design_panel(ui, id, &mut kind);
            }
        }
        if let Some((field, s)) = &poly_edit {
            let new = match *field {
                "sA" => parse_matrix(s, &vars).map(|v| ("a", v)),
                "sB" | "sQ" => parse_nums(s, &vars).ok().map(|v| (if *field == "sB" { "b" } else { "q" }, v)),
                f => parse_coefs(s, &vars).ok().map(|v| (if f.ends_with("num") { "num" } else { "den" }, v)),
            };
            if let Some((key, v)) = new {
                let texts = coef_exprs(&kind, &exprs);
                let nums: Vec<f64> = v.iter().map(|c| c.0).collect();
                match (&mut kind, key) {
                    (BKind::TransferFcn { num, .. }, "num") => *num = nums,
                    (BKind::TransferFcn { den, .. }, _) => *den = nums,
                    (BKind::Mpc(m), "num") => m.num = nums,
                    (BKind::Mpc(m), _) => m.den = nums,
                    (BKind::StateMpc(m), "a") => m.a = nums,
                    (BKind::StateMpc(m), "b") => m.b = nums,
                    (BKind::StateMpc(m), _) => m.q = nums,
                    _ => {}
                }
                set_coef_exprs(&kind, &mut exprs, texts, key, &v);
                changed = true;
            }
        }
        if let Some(e) = &poly_err {
            ui.colored_label(pal().bad, e);
        }
        if let Some(e) = &expr_err {
            ui.colored_label(pal().bad, e);
        }
        if scape::has_source_unit(&kind) {
            ui.horizontal(|ui| {
                ui.label("Output unit");
                egui::ComboBox::from_id_salt(("src_unit", id)).selected_text(if unit.is_empty() { "none" } else { unit.as_str() })
                    .show_ui(ui, |ui| {
                        for u in scape::SOURCE_UNITS {
                            ui.selectable_value(&mut unit, u.to_string(), if u.is_empty() { "none" } else { u });
                        }
                    }).response.on_hover_text("Optional: the unit of this signal. It labels the Scopes' y axis.");
            });
        }
        if unit != b.unit {
            if let Some(blk) = self.cur_mut().block_mut(id) {
                blk.unit = unit;
            }
            changed = true;
        }
        if exprs != b.exprs {
            if let Some(blk) = self.cur_mut().block_mut(id) {
                blk.exprs = exprs;
            }
            changed = true;
        }
        if changed {
            let ports_changed = kind.ports() != ports_before;
            if let Some(blk) = self.cur_mut().block_mut(id) {
                blk.kind = kind;
            }
            if ports_changed {
                self.diagram.prune_all();
            }
            // a promoted field edited under a mask: the mask parameter takes the new value
            if !self.path.is_empty() {
                let (up, sid) = (self.path[..self.path.len() - 1].to_vec(), *self.path.last().unwrap());
                if let Some(BKind::Subsystem { inner, mask: Some(m) }) = self.diagram.at_path_mut(&up).and_then(|d| d.block_mut(sid)).map(|x| &mut x.kind) {
                    let name = inner.block(id).map(|x| x.name.clone()).unwrap_or_default();
                    m.pull(inner, &name);
                }
            }
        }
        match sub_act {
            Some(1) => self.open_sub(id),
            Some(2) => {
                self.ungroup_selected();
                return true;
            }
            Some(3) => self.mask_selected(),
            _ => {}
        }
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            if ui.button("🗑 Delete block").clicked() {
                self.delete_selected();
                changed = true;
            }
            if ui.button("⎘ Duplicate").on_hover_text("A copy next to it  ·  Ctrl+C, Ctrl+V copies and pastes \
                                                      (several blocks with their wires, also into another model)").clicked() {
                self.duplicate_selected();
                changed = true;
            }
            if ui.button("⇄ Flip").on_hover_text("Mirror the block: inputs on the right, outputs on the left, e.g. for a \
                                                  gain in a feedback path  ·  Ctrl+I").clicked() {
                self.flip_selected();
                changed = true;
            }
        });
        changed
    }

    /// The Scopes: in the floating Scope window or docked below the canvas.
    /// The bar above the docked Scopes: drag it to change their height, double-click to maximise.
    fn scopes_grip(&mut self, ui: &mut Ui, avail: f32) {
        let (rect, r) = ui.allocate_exact_size(vec2(ui.available_width(), 12.0), egui::Sense::click_and_drag());
        let r = r.on_hover_text("Drag to make the plots taller or shorter · double-click to maximise or restore");
        let hot = r.hovered() || r.dragged();
        if hot {
            ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeVertical);
        }
        let p = ui.painter();
        if hot {
            p.rect_filled(rect, 3.0, pal().select.gamma_multiply(0.18));
        }
        // a grip: a short pill with three dots, as a splitter in other programs
        let c = if hot { pal().select } else { pal().muted };
        let pill = Rect::from_center_size(rect.center(), vec2(56.0, 6.0));
        p.rect_stroke(pill, 3.0, Stroke::new(1.0, c), StrokeKind::Inside);
        for k in -1..=1 {
            p.circle_filled(rect.center() + vec2(k as f32 * 9.0, 0.0), 1.6, c);
        }
        if r.dragged() && avail > 1.0 {
            let dy = r.drag_delta().y;
            if dy != 0.0 {
                self.scopes_frac = (self.scopes_frac - dy / avail).clamp(SCOPES_FRAC_MIN, SCOPES_FRAC_MAX);
                self.scopes_frac_prev = None;
            }
        }
        if r.drag_stopped() {
            super::write_setting("scopes_height", serde_json::Value::from(self.scopes_frac as f64));
        }
        if r.double_clicked() {
            self.toggle_scopes_max();
        }
    }

    fn set_scopes_frac(&mut self, f: f32) {
        self.scopes_frac = f.clamp(SCOPES_FRAC_MIN, SCOPES_FRAC_MAX);
        self.scopes_frac_prev = None;
        super::write_setting("scopes_height", serde_json::Value::from(self.scopes_frac as f64));
    }

    fn toggle_scopes_max(&mut self) {
        if self.scopes_frac >= SCOPES_FRAC_MAX - 1e-3 {
            let back = self.scopes_frac_prev.take().unwrap_or(SCOPES_FRAC_DEFAULT);
            self.set_scopes_frac(back);
        } else {
            let prev = self.scopes_frac;
            self.set_scopes_frac(SCOPES_FRAC_MAX);
            self.scopes_frac_prev = Some(prev);
        }
    }

    /// The Scopes' less used commands, under "⋯ More" at the end of the toolbar.
    fn scopes_more_menu(&mut self, ui: &mut Ui) {
        if ui.checkbox(&mut self.keep_runs, "Keep previous runs")
            .on_hover_text("Each ▶ Run keeps the runs before it (up to 8), drawn pale and dotted, to compare (e.g. two gains)").changed() && !self.keep_runs {
            self.prev_runs.clear();
        }
        // show or hide each kept run, as the Simulation Data Inspector's run list (audit 2026-12-11 #8)
        if !self.prev_runs.is_empty() {
            let shown = self.prev_runs.iter().filter(|p| !p.hidden).count();
            ui.menu_button(format!("Runs ({shown}/{}) ▾", self.prev_runs.len()), |ui| {
                ui.label(RichText::new("Earlier runs on the plots").strong());
                for pr in self.prev_runs.iter_mut() {
                    let mut on = !pr.hidden;
                    if ui.checkbox(&mut on, &pr.label).changed() {
                        pr.hidden = !on;
                    }
                }
                ui.separator();
                ui.horizontal(|ui| {
                    if ui.button("Show all").clicked() {
                        self.prev_runs.iter_mut().for_each(|p| p.hidden = false);
                    }
                    if ui.button("Hide all").clicked() {
                        self.prev_runs.iter_mut().for_each(|p| p.hidden = true);
                    }
                });
                ui.label(RichText::new(format!("The current run ({}) is always shown; hidden runs are still exported.", self.cur_label)).small().weak());
            }).response.on_hover_text("Show or hide each kept run on the plots");
        }
        if ui.button("Clear").on_hover_text("Forget the earlier runs").clicked() {
            self.prev_runs.clear();
            ui.close();
        }
        ui.separator();
        let csv = self.out.as_ref().map(scape::scope_csv).unwrap_or_default();
        if ui.add_enabled(!csv.is_empty(), egui::Button::new("💾 Export CSV…"))
            .on_hover_text("Save this run's Scope signals: t, then each Scope's signals in port order").clicked() {
            ui.close();
            let name = format!("{}_scopes.csv", self.model_name());
            let meta = self.out.as_ref().map(|o| scape::scope_meta(o, self.model_name(), self.ran.as_ref(), Some(&self.cur_label)));
            if let Some(m) = export_csv(&name, meta.as_ref(), &csv) {
                self.msg = Some((!m.starts_with("Could not"), m));
            }
        }
        // F194: every kept run in one file, with a `run` column
        if !self.prev_runs.is_empty() && !csv.is_empty()
            && ui.button("💾 Export all runs…")
                .on_hover_text("Save the kept runs and this one in one CSV: a 'run' column with each run's label, then t \
                                and the Scope signals; the header lists each run's diagram SHA-1").clicked() {
            ui.close();
            let text = self.all_runs_csv();
            if let Some(m) = super::common::save_text(&format!("{}_runs.csv", self.model_name()), &text) {
                self.msg = Some((!m.starts_with("Could not"), m));
            }
        }
        ui.separator();
        ui.checkbox(&mut self.scope_auto_y, "Auto-scale y")
            .on_hover_text("Keep each plot's y axis fitted to the data in the time span shown: zoom in time and y follows");
        ui.separator();
        // docking is rare, and as a button it pushed the toolbar to a second row with the cursors on
        if !self.scopes_are_split() {
            if self.scopes_float {
                if ui.button("⇲ Dock").on_hover_text("Dock in KinetusLab: show the Scopes below the canvas instead \
                                                      (also File ▸ Dock in KinetusLab)").clicked() {
                    ui.close();
                    self.set_scopes_float(false);
                }
            } else if ui.button("⇱ Float").on_hover_text("Show the Scopes in their own window: move it to another \
                                                         monitor or next to KinetusLab; open it again with Scopes in \
                                                         the program row or Windows ▸ Scopes").clicked() {
                ui.close();
                self.set_scopes_float(true);
            }
        }
        if !self.scopes_float {
            // size of the docked Scopes (also: drag the bar above them, double-click it to maximise)
            ui.separator();
            let maxed = self.scopes_frac >= SCOPES_FRAC_MAX - 1e-3;
            if ui.button(if maxed { "⬓ Restore" } else { "⬒ Maximise" })
                .on_hover_text(if maxed { "Back to the size before (or double-click the bar above the plots)" }
                               else { "Make the plots as tall as the window allows (or double-click the bar above the plots)" })
                .clicked() {
                self.toggle_scopes_max();
            }
            if ui.add_enabled(!maxed, egui::Button::new("▲ Larger plots"))
                .on_hover_text("Larger plots (or drag the bar above the plots)").clicked() {
                self.set_scopes_frac(self.scopes_frac + 0.1);
            }
            if ui.add_enabled(self.scopes_frac > SCOPES_FRAC_MIN + 1e-3, egui::Button::new("▼ Smaller plots"))
                .on_hover_text("Smaller plots, more room for the diagram").clicked() {
                self.set_scopes_frac(self.scopes_frac - 0.1);
            }
        }
    }

    pub fn scopes_ui(&mut self, ui: &mut Ui) {
        let mut f = self.scope_frame();
        self.scopes_ui_of(ui, None, &mut f);
        self.scope_frame_end(f);
    }

    /// The Scopes' tools and plots: all of them, or (`only`) one in its own window.
    fn scopes_ui_of(&mut self, ui: &mut Ui, only: Option<&str>, f: &mut ScopeFrame) {
        // the floating Scopes run and stop the model too (audit 2026-12-11 #8): F5 and Esc work there
        if self.scopes_float {
            let (f5, esc) = ui.input_mut(|i| (i.consume_key(egui::Modifiers::NONE, egui::Key::F5)
                || i.consume_key(egui::Modifiers::COMMAND, egui::Key::T), i.key_pressed(egui::Key::Escape)));
            if f5 {
                self.run_requested = true;
                // the request is served by KinetusLab's frame (the root viewport)
                ui.ctx().request_repaint_of(egui::ViewportId::ROOT);
            }
            if esc && (self.running() || self.reveal.is_some()) {
                self.stop();
            }
        }
        self.scope_toolbar(ui, only);
        self.scopes(ui, only, f);
        if only.is_none() || only == self.scope_edit.as_deref() {
            self.scope_edit_window(&ui.ctx().clone());
        }
    }

    /// File ▸ Scope plots in the Scopes window and in KinetusLab: each Scope's Edit plot and its
    /// exports (the same as the buttons beside its name).
    pub fn scope_plot_menu(&mut self, ui: &mut Ui) {
        let names: Vec<String> = self.out.as_ref().map(|o| o.scopes.iter().map(|s| s.name.clone()).collect()).unwrap_or_default();
        if names.is_empty() {
            ui.add_enabled(false, egui::Button::new("Edit or export a Scope plot (▶ Run first)"));
            return;
        }
        for n in names {
            ui.menu_button(format!("📈 Scope plot: {n}"), |ui| {
                if ui.button("✎ Edit plot…").clicked() {
                    ui.close();
                    self.scope_edit = Some(n.clone());
                    self.open_scope(&n);
                }
                ui.separator();
                for (k, text, tip) in SCOPE_EXPORTS {
                    if ui.button(format!("💾 Export as {text}")).on_hover_text(tip).clicked() {
                        ui.close();
                        self.export_scope(&n, k, None);
                    }
                }
            });
        }
    }

    /// The ✎ Edit plot window of a Scope (as the Property Editor of a MATLAB figure): title, axis
    /// labels, fixed y limits, line width, grid, legend, and each signal's name, line style and colour.
    /// Changes show at once and are saved with the model (Diagram::scope_styles); Ctrl+Z undoes them.
    fn scope_edit_window(&mut self, ctx: &egui::Context) {
        let Some(name) = self.scope_edit.clone() else { return };
        let Some(s) = self.out.as_ref().and_then(|o| o.scopes.iter().find(|s| s.name == name)).cloned() else {
            self.scope_edit = None;
            return;
        };
        let groups = scope_unit_groups(&s.traces.iter().map(|t| t.1.as_str()).collect::<Vec<_>>());
        let old = self.diagram.scope_styles.get(&name).cloned().unwrap_or_default();
        let mut st = old.clone();
        st.ylabels.resize(groups.len(), String::new());
        st.ylims.resize(groups.len(), None);
        let mut open = true;
        let mut lims = false;
        egui::Window::new(format!("✎ Edit plot · {name}")).id(Id::new("scope_edit")).open(&mut open)
            .collapsible(false).resizable(false).default_pos(ctx.content_rect().center() - vec2(220.0, 260.0)).show(ctx, |ui| {
            egui::Grid::new("scope_edit_grid").num_columns(2).spacing([12.0, 6.0]).show(ui, |ui| {
                ui.label("Title");
                ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut st.title).hint_text(&name).desired_width(220.0));
                    let mut on = !st.no_title;
                    if ui.checkbox(&mut on, "in exported figures")
                        .on_hover_text("A figure in a report or a paper usually has a caption instead of a title").changed() {
                        st.no_title = !on;
                    }
                });
                ui.end_row();
                ui.label("Time axis label");
                ui.add(egui::TextEdit::singleline(&mut st.xlabel).hint_text("t [s]").desired_width(220.0));
                ui.end_row();
                for (gi, g) in groups.iter().enumerate() {
                    let unit = g.iter().map(|i| s.traces[*i].1.as_str()).find(|u| !u.is_empty()).unwrap_or("");
                    let which = if groups.len() == 1 { String::new() } else if unit.is_empty() { format!(" (plot {})", gi + 1) } else { format!(" ({unit} plot)") };
                    ui.label(format!("y label{which}"));
                    let hint = default_ylabel(&s, g, &st);
                    ui.add(egui::TextEdit::singleline(&mut st.ylabels[gi]).hint_text(hint).desired_width(220.0));
                    ui.end_row();
                    ui.label(format!("y limits{which}"));
                    ui.horizontal(|ui| {
                        let mut fixed = st.ylims[gi].is_some();
                        if ui.checkbox(&mut fixed, "Fixed").on_hover_text("Off: the plot fits its data (and Autoscale works)").changed() {
                            // start from the data's range
                            let (mut lo, mut hi) = (f64::MAX, f64::MIN);
                            for v in g.iter().flat_map(|i| s.traces[*i].2.iter()).filter(|v| v.is_finite()) {
                                lo = lo.min(*v);
                                hi = hi.max(*v);
                            }
                            let b = if lo < hi { [lo, hi] } else { [lo.min(0.0) - 1.0, hi.max(0.0) + 1.0] };
                            let m = 10f64.powf((b[1] - b[0]).abs().max(1e-9).log10().floor() - 1.0);
                            st.ylims[gi] = fixed.then(|| [(b[0] / m).floor() * m, (b[1] / m).ceil() * m]);
                            lims = true;
                        }
                        if let Some(l) = &mut st.ylims[gi] {
                            let sp = ((l[1] - l[0]).abs() / 200.0).max(1e-6);
                            ui.label("from");
                            lims |= ui.add(egui::DragValue::new(&mut l[0]).speed(sp).max_decimals(6)).changed();
                            ui.label("to");
                            lims |= ui.add(egui::DragValue::new(&mut l[1]).speed(sp).max_decimals(6)).changed();
                            if l[1] <= l[0] {
                                ui.label(RichText::new("⚠ 'to' must be above 'from'; the plot fits its data until then").small().color(pal().warn));
                            }
                        } else {
                            ui.label(RichText::new("fitted to the data").weak());
                        }
                    });
                    ui.end_row();
                }
                ui.label("Line width").on_hover_text("Every signal's, unless a signal has its own (Signals, below)");
                ui.horizontal(|ui| {
                    let mut def = st.width == 0.0;
                    if ui.checkbox(&mut def, "Default").changed() {
                        st.width = if def { 0.0 } else { 1.8 };
                    }
                    if !def {
                        ui.add(egui::DragValue::new(&mut st.width).range(0.5..=6.0).speed(0.05).max_decimals(1).suffix(" px (pt in files)"));
                    }
                });
                ui.end_row();
                ui.label("Grid");
                let mut grid = !st.no_grid;
                if ui.checkbox(&mut grid, "Show the grid").changed() {
                    st.no_grid = !grid;
                }
                ui.end_row();
                ui.label("Legend");
                const WHERE: [&str; 6] = ["A free corner, else above", "Top right", "Top left", "Bottom right", "Bottom left", "No legend"];
                egui::ComboBox::from_id_salt("scope_edit_legend").selected_text(WHERE[st.legend.min(5) as usize]).show_ui(ui, |ui| {
                    for (k, w) in WHERE.iter().enumerate() {
                        ui.selectable_value(&mut st.legend, k as u8, *w);
                    }
                });
                ui.end_row();
            });
            ui.separator();
            ui.label(RichText::new("Signals").strong());
            egui::Grid::new("scope_edit_signals").num_columns(5).spacing([10.0, 4.0]).striped(true).show(ui, |ui| {
                for h in ["Signal", "Name in the legend", "Line style", "Line width", "Colour"] {
                    ui.label(RichText::new(h).small().weak());
                }
                ui.end_row();
                const DASH: [&str; 5] = scape::LINE_STYLES;
                let scope_w = st.width;
                for (i, (n, u, _)) in s.traces.iter().enumerate() {
                    let (c, d) = trace_look(&s, i, &st, pal());
                    let unit = if u.is_empty() { String::new() } else { format!(" [{u}]") };
                    ui.label(RichText::new(format!("● {n}{unit}")).color(c));
                    let ts = st.traces.entry(n.clone()).or_default();
                    ui.add(egui::TextEdit::singleline(&mut ts.label).hint_text(n.as_str()).desired_width(150.0));
                    let shown = if ts.dash == 0 { format!("Default ({})", DASH[d as usize].to_lowercase()) } else { DASH[ts.dash as usize].to_string() };
                    egui::ComboBox::from_id_salt(("scope_edit_dash", i)).selected_text(shown).width(120.0).show_ui(ui, |ui| {
                        for (k, w) in DASH.iter().enumerate() {
                            ui.selectable_value(&mut ts.dash, k as u8, *w);
                        }
                    }).response.on_hover_text("Solid, dashed, dotted or dash-dot (MATLAB's '-', '--', ':', '-.'): \
                                               also in the exported figure and the exported Julia script");
                    // this signal's width; off: the Scope's (the Line width above)
                    ui.horizontal(|ui| {
                        let mut own = ts.width > 0.0;
                        if ui.checkbox(&mut own, "").on_hover_text("Give this signal its own line width (off: the Line width above)").changed() {
                            ts.width = if own { if scope_w > 0.0 { scope_w } else { 1.8 } } else { 0.0 };
                        }
                        if own {
                            ui.add(egui::DragValue::new(&mut ts.width).range(0.5..=6.0).speed(0.05).max_decimals(1).suffix(" px"));
                        } else {
                            ui.label(RichText::new(if scope_w > 0.0 { format!("{} px", crate::core::fmt(scope_w as f64)) } else { "default".into() }).weak());
                        }
                    });
                    ui.horizontal(|ui| {
                        let mut own = ts.colour.is_some();
                        if ui.checkbox(&mut own, "").on_hover_text("Choose this signal's colour (off: the theme's)").changed() {
                            ts.colour = own.then(|| [c.r(), c.g(), c.b()]);
                        }
                        if let Some(rgb) = &mut ts.colour {
                            ui.color_edit_button_srgb(rgb);
                        }
                    });
                    ui.end_row();
                }
            });
            st.traces.retain(|_, t| *t != scape::TraceStyle::default());
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("Exported figure:");
                let mut w = if st.fig_w > 0.0 { st.fig_w } else { 432.0 };
                let mut h = if st.fig_h > 0.0 { st.fig_h } else { 160.0 };
                if ui.add(egui::DragValue::new(&mut w).range(150.0..=1200.0).speed(1.0).suffix(" pt wide")).changed() {
                    st.fig_w = if w == 432.0 { 0.0 } else { w };
                }
                ui.label("×");
                if ui.add(egui::DragValue::new(&mut h).range(60.0..=600.0).speed(1.0).suffix(" pt per plot")).changed() {
                    st.fig_h = if h == 160.0 { 0.0 } else { h };
                }
            }).response.on_hover_text("1 pt = 1/72 in: 432 pt is 6 in (15.2 cm), 252 pt one column of a two-column paper (3.5 in)");
            ui.horizontal(|ui| {
                if ui.button("Reset to default").on_hover_text("Forget this Scope's plot settings").clicked() {
                    st = scape::ScopeStyle::default();
                    lims = true;
                }
                ui.label(RichText::new("Changes show at once; Ctrl+Z undoes them. Saved with the model.").small().weak());
            });
        });
        // keep the saved style minimal: no empty per-plot entries
        while st.ylabels.last().is_some_and(|l| l.is_empty()) {
            st.ylabels.pop();
        }
        while st.ylims.last().is_some_and(|l| l.is_none()) {
            st.ylims.pop();
        }
        if st != old {
            if st == scape::ScopeStyle::default() {
                self.diagram.scope_styles.remove(&name);
            } else {
                self.diagram.scope_styles.insert(name.clone(), st);
            }
            ctx.request_repaint();
        }
        if lims {
            self.scope_apply_lims = true;
        }
        if !open {
            self.scope_edit = None;
        }
    }

    /// A Scope's plot as a figure for a file: what the Scopes window shows (its time range, y fitted
    /// to the data there or as fixed in Edit plot, the kept runs dotted), with the Edit plot settings
    /// and the light palette.
    fn scope_figure(&self, name: &str) -> Option<crate::plotfig::Figure> {
        use crate::plotfig::{Dash, Figure, Legend, Panel, Series};
        let out = self.out.as_ref()?;
        let s = out.scopes.iter().find(|s| s.name == name)?;
        let st = self.diagram.scope_styles.get(name).cloned().unwrap_or_default();
        let groups = scope_unit_groups(&s.traces.iter().map(|t| t.1.as_str()).collect::<Vec<_>>());
        let paper = super::theme::paper();
        let prev: Vec<&PrevRun> = self.prev_runs.iter().filter(|p| !p.hidden).collect();
        let keep = !prev.is_empty();
        let rgb = |c: Color32| [c.r(), c.g(), c.b()];
        let pale = |c: [u8; 3]| c.map(|v| (v as f64 + 0.45 * (255.0 - v as f64)).round() as u8);
        let w = if st.width > 0.0 { st.width as f64 } else { 1.5 };
        let w_of = |n: &str| st.width_of(n, 1.5) as f64;
        let t_last = out.t.last().copied().unwrap_or(0.0).max(self.diagram.stop_time);
        let first = self.scope_bounds.get(&(name.to_string(), 0));
        // the shown time range (zoomed or not), within the run
        let xlim = first.map(|b| [b[0].max(0.0), b[1].min(t_last)]).filter(|x| x[1] > x[0]).unwrap_or([0.0, t_last]);
        let dash = |d: u8| match d { 2 => Dash::Dashed, 3 => Dash::Dotted, 4 => Dash::DashDot, _ => Dash::Solid };
        let mut panels = vec![];
        for (gi, g) in groups.iter().enumerate() {
            let mut series = vec![];
            for pr in &prev {
                let Some(ps) = pr.scopes.iter().find(|x| x.block == s.block) else { continue };
                for &i in g {
                    let Some((n, u, v)) = ps.traces.get(i) else { continue };
                    let same = s.traces.get(i).is_some_and(|c| c.0 == *n && c.2 == *v);
                    if same {
                        continue;
                    }
                    let k = v.len().min(pr.t.len());
                    let unit = if u.is_empty() { String::new() } else { format!(" [{u}]") };
                    series.push(Series { label: format!("{}{unit} ({})", trace_name(&st, n), pr.label), x: pr.t[..k].to_vec(), y: v[..k].to_vec(),
                                         rgb: pale(rgb(trace_look(s, i, &st, paper).0)), dash: Dash::Dotted, width: w * 0.8 });
                }
            }
            for &i in g {
                let (n, u, v) = &s.traces[i];
                let (c, d) = trace_look(s, i, &st, paper);
                let k = v.len().min(out.t.len());
                let unit = if u.is_empty() { String::new() } else { format!(" [{u}]") };
                let tag = if keep { format!(" ({})", self.cur_label) } else { String::new() };
                series.push(Series { label: format!("{}{unit}{tag}", trace_name(&st, n)), x: out.t[..k].to_vec(), y: v[..k].to_vec(),
                                     rgb: rgb(c), dash: dash(d), width: w_of(n) });
            }
            // y: the fixed limits, else fitted to the data in the time range (plotfig::y_range)
            let ylim = st.ylim(gi);
            let legend = match st.legend {
                1 => Legend::TopRight,
                2 => Legend::TopLeft,
                3 => Legend::BottomRight,
                4 => Legend::BottomLeft,
                5 => Legend::Hidden,
                _ => {
                    let ser: Vec<(&[f64], &[f64])> = series.iter().map(|x| (x.x.as_slice(), x.y.as_slice())).collect();
                    // WP56: beside the axes when every corner holds data (a legend never covers a curve)
                    let (corner, share) = emptiest_corner_share(&ser);
                    match corner {
                        _ if share > 0.01 => Legend::Outside,
                        egui_plot::Corner::LeftTop => Legend::TopLeft,
                        egui_plot::Corner::RightBottom => Legend::BottomRight,
                        egui_plot::Corner::LeftBottom => Legend::BottomLeft,
                        _ => Legend::TopRight,
                    }
                }
            };
            let ylabel = st.ylabels.get(gi).filter(|l| !l.is_empty()).cloned().unwrap_or_else(|| default_ylabel(s, g, &st));
            panels.push(Panel { ylabel, ylim, series, legend });
        }
        Some(Figure {
            title: if st.no_title { String::new() } else if st.title.is_empty() { name.to_string() } else { st.title.clone() },
            xlabel: if st.xlabel.is_empty() { "t [s]".into() } else { st.xlabel.clone() },
            xlim,
            panels,
            grid: !st.no_grid,
            width: if st.fig_w > 0.0 { st.fig_w as f64 } else { 432.0 },
            panel_h: if st.fig_h > 0.0 { st.fig_h as f64 } else { 160.0 },
        })
    }

    /// ⬇ Export: a Scope's plot as PDF, SVG or PNG (`kind`), asked where to save, or in `dir` (test
    /// hook); "jl" writes a Julia (Makie) script and its CSV in the scripts folder and opens it in
    /// Julia Editor.
    fn export_scope(&mut self, name: &str, kind: &str, dir: Option<&std::path::Path>) {
        let Some(fig) = self.scope_figure(name) else { return };
        let stem = format!("{}_{}", super::sanitize(self.model_name()), super::sanitize(name)).to_lowercase();
        let msg = if kind == "jl" {
            let folder = dir.map_or_else(super::tab_julia::script_folder, |d| d.to_path_buf());
            let stem = format!("{stem}_plot");
            let (csv, jl) = (folder.join(format!("{stem}.csv")), folder.join(format!("{stem}.jl")));
            let source = format!("Scope '{name}' of the KinetusLab model '{}' ({}; data in {stem}.csv)", self.model_name(), self.cur_label);
            let _ = std::fs::create_dir_all(&folder);
            match std::fs::write(&csv, crate::plotfig::data_csv(&fig))
                .and_then(|_| std::fs::write(&jl, crate::plotfig::to_julia(&fig, &format!("{stem}.csv"), &stem, &source))) {
                Ok(()) if dir.is_some() => format!("Wrote {}", jl.display()),
                Ok(()) => super::tab_julia::ide_open(&jl),
                Err(e) => format!("Could not write {}: {e}", jl.display()),
            }
        } else {
            let (filter, ext) = match kind { "pdf" => ("PDF", "pdf"), "svg" => ("SVG", "svg"), _ => ("PNG", "png") };
            let path = match dir {
                Some(d) => Some(d.join(format!("{stem}.{ext}"))),
                None => rfd::FileDialog::new().set_file_name(format!("{stem}.{ext}")).add_filter(filter, &[ext]).save_file(),
            };
            let Some(path) = path else { return };
            let bytes = match kind {
                "pdf" => Ok(crate::plotfig::to_pdf(&fig)),
                "svg" => Ok(crate::plotfig::to_svg(&fig).into_bytes()),
                _ => crate::plotfig::to_png(&fig, 300.0 / 72.0),
            };
            match bytes.and_then(|b| std::fs::write(&path, b).map_err(|e| e.to_string())) {
                Ok(()) => format!("Saved {}", path.display()),
                Err(e) => format!("Could not save {}: {e}", path.display()),
            }
        };
        self.msg = Some((!msg.starts_with("Could not"), msg));
    }

    /// Test hooks, once the first run is drawn: MUJOCO_LAB_SCOPE_EXPORT=<dir> writes every Scope as
    /// PDF, SVG, PNG and a Julia script there; MUJOCO_LAB_SCOPE_EDIT=<Scope> opens its Edit plot.
    fn scope_hooks(&mut self) {
        // after a few frames: the plots have fitted their data by then
        if self.scope_bounds.is_empty() || self.scope_export_hook > 10 {
            return;
        }
        self.scope_export_hook += 1;
        if self.scope_export_hook <= 10 {
            return;
        }
        if let Ok(n) = std::env::var("MUJOCO_LAB_SCOPE_EDIT") {
            self.scope_edit = Some(n);
        }
        if let Ok(d) = std::env::var("MUJOCO_LAB_SCOPE_EXPORT") {
            let d = std::path::PathBuf::from(d);
            let names: Vec<String> = self.out.as_ref().map(|o| o.scopes.iter().map(|s| s.name.clone()).collect()).unwrap_or_default();
            for n in names {
                for k in ["pdf", "svg", "png", "jl"] {
                    self.export_scope(&n, k, Some(&d));
                }
            }
        }
    }

    /// The Scopes' one toolbar (as Simulink's Scope): run, the mouse mode, zoom, cursors, replay and
    /// the windows; the rest under "⋯ More". The model's name and time span take what room is left,
    /// so the bar is one row in a wide window and two in a narrow one. What a run or a replay shows only
    /// for a while is beside the first Scope's name (`scopes`): here it would move the plots.
    fn scope_toolbar(&mut self, ui: &mut Ui, only: Option<&str>) {
        ui.horizontal_wrapped(|ui| {
            if self.scopes_float { super::common::toolbar_style(ui); }   // docked: compact (narrow panel)
            // a little tighter than the other toolbar rows, so that one row holds everything at 1350 px
            ui.spacing_mut().item_spacing.x = 5.0;
            ui.spacing_mut().button_padding.x = 6.0;
            let running = self.running();
            let (fs, bh) = if self.scopes_float { (16.0, 30.0) } else { (14.0, 24.0) };
            let run = egui::Button::new(RichText::new("▶ Run").strong().size(fs).color(super::theme::on_fill(pal().ok)))
                .fill(pal().ok).min_size(vec2(70.0, bh));
            if ui.add(run).on_hover_text("Simulate the model from the start, as ▶ Run in KinetusLab  ·  F5").clicked() {
                self.run_requested = true;
                // the request is served by KinetusLab's frame (the root viewport)
                ui.ctx().request_repaint_of(egui::ViewportId::ROOT);
            }
            let can_stop = running || self.view.is_playing() || self.reveal.is_some();
            if ui.add_enabled(can_stop, egui::Button::new(RichText::new("■ Stop").strong().size(fs)).min_size(vec2(66.0, bh)))
                .on_hover_text("Stop the simulation (the result so far is kept)  ·  Esc")
                .on_disabled_hover_text("Nothing is running").clicked() {
                self.stop();
            }
            ui.separator();
            // what a drag on a plot does: one drop-down (it was four buttons)
            let modes = [
                (ScopeMode::Pan, "✋ Pan", "Drag to move the plots; Ctrl+wheel zooms, right-drag draws a zoom box, double-click fits"),
                (ScopeMode::Box, "⬚ Zoom box", "Drag a box on a plot to zoom into it (time and y)"),
                (ScopeMode::X, "↔ Zoom t", "Drag across a plot to zoom into that time span (all plots follow)"),
                (ScopeMode::Y, "↕ Zoom y", "Drag up or down on a plot to zoom its y axis"),
            ];
            let cur = modes.iter().find(|m| m.0 == self.scope_mode).map_or("✋ Pan", |m| m.1);
            egui::ComboBox::from_id_salt("scope_mouse_mode").selected_text(cur).width(72.0)
                .show_ui(ui, |ui| {
                    for (m, text, tip) in modes {
                        ui.selectable_value(&mut self.scope_mode, m, text).on_hover_text(tip);
                    }
                }).response.on_hover_text("Mouse: what a drag on a plot does: pan, or zoom (a box, time only, or y only)");
            let xr = self.scope_xr;
            let zoom = |f: f64| xr.map(|(a, b)| {
                let (c, h) = ((a + b) / 2.0, (b - a) / 2.0 * f);
                (c - h, c + h)
            });
            if ui.add_enabled(xr.is_some(), egui::Button::new("🔍+")).on_hover_text("Zoom in on time (half the span, about its middle)").clicked() {
                self.scope_set_x = zoom(0.5);
            }
            if ui.add_enabled(xr.is_some(), egui::Button::new("🔍−")).on_hover_text("Zoom out on time (twice the span)").clicked() {
                self.scope_set_x = zoom(2.0);
            }
            if ui.button("⤢ Autoscale").on_hover_text("Fit every plot to its data: the whole run in time, all of each signal in y \
                                                       (as double-clicking a plot)").clicked() {
                self.scope_fresh = true;
                self.scope_set_x = None;
                self.scope_set_y = None;
            }
            let on = self.scope_cursors > 0;
            if ui.selectable_label(on, "📍 Cursors").on_hover_text("Data cursors: a vertical line you drag along time; every plot \
                                    shows each signal's value there, and the table under each Scope lists them").clicked() {
                self.scope_cursors = if on { 0 } else { 1 };
                // start inside the time span shown
                let (a, b) = self.scope_xr.unwrap_or((0.0, self.diagram.stop_time));
                self.scope_ct = [a + (b - a) / 3.0, a + (b - a) * 2.0 / 3.0];
            }
            if on {
                let mut two = self.scope_cursors == 2;
                if ui.checkbox(&mut two, "Two (Δ)").on_hover_text("A second cursor: the table adds the differences Δt and Δy \
                                                                   between the two (a period, a rise time, an overshoot)").changed() {
                    self.scope_cursors = if two { 2 } else { 1 };
                }
            }
            // the replay: in step with the 3-D view, at real time or 10× (both together)
            if self.out.is_some() && !self.julia_live() {
                let fast = self.view.speed() >= REVEAL_SPEED;
                if ui.selectable_label(fast, format!("⏩ {REVEAL_SPEED}×"))
                    .on_hover_text(format!("Replay the run {REVEAL_SPEED}× faster than real time: the 3-D view and the Scopes \
                                            together (click again for real time)")).clicked() {
                    self.set_replay_speed(if fast { 1.0 } else { REVEAL_SPEED });
                }
            }
            ui.separator();
            if self.scopes_are_split() {
                if ui.button("▤ One window").on_hover_text("Show all Scopes together in one Scopes window again").clicked() {
                    self.set_scopes_split(false);
                }
            } else {
                let many = !self.scopes_split && self.out.as_ref().is_none_or(|o| o.scopes.len() > 1);
                if many && ui.button("⧉ Separate windows").on_hover_text("Each Scope in its own window, as in Simulink: put them side by \
                        side or on another monitor. Time, zoom and cursors stay the same in all of them; double-click a Scope block \
                        to open its window").clicked() {
                    self.set_scopes_split(true);
                }
            }
            ui.menu_button("⋯ More", |ui| self.scopes_more_menu(ui)).response
                .on_hover_text("Keep previous runs, export CSV, auto-scale y, and more");
            // what is shown, in the room left: the title, then the model and the time span
            let about = match self.out.as_ref().and_then(|o| o.t.last()) {
                Some(t) => format!("{}  ·  0 – {} s", self.model_name(), crate::core::fmt(*t)),
                None => self.model_name().to_string(),
            };
            let head = only.map_or("📈 Scopes".to_string(), |n| format!("📈 {n}"));
            // a Scope's own window always says which it is
            if only.is_some() || ui.available_size_before_wrap().x >= 90.0 {
                // whole on one line: a name that does not fit moves to the next row, not half of it
                ui.add(egui::Label::new(RichText::new(head).strong().size(15.0).color(pal().heading)).extend()).on_hover_text(about.clone());
                let room = ui.available_size_before_wrap().x - 8.0;
                if room >= 90.0 {
                    let cut = fit_text(ui, &about, room);
                    ui.label(&cut).on_hover_text(about);
                }
            }
        });
    }

    /// Before the Scopes of a frame are drawn (in one window or several).
    fn scope_frame(&mut self) -> ScopeFrame {
        // a new run: forget the zoom of the last one (taken once the new run's plots are drawn)
        let fresh = self.out.is_some() && std::mem::take(&mut self.scope_fresh);
        // the fixed y limits set in Edit plot: applied after a new run and when changed
        let apply_lims = std::mem::replace(&mut self.scope_apply_lims, fresh);
        // the zoom asked for by the tools or a zoom box last frame
        ScopeFrame { set_x: self.scope_set_x.take(), set_y: self.scope_set_y.take(), fresh, apply_lims, near_prev: self.scope_near,
                     ..Default::default() }
    }

    /// After them.
    fn scope_frame_end(&mut self, f: ScopeFrame) {
        if !f.drawn {
            return;
        }
        self.scope_near = f.near;
        self.scope_xr = f.xr;
        if !f.bounds.is_empty() {
            self.scope_bounds = f.bounds;
        }
        self.scope_hooks();
    }

    fn scopes(&mut self, ui: &mut Ui, only: Option<&str>, f: &mut ScopeFrame) {
        // test hooks: zoom the time axis once the first run is drawn
        if !self.scope_hook && self.out.is_some() && !self.scope_fresh && self.scope_xr.is_some() {
            self.scope_hook = true;
            if let Some((a, b)) = std::env::var("MUJOCO_LAB_SCOPE_ZOOM").ok()
                .and_then(|v| v.split_once(',').and_then(|(a, b)| Some((a.trim().parse().ok()?, b.trim().parse().ok()?)))) {
                self.scope_set_x = Some((a, b));
            }
            self.scope_auto_y |= std::env::var("MUJOCO_LAB_SCOPE_AUTOY").is_ok_and(|v| v == "1");
            // MUJOCO_LAB_SCOPE_CURSORS=<t1>[,<t2>]: the data cursors at these times
            if let Ok(v) = std::env::var("MUJOCO_LAB_SCOPE_CURSORS") {
                let ts: Vec<f64> = v.split(',').filter_map(|x| x.trim().parse().ok()).take(2).collect();
                if !ts.is_empty() {
                    self.scope_cursors = ts.len() as u8;
                    self.scope_ct = [ts[0], *ts.get(1).unwrap_or(&ts[0])];
                }
            }
        }
        let (set_x, set_y, fresh, apply_lims) = (f.set_x, f.set_y, f.fresh, f.apply_lims);
        let (mode, auto_y, zbox) = (self.scope_mode, self.scope_auto_y, self.scope_box);
        let mut new_box = zbox;
        let mut asked: (Option<(f64, f64)>, Option<((u32, usize), (f64, f64))>) = (None, None);
        let mut xr = None;
        // the data cursors: how many, their times, the one dragged, the pointer on one last frame
        let ncur = self.scope_cursors.min(2) as usize;
        let (mut ct, mut grab, near_prev) = (self.scope_ct, self.scope_grab, f.near_prev);
        let mut near_any = false;
        // while a run is drawn in real time: its samples up to now
        let upto = self.reveal_time();
        // a Scope's ✎ Edit plot or ⬇ Export clicked; each plot's shown range
        let mut act: Option<(String, &'static str)> = None;
        let mut bounds: HashMap<(String, usize), [f64; 4]> = HashMap::new();
        // the signals switched off in a legend above a plot
        let mut hidden = std::mem::take(&mut self.scope_hidden);
        let Some(out) = &self.out else {
            let text = if self.job.is_some() {
                "Running… the Scopes draw this run as soon as it is simulated."
            } else if self.julia_wait {
                "Running in Julia Editor… the Scopes follow the run when Julia starts it."
            } else if only.is_some() {
                "No result from this run: KinetusLab says why. This Scope fills after the next ▶ Run."
            } else {
                "Scopes appear here after ▶ Run (F5). Each Scope draws one plot per unit."
            };
            ui.centered_and_justified(|ui| {
                ui.label(RichText::new(text).weak());
            });
            if self.job.is_some() || self.julia_wait {
                ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
            }
            self.scope_hidden = hidden;
            return;
        };
        if out.scopes.is_empty() {
            ui.label(RichText::new("The model has no Scope: add one from Sinks and connect signals to it.").weak());
            self.scope_hidden = hidden;
            return;
        }
        if !self.hw_live && self.ran.as_ref() != Some(&normalized(&self.diagram)) {
            ui.label(RichText::new("The model changed since this run — ▶ Run again to update the plots.").small().color(pal().warn));
        }
        let live = self.julia.is_some() || self.hw_live;
        if upto.is_some() {
            ui.ctx().request_repaint();
        }
        let shown_n = |t: &[f64]| upto.map_or(t.len(), |u| t.partition_point(|x| *x <= u));
        let cursor = if live { None } else { upto.or(self.view.time()) };
        let t_end = self.diagram.stop_time;
        // one stacked plot per unit in each Scope (audit 2026-12-11 #2), with linked time axes and cursor
        let list: Vec<&scape::ScopeData> = out.scopes.iter().filter(|s| only.is_none_or(|n| s.name == n)).collect();
        let groups: Vec<Vec<Vec<usize>>> = list.iter()
            .map(|s| scope_unit_groups(&s.traces.iter().map(|t| t.1.as_str()).collect::<Vec<_>>())).collect();
        let nplots: usize = groups.iter().map(|g| g.len()).sum::<usize>().max(1);
        let n = list.len();
        // the cursors' tables take a row per signal under each Scope
        let table = if ncur > 0 { list.iter().map(|s| 18.0 * (s.traces.len() + 1) as f32 + 8.0).sum::<f32>() } else { 0.0 };
        let h = ((ui.available_height() - 36.0 * n as f32 - 6.0 * nplots as f32 - table) / nplots as f32).max(110.0);
        egui::ScrollArea::vertical().id_salt("scape_scopes").show(ui, |ui| {
            for (s, groups) in list.iter().copied().zip(&groups) {
                let st = self.diagram.scope_styles.get(&s.name).cloned().unwrap_or_default();
                // (as high as its buttons, so that the name is centred beside them)
                let row = std::mem::replace(&mut ui.spacing_mut().interact_size.y, 31.0);
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().button_padding = vec2(9.0, 4.0);
                    ui.label(RichText::new(if st.title.is_empty() { &s.name } else { &st.title }).strong().size(15.0));
                    if ui.add(plot_button("✎ Edit plot…"))
                        .on_hover_text("Title, axis labels, y limits, line styles and colours, legend and grid (saved with the model)")
                        .clicked() {
                        act = Some((s.name.clone(), "edit"));
                    }
                    egui::containers::menu::MenuButton::from_button(plot_button("💾 Export plot ▾")).ui(ui, |ui| {
                        for (k, text, tip) in SCOPE_EXPORTS {
                            if ui.button(text).on_hover_text(tip).clicked() {
                                act = Some((s.name.clone(), k));
                                ui.close();
                            }
                        }
                        ui.label(RichText::new("The time range as shown; y fitted to the data (or the fixed limits of Edit plot).").small().weak());
                    }).0.on_hover_text("Save this Scope's plot as a figure (PDF, SVG, PNG) or as a Julia script");
                    // the run's state, once: this row has the room, so nothing moves when it comes or goes
                    if !std::ptr::eq(s, list[0]) {
                        return;
                    }
                    let state = |ui: &mut Ui, text: &str| ui.add(egui::Label::new(RichText::new(text).strong().color(pal().ok)).extend());
                    if let Some(t) = upto {
                        let sp = self.reveal_speed();
                        let how = if sp == 1.0 { "real time".to_string() } else { format!("{}× real time", crate::core::fmt((sp * 10.0).round() / 10.0)) };
                        if ui.button("⏭ Show all").on_hover_text("Draw the whole run now").clicked() {
                            act = Some((s.name.clone(), "all"));
                        }
                        let long = format!("● t = {t:.1} s ({how})");
                        let room = ui.available_size_before_wrap().x - 16.0;
                        // (as wide as at the end of the run, so that it does not change on the way)
                        let end = format!("● t = {:.1} s ({how})", out.t.last().copied().unwrap_or(t));
                        let text = if fit_text(ui, &end, room) == end { long } else { format!("● t = {t:.1} s") };
                        state(ui, &text).on_hover_text(format!("The Scopes draw the run in step with the 3-D replay of the MuJoCo model ({how})"));
                    }
                    if self.julia_live() {
                        state(ui, "● live from Julia");
                        ui.ctx().request_repaint();
                    }
                    if self.hw_live {
                        state(ui, "● live from the Arduino");
                    }
                });
                ui.spacing_mut().interact_size.y = row;
                let is_ref = |i: usize| s.reference.get(i).copied().unwrap_or(false);
                // the earlier runs' traces that differ from the current one (an identical trace, e.g. the
                // setpoint, is drawn once); only the current traces with such a twin carry the run's name
                let nprev = self.prev_runs.iter().filter(|p| !p.hidden).count();
                // colours and line styles: see trace_look (the trace colours skip any that could be
                // mistaken for the reference's, audit 2026-12-11)
                let colour = |i: usize| trace_look(s, i, &st, pal()).0;
                let mut changed = vec![false; s.traces.len()];
                let mut prev: Vec<(usize, &PrevRun, usize)> = vec![];
                for pr in self.prev_runs.iter().filter(|p| !p.hidden) {
                    let Some(ps) = pr.scopes.iter().find(|x| x.block == s.block) else { continue };
                    for (i, (name, _, v)) in ps.traces.iter().enumerate() {
                        let same = s.traces.get(i).is_some_and(|c| c.0 == *name && c.2.len() == v.len()
                            && c.2.iter().zip(v).all(|(a, b)| (a - b).abs() <= 1e-12 * (1.0 + a.abs())));
                        if !same {
                            if let Some(c) = changed.get_mut(i) {
                                *c = true;
                            }
                            prev.push((i, pr, ps.traces.len()));
                        }
                    }
                }
                let ng = groups.len();
                for (gi, g) in groups.iter().enumerate() {
                    let last = gi + 1 == ng;
                    let ys: Vec<&[f64]> = g.iter().map(|i| s.traces[*i].2.as_slice()).collect();
                    let ser: Vec<(&[f64], &[f64])> = g.iter()
                        .map(|i| { let v = s.traces[*i].2.as_slice(); (&out.t[..v.len().min(out.t.len())], v) }).collect();
                    let lim = st.ylim(gi);
                    // the lines: the earlier runs first (under the current one), then the current one
                    let mut entries: Vec<Entry> = vec![];
                    // same hue, pale, thin and dotted (F102)
                    for (i, pr, _) in prev.iter().filter(|(i, _, _)| g.contains(i)) {
                        let Some(ps) = pr.scopes.iter().find(|x| x.block == s.block) else { continue };
                        let (name, unit, v) = &ps.traces[*i];
                        let name = trace_name(&st, name);
                        let n = v.len().min(pr.t.len());
                        // the legend shows only a dot: the line style is written in front, and the unit kept
                        let u = if unit.is_empty() { String::new() } else { format!(" [{unit}]") };
                        entries.push(Entry { prefix: "··· ", label: format!("{name}{u} ({})", pr.label), colour: colour(*i).gamma_multiply(0.55),
                                             dash: 3, width: 1.2, t: &pr.t[..n], v: &v[..n] });
                    }
                    for i in g.iter().copied() {
                        let (name, unit, v) = &s.traces[i];
                        let name = trace_name(&st, name);
                        let tag = if nprev > 0 && changed[i] { format!(" ({})", self.cur_label) } else { String::new() };
                        let label = if unit.is_empty() { format!("{name}{tag}") } else { format!("{name} [{unit}]{tag}") };
                        // in port order, coloured and dashed as trace_look says
                        let n = v.len().min(shown_n(&out.t));
                        let (c, dash) = trace_look(s, i, &st, pal());
                        // the legend shows only a dot: a dashed or dotted line says so in its label
                        let prefix = match dash { 2 => "- - ", 3 => "··· ", 4 => "-· ", _ => "" };
                        let w = st.width_of(&s.traces[i].0, if is_ref(i) { 2.0 } else if dash == 2 { 2.2 } else { 1.8 });
                        entries.push(Entry { prefix, label, colour: c, dash, width: w, t: &out.t[..n], v: &v[..n] });
                    }
                    // the legend: where Edit plot puts it, else in a corner that covers no curve, else in a
                    // row above the plot. Chosen from the whole result, so it does not move while a run is
                    // drawn or replayed; a live run's data are not all there yet: above from the start.
                    use egui_plot::Corner as C;
                    let body = egui::TextStyle::Body.resolve(ui.style());
                    let line_h = ui.text_style_height(&egui::TextStyle::Body);
                    let width = |ui: &Ui, t: &str| ui.painter().layout_no_wrap(t.to_string(), body.clone(), pal().ink).size().x;
                    let x_axis = line_h * if last { 2.25 } else { 1.0 };
                    let corner = match st.legend {
                        1 => Some(C::RightTop),
                        2 => Some(C::LeftTop),
                        3 => Some(C::RightBottom),
                        4 => Some(C::LeftBottom),
                        5 => None,
                        _ if live => None,
                        _ => {
                            let all: Vec<(&[f64], &[f64])> = g.iter().map(|i| {
                                let v = s.traces[*i].2.as_slice();
                                (&out.t[..v.len().min(out.t.len())], &v[..v.len().min(out.t.len())])
                            }).chain(prev.iter().filter(|(i, _, _)| g.contains(i)).filter_map(|(i, pr, _)| {
                                let v = &pr.scopes.iter().find(|x| x.block == s.block)?.traces[*i].2;
                                let n = v.len().min(pr.t.len());
                                Some((&pr.t[..n], &v[..n]))
                            })).collect();
                            // the legend's size as egui_plot draws it, as shares of the plot
                            let lw = entries.iter().map(|e| width(ui, &format!("{}{}", e.prefix, e.label))).fold(0.0, f32::max) + 44.0;
                            let lh = entries.len() as f32 * (line_h + ui.spacing().item_spacing.y) + 16.0;
                            let (wf, hf) = (lw / (ui.available_width() - 60.0).max(1.0), lh / (h - x_axis).max(1.0));
                            let free = free_corners(&all, t_end, lim, wf as f64, hf as f64);
                            if ncur > 0 {
                                // WP56: with data cursors, the legend goes to the side away from them, so it
                                // never sits under their value flags
                                let t_all = ser.iter().filter_map(|(x, _)| x.last().copied()).fold(0.0, f64::max).max(t_end);
                                let mid = ct.iter().take(ncur).sum::<f64>() / ncur as f64;
                                let left = mid > 0.5 * t_all;
                                let on = |c: &C, l: bool| matches!(c, C::LeftTop | C::LeftBottom) == l;
                                // both sides must have room, or the legend would jump as a cursor is dragged
                                if free.iter().any(|c| on(c, true)) && free.iter().any(|c| on(c, false)) {
                                    free.iter().copied().find(|c| on(c, left))
                                } else {
                                    None
                                }
                            } else {
                                let best = emptiest_corner(&ser);
                                free.iter().copied().find(|c| *c == best).or(free.first().copied())
                            }
                        }
                    };
                    let top0 = ui.cursor().top();
                    let mut pointed = None;
                    if corner.is_none() && st.legend != 5 {
                        legend_row(ui, s.block, &entries, &mut hidden, &mut pointed);
                    } else {
                        // a legend in the plot switches lines itself
                        hidden.retain(|k| k.0 != s.block);
                    }
                    let ph = (h - (ui.cursor().top() - top0)).max(80.0);
                    // the y label: as set in Edit plot, else the signal's name and unit when the plot has one
                    // measured signal, else the unit; a name longer than the plot is high is shortened
                    let ylab = st.ylabels.get(gi).filter(|l| !l.is_empty()).cloned().unwrap_or_else(|| {
                        let room = ph - x_axis - 4.0;
                        ylabel_forms(s, g, &st).into_iter().find(|t| width(ui, t) <= room).unwrap_or_default()
                    });
                    // F268: a legend in a bottom corner stacks upwards, so its entries go in reversed
                    let bottom = matches!(corner, Some(C::LeftBottom | C::RightBottom));
                    // the time axis starts at 0 (F215) and ends on the labelled stop time (F267); only
                    // the bottom plot of a stack names it
                    let mut plot = Plot::new(("scape_scope", s.block, gi)).height(ph)
                        .link_axis("scape_t", [true, false]).link_cursor("scape_t", [true, false])
                        .axes().x_ticks_hit(&[t_end]).pad_flat(&ys).y_axis_label(ylab).include_x(0.0)
                        .include_x(t_end).set_margin_fraction(egui::vec2(0.0, 0.05)).show_grid(!st.no_grid);
                    if let Some(c) = corner {
                        plot = plot.legend(plot_legend().position(c));
                    }
                    if last {
                        plot = plot.x_axis_label(if st.xlabel.is_empty() { "t [s]" } else { st.xlabel.as_str() });
                    }
                    if live || fresh {
                        plot = plot.reset();
                    }
                    if mode != ScopeMode::Pan {
                        plot = plot.allow_drag(false).allow_boxed_zoom(false);
                    }
                    // dragging a data cursor does not pan the plot
                    if ncur > 0 && (near_prev || grab.is_some()) {
                        plot = plot.allow_drag(false);
                    }
                    let key = (s.block, gi);
                    let shown = plot.show(ui, |pu| {
                        if !(live || fresh) {
                            if let Some((a, b)) = set_x {
                                pu.set_plot_bounds_x(a..=b);
                            }
                            if let Some((k, (a, b))) = set_y {
                                if k == key {
                                    pu.set_plot_bounds_y(a..=b);
                                }
                            }
                        }
                        if let (Some(l), true) = (lim, apply_lims) {
                            pu.set_plot_bounds_y(l[0]..=l[1]);
                        }
                        // y fitted to what is shown between the time axis' ends (not over fixed limits)
                        if auto_y && lim.is_none() && !(live || fresh) && set_y.is_none_or(|(k, _)| k != key) {
                            let b = pu.plot_bounds();
                            let (x0, x1) = (b.min()[0], b.max()[0]);
                            let (mut lo, mut hi) = (f64::MAX, f64::MIN);
                            for i in g.iter() {
                                let v = &s.traces[*i].2;
                                let n = v.len().min(shown_n(&out.t));
                                for (t, y) in out.t[..n].iter().zip(&v[..n]) {
                                    if *t >= x0 && *t <= x1 && y.is_finite() {
                                        lo = lo.min(*y);
                                        hi = hi.max(*y);
                                    }
                                }
                            }
                            if lo <= hi {
                                let pad = if hi - lo > 1e-12 { (hi - lo) * 0.05 } else { lo.abs().max(1.0) * 0.1 };
                                pu.set_plot_bounds_y(lo - pad..=hi + pad);
                            }
                        }
                        let mut lines: Vec<Trace> = vec![];
                        for e in &entries {
                            if hidden.contains(&(s.block, e.label.clone())) {
                                continue;
                            }
                            let line = Line::new(format!("{}{}", e.prefix, e.label), pts(e.t, e.v)).color(e.colour).width(e.width)
                                .highlight(pointed.as_ref() == Some(&e.label));
                            lines.push(match e.dash {
                                2 => Trace::Line(line.style(egui_plot::LineStyle::dashed_loose())),
                                3 => Trace::Line(line.style(egui_plot::LineStyle::dotted_dense())),
                                4 => Trace::DashDot(DashDotLine::new(line, e.t, e.v, e.colour, e.width)),
                                _ => Trace::Line(line),
                            });
                        }
                        if bottom {
                            lines.reverse();
                        }
                        for l in lines {
                            match l {
                                Trace::Line(l) => pu.line(l),
                                Trace::DashDot(l) => pu.add(l),
                            }
                        }
                        if let Some(t) = cursor {
                            pu.vline(VLine::new("", t).color(pal().cursor).width(1.0));
                        }
                        // the data cursors (the second dashed) and a dot on each signal where they cross it
                        for (c, tc) in ct.iter().take(ncur).enumerate() {
                            // neutral ink: no trace or reference has its colour
                            let mut l = VLine::new("", *tc).color(pal().ink.gamma_multiply(0.8)).width(1.5);
                            if c == 1 {
                                l = l.style(egui_plot::LineStyle::dashed_dense());
                            }
                            pu.vline(l);
                            for i in g.iter().copied() {
                                let v = &s.traces[i].2;
                                let n = v.len().min(shown_n(&out.t));
                                if let Some(y) = value_at(&out.t[..n], &v[..n], *tc) {
                                    pu.points(egui_plot::Points::new("", vec![[*tc, y]]).color(colour(i)).radius(3.5));
                                }
                            }
                        }
                    });
                    // the data cursors: grab one near the pointer and drag it along time; the value of
                    // each signal written beside its dot, the cursor's number at the top
                    let mut on_cursor = false;
                    if ncur > 0 {
                        let r = &shown.response;
                        let fr = *shown.transform.frame();
                        let xs: Vec<f32> = ct.iter().take(ncur)
                            .map(|t| shown.transform.position_from_point(&egui_plot::PlotPoint::new(*t, 0.0)).x).collect();
                        if let Some(p) = r.hover_pos() {
                            let hit = (0..ncur).filter(|c| (xs[*c] - p.x).abs() <= 6.0)
                                .min_by(|a, b| (xs[*a] - p.x).abs().total_cmp(&(xs[*b] - p.x).abs()));
                            if let Some(c) = hit {
                                on_cursor = true;
                                near_any = true;
                                ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                                if grab.is_none() && ui.input(|i| i.pointer.primary_pressed()) {
                                    grab = Some((c, key));
                                }
                            }
                        }
                        if let Some((c, k)) = grab {
                            if k == key {
                                on_cursor = true;
                                if let Some(p) = ui.ctx().pointer_latest_pos() {
                                    ct[c] = shown.transform.value_from_position(p).x.clamp(0.0, t_end.max(out.t.last().copied().unwrap_or(0.0)));
                                }
                                ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                                if !ui.input(|i| i.pointer.primary_down()) {
                                    grab = None;
                                }
                                ui.ctx().request_repaint();
                            }
                        }
                        let font = egui::FontId::proportional(11.0);
                        for c in 0..ncur {
                            if !fr.x_range().contains(xs[c]) {
                                continue;
                            }
                            ui.painter().text(egui::pos2(xs[c] + 3.0, fr.top() + 1.0), Align2::LEFT_TOP, format!("{}", c + 1),
                                              egui::FontId::proportional(12.0), pal().ink);
                            // WP56 (F346): the values in one flag per cursor, rows in the order of the
                            // dots (top first) and pushed apart so none overlaps, on a background, left
                            // of the cursor near the plot's right edge
                            let mut rows: Vec<(f32, String, Color32)> = vec![];
                            for i in g.iter().copied() {
                                let v = &s.traces[i].2;
                                let n = v.len().min(shown_n(&out.t));
                                let Some(y) = value_at(&out.t[..n], &v[..n], ct[c]) else { continue };
                                let p = shown.transform.position_from_point(&egui_plot::PlotPoint::new(ct[c], y));
                                if fr.contains(p) {
                                    rows.push((p.y, crate::core::fmt_sig4(y), colour(i)));
                                }
                            }
                            if rows.is_empty() {
                                continue;
                            }
                            rows.sort_by(|a, b| a.0.total_cmp(&b.0));
                            let rh = 14.0;
                            let mut ys: Vec<f32> = rows.iter().map(|r| r.0 - rh / 2.0).collect();
                            for k in 1..ys.len() {
                                ys[k] = ys[k].max(ys[k - 1] + rh);
                            }
                            let over = (ys[ys.len() - 1] + rh - fr.bottom()).max(0.0);
                            let top = fr.top() + 16.0;
                            for y in ys.iter_mut() {
                                *y = (*y - over).max(top);
                            }
                            for k in 1..ys.len() {
                                ys[k] = ys[k].max(ys[k - 1] + rh);
                            }
                            let galleys: Vec<_> = rows.iter().map(|r| ui.painter().layout_no_wrap(r.1.clone(), font.clone(), r.2)).collect();
                            let w = galleys.iter().map(|g| g.size().x).fold(0.0, f32::max) + 8.0;
                            let left = xs[c] + 6.0 + w > fr.right();
                            let x = if left { xs[c] - 6.0 - w } else { xs[c] + 6.0 };
                            // a background under each run of touching rows (values far apart get their own)
                            let mut k0 = 0;
                            for k in 1..=ys.len() {
                                if k == ys.len() || ys[k] > ys[k - 1] + rh + 0.5 {
                                    let bg = Rect::from_min_max(egui::pos2(x, ys[k0] - 1.0), egui::pos2(x + w, ys[k - 1] + rh + 1.0));
                                    ui.painter().rect(bg, 3.0, pal().overlay, Stroke::new(0.5, pal().faint), StrokeKind::Inside);
                                    k0 = k;
                                }
                            }
                            for (gal, y) in galleys.into_iter().zip(&ys) {
                                ui.painter().galley(egui::pos2(x + 4.0, *y), gal, pal().ink);
                            }
                        }
                    }
                    // the cursor's time, on the bottom plot of a stack, painted at the edge of the plot away
                    // from the legend (F269: never in it), and on the cursor's left near the right edge so it
                    // stays inside (a plot item there would widen the y range)
                    if xr.is_none() {
                        let b = shown.transform.bounds();
                        xr = Some((b.min()[0], b.max()[0]));
                    }
                    {
                        let b = shown.transform.bounds();
                        bounds.insert((s.name.clone(), gi), [b.min()[0], b.max()[0], b.min()[1], b.max()[1]]);
                    }
                    if mode != ScopeMode::Pan {
                        let r = &shown.response;
                        let fr = *shown.transform.frame();
                        if r.drag_started_by(egui::PointerButton::Primary) && !on_cursor {
                            if let Some(p) = r.interact_pointer_pos() {
                                new_box = Some((key, p));
                            }
                        }
                        if let (Some((k, p0)), Some(p1)) = (zbox, ui.ctx().pointer_latest_pos()) {
                            if k == key {
                                // the box: a time band across the plot, a y band, or both
                                let (a, b) = (p0.min(p1), p0.max(p1));
                                let rect = match mode {
                                    ScopeMode::X => Rect::from_x_y_ranges(a.x..=b.x, fr.y_range()),
                                    ScopeMode::Y => Rect::from_x_y_ranges(fr.x_range(), a.y..=b.y),
                                    _ => Rect::from_two_pos(a, b),
                                }.intersect(fr);
                                ui.painter().rect(rect, 0.0, pal().select.gamma_multiply(0.15), Stroke::new(1.0, pal().select), StrokeKind::Inside);
                                if r.drag_stopped() || !ui.input(|i| i.pointer.primary_down()) {
                                    new_box = None;
                                    let (va, vb) = (shown.transform.value_from_position(rect.min), shown.transform.value_from_position(rect.max));
                                    // a click or a tiny drag is not a zoom
                                    if rect.width() > 4.0 && rect.height() > 4.0 {
                                        let (x0, x1) = (va.x.min(vb.x), va.x.max(vb.x));
                                        let (y0, y1) = (va.y.min(vb.y), va.y.max(vb.y));
                                        if mode != ScopeMode::Y {
                                            asked.0 = Some((x0, x1));
                                        }
                                        if mode != ScopeMode::X {
                                            asked.1 = Some((key, (y0, y1)));
                                        }
                                    }
                                }
                                ui.ctx().request_repaint();
                            }
                        }
                        if r.hovered() && !on_cursor {
                            ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
                        }
                    }
                    if let (Some(t), true) = (cursor, last) {
                        let fr = shown.transform.frame();
                        let x = shown.transform.position_from_point(&egui_plot::PlotPoint::new(t, 0.0)).x;
                        if fr.x_range().contains(x) {
                            let font = egui::FontId::proportional(11.0);
                            let text = format!("t = {} s", crate::core::fmt(t));
                            let w = ui.fonts_mut(|f| f.layout_no_wrap(text.clone(), font.clone(), egui::Color32::WHITE).size().x);
                            let right = x + 3.0 + w > fr.right() - 2.0;
                            let (y, vy) = if bottom { (fr.top() + 2.0, egui::Align::TOP) } else { (fr.bottom() - 2.0, egui::Align::BOTTOM) };
                            let (px, hx) = if right { (x - 3.0, egui::Align::RIGHT) } else { (x + 3.0, egui::Align::LEFT) };
                            ui.painter().text(egui::pos2(px, y), egui::Align2([hx, vy]), text, font, ui.visuals().weak_text_color());
                        }
                    }
                }
                // the cursors' readout (Simulink's Cursor Measurements): each signal at t₁ (and t₂, Δ)
                if ncur > 0 {
                    let dt = ct[1] - ct[0];
                    egui::Grid::new(("scope_cursor_table", s.block)).striped(true).spacing([18.0, 2.0]).show(ui, |ui| {
                        ui.label(RichText::new("📍 Cursors").small().strong().color(pal().heading));
                        ui.label(RichText::new(format!("1:  t = {} s", crate::core::fmt_sig4(ct[0]))).small().strong());
                        if ncur == 2 {
                            ui.label(RichText::new(format!("2:  t = {} s", crate::core::fmt_sig4(ct[1]))).small().strong());
                            let f = if dt.abs() > 1e-12 { format!("   (1/Δt = {} Hz)", crate::core::fmt_sig4(1.0 / dt.abs())) } else { String::new() };
                            ui.label(RichText::new(format!("Δ = 2 − 1:  Δt = {} s{f}", crate::core::fmt_sig4(dt))).small().strong());
                        }
                        ui.end_row();
                        for (i, (name, unit, v)) in s.traces.iter().enumerate() {
                            let n = v.len().min(shown_n(&out.t));
                            let at = |x: f64| value_at(&out.t[..n], &v[..n], x);
                            let u = if unit.is_empty() { String::new() } else { format!(" [{unit}]") };
                            ui.label(RichText::new(format!("● {name}{u}")).small().color(colour(i)));
                            let show = |y: Option<f64>| y.map_or("–".to_string(), crate::core::fmt_sig4);
                            let (y1, y2) = (at(ct[0]), at(ct[1]));
                            ui.label(RichText::new(show(y1)).small());
                            if ncur == 2 {
                                ui.label(RichText::new(show(y2)).small());
                                ui.label(RichText::new(show(y1.zip(y2).map(|(a, b)| b - a))).small());
                            }
                            ui.end_row();
                        }
                    });
                    ui.add_space(4.0);
                }
            }
        });
        self.scope_box = new_box;
        self.scope_ct = ct;
        self.scope_grab = grab;
        self.scope_hidden = hidden;
        f.near |= near_any;
        f.bounds.extend(bounds);
        f.xr = f.xr.or(xr);
        f.drawn = true;
        match act {
            Some((name, "edit")) => self.scope_edit = Some(name),
            Some((_, "all")) => self.reveal = None,
            Some((name, k)) => self.export_scope(&name, k, None),
            None => {}
        }
        if asked.0.is_some() || asked.1.is_some() {
            self.scope_set_x = asked.0;
            self.scope_set_y = asked.1;
            // auto-scale y would undo a y zoom at once
            if asked.1.is_some() {
                self.scope_auto_y = false;
            }
            ui.ctx().request_repaint();
        }
        if set_x.is_some() || set_y.is_some() {
            ui.ctx().request_repaint();
        }
    }

    /// A strip pinned at the top of the canvas while the model cannot run (audit 2026-12-11 #3): the
    /// first problem (or the one picked with ‹ ›), and a button that selects its block. It does not
    /// scroll away with the right panel's list.
    fn error_strip(&mut self, ui: &mut Ui) {
        if self.diagram.blocks.is_empty() {
            return;
        }
        let errs: Vec<usize> = self.issues.iter().enumerate().filter(|(_, i)| i.error).map(|(k, _)| k).collect();
        if errs.is_empty() {
            self.strip_idx = 0;
            return;
        }
        let k = self.strip_idx.min(errs.len() - 1);
        let issue = self.issues[errs[k]].clone();
        let mut pick = None;
        let fill = blend(ui.visuals().panel_fill, pal().bad, 0.14);
        egui::Panel::top("scape_error_strip").frame(egui::Frame::new().fill(fill).inner_margin(egui::Margin::symmetric(8, 4))
            .stroke(Stroke::new(1.0, pal().bad))).show(ui, |ui| {
            ui.horizontal(|ui| {
                if errs.len() > 1 {
                    if ui.small_button("‹").on_hover_text("Previous problem").clicked() {
                        self.strip_idx = (k + errs.len() - 1) % errs.len();
                    }
                    ui.label(format!("{} of {}", k + 1, errs.len()));
                    if ui.small_button("›").on_hover_text("Next problem").clicked() {
                        self.strip_idx = (k + 1) % errs.len();
                    }
                }
                if let Some(b) = issue.block {
                    if ui.button("Select block").on_hover_text("Select the block this problem is in").clicked() {
                        pick = Some((b, issue.blocks.clone()));
                    }
                }
                ui.add(egui::Label::new(RichText::new(format!("✖ Cannot run · {}", issue.msg)).color(pal().bad).strong()).truncate())
                    .on_hover_text(&issue.msg);
            });
        });
        if let Some((b, all)) = pick {
            self.switch_to(vec![]);
            self.sel = Some(Sel::Block(b));
            if all.len() > 1 {
                self.multi = all;
            }
        }
    }

    /// The model's tab and a tab per open subsystem, above the canvas.
    fn tabs_ui(&mut self, ui: &mut Ui) {
        self.check_tabs();
        let mut go: Option<Vec<u32>> = None;
        let mut close: Option<usize> = None;
        let mut win: Option<Vec<u32>> = None;
        ui.horizontal(|ui| {
            // "•": changes not saved yet (WP58)
            let model = RichText::new(format!("🏠 {}{}", self.model_name(), if self.modified() { " •" } else { "" })).strong();
            if ui.add(egui::Button::selectable(self.path.is_empty(), model)).on_hover_text("The whole model").clicked() {
                go = Some(vec![]);
            }
            for (k, p) in self.tabs.iter().enumerate() {
                ui.separator();
                let label = RichText::new(format!("▣ {}", self.tab_label(p)));
                if ui.add(egui::Button::selectable(self.path == *p, label)).on_hover_text("Subsystem (its Inports, Outports and \
                    Connection Ports are its ports)").clicked() {
                    go = Some(p.clone());
                }
                if ui.small_button("✕").on_hover_text("Close this tab").clicked() {
                    close = Some(k);
                }
            }
            if self.tabs.is_empty() {
                ui.label(RichText::new("Double-click a subsystem to open it in a tab; ⧉ Group makes one from the selected blocks.")
                    .small().weak());
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.button("⧉ New window").on_hover_text("Show this level in a window of its own, e.g. to see the model \
                    and a subsystem side by side or on a second screen (Simulink: Open in New Window). Both show the same \
                    model: edits, undo and ▶ Run are shared.").clicked() {
                    win = Some(self.path.clone());
                }
            });
        });
        if let Some(p) = win {
            self.open_window(p);
        }
        if let Some(k) = close {
            let p = self.tabs.remove(k);
            if self.path.starts_with(&p) {
                self.switch_to(p[..p.len() - 1].to_vec());
            }
        } else if let Some(p) = go {
            self.switch_to(p);
        }
    }

    fn canvas(&mut self, ui: &mut Ui, shared: &mut Shared, add_at: Option<BType>) {
        // a canvas window shows the canvas alone (the lab card and the tabs are the main window's)
        if !self.in_window {
            set_builder_card(self.diagram.card.as_ref());
            if let Some(c) = &self.diagram.card {
                // Fit closes the card when the diagram would otherwise be too small to read (F116)
                card_ui_open(ui, c, "builder", self.collapse_card.then_some(false));
                self.collapse_card = false;
                ui.add_space(2.0);
            }
            self.tabs_ui(ui);
        }
        if self.locked() {
            self.read_only_bar(ui, shared);
        }
        let (rect, resp) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        self.canvas_rect = Some(rect);
        // fit once the canvas has its size (on the first frames the window and the lab card are still settling)
        if self.fit_pending && rect.width() > 200.0 && rect.height() > 150.0 && ui.ctx().cumulative_frame_nr() > 2 {
            self.fit_pending = false;
            let ppp = ui.ctx().pixels_per_point();
            let (small, height_bound) = self.fit(rect, ppp);
            if height_bound && (small || rect.height() < CARD_FOLD_H) && self.diagram.card.is_some() && !self.card_folded {
                // a short canvas or names too small to read, and the height limits the zoom: close
                // the lab card and fit again in the room it leaves (F206); a width-bound fit would
                // gain nothing, so the card stays open (F258)
                self.collapse_card = true;
                self.card_folded = true;
                self.fit_pending = true;
            }
        }
        let pointer = ui.input(|i| i.pointer.interact_pos()).or_else(|| ui.input(|i| i.pointer.hover_pos()));
        // only when the canvas is on top there: a window over it (Block help, the floating 3-D view)
        // keeps its wheel and hover, even when its own scroll has reached the end
        let layer = ui.layer_id();
        let inside = pointer.filter(|p| rect.contains(*p) && ui.ctx().layer_id_at(*p).is_none_or(|l| l == layer));
        let hover_port = inside.and_then(|p| self.hit_port(rect, p));
        let hover_block = if hover_port.is_none() { inside.and_then(|p| self.hit_block(rect, p)) } else { None };
        let painter = ui.painter_at(rect);
        self.draw(&painter, rect, hover_port.as_ref(), hover_block);
        if self.zoom < min_legible_zoom(ui.ctx().pixels_per_point()) - 1e-3 {
            // Fit shows everything; say when that makes the names small (F206)
            let g = painter.layout_no_wrap("Zoomed out to fit: names are small, zoom in with the mouse wheel".into(),
                                           FontId::proportional(12.0), pal().ink);
            // above the view tools' box at the bottom right, which a narrow canvas would make it run under
            let r = Rect::from_min_size(rect.left_bottom() + vec2(8.0, -g.size().y - 50.0), g.size() + vec2(12.0, 6.0));
            painter.rect_filled(r, 4.0, pal().tile);
            painter.rect_stroke(r, 4.0, Stroke::new(1.0, pal().warn), StrokeKind::Inside);
            painter.galley(r.min + vec2(6.0, 3.0), g, pal().ink);
        }

        // add from the library (click: at the middle of the view)
        let mut new_block = |this: &mut Self, t: BType, at: Pos2| {
            let c = this.to_canvas(rect, at) - vec2(BLOCK_W / 2.0, 20.0);
            let id = this.cur_mut().add(t.default_kind(), [(c.x / 10.0).round() * 10.0, (c.y / 10.0).round() * 10.0]);
            this.sel = Some(Sel::Block(id));
            this.dirty = true;
            shared.status = format!("Added {}", this.cur().block(id).unwrap().name);
        };
        if let Some(t) = add_at {
            new_block(self, t, rect.center());
        }
        if let Some(t) = resp.dnd_hover_payload::<BType>() {
            if let Some(p) = pointer {
                let r = Rect::from_center_size(p, vec2(BLOCK_W, 46.0) * self.zoom);
                painter.rect_stroke(r, 5.0, Stroke::new(1.5, pal().select), StrokeKind::Inside);
                painter.text(r.center_bottom() + vec2(0.0, 4.0), Align2::CENTER_TOP, format!("Drop to add a {}", t.label()),
                             FontId::proportional(12.0), pal().ok);
            }
        }
        // (asking for the wrong type would throw the payload away)
        let holds = |tool: bool| if tool { egui::DragAndDrop::has_payload_of_type::<ToolDrag>(ui.ctx()) } else { egui::DragAndDrop::has_payload_of_type::<BType>(ui.ctx()) };
        if let Some(t) = holds(false).then(|| resp.dnd_release_payload::<BType>()).flatten() {
            if let Some(p) = pointer {
                new_block(self, *t, p);
            }
        }
        // a toolbox's block, clicked in the Library or dropped here
        let mut new_tool = self.tools.add.take().map(|f| (f, rect.center()));
        if let (Some(t), Some(p)) = (resp.dnd_hover_payload::<ToolDrag>(), pointer) {
            let r = Rect::from_center_size(p, vec2(BLOCK_W, 70.0) * self.zoom);
            painter.rect_stroke(r, 5.0, Stroke::new(1.5, pal().select), StrokeKind::Inside);
            painter.text(r.center_bottom() + vec2(0.0, 4.0), Align2::CENTER_TOP, format!("Drop to add {}", t.1),
                         FontId::proportional(12.0), pal().ok);
        }
        if let (Some(t), Some(p)) = (holds(true).then(|| resp.dnd_release_payload::<ToolDrag>()).flatten(), pointer) {
            new_tool = Some((t.0.clone(), p));
        }
        if let Some((f, p)) = new_tool {
            let at = self.to_canvas(rect, p);
            if let Some(m) = self.add_tool(&f, at) {
                shared.status = m;
            }
        }
        // Quick insert: a click elsewhere on the canvas closes it
        if self.quick.is_some() && (resp.clicked() || resp.drag_started() || resp.secondary_clicked()) {
            self.quick = None;
        }
        if let Some(t) = self.quick_ui(ui, rect) {
            let at = self.quick.take().map(|q| q.at).unwrap_or([0.0, 0.0]);
            match t {
                QuickHit::Block(t) => {
                    let id = self.cur_mut().add(t.default_kind(), [(at[0] / 10.0).round() * 10.0, (at[1] / 10.0).round() * 10.0]);
                    self.sel = Some(Sel::Block(id));
                    self.multi.clear();
                    self.dirty = true;
                    shared.status = format!("Added {} (Quick insert)", self.cur().block(id).unwrap().name);
                }
                QuickHit::Tool(f, ..) => {
                    if let Some(m) = self.add_tool(&f, vec2(at[0] + BLOCK_W / 2.0, at[1] + 20.0)) {
                        shared.status = m;
                    }
                }
            }
        }

        // a wire drawn click by click (N9): every click on the canvas places a bend, a click on a port
        // or a line ends it; nothing else on the canvas reacts meanwhile
        if let Some((from, bends)) = self.drawing.clone() {
            if let Some(p) = pointer.filter(|p| rect.contains(*p)) {
                self.wire_preview(&painter, rect, &from, &bends, p, None);
            }
            let tip = "Drawing a wire · click: a bend · click a port or a line: end · Backspace: remove the last bend · Esc or right-click: cancel";
            let g = painter.layout_no_wrap(tip.into(), FontId::proportional(12.0), pal().ink);
            let r = Rect::from_min_size(rect.left_top() + vec2(8.0, 8.0), g.size() + vec2(12.0, 6.0));
            painter.rect_filled(r, 4.0, pal().tile);
            painter.rect_stroke(r, 4.0, Stroke::new(1.0, pal().select), StrokeKind::Inside);
            painter.galley(r.min + vec2(6.0, 3.0), g, pal().ink);
            if resp.secondary_clicked() {
                self.drawing = None;
                shared.status = "Wire cancelled".into();
            } else if let Some(p) = pointer.filter(|_| resp.clicked()) {
                if self.finish_wire(rect, &from, bends.clone(), p, shared) {
                    self.drawing = None;
                } else if self.hit_block(rect, p).is_none() {
                    let c = self.to_canvas(rect, p);
                    let q = [(c.x / 5.0).round() * 5.0, (c.y / 5.0).round() * 5.0];
                    if let Some((_, b)) = self.drawing.as_mut() {
                        if b.last() != Some(&q) {
                            b.push(q);
                        }
                    }
                } else {
                    shared.status = "End the wire on a port (or on a line), not on the block".into();
                }
            }
            // the wheel still zooms about the pointer (Shift+wheel pans)
            if let Some(p) = inside {
                self.wheel(ui, rect, p);
            }
            ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
            self.canvas_tools(ui, rect);
            return;
        }

        // dragging, as in Simulink: the middle button (or Space + left drag) pans; the left button
        // selects, moves and wires; Ctrl + left drag or a right drag on a block copies it, on a line
        // branches from it; a right drag on the empty canvas pans
        if resp.drag_started_by(egui::PointerButton::Middle)
            || (self.space_held && resp.drag_started_by(egui::PointerButton::Primary)) {
            self.space_used = true;
            self.drag = Some(Drag::Pan);
        } else if resp.drag_started_by(egui::PointerButton::Secondary) {
            let origin = ui.input(|i| i.pointer.press_origin()).unwrap_or(rect.center());
            self.drag = if let Some(d) = self.hit_block(rect, origin).and_then(|id| self.start_copy_drag(rect, origin, id)) {
                shared.status = "Copy: drop it where it goes (a right drag or Ctrl+drag copies, as in Simulink)".into();
                Some(d)
            } else if let Some(i) = self.hit_block(rect, origin).is_none().then(|| self.hit_wire(rect, origin)).flatten() {
                shared.status = "Branch from the line: drop it on an input (or a frame), or release on the canvas to place bends".into();
                Some(Drag::Wire { from: self.cur().wires[i].a.clone(), at: Some(self.to_canvas(rect, origin)) })
            } else {
                Some(Drag::Pan)
            };
        } else if resp.drag_started_by(egui::PointerButton::Primary) {
            let origin = ui.input(|i| i.pointer.press_origin()).unwrap_or(rect.center());
            let extend = ui.input(|i| i.modifiers.shift || i.modifiers.command);
            let copy = ui.input(|i| i.modifiers.command).then(|| self.hit_block(rect, origin)).flatten()
                .filter(|_| self.hit_resize(rect, origin).is_none() && self.hit_port(rect, origin).is_none())
                .and_then(|id| self.start_copy_drag(rect, origin, id));
            self.drag = if let Some(d) = copy {
                shared.status = "Copy: drop it where it goes (Ctrl+drag or a right drag copies, as in Simulink)".into();
                Some(d)
            } else if let Some(pr) = self.hit_port(rect, origin) {
                // a port wins over the resize handle at the corner
                Some(Drag::Wire { from: pr, at: None })
            } else if let Some(id) = self.hit_resize(rect, origin) {
                Some(Drag::Resize { id })
            } else if let Some(i) = ui.input(|i| i.modifiers.command).then(|| self.hit_block(rect, origin).is_none())
                .filter(|b| *b).and_then(|_| self.hit_wire(rect, origin)) {
                // Ctrl+drag on a line: a branch from its source, as in Simulink (N9)
                shared.status = "Branch from the line: drop it on an input (or a frame), or release on the canvas to place bends".into();
                Some(Drag::Wire { from: self.cur().wires[i].a.clone(), at: Some(self.to_canvas(rect, origin)) })
            } else if extend && self.hit_block(rect, origin).is_none() {
                Some(Drag::Select { from: self.to_canvas(rect, origin), add: true })
            } else if let Some(src) = self.hit_block(rect, origin).is_none().then(|| self.hit_dot(rect, origin)).flatten() {
                Some(Drag::Branch { src })
            } else if let Some((i, Some(vertical))) = self.hit_block(rect, origin).is_none().then(|| self.hit_wire_seg(rect, origin)).flatten() {
                self.sel = Some(Sel::Wire(i));
                let at = (!self.cur().wires[i].pts.is_empty()).then(|| self.seg_coord(rect, i, origin, vertical)).flatten();
                Some(Drag::Route { i, vertical, at })
            } else if let Some(id) = self.hit_block(rect, origin) {
                if !self.multi.contains(&id) {
                    self.multi.clear();
                }
                self.sel = Some(Sel::Block(id));
                let b = self.cur().block(id).unwrap();
                Some(Drag::Move { id, off: self.to_canvas(rect, origin) - vec2(b.pos[0], b.pos[1]), start: b.pos })
            } else {
                Some(Drag::Select { from: self.to_canvas(rect, origin), add: false })
            };
        }
        if resp.drag_started() && self.read_only.is_some()
            && matches!(self.drag, Some(Drag::Move { .. } | Drag::Resize { .. } | Drag::Wire { .. } | Drag::Route { .. } | Drag::Branch { .. }))
            && scape::same_structure(self.history.base(), &self.read_only.as_ref().unwrap().1) {
            // a read-only example: no moving, resizing, copying or wiring (a copy drag already pasted)
            self.drag = None;
            shared.status = self.refuse_edit();
        }
        if resp.dragged() {
            match &self.drag {
                Some(Drag::Resize { id }) => {
                    let id = *id;
                    if let (Some(p), Some(b)) = (pointer, self.cur().block(id).cloned()) {
                        let c = self.to_canvas(rect, p);
                        let m = b.min_size();
                        let snap = |v: f32| (v / 5.0).round() * 5.0;
                        let s = [snap(c.x - b.pos[0]).max(m[0]), snap(c.y - b.pos[1]).max(m[1])];
                        if let Some(bm) = self.cur_mut().block_mut(id) {
                            bm.size = if s == bm.default_size() { None } else { Some(s) };
                        }
                    }
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeNwSe);
                }
                Some(Drag::Move { id, off, start }) => {
                    if let Some(p) = pointer {
                        let c = self.to_canvas(rect, p) - *off;
                        let (id, mut snapped) = (*id, [(c.x / 5.0).round() * 5.0, (c.y / 5.0).round() * 5.0]);
                        // Shift during the drag: horizontal or vertical only, as in Simulink
                        if ui.input(|i| i.modifiers.shift) {
                            if (snapped[0] - start[0]).abs() >= (snapped[1] - start[1]).abs() {
                                snapped[1] = start[1];
                            } else {
                                snapped[0] = start[0];
                            }
                        }
                        // the other selected blocks move along
                        let others: Vec<u32> = self.multi.iter().copied().filter(|o| *o != id).collect();
                        let mut moved = None;
                        if let Some(b) = self.cur_mut().block_mut(id) {
                            moved = Some([snapped[0] - b.pos[0], snapped[1] - b.pos[1]]);
                            b.pos = snapped;
                        }
                        if let Some(d) = moved {
                            for o in others {
                                if let Some(ob) = self.cur_mut().block_mut(o) {
                                    ob.pos = [ob.pos[0] + d[0], ob.pos[1] + d[1]];
                                }
                            }
                        }
                    }
                }
                Some(Drag::Pan) => {
                    self.pan += ui.input(|i| i.pointer.delta());
                    ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                }
                Some(Drag::Select { from, .. }) => {
                    if let Some(p) = pointer {
                        let a = self.to_screen(rect, [from.x, from.y]);
                        let r = Rect::from_two_pos(a, p);
                        painter.rect_filled(r, 0.0, pal().select.gamma_multiply(0.12));
                        painter.rect_stroke(r, 0.0, Stroke::new(1.2, pal().select), StrokeKind::Inside);
                    }
                }
                Some(Drag::Branch { src }) => {
                    let src = src.clone();
                    if let Some(p) = pointer {
                        // every wire leaving this output that runs through the trunk moves with it
                        let x = (self.to_canvas(rect, p).x / 5.0).round() * 5.0;
                        let through: Vec<usize> = (0..self.cur().wires.len()).filter(|&i| {
                            let w = &self.cur().wires[i];
                            w.a == src && w.y.is_none() && (w.x.is_some() || wire_route::is_auto_forward(self.cur(), i))
                        }).collect();
                        for i in through {
                            self.cur_mut().wires[i].x = Some(x);
                        }
                    }
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                }
                Some(Drag::Route { i, vertical, at }) => {
                    let (i, vertical, at) = (*i, *vertical, *at);
                    if let Some(p) = pointer {
                        let c = self.to_canvas(rect, p);
                        let snap = |v: f32| (v / 5.0).round() * 5.0;
                        let drawn = self.cur().wires.get(i).is_some_and(|w| !w.pts.is_empty());
                        if drawn {
                            // a wire drawn through bends: the bends on this segment move with it
                            if let (Some(old), Some(w)) = (at, self.cur_mut().wires.get_mut(i)) {
                                let new = snap(if vertical { c.x } else { c.y });
                                for q in w.pts.iter_mut() {
                                    let k = if vertical { 0 } else { 1 };
                                    if (q[k] - old).abs() < 0.6 {
                                        q[k] = new;
                                    }
                                }
                                self.drag = Some(Drag::Route { i, vertical, at: Some(new) });
                            }
                        } else if let Some(w) = self.cur_mut().wires.get_mut(i) {
                            if vertical {
                                (w.x, w.y) = (Some((c.x / 5.0).round() * 5.0), None);
                            } else {
                                (w.x, w.y) = (None, Some((c.y / 5.0).round() * 5.0));
                            }
                        }
                    }
                    ui.ctx().set_cursor_icon(if vertical { egui::CursorIcon::ResizeHorizontal } else { egui::CursorIcon::ResizeVertical });
                }
                Some(Drag::Wire { from, at }) => {
                    if let Some(p) = pointer {
                        let (from, at) = (from.clone(), *at);
                        self.wire_preview(&painter, rect, &from, &[], p, at);
                    }
                }
                None => {}
            }
        }
        if resp.drag_stopped() {
            if let (Some(Drag::Select { from, add }), Some(p)) = (&self.drag, pointer) {
                let r = Rect::from_two_pos(self.to_screen(rect, [from.x, from.y]), p);
                let mut ids: Vec<u32> = vec![];
                if *add {
                    // Shift/Ctrl: keep what was selected
                    ids = if self.multi.is_empty() { match self.sel { Some(Sel::Block(id)) => vec![id], _ => vec![] } } else { self.multi.clone() };
                }
                for b in self.cur().blocks.iter().filter(|b| r.intersects(self.block_rect(rect, b))) {
                    if !ids.contains(&b.id) {
                        ids.push(b.id);
                    }
                }
                self.sel = ids.first().map(|&b| Sel::Block(b));
                self.multi = if ids.len() > 1 { ids } else { vec![] };
                if !self.multi.is_empty() {
                    shared.status = format!("{} blocks selected: ⧉ Group (Ctrl+G) puts them into a subsystem", self.multi.len());
                }
            }
            if let Some(Drag::Wire { from, .. }) = self.drag.take() {
                if let Some(p) = pointer.filter(|p| rect.contains(*p)) {
                    let near_start = self.port_pos(rect, &from).is_some_and(|(s, _)| s.distance(p) < 10.0);
                    if !near_start && !self.finish_wire(rect, &from, vec![], p, shared) && self.hit_block(rect, p).is_none() {
                        // released on the canvas: a bend there, and the wire goes on click by click (N9)
                        let c = self.to_canvas(rect, p);
                        self.drawing = Some((from, vec![[(c.x / 5.0).round() * 5.0, (c.y / 5.0).round() * 5.0]]));
                        shared.status = "Drawing a wire: click to place bends, click a port or a line to end it. \
                                         Backspace removes the last bend; Esc or right-click cancels".into();
                    }
                }
            }
            self.drag = None;
        }
        // double-click a Scope block: the Scopes window comes to the front (as a Simulink Scope opens)
        let scope_hit = pointer.and_then(|p| self.hit_block(rect, p))
            .filter(|id| matches!(self.cur().block(*id).map(|b| &b.kind), Some(BKind::Scope { .. })));
        if resp.double_clicked() && scope_hit.is_some() {
            self.sel = scope_hit.map(Sel::Block);
            match scope_hit.and_then(|id| self.scope_name_of(id)).filter(|_| self.scopes_are_split()) {
                Some(n) => self.open_scope(&n),
                None => shared.app_req.push("scopes"),
            }
            return;
        }
        // double-click a subsystem: open it in a tab
        let sub_hit = pointer.and_then(|p| self.hit_block(rect, p))
            .filter(|id| matches!(self.cur().block(*id).map(|b| &b.kind), Some(BKind::Subsystem { .. })));
        if resp.double_clicked() && sub_hit.is_some() {
            let id = sub_hit.unwrap();
            self.sel = Some(Sel::Block(id));
            if self.cur().mask_of(id).is_some() {
                // a masked subsystem: its parameter dialog (Ctrl+U looks under the mask)
                self.mask_dialog = Some((self.path.clone(), id));
            } else {
                self.open_sub(id);
            }
            return;
        }
        // double-click a branch point: its wires are routed automatically again
        if resp.double_clicked() {
            if let Some(src) = pointer.filter(|p| self.hit_block(rect, *p).is_none()).and_then(|p| self.hit_dot(rect, p)) {
                for w in self.cur_mut().wires.iter_mut().filter(|w| w.a == src) {
                    w.reset_route();
                }
                shared.status = "Branch routed automatically again".into();
                return;
            }
        }
        // double-click a wire: route it automatically again
        if resp.double_clicked() {
            if let Some((i, _)) = pointer.filter(|p| self.hit_block(rect, *p).is_none()).and_then(|p| self.hit_wire_seg(rect, p)) {
                if let Some(w) = self.cur_mut().wires.get_mut(i) {
                    w.reset_route();
                    shared.status = "Wire routed automatically again".into();
                }
            } else if let Some(p) = pointer.filter(|p| self.hit_block(rect, *p).is_none() && self.hit_dot(rect, *p).is_none()) {
                // double-click the empty canvas: Quick insert, as in Simulink
                self.open_quick(rect, p, String::new());
            }
        }
        // typing a letter over the empty canvas opens Quick insert with it (Simulink)
        if self.quick.is_none() && self.drawing.is_none() && self.drag.is_none() && !self.space_held
            && !ui.ctx().text_edit_focused() {
            if let Some(p) = inside {
                let typed = ui.input(|i| {
                    if i.modifiers.command || i.modifiers.alt {
                        return None;
                    }
                    i.events.iter().find_map(|e| match e {
                        egui::Event::Text(t) if t.chars().next().is_some_and(|c| c.is_alphanumeric()) => Some(t.clone()),
                        _ => None,
                    })
                });
                if let Some(t) = typed {
                    self.open_quick(rect, p, t);
                }
            }
        }
        // hovering a branch point: it moves sideways
        if self.drag.is_none() {
            if let Some(p) = inside.filter(|p| self.hit_port(rect, *p).is_none() && self.hit_block(rect, *p).is_none()) {
                if self.hit_dot(rect, p).is_some() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                    resp.clone().on_hover_text("Branch point: drag it to move where the wires split (double-click: automatic)");
                }
            }
        }
        // hovering a movable wire segment shows which way it moves
        if self.drag.is_none() {
            if let Some(p) = inside.filter(|p| self.hit_port(rect, *p).is_none() && self.hit_block(rect, *p).is_none()) {
                if let Some((_, Some(v))) = self.hit_wire_seg(rect, p) {
                    ui.ctx().set_cursor_icon(if v { egui::CursorIcon::ResizeHorizontal } else { egui::CursorIcon::ResizeVertical });
                }
            }
        }
        if resp.clicked() {
            if let Some(p) = pointer {
                let extend = ui.input(|i| i.modifiers.shift || i.modifiers.command);
                match self.hit_block(rect, p) {
                    // Ctrl/Shift-click adds a block to the selection (or takes it out)
                    Some(id) if extend => {
                        if self.multi.is_empty() {
                            if let Some(Sel::Block(cur)) = self.sel {
                                self.multi.push(cur);
                            }
                        }
                        if let Some(k) = self.multi.iter().position(|x| *x == id) {
                            self.multi.remove(k);
                        } else {
                            self.multi.push(id);
                        }
                        self.sel = self.multi.last().map(|&b| Sel::Block(b));
                        if self.multi.len() < 2 {
                            self.multi.clear();
                        }
                    }
                    Some(id) => {
                        self.multi.clear();
                        self.sel = Some(Sel::Block(id));
                    }
                    None => {
                        self.multi.clear();
                        self.sel = self.hit_wire(rect, p).map(Sel::Wire);
                    }
                }
            }
        }
        // right-click (without dragging: a right-drag pans): what is under the pointer becomes the
        // selection, then its menu opens, as in Simulink
        if resp.secondary_clicked() {
            if let Some(p) = pointer {
                self.menu_pos = Some((p, self.to_canvas(rect, p)));
                match self.hit_block(rect, p) {
                    Some(id) if self.multi.contains(&id) => self.sel = Some(Sel::Block(id)),
                    Some(id) => {
                        self.multi.clear();
                        self.sel = Some(Sel::Block(id));
                    }
                    None => {
                        self.multi.clear();
                        self.sel = self.hit_wire(rect, p).map(Sel::Wire);
                    }
                }
            }
        }
        // Shift+F10 (F261): the menu at the selection's centre (the canvas's with nothing selected)
        let kb_menu = !ui.memory(|m| m.focused().is_some()) && ui.input_mut(|i| i.consume_key(egui::Modifiers::SHIFT, egui::Key::F10))
            || self.menu_show;
        if kb_menu {
            let cur = self.cur();
            let c = self.selected_ids().iter().filter_map(|id| cur.block(*id)).map(|b| self.block_rect(rect, b))
                .reduce(|a, b| a.union(b)).map_or(rect.center(), |r| r.center());
            self.menu_pos = Some((c, self.to_canvas(rect, c)));
        }
        if let Some((at, _)) = self.menu_pos {
            let cmd = if resp.secondary_clicked() || kb_menu { Some(egui::SetOpenCommand::Bool(true)) }
                      else if resp.clicked() { Some(egui::SetOpenCommand::Bool(false)) } else { None };
            egui::Popup::menu(&resp).open_memory(cmd).at_position(at).show(|ui| self.context_menu(ui, shared));
        }
        // a selection of several blocks gets a ⧉ Group chip off its bottom right corner, where it
        // covers no block, name or wire (F260)
        if self.drag.is_none() && self.multi.len() > 1 {
            let cur = self.cur();
            let bb = self.multi.iter().filter_map(|id| cur.block(*id)).map(|b| self.block_rect(rect, b))
                .reduce(|a, b| a.union(b));
            if let Some(bb) = bb {
                let size = vec2(88.0, 24.0);
                let z = self.zoom;
                let blocks: Vec<Rect> = cur.blocks.iter().map(|b| {
                    let r = self.block_rect(rect, b);
                    r.with_max_y(r.max.y + 30.0 * z).expand(3.0)
                }).collect();
                let wires: Vec<Rect> = self.routes(rect).into_iter().flatten()
                    .flat_map(|pts| pts.windows(2).map(|s| Rect::from_two_pos(s[0], s[1]).expand(4.0)).collect::<Vec<_>>()).collect();
                let free = |p: Pos2| {
                    let r = Rect::from_min_size(p, size);
                    rect.shrink(4.0).contains_rect(r) && !blocks.iter().chain(&wires).any(|o| o.intersects(r))
                };
                let g = 8.0;
                let mut cands = vec![pos2(bb.right() + g, bb.bottom() + g), pos2(bb.right() + g, bb.bottom() - size.y),
                                     pos2(bb.right() - size.x, bb.bottom() + g), pos2(bb.left() - size.x - g, bb.bottom() + g),
                                     pos2(bb.right() + g, bb.top()), pos2(bb.right() - size.x, bb.top() - size.y - g)];
                for k in 1..8 {
                    for j in 0..=k {
                        cands.push(pos2(bb.right() + g + j as f32 * 24.0, bb.bottom() + g + (k - j) as f32 * 16.0));
                    }
                }
                let at = cands.iter().copied().find(|p| free(*p)).unwrap_or_else(|| {
                    // inside the canvas (min then max: never a panic when the canvas is tiny)
                    pos2((bb.right() + g).min(rect.right() - size.x - 4.0).max(rect.left() + 4.0),
                         (bb.bottom() + g).min(rect.bottom() - size.y - 4.0).max(rect.top() + 4.0))
                });
                let r = Rect::from_min_size(at, size);
                let hov = pointer.is_some_and(|p| r.expand(6.0).contains(p));
                let b = egui::Button::new(RichText::new("⧉ Group").strong().color(super::theme::on_fill(pal().select))).fill(pal().select)
                    .stroke(Stroke::NONE).corner_radius(12.0);
                let n = self.multi.len();
                let clicked = ui.scope(|ui| {
                    ui.multiply_opacity(if hov { 1.0 } else { 0.7 });
                    ui.put(r, b).on_hover_text(format!("Create a subsystem from the {n} selected blocks  ·  Ctrl+G (right-click for more)"))
                        .clicked()
                }).inner;
                if clicked {
                    self.group_selected();
                }
            }
        }
        // the wheel zooms about the pointer; Shift+wheel pans sideways (Simulink)
        if let Some(p) = inside {
            self.wheel(ui, rect, p);
            if self.space_held && self.drag.is_none() {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
            }
        }
        if let Some(pr) = &hover_port {
            if self.drag.is_none() {
                if let Some(port) = self.cur().port(pr) {
                    let what = match port.kind {
                        PortKind::Frame => match port.name.as_str() {
                            "B" => "base frame B",
                            "F" => "follower frame F",
                            "R" => "reference frame R (the body's centre)",
                            _ => "frame",
                        }.to_string(),
                        PortKind::In => format!("input {}{}", port.name, if port.unit.is_empty() { String::new() } else { format!(" [{}]", port.unit) }),
                        PortKind::Out => format!("output {}{}", port.name, if port.unit.is_empty() { String::new() } else { format!(" [{}]", port.unit) }),
                        PortKind::Elec => match port.name.as_str() {
                            "p" => "electrical terminal + (p)",
                            "n" => "electrical terminal − (n)",
                            "g" => "ground terminal (0 V)",
                            _ => "electrical terminal",
                        }.to_string(),
                    };
                    // a State Feedback's x input: the full name of the signal it takes
                    let from = self.cur().block(pr.block).filter(|b| matches!(b.kind, BKind::StateFeedback { .. }) && port.kind == PortKind::In)
                        .and_then(|_| self.cur().source_of(pr)).map(|src| format!(": {}", self.cur().signal_name(src))).unwrap_or_default();
                    resp.clone().on_hover_text(format!("{} · {what}{from} — drag to connect",
                                                       self.cur().block(pr.block).map(|b| b.name.as_str()).unwrap_or("")));
                }
            }
        } else if let Some(b) = hover_block.and_then(|id| self.cur().block(id)).filter(|b| matches!(b.kind, BKind::StateFeedback { .. })) {
            let states: Vec<String> = b.kind.ports().iter().filter(|p| p.name.starts_with('x')).filter_map(|p| {
                self.cur().source_of(&PortRef::new(b.id, &p.name)).map(|src| format!("{} = {}", p.name, self.cur().signal_name(src)))
            }).collect();
            if self.drag.is_none() && !states.is_empty() {
                resp.clone().on_hover_text(states.join("\n"));
            }
        }
        // the start help is for an empty canvas only: it goes with the first block (then the model's
        // problems, if any, take over in the strip above the canvas)
        if self.path.is_empty() && self.cur().blocks.is_empty() {
            let c = rect.center();
            painter.text(c - vec2(0.0, 34.0), Align2::CENTER_CENTER, "Drag blocks from the Library to start",
                         FontId::proportional(18.0), pal().heading);
            // each line is a link: a click puts its blocks on the canvas in a row, to connect (audit 2026-12-11 #7)
            let chains: [(&str, Color32, Vec2, &[BType]); 2] = [
                ("A control loop:  Step → Sum → Gain → Transfer Fcn → Scope", control_colour(), vec2(0.0, 0.0),
                 &[BType::Step, BType::Sum, BType::Gain, BType::TransferFcn, BType::Scope]),
                ("A mechanism (MuJoCo):  World Frame → joint → Rigid Transform → Solid", pal().mj, vec2(0.0, 24.0),
                 &[BType::World, BType::Revolute, BType::Transform, BType::Solid]),
            ];
            let mut insert: Option<&[BType]> = None;
            for (text, col, off, types) in chains {
                let g = painter.layout_no_wrap(text.to_string(), FontId::proportional(14.0), col);
                let r = Rect::from_center_size(c + off, g.size() + vec2(4.0, 2.0));
                let link = egui::Link::new(RichText::new(text).size(14.0).color(col));
                if ui.put(r, link).on_hover_text("Click to put these blocks on the canvas in a row; then connect them \
                                                   port to port").clicked() {
                    insert = Some(types);
                }
            }
            if let Some(types) = insert {
                self.insert_chain(rect, types);
            }
            let r = Rect::from_center_size(c + vec2(0.0, 58.0), vec2(360.0, 20.0));
            if ui.put(r, egui::Link::new(RichText::new("or open a ready model: 📚 Examples").size(13.0)))
                .on_hover_text("Control basics, the two-tank level control, mechanisms and the labs").clicked() {
                self.show_gallery(1);
            }
        }
        self.canvas_tools(ui, rect);
    }

    /// The dashed preview of a wire being drawn from `from` through `bends` (canvas units) to the
    /// pointer `p`, routed as it will be (N9); snapped to a port or highlighting the line under `p`
    /// that it would join. `at`: a branch grabbed off a line starts there.
    fn wire_preview(&self, painter: &egui::Painter, rect: Rect, from: &PortRef, bends: &[[f32; 2]], p: Pos2, at: Option<Vec2>) {
        let Some((p1, right)) = wire_route::port_pos(self.cur(), from) else { return };
        let d1 = if right { 1.0 } else { -1.0 };
        let c = self.to_canvas(rect, p);
        let snap = |v: f32| (v / 5.0).round() * 5.0;
        let to = self.hit_port(rect, p).filter(|t| t != from);
        let pts: Vec<Pos2> = match (&to, at) {
            (None, Some(a)) if bends.is_empty() => vec![self.to_screen(rect, [a.x, a.y]), p],
            _ => {
                let end = to.as_ref().and_then(|t| wire_route::port_pos(self.cur(), t)).map(|(q, r)| (q, if r { 1.0 } else { -1.0 }));
                let mut b = bends.to_vec();
                if end.is_none() {
                    b.push([snap(c.x), snap(c.y)]);
                }
                wire_route::through(p1, d1, &b, end).into_iter().map(|q| self.to_screen(rect, q)).collect()
            }
        };
        let st = Stroke::new(1.8, pal().select);
        painter.add(EShape::dashed_line(&pts, st, 6.0, 4.0));
        for q in bends {
            painter.rect_filled(Rect::from_center_size(self.to_screen(rect, *q), vec2(5.0, 5.0)), 1.0, pal().select);
        }
        // the line it would join, highlighted
        if to.is_none() && self.hit_block(rect, p).is_none() {
            if let Some(i) = self.hit_wire(rect, p) {
                if let Some(Some(route)) = self.routes(rect).get(i) {
                    painter.add(EShape::line(route.clone(), Stroke::new(4.0, pal().select.gamma_multiply(0.45))));
                }
            }
        }
    }

    /// End a wire being drawn at `p`: on a port it connects, on a line it joins that line's source
    /// (N9). Returns true when the wire is finished (connected, or refused with a message).
    fn finish_wire(&mut self, rect: Rect, from: &PortRef, bends: Vec<[f32; 2]>, p: Pos2, shared: &mut Shared) -> bool {
        let res = if let Some(to) = self.hit_port(rect, p) {
            if to == *from {
                return false;
            }
            self.cur_mut().connect_via(from.clone(), to, bends)
        } else if let Some(i) = self.hit_block(rect, p).is_none().then(|| self.hit_wire(rect, p)).flatten() {
            if self.cur().wires[i].a == *from {
                // a branch grabbed off this line, dropped back on it
                return false;
            }
            self.cur_mut().connect_to_wire(from.clone(), i, bends)
        } else if let Some(id) = self.hit_block(rect, p) {
            // dropped on a block's body: its nearest port that fits, as in Simulink
            let c = self.to_canvas(rect, p);
            match wire_route::port_for_drop(self.cur(), from, id, [c.x, c.y]) {
                Ok(to) if to != *from => self.cur_mut().connect_via(from.clone(), to, bends),
                Ok(_) => return false,
                Err(e) => Err(e),
            }
        } else {
            return false;
        };
        match res {
            Ok(()) => {
                self.dirty = true;
                shared.status = "Connected".into();
            }
            Err(e) => shared.status = format!("Cannot connect: {e}"),
        }
        true
    }

    /// The canvas coordinate (x of a vertical, y of a horizontal segment) of wire `i`'s segment
    /// nearest the screen point `s`.
    fn seg_coord(&self, rect: Rect, i: usize, s: Pos2, vertical: bool) -> Option<f32> {
        let route = self.routes(rect).get(i).cloned().flatten()?;
        let seg = route.windows(2).filter(|g| ((g[0].x - g[1].x).abs() < 0.5) == vertical)
            .min_by(|a, b| dist_seg(s, a[0], a[1]).total_cmp(&dist_seg(s, b[0], b[1])))?;
        let c = self.to_canvas(rect, seg[0]);
        Some(if vertical { c.x } else { c.y })
    }

    /// The empty canvas's guided start: the blocks of a chain in a row, unconnected (connecting them is
    /// the student's step), then the view fits them.
    fn insert_chain(&mut self, rect: Rect, types: &[BType]) {
        let start = self.to_canvas(rect, rect.left_center() + vec2(40.0, -20.0));
        let mut last = None;
        for (k, t) in types.iter().enumerate() {
            let x = ((start.x + 150.0 * k as f32) / 10.0).round() * 10.0;
            let y = (start.y / 10.0).round() * 10.0;
            last = Some(self.cur_mut().add(t.default_kind(), [x, y]));
        }
        self.sel = None;
        self.multi.clear();
        self.dirty = true;
        self.fit_pending = true;
        if last.is_some() {
            self.msg = Some((true, format!("Added {} blocks: drag from a port to the next block's port to connect them",
                                           types.len())));
        }
    }

    /// The view tools in a small box at the canvas's bottom right, as Simulink's zoom controls
    /// (audit 2026-12-11 #6): they leave the toolbar, which then fits a laptop's width.
    fn canvas_tools(&mut self, ui: &mut Ui, rect: Rect) {
        let size = vec2(258.0, 30.0);
        let r = Rect::from_min_size(rect.right_bottom() - size - vec2(8.0, 8.0), size);
        if rect.width() < size.x + 40.0 || rect.height() < 120.0 {
            return;
        }
        let mut zoom_by = None;
        ui.scope_builder(egui::UiBuilder::new().max_rect(r).layout(egui::Layout::right_to_left(egui::Align::Center)), |ui| {
            egui::Frame::new().fill(pal().tile).stroke(Stroke::new(1.0, ui.visuals().widgets.noninteractive.bg_stroke.color))
                .corner_radius(5.0).inner_margin(egui::Margin::symmetric(4, 2)).show(ui, |ui| {
                ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    if ui.small_button("⊞ Arrange").on_hover_text("Lay the blocks out automatically").clicked() {
                        self.cur_mut().auto_layout();
                        self.dirty = true;
                        self.fit_pending = true;
                    }
                    if ui.small_button("⤢ Fit").on_hover_text("Show the whole diagram  ·  Space (Space+F: the selection)").clicked() {
                        self.fit_pending = true;
                    }
                    if ui.small_button(" − ").on_hover_text("Zoom out  ·  Ctrl − or the mouse wheel").clicked() {
                        zoom_by = Some(1.0 / 1.25);
                    }
                    ui.label(RichText::new(format!("{:.0} %", self.zoom * 100.0)).small());
                    if ui.small_button(" + ").on_hover_text("Zoom in  ·  Ctrl + or the mouse wheel; Ctrl+0: 100 %").clicked() {
                        zoom_by = Some(1.25);
                    }
                    if ui.small_button("⌨ Keys").on_hover_text("Keyboard shortcuts").clicked() {
                        self.show_keys = !self.show_keys;
                    }
                });
            });
        });
        // keyboard view requests (view_keys)
        if let Some(k) = self.key_zoom.take() {
            zoom_by = Some(if k == 0.0 { 1.0 / self.zoom } else { k * zoom_by.unwrap_or(1.0) });
        }
        if self.key_pan != Vec2::ZERO || self.key_pan_pages != Vec2::ZERO {
            self.pan -= self.key_pan + self.key_pan_pages * rect.size() * 0.85;
            self.key_pan = Vec2::ZERO;
            self.key_pan_pages = Vec2::ZERO;
        }
        if std::mem::take(&mut self.fit_sel_pending) {
            self.fit_selection(rect);
        }
        if let Some(k) = zoom_by {
            // about the middle of the view
            let c = rect.center();
            let before = self.to_canvas(rect, c);
            self.zoom = (self.zoom * k).clamp(MIN_ZOOM, 2.5);
            self.pan = c - rect.min - before * self.zoom;
        }
    }

    /// Open Quick insert with `text` so that the new block is centred at screen point `p`.
    fn open_quick(&mut self, rect: Rect, p: Pos2, text: String) {
        let c = self.to_canvas(rect, p) - vec2(BLOCK_W / 2.0, 20.0);
        self.quick = Some(QuickInsert { at: [c.x, c.y], text, pick: 0, focus: true });
    }

    /// The Quick insert box (when open): a text field and the matching blocks. Returns the block to
    /// add (Enter or a click); Esc closes it.
    fn quick_ui(&mut self, ui: &mut Ui, rect: Rect) -> Option<QuickHit> {
        let at = self.quick.as_ref()?.at;
        let anchor = self.to_screen(rect, [at[0] + BLOCK_W / 2.0, at[1] + 20.0]);
        let pos = pos2(anchor.x.clamp(rect.left() + 4.0, (rect.right() - 290.0).max(rect.left() + 4.0)),
                       anchor.y.clamp(rect.top() + 4.0, (rect.bottom() - 300.0).max(rect.top() + 4.0)));
        let q = self.quick.as_mut()?;
        let (up, down, enter, esc) = ui.input_mut(|i| (
            i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowUp), i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowDown),
            i.consume_key(egui::Modifiers::NONE, egui::Key::Enter), i.consume_key(egui::Modifiers::NONE, egui::Key::Escape)));
        if esc {
            self.quick = None;
            return None;
        }
        let mut hits: Vec<QuickHit> = quick_matches(&q.text).into_iter().map(QuickHit::Block).collect();
        // a toolbox block whose name fits goes before the blocks found by their description only
        let tools = self.tools.quick(&q.text).into_iter().map(|(f, n, about, from)| QuickHit::Tool(f, n, about, from));
        let named = if q.text.trim().is_empty() { hits.len() } else {
            let t = q.text.trim().to_lowercase();
            hits.iter().take_while(|h| matches!(h, QuickHit::Block(b) if b.label().to_lowercase().contains(&t))).count()
        };
        hits.splice(named..named, tools);
        if down {
            q.pick = (q.pick + 1).min(hits.len().saturating_sub(1));
        }
        if up {
            q.pick = q.pick.saturating_sub(1);
        }
        q.pick = q.pick.min(hits.len().saturating_sub(1));
        if enter {
            return hits.get(q.pick).cloned();
        }
        let mut chosen = None;
        egui::Area::new(Id::new("scape_quick_insert")).order(egui::Order::Foreground).fixed_pos(pos).show(ui.ctx(), |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.set_width(280.0);
                let te = ui.add(egui::TextEdit::singleline(&mut q.text).hint_text("Type a block name").desired_width(f32::INFINITY));
                if std::mem::take(&mut q.focus) {
                    te.request_focus();
                    // the cursor after the letter typed to open it
                    if let Some(mut st) = egui::TextEdit::load_state(ui.ctx(), te.id) {
                        let end = egui::text::CCursor::new(q.text.chars().count());
                        st.cursor.set_char_range(Some(egui::text::CCursorRange::one(end)));
                        st.store(ui.ctx(), te.id);
                    }
                }
                if te.changed() {
                    q.pick = 0;
                }
                if hits.is_empty() {
                    ui.label(RichText::new("No block matches.").weak());
                }
                egui::ScrollArea::vertical().max_height(240.0).show(ui, |ui| {
                    for (k, h) in hits.iter().enumerate() {
                        let on = k == q.pick;
                        let (r, resp) = ui.allocate_exact_size(vec2(ui.available_width(), 26.0), Sense::click());
                        let p = ui.painter_at(r);
                        if on || resp.hovered() {
                            p.rect_filled(r, 3.0, blend(pal().canvas, pal().select, if on { 0.22 } else { 0.10 }));
                        }
                        let (t, name, from, tip, kc) = match h {
                            QuickHit::Block(t) => (*t, t.label(), scape::LIBRARY.iter().find(|(_, items)| items.contains(t)).map(|(g, _)| *g).unwrap_or(""),
                                                   t.tip(), lib_colour(*t)),
                            QuickHit::Tool(_, n, about, from) => (BType::Subsystem, n.as_str(), from.as_str(), about.as_str(), sub_colour()),
                        };
                        let icon = Rect::from_min_size(r.min + vec2(4.0, 3.0), vec2(28.0, 20.0));
                        if matches!(t, BType::Gain | BType::Sum) {
                            draw_body(&p, icon.shrink2(vec2(3.0, 1.0)), t, false, 0.5, Color32::TRANSPARENT, Stroke::new(1.2, kc));
                        }
                        glyph(&p.with_clip_rect(icon.intersect(p.clip_rect())), &t.default_kind(), icon, 0.5, false);
                        p.text(pos2(icon.right() + 6.0, r.center().y), Align2::LEFT_CENTER, name, FontId::proportional(14.0), pal().ink);
                        p.text(r.right_center() - vec2(6.0, 0.0), Align2::RIGHT_CENTER, from, FontId::proportional(11.0), kc);
                        if on && (up || down) {
                            ui.scroll_to_rect(r, None);
                        }
                        if resp.on_hover_text(tip).clicked() {
                            chosen = Some(h.clone());
                        }
                    }
                });
                ui.label(RichText::new("↑ ↓ choose · Enter add · Esc close").small().weak());
            });
        });
        chosen
    }

    /// Simulink's view keys (see the call). Returns true to fit the whole diagram.
    fn view_keys(&mut self, ui: &mut Ui) -> bool {
        use egui::{Key, Modifiers as Md};
        let mut fit = false;
        ui.input_mut(|i| {
            let space_press = i.consume_key(Md::NONE, Key::Space) | i.consume_key(Md::SHIFT, Key::Space);
            if space_press && !self.space_held {
                self.space_held = true;
                self.space_used = false;
            }
            if self.space_held {
                if i.consume_key(Md::NONE, Key::F) {
                    self.fit_sel_pending = true;
                    self.space_used = true;
                }
                if i.consume_key(Md::NONE, Key::Plus) | i.consume_key(Md::NONE, Key::Equals) | i.consume_key(Md::SHIFT, Key::Equals) {
                    self.key_zoom = Some(1.25);
                    self.space_used = true;
                }
                if i.consume_key(Md::NONE, Key::Minus) {
                    self.key_zoom = Some(0.8);
                    self.space_used = true;
                }
                if i.consume_key(Md::NONE, Key::Num0) {
                    self.key_zoom = Some(0.0);
                    self.space_used = true;
                }
                for (k, d) in [(Key::ArrowLeft, vec2(-1.0, 0.0)), (Key::ArrowRight, vec2(1.0, 0.0)),
                               (Key::ArrowUp, vec2(0.0, -1.0)), (Key::ArrowDown, vec2(0.0, 1.0))] {
                    if i.consume_key(Md::SHIFT, k) {
                        self.key_pan_pages += d;
                        self.space_used = true;
                    } else if i.consume_key(Md::NONE, k) {
                        self.key_pan += d * 60.0;
                        self.space_used = true;
                    }
                }
                if !i.key_down(Key::Space) {
                    self.space_held = false;
                    fit = !self.space_used;
                }
            }
            if i.consume_key(Md::COMMAND, Key::Plus) | i.consume_key(Md::COMMAND, Key::Equals)
                | i.consume_key(Md::COMMAND | Md::SHIFT, Key::Equals) {
                self.key_zoom = Some(1.25);
            }
            if i.consume_key(Md::COMMAND, Key::Minus) {
                self.key_zoom = Some(0.8);
            }
            if i.consume_key(Md::COMMAND, Key::Num0) | i.consume_key(Md::ALT, Key::Num1) {
                self.key_zoom = Some(0.0);
            }
        });
        fit
    }

    pub fn ui(&mut self, ui: &mut Ui, shared: &mut Shared) {
        // only a text field being typed in takes the keys (Space, Delete …); a focused button or
        // checkbox does not
        let typing = ui.ctx().text_edit_focused();
        self.canvas_keys(ui, shared, typing);
        // Ctrl+Shift+S: Save as; Ctrl+S: save over the model's file (WP58, as every editor)
        if ui.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND | egui::Modifiers::SHIFT, egui::Key::S)) {
            self.save_file(shared);
        }
        if ui.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::S)) {
            self.save_in_place(shared);
        }
        self.ask_ui(&ui.ctx().clone(), shared);
        // before Ctrl+O and Ctrl+N, which would take these too
        if !typing && ui.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND | egui::Modifiers::SHIFT, egui::Key::O)) {
            self.open_file_window(shared);
        }
        if !typing && ui.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND | egui::Modifiers::SHIFT, egui::Key::N)) {
            self.new_model_window(shared);
        }
        if !typing && ui.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::O)) {
            self.open_file(shared);
        }
        if !typing && ui.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::N)) {
            self.show_gallery(0);
        }
        if self.show_keys {
            egui::Window::new("Keyboard shortcuts").open(&mut self.show_keys).default_size([560.0, 560.0]).vscroll(true)
                .show(ui.ctx(), super::common::shortcuts_ui);
        }
        // F1: the selected block's help page, or the block reference (as Simulink's F1)
        let sel_kind = match self.sel { Some(Sel::Block(id)) => self.cur().block(id).map(|b| b.kind.clone()), _ => None };
        if ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::F1)) {
            match &sel_kind {
                Some(k) => self.help.show(k.btype()),
                None => self.help.show_reference(),
            }
        }
        self.help.selected(sel_kind.as_ref().map(|k| k.btype()));
        if let Some(super::block_help::HelpAct::OpenModel(k)) = self.help.window(ui.ctx(), sel_kind.as_ref()) {
            self.open_gallery_item(k);
        }
        // rebuild after edits (not in the middle of a drag)
        if self.dirty && self.drag.is_none() {
            // a port block removed inside a subsystem drops the wires to that port
            self.diagram.prune_all();
            self.rebuild();
        }
        // a new or changed model: the Analysis window analyses it (WP1: also the first one, while that
        // window is still empty, and after a built-in system was picked there)
        if self.publish(&mut shared.registry) && (shared.model.sel != SysSel::Builder || shared.analysis_empty) {
            shared.follow_builder = true;
        }
        if let Some(a) = self.analysis_ask.take() {
            shared.status = match a {
                AnalysisAsk::Input(path, id) => shared.pick.use_input(&shared.registry, &path, id),
                AnalysisAsk::Outputs(path, ports) => shared.pick.use_outputs(&shared.registry, &path, &ports),
            };
            // while the Analysis window shows a built-in system: back to the diagram
            shared.follow_builder |= shared.model.sel != SysSel::Builder;
        }
        if std::mem::take(&mut self.run_requested) {
            self.run(ui.ctx());
        }
        self.poll_job(shared, &ui.ctx().clone());
        self.poll_upload(shared, &ui.ctx().clone());
        self.poll_board(shared, &ui.ctx().clone());
        self.poll_workspace(shared, &ui.ctx().clone());

        egui::Panel::top("scape_menubar").show(ui, |ui| self.menu_bar(ui, shared));
        // the programs KinetusLab opens, each with its icon (as Julia Editor's toolbar)
        egui::Panel::top("scape_programs").show(ui, |ui| {
            ui.add_space(2.0);
            let open = [true, shared.open[0], shared.open[1], shared.open[2], false];
            ui.horizontal(|ui| {
                if let Some(r) = super::window_strip(ui, "main", &open) {
                    shared.app_req.push(r);
                }
                // which model the Analysis window runs, next to the strip that opens it (audit #5)
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.add_space(6.0);
                    self.analysis_chip(ui, shared);
                });
            });
            ui.add_space(1.0);
        });
        egui::Panel::top("scape_toolbar").show(ui, |ui| {
            ui.add_space(3.0);
            self.toolbar(ui, shared);
            ui.add_space(2.0);
        });
        let mut add_at = None;
        egui::Panel::left("scape_library").resizable(true).default_size(258.0).min_size(170.0).show(ui, |ui| {
            self.library(ui, &mut add_at);
        });
        let w = ui.available_width();
        let mut changed = false;
        egui::Panel::right("scape_side").resizable(true).default_size((w * 0.3).clamp(300.0, 420.0)).min_size(280.0).max_size(420.0).show(ui, |ui| {
            // laptop sizes (F206): while a block's dialog is shown the 3-D preview folds away and the
            // dialog gets the height, with a solid scrollbar; with nothing selected the preview opens
            ui.spacing_mut().scroll = egui::style::ScrollStyle::solid();
            let selected = matches!(self.sel, Some(Sel::Block(_)));
            let toggle = (self.side_sel != Some(selected)).then_some(!selected);
            self.side_sel = Some(selected);
            let total = ui.available_height();
            // the model parameters' table gets the height it needs before it scrolls (F283)
            let props_h = if selected || !self.diagram.params.is_empty() { (total - 150.0).max(total * 0.45) } else { total * 0.45 };
            egui::ScrollArea::vertical().id_salt("scape_props_scroll").max_height(props_h)
                .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::VisibleWhenNeeded).show(ui, |ui| {
                changed = self.properties(ui, shared);
            });
            ui.separator();
            egui::CollapsingHeader::new(RichText::new("3-D preview").strong()).id_salt("scape_preview_hdr")
                .default_open(true).open(toggle).show(ui, |ui| {
                if self.view_float {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("The 3-D view is in its own window.").weak());
                        if ui.button("⇲ Dock it here").on_hover_text("Show the 3-D view in this panel again").clicked() {
                            self.set_view_float(false);
                        }
                    });
                    return;
                }
                // the Float button on its own row: a long note next to it could not wrap and would widen the
                // panel past its space (its left part then hides behind the canvas)
                // (one row: a bare right-to-left layout would take the whole height and push the view down)
                ui.horizontal(|ui| {
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("⇱ Float").on_hover_text("Show the 3-D view in its own window, as large as you \
                                                                     like (another monitor, a projector); closing it docks \
                                                                     it here again").clicked() {
                            self.set_view_float(true);
                        }
                    });
                });
                if self.xml.is_none() && self.diagram.blocks.iter().all(|b| !b.kind.btype().is_physical()) {
                    ui.label(RichText::new("The mechanism appears here once the model has a World Frame and a Solid. \
                                            A control-only model has nothing to show.").small().weak());
                }
                let h = (ui.available_height() * 0.62).max(160.0);
                self.view.ui(ui, h, true);
            });
            ui.separator();
            egui::ScrollArea::vertical().id_salt("scape_issues").show(ui, |ui| {
                if let Some((ok, m)) = &self.msg {
                    ui.colored_label(if *ok { pal().ok } else { pal().bad }, m);
                }
                if self.issues.iter().all(|i| !i.error) && self.xml.is_some() {
                    if self.open_failed.is_some() {
                        ui.label(RichText::new("The model shown is the previous one (the file was not opened).").small().weak());
                    } else if self.issues.is_empty() {
                        ui.colored_label(pal().ok, "✔ The model builds.");
                    }
                }
                let mut pick = None;
                // a blank model is not an error: say how to start instead of "add a World Frame"
                let blank = self.diagram.blocks.is_empty();
                if blank {
                    ui.label(RichText::new("Empty model: drag blocks from the Library, or open one from 📚 Examples.").weak());
                }
                for i in self.issues.iter().filter(|_| !blank) {
                    let (c, tag) = if i.error { (pal().bad, "✖") } else { (pal().warn, "⚠") };
                    let r = ui.add(egui::Label::new(RichText::new(format!("{tag} {}", i.msg)).color(c)).sense(Sense::click()));
                    if let Some(b) = i.block {
                        let tip = if i.blocks.len() > 1 { "Click to select its blocks" } else { "Click to select the block" };
                        if r.on_hover_text(tip).clicked() {
                            pick = Some((b, i.blocks.clone()));
                        }
                    }
                }
                if let Some((b, all)) = pick {
                    self.switch_to(vec![]);
                    self.sel = Some(Sel::Block(b));
                    if all.len() > 1 {
                        self.multi = all;
                    }
                }
                if let Some(f) = &self.file {
                    ui.label(RichText::new(format!("File: {}", short(f))).small().weak()).on_hover_text(f.display().to_string());
                }
            });
        });
        if changed {
            self.dirty = true;
        }
        egui::CentralPanel::default().show(ui, |ui| {
            self.error_strip(ui);
            let h = ui.available_height();
            if !self.scopes_float {
                // our own height (a visible drag bar and size buttons) instead of egui's invisible edge
                let ph = (h * self.scopes_frac).clamp(100.0_f32.min(h * 0.5), (h - 90.0).max(100.0));
                egui::Panel::bottom("scape_scopes_panel").resizable(false).exact_size(ph).show(ui, |ui| {
                    self.scopes_grip(ui, h);
                    self.scopes_ui(ui);
                });
            }
            egui::CentralPanel::default().show(ui, |ui| {
                self.canvas(ui, shared, add_at);
            });
        });
        self.mask_windows(&ui.ctx().clone());
        self.save_block_window(&ui.ctx().clone());
        self.gallery_window(&ui.ctx().clone(), shared);
        self.view_window(&ui.ctx().clone());
        self.canvas_windows(&ui.ctx().clone(), shared);
        // one finished edit = one undo step
        let busy = ui.input(|i| i.pointer.any_down()) || ui.memory(|m| m.focused().is_some());
        if !busy && self.drag.is_none() {
            // a read-only example or lab: any change to its blocks, places or wires (a key, a menu,
            // the Library, a paste) is taken back; values stay
            if let Some((_, orig)) = &self.read_only {
                if scape::same_structure(self.history.base(), orig) && !scape::same_structure(&self.diagram, orig) {
                    shared.status = self.refuse_edit();
                }
            }
            if self.history.commit(&self.diagram) {
                self.dirty = true;
                self.sync_code(false);
            } else if self.code_name.as_ref() != Some(&self.name) {
                self.sync_code(false);
            }
        }
        // the model as opened (WP58): taken once the frame that loaded it is done
        if std::mem::take(&mut self.clean_pending) {
            self.clean = Some((self.name.clone(), self.diagram.clone()));
            // hook MUJOCO_LAB_ASK_SAVE=1: the Save question as on ✕ after an edit (screenshots)
            if std::env::var_os("MUJOCO_LAB_ASK_SAVE").is_some() {
                self.ask = Some(Pending::Quit);
            }
        }
    }
}

// ----------------------------------------------------------------------------------
// helpers
// ----------------------------------------------------------------------------------

fn file_time(p: &std::path::Path) -> Option<std::time::SystemTime> {
    std::fs::metadata(p).and_then(|m| m.modified()).ok()
}

/// `text` cut with "…" to `max` points of the body font.
fn fit_text(ui: &Ui, text: &str, max: f32) -> String {
    let font = egui::TextStyle::Body.resolve(ui.style());
    super::common::elide(text, max, |t| ui.painter().layout_no_wrap(t.to_string(), font.clone(), pal().ink).size().x)
}

/// Width of the longest word of a Library name at this text size.
fn widest_word(p: &egui::Painter, name: &str, size: f32) -> f32 {
    name.split_whitespace()
        .map(|w| p.layout_no_wrap(w.to_string(), FontId::proportional(font_px(size)), pal().ink).size().x)
        .fold(0.0, f32::max)
}

/// A Library tile's name: at most two rows, never broken inside a word. The text shrinks (to 9 at the
/// least) when it would not fit.
fn tile_name(p: &egui::Painter, name: &str, size: f32, wrap: f32) -> std::sync::Arc<egui::Galley> {
    let mut size = size;
    loop {
        let g = p.layout(name.to_string(), FontId::proportional(font_px(size)), pal().ink, wrap);
        if size <= 9.0 || (g.rows.len() <= 2 && widest_word(p, name, size) <= wrap) {
            return g;
        }
        size -= 0.5;
    }
}

/// A library's band in the Library panel, by name (not by its place in the list): colour, tag and
/// index into `lib_icons` (0 MuJoCo, 1 Control).
fn lib_band(lib: &str) -> (Color32, &'static str, Option<usize>) {
    match lib {
        "MuJoCo" => (pal().mj, "physical", Some(0)),
        "Control" => (control_colour(), "signals", Some(1)),
        "Electrical" => (elec_colour(), "circuits", None),
        "Arduino" => (arduino_colour(), "a real board", None),
        _ => (sub_colour(), "", None),
    }
}

/// The diagram without block positions (for "did the model change since the run?").
pub(super) fn normalized(d: &Diagram) -> Diagram {
    let mut d = d.clone();
    for b in d.blocks.iter_mut() {
        b.pos = [0.0, 0.0];
        b.flip = false;
        b.size = None;
        b.exprs.clear();
    }
    for w in d.wires.iter_mut() {
        w.reset_route();
    }
    // how the plots look does not change the run
    d.scope_styles.clear();
    d
}

fn short(p: &std::path::Path) -> String {
    p.file_name().map_or_else(|| p.display().to_string(), |f| f.to_string_lossy().into_owned())
}

/// Why a model file called `asked` has another name here.
fn name_note(n: &super::code_names::Named, asked: &str) -> String {
    let why = match &n.taken_by {
        Some(p) => format!("{} is called '{asked}' too", p.display().to_string().trim_start_matches(r"\\?\")),
        None => format!("there is Julia Function code of another model '{asked}'"),
    };
    format!("The model's name is '{}' here, because {why}: each keeps its own Julia Function code", n.name)
}

pub(super) fn blend(a: Color32, b: Color32, t: f32) -> Color32 {
    let m = |x: u8, y: u8| (x as f32 + (y as f32 - x as f32) * t).round() as u8;
    Color32::from_rgb(m(a.r(), b.r()), m(a.g(), b.g()), m(a.b(), b.b()))
}

/// Where two routes that start at the same port part: walk both from the start while they run
/// along the same line. None if they part at once (they leave the port in different directions).
fn split_point(a: &[Pos2], b: &[Pos2]) -> Option<Pos2> {
    if a.len() < 2 || b.len() < 2 || a[0].distance(b[0]) > 0.5 {
        return None;
    }
    let (mut i, mut j) = (0usize, 0usize);
    let (mut pa, mut pb) = (a[0], b[0]);
    let mut walked = 0.0;
    loop {
        // skip zero-length segments
        while i + 1 < a.len() && a[i + 1].distance(pa) < 0.01 { i += 1; }
        while j + 1 < b.len() && b[j + 1].distance(pb) < 0.01 { j += 1; }
        if i + 1 >= a.len() || j + 1 >= b.len() {
            return (walked > 0.5).then_some(pa);
        }
        let (da, db) = ((a[i + 1] - pa).normalized(), (b[j + 1] - pb).normalized());
        if (da - db).length() > 1e-3 {
            return (walked > 0.5).then_some(pa);
        }
        let step = a[i + 1].distance(pa).min(b[j + 1].distance(pb));
        pa += da * step;
        pb += db * step;
        walked += step;
    }
}

/// Text on a canvas-coloured rounded patch, so a wire under it does not cross the letters.
/// The polyline `pts` cut open by `half` on each side of every point where one of its segments
/// crosses one of `segs` at a right angle (inside both): the pieces to draw.
fn gap_at_crossings(pts: &[Pos2], segs: &[(Pos2, Pos2)], half: f32) -> Vec<Vec<Pos2>> {
    let mut out = vec![];
    let mut cur = vec![pts[0]];
    for w in pts.windows(2) {
        let (a, b) = (w[0], w[1]);
        let len = a.distance(b);
        let dir = if len > 0.0 { (b - a) / len } else { vec2(0.0, 0.0) };
        // the distances along a–b of the crossings
        let mut cuts: Vec<f32> = segs.iter().filter_map(|(c, e)| {
            wire_route::crosses([a.x, a.y], [b.x, b.y], [c.x, c.y], [e.x, e.y]).then(|| {
                if (a.y - b.y).abs() < 0.01 { (c.x - a.x).abs() } else { (c.y - a.y).abs() }
            })
        }).collect();
        cuts.sort_by(f32::total_cmp);
        for t in cuts {
            if t - half <= 0.0 || t + half >= len {
                continue;
            }
            cur.push(a + dir * (t - half));
            out.push(std::mem::take(&mut cur));
            cur.push(a + dir * (t + half));
        }
        cur.push(b);
    }
    out.push(cur);
    out.retain(|p| p.len() > 1);
    out
}

pub(super) fn halo_text(p: &egui::Painter, at: Pos2, align: Align2, text: impl ToString, font: FontId, color: Color32) -> Rect {
    let g = p.layout_no_wrap(text.to_string(), font, color);
    let r = align.anchor_size(at, g.size());
    p.rect_filled(r.expand2(vec2(3.0, 0.0)), 3.0, pal().canvas.gamma_multiply(0.92));
    p.galley(r.min, g, color);
    r
}

/// The smallest zoom Fit uses: block names (12 px × zoom) at least 11 physical pixels high.
/// A name field's width: as wide as its text, at least 16 characters (F206).
fn name_width(text: &str) -> f32 {
    text.chars().count().max(16) as f32 * 7.6 + 18.0
}

/// The canvas height under which a lab's card is folded when the diagram is fitted (F206).
const CARD_FOLD_H: f32 = 520.0;

/// The smallest zoom (Fit and the wheel).
const MIN_ZOOM: f32 = 0.12;

fn min_legible_zoom(ppp: f32) -> f32 {
    (11.0 / (12.0 * ppp.max(0.5))).clamp(0.35, 1.0)
}

fn dist_seg(p: Pos2, a: Pos2, b: Pos2) -> f32 {
    let ab = b - a;
    let t = ((p - a).dot(ab) / ab.length_sq().max(1e-6)).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

pub(super) fn arrow_head(p: &egui::Painter, from: Pos2, to: Pos2, c: Color32, size: f32) {
    let d = (to - from).normalized();
    let n = vec2(-d.y, d.x);
    let base = to - d * size;
    p.add(EShape::convex_polygon(vec![to, base + n * size * 0.5, base - n * size * 0.5], c, Stroke::NONE));
}

fn axis_combo(ui: &mut Ui, id: impl std::hash::Hash + std::fmt::Debug, a: &mut Axis) -> bool {
    let mut changed = false;
    egui::ComboBox::from_id_salt(id).width(70.0).selected_text(a.label()).show_ui(ui, |ui| {
        for x in Axis::ALL {
            changed |= ui.selectable_value(a, x, x.label()).changed();
        }
    });
    changed
}

fn poly_text(v: &[f64]) -> String {
    v.iter().map(|x| format!("{x}")).collect::<Vec<_>>().join(" ")
}

/// Coefficients as text, each as the expression typed for it while that gives its value (`key`: num,
/// den, a, b or q of block `b`).
fn coef_texts(b: &scape::Block, key: &str, v: &[f64], vars: &[(String, f64)]) -> Vec<String> {
    let texts = coef_exprs(&b.kind, &b.exprs);
    v.iter().enumerate().map(|(i, x)| texts.get(&format!("{key}[{i}]"))
        .filter(|e| scape::eval_expr_with(e, vars).is_ok_and(|y| (y - x).abs() <= 1e-12 * x.abs().max(1.0)))
        .map_or_else(|| format!("{x}"), |e| e.replace(' ', ""))).collect()
}

fn coef_text(b: &scape::Block, key: &str, v: &[f64], vars: &[(String, f64)]) -> String {
    coef_texts(b, key, v, vars).join(" ")
}

/// The expressions of a block's coefficients by field key ("den[1]"): `exprs` has them by label.
fn coef_exprs(kind: &BKind, exprs: &std::collections::BTreeMap<String, String>) -> std::collections::BTreeMap<String, String> {
    scape::mask_fields(kind).into_iter().filter(|f| f.key.ends_with(']'))
        .filter_map(|f| exprs.get(&f.label).map(|e| (f.key, e.clone()))).collect()
}

/// After the coefficients `key` became `v`: their expressions (and the block's others, `texts`, whose
/// labels may have changed with the number of states).
fn set_coef_exprs(kind: &BKind, exprs: &mut std::collections::BTreeMap<String, String>,
                  mut texts: std::collections::BTreeMap<String, String>, key: &str, v: &[(f64, Option<String>)]) {
    let list = |l: &str| ["Numerator coefficient", "Denominator coefficient", "Model numerator", "Model denominator", "Model A", "Model B", "State weight q"]
        .iter().any(|p| l.starts_with(p));
    exprs.retain(|l, _| !list(l));
    texts.retain(|k, _| !k.starts_with(&format!("{key}[")));
    texts.extend(v.iter().enumerate().filter_map(|(i, c)| c.1.clone().map(|e| (format!("{key}[{i}]"), e))));
    for f in scape::mask_fields(kind) {
        if let Some(e) = texts.remove(&f.key) {
            exprs.insert(f.label, e);
        }
    }
}

/// A matrix as text: rows separated by ; ("0 1; -2 -3").
fn mat_text(a: &[String], n: usize) -> String {
    a.chunks(n.max(1)).map(|r| r.join(" ")).collect::<Vec<_>>().join("; ")
}

/// Numbers or expressions (`2*pi`, `K/2`) separated by spaces or commas, zeros allowed: each value,
/// and its text when it is an expression.
fn parse_nums(s: &str, vars: &[(String, f64)]) -> Result<Vec<(f64, Option<String>)>, String> {
    let s: String = s.chars().map(|c| if matches!(c, '[' | ']') { ' ' } else { c }).collect();
    let read = |parts: Vec<&str>| -> Result<Vec<(f64, Option<String>)>, String> {
        parts.into_iter().map(str::trim).filter(|t| !t.is_empty()).map(|t| match t.parse::<f64>() {
            Ok(v) if v.is_finite() => Ok((v, None)),
            _ => match scape::eval_expr_with(t, vars) {
                Ok(v) => Ok((v, Some(t.to_string()))),
                Err(e) => Err(format!("'{t}': {}", e.msg)),
            },
        }).collect()
    };
    let v = match read(s.split(|c: char| c.is_whitespace() || c == ',').collect()) {
        // with commas an expression may have spaces in it: 1, K + 1
        Err(e) if s.contains(',') => read(s.split(',').collect()).map_err(|_| e)?,
        // "K + 1": three things, not one
        Err(e) if s.split_whitespace().any(|t| t.chars().all(|c| "+-*/^".contains(c))) =>
            return Err(format!("{e} (write an expression without spaces, K+1)")),
        r => r?,
    };
    if v.is_empty() { Err("give at least one number".into()) } else { Ok(v) }
}

/// A matrix typed as rows separated by ; (all rows the same length), row by row.
fn parse_matrix(s: &str, vars: &[(String, f64)]) -> Option<Vec<(f64, Option<String>)>> {
    let rows: Option<Vec<_>> = s.split(';').filter(|r| !r.trim().trim_matches(|c| c == '[' || c == ']').trim().is_empty())
        .map(|r| parse_nums(r, vars).ok()).collect();
    let rows = rows?;
    let w = rows.first()?.len();
    rows.iter().all(|r| r.len() == w).then(|| rows.concat())
}

/// The coefficients of a polynomial: [`parse_nums`], not all 0.
fn parse_coefs(s: &str, vars: &[(String, f64)]) -> Result<Vec<(f64, Option<String>)>, String> {
    let v = parse_nums(s, vars)?;
    if v.iter().all(|c| c.0 == 0.0) { Err("not every coefficient can be 0".into()) } else { Ok(v) }
}

/// A number field that also takes an expression (`2*pi`, `1/0.5`, `9.81*0.3^2`; see
/// `scape::eval_expr`). A typed expression is kept in `exprs[key]` and shown in the field while it
/// still gives the value; an expression that does not evaluate is reported in `err`.
fn expr_drag(ui: &mut Ui, v: &mut f64, speed: f64, unit: &str, key: &str,
             exprs: &mut std::collections::BTreeMap<String, String>, err: &mut Option<String>,
             vars: &[(String, f64)]) -> bool {
    let val = *v;
    let same = move |x: f64| (x - val).abs() <= 1e-12 * val.abs().max(1.0);
    let stored = exprs.get(key).filter(|e| scape::eval_expr_with(e, vars).is_ok_and(same)).cloned();
    // F251: an expression that gives another value than the field holds is shown, not hidden
    let stale: Option<(String, f64)> = exprs.get(key).and_then(|e| scape::eval_expr_with(e, vars).ok().filter(|x| !same(*x)).map(|x| (e.clone(), x)));
    let typed = std::cell::RefCell::new(None::<String>);
    let bad = std::cell::RefCell::new(None::<String>);
    let dv = egui::DragValue::new(v).speed(speed).max_decimals(5)
        .suffix(match unit { "" => String::new(), "°" => "°".into(), u => format!(" {u}") });
    let st = stored.clone();
    let dv = super::common::exact(dv, move |x, r| match &st {
        Some(e) if same(x) => e.clone(),
        _ => super::common::num_text(x, r),
    }, |t| match scape::eval_expr_with(t, vars) {
        Ok(x) => {
            *typed.borrow_mut() = Some(t.trim().to_string());
            Some(x)
        }
        Err(e) => {
            *bad.borrow_mut() = Some(format!("{key}: '{}' — {e}", t.trim()));
            None
        }
    });
    // a field that holds an expression shows an ƒx badge with the expression (F207)
    let mut r = ui.horizontal(|ui| {
        let r = ui.add(dv);
        if let Some(e) = &stored {
            ui.label(RichText::new("ƒx").small().strong().color(pal().heading))
                .on_hover_text(format!("{key} = {e}"));
        } else if let Some((e, x)) = &stale {
            ui.label(RichText::new("ƒx").small().strong().color(pal().warn))
                .on_hover_text(format!("{key}: stored {}, expression {e} gives {} (type a value or the expression again)",
                                       crate::core::fmt_num(val), crate::core::fmt_num(*x)));
        }
        r
    }).inner;
    let eid = r.id.with("expr_err");
    if let Some(t) = typed.into_inner() {
        if scape::is_expression(&t) {
            exprs.insert(key.to_string(), t);
        } else {
            exprs.remove(key);
        }
        ui.data_mut(|d| d.remove::<String>(eid));
    } else if r.changed() {
        // dragged: the expression no longer gives the value
        exprs.remove(key);
    }
    if let Some(b) = bad.into_inner() {
        ui.data_mut(|d| d.insert_temp(eid, b));
    }
    if r.has_focus() {
        if let Some(b) = ui.data(|d| d.get_temp::<String>(eid)) {
            *err = Some(b);
        }
    } else if r.lost_focus() {
        ui.data_mut(|d| d.remove::<String>(eid));
    }
    if stored.is_some() {
        r = r.on_hover_text(format!("{} = {}", exprs.get(key).map(|s| s.as_str()).unwrap_or(""), crate::core::fmt(val)));
    } else {
        r = r.on_hover_text("Type a number or an expression: + − * / ^ ( ), pi, e, sqrt, exp, log, sin, cos, … — e.g. 2*pi, 1/0.5 or sqrt(k/m)");
    }
    r.changed()
}

/// A number on a block: at most 3 decimals, "−" (U+2212) for a negative value (F272).
fn fmt_short(x: f64) -> String {
    let s = if x == x.round() && x.abs() < 1e5 { format!("{x:.0}") } else { format!("{:.3}", x).trim_end_matches('0').to_string() };
    if s == "-0" { "0".into() } else { s.replacen('-', "−", 1) }
}

/// A block's colour by its library: MuJoCo (physical) blue, Control (signals) green, Electrical
/// orange, Subsystems purple.
pub(super) fn lib_colour(t: BType) -> Color32 {
    if matches!(t, BType::Subsystem | BType::Inport | BType::Outport | BType::ConnPort) {
        sub_colour()
    } else if t.is_electrical() {
        elec_colour()
    } else if t.is_arduino() {
        arduino_colour()
    } else if t.is_physical() {
        pal().mj
    } else {
        control_colour()
    }
}

pub use crate::scape::scope_unit_groups;

/// The fast replay speed of the ⏩ 10× button in the Scopes' header (user notes 2026-12-13: the plot
/// follows the MuJoCo replay in step, at real time, and a button makes both 10× faster).
const REVEAL_SPEED: f64 = 10.0;
/// Test hooks: this window's own screenshot into `file`, asked for in frame 150.
fn window_shot(ui: &Ui, frame: u32, file: &std::path::Path) {
    ui.ctx().request_repaint();
    if frame == 150 {
        ui.ctx().send_viewport_cmd(egui::ViewportCommand::Screenshot(Default::default()));
    }
    let img = ui.input(|i| i.raw.events.iter().find_map(|e| match e {
        egui::Event::Screenshot { image, .. } => Some(image.clone()),
        _ => None,
    }));
    if let Some(img) = img {
        if let Ok(f) = std::fs::File::create(file) {
            let mut enc = png::Encoder::new(std::io::BufWriter::new(f), img.size[0] as u32, img.size[1] as u32);
            enc.set_color(png::ColorType::Rgba);
            enc.set_depth(png::BitDepth::Eight);
            if let Ok(mut wr) = enc.write_header() {
                let _ = wr.write_image_data(img.as_raw());
            }
        }
    }
}

/// What the Scopes' plots share in one frame, in one window or in several: the zoom asked for, a new
/// run to fit, and what the plots drawn report.
#[derive(Default)]
struct ScopeFrame {
    set_x: Option<(f64, f64)>,
    set_y: Option<((u32, usize), (f64, f64))>,
    fresh: bool,
    apply_lims: bool,
    /// the pointer was on a data cursor in the last frame; is on one now
    near_prev: bool,
    near: bool,
    drawn: bool,
    xr: Option<(f64, f64)>,
    bounds: HashMap<(String, usize), [f64; 4]>,
}

/// docked Scopes: their share of the space below the toolbar (default, smallest, largest)
const SCOPES_FRAC_DEFAULT: f32 = 0.38;
const SCOPES_FRAC_MIN: f32 = 0.15;
const SCOPES_FRAC_MAX: f32 = 0.85;

/// Without a 3-D replay, the Scopes draw a run in at most this long [s] (see `reveal_speed`).
const REVEAL_MAX_S: f64 = 8.0;

/// A Scope plot's exports: (kind, menu text, tip).
const SCOPE_EXPORTS: [(&str, &str, &str); 4] = [
    ("pdf", "PDF (vector)…", "For a report or a paper: lines and text stay sharp at any size"),
    ("svg", "SVG (vector)…", "To edit further in Inkscape or Illustrator, or for a web page"),
    ("png", "PNG (300 dpi)…", "A picture for slides or a document"),
    ("jl", "Julia script (opens in Julia Editor)", "Writes a Julia (Makie) script and its data that draw this plot, and opens \
                                                   it in Julia Editor: change anything, run it, and it saves the figure as PDF, \
                                                   SVG and PNG"),
];

/// Palette `p`'s trace colours without those close to its reference colour (RGB distance ≤ 60), so
/// a measured signal never looks like the dashed setpoint.
fn trace_colours_of(p: &super::theme::Palette) -> Vec<Color32> {
    let r = p.reference;
    let d = |c: Color32| {
        let f = |a: u8, b: u8| (a as f32 - b as f32).powi(2);
        (f(c.r(), r.r()) + f(c.g(), r.g()) + f(c.b(), r.b())).sqrt()
    };
    let v: Vec<Color32> = p.runs.iter().copied().filter(|c| d(*c) > 60.0).collect();
    if v.is_empty() { p.runs.to_vec() } else { v }
}

/// A Scope signal's colour and line style (1 solid, 2 dashed, 3 dotted) with palette `p` (the
/// theme's on screen, [`paper`](super::theme::paper) in a file). A reference (Step, Constant,
/// …setpoint) dashed in the reference colour as on the Analysis pages (F267); every other signal a
/// colour of its own, solid ([`scape::trace_style`], WP56). The Scope's Edit plot settings override both.
fn trace_look(s: &scape::ScopeData, i: usize, st: &scape::ScopeStyle, p: &super::theme::Palette) -> (Color32, u8) {
    // one rule for the screen, the figure export and the Julia script (scape::trace_style, WP56)
    let cols = trace_colours_of(p);
    let (k, dashed) = scape::trace_style(&s.reference, i, cols.len());
    let c = k.map_or(p.reference, |k| cols[k]);
    let ts = s.traces.get(i).and_then(|t| st.traces.get(&t.0));
    let c = ts.and_then(|t| t.colour).map_or(c, |c| Color32::from_rgb(c[0], c[1], c[2]));
    let dash = match ts.map_or(0, |t| t.dash) {
        0 => dashed,
        d => d,
    };
    (c, dash)
}

/// A line of a Scope plot and its legend entry. `prefix` says the line style in a legend inside
/// the plot, which shows only a dot.
struct Entry<'a> {
    prefix: &'static str,
    label: String,
    colour: Color32,
    /// as [`trace_look`]: 1 solid, 2 dashed, 3 dotted, 4 dash-dot
    dash: u8,
    width: f32,
    t: &'a [f64],
    v: &'a [f64],
}

/// The legend in one row above a plot (wrapped when long), for a plot whose corners all hold data:
/// a sample of each line and its name. A click hides or shows the line, pointing at it thickens it,
/// as in egui_plot's own legend.
fn legend_row(ui: &mut Ui, block: u32, entries: &[Entry], hidden: &mut std::collections::HashSet<(u32, String)>, pointed: &mut Option<String>) {
    let font = egui::TextStyle::Body.resolve(ui.style());
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = vec2(14.0, 2.0);
        const SAMPLE: f32 = 26.0;
        let max = (ui.available_width() - SAMPLE - 12.0).max(60.0);
        for e in entries {
            let key = (block, e.label.clone());
            let off = hidden.contains(&key);
            let cut = fit_text(ui, &e.label, max);
            let g = ui.painter().layout_no_wrap(cut, font.clone(), if off { pal().faint } else { pal().ink });
            let (r, resp) = ui.allocate_exact_size(vec2(SAMPLE + 6.0 + g.size().x, g.size().y.max(20.0)), egui::Sense::click());
            let ink = if off { pal().faint } else { e.colour };
            let (a, b) = (pos2(r.left(), r.center().y), pos2(r.left() + SAMPLE, r.center().y));
            let stroke = Stroke::new(e.width.clamp(1.5, 3.0), ink);
            let p = ui.painter();
            match e.dash {
                2 => drop(p.extend(EShape::dashed_line(&[a, b], stroke, 7.0, 4.0))),
                3 => drop(p.extend(EShape::dashed_line(&[a, b], stroke, 2.0, 3.0))),
                4 => drop(p.extend(egui::Shape::dashed_line_with_offset(&[a, b], stroke, &[10.0, 2.0], &[3.0, 3.0], 0.0))),
                _ => drop(p.line_segment([a, b], stroke)),
            }
            p.galley(pos2(r.left() + SAMPLE + 6.0, r.center().y - g.size().y / 2.0), g, pal().ink);
            if resp.hovered() {
                *pointed = Some(e.label.clone());
            }
            if resp.on_hover_text(format!("{}\nClick to {} this line", e.label, if off { "show" } else { "hide" })).clicked() && !hidden.remove(&key) {
                hidden.insert(key);
            }
        }
    });
}

/// The corners where a legend that takes the shares `wf` × `hf` of a plot would cover no line of
/// `series`. The plot runs from t = 0 to `t_end` (or to the last sample), and in y over the data
/// with a 5 % margin, or over `lim` when Edit plot fixes it.
fn free_corners(series: &[(&[f64], &[f64])], t_end: f64, lim: Option<[f64; 2]>, wf: f64, hf: f64) -> Vec<egui_plot::Corner> {
    use egui_plot::Corner as C;
    if wf >= 1.0 || hf >= 1.0 {
        return vec![];
    }
    // the boxes [t from, t to, y from, y to] around the pieces of each line, not only its samples: a step's
    // edge has none along it. A long run has several samples in a box: this is done in every frame.
    let mut boxes: Vec<[f64; 4]> = vec![];
    for (x, y) in series {
        let n = x.len().min(y.len());
        let step = (n / 2000).max(1);
        for i in (0..n).step_by(step) {
            let mut b = [f64::INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::NEG_INFINITY];
            // (up to the next box's first sample: the piece between them)
            for j in i..=(i + step).min(n - 1) {
                if x[j].is_finite() && y[j].is_finite() {
                    b = [b[0].min(x[j]), b[1].max(x[j]), b[2].min(y[j]), b[3].max(y[j])];
                }
            }
            if b[1] >= b[0] {
                boxes.push(b);
            }
        }
    }
    let (x0, x1, mut y0, mut y1) = boxes.iter().fold((0.0f64, t_end, f64::INFINITY, f64::NEG_INFINITY),
        |r, b| (r.0.min(b[0]), r.1.max(b[1]), r.2.min(b[2]), r.3.max(b[3])));
    if !(y1 >= y0) {
        return vec![C::RightTop, C::LeftTop, C::RightBottom, C::LeftBottom];
    }
    if y1 - y0 < 1e-12 * (1.0 + y1.abs()) {
        // a constant: drawn in the middle of a band
        let half = if y1 == 0.0 { 1.0 } else { 0.1 * y1.abs() };
        (y0, y1) = (y0 - half, y1 + half);
    }
    let [y0, y1] = lim.unwrap_or([y0 - 0.05 * (y1 - y0), y1 + 0.05 * (y1 - y0)]);
    let (w, h) = (wf * (x1 - x0), hf * (y1 - y0));
    [C::RightTop, C::LeftTop, C::RightBottom, C::LeftBottom].into_iter().filter(|c| {
        let (left, right) = if matches!(c, C::LeftTop | C::LeftBottom) { (x0, x0 + w) } else { (x1 - w, x1) };
        let (low, high) = if matches!(c, C::RightBottom | C::LeftBottom) { (y0, y0 + h) } else { (y1 - h, y1) };
        !boxes.iter().any(|b| b[0] <= right && b[1] >= left && b[2] <= high && b[3] >= low)
    }).collect()
}

/// One signal's line in a Scope plot: egui_plot's own line, or a dash-dot one (egui_plot has no dash-dot style).
enum Trace<'a> {
    Line(Line<'a>),
    DashDot(DashDotLine<'a>),
}

/// A dash-dot line (MATLAB's '-.') in an egui_plot plot: the inner line gives the legend entry, the
/// bounds and hovering; its shapes are drawn here as dash, gap, dot, gap in screen pixels.
struct DashDotLine<'a> {
    inner: Line<'a>,
    pts: Vec<[f64; 2]>,
    colour: Color32,
    width: f32,
}

impl<'a> DashDotLine<'a> {
    fn new(inner: Line<'a>, t: &[f64], y: &[f64], colour: Color32, width: f32) -> Self {
        let pts = t.iter().zip(y).filter(|(_, v)| v.is_finite()).map(|(t, v)| [*t, *v]).collect();
        DashDotLine { inner, pts, colour, width }
    }
}

impl egui_plot::PlotItem for DashDotLine<'_> {
    fn shapes(&self, _ui: &Ui, transform: &egui_plot::PlotTransform, shapes: &mut Vec<egui::Shape>) {
        let w = if egui_plot::PlotItem::highlighted(&self.inner) { self.width * 2.0 } else { self.width };
        let p: Vec<Pos2> = self.pts.iter().map(|q| transform.position_from_point(&egui_plot::PlotPoint::new(q[0], q[1]))).collect();
        let u = w.max(1.0);
        egui::Shape::dashed_line_many_with_offset(&p, egui::Stroke::new(w, self.colour), &[6.0 * u, u], &[2.5 * u, 2.5 * u], 0.0, shapes);
    }
    fn initialize(&mut self, x_range: std::ops::RangeInclusive<f64>) {
        self.inner.initialize(x_range);
    }
    fn color(&self) -> Color32 {
        self.colour
    }
    fn geometry(&self) -> egui_plot::PlotGeometry<'_> {
        self.inner.geometry()
    }
    fn bounds(&self) -> egui_plot::PlotBounds {
        self.inner.bounds()
    }
    fn base(&self) -> &egui_plot::PlotItemBase {
        self.inner.base()
    }
    fn base_mut(&mut self) -> &mut egui_plot::PlotItemBase {
        self.inner.base_mut()
    }
}

/// A signal's name in a Scope's legend (as set in Edit plot, else its own).
fn trace_name<'a>(st: &'a scape::ScopeStyle, name: &'a str) -> &'a str {
    st.traces.get(name).map(|t| t.label.as_str()).filter(|l| !l.is_empty()).unwrap_or(name)
}

/// The default y label of a Scope plot (the traces `g`): the signal's name and unit when the plot
/// has one measured signal, else the unit.
fn default_ylabel(s: &scape::ScopeData, g: &[usize], st: &scape::ScopeStyle) -> String {
    ylabel_forms(s, g, st).swap_remove(0)
}

/// [`default_ylabel`] and its shorter forms, longest first, for a plot too low for it: the name
/// after its last dot with the unit, then the unit alone (the legend keeps the full name).
fn ylabel_forms(s: &scape::ScopeData, g: &[usize], st: &scape::ScopeStyle) -> Vec<String> {
    let is_ref = |i: usize| s.reference.get(i).copied().unwrap_or(false);
    let measured: Vec<usize> = g.iter().copied().filter(|i| !is_ref(*i)).collect();
    let unit = g.iter().map(|i| s.traces[*i].1.as_str()).find(|u| !u.is_empty()).unwrap_or("");
    let u = if unit.is_empty() { String::new() } else { format!("[{unit}]") };
    let mut forms = vec![];
    if let [i] = measured.as_slice() {
        let name = trace_name(st, &s.traces[*i].0).to_string();
        let short = super::common::short_names(std::slice::from_ref(&name)).remove(0);
        for n in [name, short] {
            forms.push(format!("{n} {u}").trim_end().to_string());
        }
        forms.dedup();
    }
    if !u.is_empty() {
        forms.push(u);
    } else if forms.is_empty() {
        forms.push(String::new());
    }
    forms
}

/// The New model / Examples window's sections: (name, what is in it). 0 holds the blank model and the
/// templates; the others are the sections of [`scape::gallery`].
const GALLERY_SECTIONS: [(&str, &str); 9] = [
    ("New model", "Start from a blank canvas or a template, and build your own model"),
    ("Control basics", "Signal blocks only, no MuJoCo: the plant is a transfer function"),
    ("Process control", "Two tanks: the water levels move in MuJoCo, the controller holds the level"),
    ("Vehicle control (MPC)", "A car in MuJoCo keeps its path with model predictive control: plain MPC beside tube MPC"),
    ("Electrical circuits", "RC, RLC and a DC motor built from its circuit, with the Electrical library"),
    ("Closed mechanisms (linkages)", "Loops of joints in MuJoCo: a four-bar linkage and a slider-crank with a crank speed loop"),
    ("Mechanisms (MuJoCo)", "Worked mechanisms with their controllers: pendulum, cart-pole, crane, quarter car…"),
    ("Virtual controls lab", "The course's lab models, in order: each has a task card with what to change and what to expect"),    ("Arduino (Connected IO)", "Real hardware: the model runs on the PC and reads and writes an Arduino's pins in real time (needs a board)"),
];

/// What a model without a lab card shows (the worked mechanisms and the templates).
fn gallery_blurb(name: &str) -> &'static str {
    let n = name.to_lowercase();
    let has = |k: &str| n.contains(k);
    if has("robot arm") {
        "Two revolute joints, each held at its set angle by its own PID; watch how the links disturb each other."
    } else if has("crane") {
        "A PID moves the trolley to a new place; the load hangs on a rope and swings. Try to move it without a swing."
    } else if has("quarter-car") {
        "A car body on a spring and damper over its wheel and tyre, driving over a bump: the ride and the wheel hop."
    } else if has("coupled") {
        "Two pendulums joined by a spring: the swing passes from one to the other and back (beats)."
    } else if has("spherical") {
        "A pendulum on a ball joint, pushed sideways: it swings in two directions at once and draws ellipses."
    } else if has("masked") {
        "A DC motor built as a subsystem with a mask: one block with its own icon and parameter dialog."
    } else if has("dc motor") {
        "A DC motor's position held by a PID; the motor is a transfer function driving a MuJoCo shaft."
    } else if has("pendulum with pid") {
        "A pendulum held at an angle by a PID that sets the motor torque at its pivot."
    } else if has("free swing") {
        "A pendulum let go from an angle: no controller, just gravity and the joint's damping."
    } else if has("double pendulum") {
        "Two links in a chain swinging freely: a small change at the start gives a very different motion (chaos)."
    } else if has("lqr") {
        "A cart-pole held upright by state feedback u = −Kx with gains from LQR."
    } else if has("cart-pole") {
        "A pole balanced upright on a moving cart by a PID on the pole's angle."
    } else if has("furuta") {
        "A rotary (Furuta) pendulum: a motor turns a horizontal arm with a pendulum on its end."
    } else if has("mpc") {
        "A mass-spring-damper moved to a set position by a model predictive controller (MPC) with a force limit."
    } else if has("relay") {
        "A mass-spring-damper moved by an on-off (relay) force: the position chatters around the setpoint."
    } else if has("mass-spring-damper") {
        "A mass on a spring and damper pulled by a force: the second-order system in MuJoCo."
    } else if has("empty") {
        "Only a World frame: build a mechanism from it."
    } else {
        "A ready model: open it and press ▶ Run."
    }
}

/// Whether a model has MuJoCo bodies (inside subsystems too).
fn uses_mujoco(d: &Diagram) -> bool {
    d.blocks.iter().any(|b| match &b.kind {
        BKind::Subsystem { inner, .. } => uses_mujoco(inner),
        k => k.btype().is_physical() && !matches!(k, BKind::World),
    })
}

/// One card of the New model / Examples window: a drawing of the model ([`gallery_icon`]), a tag (MuJoCo,
/// Arduino or control only), the name and the first lines of what it shows (all of it on hover).
fn gallery_card(ui: &mut Ui, title: &str, text: &str, d: Option<&Diagram>, mujoco: Option<bool>) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(vec2(250.0, 214.0), Sense::click());
    let resp = resp.on_hover_cursor(egui::CursorIcon::PointingHand);
    let p = ui.painter_at(rect);
    let hot = resp.hovered();
    p.rect(rect, 6.0, pal().tile, Stroke::new(if hot { 2.0 } else { 1.0 }, if hot { pal().select } else { pal().tile_stroke }),
           StrokeKind::Inside);
    let pic = Rect::from_min_size(rect.min + vec2(6.0, 6.0), vec2(rect.width() - 12.0, 112.0));
    p.rect_filled(pic, 4.0, pal().canvas);
    match d {
        Some(_) => gallery_icon(&p, Rect::from_min_max(pic.min + vec2(8.0, 24.0), pic.max - vec2(8.0, 6.0)), title),
        None => {
            p.text(pic.center(), Align2::CENTER_CENTER, "+", FontId::proportional(44.0), pal().muted);
        }
    }
    if let Some(mj) = mujoco {
        let (tag, col) = if d.is_some_and(|d| d.has_arduino()) { ("Arduino", arduino_colour()) }
                         else if mj { ("MuJoCo", pal().mj) } else { ("Control only", control_colour()) };
        let g = p.layout_no_wrap(tag.into(), FontId::proportional(11.0), Color32::WHITE);
        let r = Rect::from_min_size(pic.min + vec2(5.0, 5.0), g.size() + vec2(10.0, 4.0));
        p.rect_filled(r, 3.0, col);
        p.galley(r.min + vec2(5.0, 2.0), g, Color32::WHITE);
    }
    let w = rect.width() - 16.0;
    let g = p.layout(title.into(), FontId::proportional(14.0), pal().heading, w);
    let mut y = pic.bottom() + 6.0;
    let th = g.size().y;
    p.galley(pos2(rect.left() + 8.0, y), g, pal().heading);
    y += th + 3.0;
    let body = p.layout(text.into(), FontId::proportional(12.0), pal().muted, w);
    // as many lines as fit; the rest on hover
    p.with_clip_rect(Rect::from_min_max(pos2(rect.left(), y), rect.max - vec2(0.0, 6.0)))
        .galley(pos2(rect.left() + 8.0, y), body, pal().muted);
    if text.is_empty() { resp } else { resp.on_hover_text(text) }
}

/// A small drawing of what model `name` is (the cards of the New model / Examples window): the
/// mechanism or process in the MuJoCo colour, signals and controllers in the Control colour, and
/// a sketch of the response for the control basics. Drawn in a 2:1 box centred in `r`.
fn gallery_icon(p: &egui::Painter, r: Rect, name: &str) {
    let h = r.height().min(r.width() / 2.0);
    let o = pos2(r.center().x - h, r.center().y - h / 2.0);
    let m = |x: f32, y: f32| o + vec2(x * h, y * h);
    let (ink, body, sig) = (pal().ink, pal().mj, control_colour());
    let water = pal().mj.gamma_multiply(0.45);
    let st = |w: f32, c: Color32| Stroke::new(w, c);
    let line = |pts: &[(f32, f32)], s: Stroke| {
        p.add(EShape::line(pts.iter().map(|&(x, y)| m(x, y)).collect(), s));
    };
    let dash = |a: (f32, f32), b: (f32, f32), c: Color32| {
        p.extend(EShape::dashed_line(&[m(a.0, a.1), m(b.0, b.1)], st(1.3, c), 5.0, 4.0));
    };
    let arrow = |a: (f32, f32), b: (f32, f32), c: Color32| {
        let (pa, pb) = (m(a.0, a.1), m(b.0, b.1));
        let d = (pb - pa).normalized() * 7.0;
        let n = vec2(-d.y, d.x) * 0.6;
        p.line_segment([pa, pb], st(2.0, c));
        p.add(EShape::convex_polygon(vec![pb, pb - d + n, pb - d - n], c, Stroke::NONE));
    };
    let boxed = |x0: f32, y0: f32, x1: f32, y1: f32, c: Color32| {
        p.rect_filled(Rect::from_min_max(m(x0, y0), m(x1, y1)), 3.0, c);
    };
    let ball = |x: f32, y: f32, rad: f32, c: Color32| {
        p.circle(m(x, y), rad * h, c, st(1.0, ink));
    };
    let label = |x: f32, y: f32, t: &str, c: Color32, size: f32| {
        p.text(m(x, y), Align2::CENTER_CENTER, t, FontId::proportional(font_px(size)), c);
    };
    let zigzag = |a: (f32, f32), b: (f32, f32), n: usize, amp: f32| {
        let (pa, pb) = (vec2(a.0, a.1), vec2(b.0, b.1));
        let d = pb - pa;
        let nrm = vec2(-d.y, d.x).normalized() * amp;
        let mut pts = vec![(a.0, a.1)];
        for i in 1..(2 * n) {
            let q = pa + d * (i as f32 / (2 * n) as f32) + if i % 2 == 1 { nrm } else { -nrm };
            pts.push((q.x, q.y));
        }
        pts.push((b.0, b.1));
        line(&pts, st(1.6, ink));
    };
    let ground = |x0: f32, x1: f32, y: f32| {
        line(&[(x0, y), (x1, y)], st(1.5, ink));
        let mut x = x0 + 0.05;
        while x < x1 {
            line(&[(x, y), (x - 0.06, y + 0.06)], st(1.0, pal().muted));
            x += 0.1;
        }
    };
    // a response sketch: f(t) for t in 0..1, value 1 at the dashed setpoint
    let plot = |fs: &[(&dyn Fn(f32) -> f32, Color32)], k: f32, setpoint: bool| {
        line(&[(0.2, 0.05), (0.2, 0.95), (1.85, 0.95)], st(1.4, pal().axis));
        if setpoint {
            dash((0.2, 0.95 - k), (1.85, 0.95 - k), pal().reference);
        }
        for (f, c) in fs {
            let pts: Vec<(f32, f32)> = (0..=80).map(|i| {
                let t = i as f32 / 80.0;
                (0.2 + 1.65 * t, (0.95 - k * f(t)).clamp(0.02, 0.97))
            }).collect();
            line(&pts, st(2.2, *c));
        }
    };
    let step2 = |z: f32, wn: f32, t0: f32| move |t: f32| {
        let s = (t - t0).max(0.0);
        if z >= 1.0 {
            1.0 - (-wn * s).exp() * (1.0 + wn * s)
        } else {
            let wd = wn * (1.0 - z * z).sqrt();
            1.0 - (-z * wn * s).exp() * ((wd * s).cos() + z / (1.0 - z * z).sqrt() * (wd * s).sin())
        }
    };
    let pendulum = |px: f32, py: f32, len: f32, deg: f32, c: Color32| -> (f32, f32) {
        let a = deg.to_radians();
        let b = (px + len * a.sin(), py + len * a.cos());
        line(&[(px, py), b], st(3.0, ink));
        ball(b.0, b.1, 0.08, c);
        b
    };
    let runs = pal().runs;
    let n = name.to_lowercase();
    let has = |k: &str| n.contains(k);
    if has("minseg") {
        // the balancing robot from the side, leaning: its wheel, the board standing on it, the battery
        // behind; beside it what the example shows (the three signals of the test, or the wheel's speed)
        let speed = has("speed");
        let balance = has("balance");
        // the M2V5 has small wheels and a knob on its board, the MinSegMega one large pair
        let small = has("m2v5");
        let rad = if small { 0.15f32 } else { 0.2 };
        let (cx, cy) = (0.42f32, 0.9 - rad);
        let (sa, ca) = 14f32.to_radians().sin_cos();
        // u: to the front, v: up along the board, from the wheel's axle
        let rot = |u: f32, v: f32| (cx + u * ca + v * sa, cy + u * sa - v * ca);
        let quad = |u0: f32, v0: f32, u1: f32, v1: f32, col: Color32| {
            let q = [rot(u0, v0), rot(u1, v0), rot(u1, v1), rot(u0, v1)];
            p.add(EShape::convex_polygon(q.iter().map(|q| m(q.0, q.1)).collect(), col, st(1.0, ink)));
        };
        ground(0.05, 0.85, 0.9);
        let top = 0.86 - rad;
        dash((cx, cy), (cx, cy - top), pal().muted);
        quad(-0.17, 0.12, -0.06, top * 0.72, pal().muted);
        quad(-0.06, -0.03, 0.03, top, arduino_colour());
        // chips on the board, seen from its edge
        quad(0.03, top * 0.62, 0.07, top * 0.82, ink);
        if small {
            quad(0.03, top * 0.36, 0.09, top * 0.48, pal().warn);
        }
        ball(cx, cy, rad, ink);
        ball(cx, cy, rad * 0.62, pal().tile);
        for k in 0..3 {
            let (s, c) = (k as f32 * std::f32::consts::PI / 3.0 + 0.3).sin_cos();
            let q = rad * 0.6;
            line(&[(cx - q * c, cy - q * s), (cx + q * c, cy + q * s)], st(1.6, ink));
        }
        ball(cx, cy, 0.035, body);
        if balance {
            // the tilt falls to zero; the robot rolls to and fro under its body
            line(&[(1.05, 0.12), (1.05, 0.86)], st(1.4, pal().axis));
            dash((1.05, 0.5), (1.93, 0.5), pal().reference);
            line(&(0..=60).map(|i| {
                let t = i as f32 / 60.0;
                (1.05 + 0.86 * t, 0.5 - 0.34 * (-4.0 * t).exp() * (13.0 * t).cos())
            }).collect::<Vec<_>>(), st(2.2, sig));
            label(1.82, 0.38, "tilt", pal().muted, 10.0);
            arrow((0.66, 0.78), (0.84, 0.78), sig);
            arrow((0.18, 0.78), (0.0, 0.78), sig);
        } else if speed {
            // the wheel turns, and its speed settles at the setpoint
            let arc: Vec<(f32, f32)> = (0..=14).map(|i| {
                let a = (200.0 + 130.0 * i as f32 / 14.0).to_radians();
                (cx + (rad + 0.07) * a.cos(), cy + (rad + 0.07) * a.sin())
            }).collect();
            line(&arc[..13], st(2.2, sig));
            arrow(arc[12], arc[14], sig);
            line(&[(1.05, 0.12), (1.05, 0.86), (1.93, 0.86)], st(1.4, pal().axis));
            dash((1.05, 0.32), (1.93, 0.32), pal().reference);
            let f = step2(0.55, 14.0, 0.08);
            line(&(0..=60).map(|i| {
                let t = i as f32 / 60.0;
                (1.05 + 0.86 * t, 0.86 - 0.54 * f(t))
            }).collect::<Vec<_>>(), st(2.2, sig));
        } else {
            let wave = [(1.35, 0.26), (1.35, 0.1), (1.53, 0.1), (1.53, 0.26), (1.71, 0.26), (1.71, 0.1), (1.89, 0.1), (1.89, 0.26)];
            line(&wave, st(2.0, sig));
            // the counts: a staircase
            let mut stairs = vec![(1.35, 0.6)];
            for k in 0..5 {
                let (x, y) = (1.35 + 0.108 * (k + 1) as f32, 0.6 - 0.045 * k as f32);
                stairs.extend([(x, y), (x, y - 0.045)]);
            }
            line(&stairs[..stairs.len() - 1], st(2.0, body));
            line(&(0..=40).map(|i| {
                let t = i as f32 / 40.0;
                (1.35 + 0.54 * t, 0.82 - 0.09 * (t * 4.0 * std::f32::consts::PI).sin())
            }).collect::<Vec<_>>(), st(2.0, arduino_colour()));
            for (y, t) in [(0.18, "volts"), (0.5, "counts"), (0.82, "tilt")] {
                p.text(m(1.27, y), Align2::RIGHT_CENTER, t, FontId::proportional(font_px(10.0)), pal().muted);
            }
        }
    } else if has("arduino") {
        // a PC and the board joined by a USB cable; the board's pin header, its LED or a motor
        let board = arduino_colour();
        boxed(0.05, 0.25, 0.55, 0.7, pal().muted);
        boxed(0.1, 0.3, 0.5, 0.62, pal().canvas);
        label(0.3, 0.46, "PC", pal().heading, 11.0);
        line(&[(0.55, 0.47), (0.95, 0.47)], st(2.4, ink));
        label(0.75, 0.38, "USB", pal().muted, 9.0);
        boxed(0.95, 0.2, 1.55, 0.8, board);
        for k in 0..8 {
            let x = 1.0 + 0.07 * k as f32;
            boxed(x, 0.24, x + 0.04, 0.3, Color32::WHITE);
        }
        label(1.25, 0.55, "Arduino", Color32::WHITE, 10.0);
        if has("motor") {
            line(&[(1.55, 0.6), (1.7, 0.6)], st(1.8, ink));
            ball(1.82, 0.6, 0.13, pal().mj);
            label(1.82, 0.6, "M", Color32::WHITE, 11.0);
        } else if has("rc circuit") {
            // the resistor from the pin, the capacitor to ground
            line(&[(1.55, 0.35), (1.6, 0.35), (1.62, 0.3), (1.66, 0.4), (1.7, 0.3), (1.74, 0.4), (1.76, 0.35), (1.84, 0.35), (1.84, 0.53)], st(1.8, ink));
            line(&[(1.76, 0.53), (1.92, 0.53)], st(2.4, pal().mj));
            line(&[(1.76, 0.6), (1.92, 0.6)], st(2.4, pal().mj));
            line(&[(1.84, 0.6), (1.84, 0.74)], st(1.8, ink));
            line(&[(1.77, 0.74), (1.91, 0.74)], st(1.8, ink));
        } else {
            line(&[(1.55, 0.35), (1.7, 0.35)], st(1.8, ink));
            p.circle_filled(m(1.78, 0.35), 0.07 * h, pal().warn);
            line(&[(1.55, 0.65), (1.72, 0.65)], st(1.8, ink));
            p.circle(m(1.8, 0.65), 0.08 * h, pal().canvas, st(1.5, ink));
            line(&[(1.8, 0.65), (1.85, 0.59)], st(1.5, ink));
        }
    } else if has("quadrotor") || has("drone") {
        let red = Color32::from_rgb(217, 38, 31);
        if has("quadrotor") {
            // a three-quarter view from the front and above: the X frame, four spinning propellers (red
            // at the front), the body with its battery, two landing skids, the thrust and the yaw turn
            let c = (1.0f32, 0.5f32);
            let rot = [((0.62f32, 0.33f32), false), ((1.38, 0.33), false), ((0.46, 0.63), true), ((1.54, 0.63), true)];
            // skids and struts below
            for (dx, y) in [(-0.16f32, 0.86f32), (0.16, 0.9)] {
                line(&[(c.0 + dx - 0.28, y), (c.0 + dx + 0.28, y)], st(2.2, ink));
                line(&[(c.0 + dx * 0.6, c.1 + 0.05), (c.0 + dx, y)], st(1.6, ink));
            }
            for ((x, y), _) in &rot {
                line(&[c, (*x, *y)], st(3.2, ink));
                line(&[(*x, *y), (*x, *y - 0.06)], st(2.4, ink));
            }
            let body_r = Rect::from_center_size(m(c.0, c.1), vec2(0.24 * h, 0.1 * h));
            p.rect(body_r, 3.0, body, st(1.0, ink), StrokeKind::Middle);
            p.rect_filled(Rect::from_center_size(m(c.0, c.1 - 0.07), vec2(0.14 * h, 0.05 * h)), 2.0, Color32::from_rgb(235, 107, 31));
            for (k, ((x, y), front)) in rot.iter().enumerate() {
                let ctr = m(*x, *y - 0.07);
                let rad = vec2(0.25 * h, 0.075 * h);
                let col = if *front { red } else { pal().muted };
                p.add(EShape::ellipse_filled(ctr, rad, col.gamma_multiply(0.28)));
                p.add(EShape::ellipse_stroke(ctr, rad, st(1.3, col)));
                // spin direction: diagonal pairs opposite
                let dir = if k == 0 || k == 3 { 1.0 } else { -1.0 };
                let pts: Vec<Pos2> = (0..=12).map(|i| {
                    let a = dir * (0.3 + 1.8 * i as f32 / 12.0);
                    ctr + vec2(a.cos() * rad.x * 0.65, a.sin() * rad.y * 0.65)
                }).collect();
                let (pa, pb) = (pts[11], pts[12]);
                p.add(EShape::line(pts, st(1.5, sig)));
                let dd = (pb - pa).normalized() * 5.0;
                p.add(EShape::convex_polygon(vec![pb + dd, pb - dd * 0.4 + vec2(-dd.y, dd.x) * 0.7, pb - dd * 0.4 - vec2(-dd.y, dd.x) * 0.7], sig, Stroke::NONE));
            }
            arrow((c.0, c.1 - 0.12), (c.0, 0.03), sig);
        } else {
            // side view, leaning to fly sideways: the thrust tilts with it; the path: climb, then sideways
            line(&[(0.14, 0.9), (0.14, 0.5), (0.6, 0.5)], st(1.4, pal().reference));
            ball(0.14, 0.9, 0.022, pal().reference);
            ground(0.02, 1.98, 0.95);
            let (cx, cy, a) = (1.25f32, 0.62f32, -0.3f32);
            let (ca, sa) = (a.cos(), a.sin());
            let rot = |u: f32, v: f32| (cx + u * ca - v * sa, cy + u * sa + v * ca);
            dash((cx, cy), (cx, cy - 0.5), pal().muted);
            line(&[rot(-0.4, 0.0), rot(0.4, 0.0)], st(3.5, ink));
            let b = [rot(-0.1, -0.035), rot(0.1, -0.035), rot(0.1, 0.045), rot(-0.1, 0.045)];
            p.add(EShape::convex_polygon(b.iter().map(|q| m(q.0, q.1)).collect(), body, st(1.0, ink)));
            for (u, col) in [(-0.4f32, pal().muted), (0.4, red)] {
                line(&[rot(u, 0.0), rot(u, -0.05)], st(2.0, ink));
                line(&[rot(u - 0.13, -0.06), rot(u + 0.13, -0.06)], st(3.0, col));
                arrow(rot(u, -0.09), rot(u, -0.33), sig);
                line(&[rot(u * 0.4, 0.04), rot(u * 0.5, 0.14)], st(1.4, ink));
            }
            label(cx + 0.15, cy - 0.42, "θ", ink, 12.0);
        }
    } else if has("four-bar") {
        // ground pivots at the bottom; crank and coupler, the rocker leaning back
        let (a, b, c, d) = ((0.45, 0.78), (0.62, 0.52), (1.28, 0.2), (1.5, 0.78));
        ground(0.3, 0.62, 0.86);
        ground(1.35, 1.67, 0.86);
        line(&[b, c], st(5.0, pal().warn));
        line(&[a, b], st(5.0, body));
        line(&[c, d], st(5.0, sig));
        for q in [a, b, c, d] {
            ball(q.0, q.1, 0.035, pal().canvas);
        }
    } else if has("slider-crank") {
        let (a, b, c) = ((0.4, 0.55), (0.56, 0.28), (1.4, 0.55));
        ground(1.0, 1.85, 0.69);
        boxed(1.26, 0.42, 1.56, 0.68, sig);
        line(&[b, c], st(5.0, pal().warn));
        line(&[a, b], st(5.0, body));
        for q in [a, b, c] {
            ball(q.0, q.1, 0.035, pal().canvas);
        }
        ground(0.25, 0.55, 0.69);
    } else if has("rc circuit") {
        // source, resistor, capacitor in a loop
        line(&[(0.5, 0.36), (0.5, 0.15), (0.75, 0.15)], st(1.8, ink));
        zigzag((0.75, 0.15), (1.15, 0.15), 4, 0.06);
        line(&[(1.15, 0.15), (1.45, 0.15), (1.45, 0.47)], st(1.8, ink));
        line(&[(1.3, 0.47), (1.6, 0.47)], st(2.4, elec_colour()));
        line(&[(1.3, 0.55), (1.6, 0.55)], st(2.4, elec_colour()));
        line(&[(1.45, 0.55), (1.45, 0.88), (0.5, 0.88), (0.5, 0.66)], st(1.8, ink));
        p.circle_stroke(m(0.5, 0.51), 0.15 * h, st(2.0, elec_colour()));
        label(0.5, 0.51, "V", ink, 12.0);
    } else if has("lane change") {
        // a road from above: the double lane change, the tube around the planned path, two cars, cones
        boxed(0.05, 0.12, 1.95, 0.98, pal().tile_stroke.gamma_multiply(0.6));
        dash((0.05, 0.55), (1.95, 0.55), pal().warn);
        let path = |x: f32| -> f32 {
            let s = |x: f32, a: f32, b: f32| ((x - a) / (b - a)).clamp(0.0, 1.0);
            let e = |u: f32| 0.5 - 0.5 * (std::f32::consts::PI * u).cos();
            0.77 - 0.42 * (e(s(x, 0.4, 0.85)) - e(s(x, 1.15, 1.6)))
        };
        let pts: Vec<(f32, f32)> = (0..=60).map(|i| { let x = 0.08 + 1.84 * i as f32 / 60.0; (x, path(x)) }).collect();
        line(&pts, st(12.0, sig.gamma_multiply(0.25)));
        line(&pts, st(1.4, pal().reference));
        for (x, y) in [(0.2, 0.77), (1.0, 0.35), (1.8, 0.77)] {
            ball(x, y - 0.16, 0.025, Color32::from_rgb(235, 107, 31));
            ball(x, y + 0.16, 0.025, Color32::from_rgb(235, 107, 31));
        }
        let car = |x: f32, c: Color32| {
            let (y, dy) = (path(x), (path(x + 0.02) - path(x - 0.02)) / 0.04);
            let (len, wid) = (0.2, 0.09);
            let d = vec2(1.0, dy).normalized();
            let nrm = vec2(-d.y, d.x);
            let cpt = m(x, y);
            let (a, b) = (d * len * h / 2.0, nrm * wid * h / 2.0);
            p.add(EShape::convex_polygon(vec![cpt - a - b, cpt + a - b, cpt + a + b, cpt - a + b], c, st(1.0, ink)));
        };
        car(0.62, pal().mj);
        car(1.38, sig);
        label(0.62, 0.2, "MPC", pal().mj, 11.0);
        label(1.38, 0.2, "tube MPC", sig, 11.0);
    } else if has("first-order") {
        let f = |t: f32| if t < 0.1 { 0.0 } else { 1.0 - (-(t - 0.1) / 0.2).exp() };
        plot(&[(&f, runs[0])], 0.75, true);
        dash((0.53, 0.95), (0.53, 0.95 - 0.75 * 0.632), pal().muted);
        label(0.62, 0.86, "τ", pal().heading, 13.0);
    } else if has("second-order") {
        let (a, b, c) = (step2(0.2, 14.0, 0.0), step2(0.7, 14.0, 0.0), step2(1.0, 14.0, 0.0));
        plot(&[(&a, runs[0]), (&b, runs[1]), (&c, runs[2])], 0.55, true);
        label(0.62, 0.08, "ζ", pal().heading, 13.0);
    } else if has("p versus pi") {
        let fp = |t: f32| if t < 0.1 { 0.0 } else { 0.8 * (1.0 - (-(t - 0.1) / 0.08).exp()) };
        let fpi = step2(0.75, 16.0, 0.1);
        plot(&[(&fp, runs[1]), (&fpi, runs[0])], 0.75, true);
        label(1.7, 0.95 - 0.75 * 0.8 + 0.09, "P", runs[1], 12.0);
        label(1.7, 0.95 - 0.75 - 0.08, "PI", runs[0], 12.0);
    } else if has("load disturbance") {
        let base = step2(0.5, 16.0, 0.05);
        let f = move |t: f32| {
            let s = (t - 0.55).max(0.0) / 0.07;
            base(t) - 0.3 * s * (1.0 - s).exp() * (-(t - 0.55).max(0.0) * 4.0).exp().max(0.0)
        };
        plot(&[(&f, runs[0])], 0.65, true);
        arrow((1.1, 0.08), (1.1, 0.24), pal().bad);
        label(1.32, 0.12, "load", pal().bad, 12.0);
    } else if has("windup") {
        let (a, b) = (step2(0.3, 7.0, 0.05), step2(0.85, 13.0, 0.05));
        plot(&[(&a, runs[1]), (&b, runs[0])], 0.55, true);
        label(0.75, 0.08, "windup", runs[1], 11.0);
    } else if has("temperature") {
        // the room temperature between the thermostat's switching points, and the heater on/off below
        dash((0.2, 0.28), (1.85, 0.28), pal().reference);
        dash((0.2, 0.42), (1.85, 0.42), pal().reference);
        let mut pts = vec![(0.2, 0.7), (0.62, 0.28)];
        let mut heat = vec![(0.2, 0.92), (0.62, 0.92), (0.62, 0.98)];
        let mut x: f32 = 0.62;
        let mut up = false;
        while x < 1.8 {
            x += if up { 0.08 } else { 0.12 };
            pts.push((x.min(1.85), if up { 0.28 } else { 0.42 }));
            heat.push((x.min(1.85), if up { 0.98 } else { 0.92 }));
            heat.push((x.min(1.85), if up { 0.92 } else { 0.98 }));
            up = !up;
        }
        line(&pts, st(2.2, runs[0]));
        line(&heat, st(1.6, sig));
        line(&[(0.2, 0.05), (0.2, 0.85), (1.85, 0.85)], st(1.4, pal().axis));
        label(0.1, 0.35, "°C", pal().heading, 12.0);
    } else if has("tank") {
        // pump, riser into tank 1, the pipe between the tanks, tank 2's outlet
        let pipe = st(4.0, pal().muted);
        line(&[(0.12, 0.86), (0.12, 0.1), (0.5, 0.1), (0.5, 0.2)], pipe);
        line(&[(0.5, 0.2), (0.5, 0.42)], st(3.0, water));
        line(&[(0.75, 0.85), (1.05, 0.85)], pipe);
        line(&[(1.45, 0.85), (1.72, 0.85), (1.72, 0.97)], pipe);
        for (x0, top) in [(0.3, 0.42), (1.05, 0.6)] {
            boxed(x0, top, x0 + 0.4, 0.9, water);
            line(&[(x0, 0.18), (x0, 0.9), (x0 + 0.4, 0.9), (x0 + 0.4, 0.18)], st(2.2, ink));
        }
        p.add(EShape::convex_polygon(vec![m(0.84, 0.8), m(0.96, 0.9), m(0.96, 0.8), m(0.84, 0.9)], pal().warn, Stroke::NONE));
        ball(0.12, 0.86, 0.08, body);
        label(0.5, 0.67, "h1", Color32::WHITE, 12.0);
        label(1.25, 0.76, "h2", Color32::WHITE, 12.0);
        if has("control") {
            // level sensor → PI → pump
            dash((1.0, 0.5), (1.5, 0.5), pal().reference);
            ball(1.62, 0.62, 0.06, sig);
            line(&[(1.45, 0.62), (1.56, 0.62)], st(1.5, sig));
            boxed(1.5, 0.08, 1.85, 0.3, sig);
            label(1.675, 0.19, "PI", Color32::WHITE, 13.0);
            let s = st(1.6, sig);
            line(&[(1.62, 0.56), (1.62, 0.3)], s);
            line(&[(1.5, 0.19), (1.3, 0.19), (1.3, 0.02), (0.02, 0.02), (0.02, 0.86), (0.04, 0.86)], s);
        } else {
            arrow((1.72, 0.9), (1.72, 0.99), water);
        }
    } else if has("mass-spring") {
        ground(0.25, 1.75, 0.88);
        line(&[(0.28, 0.2), (0.28, 0.88)], st(2.0, ink));
        zigzag((0.28, 0.38), (0.9, 0.38), 5, 0.05);
        line(&[(0.28, 0.7), (0.5, 0.7)], st(1.6, ink));
        line(&[(0.5, 0.62), (0.68, 0.62), (0.68, 0.78), (0.5, 0.78)], st(1.6, ink));
        line(&[(0.6, 0.7), (0.9, 0.7)], st(1.6, ink));
        line(&[(0.6, 0.65), (0.6, 0.75)], st(2.5, ink));
        boxed(0.9, 0.25, 1.35, 0.86, body);
        label(1.125, 0.55, "m", Color32::WHITE, 16.0);
        if has("mpc") || has("relay") {
            arrow((1.38, 0.55), (1.75, 0.55), sig);
            label(1.6, 0.42, if has("mpc") { "MPC" } else { "on/off" }, sig, 11.0);
        }
    } else if has("double pendulum") {
        ground(0.75, 1.25, 0.1);
        let b = pendulum(1.0, 0.1, 0.38, 30.0, body);
        pendulum(b.0, b.1, 0.38, -20.0, body);
    } else if has("coupled") {
        ground(0.45, 1.55, 0.1);
        let a = pendulum(0.7, 0.1, 0.65, 8.0, body);
        let b = pendulum(1.3, 0.1, 0.65, -4.0, body);
        let _ = (a, b);
        zigzag((0.73, 0.42), (1.28, 0.42), 4, 0.04);
    } else if has("spherical") {
        ground(0.8, 1.2, 0.1);
        dash((0.65, 0.72), (0.65, 0.72), pal().muted);
        p.add(EShape::ellipse_stroke(m(1.0, 0.74), vec2(0.4 * h, 0.09 * h), st(1.2, pal().muted)));
        pendulum(1.0, 0.1, 0.66, 30.0, body);
        p.circle_filled(m(1.0, 0.1), 4.0, ink);
    } else if has("furuta") || has("rotary") {
        boxed(0.88, 0.62, 1.12, 0.92, body);
        line(&[(1.0, 0.62), (1.0, 0.48)], st(3.0, ink));
        p.add(EShape::ellipse_stroke(m(1.0, 0.5), vec2(0.5 * h, 0.1 * h), st(1.2, pal().muted)));
        line(&[(1.0, 0.48), (1.45, 0.56)], st(4.0, ink));
        pendulum(1.45, 0.56, 0.45, 172.0, body);
    } else if has("cart") || has("lqr") {
        line(&[(0.2, 0.9), (1.8, 0.9)], st(2.0, ink));
        boxed(0.78, 0.62, 1.22, 0.82, body);
        ball(0.88, 0.85, 0.045, pal().muted);
        ball(1.12, 0.85, 0.045, pal().muted);
        pendulum(1.0, 0.62, 0.5, 170.0, body);
        arrow((0.4, 0.72), (0.74, 0.72), sig);
        if has("lqr") {
            label(0.5, 0.58, "−Kx", sig, 12.0);
        }
    } else if has("pendulum") {
        ground(0.8, 1.2, 0.1);
        dash((1.0, 0.1), (1.0, 0.85), pal().muted);
        pendulum(1.0, 0.1, 0.68, 32.0, body);
        p.circle_filled(m(1.0, 0.1), 4.0, ink);
        if has("pid") {
            let pts: Vec<(f32, f32)> = (0..=20).map(|i| {
                let a = (-25.0 + 50.0 * i as f32 / 20.0f32).to_radians();
                (1.0 + 0.4 * a.sin(), 0.1 + 0.4 * a.cos())
            }).collect();
            line(&pts, st(1.6, sig));
            arrow(pts[18], pts[20], sig);
            label(1.55, 0.45, "PID", sig, 12.0);
        }
    } else if has("robot arm") {
        boxed(0.85, 0.78, 1.15, 0.95, ink);
        line(&[(1.0, 0.78), (1.28, 0.4)], st(0.08 * h, body));
        line(&[(1.28, 0.4), (1.7, 0.5)], st(0.07 * h, body));
        for (x, y) in [(1.0, 0.78), (1.28, 0.4)] {
            p.circle(m(x, y), 0.05 * h, pal().tile, st(1.5, ink));
        }
        line(&[(1.7, 0.5), (1.8, 0.44)], st(2.0, ink));
        line(&[(1.7, 0.5), (1.8, 0.58)], st(2.0, ink));
    } else if has("crane") {
        line(&[(0.3, 0.95), (0.3, 0.12)], st(3.0, ink));
        line(&[(1.7, 0.95), (1.7, 0.12)], st(3.0, ink));
        line(&[(0.22, 0.12), (1.78, 0.12)], st(3.0, ink));
        boxed(0.82, 0.08, 1.12, 0.22, body);
        line(&[(0.97, 0.22), (1.12, 0.66)], st(1.4, ink));
        boxed(1.0, 0.66, 1.26, 0.82, body);
        arrow((0.45, 0.32), (0.8, 0.32), sig);
    } else if has("quarter-car") {
        line(&[(0.2, 0.95), (1.1, 0.95), (1.25, 0.84), (1.4, 0.95), (1.8, 0.95)], st(2.0, ink));
        boxed(0.55, 0.1, 1.45, 0.34, body);
        p.circle(m(1.0, 0.8), 0.13 * h, pal().muted, st(2.0, ink));
        zigzag((0.86, 0.34), (0.86, 0.66), 4, 0.04);
        line(&[(1.12, 0.34), (1.12, 0.48)], st(1.6, ink));
        line(&[(1.06, 0.44), (1.06, 0.58), (1.18, 0.58), (1.18, 0.44)], st(1.6, ink));
        line(&[(1.12, 0.52), (1.12, 0.67)], st(1.6, ink));
    } else if has("motor") || has("closed loop vs") {
        p.rect(Rect::from_min_max(m(0.6, 0.3), m(1.15, 0.8)), 6.0, body, st(1.0, ink), StrokeKind::Inside);
        line(&[(1.15, 0.55), (1.5, 0.55)], st(4.0, ink));
        p.add(EShape::ellipse_filled(m(1.55, 0.55), vec2(0.06 * h, 0.22 * h), pal().muted));
        let pts: Vec<(f32, f32)> = (0..=20).map(|i| {
            let a = (40.0 + 280.0 * i as f32 / 20.0f32).to_radians();
            (1.33 + 0.05 * a.cos(), 0.55 - 0.2 * a.sin())
        }).collect();
        line(&pts, st(1.5, sig));
        line(&[(0.6, 0.42), (0.35, 0.42)], st(1.6, ink));
        line(&[(0.6, 0.68), (0.35, 0.68)], st(1.6, ink));
        label(0.3, 0.42, "+", pal().heading, 13.0);
        label(0.3, 0.68, "−", pal().heading, 13.0);
        label(0.875, 0.55, "M", Color32::WHITE, 17.0);
    } else if has("cruise") || has("vehicle") {
        line(&[(0.15, 0.95), (1.85, 0.6)], st(2.0, ink));
        let a = (0.35f32 / 1.7).atan();
        let at = |x: f32, y: f32| {
            // car frame: x along the road from (0.95, ·), y up from the road
            let base = (0.95, 0.95 - 0.35 * (0.8 / 1.7));
            (base.0 + x * a.cos() + y * a.sin(), base.1 - x * a.sin() + y * a.cos())
        };
        let poly = |pts: &[(f32, f32)], c: Color32| {
            p.add(EShape::convex_polygon(pts.iter().map(|&(x, y)| { let q = at(x, y); m(q.0, q.1) }).collect(), c, Stroke::NONE));
        };
        poly(&[(-0.32, -0.06), (0.32, -0.06), (0.32, -0.2), (-0.32, -0.2)], body);
        poly(&[(-0.18, -0.2), (0.12, -0.2), (0.04, -0.32), (-0.12, -0.32)], body);
        for x in [-0.2, 0.2] {
            let q = at(x, -0.05);
            ball(q.0, q.1, 0.05, pal().muted);
        }
        let (s, e) = (at(0.4, -0.25), at(0.75, -0.25));
        arrow(s, e, sig);
    } else if has("ball and beam") {
        p.add(EShape::convex_polygon(vec![m(1.0, 0.62), m(0.9, 0.92), m(1.1, 0.92)], pal().muted, Stroke::NONE));
        line(&[(0.3, 0.72), (1.7, 0.52)], st(0.05 * h, ink));
        ball(1.3, 0.48, 0.07, body);
        ground(0.6, 1.4, 0.93);
    } else if has("ball and plate") {
        let pl = [m(0.35, 0.68), m(1.0, 0.86), m(1.68, 0.64), m(1.03, 0.5)];
        p.add(EShape::convex_polygon(pl.to_vec(), pal().muted.gamma_multiply(0.5), st(1.5, ink)));
        p.add(EShape::ellipse_stroke(m(1.02, 0.67), vec2(0.36 * h, 0.08 * h), st(1.3, sig)));
        ball(1.3, 0.58, 0.07, body);
        line(&[(1.02, 0.77), (1.02, 0.97)], st(3.0, ink));
    } else if has("empty") {
        let c = (1.0, 0.7);
        arrow(c, (1.45, 0.82), pal().bad);
        arrow(c, (1.32, 0.5), pal().ok);
        arrow(c, (1.0, 0.15), pal().mj);
        label(1.55, 0.85, "x", pal().heading, 12.0);
        label(1.4, 0.45, "y", pal().heading, 12.0);
        label(1.08, 0.12, "z", pal().heading, 12.0);
    } else {
        // any other model: a tidy block diagram
        for (k, x) in [0.15, 0.75, 1.35].into_iter().enumerate() {
            boxed(x, 0.35, x + 0.45, 0.65, if k == 1 { sig } else { body });
        }
        arrow((0.6, 0.5), (0.75, 0.5), ink);
        arrow((1.2, 0.5), (1.35, 0.5), ink);
    }
    // the labs that share a drawing: what each one is about
    let tag = [("open loop", "open loop"), ("p feedback", "u = Kp·e"), ("1/(ms+b)", "1/(ms + b)"), ("position pid", "PID"),
               ("vs its g(s)", "G(s)"), ("closed loop vs", "C(s)")].into_iter().find(|(k, _)| has(k));
    if let Some((_, t)) = tag {
        p.text(m(0.15, 0.12), Align2::LEFT_CENTER, t, FontId::proportional(14.0), sig);
    }
}

/// A signal's value at time `x`, interpolated linearly between its samples (None outside them): what the
/// Scopes' data cursors read.
fn value_at(t: &[f64], v: &[f64], x: f64) -> Option<f64> {
    let n = t.len().min(v.len());
    if n == 0 || !x.is_finite() || x < t[0] || x > t[n - 1] {
        return None;
    }
    let k = t[..n].partition_point(|s| *s <= x);
    if k == 0 {
        return Some(v[0]);
    }
    if k >= n {
        return Some(v[n - 1]);
    }
    let (t0, t1, v0, v1) = (t[k - 1], t[k], v[k - 1], v[k]);
    Some(if t1 > t0 { v0 + (v1 - v0) * (x - t0) / (t1 - t0) } else { v1 })
}

/// The Scopes' mouse mode (their toolbar's Pan, Zoom, Zoom t, Zoom y).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum ScopeMode {
    Pan,
    Box,
    X,
    Y,
}

/// The Control library's colour: green (`pal().ok`); in the colour-blind theme, where `ok` is the
/// same blue as MuJoCo, the Okabe–Ito bluish green.
fn control_colour() -> Color32 {
    if super::theme::current() == super::theme::Theme::ColourBlind {
        Color32::from_rgb(0, 140, 100)
    } else {
        pal().ok
    }
}

/// The Arduino blocks' colour: magenta, apart from every other library's hue (green, blue, orange,
/// purple); near-black in the colour-blind theme, whose palette has no hue left that is distinct there.
fn arduino_colour() -> Color32 {
    if super::theme::current() == super::theme::Theme::ColourBlind {
        Color32::from_rgb(60, 60, 60)
    } else if pal().dark {
        Color32::from_rgb(240, 110, 180)
    } else {
        Color32::from_rgb(200, 30, 120)
    }
}

/// An Arduino block's pin as the board marks it: A0, D2, ~9.
fn arduino_pin(t: BType, pin: u8) -> String {
    match t {
        BType::AnalogIn => format!("A{pin}"),
        BType::Pwm => format!("~{pin}"),
        _ => format!("D{pin}"),
    }
}

/// What an Arduino block gives or takes, under its pin.
fn arduino_note(t: BType) -> &'static str {
    match t {
        BType::AnalogIn => "y = analogRead: 0 … 1023 for 0 … 5 V (volts = y·5/1023, a Gain of 5/1023). Read every sample time Ts \
                            (Model settings, with the port).",
        BType::DigitalIn => "y = digitalRead: 1 when the pin is HIGH, else 0. A push button needs a pull-down resistor (10 kΩ to GND). \
                             Read every sample time Ts (Model settings).",
        BType::DigitalOut => "HIGH (5 V) when u ≥ 0.5, else LOW. At most 20 mA per pin: an LED needs a resistor, a motor or relay a \
                              driver. Written every sample time Ts; off when the run ends.",
        BType::Pwm => "Duty = u rounded and limited to 0 … 255 (255: always on), about 490 Hz (980 Hz on 5 and 6). Drive a motor \
                       through a driver board (e.g. L298N), never straight from the pin. Off when the run ends.",
        BType::MotorDriver => "u = motor voltage [V], limited to ± the supply. For a driver with two inputs per motor (DRV8833, as on the \
                               MinSeg); 0 V brakes. The motor turns freely when the run ends.",
        BType::Imu => "An MPU6050 on SDA and SCL, ±2 g and ±500 °/s. Tilt from an acceleration a: θ ≈ a/9.81 (small angles, at rest). \
                       Read every sample time Ts (Model settings).",
        _ => "y = counts: 4 per encoder line with both channels on interrupt pins (2 and 3 on an Uno), else 2. Angle [rad] = \
              counts·2π/(4·lines per turn). It starts at 0 when the run starts.",
    }
}

/// The Subsystems' colour (purple; the Okabe–Ito reddish purple in the colour-blind theme).
fn elec_colour() -> Color32 {
    if super::theme::current() == super::theme::Theme::ColourBlind {
        Color32::from_rgb(213, 94, 0) // Okabe–Ito vermilion
    } else if pal().dark {
        Color32::from_rgb(238, 158, 64)
    } else {
        Color32::from_rgb(196, 106, 0)
    }
}

/// The Subsystems library's colour (purple).
fn sub_colour() -> Color32 {
    if super::theme::current() == super::theme::Theme::ColourBlind {
        Color32::from_rgb(204, 121, 167)
    } else if pal().dark {
        Color32::from_rgb(178, 132, 236)
    } else {
        Color32::from_rgb(128, 72, 190)
    }
}

/// A block's outline: a triangle for a Gain, a circle for a Sum (as Simulink), else a rounded box.
pub(super) fn draw_body(p: &egui::Painter, r: Rect, t: BType, flip: bool, z: f32, fill: Color32, st: Stroke) {
    match t {
        BType::Gain => {
            let (l, tip) = if flip { (r.right(), r.left()) } else { (r.left(), r.right()) };
            p.add(EShape::convex_polygon(vec![pos2(l, r.top()), pos2(tip, r.center().y), pos2(l, r.bottom())], fill, st));
        }
        BType::Sum => {
            p.circle(r.center(), r.width().min(r.height()) / 2.0, fill, st);
        }
        _ => {
            p.rect_filled(r, 5.0 * z, fill);
            p.rect_stroke(r, 5.0 * z, st, StrokeKind::Inside);
        }
    }
}

/// The picture inside a block.
pub(super) fn glyph(p: &egui::Painter, k: &BKind, r: Rect, z: f32, flip: bool) {
    let ink = pal().ink;
    let st = Stroke::new((1.6 * z).max(1.0), ink);
    let c = r.center();
    let fs = |s: f32| FontId::proportional(font_px((s * z).max(6.0)));
    let txt = |s: &str, size: f32| { p.text(c, Align2::CENTER_CENTER, s, fs(size), ink); };
    let w = r.width().min(r.height() * 1.6);
    match k {
        BKind::World => {
            let y = c.y + 2.0 * z;
            p.line_segment([pos2(c.x - w * 0.4, y), pos2(c.x + w * 0.4, y)], st);
            for i in 0..5 {
                let x = c.x - w * 0.36 + i as f32 * w * 0.18;
                p.line_segment([pos2(x, y), pos2(x - 6.0 * z, y + 7.0 * z)], Stroke::new(1.0, ink));
            }
            p.line_segment([pos2(c.x, y), pos2(c.x, y - 12.0 * z)], st);
        }
        BKind::Transform { t, angle, .. } => {
            // a little frame triad
            let o = pos2(c.x - 8.0 * z, c.y + 6.0 * z);
            p.line_segment([o, o + vec2(16.0 * z, 0.0)], Stroke::new(2.0 * z.max(0.6), pal().bad));
            p.line_segment([o, o + vec2(0.0, -16.0 * z)], Stroke::new(2.0 * z.max(0.6), pal().ok));
            p.line_segment([o, o + vec2(-8.0 * z, 8.0 * z)], Stroke::new(2.0 * z.max(0.6), pal().mj));
            let s = if *angle != 0.0 { format!("{}°", fmt_short(*angle)) } else {
                let m = t.iter().cloned().fold(0.0f64, |a, b| if b.abs() > a.abs() { b } else { a });
                format!("{} m", fmt_short(m))
            };
            // kept inside the glyph's rectangle (the Library's small icon cut into the label, audit 2026-12-11)
            p.with_clip_rect(r.intersect(p.clip_rect())).text(pos2(c.x + 12.0 * z, c.y - 6.0 * z), Align2::LEFT_CENTER, s, fs(9.0), pal().muted);
        }
        BKind::Solid { shape, color, .. } => {
            let col = Color32::from_rgb((color[0] * 255.0) as u8, (color[1] * 255.0) as u8, (color[2] * 255.0) as u8);
            let s = (r.height() * 0.8).min(22.0 * z.max(0.5) * 1.3);
            match shape {
                Shape::Box => { p.rect_filled(Rect::from_center_size(c, vec2(s * 1.2, s)), 2.0, col); }
                Shape::Sphere => { p.circle_filled(c, s * 0.5, col); }
                Shape::Cylinder => {
                    p.rect_filled(Rect::from_center_size(c, vec2(s * 0.7, s)), 0.0, col);
                    p.add(EShape::ellipse_filled(c - vec2(0.0, s * 0.5), vec2(s * 0.35, s * 0.12), blend(col, Color32::WHITE, 0.3)));
                }
                Shape::Capsule => { p.rect_filled(Rect::from_center_size(c, vec2(s * 0.6, s * 1.1)), s * 0.3, col); }
            }
        }
        BKind::Revolute(j) => {
            let rad = 9.0 * z.max(0.5);
            let pts: Vec<Pos2> = (0..=20).map(|i| {
                let a = -0.6 + i as f32 / 20.0 * 4.6;
                c + vec2(a.cos(), a.sin()) * rad
            }).collect();
            let (a, b) = (pts[18], pts[20]);
            p.add(EShape::line(pts, st));
            arrow_head(p, a, b, ink, 6.0 * z.max(0.5));
            p.circle_filled(c, 2.5 * z.max(0.5), ink);
            p.text(c + vec2(rad + 4.0 * z, -rad), Align2::LEFT_CENTER, j.axis.label(), fs(9.0), pal().muted);
        }
        BKind::Prismatic(j) => {
            let h = w * 0.35;
            p.line_segment([c - vec2(h, 0.0), c + vec2(h, 0.0)], st);
            arrow_head(p, c, c + vec2(h + 1.0, 0.0), ink, 6.0 * z.max(0.5));
            arrow_head(p, c, c - vec2(h + 1.0, 0.0), ink, 6.0 * z.max(0.5));
            p.text(c + vec2(0.0, -8.0 * z), Align2::CENTER_BOTTOM, j.axis.label(), fs(9.0), pal().muted);
        }
        BKind::Spherical { .. } => {
            p.circle_stroke(c, 8.0 * z.max(0.5), st);
            p.circle_filled(c, 4.0 * z.max(0.5), ink);
        }
        BKind::Free => txt("6-DOF", 11.0),
        BKind::Resistor { .. } => {
            // a zigzag between the terminals
            let h = w * 0.36;
            let a = 4.5 * z.max(0.5);
            let mut pts = vec![c - vec2(h, 0.0), c - vec2(h * 0.6, 0.0)];
            for i in 0..6 {
                pts.push(pos2(c.x - h * 0.6 + 1.2 * h * (i as f32 + 0.5) / 6.0, c.y + if i % 2 == 0 { -a } else { a }));
            }
            pts.push(c + vec2(h * 0.6, 0.0));
            pts.push(c + vec2(h, 0.0));
            p.add(EShape::line(pts, st));
        }
        BKind::Capacitor { .. } => {
            let (g, hh, h) = (3.0 * z.max(0.5), 8.0 * z.max(0.5), w * 0.36);
            p.line_segment([c - vec2(h, 0.0), c - vec2(g, 0.0)], st);
            p.line_segment([c + vec2(g, 0.0), c + vec2(h, 0.0)], st);
            let thick = Stroke::new((2.4 * z).max(1.4), ink);
            p.line_segment([pos2(c.x - g, c.y - hh), pos2(c.x - g, c.y + hh)], thick);
            p.line_segment([pos2(c.x + g, c.y - hh), pos2(c.x + g, c.y + hh)], thick);
        }
        BKind::Inductor { .. } => {
            // four loops
            let h = w * 0.36;
            let rr = h * 0.6 / 4.0;
            p.line_segment([c - vec2(h, 0.0), c - vec2(h * 0.6, 0.0)], st);
            p.line_segment([c + vec2(h * 0.6, 0.0), c + vec2(h, 0.0)], st);
            for i in 0..4 {
                let cx = c.x - h * 0.6 + rr * (2 * i + 1) as f32;
                let pts: Vec<Pos2> = (0..=12).map(|k| {
                    let a = std::f32::consts::PI * (1.0 - k as f32 / 12.0);
                    pos2(cx + rr * a.cos(), c.y - rr * a.sin())
                }).collect();
                p.add(EShape::line(pts, st));
            }
        }
        // Arduino: the pin, and what it carries
        BKind::ArduinoAnalogIn { pin } => txt(&format!("A{pin}\n0…1023"), 11.0),
        BKind::ArduinoDigitalIn { pin } => txt(&format!("D{pin}\n0 / 1"), 11.0),
        BKind::ArduinoDigitalOut { pin } => txt(&format!("D{pin}\nLOW/HIGH"), 11.0),
        BKind::ArduinoPwm { pin } => {
            p.text(c - vec2(0.0, 3.0 * z), Align2::CENTER_BOTTOM, format!("~{pin}"), fs(11.0), ink);
            // two pulses of a PWM wave
            let (h, v, y) = (w * 0.3, 4.0 * z.max(0.5), c.y + 8.0 * z);
            let xy = [(0.0, 1.0), (0.0, -1.0), (0.3, -1.0), (0.3, 1.0), (1.0, 1.0), (1.0, -1.0), (1.3, -1.0), (1.3, 1.0), (2.0, 1.0)];
            p.add(EShape::line(xy.iter().map(|(x, yy)| pos2(c.x + (x - 1.0) * h, y + yy * v)).collect(), Stroke::new(1.2, ink)));
        }
        BKind::ArduinoEncoder { pin_a, pin_b } => txt(&format!("Encoder\nD{pin_a} D{pin_b}"), 10.5),
        BKind::ArduinoMotor { pin_a, pin_b, .. } => txt(&format!("Motor [V]\n~{pin_a} ~{pin_b}"), 10.5),
        BKind::ArduinoImu { signal } => txt(&format!("{} {}\n{}", if signal.is_gyro() { "Gyro" } else { "Accel" },
                                                     ["x", "y", "z"][*signal as usize % 3], signal.unit()), 10.5),
        BKind::VoltageSource { .. } | BKind::CurrentSource { .. } | BKind::VoltageSensor | BKind::CurrentSensor | BKind::EmConverter { .. } => {
            let rad = 9.0 * z.max(0.5);
            p.circle_stroke(c, rad, st);
            // a constant source shows its value beside the symbol, as Simulink's Constant
            if let Some(v) = k.fixed_source() {
                let u = if matches!(k, BKind::VoltageSource { .. }) { "V" } else { "A" };
                p.text(c + vec2(rad + 3.0 * z, 0.0), Align2::LEFT_CENTER, format!("{} {u}", fmt_short(v)), fs(9.0), ink);
            }
            match k {
                BKind::VoltageSource { .. } => {
                    p.text(c - vec2(0.0, rad * 0.4), Align2::CENTER_CENTER, "+", fs(9.0), ink);
                    p.text(c + vec2(0.0, rad * 0.45), Align2::CENTER_CENTER, "−", fs(9.0), ink);
                }
                // the current's direction: from p (top) through the source to n
                BKind::CurrentSource { .. } => {
                    p.line_segment([c - vec2(0.0, rad * 0.6), c + vec2(0.0, rad * 0.3)], st);
                    arrow_head(p, c - vec2(0.0, rad * 0.6), c + vec2(0.0, rad * 0.65), ink, 5.0 * z.max(0.5));
                }
                BKind::VoltageSensor => { p.text(c, Align2::CENTER_CENTER, "V", fs(10.0), ink); }
                BKind::CurrentSensor => { p.text(c, Align2::CENTER_CENTER, "A", fs(10.0), ink); }
                _ => { p.text(c, Align2::CENTER_CENTER, "M", fs(10.0), ink); }
            }
        }
        BKind::ElecRef => {
            let y = c.y - 2.0 * z;
            p.line_segment([pos2(c.x, y - 8.0 * z), pos2(c.x, y)], st);
            for (i, half) in [9.0f32, 6.0, 3.0].iter().enumerate() {
                let yy = y + i as f32 * 3.5 * z;
                p.line_segment([pos2(c.x - half * z, yy), pos2(c.x + half * z, yy)], st);
            }
        }
        BKind::SpringDamper { .. } => {
            let h = w * 0.4;
            let n = 8;
            let mut pts = vec![c - vec2(h, 0.0)];
            for i in 0..n {
                let x = c.x - h * 0.7 + 1.4 * h * (i as f32 + 0.5) / n as f32;
                pts.push(pos2(x, c.y + if i % 2 == 0 { -5.0 } else { 5.0 } * z.max(0.5)));
            }
            pts.push(c + vec2(h, 0.0));
            p.add(EShape::line(pts, Stroke::new((1.6 * z).max(1.0), pal().spring)));
        }
        BKind::Force { dir, body, torque } => {
            let dir = if *body { format!("{} body", dir.label()) } else { dir.label().to_string() };
            if *torque {
                // a curled arrow: a moment about the axis
                let r = (w * 0.22).min(14.0 * z.max(0.5));
                let pts: Vec<Pos2> = (0..=16).map(|i| {
                    let a = -2.4 + 4.3 * i as f32 / 16.0;
                    c + vec2(0.0, 3.0 * z) + vec2(a.cos() * r, a.sin() * r * 0.6)
                }).collect();
                let (a, b) = (pts[14], pts[16]);
                p.add(EShape::line(pts, Stroke::new(2.2 * z.max(0.5), pal().force)));
                arrow_head(p, a, b, pal().force, 7.0 * z.max(0.5));
            } else {
                p.line_segment([c - vec2(w * 0.3, 0.0), c + vec2(w * 0.3, 0.0)], Stroke::new(2.4 * z.max(0.5), pal().force));
                arrow_head(p, c, c + vec2(w * 0.35, 0.0), pal().force, 8.0 * z.max(0.5));
            }
            p.text(c + vec2(0.0, -6.0 * z), Align2::CENTER_BOTTOM, dir, fs(9.0), pal().muted);
        }
        BKind::Sensor { rotation } => txt(if *rotation { "x y z φθψ" } else { "x y z" }, 11.0),
        BKind::Constant { v } => txt(&fmt_short(*v), 13.0),
        BKind::Step { .. } => {
            let (h, v) = (w * 0.35, 8.0 * z.max(0.5));
            p.add(EShape::line(vec![c + vec2(-h, v), c + vec2(0.0, v), c + vec2(0.0, -v), c + vec2(h, -v)], st));
        }
        BKind::Sine { .. } => {
            let h = w * 0.38;
            let pts: Vec<Pos2> = (0..=24).map(|i| {
                let x = -1.0 + 2.0 * i as f32 / 24.0;
                c + vec2(x * h, -(x * std::f32::consts::PI).sin() * 8.0 * z.max(0.5))
            }).collect();
            p.add(EShape::line(pts, st));
        }
        BKind::Ramp { .. } => {
            let (h, v) = (w * 0.35, 8.0 * z.max(0.5));
            p.add(EShape::line(vec![c + vec2(-h, v), c + vec2(-h * 0.3, v), c + vec2(h, -v)], st));
        }
        BKind::SigGen { wave, .. } => {
            // two periods of its wave
            let (h, v) = (w * 0.38, 7.0 * z.max(0.5));
            let xy: Vec<(f32, f32)> = match wave {
                // vertical edges, as MATLAB's square: +1 over the first half period
                scape::Wave::Square => vec![(0.0, 1.0), (0.5, 1.0), (0.5, -1.0), (1.0, -1.0), (1.0, 1.0), (1.5, 1.0), (1.5, -1.0), (2.0, -1.0)],
                scape::Wave::Sawtooth => vec![(0.0, -1.0), (1.0, 1.0), (1.0, -1.0), (2.0, 1.0)],
                scape::Wave::Triangle => vec![(0.0, -1.0), (0.5, 1.0), (1.0, -1.0), (1.5, 1.0), (2.0, -1.0)],
                scape::Wave::Sine => (0..=48).map(|i| (i as f32 / 24.0, (std::f32::consts::PI * i as f32 / 12.0).sin())).collect(),
            };
            p.add(EShape::line(xy.iter().map(|(x, y)| c + vec2((x - 1.0) * h, -y * v)).collect(), st));
        }
        BKind::Gain { k } => {
            // the block is the triangle (draw_body): its value inside, as Simulink (K when too long;
            // then "K = value" is under the name)
            let f = if flip { -1.0 } else { 1.0 };
            let v = fmt_short(*k);
            let s = if v.chars().count() > 5 { "K".to_string() } else { v };
            p.text(c + vec2(-r.width() * 0.14 * f, 0.0), Align2::CENTER_CENTER, s, fs(12.0), ink);
        }
        BKind::Sum { .. } => {
            // the block is the circle (draw_body); the signs sit next to the inputs; Σ only when
            // there is room
            if r.width().min(r.height()) >= 30.0 * z.max(0.5) {
                p.text(c, Align2::CENTER_CENTER, "Σ", fs(13.0), pal().muted);
            }
        }
        BKind::Pid { .. } => txt("PID", 13.0),
        BKind::Integrator { .. } => txt("1/s", 13.0),
        BKind::TransferFcn { num, den } => {
            let poly = |v: &[f64]| -> String {
                let n = v.len();
                let terms: Vec<String> = v.iter().enumerate().filter(|(_, x)| **x != 0.0).map(|(i, x)| {
                    let pw = n - 1 - i;
                    let co = if (*x == 1.0) && pw > 0 { String::new() } else { fmt_short(*x) };
                    match pw { 0 => fmt_short(*x), 1 => format!("{co}s"), _ => format!("{co}s{}", sup(pw)) }
                }).collect();
                terms.join("+").replace("+-", "−")
            };
            let (a, b) = (poly(num), poly(den));
            let lw = r.width() * 0.8;
            p.text(c - vec2(0.0, 2.0 * z), Align2::CENTER_BOTTOM, a, fs(9.5), ink);
            p.line_segment([c - vec2(lw / 2.0, 0.0), c + vec2(lw / 2.0, 0.0)], Stroke::new(1.0, ink));
            p.text(c + vec2(0.0, 2.0 * z), Align2::CENTER_TOP, b, fs(9.5), ink);
        }
        BKind::Relay { .. } => {
            // hysteresis loop
            let (h, v, g) = (w * 0.34, 7.0 * z.max(0.5), 5.0 * z.max(0.5));
            p.add(EShape::line(vec![c + vec2(-h, v), c + vec2(g, v), c + vec2(g, -v), c + vec2(h, -v)], st));
            p.add(EShape::line(vec![c + vec2(h * 0.6, -v), c + vec2(-g, -v), c + vec2(-g, v)], Stroke::new(1.0, ink)));
        }
        BKind::LeadLag { k, z: zz, p: pp } => {
            let a = format!("s/{}+1", fmt_short(*zz));
            let b = format!("s/{}+1", fmt_short(*pp));
            let lw = r.width() * 0.62;
            let cx = c.x + r.width() * 0.08;
            p.text(pos2(c.x - r.width() * 0.33, c.y), Align2::CENTER_CENTER, fmt_short(*k), fs(9.5), ink);
            p.text(pos2(cx, c.y - 2.0 * z), Align2::CENTER_BOTTOM, a, fs(9.0), ink);
            p.line_segment([pos2(cx - lw / 2.0, c.y), pos2(cx + lw / 2.0, c.y)], Stroke::new(1.0, ink));
            p.text(pos2(cx, c.y + 2.0 * z), Align2::CENTER_TOP, b, fs(9.0), ink);
        }
        BKind::StateFeedback { .. } => txt("−K·x", 13.0),
        BKind::StateMpc(m) => {
            txt(if m.tube { "MPC\ntube" } else { "MPC\nx" }, 11.0);
        }
        BKind::Mpc(_) => {
            txt("MPC", 13.0);
            // a little prediction horizon under the text
            let y = c.y + 10.0 * z;
            for i in 0..6 {
                let x = c.x - 12.0 * z + i as f32 * 5.0 * z;
                p.line_segment([pos2(x, y), pos2(x, y - (2.0 + i as f32) * z * 0.6)], Stroke::new(1.0, pal().mj));
            }
        }
        BKind::Saturation { .. } => {
            let (h, v) = (w * 0.35, 7.0 * z.max(0.5));
            p.add(EShape::line(vec![c + vec2(-h, v), c + vec2(-h * 0.4, v), c + vec2(h * 0.4, -v), c + vec2(h, -v)], st));
        }
        BKind::Subsystem { mask: Some(m), .. } => {
            // a masked subsystem: its icon text, shrunk to fit the block
            let text = m.icon_text();
            let lines: Vec<&str> = text.lines().filter(|l| !l.trim().is_empty()).take(6).collect();
            if lines.is_empty() {
                txt("🎭", 14.0);
            } else {
                let longest = lines.iter().map(|l| l.chars().count()).max().unwrap_or(1).max(1) as f32;
                let size = (r.width() / (longest * 0.55)).min(r.height() / (lines.len() as f32 * 1.25)).min(13.0 * z).max(6.0);
                let n = lines.len() as f32;
                for (i, l) in lines.iter().enumerate() {
                    let y = c.y + (i as f32 - (n - 1.0) / 2.0) * size * 1.2;
                    p.text(pos2(c.x, y), Align2::CENTER_CENTER, *l, FontId::proportional(font_px(size)), ink);
                }
            }
        }
        BKind::Subsystem { .. } => {
            // three little blocks wired in a row
            // (small, between the port names)
            let (gap, bw, bh) = (9.0 * z, 5.0 * z, 6.0 * z);
            for k in 0..3 {
                let x = c.x + (k as f32 - 1.0) * gap;
                let q = Rect::from_center_size(pos2(x, c.y), vec2(bw, bh));
                p.rect_stroke(q, 1.0, Stroke::new(1.0, ink), StrokeKind::Inside);
                if k < 2 {
                    p.line_segment([pos2(q.right(), c.y), pos2(x + gap - bw / 2.0, c.y)], Stroke::new(1.0, ink));
                }
            }
        }
        BKind::Inport | BKind::Outport => {
            let q = Rect::from_center_size(c, vec2(r.width() * 0.8, (r.height() * 0.9).min(20.0 * z.max(0.5))));
            p.rect_stroke(q, q.height() / 2.0, st, StrokeKind::Inside);
            txt(if matches!(k, BKind::Inport) { "in" } else { "out" }, 11.0);
        }
        BKind::ConnPort { .. } => {
            let q = Rect::from_center_size(c, vec2(r.width() * 0.8, (r.height() * 0.9).min(20.0 * z.max(0.5))));
            p.rect_stroke(q, 2.0, Stroke::new((1.6 * z).max(1.0), pal().mj), StrokeKind::Inside);
            p.text(c, Align2::CENTER_CENTER, "conn", fs(10.0), pal().mj);
        }
        BKind::JuliaFcn { .. } => {
            // f(u) under the three Julia dots
            for (i, col) in [Color32::from_rgb(203, 60, 51), Color32::from_rgb(56, 152, 38), Color32::from_rgb(149, 88, 178)].iter().enumerate() {
                let x = c.x + (i as f32 - 1.0) * 7.0 * z;
                p.circle_filled(pos2(x, c.y - (8.0 - if i == 1 { 4.0 } else { 0.0 }) * z), 3.0 * z.max(0.5), *col);
            }
            p.text(c + vec2(0.0, 6.0 * z), Align2::CENTER_CENTER, "f(u)", fs(12.0), ink);
        }
        BKind::Display { .. } => display_box(p, Rect::from_center_size(r.center(), vec2(r.width().min(r.height() * 2.4) * 0.9, r.height() * 0.8)), z, "0", 1),
        BKind::StopSim { limit } => {
            // a stop sign, and what trips it
            let rad = 7.0 * z.max(0.5);
            let o = c - vec2(0.0, 5.0 * z);
            let pts: Vec<Pos2> = (0..8).map(|i| {
                let a = (22.5 + 45.0 * i as f32).to_radians();
                o + vec2(a.cos(), a.sin()) * rad
            }).collect();
            p.add(EShape::convex_polygon(pts, pal().bad, Stroke::new(1.0, ink)));
            p.rect_filled(Rect::from_center_size(o, vec2(rad * 0.8, rad * 0.8)), 0.0, pal().canvas);
            let t = if *limit == 0.0 { "u ≠ 0".to_string() } else { format!("|u| > {}", fmt_short(*limit)) };
            p.text(c + vec2(0.0, 9.0 * z), Align2::CENTER_CENTER, t, fs(9.0), ink);
        }
        BKind::ToFile { file } => {
            // a page with a folded corner, and the file's name
            let (pw, ph) = (9.0 * z.max(0.5), 12.0 * z.max(0.5));
            let o = pos2(c.x - pw / 2.0, c.y - ph - 1.0 * z);
            let fold = 3.5 * z.max(0.5);
            let page = vec![o, pos2(o.x + pw - fold, o.y), pos2(o.x + pw, o.y + fold), pos2(o.x + pw, o.y + ph), pos2(o.x, o.y + ph), o];
            p.add(EShape::line(page, Stroke::new(1.2, ink)));
            let name = std::path::Path::new(file.trim()).file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
            let name = if name.chars().count() > 13 { format!("{}…", name.chars().take(12).collect::<String>()) } else { name };
            p.text(c + vec2(0.0, 6.0 * z), Align2::CENTER_CENTER, name, fs(9.0), ink);
        }
        BKind::ToWorkspace { var } => {
            let v = if var.chars().count() > 14 { format!("{}…", var.chars().take(13).collect::<String>()) } else { var.clone() };
            p.text(c - vec2(0.0, 3.0 * z), Align2::CENTER_CENTER, v, fs(12.0), ink);
            p.text(c + vec2(0.0, 9.0 * z), Align2::CENTER_CENTER, "→ Julia", fs(8.5), pal().muted);
        }
        BKind::Scope { .. } => {
            let s = Rect::from_center_size(c, vec2(w * 0.7, (r.height() * 0.8).min(22.0 * z.max(0.5))));
            p.rect_filled(s, 2.0, pal().overlay);
            p.rect_stroke(s, 2.0, st, StrokeKind::Inside);
            let pts: Vec<Pos2> = (0..=16).map(|i| {
                let x = i as f32 / 16.0;
                pos2(s.left() + 3.0 + x * (s.width() - 6.0), s.center().y - (x * 9.0).sin() * s.height() * 0.3)
            }).collect();
            p.add(EShape::line(pts, Stroke::new(1.2, pal().mj)));
        }
    }
}

/// A Display block's face: its value in a framed box (as Simulink's Display). The number is as large
/// as the box allows, with room for at least `room` characters.
fn display_box(p: &egui::Painter, b: Rect, z: f32, text: &str, room: usize) {
    p.rect_filled(b, 2.0, pal().overlay);
    p.rect_stroke(b, 2.0, Stroke::new((1.0 * z).max(1.0), pal().ink), StrokeKind::Inside);
    let size = font_px(b.height() * 0.68);
    let n = text.chars().count().max(1);
    let w = p.layout_no_wrap(text.to_string(), FontId::monospace(size), pal().ink).size().x * n.max(room) as f32 / n as f32;
    let scale = ((b.width() - 8.0 * z.max(0.5)) / w.max(1.0)).clamp(0.05, 1.0);
    // centred on the digits themselves: the font's line has more room below them than above
    let g = p.layout_no_wrap(text.to_string(), FontId::monospace(font_px((size * scale).max(4.0))), pal().ink);
    let at = b.center() - vec2(g.size().x / 2.0, g.mesh_bounds.center().y);
    p.galley(at, g, pal().ink);
}

fn sup(n: usize) -> String {
    const S: [char; 10] = ['⁰', '¹', '²', '³', '⁴', '⁵', '⁶', '⁷', '⁸', '⁹'];
    n.to_string().chars().map(|c| S[c.to_digit(10).unwrap() as usize]).collect()
}

/// A model name from an example's title: "Gantry crane (trolley …)" → "gantry_crane".
fn example_name(title: &str) -> String {
    let head = title.split('(').next().unwrap_or(title).trim().to_lowercase();
    let n: String = head.chars().map(|c| if c.is_ascii_alphanumeric() { c } else { '_' }).collect();
    // whole words, at most 24 characters (the longest valid model name)
    let mut out = String::new();
    for p in n.split('_').filter(|p| !p.is_empty()) {
        let next = if out.is_empty() { p.to_string() } else { format!("{out}_{p}") };
        if next.len() > 24 {
            break;
        }
        out = next;
    }
    if out.chars().next().is_some_and(|c| c.is_ascii_alphabetic()) { out } else { format!("m_{out}").chars().take(24).collect() }
}

#[cfg(test)]
mod saved_work_tests;

#[cfg(test)]
mod display_tests;

#[cfg(test)]
mod tests {
    /// Every section of the start page's models is listed in its window (the circuits once were not).
    #[test]
    fn every_gallery_section_is_shown() {
        for (sec, name, _) in crate::scape::gallery() {
            assert!(sec == "Templates" || super::GALLERY_SECTIONS.iter().any(|s| s.0 == sec), "{sec} ({name}) has no section");
        }
    }

    use super::*;

    /// An expression is stored under the name of its field in `mask_fields`, where a changed model parameter
    /// finds it (the frequency of a Sine and the limits of a PID did not follow theirs).
    #[test]
    fn every_number_of_the_panel_follows_its_expression() {
        let known: std::collections::HashSet<String> = scape::LIBRARY.iter().flat_map(|g| g.1.iter())
            .map(|t| t.default_kind()).map(|mut k| {
                // the fields shown only when they are on
                match &mut k {
                    BKind::Solid { inertia, .. } => *inertia = scape::Inertia::Custom([1.0; 3]),
                    BKind::Revolute(j) | BKind::Prismatic(j) => (j.limited, j.actuated, j.force_limit) = (true, true, Some(1.0)),
                    _ => (),
                }
                k
            }).flat_map(|k| scape::mask_fields(&k)).map(|f| f.label.to_string()).collect();
        let src = include_str!("tab_scape.rs");
        let a = src.find("let r = expr_drag(ui, v, speed, unit, scape::expr_key(label)").unwrap();
        let src = &src[a..a + src[a..].find("\n    fn ").unwrap()];
        let labels: Vec<&str> = src.split("n(ui, \"").skip(1).map(|s| &s[..s.find('"').unwrap()]).collect();
        assert!(labels.len() > 60, "{labels:?}");
        let lost: Vec<&&str> = labels.iter().filter(|l| !known.contains(scape::expr_key(l))).collect();
        assert!(lost.is_empty(), "{lost:?}\nknown: {known:?}");
    }

    /// A rename, Group and Ungroup keep the Edit plot settings with their Scope and signal.
    #[test]
    fn plot_settings_follow_their_scope() {
        let mut t = ScapeTab::new();
        let mut d = Diagram::default();
        let s = d.add_named("Sine1", BKind::Constant { v: 1.0 }, [0.0, 0.0]);
        let g = d.add_named("Twice", BKind::Gain { k: 2.0 }, [100.0, 0.0]);
        let sc = d.add_named("Scope", BKind::Scope { n: 1 }, [200.0, 0.0]);
        d.connect(PortRef::new(s, "y"), PortRef::new(g, "u")).unwrap();
        d.connect(PortRef::new(g, "y"), PortRef::new(sc, "in1")).unwrap();
        let name = |t: &ScapeTab| { let v: Vec<_> = t.diagram.plot_names().into_values().collect(); assert_eq!(v.len(), 1); v[0].clone() };
        t.diagram = d;
        let n0 = name(&t);
        let mut st = scape::ScopeStyle { title: "My plot".into(), ..Default::default() };
        st.traces.insert(n0.signals[0].1.clone(), Default::default());
        t.diagram.scope_styles.insert(n0.scope.clone(), st);
        let check = |t: &ScapeTab, what: &str| {
            let (n, all) = (name(t), &t.diagram.scope_styles);
            assert!(all.len() == 1 && all.get(&n.scope).is_some_and(|s| s.title == "My plot" && s.traces.contains_key(&n.signals[0].1)), "{what}: {n:?} {all:?}");
        };
        let p = t.styled_plots();
        t.diagram.block_mut(g).unwrap().name = "Double".into();
        t.diagram.block_mut(sc).unwrap().name = "Speed".into();
        t.carry_plots(p, |p| p.to_vec());
        assert_eq!(name(&t).scope, "Speed");
        check(&t, "renamed");
        t.multi = vec![g, sc];
        t.group_selected();
        assert!(t.diagram.has_subsystems());
        check(&t, "grouped");
        let sub = t.diagram.blocks.iter().find(|b| matches!(b.kind, BKind::Subsystem { .. })).unwrap().id;
        t.sel = Some(Sel::Block(sub));
        t.ungroup_selected();
        assert!(!t.diagram.has_subsystems());
        check(&t, "ungrouped");
    }

    /// A run in Julia (a model with a Julia Function block) fills the Displays while it runs and writes
    /// the To File blocks once when it ends.
    #[test]
    fn a_julia_run_feeds_the_sinks() {
        use crate::link::LinkCmd;
        let dir = std::env::temp_dir().join(format!("kinetuslab_julia_sinks_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("y.csv");
        let mut t = ScapeTab::new();
        let mut d = Diagram::default();
        let g = d.add_named("Half", BKind::Gain { k: 0.5 }, [0.0, 0.0]);
        let show = d.add_named("Show", BKind::Display { digits: 4 }, [100.0, 0.0]);
        let save = d.add_named("Save", BKind::ToFile { file: file.display().to_string() }, [100.0, 100.0]);
        for b in [show, save] {
            d.wires.push(scape::Wire::new(PortRef::new(g, "y"), PortRef::new(b, "u")));
        }
        t.diagram = d;
        t.on_julia(&LinkCmd::LiveBegin { y: vec![], u: vec![], p: vec!["other".into(), "Half".into()], yu: vec![], uu: vec![] });
        t.on_julia(&LinkCmd::Live { t: vec![0.0, 0.5], y: vec![], u: vec![], p: vec![9.0, 1.0, 9.0, 2.0] });
        t.on_julia(&LinkCmd::Live { t: vec![1.0], y: vec![], u: vec![], p: vec![9.0, 3.0] });
        let sinks = &t.out.as_ref().unwrap().sinks;
        assert_eq!(sinks.len(), 2);
        assert!(sinks.iter().all(|s| s.values == [1.0, 2.0, 3.0]), "{sinks:?}");
        assert!(!file.exists(), "not before the run ends");
        t.finish_julia_sinks();
        let csv = std::fs::read_to_string(&file).unwrap();
        assert_eq!(csv.lines().count(), 4, "{csv}");
        assert!(t.msg.as_ref().is_some_and(|m| m.0 && m.1.starts_with("Julia's run: ")), "{:?}", t.msg);
        // another plot from Julia does not write it again
        std::fs::remove_file(&file).unwrap();
        t.finish_julia_sinks();
        assert!(!file.exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// ▶ Run during an Arduino run cancels it and keeps the finished run before it, not the cancelled one.
    #[test]
    fn running_again_keeps_the_finished_run() {
        let mut t = ScapeTab::new();
        t.diagram = Diagram { stop_time: 0.01, ..Default::default() };
        t.keep_runs = true;
        let run = |end: f64| scape::SimOut { t: vec![0.0, end], ..Default::default() };
        let (_tx, rx) = mpsc::channel();
        let cancel = Arc::new(AtomicBool::new(false));
        t.job = Some(Job { cancel: cancel.clone(), progress: Arc::new(AtomicU32::new(0)), rx, t0: Instant::now(), name: "m".into(),
                           ran: Diagram::default(), live: Some(Arc::new(std::sync::Mutex::new(scape::Live::default()))),
                           live_names: HashMap::new(), live_paths: HashMap::new() });
        t.hw_live = true;
        t.hw_prev = Some(run(5.0));
        t.out = Some(run(0.7));
        t.run(&egui::Context::default());
        assert!(cancel.load(Ordering::Relaxed) && !t.hw_live);
        assert_eq!(t.out.as_ref().map(|o| o.t[1]), Some(5.0));
    }

    fn names(t: &ScapeTab) -> Vec<String> {
        t.diagram.blocks.iter().map(|b| b.name.clone()).collect()
    }

    /// One frame of egui with these input events and modifiers, giving `f` a Ui.
    fn frame(ctx: &egui::Context, events: Vec<egui::Event>, modifiers: egui::Modifiers, mut f: impl FnMut(&mut Ui)) {
        let raw = egui::RawInput { events, modifiers, ..Default::default() };
        let _ = ctx.run_ui(raw, |ui| f(ui));
    }

    fn key(k: egui::Key, pressed: bool, modifiers: egui::Modifiers) -> egui::Event {
        egui::Event::Key { key: k, physical_key: None, pressed, repeat: false, modifiers }
    }

    /// Quick insert (user, 2026-12-14): typing a name, a word of it or a MATLAB name finds the block first.
    #[test]
    fn quick_insert_finds_blocks_by_name() {
        let first = |q: &str| quick_matches(q).first().copied();
        assert_eq!(first("ga"), Some(BType::Gain));
        assert_eq!(first("GAIN"), Some(BType::Gain));
        assert_eq!(first("tf"), Some(BType::TransferFcn), "MATLAB's name");
        assert_eq!(first("transfer"), Some(BType::TransferFcn));
        assert_eq!(first("pid"), Some(BType::Pid));
        assert_eq!(first("sc"), Some(BType::Scope));
        assert_eq!(first("prism"), Some(BType::Prismatic));
        assert_eq!(first("joint"), Some(BType::Revolute), "a word of the name");
        assert_eq!(first("slider"), Some(BType::Prismatic), "an alias");
        assert!(quick_matches("zzqq").is_empty());
        let all = quick_matches("");
        assert!(all.len() >= 30 && all.contains(&BType::Scope) && all.contains(&BType::Inport));
        assert_eq!(all.iter().filter(|t| **t == BType::Force).count(), 1, "each block once");
    }

    /// Simulink's view keys (user note 2026-12-14): Space alone fits on release, Space+F fits the
    /// selection instead, Ctrl+0 is 100 %, Ctrl − zooms out.
    #[test]
    fn simulink_view_keys() {
        use egui::{Key, Modifiers as Md};
        let ctx = egui::Context::default();
        let mut t = ScapeTab::new();
        let mut fit = false;
        frame(&ctx, vec![key(Key::Space, true, Md::NONE)], Md::NONE, |ui| fit |= t.view_keys(ui));
        assert!(t.space_held && !fit, "pressing Space does not fit yet");
        frame(&ctx, vec![key(Key::Space, false, Md::NONE)], Md::NONE, |ui| fit |= t.view_keys(ui));
        assert!(fit && !t.space_held, "releasing Space alone fits the diagram");

        fit = false;
        frame(&ctx, vec![key(Key::Space, true, Md::NONE)], Md::NONE, |ui| fit |= t.view_keys(ui));
        frame(&ctx, vec![key(Key::F, true, Md::NONE)], Md::NONE, |ui| fit |= t.view_keys(ui));
        frame(&ctx, vec![key(Key::Space, false, Md::NONE)], Md::NONE, |ui| fit |= t.view_keys(ui));
        assert!(!fit && t.fit_sel_pending, "Space+F fits the selection, not the diagram");

        frame(&ctx, vec![key(Key::Num0, true, Md::COMMAND)], Md::COMMAND, |ui| { t.view_keys(ui); });
        assert_eq!(t.key_zoom.take(), Some(0.0), "Ctrl+0 is 100 %");
        frame(&ctx, vec![key(Key::Minus, true, Md::COMMAND)], Md::COMMAND, |ui| { t.view_keys(ui); });
        assert_eq!(t.key_zoom.take(), Some(0.8), "Ctrl − zooms out");
        frame(&ctx, vec![key(Key::Num1, true, Md::ALT)], Md::ALT, |ui| { t.view_keys(ui); });
        assert_eq!(t.key_zoom.take(), Some(0.0), "Alt+1 is 100 %");
    }

    /// The wheel zooms about the pointer; Shift+wheel pans sideways and keeps the zoom.
    #[test]
    fn wheel_zooms_and_shift_wheel_pans() {
        let ctx = egui::Context::default();
        let mut t = ScapeTab::new();
        let r = Rect::from_min_size(pos2(0.0, 0.0), vec2(900.0, 600.0));
        let p = pos2(300.0, 200.0);
        let wheel = |d: f32, m: egui::Modifiers| egui::Event::MouseWheel { unit: egui::MouseWheelUnit::Point, delta: vec2(0.0, d), modifiers: m, phase: egui::TouchPhase::Move };
        // smooth scrolling spreads a wheel step over frames: run a few
        let z0 = t.zoom;
        let under = t.to_canvas(r, p);
        for k in 0..30 {
            let ev = if k == 0 { vec![wheel(120.0, egui::Modifiers::NONE)] } else { vec![] };
            frame(&ctx, ev, egui::Modifiers::NONE, |ui| t.wheel(ui, r, p));
        }
        assert!(t.zoom > z0 * 1.05, "wheel up zooms in ({z0} → {})", t.zoom);
        assert!((t.to_canvas(r, p) - under).length() < 0.5, "about the pointer");
        let (z1, pan1) = (t.zoom, t.pan);
        for k in 0..30 {
            let ev = if k == 0 { vec![wheel(120.0, egui::Modifiers::SHIFT)] } else { vec![] };
            frame(&ctx, ev, egui::Modifiers::SHIFT, |ui| t.wheel(ui, r, p));
        }
        assert!((t.zoom - z1).abs() < 1e-6, "Shift+wheel keeps the zoom");
        assert!((t.pan.x - pan1.x).abs() > 10.0 && (t.pan.y - pan1.y).abs() < 1e-3, "Shift+wheel pans sideways");
    }

    /// Blocks copied in one KinetusLab window paste in another, with their parameters and sizes; a
    /// parameter of the same name keeps its value there and is reported.
    #[test]
    fn blocks_copied_in_one_window_paste_in_another() {
        let f = std::env::temp_dir().join(format!("kl_clip_{}.kinetus", std::process::id()));
        let _ = std::fs::remove_file(&f);
        let r = Rect::from_min_size(pos2(0.0, 0.0), vec2(900.0, 600.0));
        let mk = || {
            let mut t = ScapeTab::new();
            t.clip_file = Some(f.clone());
            t.insert_chain(r, &[BType::Step, BType::Gain]);
            let (s, g) = (t.diagram.blocks[0].id, t.diagram.blocks[1].id);
            t.diagram.connect(PortRef::new(s, "y"), PortRef::new(g, "u")).unwrap();
            t
        };
        let (mut a, mut b) = (mk(), mk());
        assert!(!b.can_paste());
        a.name = "old".into();
        let g = a.diagram.blocks[1].id;
        let bm = a.diagram.block_mut(g).unwrap();
        bm.exprs.insert("Gain k".into(), "2*K1".into());
        bm.size = Some([150.0, 90.0]);
        a.diagram.params.push(scape::MaskParam { name: "K1".into(), value: 3.0, ..Default::default() });
        a.multi = a.diagram.blocks.iter().map(|b| b.id).collect();
        assert_eq!(a.copy_selected(), 2);
        assert!(b.can_paste());
        let n = b.diagram.blocks.len();
        let said = b.paste().unwrap();
        assert!(said.contains("Pasted 2 blocks from 'old'") && said.contains("added model parameter K1"), "{said}");
        assert_eq!((b.diagram.blocks.len(), b.diagram.wires.len()), (n + 2, 2));
        let p = b.diagram.blocks.last().unwrap();
        assert_eq!(p.size, Some([150.0, 90.0]));
        assert!(matches!(p.kind, scape::BKind::Gain { k, .. } if k == 6.0), "{:?}", p.kind);
        // not on top of the blocks that were there
        assert!(p.pos[1] > b.diagram.blocks[0].pos[1] + 50.0);
        // the other way: a newer copy wins, and a parameter with another value is kept and reported
        b.diagram.params[0].value = 5.0;
        b.diagram.apply_params();
        b.multi = b.selected_ids();
        assert_eq!(b.copy_selected(), 2);
        let said = a.paste().unwrap();
        assert!(said.contains("K1 = 3 (it was 5)"), "{said}");
        assert_eq!(a.diagram.params.len(), 1);
        let _ = std::fs::remove_file(&f);
    }

    /// Ctrl+drag / right-drag on a block (Simulink): a copy on top of it, selected, which the drag moves.
    #[test]
    fn copy_drag_makes_a_selected_copy() {
        let mut t = ScapeTab::new();
        let r = Rect::from_min_size(pos2(0.0, 0.0), vec2(900.0, 600.0));
        t.insert_chain(r, &[BType::Step, BType::Gain]);
        let gain = t.diagram.blocks[1].id;
        let at = t.to_screen(r, t.diagram.blocks[1].pos) + vec2(5.0, 5.0);
        let d = t.start_copy_drag(r, at, gain).expect("a copy");
        assert_eq!(t.diagram.blocks.len(), 3);
        let Drag::Move { id, start, .. } = d else { panic!("the drag moves the copy") };
        assert_ne!(id, gain);
        assert!(t.sel == Some(Sel::Block(id)), "the copy is selected");
        assert_eq!(start, t.diagram.blocks[1].pos, "the copy starts on the original");
    }

    /// WP58: changed work is asked about (Save / Don't save / Cancel) before anything replaces it.
    #[test]
    fn unsaved_work_is_asked_about() {
        let mut t = ScapeTab::new();
        t.load_example(0);
        // the end of the loading frame takes the clean copy
        t.clean_pending = false;
        t.clean = Some((t.name.clone(), t.diagram.clone()));
        assert!(!t.modified(), "as opened");
        t.diagram.stop_time += 1.0;
        assert!(t.modified(), "a value changed");
        let name = t.name.clone();
        t.load_lab(0);
        assert!(matches!(t.ask, Some(Pending::Lab(0))), "the Save question comes first");
        assert_eq!(t.name, name, "nothing replaced yet");
        assert!(t.guard_quit(), "a quit asks too");
        // Don't save: the lab opens
        t.ask = None;
        t.ask_bypass = true;
        t.load_lab(0);
        assert_ne!(t.name, name);
        // a save makes it clean
        t.clean = Some((t.name.clone(), t.diagram.clone()));
        t.diagram.stop_time += 1.0;
        let dir = std::env::temp_dir().join(format!("kl_ask_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("x.kinetus");
        t.save_to(&p);
        assert!(!t.modified(), "saved");
        let _ = std::fs::remove_file(&p);
        let _ = std::fs::remove_dir(&dir);
    }

    /// Examples and labs open read-only: values may change, blocks, places and wires may not; Save as…
    /// (or opening a template) makes the model editable, and an undo back past the example unlocks.
    #[test]
    fn examples_and_labs_are_read_only() {
        let mut t = ScapeTab::new();
        t.load_example(0);
        assert!(t.locked(), "an example opens read-only");
        t.history.commit(&t.diagram);
        let orig = t.diagram.clone();
        // a value: allowed
        t.diagram.stop_time += 1.0;
        assert!(t.locked(), "a value change keeps the lock");
        assert!(scape::same_structure(&t.diagram, &orig));
        // a move: not the same structure, so the frame's check takes it back
        t.diagram.blocks[0].pos[0] += 40.0;
        assert!(!scape::same_structure(&t.diagram, &orig));
        let m = t.refuse_edit();
        assert!(scape::same_structure(&t.diagram, &orig), "the move is taken back");
        assert!(m.contains("read-only"));
        // the edit items are greyed out in the menu
        t.sel = Some(Sel::Block(t.diagram.blocks[0].id));
        let (_, items) = t.menu_items();
        assert!(items.iter().filter(|i| matches!(i.act, MenuAct::Delete | MenuAct::Cut | MenuAct::Group)).all(|i| !i.enabled));
        assert!(items.iter().any(|i| matches!(i.act, MenuAct::Params) && i.enabled), "block parameters stay open");
        // labs too; templates are editable
        t.load_lab(0);
        assert!(t.locked(), "a lab opens read-only");
        t.load_template(0);
        assert!(!t.locked(), "a template is a starting point: editable");
        // a structure change inside a subsystem counts too
        let mut a = scape::examples().swap_remove(0).1;
        let b = a.clone();
        if let Some(sub) = a.blocks.iter_mut().find_map(|x| match &mut x.kind { scape::BKind::Subsystem { inner, .. } => Some(inner), _ => None }) {
            sub.blocks[0].pos[1] += 5.0;
            assert!(!scape::same_structure(&a, &b));
        }
    }

    /// A new model (and New ▸ Blank model) is an empty canvas named my_model.
    #[test]
    fn guided_start_puts_the_chain_in_a_row() {
        let mut t = ScapeTab::new();
        let r = Rect::from_min_size(pos2(0.0, 0.0), vec2(900.0, 600.0));
        t.insert_chain(r, &[BType::Step, BType::Sum, BType::Gain, BType::TransferFcn, BType::Scope]);
        let b = &t.diagram.blocks;
        assert_eq!(b.len(), 5);
        assert!(t.diagram.wires.is_empty(), "connecting them is the student's step");
        assert!(b.windows(2).all(|w| w[1].pos[0] > w[0].pos[0] && w[1].pos[1] == w[0].pos[1]), "one row, left to right");
    }

    #[test]
    fn scope_plots_one_per_unit() {
        // a setpoint with no unit joins the first unit's plot; each other unit gets its own
        assert_eq!(scope_unit_groups(&["", "m", "rad"]), vec![vec![0, 1], vec![2]]);
        assert_eq!(scope_unit_groups(&["m", "rad", "m"]), vec![vec![0, 2], vec![1]]);
        assert_eq!(scope_unit_groups(&["mph", "mph"]), vec![vec![0, 1]]);
        assert_eq!(scope_unit_groups(&["", ""]), vec![vec![0, 1]]);
        assert!(scope_unit_groups(&[]).is_empty());
    }

    #[test]
    fn new_model_is_blank() {
        let t = ScapeTab::new();
        assert!(t.diagram.blocks.is_empty() && t.diagram.wires.is_empty());
        assert_eq!(t.name, "my_model");
        assert!(t.diagram.stop_time > 0.0 && t.diagram.timestep > 0.0);
    }

    /// WP47 (F256): the multi-selection panel's actions act on exactly the selected set.
    #[test]
    fn multi_panel_actions_act_on_the_selection() {
        let mut t = ScapeTab::new();
        t.load_template(0); // the pendulum with PID (a new model is blank)
        let before = names(&t);
        let wires0 = t.diagram.wires.len();
        t.hook_select("Error,PID");
        assert_eq!(t.multi.len(), 2);
        // Duplicate: two new blocks with the wire between them, selected; the originals stay
        t.menu_act(MenuAct::Duplicate);
        assert_eq!(t.diagram.blocks.len(), before.len() + 2);
        assert_eq!(t.diagram.wires.len(), wires0 + 1, "the Error → PID wire is copied too");
        let dup: Vec<u32> = t.multi.clone();
        assert_eq!(dup.len(), 2);
        assert!(dup.iter().all(|id| t.diagram.block(*id).is_some_and(|b| b.name != "Error" && b.name != "PID")));
        // Delete removes exactly the selected (duplicated) blocks
        t.menu_act(MenuAct::Delete);
        assert_eq!(names(&t), before);
        assert_eq!(t.diagram.wires.len(), wires0);
        // the originals: both gone, nothing else
        t.hook_select("Error,PID");
        t.menu_act(MenuAct::Delete);
        let left = names(&t);
        assert_eq!(left.len(), before.len() - 2);
        assert!(!left.iter().any(|n| n == "Error" || n == "PID"));
    }

    /// WP47 (F262): the menu hook chooses an item by its text; a rectangle selects by diagram coordinates.
    #[test]
    fn menu_and_rect_hooks() {
        let mut t = ScapeTab::new();
        t.load_template(0); // the pendulum with PID (a new model is blank)
        assert!(t.hook_menu("PID|Delete").is_ok());
        assert!(t.diagram.by_name("PID").is_none() && t.diagram.by_name("Error").is_some());
        assert!(t.hook_menu("PID|Delete").is_err());
        assert!(t.hook_menu("Error|No such item").is_err());
        let mut t = ScapeTab::new();
        t.load_template(0); // the pendulum with PID (a new model is blank)
        t.hook_menu("background|Model settings…").unwrap();
        assert!(t.sel.is_none() && t.scroll_props);
        // Cut then Paste here (no pointer: offset as Ctrl+V)
        t.hook_menu("Reference|Cut").unwrap();
        assert!(t.diagram.by_name("Reference").is_none());
        t.hook_menu("background|Paste").unwrap();
        assert!(t.diagram.by_name("Reference").is_some());
        // a wire: Reset route clears its manual route
        let i = t.diagram.wires.iter().position(|w| t.diagram.block(w.a.block).is_some_and(|b| b.name == "PID")).unwrap();
        t.diagram.wires[i].x = Some(400.0);
        t.hook_menu("wire:PID.y|Reset route").unwrap();
        assert!(t.diagram.wires[i].x.is_none());
        // a rectangle around Error and PID (diagram coordinates) selects the two
        let mut t = ScapeTab::new();
        t.load_template(0); // the pendulum with PID (a new model is blank)
        t.hook_rect("170,270,400,300");
        let mut sel: Vec<String> = t.multi.iter().filter_map(|id| t.diagram.block(*id).map(|b| b.name.clone())).collect();
        sel.sort();
        assert_eq!(sel, ["Error", "PID"]);
    }
}
