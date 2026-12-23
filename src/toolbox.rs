//! Toolboxes: folders of blocks and examples that extend the Library, as MATLAB's toolboxes do.
//!
//! ```text
//! toolboxes/
//!   Course rigs/
//!     toolbox.json      {"name", "version", "author", "licence", "description"}  (every key optional)
//!     blocks/*.kinetus  one subsystem each: shown in the Library
//!     examples/*.kinetus  models: shown in the New model / Examples window
//! ```
//!
//! A block file is an ordinary model file with one subsystem in it (and the model parameters it
//! uses), so it opens in KinetusLab like any model. A model keeps its own copy of a toolbox block:
//! it opens on a computer without the toolbox, and does not change when the toolbox does.
//! Nothing in a toolbox is run as code: a file with a Julia Function block is left out.
use crate::scape::{self, BKind, Diagram};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

pub const INFO_FILE: &str = "toolbox.json";

/// What `toolbox.json` says.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Info {
    pub name: String,
    pub version: String,
    pub author: String,
    pub licence: String,
    pub description: String,
}

/// A block of a toolbox: one subsystem, and the model parameters its fields use.
#[derive(Clone, Debug)]
pub struct ToolBlock {
    pub name: String,
    pub path: PathBuf,
    /// the mask's description
    pub about: String,
    /// what is pasted into the model
    pub clip: Diagram,
}

#[derive(Clone, Debug)]
pub struct ToolExample {
    pub name: String,
    /// the model's own name
    pub model: String,
    pub path: PathBuf,
    pub about: String,
    pub diagram: Diagram,
}

#[derive(Clone, Debug, Default)]
pub struct Toolbox {
    pub dir: PathBuf,
    pub info: Info,
    /// it came with the program: its folder is not written to
    pub built_in: bool,
    pub blocks: Vec<ToolBlock>,
    pub examples: Vec<ToolExample>,
    /// files that could not be used, and why
    pub problems: Vec<String>,
}

/// The files of the toolboxes that come with the program (the source tree's `toolboxes/`). They are in
/// the program itself: an update made for an older version may only bring files that version knows.
pub const BUILT_IN: &[(&str, &str)] = &[
    ("Course rigs/toolbox.json", include_str!("../toolboxes/Course rigs/toolbox.json")),
    ("Course rigs/blocks/DC motor.kinetus", include_str!("../toolboxes/Course rigs/blocks/DC motor.kinetus")),
    ("Course rigs/blocks/MinSeg robot.kinetus", include_str!("../toolboxes/Course rigs/blocks/MinSeg robot.kinetus")),
    ("Course rigs/blocks/Rotary pendulum.kinetus", include_str!("../toolboxes/Course rigs/blocks/Rotary pendulum.kinetus")),
    ("Course rigs/examples/MinSeg balances with LQR.kinetus", include_str!("../toolboxes/Course rigs/examples/MinSeg balances with LQR.kinetus")),
    ("Course rigs/examples/Rotary pendulum with LQR.kinetus", include_str!("../toolboxes/Course rigs/examples/Rotary pendulum with LQR.kinetus")),
];

/// The toolboxes that come with the program; their paths ("built-in/…") only name the files.
pub fn built_in() -> Vec<Toolbox> {
    let mut v: Vec<Toolbox> = vec![];
    for (rel, text) in BUILT_IN {
        let p = Path::new("built-in").join(rel);
        let dir = Path::new("built-in").join(rel.split('/').next().unwrap_or(""));
        if v.last().is_none_or(|t| t.dir != dir) {
            v.push(Toolbox { dir, built_in: true, ..Default::default() });
        }
        let t = v.last_mut().unwrap();
        match rel.split('/').nth(1) {
            Some("blocks") => t.add_block(&p, text),
            Some("examples") => t.add_example(&p, text),
            _ => t.set_info(text),
        }
    }
    v
}

/// The user's own toolboxes: `MUJOCO_LAB_TOOLBOXES`; with `MUJOCO_LAB_MODELS` (tests) a folder in that
/// one; else `Documents\KinetusLab\toolboxes`, where a folder from a friend is easy to put.
pub fn user_dir() -> PathBuf {
    if let Some(d) = std::env::var_os("MUJOCO_LAB_TOOLBOXES") {
        return PathBuf::from(d);
    }
    if let Some(d) = std::env::var_os("MUJOCO_LAB_MODELS") {
        return PathBuf::from(d).join("toolboxes");
    }
    crate::app_folder(&std::env::var_os("USERPROFILE").map(|h| PathBuf::from(h).join("Documents"))
        .unwrap_or_else(std::env::temp_dir), false).join("toolboxes")
}

/// The user's toolboxes in folder `root`, by name.
pub fn load_dir(root: &Path) -> Vec<Toolbox> {
    let mut v: Vec<Toolbox> = sorted(root).into_iter().filter(|p| p.is_dir()).filter_map(|p| load(&p)).collect();
    v.sort_by_key(|t| t.info.name.to_lowercase());
    v
}

fn sorted(dir: &Path) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = std::fs::read_dir(dir).map(|r| r.flatten().map(|e| e.path()).collect()).unwrap_or_default();
    v.sort_by_key(|p| p.file_name().map(|n| n.to_string_lossy().to_lowercase()));
    v
}

fn models_in(dir: &Path) -> Vec<PathBuf> {
    sorted(dir).into_iter().filter(|p| p.extension().is_some_and(|e| e.eq_ignore_ascii_case("kinetus")) && p.is_file()).collect()
}

/// The toolbox in folder `dir`; None when the folder is not one (no toolbox.json, blocks or examples).
pub fn load(dir: &Path) -> Option<Toolbox> {
    let info_path = dir.join(INFO_FILE);
    if !info_path.is_file() && !dir.join("blocks").is_dir() && !dir.join("examples").is_dir() {
        return None;
    }
    let mut t = Toolbox { dir: dir.to_path_buf(), ..Default::default() };
    if info_path.is_file() {
        match std::fs::read_to_string(&info_path) {
            Ok(s) => t.set_info(&s),
            Err(e) => t.problems.push(format!("{INFO_FILE}: {e}")),
        }
    }
    if t.info.name.trim().is_empty() {
        t.info.name = dir.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
    }
    for p in models_in(&dir.join("blocks")) {
        match std::fs::read_to_string(&p) {
            Ok(s) => t.add_block(&p, &s),
            Err(e) => t.problems.push(format!("blocks\\{}: {e}", file_name(&p))),
        }
    }
    for p in models_in(&dir.join("examples")) {
        match std::fs::read_to_string(&p) {
            Ok(s) => t.add_example(&p, &s),
            Err(e) => t.problems.push(format!("examples\\{}: {e}", file_name(&p))),
        }
    }
    Some(t)
}

fn file_name(p: &Path) -> String {
    p.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default()
}

fn stem(p: &Path) -> String {
    p.file_stem().map(|n| n.to_string_lossy().to_string()).unwrap_or_default()
}

/// A Julia Function block anywhere in `d`: its code is a separate file, which a toolbox cannot carry yet.
pub fn julia_block(d: &Diagram) -> Option<String> {
    d.blocks.iter().find_map(|b| match &b.kind {
        BKind::JuliaFcn { .. } => Some(b.name.clone()),
        BKind::Subsystem { inner, .. } => julia_block(inner),
        _ => None,
    })
}

fn no_julia(d: &Diagram) -> Result<(), String> {
    match julia_block(d) {
        Some(n) => Err(format!("it has a Julia Function block ('{n}'); a toolbox cannot carry Julia code yet")),
        None => Ok(()),
    }
}

fn read_block(p: &Path, text: &str) -> Result<ToolBlock, String> {
    let (_, clip) = scape::from_json(text, &file_name(p))?;
    check_block(&clip)?;
    let about = match &clip.blocks[0].kind {
        BKind::Subsystem { mask: Some(m), .. } => m.description.trim().to_string(),
        _ => String::new(),
    };
    Ok(ToolBlock { name: stem(p), path: p.to_path_buf(), about, clip })
}

fn check_block(clip: &Diagram) -> Result<(), String> {
    match clip.blocks.as_slice() {
        [b] if matches!(b.kind, BKind::Subsystem { .. }) => no_julia(clip),
        [] => Err("it is empty: a block file holds one subsystem".into()),
        _ => Err("a block file must hold exactly one subsystem and nothing else".into()),
    }
}

fn read_example(p: &Path, text: &str) -> Result<ToolExample, String> {
    let (model, diagram) = scape::from_json(text, &file_name(p))?;
    no_julia(&diagram)?;
    let about = diagram.card.as_ref().map(|c| c.goal.clone()).unwrap_or_default();
    Ok(ToolExample { name: stem(p), model, path: p.to_path_buf(), about, diagram })
}

/// Why `name` cannot be a file or folder name on Windows; None when it can.
pub fn name_problem(name: &str) -> Option<&'static str> {
    let n = name.trim();
    let base = n.split('.').next().unwrap_or("").trim().to_uppercase();
    let device = matches!(base.as_str(), "CON" | "PRN" | "AUX" | "NUL")
        || (base.chars().count() == 4 && (base.starts_with("COM") || base.starts_with("LPT")) && base.ends_with(|c: char| c.is_ascii_digit()));
    if n.is_empty() {
        Some("type a name")
    } else if n.chars().count() > 60 {
        Some("use at most 60 characters")
    } else if n.chars().any(|c| c.is_control() || "<>:\"/\\|?*".contains(c)) {
        Some("these characters cannot be used: < > : \" / \\ | ? *")
    } else if n.starts_with('.') || n.ends_with('.') {
        Some("a name cannot start or end with a dot")
    } else if device {
        Some("Windows keeps this name for itself")
    } else {
        None
    }
}

/// The file a block called `name` has in toolbox folder `dir`.
pub fn block_path(dir: &Path, name: &str) -> PathBuf {
    dir.join("blocks").join(format!("{}.kinetus", name.trim()))
}

/// Save subsystem `id` of level `path` of `d` as block `name` of the toolbox in `dir` (made when it is
/// new), with the model parameters it uses. `about` becomes the mask's description, if it has a mask.
pub fn save_block(d: &Diagram, path: &[u32], id: u32, dir: &Path, name: &str, about: &str) -> Result<PathBuf, String> {
    if let Some(why) = name_problem(name) {
        return Err(why.into());
    }
    let mut clip = d.copied(path, &[id]);
    check_block(&clip)?;
    let b = &mut clip.blocks[0];
    b.pos = [60.0, 60.0];
    if let BKind::Subsystem { mask: Some(m), .. } = &mut b.kind {
        m.description = about.trim().to_string();
    }
    let to = block_path(dir, name);
    let io = |e: std::io::Error| format!("could not write to {}: {e}", dir.display());
    std::fs::create_dir_all(dir.join("blocks")).map_err(io)?;
    let info = dir.join(INFO_FILE);
    if !info.exists() {
        let i = Info { name: file_name(dir), version: "1.0".into(), ..Default::default() };
        std::fs::write(&info, serde_json::to_string_pretty(&i).unwrap_or_default()).map_err(io)?;
    }
    scape::save_file(&to, &crate::builder::sanitize_name(name), &clip).map_err(io)?;
    Ok(to)
}

impl Toolbox {
    fn set_info(&mut self, text: &str) {
        match serde_json::from_str::<Info>(text.trim_start_matches('\u{feff}')) {
            Ok(i) => self.info = i,
            Err(e) => self.problems.push(format!("{INFO_FILE}: {e}")),
        }
    }

    fn add_block(&mut self, p: &Path, text: &str) {
        match read_block(p, text) {
            Ok(b) => self.blocks.push(b),
            Err(e) => self.problems.push(format!("blocks\\{}: {e}", file_name(p))),
        }
    }

    fn add_example(&mut self, p: &Path, text: &str) {
        match read_example(p, text) {
            Ok(x) => self.examples.push(x),
            Err(e) => self.problems.push(format!("examples\\{}: {e}", file_name(p))),
        }
    }
}

impl ToolBlock {
    /// The block to paste at level `path` of `d`: with a name that is free there ("Motor", "Motor2", …).
    pub fn clip_for(&self, d: &Diagram, path: &[u32]) -> Diagram {
        let mut c = self.clip.clone();
        if let (Some(level), Some(b)) = (d.at_path(path), c.blocks.first_mut()) {
            if level.by_name(&b.name).is_some() {
                let base = b.name.trim_end_matches(|c: char| c.is_ascii_digit()).to_string();
                let base = if base.is_empty() { b.name.clone() } else { base };
                b.name = (2..).map(|k| format!("{base}{k}")).find(|n| level.by_name(n).is_none()).unwrap();
            }
        }
        c
    }

    /// Does a search for `q` (lower case) find it?
    pub fn matches(&self, q: &str) -> bool {
        q.is_empty() || self.name.to_lowercase().contains(q) || self.about.to_lowercase().contains(q)
    }
}
