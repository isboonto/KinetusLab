//! Updating one part of an installed KinetusLab without running the whole setup again.
//!
//! KinetusLab is three programs that are improved separately, each with its own version:
//! * **KinetusLab** (`kinetuslab.exe`, the diagrams and the Analysis window),
//! * **Julia Editor** (`julia_editor.exe`, the Julia IDE),
//! * **KinetusLab.jl** (the Julia package in `KinetusLab.jl\`).
//!
//! The bundled Julia runtime and MuJoCo change only with a full setup.
//!
//! An **update file** (`<Part>-<version>.kinetusupdate`) is a zip archive: `update.json` (which part,
//! its version, what it needs of the other parts, notes) and the part's files under `files/`, as
//! they are laid out in the install folder. [`apply`] checks it (the part's own files only, no path
//! outside the folder, the versions it needs, a folder it may write) and replaces the files. A running
//! program's exe is renamed (`*.old-update`, Windows allows that) and the new one put in its place: it
//! is used from the next start. [`cleanup`] removes the renamed files at the next start.
//!
//! The installed versions of the programs are in `versions.json` beside them (written by the setup
//! and by every update); KinetusLab.jl's is its own `Project.toml`.
//!
//! **Check for updates** reads an index, `updates.json` ([`Index`]), from the update source: an
//! http(s) address or a folder (a shared drive in a computer lab). Each entry names a file beside the
//! index and its SHA-256, which is checked before the file is applied.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};

/// Julia Editor's own version (it is built from this crate, but released on its own).
pub const EDITOR_VERSION: &str = "1.0.0-beta.4";

/// The file extension of an update file.
pub const EXT: &str = "kinetusupdate";

/// The suffix of a file or folder an update replaced (removed at the next start).
const OLD: &str = ".old-update";

// ---------------------------------------------------------------------------------------------
// The parts
// ---------------------------------------------------------------------------------------------

/// A part that can be updated on its own.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Part {
    App,
    Editor,
    Package,
}

impl Part {
    pub const ALL: [Part; 3] = [Part::App, Part::Editor, Part::Package];

    /// Its name, as in update.json, versions.json and on screen.
    pub fn name(self) -> &'static str {
        match self {
            Part::App => "KinetusLab",
            Part::Editor => "Julia Editor",
            Part::Package => "KinetusLab.jl",
        }
    }

    pub fn from_name(s: &str) -> Option<Part> {
        Part::ALL.into_iter().find(|p| p.name().eq_ignore_ascii_case(s.trim()))
    }

    /// What it is, in a few words (the Updates window).
    pub fn what(self) -> &'static str {
        match self {
            Part::App => "diagrams, Analysis, Scopes",
            Part::Editor => "the Julia IDE",
            Part::Package => "the Julia package",
        }
    }

    /// The files of the install folder it owns (relative, with '/'): a name ending in '/' is a folder.
    fn owns(self) -> &'static [&'static str] {
        match self {
            Part::App => &["kinetuslab.exe", "icon.ico", "README.md"],
            Part::Editor => &["julia_editor.exe", "julia_editor.ico"],
            Part::Package => &["KinetusLab.jl/"],
        }
    }

    /// The folders an update of this part replaces as a whole (files that went away go too).
    fn whole_dirs(self) -> &'static [&'static str] {
        match self {
            Part::Package => &["KinetusLab.jl/src", "KinetusLab.jl/ext", "KinetusLab.jl/compat", "KinetusLab.jl/docs",
                               "KinetusLab.jl/models"],
            _ => &[],
        }
    }

    /// The program file that may be running (renamed, not overwritten).
    pub fn exe(self) -> Option<&'static str> {
        match self {
            Part::App => Some("kinetuslab.exe"),
            Part::Editor => Some("julia_editor.exe"),
            Part::Package => None,
        }
    }
}

/// Whether an update of `part` may write `rel` (relative to the install folder, with '/').
/// KinetusLab.jl's environments (examples/, pluto/: their Manifest pins the other packages, which
/// change only with a full setup) are not part of it.
fn allowed(part: Part, rel: &str) -> bool {
    let safe = !rel.is_empty() && !rel.starts_with('/') && !rel.contains('\\') && !rel.contains(':')
        && rel.split('/').all(|c| !c.is_empty() && c != "." && c != "..");
    if !safe {
        return false;
    }
    if part == Part::Package {
        let env_file = rel.starts_with("KinetusLab.jl/pluto/")
            || rel == "KinetusLab.jl/examples/Manifest.toml" || rel == "KinetusLab.jl/examples/Project.toml";
        if env_file {
            return false;
        }
    }
    part.owns().iter().any(|o| if o.ends_with('/') { rel.starts_with(o) } else { rel == *o })
}

// ---------------------------------------------------------------------------------------------
// Versions
// ---------------------------------------------------------------------------------------------

/// `versions.json` beside the programs: the programs' versions, the bundled Julia and MuJoCo, and the
/// update source.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Versions {
    #[serde(default)]
    pub parts: BTreeMap<String, String>,
    /// http(s) address or folder of updates.json ("" none set)
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub update_source: String,
}

pub fn read_versions(dir: &Path) -> Versions {
    // a byte-order mark (Windows PowerShell's utf8) is not JSON: skip it
    std::fs::read_to_string(dir.join("versions.json")).ok()
        .and_then(|s| serde_json::from_str(s.trim_start_matches('\u{feff}')).ok()).unwrap_or_default()
}

pub fn write_versions(dir: &Path, v: &Versions) -> std::io::Result<()> {
    std::fs::write(dir.join("versions.json"), serde_json::to_string_pretty(v).unwrap_or_default() + "\n")
}

/// The version of KinetusLab.jl in `dir` (its Project.toml).
fn package_version(dir: &Path) -> Option<String> {
    let t = std::fs::read_to_string(dir.join("KinetusLab.jl").join("Project.toml")).ok()?;
    toml_value(&t, "", "version")
}

/// A string value `key = "…"` of a small TOML file, in `[section]` ("" the top).
fn toml_value(t: &str, section: &str, key: &str) -> Option<String> {
    let mut cur = String::new();
    for l in t.lines() {
        let l = l.trim();
        if l.starts_with('[') {
            cur = l.trim_matches(['[', ']']).to_string();
        } else if cur == section {
            if let Some((k, v)) = l.split_once('=') {
                if k.trim() == key {
                    return Some(v.trim().trim_matches('"').to_string());
                }
            }
        }
    }
    None
}

/// The [deps] of a Project.toml (name = uuid), sorted: a KinetusLab.jl that needs other packages
/// cannot be updated without a full setup (the environments' Manifests would change).
fn toml_deps(t: &str) -> Vec<String> {
    let mut v = vec![];
    let mut cur = String::new();
    for l in t.lines() {
        let l = l.trim();
        if l.starts_with('[') {
            cur = l.trim_matches(['[', ']']).to_string();
        } else if cur == "deps" && l.contains('=') {
            v.push(l.split('=').next().unwrap_or("").trim().to_string());
        }
    }
    v.sort();
    v
}

/// The installed version of each part (and "Julia", "MuJoCo") in the install folder `dir`. The running
/// program knows its own version for sure; the other one is in versions.json.
pub fn installed(dir: &Path) -> BTreeMap<String, String> {
    let mut m = read_versions(dir).parts;
    if let Some(v) = package_version(dir) {
        m.insert(Part::Package.name().into(), v);
    }
    if let Ok(j) = std::fs::read_to_string(dir.join("julia").join("julia_version.txt")) {
        if !j.trim().is_empty() {
            m.insert("Julia".into(), j.trim().to_string());
        }
    }
    m.entry(Part::App.name().into()).or_insert_with(|| env!("CARGO_PKG_VERSION").to_string());
    // MuJoCo: the release this program was built with (third_party/mujoco-4.1.0)
    let mj = env!("MUJOCO_DIR").replace('\\', "/");
    if let Some(v) = mj.rsplit('/').find(|s| !s.is_empty()).and_then(|s| s.strip_prefix("mujoco-")) {
        m.entry("MuJoCo".into()).or_insert_with(|| v.to_string());
    }
    m.entry(Part::Editor.name().into()).or_insert_with(|| EDITOR_VERSION.to_string());
    m
}

/// The running program's part and version are written to versions.json when they differ (a copy that
/// was installed before versions.json existed, or a program replaced by hand).
pub fn note_running(dir: &Path, part: Part, version: &str) {
    let mut v = read_versions(dir);
    if v.parts.get(part.name()).map(String::as_str) != Some(version) {
        v.parts.insert(part.name().into(), version.into());
        let _ = write_versions(dir, &v);
    }
}

/// a version string as semver ("1.0.0-beta.1", "0.11"); None if it is not one
fn ver(s: &str) -> Option<semver::Version> {
    let s = s.trim().trim_start_matches('v');
    semver::Version::parse(s).ok().or_else(|| semver::Version::parse(&format!("{s}.0")).ok())
        .or_else(|| semver::Version::parse(&format!("{s}.0.0")).ok())
}

/// Whether version `a` is newer than `b` (unparsable versions: by text).
pub fn newer(a: &str, b: &str) -> bool {
    match (ver(a), ver(b)) {
        (Some(x), Some(y)) => x > y,
        _ => a != b && a > b,
    }
}

/// Whether `have` meets `req` (">=0.11.0", "~1.13", ">=0.11, <0.12"); a bare version is cargo's
/// caret ("1.13": 1.13 or newer, below 2).
pub fn meets(have: &str, req: &str) -> bool {
    let Some(h) = ver(have) else { return false };
    // cargo's rules: a pre-release (1.0.0-beta.1) meets only a requirement that names that release
    semver::VersionReq::parse(req.trim()).is_ok_and(|r| r.matches(&h))
}

// ---------------------------------------------------------------------------------------------
// Update files
// ---------------------------------------------------------------------------------------------

/// `update.json` inside an update file.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Manifest {
    /// the part's name ([`Part::name`])
    pub part: String,
    pub version: String,
    /// the other parts (or "Julia", "MuJoCo") it needs: name → version requirement (">=1.0.0")
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub requires: BTreeMap<String, String>,
    /// what changed, a line each
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub notes: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub date: String,
}

/// Read an update file: its manifest and its files (relative path, bytes).
pub fn read_update(bytes: &[u8]) -> Result<(Manifest, Vec<(String, Vec<u8>)>), String> {
    let entries = zip_read(bytes).map_err(|e| format!("not an update file ({e})"))?;
    let man = entries.iter().find(|(n, _)| n == "update.json").ok_or("not an update file (no update.json)")?;
    let m: Manifest = serde_json::from_slice(&man.1).map_err(|e| format!("update.json: {e}"))?;
    let files = entries.into_iter().filter_map(|(n, d)| n.strip_prefix("files/").filter(|r| !r.is_empty() && !r.ends_with('/'))
        .map(|r| (r.to_string(), d))).collect();
    Ok((m, files))
}

/// Make an update file of `part` from the install-folder layout in `from` (a staged install): its own
/// files only, KinetusLab.jl without its environments, tests and Manifests.
pub fn make_update(part: Part, from: &Path, m: &Manifest) -> Result<Vec<u8>, String> {
    let mut files: Vec<(String, Vec<u8>)> = vec![];
    fn walk(base: &Path, dir: &Path, out: &mut Vec<PathBuf>) {
        if let Ok(rd) = std::fs::read_dir(dir) {
            let mut v: Vec<_> = rd.flatten().map(|e| e.path()).collect();
            v.sort();
            for p in v {
                if p.is_dir() { walk(base, &p, out) } else { out.push(p) }
            }
        }
        let _ = base;
    }
    for o in part.owns() {
        let p = from.join(o.trim_end_matches('/'));
        let mut list = vec![];
        if o.ends_with('/') { walk(from, &p, &mut list) } else if p.is_file() { list.push(p) }
        for f in list {
            let rel = f.strip_prefix(from).map_err(|e| e.to_string())?.to_string_lossy().replace('\\', "/");
            let skip = rel.starts_with("KinetusLab.jl/test/") || rel.contains("/.git") || rel.ends_with("/Manifest.toml");
            if skip || !allowed(part, &rel) {
                continue;
            }
            files.push((format!("files/{rel}"), std::fs::read(&f).map_err(|e| format!("{rel}: {e}"))?));
        }
    }
    if let Some(exe) = part.exe() {
        if !files.iter().any(|(n, _)| n == &format!("files/{exe}")) {
            return Err(format!("{exe} is not in {}", from.display()));
        }
    }
    if files.is_empty() {
        return Err(format!("no files of {} in {}", part.name(), from.display()));
    }
    // KinetusLab.jl's version is its Project.toml's: the two must agree
    if part == Part::Package {
        let pv = package_version(from).unwrap_or_default();
        if pv != m.version {
            return Err(format!("KinetusLab.jl/Project.toml says version {pv}, not {}: change one of them", m.version));
        }
    }
    let mut all = vec![("update.json".to_string(), serde_json::to_vec_pretty(m).map_err(|e| e.to_string())?)];
    all.extend(files);
    Ok(zip_write(&all))
}

/// What [`apply`] did.
#[derive(Clone, Debug, PartialEq)]
pub struct Applied {
    pub part: Part,
    pub from: String,
    pub version: String,
    pub files: usize,
    pub notes: String,
}

impl Applied {
    /// One line for the status bar or the Updates window.
    pub fn summary(&self) -> String {
        let next = match self.part {
            Part::App => "Restart KinetusLab to use it.",
            Part::Editor => "Close and open Julia Editor again to use it.",
            Part::Package => "Julia compiles it the next time it is loaded (about a minute, once).",
        };
        format!("{} {} → {} installed ({} files). {next}", self.part.name(), self.from, self.version, self.files)
    }
}

/// Whether `dir` looks like an installed copy that updates may change (not the source tree).
pub fn install_dir() -> Option<PathBuf> {
    if let Some(d) = std::env::var_os("MUJOCO_LAB_UPDATE_DIR") {
        return Some(PathBuf::from(d));
    }
    let exe = std::env::current_exe().ok()?;
    if exe.starts_with(env!("CARGO_MANIFEST_DIR")) {
        return None; // a development build
    }
    exe.parent().map(Path::to_path_buf)
}

/// Check and apply the update file `bytes` to the install folder `dir`.
pub fn apply(dir: &Path, bytes: &[u8]) -> Result<Applied, String> {
    apply_until(dir, bytes, usize::MAX)
}

/// [`apply`]; the tests cut it off after `steps` files, as when the program dies there.
fn apply_until(dir: &Path, bytes: &[u8], steps: usize) -> Result<Applied, String> {
    let (m, files) = read_update(bytes)?;
    let part = Part::from_name(&m.part).ok_or_else(|| format!("update.json: unknown part \"{}\"", m.part))?;
    ver(&m.version).ok_or_else(|| format!("update.json: \"{}\" is not a version", m.version))?;
    // an update that was cut off (a power cut, the program closed) is taken back first
    cleanup(dir);
    if !dir.join("kinetuslab.exe").is_file() {
        return Err(format!("{} is not a KinetusLab folder (no kinetuslab.exe)", dir.display()));
    }
    let have = installed(dir);
    let from = have.get(part.name()).cloned().unwrap_or_default();
    if !from.is_empty() && !newer(&m.version, &from) {
        return Err(format!("{} {} is installed already: this update is {} {}", part.name(), from, part.name(), m.version));
    }
    for (other, req) in &m.requires {
        let h = have.get(other).cloned().unwrap_or_default();
        if !meets(&h, req) {
            return Err(format!("{} {} needs {other} {req}, and this copy has {other} {}: update {other} first, or run \
                the full setup", part.name(), m.version, if h.is_empty() { "?".into() } else { h }));
        }
    }
    if let Some((bad, _)) = files.iter().find(|(r, _)| !allowed(part, r)) {
        return Err(format!("the update file holds {bad}, which is not part of {}: not applied", part.name()));
    }
    if part == Part::Package {
        let new = files.iter().find(|(r, _)| r == "KinetusLab.jl/Project.toml").ok_or("the update has no KinetusLab.jl/Project.toml")?;
        let old = std::fs::read_to_string(dir.join("KinetusLab.jl/Project.toml")).unwrap_or_default();
        let (a, b) = (toml_deps(&old), toml_deps(&String::from_utf8_lossy(&new.1)));
        if a != b {
            return Err(format!("KinetusLab.jl {} needs other Julia packages ({}): that needs the full setup", m.version,
                b.iter().filter(|d| !a.contains(d)).cloned().collect::<Vec<_>>().join(", ")));
        }
    }
    // a folder this user may write (an install for all users is in Program Files)
    let probe = dir.join(".update-probe");
    if std::fs::write(&probe, b"").is_err() {
        return Err(format!("this user cannot write to {}: KinetusLab was installed for all users. Run the update as an \
            administrator, or run the full setup", dir.display()));
    }
    let _ = std::fs::remove_file(&probe);
    // 1. write every file next to its place first (a full disk fails here, before anything changed)
    let stage = dir.join(".update-new");
    let _ = std::fs::remove_dir_all(&stage);
    for (rel, data) in &files {
        let p = stage.join(rel);
        if let Some(d) = p.parent() {
            std::fs::create_dir_all(d).map_err(|e| format!("{}: {e}", d.display()))?;
        }
        std::fs::write(&p, data).map_err(|e| { let _ = std::fs::remove_dir_all(&stage); format!("{rel}: {e}") })?;
    }
    // 2. move the old ones aside (a running exe can be renamed), then the new ones in; undo on failure.
    // The journal names what is moved, before it is: while it is there the update is not finished, and
    // the next start (or update) puts the old files back. It is locked as long as this program lives.
    let jpath = dir.join(JOURNAL);
    let no_journal = |e: std::io::Error| format!("{JOURNAL}: {e} (nothing was changed)");
    let mut journal = std::fs::OpenOptions::new().read(true).write(true).create(true).truncate(true).open(&jpath).map_err(no_journal)?;
    if journal.try_lock().is_err() {
        return Err("another update is being installed: wait until it is done".into());
    }
    let mut moved: Vec<(PathBuf, PathBuf)> = vec![];
    let undo = |moved: &[(PathBuf, PathBuf)]| {
        for (orig, old) in moved.iter().rev() {
            let _ = std::fs::remove_dir_all(orig).or_else(|_| std::fs::remove_file(orig));
            let _ = std::fs::rename(old, orig);
        }
    };
    let mut aside = |rel: &str, moved: &mut Vec<(PathBuf, PathBuf)>| -> Result<(), String> {
        let orig = dir.join(rel);
        if orig.exists() {
            let old = dir.join(format!("{rel}{OLD}"));
            let _ = std::fs::remove_dir_all(&old).or_else(|_| std::fs::remove_file(&old));
            writeln!(journal, "{rel}").and_then(|_| journal.sync_data()).map_err(|e| format!("{JOURNAL}: {e}"))?;
            std::fs::rename(&orig, &old).map_err(|e| format!("{rel} could not be replaced ({e}): close the program using it and try again"))?;
            moved.push((orig, old));
        }
        Ok(())
    };
    let mut result = Ok(());
    for d in part.whole_dirs() {
        if files.iter().any(|(r, _)| r.starts_with(&format!("{d}/"))) {
            if let Err(e) = aside(d, &mut moved) {
                result = Err(e);
                break;
            }
        }
    }
    if result.is_ok() {
        for (k, (rel, _)) in files.iter().enumerate() {
            if k >= steps {
                return Err("cut off".into());
            }
            let in_whole = part.whole_dirs().iter().any(|d| rel.starts_with(&format!("{d}/")));
            if !in_whole {
                if let Err(e) = aside(rel, &mut moved) {
                    result = Err(e);
                    break;
                }
            }
            let to = dir.join(rel);
            if let Some(p) = to.parent() {
                let _ = std::fs::create_dir_all(p);
            }
            if let Err(e) = std::fs::rename(stage.join(rel), &to) {
                result = Err(format!("{rel}: {e}"));
                break;
            }
        }
    }
    let _ = std::fs::remove_dir_all(&stage);
    if let Err(e) = result {
        undo(&moved);
        // what could not be put back now is put back at the next start: the journal stays
        if moved.iter().all(|(orig, old)| orig.exists() && !old.exists()) {
            drop(journal);
            let _ = std::fs::remove_file(&jpath);
        }
        return Err(format!("{e} (nothing was changed)"));
    }
    // finished: from here on the new files stay
    drop(journal);
    std::fs::remove_file(&jpath).map_err(|e| format!("{JOURNAL}: {e}: close KinetusLab and Julia Editor and try again"))?;
    let mut v = read_versions(dir);
    if part != Part::Package {
        v.parts.insert(part.name().into(), m.version.clone());
    }
    let _ = write_versions(dir, &v);
    cleanup(dir);
    Ok(Applied { part, from, version: m.version, files: files.len(), notes: m.notes })
}

/// The list of what an unfinished update has moved aside, in the install folder.
const JOURNAL: &str = ".update-journal";

/// Put the old files of an update that was cut off back. False while an update is running.
fn take_back(dir: &Path) -> bool {
    let jpath = dir.join(JOURNAL);
    if !jpath.exists() {
        return true;
    }
    let Ok(mut f) = std::fs::OpenOptions::new().read(true).write(true).open(&jpath) else { return false };
    if f.try_lock().is_err() {
        return false; // the update is being installed now
    }
    let mut list = String::new();
    if f.read_to_string(&mut list).is_err() {
        return false;
    }
    let mut ok = true;
    for rel in list.lines().filter(|l| !l.is_empty()) {
        let (orig, old) = (dir.join(rel), dir.join(format!("{rel}{OLD}")));
        if !old.exists() {
            continue; // not moved yet, or put back already
        }
        if orig.exists() {
            // the new one (it may be running: renamed, and removed at a later start)
            let new = dir.join(format!("{rel}.undone{OLD}"));
            let _ = std::fs::remove_dir_all(&new).or_else(|_| std::fs::remove_file(&new));
            let _ = std::fs::rename(&orig, &new);
        }
        ok &= std::fs::rename(&old, &orig).is_ok();
    }
    if !ok {
        return false;
    }
    let _ = std::fs::remove_dir_all(dir.join(".update-new"));
    drop(f);
    std::fs::remove_file(&jpath).is_ok()
}

/// Take back an update that was cut off, then remove what earlier updates moved aside (a renamed exe
/// that was running then is free now).
pub fn cleanup(dir: &Path) {
    if !take_back(dir) {
        return;
    }
    fn walk(d: &Path, depth: usize) {
        let Ok(rd) = std::fs::read_dir(d) else { return };
        for e in rd.flatten() {
            let p = e.path();
            let name = e.file_name().to_string_lossy().to_string();
            if name.ends_with(OLD) {
                let _ = std::fs::remove_dir_all(&p).or_else(|_| std::fs::remove_file(&p));
            } else if depth > 0 && p.is_dir() && name != "julia" {
                walk(&p, depth - 1);
            }
        }
    }
    walk(dir, 2);
}

// ---------------------------------------------------------------------------------------------
// The update index (Check for updates)
// ---------------------------------------------------------------------------------------------

/// One update in `updates.json`.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Entry {
    pub part: String,
    pub version: String,
    /// the update file, relative to the index (or a full address)
    pub file: String,
    pub sha256: String,
    #[serde(default)]
    pub size: u64,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub requires: BTreeMap<String, String>,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub notes: String,
}

/// A full setup (needed when Julia or MuJoCo change).
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Setup {
    pub version: String,
    pub file: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub notes: String,
}

/// `updates.json`: the newest update of each part, and the newest full setup.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Index {
    #[serde(default)]
    pub updates: Vec<Entry>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup: Option<Setup>,
}

impl Index {
    /// The newest update of `part`.
    pub fn newest(&self, part: Part) -> Option<&Entry> {
        self.updates.iter().filter(|e| Part::from_name(&e.part) == Some(part))
            .reduce(|a, b| if newer(&b.version, &a.version) { b } else { a })
    }
}

impl Index {
    /// The full setup, when it is needed: it is newer than the KinetusLab installed, and the update files
    /// in this list do not bring that version (they need another Julia or MuJoCo, or there is none).
    /// `have`: the installed versions ([`installed`]); not the running program's own, as Julia Editor may
    /// be older than the KinetusLab beside it.
    pub fn setup_needed(&self, have: &BTreeMap<String, String>) -> Option<&Setup> {
        let has = |n: &str| have.get(n).map_or("", |s| s.as_str());
        let s = self.setup.as_ref().filter(|s| newer(&s.version, has(Part::App.name())))?;
        let by_file = self.newest(Part::App).is_some_and(|e| !newer(&s.version, &e.version) && e.requires.iter().all(|(o, r)| {
            meets(has(o), r) || Part::from_name(o).and_then(|p| self.newest(p)).is_some_and(|x| meets(&x.version, r))
        }));
        (!by_file).then_some(s)
    }
}

/// Make `updates.json` for the update files in `dir` (the newest of each part; `setup`: the full
/// setup file name and its version, if any).
pub fn make_index(dir: &Path, setup: Option<Setup>) -> Result<Index, String> {
    let mut idx = Index { updates: vec![], setup };
    let mut names: Vec<PathBuf> = std::fs::read_dir(dir).map_err(|e| e.to_string())?.flatten().map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x == EXT)).collect();
    names.sort();
    for p in names {
        let bytes = std::fs::read(&p).map_err(|e| e.to_string())?;
        let (m, _) = read_update(&bytes).map_err(|e| format!("{}: {e}", p.display()))?;
        let e = Entry { part: m.part.clone(), version: m.version.clone(), file: p.file_name().unwrap().to_string_lossy().into(),
                        sha256: sha256_hex(&bytes), size: bytes.len() as u64, requires: m.requires.clone(), notes: m.notes.clone() };
        let part = Part::from_name(&m.part).ok_or_else(|| format!("{}: unknown part {}", p.display(), m.part))?;
        match idx.updates.iter().position(|x| Part::from_name(&x.part) == Some(part)) {
            Some(i) if newer(&e.version, &idx.updates[i].version) => idx.updates[i] = e,
            Some(_) => {}
            None => idx.updates.push(e),
        }
    }
    idx.updates.sort_by_key(|e| Part::from_name(&e.part));
    Ok(idx)
}

/// `name` beside the index at `source` (an http(s) address or a folder / file path).
pub fn resolve(source: &str, name: &str) -> String {
    if name.contains("://") || Path::new(name).is_absolute() {
        return name.to_string();
    }
    let s = source.trim();
    let base = if s.ends_with(".json") {
        match s.rfind(['/', '\\']) { Some(i) => &s[..i], None => "." }
    } else {
        s.trim_end_matches(['/', '\\'])
    };
    if base.contains("://") { format!("{base}/{name}") } else { Path::new(base).join(name).display().to_string() }
}

/// Fetch `what` (an http(s) address: with Windows' curl; else a file).
pub fn fetch(what: &str) -> Result<Vec<u8>, String> {
    if what.starts_with("http://") || what.starts_with("https://") {
        let out = std::process::Command::new("curl.exe").args(["-fsSL", "--max-time", "600", what])
            .output().map_err(|e| format!("could not start curl ({e})"))?;
        if !out.status.success() {
            return Err(format!("could not download {what}: {}", String::from_utf8_lossy(&out.stderr).trim()));
        }
        Ok(out.stdout)
    } else {
        let p = what.strip_prefix("file://").unwrap_or(what);
        std::fs::read(p).map_err(|e| format!("{p}: {e}"))
    }
}

/// Read the index at `source` (the address or folder of updates.json).
pub fn check(source: &str) -> Result<Index, String> {
    let s = source.trim();
    if s.is_empty() {
        return Err("no update source is set: type the address or folder of updates.json".into());
    }
    let at = if s.ends_with(".json") { s.to_string() } else { resolve(s, "updates.json") };
    let bytes = fetch(&at)?;
    serde_json::from_slice(&bytes).map_err(|e| format!("{at} is not an update list: {e}"))
}

/// Download the update `e` of the index at `source`, check its SHA-256 and apply it.
pub fn download_and_apply(dir: &Path, source: &str, e: &Entry) -> Result<Applied, String> {
    let bytes = fetch(&resolve(source, &e.file))?;
    let h = sha256_hex(&bytes);
    if !h.eq_ignore_ascii_case(e.sha256.trim()) {
        return Err(format!("{} was not downloaded correctly (its SHA-256 does not match): not applied", e.file));
    }
    apply(dir, &bytes)
}

// ---------------------------------------------------------------------------------------------
// SHA-256 (FIPS 180-4)
// ---------------------------------------------------------------------------------------------

pub fn sha256(data: &[u8]) -> [u8; 32] {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01,
        0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc,
        0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
        0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
        0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08,
        0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    ];
    let mut h: [u32; 8] = [0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19];
    let mut msg = data.to_vec();
    let bits = (data.len() as u64).wrapping_mul(8);
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bits.to_be_bytes());
    for block in msg.chunks_exact(64) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([block[4 * i], block[4 * i + 1], block[4 * i + 2], block[4 * i + 3]]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ (!e & g);
            let t1 = hh.wrapping_add(s1).wrapping_add(ch).wrapping_add(K[i]).wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        for (x, y) in h.iter_mut().zip([a, b, c, d, e, f, g, hh]) {
            *x = x.wrapping_add(y);
        }
    }
    let mut out = [0u8; 32];
    for (i, v) in h.iter().enumerate() {
        out[4 * i..4 * i + 4].copy_from_slice(&v.to_be_bytes());
    }
    out
}

pub fn sha256_hex(data: &[u8]) -> String {
    sha256(data).iter().map(|b| format!("{b:02x}")).collect()
}

// ---------------------------------------------------------------------------------------------
// Zip (stored and deflate; enough for update files)
// ---------------------------------------------------------------------------------------------

fn u16le(b: &[u8], i: usize) -> Result<u16, String> {
    b.get(i..i + 2).map(|s| u16::from_le_bytes([s[0], s[1]])).ok_or_else(|| "truncated".to_string())
}

fn u32le(b: &[u8], i: usize) -> Result<u32, String> {
    b.get(i..i + 4).map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]])).ok_or_else(|| "truncated".to_string())
}

/// The files of a zip archive (name, contents), from its central directory; CRC-checked.
pub fn zip_read(b: &[u8]) -> Result<Vec<(String, Vec<u8>)>, String> {
    // the end of central directory record: in the last 64 KiB + 22 bytes
    let lo = b.len().saturating_sub(65_557);
    let eocd = (lo..b.len().saturating_sub(21)).rev().find(|&i| b[i..i + 4] == [0x50, 0x4b, 0x05, 0x06]).ok_or("not a zip archive")?;
    let n = u16le(b, eocd + 10)? as usize;
    let mut at = u32le(b, eocd + 16)? as usize;
    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        if u32le(b, at)? != 0x0201_4b50 {
            return Err("bad central directory".into());
        }
        let method = u16le(b, at + 10)?;
        let crc = u32le(b, at + 16)?;
        let csize = u32le(b, at + 20)? as usize;
        let usize_ = u32le(b, at + 24)? as usize;
        let (nl, el, cl) = (u16le(b, at + 28)? as usize, u16le(b, at + 30)? as usize, u16le(b, at + 32)? as usize);
        let off = u32le(b, at + 42)? as usize;
        let name = String::from_utf8_lossy(b.get(at + 46..at + 46 + nl).ok_or("truncated")?).replace('\\', "/");
        at += 46 + nl + el + cl;
        if u32le(b, off)? != 0x0403_4b50 {
            return Err(format!("{name}: bad local header"));
        }
        let data_at = off + 30 + u16le(b, off + 26)? as usize + u16le(b, off + 28)? as usize;
        let raw = b.get(data_at..data_at + csize).ok_or_else(|| format!("{name}: truncated"))?;
        let data = match method {
            0 => raw.to_vec(),
            8 => {
                let mut v = Vec::with_capacity(usize_);
                flate2::read::DeflateDecoder::new(raw).read_to_end(&mut v).map_err(|e| format!("{name}: {e}"))?;
                v
            }
            m => return Err(format!("{name}: compression method {m} is not supported")),
        };
        if data.len() != usize_ || crc32fast::hash(&data) != crc {
            return Err(format!("{name}: damaged (CRC)"));
        }
        if !name.ends_with('/') {
            out.push((name, data));
        }
    }
    Ok(out)
}

/// A zip archive of `files` (deflate; plain zip, no ZIP64: update files are well under 4 GB).
pub fn zip_write(files: &[(String, Vec<u8>)]) -> Vec<u8> {
    let mut out = vec![];
    let mut central = vec![];
    // 1980-01-01 00:00 (DOS time): the archive does not depend on when it was made
    let (time, date) = (0u16, 0x21u16);
    for (name, data) in files {
        let mut enc = flate2::write::DeflateEncoder::new(Vec::new(), flate2::Compression::best());
        let _ = enc.write_all(data);
        let comp = enc.finish().unwrap_or_default();
        let (method, body) = if comp.len() < data.len() { (8u16, comp) } else { (0u16, data.clone()) };
        let crc = crc32fast::hash(data);
        let off = out.len() as u32;
        let nb = name.as_bytes();
        let mut h = vec![];
        h.extend_from_slice(&0x0403_4b50u32.to_le_bytes());
        h.extend_from_slice(&20u16.to_le_bytes()); // version needed
        h.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 names
        h.extend_from_slice(&method.to_le_bytes());
        h.extend_from_slice(&time.to_le_bytes());
        h.extend_from_slice(&date.to_le_bytes());
        h.extend_from_slice(&crc.to_le_bytes());
        h.extend_from_slice(&(body.len() as u32).to_le_bytes());
        h.extend_from_slice(&(data.len() as u32).to_le_bytes());
        h.extend_from_slice(&(nb.len() as u16).to_le_bytes());
        h.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&h);
        out.extend_from_slice(nb);
        out.extend_from_slice(&body);
        let mut c = vec![];
        c.extend_from_slice(&0x0201_4b50u32.to_le_bytes());
        c.extend_from_slice(&20u16.to_le_bytes()); // made by
        c.extend_from_slice(&h[4..30]);
        c.extend_from_slice(&0u16.to_le_bytes()); // comment length
        c.extend_from_slice(&0u16.to_le_bytes()); // disk
        c.extend_from_slice(&0u16.to_le_bytes()); // internal attributes
        c.extend_from_slice(&0u32.to_le_bytes()); // external attributes
        c.extend_from_slice(&off.to_le_bytes());
        c.extend_from_slice(nb);
        central.extend_from_slice(&c);
    }
    let cd_at = out.len() as u32;
    out.extend_from_slice(&central);
    out.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    out.extend_from_slice(&[0, 0, 0, 0]);
    out.extend_from_slice(&(files.len() as u16).to_le_bytes());
    out.extend_from_slice(&(files.len() as u16).to_le_bytes());
    out.extend_from_slice(&(central.len() as u32).to_le_bytes());
    out.extend_from_slice(&cd_at.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sha256_vectors() {
        assert_eq!(sha256_hex(b""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
        assert_eq!(sha256_hex(b"abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
        assert_eq!(sha256_hex(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
                   "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
        assert_eq!(sha256_hex(&vec![b'a'; 1_000_000]), "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
    }

    #[test]
    fn zip_round_trip() {
        let files = vec![("a.txt".to_string(), b"hello hello hello hello".to_vec()), ("d/b.bin".to_string(), vec![1, 2, 3]),
                         ("empty".to_string(), vec![])];
        let z = zip_write(&files);
        assert_eq!(zip_read(&z).unwrap(), files);
        let mut bad = z.clone();
        bad[40] ^= 0xff;
        assert!(zip_read(&bad).is_err());
    }

    #[test]
    fn versions_and_requirements() {
        assert!(newer("0.11.1", "0.11.0") && newer("1.0.0", "1.0.0-beta.1") && !newer("0.11.0", "0.11.0"));
        assert!(meets("1.0.0-beta.1", ">=1.0.0-beta.1") && meets("1.0.2", ">=1.0.0-beta.1") && !meets("0.9.0", ">=1.0.0-beta.1"));
        assert!(meets("1.13.5", "1.13") && !meets("1.12.4", "1.13") && meets("0.11.3", ">=0.11.0, <0.12"));
        assert!(!meets("", ">=0.1"));
    }

    /// D6: the full setup is offered only when no update file brings that version.
    #[test]
    fn a_setup_is_offered_only_when_needed() {
        let e = |part: Part, v: &str, req: &[(&str, &str)]| Entry { part: part.name().into(), version: v.into(),
            requires: req.iter().map(|(a, b)| (a.to_string(), b.to_string())).collect(), ..Default::default() };
        let have = |app: &str| BTreeMap::from([(Part::App.name().to_string(), app.to_string()), ("Julia".into(), "1.13.5".into())]);
        let mut i = Index { updates: vec![e(Part::App, "1.0.0-beta.9", &[("Julia", ">=1.13")])],
                            setup: Some(Setup { version: "1.0.0-beta.9".into(), ..Default::default() }) };
        assert!(i.setup_needed(&have("1.0.0-beta.9")).is_none(), "installed: whatever the running program's version");
        assert!(i.setup_needed(&have("1.0.0-beta.8")).is_none(), "the update file does it");
        i.updates[0].requires.insert("Julia".into(), ">=1.14".into());
        assert!(i.setup_needed(&have("1.0.0-beta.8")).is_some(), "it needs another Julia");
        i.updates.clear();
        assert!(i.setup_needed(&have("1.0.0-beta.8")).is_some(), "there is no update file");
    }

    #[test]
    fn paths_an_update_may_write() {
        assert!(allowed(Part::App, "kinetuslab.exe") && !allowed(Part::App, "julia_editor.exe") && !allowed(Part::App, "mujoco.dll"));
        assert!(allowed(Part::Package, "KinetusLab.jl/src/KinetusLab.jl") && allowed(Part::Package, "KinetusLab.jl/examples/06_plots.jl"));
        assert!(!allowed(Part::Package, "KinetusLab.jl/examples/Manifest.toml") && !allowed(Part::Package, "KinetusLab.jl/pluto/x.jl"));
        assert!(!allowed(Part::Package, "KinetusLab.jl/../kinetuslab.exe") && !allowed(Part::App, "/kinetuslab.exe")
            && !allowed(Part::App, "C:/x/kinetuslab.exe"));
    }

    #[test]
    fn resolve_beside_the_index() {
        assert_eq!(resolve("https://x.org/kl/updates.json", "a.kinetusupdate"), "https://x.org/kl/a.kinetusupdate");
        assert_eq!(resolve("https://x.org/kl/", "a.kinetusupdate"), "https://x.org/kl/a.kinetusupdate");
        assert_eq!(resolve("https://x.org/kl/updates.json", "https://y.org/b"), "https://y.org/b");
        assert!(resolve("C:\\share\\kl", "a.kinetusupdate").ends_with("a.kinetusupdate"));
    }

    /// A fake install folder: make, apply, refuse, clean up.
    #[test]
    fn apply_an_update() {
        let root = std::env::temp_dir().join(format!("kl_update_{}", std::process::id()));
        let (inst, stage) = (root.join("inst"), root.join("stage"));
        let _ = std::fs::remove_dir_all(&root);
        for d in [&inst, &stage] {
            std::fs::create_dir_all(d.join("KinetusLab.jl/src")).unwrap();
            std::fs::create_dir_all(d.join("KinetusLab.jl/examples")).unwrap();
        }
        std::fs::write(inst.join("kinetuslab.exe"), b"old app").unwrap();
        std::fs::write(inst.join("julia_editor.exe"), b"old editor").unwrap();
        let proj = |v: &str, deps: &str| format!("name = \"KinetusLab\"\nversion = \"{v}\"\n\n[deps]\n{deps}\n");
        std::fs::write(inst.join("KinetusLab.jl/Project.toml"), proj("1.0.0-beta.1", "Libdl = \"x\"")).unwrap();
        std::fs::write(inst.join("KinetusLab.jl/src/gone.jl"), b"old").unwrap();
        std::fs::write(inst.join("KinetusLab.jl/examples/Manifest.toml"), b"pinned").unwrap();
        write_versions(&inst, &Versions { parts: [("KinetusLab".into(), "0.11.0".into()), ("Julia Editor".into(), "0.11.0".into())].into(),
                                          ..Default::default() }).unwrap();
        // the app
        std::fs::write(stage.join("kinetuslab.exe"), b"new app").unwrap();
        let m = Manifest { part: "KinetusLab".into(), version: "0.11.1".into(), ..Default::default() };
        let up = make_update(Part::App, &stage, &m).unwrap();
        let a = apply(&inst, &up).unwrap();
        assert_eq!((a.from.as_str(), a.version.as_str(), a.files), ("0.11.0", "0.11.1", 1));
        assert_eq!(std::fs::read(inst.join("kinetuslab.exe")).unwrap(), b"new app");
        assert_eq!(installed(&inst)["KinetusLab"], "0.11.1");
        assert!(apply(&inst, &up).unwrap_err().contains("installed already"));
        // needs a newer editor
        let m2 = Manifest { part: "KinetusLab".into(), version: "0.11.2".into(),
                            requires: [("Julia Editor".into(), ">=0.12.0".into())].into(), ..Default::default() };
        let e = apply(&inst, &make_update(Part::App, &stage, &m2).unwrap()).unwrap_err();
        assert!(e.contains("needs Julia Editor >=0.12.0") && e.contains("has Julia Editor 0.11.0"), "{e}");
        // the package: src replaced as a whole, the environment's Manifest kept
        std::fs::write(stage.join("KinetusLab.jl/Project.toml"), proj("1.0.0", "Libdl = \"x\"")).unwrap();
        std::fs::write(stage.join("KinetusLab.jl/src/KinetusLab.jl"), b"module KinetusLab end").unwrap();
        std::fs::write(stage.join("KinetusLab.jl/examples/Manifest.toml"), b"other").unwrap();
        std::fs::write(stage.join("KinetusLab.jl/examples/01.jl"), b"# ex").unwrap();
        let mp = Manifest { part: "KinetusLab.jl".into(), version: "1.0.0".into(), ..Default::default() };
        let a = apply(&inst, &make_update(Part::Package, &stage, &mp).unwrap()).unwrap();
        assert_eq!(a.files, 3);
        assert!(!inst.join("KinetusLab.jl/src/gone.jl").exists() && inst.join("KinetusLab.jl/src/KinetusLab.jl").is_file());
        assert_eq!(std::fs::read(inst.join("KinetusLab.jl/examples/Manifest.toml")).unwrap(), b"pinned");
        assert_eq!(installed(&inst)["KinetusLab.jl"], "1.0.0");
        // a package that needs another Julia package: full setup
        std::fs::write(stage.join("KinetusLab.jl/Project.toml"), proj("1.0.1", "Libdl = \"x\"\nNewPkg = \"y\"")).unwrap();
        let mp = Manifest { part: "KinetusLab.jl".into(), version: "1.0.1".into(), ..Default::default() };
        assert!(apply(&inst, &make_update(Part::Package, &stage, &mp).unwrap()).unwrap_err().contains("NewPkg"));
        // nothing left behind
        cleanup(&inst);
        let left: Vec<String> = std::fs::read_dir(&inst).unwrap().flatten().map(|e| e.file_name().to_string_lossy().to_string())
            .filter(|n| n.contains("old-update") || n.starts_with(".update")).collect();
        assert!(left.is_empty(), "{left:?}");
        // an update cut off at any point (a power cut): the next start has the old package whole again,
        // and the same update then installs
        std::fs::write(stage.join("KinetusLab.jl/Project.toml"), proj("1.0.1", "Libdl = \"x\"")).unwrap();
        std::fs::write(stage.join("KinetusLab.jl/src/new.jl"), b"new").unwrap();
        let mp = Manifest { part: "KinetusLab.jl".into(), version: "1.0.1".into(), ..Default::default() };
        let up = make_update(Part::Package, &stage, &mp).unwrap();
        for k in 0..4 {
            assert_eq!(apply_until(&inst, &up, k).unwrap_err(), "cut off");
            assert!(inst.join(JOURNAL).exists());
            cleanup(&inst);
            assert_eq!(installed(&inst)["KinetusLab.jl"], "1.0.0", "cut off after {k} files");
            assert!(inst.join("KinetusLab.jl/src/KinetusLab.jl").is_file() && !inst.join("KinetusLab.jl/src/new.jl").exists());
            assert!(!inst.join(JOURNAL).exists() && !inst.join(".update-new").exists());
        }
        // … also without a start in between, and while another program holds the journal nothing is touched
        assert_eq!(apply_until(&inst, &up, 2).unwrap_err(), "cut off");
        {
            let held = std::fs::OpenOptions::new().read(true).write(true).open(inst.join(JOURNAL)).unwrap();
            held.try_lock().unwrap();
            let olds = || std::fs::read_dir(inst.join("KinetusLab.jl")).unwrap().flatten()
                .filter(|e| e.file_name().to_string_lossy().ends_with(OLD)).count();
            let n = olds();
            cleanup(&inst);
            assert!(n > 0 && olds() == n);
        }
        apply(&inst, &up).unwrap();
        assert_eq!(installed(&inst)["KinetusLab.jl"], "1.0.1");
        assert!(inst.join("KinetusLab.jl/src/new.jl").is_file() && !inst.join(JOURNAL).exists());
        // the index and a download from a folder, with the hash checked
        let ups = root.join("ups");
        std::fs::create_dir_all(&ups).unwrap();
        let m3 = Manifest { part: "Julia Editor".into(), version: "0.11.1".into(), notes: "faster start".into(), ..Default::default() };
        std::fs::write(stage.join("julia_editor.exe"), b"new editor").unwrap();
        std::fs::write(ups.join("Julia-Editor-0.11.1.kinetusupdate"), make_update(Part::Editor, &stage, &m3).unwrap()).unwrap();
        let idx = make_index(&ups, None).unwrap();
        std::fs::write(ups.join("updates.json"), serde_json::to_string(&idx).unwrap()).unwrap();
        let got = check(&ups.display().to_string()).unwrap();
        let e = got.newest(Part::Editor).unwrap().clone();
        let mut bad = e.clone();
        bad.sha256 = "00".into();
        assert!(download_and_apply(&inst, &ups.display().to_string(), &bad).unwrap_err().contains("SHA-256"));
        download_and_apply(&inst, &ups.display().to_string(), &e).unwrap();
        assert_eq!(std::fs::read(inst.join("julia_editor.exe")).unwrap(), b"new editor");
        let _ = std::fs::remove_dir_all(&root);
    }
}

// ---------------------------------------------------------------------------------------------
// Command line (the build script; also for a lab administrator)
// ---------------------------------------------------------------------------------------------

/// `kinetuslab --make-update <part> --from <staged install> --version <v> --out <file> [--requires "Part>=v"]…
/// [--notes <text>]`, `kinetuslab --make-update-index <folder> [--setup <file> --setup-version <v>]` (writes
/// updates.json there) and `kinetuslab --apply-update <file> [--dir <install folder>]`. Messages go to
/// stderr and to `<out>.log` / `<folder>/updates.log`; the exit code is 0 on success.
pub fn cli(args: &[String]) -> i32 {
    let get = |k: &str| args.iter().position(|a| a == k).and_then(|i| args.get(i + 1)).cloned();
    let all = |k: &str| -> Vec<String> {
        args.iter().enumerate().filter(|(_, a)| *a == k).filter_map(|(i, _)| args.get(i + 1).cloned()).collect()
    };
    let (log, res): (Option<PathBuf>, Result<String, String>) = match args.first().map(String::as_str) {
        Some("--make-update") => {
            let out = get("--out").map(PathBuf::from);
            let r = (|| {
                let part = args.get(1).and_then(|p| Part::from_name(p)).ok_or("--make-update <KinetusLab | \"Julia Editor\" | KinetusLab.jl>")?;
                let from = PathBuf::from(get("--from").ok_or("--from <staged install folder> is missing")?);
                let version = get("--version").ok_or("--version is missing")?;
                ver(&version).ok_or_else(|| format!("{version} is not a version"))?;
                let mut requires = BTreeMap::new();
                for r in all("--requires") {
                    let i = r.find(['>', '<', '=', '~', '^']).ok_or_else(|| format!("--requires {r}: write it as \"Part>=1.0\""))?;
                    requires.insert(r[..i].trim().to_string(), r[i..].trim().to_string());
                }
                let m = Manifest { part: part.name().into(), version, requires, notes: get("--notes").unwrap_or_default(),
                                   date: get("--date").unwrap_or_default() };
                let bytes = make_update(part, &from, &m)?;
                let out = out.clone().ok_or("--out <file> is missing")?;
                std::fs::write(&out, &bytes).map_err(|e| format!("{}: {e}", out.display()))?;
                Ok(format!("{} ({} KB, {} {})", out.display(), bytes.len() / 1024, m.part, m.version))
            })();
            (out.map(|o| o.with_extension(format!("{EXT}.log"))), r)
        }
        Some("--make-update-index") => {
            let dir = args.get(1).map(PathBuf::from);
            let r = (|| {
                let dir = dir.clone().ok_or("--make-update-index <folder>")?;
                let setup = get("--setup").map(|f| Setup { file: f, version: get("--setup-version").unwrap_or_default(),
                                                          notes: get("--setup-notes").unwrap_or_default() });
                let idx = make_index(&dir, setup)?;
                std::fs::write(dir.join("updates.json"), serde_json::to_string_pretty(&idx).unwrap_or_default() + "\n")
                    .map_err(|e| e.to_string())?;
                Ok(idx.updates.iter().map(|e| format!("{} {}", e.part, e.version)).collect::<Vec<_>>().join(", "))
            })();
            (dir.map(|d| d.join("updates.log")), r)
        }
        Some("--apply-update") => {
            let r = (|| {
                let file = args.get(1).ok_or("--apply-update <file>")?;
                let dir = get("--dir").map(PathBuf::from).or_else(install_dir).ok_or("--dir <install folder> is missing")?;
                let bytes = std::fs::read(file).map_err(|e| format!("{file}: {e}"))?;
                apply(&dir, &bytes).map(|a| a.summary())
            })();
            (get("--log").map(PathBuf::from), r)
        }
        _ => (None, Err("unknown command".into())),
    };
    let (text, code) = match &res {
        Ok(s) => (format!("ok: {s}\n"), 0),
        Err(e) => (format!("error: {e}\n"), 1),
    };
    eprint!("{text}");
    if let Some(l) = log {
        let _ = std::fs::write(l, &text);
    }
    code
}
