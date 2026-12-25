//! Which model name, and so which Julia Function code (`<name>_<block>.jl` in the scripts folder), each
//! model file has: `code_names.json` beside the settings. Two model files of one name in different
//! folders (week1\pendulum, week2\pendulum) would share their code: the second one opened or saved gets
//! a free name (pendulum2), which it keeps from then on, also when the model is not saved.
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::sync::Mutex;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Entry {
    pub file: PathBuf,
    /// the model's name here
    pub name: String,
    /// the name in the file (another one until the model is saved)
    pub was: String,
    /// the file's content when it was opened or saved: a moved or copied file is found by it
    pub sum: String,
}

/// The name a model gets, and the model name whose code it starts from.
#[derive(Debug, PartialEq)]
pub struct Named {
    pub name: String,
    pub from: String,
    /// the model file that has the asked name
    pub taken_by: Option<PathBuf>,
}

fn same(a: &Path, b: &Path) -> bool {
    a.to_string_lossy().to_lowercase() == b.to_string_lossy().to_lowercase()
}

/// Whether the model file is still there. One on a drive that is not connected counts as there: it
/// comes back with its code.
fn there(f: &Path) -> bool {
    f.is_file() || f.ancestors().last().is_some_and(|root| !root.exists())
}

/// The model file with `name`, other than `me`.
fn owner<'a>(all: &'a [Entry], me: &Path, name: &str, there: &dyn Fn(&Path) -> bool) -> Option<&'a Entry> {
    all.iter().find(|e| e.name.to_lowercase() == name.to_lowercase() && !same(&e.file, me) && there(&e.file))
}

/// The name of the model file `me` (content `sum`), which says it is called `name`. `free`: a name like
/// the given one that no code has.
fn pick(all: &[Entry], me: &Path, name: &str, sum: &str, there: &dyn Fn(&Path) -> bool, free: &dyn Fn(&str) -> String) -> Named {
    let keeps = |n: &str| owner(all, me, n, there).is_none();
    let by = |n: &str| owner(all, me, n, there).map(|e| e.file.clone());
    // opened before, and not saved since it was given another name
    if let Some(e) = all.iter().find(|e| same(&e.file, me) && e.was == name) {
        if keeps(&e.name) {
            return Named { name: e.name.clone(), from: e.name.clone(), taken_by: by(name) };
        }
    }
    // the same file from another place: moved (the old one is gone) or copied
    let twins: Vec<&Entry> = all.iter().filter(|e| !same(&e.file, me) && e.was == name && e.sum == sum).collect();
    let near = |e: &&&Entry| e.file.parent().and_then(|p| p.file_name()) == me.parent().and_then(|p| p.file_name());
    let gone: Vec<&Entry> = twins.iter().copied().filter(|e| !there(&e.file) && keeps(&e.name)).collect();
    if let Some(e) = gone.iter().find(near).or(gone.first()) {
        return Named { name: e.name.clone(), from: e.name.clone(), taken_by: by(name) };
    }
    if keeps(name) {
        return Named { name: name.into(), from: name.into(), taken_by: None };
    }
    let from = twins.iter().find(near).or(twins.first()).map_or(name, |e| e.name.as_str());
    Named { name: free(name), from: from.into(), taken_by: by(name) }
}

static LOCK: Mutex<()> = Mutex::new(());

fn list() -> PathBuf {
    super::settings_dir().join("code_names.json")
}

fn read() -> Vec<Entry> {
    std::fs::read_to_string(list()).ok().and_then(|t| serde_json::from_str(&t).ok()).unwrap_or_default()
}

fn write(all: &[Entry]) {
    let p = list();
    let tmp = p.with_extension(format!("tmp{}", std::process::id()));
    if let Some(d) = p.parent() {
        let _ = std::fs::create_dir_all(d);
    }
    // (without the list the models share code as before: not worth a message)
    if std::fs::write(&tmp, serde_json::to_string_pretty(all).unwrap_or_default()).is_ok() && std::fs::rename(&tmp, &p).is_err() {
        let _ = std::fs::remove_file(&tmp);
    }
}

fn full(f: &Path) -> PathBuf {
    f.canonicalize().unwrap_or_else(|_| {
        // (a file about to be written)
        f.parent().and_then(|p| p.canonicalize().ok()).zip(f.file_name()).map_or(f.to_path_buf(), |(p, n)| p.join(n))
    })
}

fn sum(f: &Path) -> String {
    std::fs::read(f).map(|b| crate::update::sha256_hex(&b)).unwrap_or_default()
}

/// Models of the system list share their code with the model they were added from.
fn listed(f: &Path) -> bool {
    f.parent().is_some_and(|p| same(&full(p), &full(&super::common::models_dir())))
}

/// `name`, or a name like it that no model file and no code file has.
fn free(all: &[Entry], name: &str) -> String {
    let mut files: Vec<String> = std::fs::read_dir(super::tab_julia::script_folder())
        .map(|r| r.flatten().map(|e| e.file_name().to_string_lossy().to_string()).collect()).unwrap_or_default();
    files.extend(all.iter().map(|e| format!("{}_Fn.jl", e.name)));
    crate::scape::free_model_name(name, &files)
}

/// The model `file` with Julia Function blocks was opened, and says it is called `name`: the name it has
/// from now on.
pub fn opened(file: &Path, name: &str) -> Option<Named> {
    if listed(file) {
        return None;
    }
    let _l = LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (mut all, me, s) = (read(), full(file), sum(file));
    let n = pick(&all, &me, name, &s, &there, &|n| free(&all, n));
    let entry = Entry { file: me.clone(), name: n.name.clone(), was: name.into(), sum: s };
    // (a moved file's old place no longer has the name)
    let stale = |e: &Entry| same(&e.file, &me) || (e.name == n.name && !there(&e.file));
    if !all.contains(&entry) || all.iter().any(|e| *e != entry && stale(e)) {
        all.retain(|e| !stale(e));
        all.push(entry);
        write(&all);
    }
    Some(n)
}

/// The name for a model that is about to be saved in `file` as `name` (`now`: its name until now, whose
/// code it has).
pub fn saving(file: &Path, name: &str, now: &str) -> Named {
    let own = |n: &str| Named { name: n.into(), from: n.into(), taken_by: None };
    let as_is = || Named { name: name.into(), from: now.into(), taken_by: None };
    if listed(file) {
        return as_is();
    }
    let _l = LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (all, me) = (read(), full(file));
    // saved over a model: its name, whose code goes with it (kept as .bak)
    if let Some(e) = all.iter().find(|e| same(&e.file, &me) && e.was == name && owner(&all, &me, &e.name, &there).is_none()) {
        return Named { taken_by: owner(&all, &me, name, &there).map(|e| e.file.clone()), ..own(&e.name) };
    }
    match owner(&all, &me, name, &there) {
        Some(e) => Named { name: free(&all, name), from: now.into(), taken_by: Some(e.file.clone()) },
        // code of a model that was not opened since the names are kept: not written over
        None if name != now && !me.is_file() && free(&[], name) != name => Named { name: free(&all, name), from: now.into(), taken_by: None },
        None => as_is(),
    }
}

/// The model was saved in `file` as `name`. (`code`: it has Julia Function blocks)
pub fn saved(file: &Path, name: &str, code: bool) {
    if listed(file) {
        return;
    }
    let _l = LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let (mut all, me) = (read(), full(file));
    let n = all.len();
    all.retain(|e| !same(&e.file, &me));
    if code {
        all.push(Entry { sum: sum(&me), file: me, name: name.into(), was: name.into() });
    } else if all.len() == n {
        return;
    }
    write(&all);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn e(file: &str, name: &str, was: &str, sum: &str) -> Entry {
        Entry { file: file.into(), name: name.into(), was: was.into(), sum: sum.into() }
    }

    #[test]
    fn a_name_belongs_to_one_model_file() {
        let all = [e("C:/w1/p.kinetus", "p", "p", "one"), e("C:/w2/p.kinetus", "p2", "p", "two"), e("C:/w3/p.kinetus", "p3", "p", "one")];
        let go = |me: &str, name: &str, sum: &str, gone: &[&str]| {
            let n = pick(&all, Path::new(me), name, sum, &|f| !gone.iter().any(|g| Path::new(g) == f), &|n| format!("{n}9"));
            (n.name, n.from, n.taken_by.is_some())
        };
        let is = |a: &str, b: &str, t: bool| (a.to_string(), b.to_string(), t);
        // known files keep their names (Windows paths and names ignore case)
        assert_eq!(go("c:/W1/P.kinetus", "p", "changed", &[]), is("p", "p", false));
        assert_eq!(go("C:/w2/p.kinetus", "p", "changed", &[]), is("p2", "p2", true));
        // another model put in its place has its own name
        assert_eq!(go("C:/w2/p.kinetus", "robot", "x", &[]), is("robot", "robot", false));
        // an unknown file of a taken name, a copy of a known one, a moved one
        assert_eq!(go("C:/w4/p.kinetus", "P", "x", &[]), is("P9", "P", true));
        assert_eq!(go("C:/w4/p.kinetus", "p", "two", &[]), is("p9", "p2", true));
        assert_eq!(go("C:/w4/p.kinetus", "p", "two", &["C:/w2/p.kinetus"]), is("p2", "p2", true));
        // a course folder moved with two equal models: each finds its own by its folder
        let both = ["C:/w1/p.kinetus", "C:/w3/p.kinetus"];
        assert_eq!(go("D:/w3/p.kinetus", "p", "one", &both), is("p3", "p3", false));
        assert_eq!(go("D:/w1/p.kinetus", "p", "one", &both), is("p", "p", false));
        // the owner deleted: the name is free
        assert_eq!(go("C:/w4/p.kinetus", "p", "x", &["C:/w1/p.kinetus"]), is("p", "p", false));
    }
}
