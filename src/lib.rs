//! KinetusLab — teaching app for System Modelling and Analysis (Rust edition).
//!
//! * [`mj`]      thin wrapper over the MuJoCo C API (+ OpenGL rendering)
//! * [`models`]  built-in parameterised systems and their analytical models
//! * [`builder`] systems assembled from parts (system builder): MJCF, equations, theory
//! * [`core`]    simulation, linearisation, metrics, frequency response, PID
//! * [`mechanics`] equations of motion as formulas and free-body forces, read from MuJoCo
//! * [`linalg`]  eigenvalues, polynomials, matrix log/exp, transfer functions
//! * [`julia`]   bridge to a Julia process running a KinetusLab.jl controller
//! * [`gui`]     the egui desktop application

/// The program's per-user folder inside `base` (`%APPDATA%` or `Documents`): `base\KinetusLab`.
/// Before 0.10 the program was called "MuJoCo Lab". With `migrate` (the app's own `%APPDATA%` folder) an old
/// `base\MuJoCo Lab` is renamed the first time, and the saved paths in its settings are changed to match;
/// without it (`Documents`, which holds the user's own scripts) an existing old folder simply stays in use.
/// A run from the source tree or a test run (MUJOCO_LAB_MODELS) never renames anything.
pub fn app_folder(base: &std::path::Path, migrate: bool) -> std::path::PathBuf {
    let new = base.join("KinetusLab");
    let old = base.join("MuJoCo Lab");
    if new.exists() || !old.is_dir() {
        return new;
    }
    let dev = std::env::var_os("MUJOCO_LAB_MODELS").is_some()
        || std::env::current_exe().is_ok_and(|e| e.starts_with(env!("CARGO_MANIFEST_DIR")));
    if !migrate || dev || std::fs::rename(&old, &new).is_err() {
        return old; // still open in an older copy of the program: use it as it is
    }
    // settings written by 0.9 keep absolute paths into the old folder (script folder, recent files)
    let esc = |p: &std::path::Path| serde_json::to_string(&p.display().to_string()).unwrap_or_default();
    let (o, n) = (esc(&old), esc(&new));
    let (o, n) = (o.trim_matches('"'), n.trim_matches('"'));
    let from = new.join("mujoco_lab_settings.json");
    if let Ok(s) = std::fs::read_to_string(&from) {
        let _ = std::fs::write(new.join("kinetuslab_settings.json"), s.replace(o, n));
    }
    new
}

pub mod arduino;
pub mod circuit;
pub mod closed;
pub mod pty;
pub mod term;
pub mod core;
pub mod export;
pub mod ffi;
pub mod builder;
pub mod scape;
pub mod gui;
pub mod julia;
pub mod linalg;
pub mod lti;
pub mod mechanics;
pub mod link;
pub mod mj;
pub mod plotfig;
pub mod models;
pub mod toolbox;
pub mod update;
