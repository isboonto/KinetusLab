//! Link against the vendored MuJoCo release and copy mujoco.dll next to the executable
//! so `cargo run`, `cargo test` and the built app just work.
use std::{env, fs, path::PathBuf};

/// The MuJoCo release in third_party/ (must match the version src/ffi.rs was generated for).
const MUJOCO: &str = "mujoco-4.1.0";

fn main() {
    let manifest = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let mj = manifest.join("third_party").join(MUJOCO);
    println!("cargo::rustc-link-search=native={}", mj.join("lib").display());
    println!("cargo::rustc-env=MUJOCO_DIR={}", mj.display());
    let dll = mj.join("bin/mujoco.dll");
    println!("cargo::rerun-if-changed={}", dll.display());
    println!("cargo::rerun-if-changed=build.rs");
    icons(&manifest);
    // OUT_DIR = target/<profile>/build/<pkg>-<hash>/out  ->  target/<profile>
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    if let Some(profile_dir) = out.ancestors().nth(3) {
        if dll.exists() {
            let _ = fs::copy(&dll, profile_dir.join("mujoco.dll"));
            let deps = profile_dir.join("deps");
            if deps.exists() {
                let _ = fs::copy(&dll, deps.join("mujoco.dll")); // for `cargo test`
            }
        }
    }
}

/// Windows: embed the program icons (taskbar, Explorer, Alt+Tab) in the two executables, with the
/// Windows SDK's resource compiler. kinetuslab.exe: 1 KinetusLab, 2 Analysis, 3 Model Editor,
/// 4 Scopes (ids in src/gui/taskbar.rs); julia_editor.exe: 1 Julia Editor. Without rc.exe the programs
/// build as before (no embedded icon) and a warning says so.
fn icons(manifest: &std::path::Path) {
    if env::var("CARGO_CFG_WINDOWS").is_err() {
        return;
    }
    let a = manifest.join("assets");
    let sets: [(&str, Vec<std::path::PathBuf>); 2] = [
        ("kinetuslab", vec![a.join("icon.ico"), a.join("icons/analysis.ico"), a.join("icons/model_editor.ico"), a.join("icons/scopes.ico")]),
        ("julia_editor", vec![a.join("icons/julia_editor.ico")]),
    ];
    let Some(rc) = rc_exe() else {
        println!("cargo::warning=rc.exe (Windows SDK) not found: the programs are built without their icons");
        return;
    };
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    for (bin, files) in sets {
        let mut text = String::new();
        for (i, f) in files.iter().enumerate() {
            println!("cargo::rerun-if-changed={}", f.display());
            text += &format!("{} ICON \"{}\"\n", i + 1, f.display().to_string().replace('\\', "/"));
        }
        let rc_file = out.join(format!("{bin}.rc"));
        let res = out.join(format!("{bin}.res"));
        fs::write(&rc_file, text).unwrap();
        let ok = std::process::Command::new(&rc).arg("/nologo").arg("/fo").arg(&res).arg(&rc_file)
            .status().is_ok_and(|s| s.success());
        if ok {
            println!("cargo::rustc-link-arg-bin={bin}={}", res.display());
        } else {
            println!("cargo::warning=rc.exe could not compile the icons of {bin}");
        }
    }
}

/// rc.exe from PATH or the newest Windows 10/11 SDK.
fn rc_exe() -> Option<PathBuf> {
    if std::process::Command::new("rc.exe").arg("/?").output().is_ok() {
        return Some(PathBuf::from("rc.exe"));
    }
    let root = PathBuf::from(env::var("ProgramFiles(x86)").unwrap_or_else(|_| r"C:\Program Files (x86)".into()))
        .join("Windows Kits").join("10").join("bin");
    let mut vers: Vec<PathBuf> = fs::read_dir(&root).ok()?.flatten().map(|e| e.path())
        .filter(|p| p.join("x64").join("rc.exe").is_file()).collect();
    vers.sort();
    vers.pop().map(|v| v.join("x64").join("rc.exe"))
}
