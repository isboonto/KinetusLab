// No console window for release builds on Windows.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

fn main() {
    // WP53 (D8): `kinetuslab --export <design.kinetus> [--param k=20 …] [--out <folder>]` writes the
    // model and its Julia controller with no window (KinetusLab.jl's lab_model(name; k = 20) calls it)
    let args: Vec<String> = std::env::args().collect();
    if args.get(1).map(String::as_str) == Some("--export") {
        std::process::exit(kinetuslab::scape::export_cli(&args[2..]));
    }
    // `kinetuslab --linearize <design> [--input …] [--output …] [--param …] --out <file.json>`: the whole
    // diagram linearised about its operating point (KinetusLab.jl's lab_linearize calls it)
    if args.get(1).map(String::as_str) == Some("--linearize") {
        std::process::exit(kinetuslab::scape::linearize_cli(&args[2..]));
    }
    // update files: make one (the build script), make the index, apply one (see kinetuslab::update::cli)
    if matches!(args.get(1).map(String::as_str), Some("--make-update" | "--make-update-index" | "--apply-update")) {
        std::process::exit(kinetuslab::update::cli(&args[1..]));
    }
    kinetuslab::gui::run();
}
