// Julia Editor: KinetusLab's MATLAB-style Julia IDE.
// No console window for release builds on Windows.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

fn main() {
    kinetuslab::gui::ide::run();
}
