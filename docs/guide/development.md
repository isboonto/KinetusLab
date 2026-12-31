# Development

[← KinetusLab](../../README.md) · [The app](app.md) · [Model files](model-files.md) · [Julia](julia.md) · [Setup and updates](installer.md)

Building KinetusLab from its source, how the code is arranged, and the tests.

* **Physics:** MuJoCo 4.1.0 through our own generated FFI bindings (`src/ffi.rs`, raw C API, dynamically linked)
* **GUI:** egui / eframe 0.35 (OpenGL). MuJoCo's own renderer draws the 3-D view inside the window.
* **Numerics:** nalgebra (eigenvalues, matrix exp/log, least squares)

## Build and run

Clone this repository and [KinetusLab.jl](https://github.com/isboonto/KinetusLab.jl) side by side (the installer
bundles `../KinetusLab.jl`), put MuJoCo in `third_party` (below), then:

```powershell
cargo run --release
```

The first build takes about a minute. After that, `target\release\kinetuslab.exe` starts directly
(`mujoco.dll` is copied next to it by the build script). Pass a file to open it in the Model Editor:
`kinetuslab.exe path\to\model.xml`. The Julia IDE is `target\release\julia_editor.exe`
(`cargo run --release --bin julia_editor`); pass a `.jl` file to open it.

Requirements: Rust 1.92 or newer, and MuJoCo 4.1.0: download `mujoco-4.1.0-windows-x86_64.zip` from
<https://github.com/google-deepmind/mujoco/releases> and unzip it to `third_party/mujoco-4.1.0` (so that
`third_party/mujoco-4.1.0/bin/mujoco.dll` exists; it is not in git). `third_party/eframe-0.35.0-compat` is eframe
0.35.0 with a one-line change (see `Cargo.toml`).

## Code layout

| File | Contents |
|---|---|
| `src/mj.rs` | Safe wrapper over the MuJoCo C API: `Model`, `Data`, `GlScene` (rendering). The only file that calls `ffi` |
| `src/ffi.rs` | Generated MuJoCo C bindings (structs, enums, functions). Do not edit; see below |
| `src/models.rs` | The eight built-in systems: parameters, MJCF generator, analytical state-space model |
| `src/scape.rs` | KinetusLab (Simscape style): blocks, ports, frame network → MJCF, signal-block simulation loop, templates, files, conversion of old designs |
| `src/toolbox.rs`, `toolboxes/` | Toolboxes: folders of blocks and examples (read, check, save); `toolboxes/` has the ones that come with the program, compiled into it |
| `src/builder.rs` | The earlier System Builder's designs (still read: saved models, conversion): parts, MJCF generator, equations of motion and linear model |
| `src/core.rs` | Simulation, input signals, linearisation, metrics, stepped-sine frequency response, PID |
| `src/linalg.rs` | Polynomials, roots, `ss2tf`, matrix exponential and logarithm, least squares |
| `src/julia.rs` | Starting Julia (bundled or from PATH, process-tree stop) and the bridge to `KinetusLab.serve()` (no page uses it since the PID page was removed in 0.10.13) |
| `src/lti.rs` | The linear model with several inputs and outputs: G(s) per entry, G(0), PBH test, transmission zeros, RGA, `c2d` (ZOH, Tustin), step |
| `src/gui/block_help.rs` | Block help: a reference page per block (description, equation, ports, parameters, MuJoCo element, Simulink/Simscape match, models that use it) and its window |
| `src/link.rs` | The link server: Julia drives the app over TCP |
| `src/arduino.rs`, `arduino/KinetusLabIO/` | Arduino Connected IO: the serial protocol, the COM port, the pretend board for tests; the board's sketch |
| `src/gui/` | `mod.rs` (window, menus, link), `common.rs` (shared widgets), `pick.rs` (what the Analysis pages analyse), `diagram_pic.rs` (its small picture), `last_run.rs` (the last ▶ Run behind the Response), `theme.rs`, `view3d.rs`, `tex.rs` (LaTeX), `jl_syntax.rs` (Julia editor), one `tab_*.rs` per page or window (`tab_scape.rs` KinetusLab, `tab_julia.rs` the Julia page; Builder and Editor are immediate viewports), `ide.rs` Julia Editor |
| `src/bin/julia_editor.rs` | The IDE's executable |
| `assets/julia_ide_server.jl`, `assets/ide_examples/` | The IDE's Julia side and its examples (compiled into the IDE) |
| `build.rs` | Links `third_party/mujoco-4.1.0/lib/mujoco.lib` and copies `mujoco.dll` next to the executable |
| `third_party/eframe-0.35.0-compat` | eframe patched to request an OpenGL *compatibility* profile, which MuJoCo's fixed-function renderer needs, and to serve screenshots of immediate viewports (the Builder and Editor windows) |

## MuJoCo bindings

No published Rust crate supports MuJoCo 4.x on Rust 1.92 yet, so the app uses its own bindings.
`tools/gen_ffi.py` writes `src/ffi.rs` from the `mujoco.introspect` tables that ship with the official
MuJoCo Python package (Google DeepMind's machine-readable description of every public struct, enum
and function). It also writes `tests/ffi_layout.rs`, which checks the size, alignment and every field
offset of all 65 Rust structs against what the MSVC C compiler produces from the real headers.

To move to another MuJoCo version: unpack its Windows release into `third_party/mujoco-X.Y.Z`,
`pip install mujoco==X.Y.Z`, change `MUJOCO` in `build.rs`, then run (needs Visual Studio Build Tools):

```powershell
powershell -File tools\regen_ffi.ps1
```

Fix any compile errors in `src/mj.rs` and run the tests.

**Switching to the standard `mujoco-rs` crate later.** All MuJoCo calls go through `src/mj.rs`. Add
`mujoco-rs` to `Cargo.toml`, change the `use crate::ffi;` line in `mj.rs` to
`use mujoco_rs::mujoco_c as ffi;`, and let `Model::from_xml` use `MjModel::from_xml_string`. Then delete
`src/ffi.rs`, `tests/ffi_layout.rs`, `tools/` and the link lines in `build.rs`. The rest of the app does not change.
Note that bindgen-style crates expose enums as Rust enums (`mjtObj_::mjOBJ_JOINT as i32`), while
`ffi.rs` uses plain `i32` constants, so a few call sites need `as i32`.

## Tests

```powershell
cargo test --release
```

`tests/ffi_layout.rs` checks the binding layout (above). Ten integration tests (`tests/theory.rs`) check MuJoCo against the analytical theory: linearised
matrices, step responses, parameter identification, Bode gain and phase, cart-pole and Furuta-pendulum stability,
the cart-pole transfer function, closed-loop PID, custom XML and error reporting. Unit tests cover the matrix
log/exp, polynomial roots, `ss2tf` and the TeX parser (every built-in equation must parse).
`tests/arduino.rs` runs Arduino models on the pretend board. It checks:
- a PWM-driven motor's encoder angle against the motor's exact response, within one count;
- one read and one write per sample, and the outputs switched off at the end;
- the pin checks, and that analyses and the Julia export refuse such models;
- a board that stops answering mid-run;
- the limits of 16 blocks and 2 encoders (`tests/results.rs`);
- Arduino blocks inside a subsystem, the live buffer and the file round trip;
- real-time pacing, and rounding Ts to a multiple of h.
- the two Arduino examples do what their cards say (the LED blinks at 1 Hz; the motor reaches 15 rad/s with about
  5 % overshoot and a duty near 128);
- the motor block's volts both ways, the motion sensor's units, the Mega's pins and the MinSeg examples.

The unit tests in `src/arduino.rs` cover the framing (noise, false starts and bad checksums), a lost byte, a board that restarts, and the output limits.
`tests/scape_julia.rs` runs the Builder models (PID, MPC, LQR, relay and lead-lag loops, examples and labs, the
rotary pendulum and the ball and beam) in KinetusLab.jl with the generated controller and checks that the motion and
every Scope signal equal KinetusLab's own run (skipped without Julia). The tests in `tests/scape.rs` check the
KinetusLab: the LQR design equals ControlSystemsBase's `lqr` (to 1e-6) and names what is miswired, the MPC model
from linearisation tracks a step within 2 %, every template and example builds and runs and its file reads
back, the Virtual controls labs match their textbook values (steady speeds and hill loss, MuJoCo vs the transfer functions, PID overshoot and settling, the rigs balance and track), moved wires are saved and do not change the physics, each example does what it says (arm and crane reach their targets, the quarter car starts at rest and
rises by the bump, the coupled pendulums exchange energy, the motor reaches 1 rad within ±12 V), a run can be
stopped from another thread, the point-mass pendulum's period, the mass-spring-damper's static gain F/k, the PID templates (pendulum
reaches its reference, cart-pole stays upright), a joint wired backwards, transfer functions (first and second
order) and the integrator, the error messages (floating solid, massless joint, kinematic and algebraic loops,
frame/signal mix-ups) and that converted System Builder designs have the same poles in MuJoCo.
Twelve tests in `tests/builder.rs` compare the System Builder's derived linear model with MuJoCo's
linearisation for every template and a larger design, and check validation, JSON round trips and
saving through the system list, design files, the live link to the Analysis window, undo/redo, and the rotary arm (Furuta template against the built-in model; hanging pendulum on a sprung arm, arm next to a mass).
`tests/julia_bridge.rs` starts a real Julia process. It checks script errors and the setup reply, and checks that
Julia's LQR balances the built-in cart-pole with the app simulating (it reports the round-trip time).
If Julia or KinetusLab.jl is not found, it passes with a note that it was skipped.
`tests/link.rs` parses every link command and checks a full TCP round trip (commands, answers, errors).

For a visual check, `MUJOCO_LAB_SCREENSHOT=<folder>` makes the app save one PNG per page and window and exit:
`tab0`–`tab3` the Analysis window's first four pages (Response, Frequency response, Linearisation, Control (Julia)), `tab4`
the KinetusLab window, `tab5` the Model Editor window, `tab6` the Scopes window, `tab7` the Mechanics page. `MUJOCO_LAB_SHOT_FROM=<n>` starts at
`tab<n>` and `MUJOCO_LAB_SHOT_WAIT=<frames>` waits longer before each shot (for a live Julia run). (The vendored
eframe was patched so screenshots also work for the extra windows.)
`MUJOCO_LAB_SYSTEM=<key>` (for example `cartpole`, or `custom:<name>`) preselects a system, and
`MUJOCO_LAB_BUILDER=<n>` loads KinetusLab
template n (0 = pendulum with PID, 2 = mass-spring-damper, 4 = cart-pole, 5 = Furuta, 6 = empty, 7 = MPC, 8 = LQR
cart-pole, 9 = relay), `MUJOCO_LAB_EXAMPLE=<n>` loads example n (0 = robot arm … 5 = DC motor),
`MUJOCO_LAB_LAB=<n>` loads Virtual controls lab n (0 = Lab 1a … 9 = ball and plate; the Analysis window follows it),
`MUJOCO_LAB_GALLERY=<section>` opens the Examples window, `MUJOCO_LAB_GALLERY_MODEL=<text>` opens the first Examples
card whose name contains it, `MUJOCO_LAB_SAVE=<file>` saves the model there (Save as… without the dialog),
`MUJOCO_LAB_EXPORT_JULIA=<folder>` writes *File ▸ Export as Julia code* into `<folder>/<name>_julia`, `MUJOCO_LAB_ASK_SCRIPT=1`
shows the new-model script dialog in screenshots, `MUJOCO_LAB_DESIGN=<file>` opens a `.kinetus` or
`.design.json` file and `MUJOCO_LAB_SCAPE_RUN=1` runs it, `MUJOCO_LAB_SCAPE_OVERLAY="Block.field=value"` turns on
Keep previous runs, runs the model, sets that field (e.g. `Kd.k=0.05`) and runs it again,
`MUJOCO_LAB_SCAPE_FLIP=<block,…>` flips blocks, `MUJOCO_LAB_SCAPE_EXPR="block|field label|expression"` types an
expression into a field (e.g. `Kd|Gain k|1/20`), `MUJOCO_LAB_RESPONSE_VIEW=bode` runs the whole-diagram sweep
of the Frequency response page once, `MUJOCO_LAB_ANALYSE=plant` starts with *Plant only*, `MUJOCO_LAB_RESPONSE_INPUTS=all` ticks every source and Scope signal on the whole-diagram pages,
`MUJOCO_LAB_JULIA_BOX=1` opens the Julia commands box, `MUJOCO_LAB_LINEAR_TS=<Ts>` turns on the Linearisation
page's discrete model, `MUJOCO_LAB_MECH_PART=<n>` cuts part n free on the Mechanics page, `MUJOCO_LAB_CANVAS_WINDOW=<subsystem name or model>` opens a canvas window (`MUJOCO_LAB_WIN_SHOT=<file.png>` saves its screenshot), `MUJOCO_LAB_SCOPES_SPLIT=1` gives each Scope its own window (`MUJOCO_LAB_SCOPE_WIN_SHOT=<folder>` saves a screenshot of each), `MUJOCO_LAB_GALLERY_SCROLL=<px>` scrolls the Examples cards, `MUJOCO_LAB_BLOCK_HELP=<block name>` opens that block's help page (`=list`: the block
reference; `MUJOCO_LAB_BLOCK_HELP_LIST=1` adds the list), `MUJOCO_LAB_LIB_ONLY=<k>` shows one library (after the built-in ones: Toolboxes), `MUJOCO_LAB_TOOL_ADD=<name,…>` adds toolbox blocks, `MUJOCO_LAB_TOOL_EXAMPLE=<name>` opens a toolbox example, `MUJOCO_LAB_TOOL_SAVE=1` (with `MUJOCO_LAB_SCAPE_SELECT`) opens *Save to Library*, `MUJOCO_LAB_ASK_SAVE=1` shows the *Save changes?* question, `MUJOCO_LAB_SHOW_RECOVER=1` lets a screenshot show the *Recover your work?* question, `MUJOCO_LAB_SCAPE_FILTER=<text>` types that into KinetusLab's library search,
`MUJOCO_LAB_EDITOR_XML=<file>` loads an MJCF file into the Model Editor, `MUJOCO_LAB_SCAPE_SELECT=<block>` selects
a block (its dialog opens; with `MUJOCO_LAB_SCAPE_LQR="q1 … qn; R"` a State Feedback block's LQR panel opens and
designs, with `MUJOCO_LAB_SCAPE_MPC=1` an MPC block takes its model from linearisation),
`MUJOCO_LAB_SCAPE_MENU="<block>|<item>"` (or `wire:<block>.<port>|<item>`, `background|<item>`) chooses that item of the
right-click menu, and shows the menu when the item is empty, `MUJOCO_LAB_BUILDER_MENU=<menu>` keeps a menu open
(`Analyse`, `📈 Analyse ▾`), `MUJOCO_LAB_SCAPE_MASK_UI=dialog:<block>` (or `editor:<block>`, `under:<block>`) opens a masked subsystem's
parameter dialog, its Mask Editor or looks under its mask; add `MUJOCO_LAB_SYSTEM=builder` to make
the Analysis window follow it. `MUJOCO_LAB_THEME=light|dark|contrast|sepia|midnight|colourblind` picks a theme and
`MUJOCO_LAB_SIZE=1100x700` the initial window size. Use `MUJOCO_LAB_MODELS=<temp folder>` in tests so they do not touch your models and settings (the settings
file and the Julia link files go to its `_settings` subfolder). `MUJOCO_LAB_PAGE=time|freq|linear|julia` opens an Analysis page,
`MUJOCO_LAB_DIAGRAM_LARGE=1` shows the large picture of the diagram,
`MUJOCO_LAB_SIM_TIME=<s>` sets the Analysis simulation time, `MUJOCO_LAB_TS=<s>` its sampling time and
`MUJOCO_LAB_PHYSICS_DT=<s>` the Analysis physics step (not KinetusLab's Time step h). `MUJOCO_LAB_BLOCK=reference`
selects the reference block.

The IDE: `MUJOCO_LAB_SCREENSHOT=<file.png>` saves the window once Julia is idle and exits;
`MUJOCO_LAB_IDE_RUN=<code>` runs code once Julia is ready (`F5` runs the open file, `NOTEBOOK:<path>` writes
a new notebook and opens it in Pluto); `MUJOCO_LAB_IDE_FOLDER=<dir>` sets the current folder,
`MUJOCO_LAB_IDE_FONT=<pt>` and `MUJOCO_LAB_IDE_ZOOM=<factor>` set the font and interface size, `MUJOCO_LAB_IDE_MODE=pluto` opens in Pluto mode and `MUJOCO_LAB_NO_BROWSER=1` prints notebook addresses
(`OPEN <url>` on stderr) instead of opening the browser.
