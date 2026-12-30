# KinetusLab

**KinetusLab** is a free teaching app for a first course in system modelling and control. Students draw a mechanism
and its controller as a block diagram (Simscape and Simulink style, with an electrical library), run it with the
MuJoCo physics engine in 3-D, and analyse it: step and frequency response, whole-diagram linearisation, poles and
transfer functions, PID and state feedback. **Julia Editor**, a MATLAB-style Julia IDE, and the **KinetusLab.jl**
package drive the same models from Julia.

* **Website and download:** <https://isboonto.github.io/KinetusLab/>
  (Windows 10/11 x64; the setup includes Julia, so nothing else needs installing)
* **Releases:** <https://github.com/isboonto/KinetusLab/releases>
* **Julia package:** <https://github.com/isboonto/KinetusLab.jl>
* **Support:** KinetusLab is free; if it helps your course, you can support it through
  [GitHub Sponsors](https://github.com/sponsors/isboonto).
* **Licence:** code MIT, teaching material CC BY 4.0 (see `LICENSE` and `LICENSE-docs.md`). Author: Sudchai Boonto.

KinetusLab is not part of the MuJoCo project; it is powered by the MuJoCo physics engine (Apache 2.0).

The rest of this file is the full technical description of the app, for lecturers and developers.

---

KinetusLab's Rust edition (an earlier Python/PyQt6 version is not part of this repository).

> **New name (0.10).** This program was called *MuJoCo Lab* up to 0.9, and its Julia IDE *Julia Lab*. It is not
> part of the MuJoCo project; it is **powered by** the MuJoCo physics engine. What changed:
> `kinetuslab.exe` and `julia_editor.exe`; the Julia package `KinetusLab.jl` (`using KinetusLab`; old scripts with
> `using MuJoCoLab` still work for now, through the small `compat/MuJoCoLab` package); new model files are
> `<name>.kinetuslab.xml`. The first start moves `%APPDATA%\MuJoCo Lab` (your models, settings, Julia caches) to
> `%APPDATA%\KinetusLab`; `Documents\MuJoCo Lab` (your scripts) stays where it is and is still used. The setup removes
> an installed MuJoCo Lab first and installs KinetusLab in its own folder. Test hooks keep their `MUJOCO_LAB_*` names.
The same analyses, the same built-in systems and more (eight in all), as one native executable —
plus **Julia Editor**, a MATLAB-style Julia IDE (`julia_editor.exe`) that drives the app: students write and
run Julia there (editor, command window, workspace, Pluto notebooks), and KinetusLab is the
simulator, 3-D viewer and plotter.

* **Physics:** MuJoCo 4.1.0 through our own generated FFI bindings (`src/ffi.rs`, raw C API, dynamically linked)
* **GUI:** egui / eframe 0.35 (OpenGL). MuJoCo's own renderer draws the 3-D view inside the window.
* **Numerics:** nalgebra (eigenvalues, matrix exp/log, least squares)

## Run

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

## Installer (for students)

```powershell
powershell -ExecutionPolicy Bypass -File installer\build_installer.ps1
```

This builds `dist\KinetusLab-<version>-Setup.exe` with Inno Setup 6 (`winget install JRSoftware.InnoSetup`).
The installer bundles Julia, KinetusLab.jl and Pluto.jl for Julia Editor, which makes it
large (see *Julia* below). Add `-NoJulia` for the small installer without them (about 7 MB). The setup:

* installs *just for me* by default with no admin rights (`%LOCALAPPDATA%\Programs\KinetusLab`). An admin can pick *all users* (`Program Files`);
* includes the app, Julia Editor (`julia_editor.exe`), `mujoco.dll`, MuJoCo's `simulate.exe` viewer, and the VC++ runtime DLLs, so nothing else needs installing (Windows 10/11 x64);
* also includes Julia, KinetusLab.jl with the packages it uses (ControlSystemsBase and its dependencies) and Pluto.jl. It compiles them once at the end of the installation (the *Preparing Julia* page shows "Compiled 87 of 262 packages - 3 min 05 s", the last package and a progress bar; about 14 minutes on the build PC), so Julia starts in a few seconds. An update
installed over an earlier one keeps the compiled packages: Julia compiles again only the packages that changed, and the
page says *Checking the compiled packages* (about 10 s when nothing changed). An update first removes the earlier
Julia program files (not the compiled packages), so the two versions never mix; when it moves Julia to a new minor
version (1.13 → 1.14) the *Ready to install* page says so, and the old compiled packages, which the new Julia cannot
use, are removed and compiled again (about 15 minutes). Patch updates (1.13.4 → 1.13.5) are not noted. Meanwhile the page plays the app's
pendulum swinging on its cart (and the bar moves on an update), so it is plain the installer is working;
* adds Start-menu shortcuts for KinetusLab and Julia Editor (optional desktop icons) and an uninstaller under Settings → Apps.

**The setup replaces only what changed.** Run over an existing install, the setup compares four parts with what is
installed: KinetusLab (the app, MuJoCo, the viewer), Julia Editor, KinetusLab.jl (the package, its examples and manual)
and Julia with its package environments (compared by Julia's version and the SHA-256 of the examples' and Pluto's
`Manifest.toml`). A *Parts to update* page lists them ("Julia Editor 0.11.0 -> 0.11.1", "KinetusLab 0.11.0 (up to
date)") with only the changed parts ticked; ticking an up-to-date part reinstalls it (a repair). The *Ready* page
lists the parts it replaces. Julia is compiled again only when Julia or KinetusLab.jl is replaced, so an update of
KinetusLab or Julia Editor alone takes seconds. A silent setup (`/VERYSILENT`) takes the ticked parts; `/PARTS=all`
replaces everything. A new install, or an install from before 0.11 (no `versions.json`), gets every part. The setup
writes `versions.json` (each part's version as installed). `build_installer.ps1 -ReuseStage` compiles the setup again
from the last stage; `-Test` makes a test setup (`KinetusLab Test`: its own AppId, folder and Start-menu name, no file
associations, fast compression) that installs beside a real KinetusLab for trying an update.

**Updating one part (Help ▸ Updates…).** KinetusLab, Julia Editor and the KinetusLab.jl package each have their own
version (About shows them; Julia Editor's is `EDITOR_VERSION` in `src/update.rs`, KinetusLab.jl's its `Project.toml`)
and are updated one at a time without the setup: an update file (`<part>-<version>.kinetusupdate`, a zip with
`update.json` and the part's files) is about 8 MB for KinetusLab, 4 MB for Julia Editor and 0.2 MB for KinetusLab.jl
(4 MB with the manual), against 264 MB for the setup. Make them after `build_installer.ps1`:

```powershell
powershell -ExecutionPolicy Bypass -File installer\build_updates.ps1 -Notes "What changed"
```

It writes `dist\updates\` with the three files (`-Parts` picks some; for two parts call it with `-Command`, as
`powershell -Command "& '.\installer\build_updates.ps1' -Parts 'KinetusLab','Julia Editor'"`, since `-File` passes them
as one name; first move the files of an earlier release out of `dist\updates\`, or `updates.json` lists them too), `updates.json` (each file's version, size and
SHA-256, and the full setup) and a copy of the setup. Put that folder on the update source, an https address or a
shared lab folder, and write its address in `installer\update_source.txt` before building the setup (students can also
type it in the Updates window). The public releases use the website as the update source
(`https://isboonto.github.io/KinetusLab/updates.json`, the file `docs/updates.json` here) and keep the files on the
GitHub release: `build_updates.ps1 -ReleaseUrl https://github.com/isboonto/KinetusLab/releases/download/v<version>`
writes those addresses into `updates.json`; upload the `.kinetusupdate` files (and the setup) to the release and copy
`updates.json` to `docs/`. (GitHub's "latest release" skips pre-releases, so the index lives on the website.) Students then use *Help ▸ Updates…* in KinetusLab or Julia Editor: *Check for
updates* lists the newer versions (*⬇ Update to …*, *⬇ Update all*), which are downloaded (Windows' curl), checked
against their SHA-256 and installed; *Install update file…* installs a `.kinetusupdate` file handed out on the course
page. An update installs only its own part's files, never Julia, MuJoCo or KinetusLab.jl's environments; it refuses an
older version, a part whose needs are not met ("needs KinetusLab.jl >=1.0.0-beta.2": *Update all* installs
KinetusLab.jl first), a KinetusLab.jl that needs other Julia packages, and a copy installed for all users (Program
Files) unless run as an administrator; all of those need the full setup. A running program's exe is renamed
(`*.old-update`, removed at the next start) and the new one used after *Restart now*; nothing changes if any file
fails. From a terminal: `kinetuslab --apply-update <file> [--dir <folder>]`, `--make-update`, `--make-update-index`
(`src/update.rs`).

The installed app saves custom models in `%APPDATA%\KinetusLab\user_models`, which survives updates and
uninstall. The setup is not code-signed, so Windows SmartScreen may warn on first run: *More info → Run anyway*.
The version number comes from `Cargo.toml`. The icon is drawn by `tools/make_icon.py`.

**Subsystems (KinetusLab).** Select several blocks (drag a rectangle on the background as in Simulink, or
Ctrl/Shift-click) and press **⧉ Group**: *⧉ Subsystem ▾* on the toolbar (Group, Ungroup, Mask), the ⧉ Group chip that appears next to a selection
of several blocks (where it covers no block or wire), the side panel's *⧉ Group into subsystem*, right-click ▸ *Create subsystem from selection*, or Ctrl+G: they become one *Subsystem* block. Its new ports are named after their
signals: an output after the signal it carries (`Hinge_q`, so the Scope trace reads `Subsystem1.Hinge_q`), an input
after where it goes (`Hinge_t`); In1 / Out1 only when that name is taken. (Editing: Ctrl+C / Ctrl+V copy and paste
selected blocks with the wires among them, also into another model or another KinetusLab window, see *Two models at once*; **⇄ Flip** (Ctrl+I) mirrors a block so its
inputs are on the right, e.g. a feedback gain; number fields take expressions such as `2*pi`, `1/0.5` or
`9.81*0.3^2` (`+ − * / ^ ( )`, `pi`, `e`, `sqrt exp log log10 abs sin cos tan asin acos atan`, the model parameters and under a mask also its parameters, see below), which stay in the
field and are saved, and a wrong one is reported with its position. The coefficient lists of the Transfer Fcn and the MPC blocks take them too, written without spaces: `1 2*z*wn wn^2`.) Every wire that crossed the selection's
boundary goes through a new port block inside it (one port per outside source: a World that fed two of the blocks
comes in through one Connection Port): an *Inport* (an input port of the subsystem), an *Outport* (an output port)
or a *Connection Port* (a frame port), so the subsystem block shows its input, output and frame ports by name (named
as above; renaming the port block renames the port and keeps the wires).
Double-click a subsystem to open it in a tab next to the model's tab (subsystems can be nested; each tab keeps its
pan and zoom; ✕ closes it). **⧉ New window** (right of the tabs) or right-click a subsystem ▸ *Open in new window* shows
that level in a window of its own (Simulink: Open in New Window), e.g. the model and a subsystem side by side or on a
second screen: each window has its own view, selection and parameters panel; the model, undo and ▶ Run are shared. **⧈ Ungroup** (Ctrl+Shift+G) puts the blocks back. The Library's *Subsystems* group has
an empty Subsystem (In1 → Out1) and the port blocks. For simulation, the Julia controller and the MJCF, subsystems
are expanded in place (inner names get the subsystem's name in front, e.g. `Subsystem1_PID`); problems inside one
are shown on the subsystem block. **Names follow the ports**: a sensor output or actuator input wired straight to a
port of a top-level subsystem (also through the ports of subsystems nested in it) takes the port's name,
*Subsystem.Port*, in the MJCF, the Analysis window's inputs and outputs and Julia (`Arm.Tau1`, `Arm.Q1` for an arm
grouped as *Arm* with ports Tau1 and Q1, where the flat model had `Shoulder_t` and `Shoulder_q`), so grouping a
model does not change the names a Julia script uses; a sensor read through a Gain or by several ports, and the
joints, keep the prefixed names (`Arm_Shoulder`). The motion is unchanged (a test compares the Scope traces bit for
bit). **Masks** (as in Simulink): *🎭 Mask* (Ctrl+M) on a subsystem (or on a selection, which is grouped first)
opens the *Mask Editor*: icon text (several lines; `{R}` shows parameter R's value; empty lists the parameters), a
description, and parameters, each with a name, prompt, value and unit, *promoted* to one or more numeric fields of
blocks under the mask (*➕ Promote a block field…*, *+ link a field*; a masked subsystem inside can be driven
through its own parameters). The masked block then shows its icon instead of its contents; double-click it for
*Block Parameters* (also in the side panel), Ctrl+U (*Look under mask*) opens its blocks, and editing a promoted
field there changes the mask parameter. Before simulation (and on Ungroup) the parameter values are written into
the promoted fields (a parameter you call `e` or `pi` is used instead of the constant); a link to a block or field that no longer exists is reported as a warning. **Fields under a
mask can use its parameters** in expressions: look under the mask and type `-L/2` into a Rigid Transform's
Translation z and `L` into the Solid's length, and changing L in the mask's dialog moves and resizes both (the
block's dialog lists the names it can use). A field is either promoted or an expression, not both (reported); an
unknown name is reported with the parameters that can be used ("unknown name 'Lx' (parameters here: L, m; and pi,
e)"). A parameter used only in expressions needs no promoted field. The mask is saved in the `.kinetus` file
(`"mask": {"icon", "description", "params": [{"name", "prompt", "unit", "value", "targets": [{"block",
"field"}]}]}`). Example: *📚 Examples ▸ Mechanisms ▸ Masked DC motor* (R, L and Kt of the armature circuit; ports V, w and t).
The *Motor* block of Labs 3, 4a and 4b is masked the same way with R, L, Kt, J (rotor inertia) and b (viscous
friction); at their defaults the labs give their usual results. The parameter dialog has **OK** and **Cancel**
(Cancel restores the values it opened with). In the Mask Editor a parameter used in expressions under the mask
shows where (*used in: Rotor Ixx, Rotor Iyy*), and a field that holds an expression shows an **ƒx** badge (hover it
for the expression).
**Toolboxes: your own blocks in the Library** (as MATLAB's toolboxes). Right-click a subsystem ▸ *💾 Save to Library…*
(also in *⧉ Subsystem ▾* and the Diagram menu), choose or name a toolbox, and the block is in the Library under
**Toolboxes** for every model: drag it, click it, or type its name on the canvas. A masked subsystem makes the best
block: it has an icon, a description and its own parameters. The model keeps **its own copy** of the block, so it opens
on a computer without the toolbox and does not change when the toolbox does. The model parameters the block uses come
with it. *Course rigs* comes with the program: a DC motor, the MinSeg robot and the rotary pendulum, with two examples
in *📚 Examples*. A toolbox is an ordinary folder, so you can also make one by hand and give it to somebody:

```text
Documents\KinetusLab\toolboxes\        (📂 My toolboxes in the Library opens it)
  My blocks\
    toolbox.json          {"name", "version", "author", "licence", "description"}, every key optional
    blocks\*.kinetus      one subsystem per file; the file's name is the block's name
    examples\*.kinetus    models: a section of their own in 📚 Examples, opened read-only
```

`Documents` is the folder Windows shows as Documents, also when OneDrive has moved it. Toolboxes that 1.0.0-beta.11 saved
under `%USERPROFILE%\Documents` are still read and saved to where they are; nothing is
moved. To install one, copy its folder there; to remove a block, delete its file (right-click its tile ▸ *📂 Show its file*).
KinetusLab reads the folders again when you come back to its window. A file it cannot use is named under the toolbox
(⚠, hover it for the reason) and the others still work. A toolbox holds no code: a subsystem with a Julia Function block
cannot be saved in one yet. `MUJOCO_LAB_TOOLBOXES=<folder>` uses another folder.
**From Julia, with other values:** `lab_model("msd_params"; k = 20)` and `lab_controller(…)` in KinetusLab.jl run
`kinetuslab.exe --export <design.kinetus> --param k=20 --out <folder>`, which builds the saved design with those
values and no window and writes `<name>.xml` (starting with `<!-- exported by KinetusLab from …; changed: k 8 → 20
-->`), `<name>_controller.jl` and `<name>.changes.txt`; on an error the exit code is 1 and the reason is in
`<name>.error.txt`.

**Model parameters** (the model workspace): click the background, and *Model settings ▸ Model parameters ▸ ➕ Add*
gives a name, a value, a unit and a description (e.g. `b = 150 N·s/m`, *Rolling and drag friction*). Every number
field in the model can use the names, under masks too (a mask's own parameter of the same name wins): type
`b/2.237` into Lab 1a's Controller gain and it becomes 67.05; change b and every field that uses it follows at once
(the table shows where each name is *used in*). Labs 1a, 1b and 2 come with b: the car's Damping (under the Car
mask) is `b`, and Lab 2's G_vehicle denominator is `[1000, b]`, so with b = 300 MuJoCo and G(s) still agree. A run
after changing b is named by it (*run 2 · b 150 → 300 N·s/m*). A parameter's value may itself be an expression of
the parameters above it (type `sqrt(k/m)` as the value of `wn`): it is shown with the value it gives and follows them;
one that uses a parameter below it (or itself) is an error. A bad name, two parameters with one name, or an
expression that names something unknown is an error and stops ▶ Run (the block is outlined in red, also inside the
subsystems on the way to it); a parameter nothing uses is a warning. Opening a file re-evaluates every field that holds
an expression, so the stored numbers follow the parameters (the issue list says which fields changed); a field whose
expression gives another value than it holds shows its ƒx badge in orange. The
parameters are saved in the `.kinetus` file (`"params": [{"name", "prompt", "unit", "value"}]`, plus `"expr"` for a derived one, beside
`"blocks"`; a model without any is written as before), and the Julia controller file lists them in a comment (the
values are already in its numbers).
**Branch points**: where one output (or frame) feeds several blocks, its wires share one trunk
and a dot marks where they split; drag the dot sideways to move the branch point, double-click it to route its
wires automatically again.

**Layout.** The Analysis window is one workspace. Under the menu bar a strip of five page tabs, **⏱ Response |
Frequency response | Linearisation | ⨍ Control (Julia) | ⚖ Mechanics** (Ctrl+1 … Ctrl+5; the Control page runs a controller written
in Julia Editor); then controls on the left, the MuJoCo 3-D view and the equations at the top, and the graphs below.
Under the tabs, the strip **Analysing** says what the pages analyse, once for all of them: the model's name,
**Whole diagram | Plant only**, and **Input → Output** (see *What the pages analyse* below).
The left panel shows the settings of the selected page. All five run the same model: the KinetusLab diagram, followed
on every edit, or a built-in system picked in the SYSTEM card (a parameter changed on one page changes it on all).
Next to the 3-D view, a framed **Results** box at the top shows the page's key numbers without scrolling: step
metrics (overshoot, settling, rise, final value), the poles with ζ, ωn or τ and the verdict *Stable* / *Marginally
stable* / *Unstable* (a pole that no output sees is named as hidden and does not decide the verdict), the operating
point, or why a page cannot measure (the Frequency page also shows that reason where the Bode points would be). The
status line is cleared when you change page. The **SYSTEM card**, first in the left column of every page, is the one
place that names the model: its name is shown whole (it wraps, it is never clipped). For the diagram it says
*SYSTEM · the KinetusLab diagram*, the line "Follows every edit in KinetusLab",
*Analyse a built-in system instead ▾* (the built-in systems with hand-derived equations, and the models in the system
list) and the lab's task strip; for a built-in system it says *SYSTEM · a built-in system* with **↩ Back to the
KinetusLab diagram** and *Another system ▾*; its parameters fold under its header. Below the Results, a
**∑ Mathematical model** section shows the system's governing equations, state-space model (x, A, B, C), transfer
function and characteristic values; a model without a hand derivation (a custom or KinetusLab model) shows MuJoCo's
equations of motion linearised about its operating point, with its poles. For the KinetusLab diagram's mechanism
(*Plant only*, or a diagram with no source block) the operating point x₀ and the Response page's initial conditions
start at the joints' initial positions and speeds in the diagram, as ▶ Run does (an upright pendulum is linearised
upright). `kinetuslab --linearize` and `lab_linearize` take a diagram with no source block too: the model has no
inputs (A, and C for the Scope signals; B and D have no columns), with a note. A constant (DC) Voltage or Current
Source counts as a source block on every page and in `--linearize` (`--input V`, `lab_linearize(…; inputs = "V")`): a
circuit fed by a battery gives its transfer function from the supply, about where it settles. When the operating
point is not an equilibrium (a joint accelerates, a capacitor still charges, an integrator winds up) the page warns
("C1.v changes at 3.333 /s") and the JSON says `"operating_point": "not_equilibrium"` with a note, which
`lab_linearize` shows as a warning; `lab_linearize` and `lab_design` take a `.kinetus` file's path as well as a model
name. A time step that is coarse for a motor's coupling (an Electromechanical Converter: the circuit and the mechanics
exchange current and speed once per step) is flagged at h·|λ| > 0.1 for the modes they make together, and a run that
grows by orders of magnitude under a coarse h is said to have diverged. The 3-D view keeps its camera when you
switch pages. Loop margins, Nyquist and root locus are not drawn here: compute them in Julia from a loop
L(s) = C(s)G(s) with `marginplot(L)`, `nyquistplot(L)` and `rlocusplot(L)` (ControlSystemsBase).

**What the pages analyse.** One choice in the strip under the page tabs holds for *Response*, *Frequency response* and
*Linearisation* (before, each page had its own switch and signals):

- **Whole diagram**: the KinetusLab diagram as ▶ Run simulates it, plant and signal blocks (the controller) together,
  with its loops closed. The inputs are its source blocks, the outputs the signals on its Scopes; tick several for a
  system with several inputs or outputs.
- **Plant only**: the mechanism alone, from one actuator to one measured output. A built-in system or a saved model is
  always this; the other half of the switch is then grey and says why.

**From the diagram.** In KinetusLab, **📈 Analyse ▾** beside ■ Stop (also a menu) opens the Analysis window on the page
for the question: *Step response*, *Bode plot*, *Linear model*, or *Forces and equations*. Its first line says what is
analysed now, for example `Ref → Cart.x, whole diagram`. Right-click a source block ▸ *Use as analysis input*;
right-click a signal's connection or a block ▸ *Use as analysis output* (a block with several outputs lists them, a
Scope gives all its signals except references). Any signal will do, also inside a subsystem and without a Scope: the
analysis measures it on its own copy, and the diagram does not change (`lab_linearize` in Julia reads the saved
model, so there the signal still needs a Scope; the Julia commands say so). With *Plant only* chosen, a measurement of
the plant becomes the plant's output; any other signal switches to *Whole diagram*. These choices are not saved with
the model.

**The small picture.** Under the SYSTEM card, every page shows the KinetusLab diagram in small, with *in* on the input
and *out* on the output. Filled blocks are what is analysed: for *Whole diagram* the way from the input to the output,
loops included; for *Plant only*, *Mechanics* and *Control (Julia)* the mechanism. Outlined blocks are not part of it,
and the line below says why (a source held at its value at t = 0, a block with no effect on this output, a Scope). When
nothing leads from the input to the output, a warning says so. Point at the picture to see it large, with the blocks'
names; click it to go to KinetusLab. A built-in system has no diagram, so no picture.

**Compare with ▶ Run.** *Response* draws KinetusLab's last ▶ Run behind its curve, dotted (tick box *Show the last
▶ Run*, on by default), and also the run's input when it is known. The two are often different, and the page says why:
▶ Run follows the diagram's own sources from t = 0, the page steps one input and holds the others, after the diagram has
settled. It also names what was changed in the model after that run, sources that moved in the run, and a signal the run
did not record because it was on no Scope. With *Plant only*, the diagram drove the plant in the run, and here only u(t)
does. When it is the same experiment the page says that the curves are the same. A run that goes far outside the page's
curve is cut off at the edge, so it does not flatten the plot. Runs in Julia and on an Arduino are shown too.

The choice is kept by name while the diagram is edited, and a signal that both sides have (a sensor that is also on a
Scope) stays chosen when you switch. *Mechanics* always leaves the controller out, and *Control (Julia)* always runs
your Julia controller on the plant alone: on these two pages the strip says so instead of offering a choice.
(`src/gui/pick.rs`)

**Block diagrams.** For a built-in system the *Response* page shows `u(t) → (+ d_in) → plant G → (+ d_out) → y`.
The plant block lists the plant's input variables (actuators) on its left and output variables (measurements) on its
right, and clicking one makes it the input or output, as in the strip at the top. Each signal is listed once: a joint measured by a sensor shows
the sensor, not q(joint) / qdot(joint) as well. Click the source block for the input signal (step, impulse, ramp,
sine, square, free response), and d_in / d_out for an input disturbance (added to the actuator command) or an output
disturbance (added to the measured output): none, step, pulse or sine. For the KinetusLab diagram the page steps one
source block of the whole diagram (a closed loop stays closed) and says where it starts: the operating point is where
the diagram settles with every source held at its value at t = 0; when the diagram is not at rest at t = 0, the step
comes after it has settled and the run is longer by that time. The search for that point runs in the background, for up
to 45 s of computing. If the time runs out (a busy computer), the page says so and has *⟲ Try again*, and there is no
linear model, because one about a wrong point would mislead; `lab_linearize` in Julia then gives an error. **Simulation time** is set above each diagram. Every
change re-runs the simulation while *Re-run on every change* is ticked (the default); otherwise press ▶ Run.

**Times.** Above each diagram: **Simulation time**; on the Control (Julia) page the controller's **Sampling time Ts**
(a Julia controller runs every Ts with a zero-order hold, rounded to a whole number of physics steps); **Time step h**,
MuJoCo's physics step for every model in the app, 0.05–20 ms (times are shown as "6.0 s" or "1.00 ms" and can be
typed with a unit, e.g. `2 ms`; a value outside is limited and a ⚠ note says so; ⚠ also when *Record every* is finer
than the time step h) (↺ goes back to each model's own); and **Record every**, how often runs are recorded for the
plots and the CSV export.

**Windows.** The Analysis window starts empty ("No model yet") until KinetusLab has a model that builds (or a
built-in system is picked on that empty page). **KinetusLab**, the model's block diagram (Simscape and Simulink style), is
the main window: the app starts on it, and its window strip (also its *Windows* menu) opens the **Analysis**
window (the analysis pages described here: step and frequency response, linearisation, control), the **Model
Editor**, the **Scopes** and **Julia Editor**. Every window, Julia Editor included, has the same strip at the top, in one
order (KinetusLab · Analysis · Model Editor · Scopes · Julia Editor): the window you are in is a filled chip, and a green
dot under a name says that window is open. Each window's title bar has its own colour (Windows 11): KinetusLab's is
strong blue with white text, so it is not mistaken for another window (and ✕ on KinetusLab asks *Close KinetusLab?*
while Analysis, the Model Editor, the floating Scopes or the floating 3-D view are open: *Keep KinetusLab open* (Esc) or
*Close everything*; *Don't ask again* turns it off; File ▸ Quit does not ask); Analysis is light teal, the Model Editor light
orange, the Scopes light green, Julia Editor light purple and the floating 3-D view light blue. Closing KinetusLab (the last one, when several models are open) closes the whole program: the Analysis window, the Model Editor and the Scopes, Julia Editor
(a program of its own: it first asks whether to save scripts with unsaved changes — *Save all and close*, *Close
without saving* or *Keep Julia Editor open*), the MuJoCo viewers KinetusLab opened, and the Julia processes. Closing
another window only closes it; Julia Editor's own ✕ asks the same question when a script is unsaved. They can sit on another monitor, and
each has its own 3-D preview. Every window opens full screen (maximized); sizes are not remembered.

A script open in Julia Editor that another program changes is loaded again; when it was changed in Julia Editor too,
saving first asks which text to keep.

**Built-in systems:** mass-damper, mass-spring-damper, damped pendulum, two-mass system, cart-pole, **Furuta
pendulum** (rotary inverted pendulum: a motor turns a horizontal arm, the pendulum swings across its tip; θ = 0
upright; nonlinear Lagrange equations, hand-derived M, C, K and A, B checked against MuJoCo), **DC motor** (inertia J, friction b, armature resistance R [Ω], motor constant
K [N·m/A = V·s/rad] with back-EMF, and a voltage lag τe for the amplifier and coil, with L lumped into it: Ω/V =
(K/R)/((τe s + 1)(J s + b + K²/R)); MuJoCo actuator gain K/R with an affine velocity bias −K²/R; its third state is
the lagged voltage [V], the current is the torque output divided by K) and **coupled masses (MIMO)**.
They look like lab hardware: carts on wheels between walls, coil springs and dampers that stretch with the motion, a
motor with a flywheel, a pendulum on a stand with a dial. A run ends, with a message, where the cart-pole's cart meets
the end of its track (±5.86 m) or a cart comes within a squeezed spring's length of its wall: the equations do not
describe hitting them. A frequency sweep takes no notice of the ends.

## Graph tabs and windows

### Response

Input u(t) from the block diagram: step, impulse, ramp, sine, square or free response, plus input/output
disturbances and the simulation time. Compare MuJoCo (solid) with the analytical or MuJoCo-linearised model
(dashed). Rise time, overshoot, settling time and identified ζ, ωₙ, next to the textbook formulas. *Keep previous
runs* overlays up to 8 runs.

**Whole diagram (since 0.10.13).** With *Whole diagram* chosen at the top, the page shows the step response of the
diagram as ▶ Run simulates it, so a closed loop stays closed:

- **Input**: one of the diagram's source blocks (Constant, Step, Sine, Ramp, Signal Generator, a constant Voltage or Current Source) becomes a test step from its value at
  t = 0; the other sources hold their value at t = 0. The default step is a Step block's own step, else 10 % of the
  source's value (0.1 when it is 0), so the response stays near the operating point; when the diagram is not
  at rest at t = 0, the step comes after it has settled. The step's size and time are in the left column:
  what you type there stays when the diagram changes, the rest follows the diagram. A step typed before the diagram has
  settled gives a warning.
- **Outputs**: the signals on the diagram's Scopes (one or more).
- **Results**: per output the value before the step, the end value, overshoot, rise time (10–90 %) and settling time
  (2 %), as MATLAB's `stepinfo(y, t)` (the last sample is the final value). When the output still changes by more
  than 0.5 % of the step over the last 10 % of the run, the page says *Still moving* and shows no overshoot or
  settling: the end value is not the final one yet. Example: the cart-pole balanced by a PID, Upright stepped by
  0.1 rad, jumps to 0.128 rad and creeps down; it ends at 0.105 rad (after 20 s), not 0.1, because holding the pole
  tilted needs a growing cart speed and the cart's friction then acts as a ramp disturbance on the PI loop.
- **⨍ Julia commands**: the same run in KinetusLab.jl. The page writes `<model>_response.xml`,
  `<model>_response_controller.jl` (the signal blocks with the test step) and `<model>_response.jl` (the commands)
  to the Julia scripts folder; *Copy* or *Open in Julia Editor*. The commands print the same step numbers.

**Several inputs and outputs (MIMO).** Tick more than one input (each source has its own step and step time) or output:

- The page runs one step per input (the others held) and shows the **step array**: rows = outputs, columns =
  inputs. The table lists every input → output pair. A response that comes back to where it started (a coupling, a
  rejected disturbance) shows *returns* and its largest deviation instead of step numbers. Example: the two-link arm
  (example 0) with Ref1 and Ref2 ticked: Ref1 → Joint1.q overshoots 0.52 %, Ref1 → Joint2.q returns, largest
  deviation −0.222 rad at 0.535 s.

### Frequency response

The Bode plots of the program are on this page: of the plant only or of the whole diagram, as chosen at the top.

**Plant only.** Stepped-sine Bode plot measured on the simulation (background thread) over the theoretical curve. Click a point to
replay that experiment in 3-D. Range and settle time come from the poles. Unstable operating points are refused
(the page says how to go on: for a diagram that stabilises the plant, choose *Whole diagram*), and a model whose q = 0 is not at rest is first allowed to settle. The default amplitude A keeps the predicted peak
output in the small-signal range (±0.05 rad for an angle; ±0.01 m for a position of a Builder or custom model),
from the linear model; when the measured output swings beyond 4× that, the Results box warns that the points need
not match G(s) and suggests a smaller A. A sweep stops at a point whose run diverges and says so.

**Whole diagram.** With *Whole diagram* chosen at the top, the page is a stepped sine on the whole diagram over the
curve of the linearised loop. The curve comes at once; **▶ Run** (F5) measures the points:

- **Measured points**: for each frequency the chosen source becomes `v0 + A·sin(ωt)` (the other sources hold their
  value at t = 0), the diagram runs as ▶ Run does, and after the settle time (at least 2 periods) a sine is fitted
  to each output over 4 periods. The points run in parallel; *■ Stop* ends the sweep. An unstable loop has no
  measured points (a sine has no steady state).
- **Linear curve**: the whole loop linearised about the point where it settles (as the Linearisation page), with the
  signal blocks' states: x = [q, q̇, actuator activations, block states], ẋ = A x + B r, y = C x + D r by central
  differences of MuJoCo's forward dynamics and the blocks' equations; G(jω) = C (jωI − A)⁻¹ B + D. Saturations and
  PID limits are linear inside their limits; Relay, MPC and Julia Function blocks and ball/free joints have no curve.
- **Range**: by default ω from 0.2 × the slowest to 5 × the fastest pole (below 0.05/h), settle 5/σ of the slowest
  decaying pole (2–120 s); untick *Range and settle time from the loop's poles* to set them.
- **Results**: the loop's poles, then per output the gain at the lowest ω, the peak and its frequency, the −3 dB
  bandwidth and the largest measured − linear difference. A ⚠ when the points leave the curve: a too-large
  amplitude, or at high ω the run's step h (the blocks run once a step). On the cart-pole balanced by a PID the points
  match the curve to 0.1 dB and 1° below 5 rad/s; at 30 rad/s they differ by 0.25 dB and 2.2° with h = 1 ms, and by
  0.15° with h = 1/16 ms.
- **⨍ Julia commands**: `<model>_bode.xml`, `<model>_bode_controller_<k>.jl` (one per input; the sine's frequency
  is `SINE_HZ[]`) and `<model>_bode.jl`: the same sweep in KinetusLab.jl, the linearised loop's A, B, C, D (up to
  24 states) and G(jω), and the plots.
- **Several inputs and outputs (MIMO)**: the page shows the **Bode array** (rows = outputs, columns = inputs; *|G|* or *∠G*) beside the **σ plot**: the
  singular values of G(jω), the largest and smallest gain over all input directions, linear (dashed) and from the
  measured G matrix (dots); one above the other on a narrow window. Above 3 × 3 the page shows σ and one entry you
  pick. The Results box adds σ at the lowest ω and the condition number σmax/σmin, and a ⚠ when the outputs have
  different units (σ then depends on the units). On the arm every entry, the −44 and −52 dB couplings included,
  matches the linear curve (at 0.1 rad/s within 0.01 dB).

### Diverging runs (every page)

When the accelerations blow up, MuJoCo resets the simulation (its clock jumps back to 0). Every page now checks for
this after each step: the run stops there, the results are shown up to that time, and the Results box says "The
simulation became unstable at t = … s (MuJoCo stopped it …)". On the PID and Julia pages the run ends with "Run
stopped: …" instead of running for ever.

### Linearisation

`mjd_transitionFD` on a private copy of the model that takes an explicit Euler step with implicit damping off,
Euler-integrated actuator activations (`filterexact` → `filter`) and no `actearly`: one step of it is exactly x⁺ =
x + h·f(x, u), so A, B = (Ad − I)/h, Bd/h are the continuous-time Jacobians with no time-step error (DC motor,
damped rotor, at 1 ms or 10 ms), and the same as KinetusLab.jl's `linearize` (a test checks they agree to 1e-9); C,
D from the sensors; the page's Ad, Bd are the zero-order hold of (A, B). Models with no joints, outputs or (where
needed) actuators get a message on each page instead of a plot. Eigenvalues with ωₙ, ζ, τ. Transfer function,
controllability and observability ranks, comparison with the hand-derived A, pole-zero map, and a
nonlinear-vs-linear check from a position or velocity perturbation (an output the perturbation does not move, such
as a speed after a position step with nothing to turn it into motion, is said in words, with a button to perturb
the velocity instead, rather than drawn as a flat line). **State names** follow one rule in the app and in Julia
(`state_labels`, `lin.state_names`): a joint's position is its name (`Shoulder`), its speed `Shoulder_dot` (in the
equations a dot over the whole name), an actuator's activation `<joint>_act` (`Motor_act`; `<actuator>_act` for an
actuator not on a joint), a ball or free joint `<name>_rx …`.

**The linear model** (WP3, 0.10.13; `src/lti.rs`, `src/gui/linear_model.rs`). Below the single-pair results, the
page treats the model with all its inputs and outputs at once: the transfer matrix G(s) entry by entry (in minimal
form, as `minreal(tf(sys))`), the steady-state gain G(0) (∞ for an entry that sees a pole at s = 0), the poles, and
the PBH test for each mode (λ is controllable when rank [λI − A, B] = n, observable when rank [λI − A; C] = n).
The PBH test replaces the Krylov rank of ctrb/obsv in these results: with |A| up to 2·10⁴ (the arm's closed loop)
rank(ctrb) says 5 of 8 in Julia while every mode passes PBH by a wide margin. A square model also gets its
**transmission zeros**, the roots of det [sI − A, −B; C, D] (interpolated on a circle, with the decoupling zeros of
uncontrollable or unobservable modes taken out, as `tzeros` of a minimal realisation), and the **RGA**
Λ = G(0) ∘ (G(0)⁻¹)ᵀ at ω = 0. **Discrete model:** a sample time Ts with ZOH (exact for held inputs) or Tustin
(s = (2/Ts)(z − 1)/(z + 1)), as MATLAB's `c2d`, gives Ad, Bd (Cd, Dd for Tustin), G(z), the poles in z with |z| and
ζ, ωn from s = ln(z)/Ts, a z-plane map with the unit circle, the Bode plot to π/Ts over the continuous one and the
sampled step response; Ts with ωn·Ts > 0.2π is called coarse. This is the model a controller sampling every Ts sees;
it is not the physics step h (the Ad, Bd over h stay as their own option).

The Bode plot of the continuous model is on the Frequency response page.

**Whole diagram.** With *Whole diagram* chosen at the top, the whole diagram is linearised as one closed loop (`Diagram::linear_loop`, one column of B and D per ticked source
block, the same A); x is MuJoCo's q, q̇ (and actuator states) and then the signal blocks' states. The ∑ Mathematical
model section lives on this page (and in the Control (Julia) page's model column); Response and Frequency response show a link to it under their Results. Checked: G(0), RGA, σ, poles in z, G(z) and
the step against ControlSystemsBase on the same A, B, C, D (to 1e-12 on hand cases); the arm's transmission zeros
−8.053, −5.083, −1.230, −1.129 match `tzeros` (test `whole_diagram_linear_model_arm`).

### Mechanics: free-body diagrams and equations of motion

`src/mechanics.rs`, `src/gui/tab_mechanics.rs`; tests in `tests/mechanics.rs`.

**Free-body diagram.** The page runs the mechanism (start position and speed, constant inputs) and cuts one part free:
a body with all that is fixed to it. The picture shows the part alone with an arrow for each force and a curved arrow
for each moment: the weight, the reaction in each joint, motors, springs, dampers, Coulomb friction, end stops,
contacts and the pins of closed loops. The parts it carries push back with the opposite forces. The arrows keep one
scale during a run and follow the replay slider. A force that is small beside the largest one gets a
short, thin arrow, longer than the scale says: read its value. Springs and dampers are always shown; one that gives
nothing at that moment has a label with 0 and, in the table, the reason (*at rest length*, *no speed*). Other forces below
2 % of the largest are left out of the picture, not of the table. A diagram that starts at rest may not move at all, because the controller blocks do not
act here: the page then says so, and a start position or speed sets it in motion. The tables list the same loads along the world's x, y, z and check
ΣF = m·a and ΣM = Iα + ω × Iω about the centre of mass G. The joint reactions come from MuJoCo
(`mj_rnePostConstraint`), less what springs and motors at points give the parts directly. On a copy of the model the
contacts are solved to a tolerance of 1e-15, so the sums also close with contacts. *File ▸ Export CSV* writes every
load over the run.

**Equations of motion.** M(q)q̈ + h(q, q̇) + Dq̇ + s(q) + g(q) = Bu, one equation for each joint and as matrices, for
hinges and slides. Every entry of M and g is a sum of terms c·qᵖ·cos(k·q) or sin(k·q) with |k| ≤ 2 and p ≤ 2, so
MuJoCo's values on a grid (5 angles for each hinge, 3 positions for each slide) give the coefficients without a
small-angle approximation; h follows from M (Christoffel symbols). The result is compared with MuJoCo at 60 random
states and the page shows the largest difference (about 1e-15). *📋 LaTeX* and *📋 Julia* copy the equations; the
Julia text defines M(q), h(q, v), g(q), s(q), D(q), B(q) and qdd(q, v, u). A built-in system also has its hand
derivation with letters below.

Limits: the coefficients are numbers, not letters. A free or ball joint has no such equations (the free-body diagram
works). Springs between two points of turning parts have no simple formula and stay as Qᵢ. A closed loop adds Jᵀλ.
The equations hold while nothing touches and no motor is at its force limit. Mechanisms with more than five hinges
show only the matrices at the moment shown, up to eight joints. In the free-body diagram the motors, spring and damping
of a Spherical or 6-DOF joint are loads of their own. The page runs the mechanism alone: controller blocks do not act here.

### Control (the PID page was removed)

Up to 0.10.12 the Control tab had a *⟲ PID (page)* of its own: gains, root locus, loop Bode, Nyquist, 🎯 Tune and
live mode. It was removed in 0.10.13 (user, 2026-12-14): the Analysis window is about the response from inputs to
outputs. Controllers are built in KinetusLab (PID Controller block) or written in Julia (the *⨍ Control (Julia)*
tab, below; KinetusLab.jl's `PID`).

### KinetusLab: the diagram (the main window; Simscape and Simulink style)

**Block help.** Every block has a help page, as Simulink's block reference (`src/gui/block_help.rs`): what it does,
its equation, its ports (as the selected block is set up, or every optional port), its parameters, notes, the MuJoCo
element it becomes (MuJoCo blocks), the matching Simulink / Simscape block and MATLAB command, the KinetusLab.jl
equivalent, links to the example models that use it (*Try it*) and to related blocks (*See also*). Open it with
**? Help** in the block's panel, **F1** (no block selected: the block reference), right-click a block or a Library
block ▸ Help, or **Help ▸ Block reference** (all blocks by library, with a search box). The window floats over the
canvas; *Follow the selection* shows the page of the block you click. Tests check that every block, port and
numeric parameter has its text.

**Signal Generator** (Control ▸ Sources, as Simulink's). A sine, square, sawtooth or triangle wave of amplitude A
and frequency f [Hz] about a bias: y = A·w(f t) + bias. Each wave starts as MATLAB's `sin`, `square` and `sawtooth`
(the square at +A, the sawtooth and the triangle, `sawtooth(·, 0.5)`, at −A). A square wave drives a loop between two
set points, a triangle is a ramp up and down; both are inputs for the Response page and for exported Julia code.

**Libraries.** As Simscape Multibody, Simscape Electrical and Simulink are separate, the Library has separate parts,
each under its own band, Control first: **Control** (green, signal blocks: Sources, Math, Controllers, Sinks; they
connect by signals, triangles), **MuJoCo** (blue, physical blocks that MuJoCo simulates: Frames & Transforms, Body
Elements, Joints, Forces & Sensors; they connect by frames, blue squares) and **Electrical** (orange, circuits:
Electrical Elements, Sources, Sensors, Electromechanical; they connect by terminals, orange circles; see *Electrical
circuits* below). **Arduino** has the pins of a real board and **Toolboxes** holds ready-made blocks and your own. Under Control, *Connections to MuJoCo* repeats External Force (a signal
into a force) and Transform Sensor (a position out as signals), the blocks that link the two. Subsystems belong to
both and are purple. On the canvas every block has its library's colour (MuJoCo blue, Control green, Electrical
orange, Subsystems purple), a Gain is a triangle with its value inside and a Sum a circle with its signs next to the inputs (as
Simulink). A selected block has a small square handle at its bottom-right corner: drag it to resize the block (the
size is saved with the model; *Default size* in its parameters undoes it). The arrow keys move the selected blocks one grid step (Shift: five), each press one undo step. *All · Control · MuJoCo · Electrical · Arduino · Subsys. · Toolboxes* under the Library's search box shows
one library at a time, and the blocks sit in two columns when the Library is wide enough. On an empty canvas the
lines *A mechanism …* and *A control loop …* are links: a click puts those blocks on the canvas in a row, to connect; ▶ Run always
starts over: a run in progress stops, the Scopes are cleared (unless *Keep previous runs* is on) and the 3-D view
goes back to the start. The Scopes then draw the run in step with the 3-D replay of the MuJoCo model, at real time
("● t = … (real time)" beside the first Scope's name). A model without moving MuJoCo parts (the Control basics and other
block-diagram-only examples) has no 3-D replay: its Scopes draw the whole run in at most 8 s (a 600 s run at 75×). *⏩ 10×* in the Scopes' toolbar replays both 10× faster (a 16 s run takes
1.6 s; click again for real time; the 3-D view's speed menu sets the same speed), and *⏭ Show all*, beside the first Scope's name, draws the rest at once. A new model (*New ▸ Blank model*, and the model KinetusLab
opens with) is a blank canvas named my_model, which shows both ways to start (a mechanism, a control loop) instead of
an error. *📄 New ▾* on the toolbar has *New model…* (Ctrl+N, File ▸ New…) and *Examples…*: both open the **New model or example** window, like Simulink's
Start Page: sections on the left (New model: blank and templates · Control basics · Process control · Vehicle
control (MPC) · Electrical circuits · Closed mechanisms (linkages) · Mechanisms (MuJoCo) · Virtual controls lab ·
Arduino (Connected IO) · the toolboxes) and a card per model with a drawing of it, a *MuJoCo* or *Control only* tag and what
it shows (all of it on hover); a click opens the model.

**Arduino (Connected IO)** (Arduino library, magenta; as Simulink's Arduino support package in Connected IO mode). The
model runs on the PC while its Arduino blocks read and write a real board over USB:
- **Analog Input** gives `analogRead`, 0 … 1023 for 0 … 5 V on A0 … A5 (A0 … A15 on a Mega 2560).
- **Digital Input** gives 0 or 1.
- **Encoder** gives the counts of a quadrature encoder, with channel A on an interrupt pin (2 or 3; also
  18 … 21 on a Mega). It counts 4 per line, or 2 when channel B is not on an interrupt pin, and starts at 0 with the run.
- **IMU** gives one axis of an MPU6050 motion sensor on SDA and SCL: an acceleration [m/s²] or an angular rate [rad/s].
- **Digital Output** sets its pin HIGH when the input is ≥ 0.5.
- **PWM** sets a duty 0 … 255 on a ~ pin; the input is rounded and limited.
- **Motor Driver** drives a DC motor both ways through a driver with two inputs (DRV8833, as on the MinSeg). Its input
  is the motor voltage [V], limited to ± the supply voltage.

The pins, PWM and encoder blocks use raw counts, as in Simulink: a Gain turns them into volts or radians (5/1023,
2π/(4·lines)). The pins offered are the Uno's, or the Mega's when *Model settings ▸ Arduino ▸ Board* is the Mega 2560.

**MinSeg kits with a Mega 2560** (pins from the maker's pinout sheets). On a real MinSegMega V4 the
connection, the motion sensor and the motor test work; the robot balances but shakes (below), and the M2V5 is not tried:

| Kit | Motor 1 (A, B) | Encoder 1 (A, B) | Motion sensor |
|---|---|---|---|
| MinSegMega (V3 sheet, which the V4 page links to) | 44, 45 | 19, 18 | SDA, SCL |
| MinSegShield M2V5 | 7, 6 | 2, 3 | SDA, SCL |

The encoder of motor 2 (D11/D12 on the M2V5) cannot be counted yet: its pins have no external interrupt. Start with the
kit's *test the motor, encoder and IMU* example, which shows whether the counts rise with a positive voltage.

**⚡ Build & run** (toolbar, shown for a model with Arduino blocks) does it all in one press: it checks the board, builds
and uploads the KinetusLab IO sketch if the board does not have it (this replaces the sketch on the board), then runs the
model. The model itself runs on the PC, not on the board, so the cable stays in. The dot on the button shows the board:
green ready, amber connected but not ready, red not connected.

*Model settings ▸ Arduino* says how the board is: **Connected?**, **Ready to run?** and the **Next step** (plug it in,
close the Serial Monitor, upload the sketch, install the Arduino IDE, press ▶ Run …). KinetusLab looks for boards every
second while the model has Arduino blocks, so plugging one in or out updates it and the status bar; ⟳ checks again. A
check opens the port, which restarts the sketch on some boards (an Uno); it is never done during a run or an upload.

To set it up by hand:
1. Put the **KinetusLab IO** sketch on the board once: *Model settings ▸ ⬆ Upload the sketch to the board*.
   - It compiles and uploads with the `arduino-cli` that comes with Arduino IDE 2; the IDE itself can stay closed.
   - It finds the port and the board type itself when they are left on *Automatic*. Choose the **Board** for a clone
     that the tools don't recognise.
   - It then checks that the sketch answers. Errors say what to do: install the board's package in the Boards
     Manager, close the Serial Monitor, or try the old bootloader for a Nano.
   - Without the IDE, *Help ▸ Arduino sketch…* or *⬇ Save the sketch…* saves the file to upload by hand. The sketch
     is `arduino/KinetusLabIO/KinetusLabIO.ino`, compiled into the app.
2. Close the IDE's Serial Monitor.
3. In Model settings, choose the **port** (*Automatic*: the first USB serial port where the sketch answers;
   Bluetooth ports are skipped) and the **sample time Ts** (default 10 ms, at least 5 ms).

How a run works:
- ▶ Run then runs **in real time** for the stop time. Every Ts it reads the board's inputs, runs the blocks and
  writes the outputs, which the board holds until the next sample. Between samples the time step h steps the
  mechanics and the other blocks as usual. The D term of a PID that follows a board's input is computed
  once per Ts, so it is right for the sampled signal.
- The Scopes and the 3-D view follow the run as it goes ("● live from the Arduino"). The status line then says how
  late the samples were.
- **Safety:** every output is switched off when a run ends, is stopped, or the board stops answering (the run then
  ends with the cable message). The sketch switches its outputs off by itself after 250 ms without a frame (a
  crashed PC, an unplugged cable). With a sample time Ts longer than that the PC keeps in touch between the samples,
  so the outputs hold.
- Pins are checked before a run: a PWM on a pin without PWM, or an output or encoder pin that another block also
  uses, is an error. So are more than 16 Arduino blocks or more than 2 Encoder blocks, the most the sketch takes.
- A byte lost on the cable does not end the run: KinetusLab asks the board once more. A board that restarts during a run
  (its reset button, or a supply voltage that drops when a motor starts) ends it with a message that says so.

Nine examples are in *New ▸ New model or example ▸ Arduino (Connected IO)*:
- **Blink an LED and read a knob**: the board's LED on D13 blinks at 1 Hz, and A0 is shown in volts. It needs only
  the board (and a potentiometer on A0, if you have one).
- **Dim an LED with a knob (PWM)**: a potentiometer on A0 sets the brightness of an LED on ~9 (with a 220 Ω resistor).
- **RC circuit, model against measurement**: pin 8 charges 100 µF through 10 kΩ, and the voltage on A0 is plotted beside
  the model 5/(RC s + 1). Changing RC until the curves agree identifies the time constant (1 s with these parts).
- **DC motor speed control (PI, encoder)**: a PI controller drives the PWM on ~9 and holds the speed at 15 rad/s,
  measured with an encoder on D2/D3 through a filtered derivative. It needs a motor driver; its card gives the
  wiring and how to set ToRad and the gains for your motor.
- **MinSegMega** and **MinSeg M2V5: test the motor, encoder and IMU**: ±2 V on motor 1, the counts, and the sensor's six signals.
- **MinSegMega: wheel speed control (PI)**: holds 5 rad/s with the motor voltage; measure the counts per turn first.
- **MinSegMega: balance, simulated**: state feedback on the wheel's angle and speed, the tilt and the tilt rate, on a
  MuJoCo model of the robot with its 6 AA batteries (the maker's motor values, estimated masses; put yours in Model settings).
- **MinSegMega: balance the real robot** (tried on one MinSegMega V4 with a LEGO NXT motor: it stood, but it shook; be ready to catch yours): the same gains on the board, with the tilt from the gyro and the accelerometer.
  Set `counts`, `bias`, `dir` and `lean` in Model settings first, as its card says: `lean` is the tilt at which the robot
  balances, which is not 0 when the batteries sit behind the board, and 0.1 rad of error makes it fall. It stops when the robot falls or rolls
  25 rad. Set `dir` before `lean`, because `dir` turns the sign of `lean`. Keep your hands around the robot.

Arduino blocks need the board, so a model with them runs only from ▶ Run. Analyses that simulate the model (linear
model, design helpers) and the Julia export say so instead.

The protocol, framed with a checksum, is in `src/arduino.rs`. A pretend board with a DC motor on it (`FakeBoard`;
the hook `MUJOCO_LAB_FAKE_ARDUINO=1`) runs the tests and screenshots without hardware; `MUJOCO_LAB_BOARD_STATE=nosketch`
(none, missing, busy, trouble, noide, old, ready) shows a board state. The sketch compiles for the
Uno (7.3 kB), Mega 2560 (9.2 kB) and UNO R4 WiFi. Protocol 2 (motors and the motion sensor): a board with an older
sketch needs the new one, which ⚡ Build & run uploads.

**Electrical circuits** (Electrical library, as Simscape Electrical). Resistor, Capacitor, Inductor, Electrical
Reference (ground), Voltage and Current Source (*Value from*: its input, a signal, as Simscape's Controlled
sources; or a constant, a battery, with no input port and the value beside its symbol), Voltage and Current Sensor (the
value out as a signal) and the Electromechanical Converter. Wires between terminals have no direction: they join
terminals into nodes, and the circuit's equations come from the connections (acausal), not from the order of the
blocks. Signs are Simscape's: an element's voltage is v = v(p) − v(n) (terminals + and −) and its current flows from
p through it to n. KinetusLab reduces the whole circuit to x' = A x + B u, y = C x + D u, with the capacitor voltages
and inductor currents as states, u the source signals and y the sensor signals. Clicking any circuit block shows these
equations with their numbers (*⚡ Circuit equations*). Each step of h is exact for inputs held over the step (a
zero-order hold), so a fast circuit (L/R far below h) does not limit the step. The **Electromechanical Converter**
(back-EMF v = K·ω, torque τ = K·i) couples a circuit to a joint: wire the joint's speed w to its w and its t to the
joint's torque input. The two sides exchange ω and τ once per step, which costs about one step of lag (0.12 % on the
textbook motor at h = 1 ms). Capacitors in parallel share one voltage and are merged into one state (C1 + C2; the
equations list `C2.v = C1.v`), and a capacitor straight across a voltage source just follows it. In the same way,
inductors in series carry one current and are merged (L1 + L2, `L2.i = L1.i`), and an inductor in series with a
current source follows it. A circuit with no ground, voltage sources in parallel, an element that would need the rate
of change of a source (two capacitors in series on a voltage source: add a resistor in series; two inductors sharing a
current source: add a resistor in parallel), or a node reached only through current sources is an error that names
its blocks. The whole-diagram linearisation
(Linearisation page, `lab_linearize`) includes the circuit's states. *Export as Julia code* writes the circuit's
matrices into the controller file and steps them the same way, and the run is identical to ▶ Run. Examples, under
*Electrical circuits*:
- RC charging;
- a series RLC circuit, a second-order system;
- the textbook DC motor as an armature circuit driving a MuJoCo rotor (poles −2 and −10 /s, checked against
  K/((Js + b)(Ls + R) + K²));
- a PI speed loop around that motor.

Not modelled: nonlinear or switching parts (diodes, transistors, PWM), and thermal or hydraulic domains. A model
parameter used in a circuit field cannot be changed from `make(p, Ts; …)` (use `lab_design`).

**Closed mechanisms (linkages)**. Joints may form loops, as in Simscape Multibody: a four-bar linkage, a slider-crank.
Connect the last link to the rest with a joint and the loop is closed. KinetusLab keeps all the joints but one of each
loop as joints of the MuJoCo model and turns the remaining one into a constraint (MuJoCo `<connect>`). It picks a plain
Revolute or Spherical joint; a joint whose angle is wired, driven or given a start is kept. At least one Revolute or
Spherical joint must be in the loop. In a flat loop (all hinges parallel) the joint that closes it can still have
damping, a spring, friction, end stops, a torque and sensors, because its angle is a sum of the other hinges' angles
(MuJoCo fixed tendons). In a loop in space it must be plain.
- *Start:* the joints move from their initial positions until the loop closes. Given initial positions and driven
  joints are kept when they fit; a warning names one that does not. A loop that cannot close is an error with the gap.
- *Analysis:* a linkage has fewer degrees of freedom than joints, so the linear model's states are the independent joints
  only (the driven ones first), from the exact constrained equations (Tᵀ M T) q̈ᵢ = Tᵀ(τ − M Ṫ q̇ᵢ). The operating point
  is the assembled start position, not q = 0. KinetusLab.jl's `linearize` and `lab_linearize` do the same.
- *Accuracy:* at h = 1 ms the loops of the two examples stay closed within about 0.01 mm. The slider-crank's free motion
  and its A, B, C are checked against its equation of motion derived by hand (`tests/closed.rs`).
- *Not supported:* loops of sliders only, contact between the parts, and changing a linkage's initial positions from
  `make(p, Ts; …)` (use `lab_design`).

Examples, under *Closed mechanisms (linkages)*: a **four-bar linkage** (crank 0.10 m, coupler 0.25 m, rocker 0.20 m,
ground 0.30 m: the rocker swings 60°) and a **slider-crank** (r = 0.10 m, l = 0.30 m: a 0.20 m stroke), both with a PI
speed loop on the crank.

**Control basics** (signal blocks only, no MuJoCo): first-order system and its time constant; second-order systems
with ζ = 0.2, 0.7, 1; P versus PI control; PID with a load disturbance; integrator windup and anti-windup; on-off
(relay) temperature control. **Process control**: two interacting tanks. MuJoCo does not simulate liquid: each water
level is a body on a vertical slider whose damping makes it follow A·dh/dt = q_in − q_out, with linear outlet
resistances (q = Δh/R). *Two tanks: MuJoCo vs H2(s)* checks it against R2/(A1R1A2R2 s² + (A1R1 + A2R2 + A1R2) s + 1);
*Two-tank level control (PI)* holds tank 2 at 0.3 m with a 0–5 L/s pump against a leak. **Vehicle control (MPC)**:
*Lane change: MPC versus tube MPC*: two identical cars (1500 kg, 54 km/h) drive a double lane change (3.5 m) on
parallel roads with cones, one steered by plain MPC and one by tube MPC, both with the same dry-road bicycle model
x = (y, ẏ, ψ, r), a 0.4 s look-ahead on the path and ±10° steering. MuJoCo moves each car in the road plane (a
slider along the road at constant speed, a lateral slider, a yaw hinge); linear tyres (axle side force = grip ×
cornering stiffness × slip angle) are signal blocks under the car's mask. The model parameters *grip* (1 dry, 0.5
wet) and *wind* (a side gust from t = 9 s, 3 kN) set the scenario: dry and calm, the two cars drive alike (RMS 0.035
m from the path); wet with the gust, the MPC car is left 0.117 m off the path and tube MPC halves that (RMS 0.077 m
against 0.047 m). The numbers in the lab cards are checked in `tests/scape.rs`
(`gallery_models_do_what_their_cards_say`), and every model of this window runs the same in Julia
(`tests/scape_julia.rs`, `every_gallery_model_runs_the_same_in_julia`: the MJCF plant plus the generated Julia
controller give the same motion and Scope signals, to 1e-6).

**Julia Function block** (Control ▸ Controllers; as Simulink's MATLAB Function block): a controller you write in
Julia, with 1–8 inputs u1 … un and 1–8 outputs y1 … ym (set in its parameters). *⨍ Edit in Julia Editor* opens its
code, `<model>_<block>.jl` next to the model's `<model>_controller.jl`; a new file starts from a template with those
ports: `function <block>(t, u, s)` gets the time, the inputs as a vector and a `Dict` for its own state (empty at the
start of each run), and returns one number or a tuple of m. When the ports change, the parameters say so and offer a
new template (the old file is kept as `.bak`). A block in a subsystem has the subsystem's name in front
(`<model>_Ctl_Fn.jl`), and a block named like a file KinetusLab writes gets `_fcn` (`<model>_Controller_fcn.jl`). The
code follows its block: rename the block or the model, group it, or *Save as…*, and the file is copied to the new name;
a new model never takes over the code of an earlier one (it is then named `my_model2`). Two model files of the same
name in different folders (`week1\pendulum`, `week2\pendulum`) keep their own code: the second one opened or saved is named
`pendulum2` in KinetusLab, starts from a copy of the code, and a message says so (which file has which name is kept in
`code_names.json` beside the settings). A model in the system list shares its code with the model it was added from. The
code is not inside the model file: send its `.jl` file too when you give the model to somebody. KinetusLab's own simulator does not run Julia, so ▶ Run of a model
with this block writes `<model>_run.jl` and runs it in Julia Editor (starting it if needed); the diagram's 3-D view and
Scopes follow the run live. The generated controller calls the function at every sample Ts.

Build a model from blocks and run it, as in Simscape Multibody plus Simulink. The **Library** (with a search box:
it filters by block name and description) has multibody blocks — World Frame, Rigid Transform (translation, then a
rotation about an axis), Solid (box, cylinder, sphere or capsule; uniform, point-mass or custom inertia; colour;
mass 0 = look only, no mass or inertia), Revolute, Prismatic, Spherical and 6-DOF joints, Spring-Damper (a 3-D point-to-point element between the origins of two frames, along the line that joins them), External
Force, Transform Sensor — and signal blocks — Constant, Step, Sine Wave, Ramp, Signal Generator, Sum, Gain, Integrator, Transfer Fcn,
Saturation, Scope — and controller blocks (*Controllers* group): PID Controller (filtered derivative, output limits
with anti-windup), Lead-Lag k(s/z+1)/(s/p+1), State Feedback u = N·r − K·x (any number of state inputs; for LQR
gains), **MPC Controller**, **State MPC (tube)** and Relay (on-off with hysteresis).

**Sinks** (as Simulink's): **Scope**; **Display** shows its input's value on the block (the last value of a run, following
the replay, and live during an Arduino run); **To File** writes its input to a CSV file after each run (header
`t,<signal>`, one row per time step; a name without a folder goes in the model's folder, or the models folder for an
unsaved model; Simulink's writes a MAT-file); **To Workspace** puts its input into Julia Editor's workspace after
each run as `simout.time` and `simout.data` (as Simulink's timeseries `.Time`, `.Data`): KinetusLab writes
`<model>_workspace.jl` and a CSV file per variable in the Julia scripts folder, and Julia Editor runs it (it is started
if needed; when it is busy, the variables follow as soon as it is free). In a model with a Julia Function block, which
runs in Julia, the Displays follow the run and the files and variables are written when it ends (at most about 2000
samples). Two blocks cannot write the same file or variable (`out`, `Out.csv` and `./out.csv` are one file; `Y` and `y`
are two variables), and a To Workspace name must be a Julia variable name: one that hides a Julia function, such as
`length`, gives a warning. Sinks stay out of the analyses, as the Scope does.
`tests/sinks.rs` checks them, and runs the generated script in Julia.

**Stop Simulation** ends the run when |u| is above its limit (0: any input that is not zero, as Simulink's); on an
Arduino run every output is switched off. A model with a Julia Function block runs in Julia, which leaves it out.

**Design helpers:** the State Feedback block shows on the canvas which signal is wired to each x input (the gains
follow that order; the block names them inside, *x1 ArmAngle*, with the full names on hover), and its *⚙ Design K (LQR)…* panel linearises the model (exactly, as the Linearisation page,
about the initial-position-zero state with zero input) in the order of the wired states, solves the continuous
Riccati equation for K = lqr(A, B, Q, R) with Q = diag(q1 … qn) and R (matrix-sign-function solution polished by
Newton–Kleinman; no extra library), and gives N = −1/(C(A−BK)⁻¹B) for the chosen state, the closed- and open-loop
poles and an *Apply* button. Every plant state must be wired to one x input; the panel says what is missing (for
example "also wire Pole.w"). The plant may be inside subsystems and toolbox blocks, and may reach its joints through
motor blocks (gains, sums, back-EMF): then the whole open loop is linearised from the controller's output to the
signals on x1 … xn, which are taken as the state. A stiff gear or other mode at least 10 times faster than the rest,
whose states are not wired, is taken as settled at once, and friction built from blocks (a steep Gain into a
Saturation of ±1) is left out as a joint's friction is; the panel says both. The MPC block's *⚙ Model from linearisation* sets its
model G(s) to the linearised plant from the input it drives to the signal on *mo* (minimal form, 6 significant
digits). An MPC sample time that is not a multiple of the step is run at the nearest multiple, with a warning.

The MPC Controller holds an internal model G(s) (numerator/denominator), discretised with a zero-order hold at its
sample time; every sample it predicts the output over the prediction horizon Np, chooses Nc input moves that
minimise Q·Σ(ref − ŷ)² + R·ΣΔu² subject to the input limits (a box-constrained QP solved by warm-started coordinate
descent, finished by an active-set solve when that has not settled, so the moves are the optimum), applies the first move and holds it until the next sample; the difference between the measured output and
the model is treated as a constant output disturbance. For a stable model without a pole at 0 this leaves no
steady-state offset, even when the model is not exact. A model with a pole at 0 keeps a steady error under a constant
disturbance at the plant's input, and an unstable model lets the output run away (the diagram warns: use State MPC or
State Feedback). Its inputs are *ref* and the measured output *mo*. The generated Julia controller does the same arithmetic,
so Julia and ▶ Run agree.

The **State MPC (tube)** block plans from the measured state: inputs *ref* and x1 … xn, a model x' = A x + B u (A
typed row by row, rows separated by ;), discretised with a zero-order hold. Every sample it chooses Nc moves (the
last held to Np) that minimise Σ(x − x_ref)ᵀQ(x − x_ref) + r·Σ(u − u_ref)² + rd·ΣΔu² with a terminal weight P from
the discrete Riccati equation (as dlqr), within the input limits. (x_ref, u_ref) is the steady state that holds the
first state at the reference (x_ref = Ad·x_ref + Bd·u_ref), so a plant that needs a steady input, such as a mass on a
spring, reaches it; where nothing is needed to stay there, x_ref = (ref, 0, …, 0) and u_ref = 0. With **Tube MPC** ticked
(Mayne, Seron and Raković, 2005) the plan is made for the model's own nominal state z (z⁺ = Ad·z + Bd·v, started at
the first measured state) with the limits tightened by the margin, and the block applies u = v − K(x − z) with the
ancillary gain K = dlqr(Ad, Bd, Q, ρ·r): the feedback keeps the real state in a tube around the plan whatever the
disturbance or model error, and the tightening keeps steering in reserve for it. The dialog shows K. There is no
integral action: a steady disturbance leaves an offset, which a stronger K (smaller ρ) makes smaller. Julia's
generated `smpc_step!` does the same arithmetic.

Drag blocks onto the canvas (or click them), drag from port to port to connect: **frame** connections (blue
squares) make frames coincide, and a joint moves its follower frame F relative to its base frame B about or along
an axis of B; **signal** connections (triangles) run from an output to an input. A joint's *Actuation* adds a
torque/force input and its *Sensing* angle/rate outputs, so a whole closed loop is drawn on the canvas.
A wire dropped on a block's body (not exactly on a port) connects to that block's nearest port that fits, of the
inputs a free one, as in Simulink; when there is none, the status bar says why.

**Wires can be moved**: drag a wire segment to shift it (the middle vertical segment sideways, a horizontal segment
up or down, snapped to the grid); a moved route is saved in the file, double-click a wire to reset it, and ⊞
Arrange resets all. A wire drawn click by click keeps your bends; its last leg into the port goes around the blocks
in the way. **⊞ Arrange** lays the diagram out in bands: the mechanism from the World frame, then the circuits, then
the signal blocks in layers along the signal flow (sources left, Scopes right, feedback wires back below), with
room for every name.

Click a block to edit it (angles in degrees, signals in SI units); click the background for gravity, stop time and
time step.

**▶ Run** (F5 / Ctrl+T) builds the MJCF, simulates it with MuJoCo on a worker thread (progress bar; **■ Stop** or
Esc ends the run and keeps the result so far, and stops the 3-D replay) at the fixed step and evaluates the signal
blocks at every step (sensors read after `mj_step1`, controls written before `mj_step2`): the Scopes plot the
signals and the 3-D view replays the motion.

**The Scopes float** in their own window (opened after a run; move it to another monitor or next to the main
window): show or hide it with *Scopes* in any window's strip or *Windows ▸ Scopes*; its header has its own *▶ Run* and
*■ Stop* (F5 and Esc work there too), the model's name and time span, and, with kept runs, *Runs ▾*: a tick box
per earlier run to show or hide it (hidden runs are still exported); the window has File · View · Windows · Help
menus as the others; *⋯ More ▸ ⇲ Dock*
puts them back below the canvas (*⋯ More ▸ ⇱ Float* floats them again).

**Each Scope in its own window**, as in Simulink: *⧉ Separate windows* in the Scopes' toolbar (also *View ▸ Each
Scope in its own window*, and *File* in the Scopes window). After a run every Scope then has a window named after it,
to put side by side or on another monitor. The windows share the time axis, the zoom, the cursors and the replay, and
each has its own *▶ Run*, *Edit plot* and *Export plot*. Double-clicking a Scope block opens that Scope's window; a
window you close stays closed when you run again, *Scopes* in the program row opens them all, and *▤ One window* puts
them together again. The windows stay where you put them while a run is going and when it fails. The choice is kept for the next start.

**Planar drone** (*📚 Examples ▸ Mechanisms ▸ Planar drone (2 rotors, cascaded PID)*, `scape::planar_drone`): a
1 kg drone in a vertical plane (x and z sliders, a pitch hinge), two rotors at ±0.2 m whose External Force has
*turns with the body* ticked, so the thrust tilts with the drone. Height PID plus the hover thrust m·g gives the total
thrust; the position PID gives the pitch angle to lean at (±0.35 rad), the pitch PID the torque; a mixer shares
them (T/2 ± τ/2L) and each rotor is limited to 0 … 15 N. It climbs 1 m (about 5 % overshoot), then flies 1 m
sideways leaning at most 0.37 rad; tested in `planar_drone_flies`. It is drawn with a carbon tube, motors, turning
propellers, battery, camera and landing gear. **External Force** has the option *turns with the
body*: the force acts along the connected frame's own axis (MuJoCo: a site `<motor>` without `refsite`), off by
default and not written to the file when off, so older models load unchanged.

**Quadrotor in 3-D** (*📚 Examples ▸ Mechanisms ▸ Quadrotor in 3-D (4 rotors, orientation sensor)*, `scape::quadrotor`),
built like a real 450-size drone: an X frame (arms 0.225 m), 1.03 kg with motors, 0.1 m propellers (red at the front),
battery and landing skids, on a 6-DOF joint and resting on the floor at the start. Carbon plates, motors, speed controllers,
arm covers (red at the front), GPS, camera and lights are look only (*RigLook* under the mask), so the flight is the same without
them (`the_look_of_the_drones_does_not_change_the_flight`). Each rotor: command limited to 0 … 6.5 N,
motor lag 1/(0.03 s + 1), thrust along the body's z axis and the propeller's drag torque 0.016 m × thrust (diagonal pairs
spin opposite). The rig is one masked subsystem (Ctrl+U looks inside) with a Transform Sensor (*Orientation*) as its IMU.
Cascaded PID: height + m·g → total thrust; x → pitch to lean at → pitch torque; y → roll → roll torque; yaw → yaw torque
(limited to ±0.04 N·m); the X mixer gives each rotor T/4 ± τx/(4a) ± τy/(4a) ± τz/(4k_m). It takes off to 1.5 m (about 2 %
overshoot), flies 1 m along x, then 1 m along y, leaning at most 0.39 rad, and at 10 s turns 45° by speeding one diagonal pair
up (about 3.2 N against 1.9 N); before that the drag torques cancel and the yaw stays 0 (`quadrotor_flies`). **External
Force** can apply a **Torque** [N·m] about its direction instead of a force (MuJoCo: gear `0 0 0 d`), as Simscape's
External Force and Torque. The Examples cards of both drones have their own drawing.
**Transform Sensor** has the option *Orientation*: outputs roll, pitch, yaw [rad], ZYX Euler angles (as MATLAB's
`quat2eul(q, 'ZYX')`) computed from a MuJoCo `<framequat>`; pitch must stay within ±90°. Checked in
`sensor_orientation_angles` (30° about x, y, z read back as roll, pitch, yaw; a composed turn matches quat2eul).

Problems are listed on the right (no World Frame, a floating Solid, a joint that moves no mass, a loop that cannot close,
an algebraic loop, an unconnected input…); click one to select its block.

Templates (*📄 New*): pendulum with PID, free pendulum, mass-spring-damper, double pendulum, cart-pole balanced by
PID, Furuta pendulum, *Blank model*, and the controller templates **MPC position control of a mass-spring-damper** (model
1/(s²+2s+20), force limited to ±10 N, 0.2 m step), **LQR state feedback on a cart-pole** (K and N from the block's
LQR design with Q = diag(10, 50, 1, 1), R = 0.1, equal to ControlSystemsBase's `lqr` to 1e-6; force limit ±30 N;
the cart moves 0.5 m while the pole stays up, and it balances from 0.1 rad) and **relay on-off control** of the
mass-spring-damper (limit cycle around the reference).

**📚 Examples** (worked models that run as they are): two-link robot arm with a PID per joint, gantry crane (trolley
PID, swinging load), quarter-car suspension over a bump (road input through a Gain, static sag removed), coupled
pendulums (spring, energy beats), spherical pendulum (ball joint, force pulses, Transform Sensor), DC motor
position servo (PID → ±12 V → Kt/(Ls+R) with back-EMF → flywheel), plus the PID, cart-pole and Furuta templates.
These and the templates look like real rigs too (a crane on legs, a car body on guide posts, an arm with motors and a
gripper, pendulums on stands, a spring bench): the added parts have mass 0 and sit in one block, *RigLook*; delete it
and the motion stays the same. In the 3-D view a Spring-Damper is drawn as a coil spring (or, with a damping only, as a
damper), and a flat cylinder with *Propeller* in its name as a propeller whose two blades turn during a run (clockwise from
above with *cw* in the name; slowed down to 3 turns a second so that the direction can be seen).

**Virtual controls lab** (in 📚 Examples; the exercises of the MathWorks Teaching Resources *Virtual Controls
Laboratory*, rebuilt as MuJoCo models).

**Examples and labs open read-only** (a strip *🔒 Read-only example* above the canvas): their values (gains, step
times, stop time, Model settings, mask parameters) can be changed and run, but their blocks, names, places and wires
stay as shipped, so every student starts from the same model. Moving, resizing, wiring, deleting, pasting, grouping or
renaming is taken back with a note, and those menu items are greyed out. *💾 Save as…* (in the strip or the toolbar)
makes the model the student's own file, and then every edit is allowed. Templates (*New ▸*) are starting points and
open editable.

**Each lab has a task card** (*Lab task*, collapsible, above the canvas; in the Analysis window one collapsed strip in
the SYSTEM card, "▸ Lab task (runs in KinetusLab): <goal>", with *Open KinetusLab ↗*): goal, what to change,
what to observe and the numbers to expect (Lab 1a: ≈ 74.4 mph instead of 50, the gain is miscalibrated on purpose;
Lab 4b: C(s) neglects the 5 ms coil lag, ≈ 3° more overshoot in MuJoCo; the ball and beam: ±5 % in ≈ 1.6 s, ±2 % in
≈ 3.2 s). The MPC, LQR and relay templates have one too; the card is saved in the `.kinetus` file (`card`).

**Each lab canvas shows only its loop**: the rig, its look-only parts and the plant-side blocks (motor circuit,
traction limit and hill, crank servo) are one masked subsystem — *Car*, *Motor*, *CartPendulum*, *Furuta*,
*BallBeam*, *BallPlate* — whose ports are named after what they carry (Voltage → Angle_deg, Force_cmd → Speed,
Torque → BallPos, BeamTilt …); Ctrl+U looks under the mask. The results are identical to the ungrouped models
(tests compare them to 1e-9). Scope traces and Julia probes use the names on the canvas (*Motor.Angle_deg*), and a
block named like its subsystem keeps its name when the model is flattened (the car's input is still *Car_f*); a
sensor or actuator wired straight to a lab subsystem's port is named after the port (*CartPendulum.Force*,
*Furuta.PendAngle*, *Car.Speed*), the others keep the prefixed names (*Motor_Shaft_t*).

A Gain always shows *K* in its triangle and "K = value" under its name (Simulink's convention). Block names and the
K line sit on a small canvas-coloured patch, so a wire passing under a name does not cross its letters; a wire into
a signal input ends in one arrowhead (the port's own triangle is drawn only while the input is free); a horizontal
wire segment that would run on another source's wire (within 3 px), signal or frame, is moved 8 px aside, with a
short stub and a jog where it meets a port. A wire keeps its usual Simulink-style route (straight, same side, or
the feedback lane under the blocks) when that is clear; one that would pass through another block or its name is
routed around them with as few bends as it can, and a signal wire does not run along a frame wire (Scopes keep
clear of the mechanism). Wires also keep off the port names drawn outside a masked block (Voltage, BallPos …);
wires from different sources each get their own vertical track, on the side that crosses the fewest wires; and a
signal wire that crosses a frame wire is drawn with a small gap there, so the two do not look joined. A wire you
placed by dragging stays where you put it. A lab's task card folds (its header still shows the goal on one line)
only when the diagram's height limits the zoom; Fit includes the port names outside masked blocks. The default PID template is laid out
as a loop: Reference, Error, PID left to right, the mechanism on the right, the Scope above and the feedback below.

A masked subsystem shows its port names outside the block, above each wire (its title fills the block).

**Fit** always shows the whole model, centred; when that makes the block names smaller than 11 physical pixels a
note at the bottom says so ("Zoomed out to fit: names are small, zoom in with the mouse wheel"). A lab's task card
is folded when the canvas is shorter than 520 px or the names would be too small, to make room. While a block is
selected its dialog gets the height of the right panel (with a scrollbar) and the *3-D preview* folds; with nothing
selected the preview opens again. The Name fields are as wide as their text (at least 16 characters).

The **problem list** reports the signal blocks' problems (algebraic loop, unconnected inputs, bad parameters) first
and independently of the mechanics (an algebraic loop needs a block with a state in it: an Integrator, a Transfer Fcn with
more poles than zeros, or a PID with Ki only), then the mechanics' (a floating Solid and an algebraic loop are both listed).

Labs: Lab 1a cruise control open loop (gain 100, hill at 40 s), Lab 1b cruise control with proportional feedback
(Kp 500), Lab 2 first-order vehicle model (MuJoCo vs 1/(ms+b)), Lab 3 motor position PID (90° step, gains to tune),
Lab 4a DC motor transfer function (MuJoCo vs 115.6/(s(s+3.456)), from the Motor's R, Kt, J, b), Lab 4b closed-loop
transfer function (MuJoCo vs 57.8/(s²+3.456s+57.8)), and the lab rigs inverted pendulum on a cart, rotary (Furuta) pendulum, ball and beam and
ball and plate (tracks a circle), each balanced by cascaded loops.

The labs look like the lab hardware: the cruise-control car is a sedan (cabin, glass, lights, wheels) on a 2.5 km road;
the DC motor stands on a base plate with its shaft through a dial and pointer; the inverted pendulum's cart runs on
linear bearings along two steel shafts, over a beam with a scale (black and white, 0.1 m each) on trestles, driven by a
belt motor, and its pole swings in front of the cart (these parts sit in one block, *RigLook*, also in the two
cart-pole templates; the built-in cart-pole of the Analysis window has the same kind of track; a run ends where the
cart meets the end of the track); the ball and plate is a
framed glass plate on a column in a tray, with two servos and links; the rotary pendulum stands on a round base with
three posts and a top plate, the motor hangs under the plate, and the arm (with a counterweight) carries the blue
pendulum on a pivot block; the ball and beam has a base plate, a beam of two rails between end brackets pivoting on a
post at one end, and a motor whose crank and link lift the other end. These look-only parts have mass 0 (a Solid with
mass 0 is *look only*: it adds no mass or inertia, so every lab's rest state is an exact equilibrium; parts fixed to
the world are static), so they do not change the motion; the ball and beam adds a constant feed-forward torque
(*GravityHold*) that holds the level beam up, so it rests until the target moves; a rig's base stands on the floor, and
long scenery such as the road does not set the 3-D view's framing. The hill in Labs 1a/1b stays a force from t = 40 s
(the road is drawn flat). The crank is a light joint with its own servo that turns it with the beam, because the closed
loop through crank and link cannot be simulated. A car or other body that travels out of view is followed by the 3-D
camera (*Follow* in the playback bar; the floor is then large).

**The Analysis window analyses this diagram.** Always (since 0.10.13 there is no switch and no *Use this model*):
the diagram, the Analysis window and Julia Editor run one model and one controller. While the Analysis window shows a
built-in system picked in its SYSTEM card, KinetusLab's toolbar has one orange chip, *📈 Analysis shows <system> ↩*,
which brings the diagram back (any edit of the diagram does too). The
Analysis window's graph tabs follow the diagram's model and every edit (system "⚙ KinetusLab: name"; actuated joints are
its inputs, sensed quantities its outputs), the Julia page's T and Ts follow the stop time and time step, and the
signal blocks are written as a Julia controller, `<name>_controller.jl` next to the Julia scripts, rewritten
whenever the diagram changes. *+ New script* on the Julia page (or the new-model dialog) then writes a script that
includes it and runs it with `animate!`, so the Julia run matches ▶ Run in the Builder (a test checks that the
motions are identical). *▶ Run in Julia* on a Builder model always runs a script that uses this controller (an
older script for the model is replaced by a new one).

**While Julia runs KinetusLab's model, KinetusLab follows it too**: its 3-D view moves and its Scopes fill in
live, in step with the Analysis window's plots ("● live from Julia"); the generated controller reports every Scope
signal, inner ones such as references and PID outputs included, and with another controller the Scopes show the
plant signals they share with the run. At the end ▶ Play replays Julia's run with the Scopes' cursor.

A model saved from the Builder (*➕ Add to system list*) that is picked in the Analysis window opens in the Builder.
*File ▸ Add to
system list* keeps it; *File ▸ Open the MJCF in the Model Editor* opens the generated XML. **File ▸ Export as Julia
code…** writes the whole model as Julia that runs without KinetusLab, in a folder `<name>_julia` inside the folder
you choose, and opens it in Julia Editor: `<name>.xml` (the mechanism, MuJoCo MJCF), `<name>_controller.jl` (the
signal blocks; the model parameters are its keywords, `make(p, Ts; k = 20)`, and `<name>.jl` lists them in
`params = (…)` to edit), the code file of each Julia Function block, and `<name>.jl`, which loads both with KinetusLab.jl, simulates over
the stop time with the same physics step and plots every Scope in its own GLMakie window (one axis per unit; saving
them as PDF is one uncommented block). Its Scope signals match ▶ Run exactly (`exported_julia_program_runs_and_matches`
in `tests/scape_julia.rs`). With other parameter values, `make` sets the signal-block fields that use them (written
as Julia expressions, `Gain = (1/P_k) * F`) and rewrites the mechanism's numbers that follow them (masses, springs,
dampers, lengths, offsets, a joint's initial position) in the plant's model: the run is the same as KinetusLab
building the model with those values (`lab_design`), bit for bit. A field it cannot recompute (set inside a masked
subsystem, an MPC design, a rotation angle) gives an error naming it. The folder is a self-contained Julia
environment (`Project.toml`, `Manifest.toml`, a copy of KinetusLab.jl with the MuJoCo library in `KinetusLab.jl/`,
relative paths only, about 7.5 MB; only KinetusLab and GLMakie, what the script uses): copy it to any PC and run
`julia --project=. <name>.jl` there, after `julia --project=. -e "using Pkg; Pkg.instantiate()"` once (with a Julia
version other than the Manifest's `julia_version`, `Pkg.resolve()` instead). *💾 Save* (Ctrl+S) saves over the model's own file (for an example, a lab or a new
model it asks where, as *Save as…*, Ctrl+Shift+S) and writes a `.kinetus` file; a changed model shows "•" on its
tab and on *💾 Save •*. Opening another model, an example or a lab, or quitting, first asks *Save changes?* (Save,
Don't save, Cancel). A changed model is also autosaved every 2 minutes to `%APPDATA%\KinetusLab\autosave` (never over
your file); if KinetusLab did not close properly, the next start offers to recover it (*Later*, or Esc, keeps the copies
and asks again at the next start). Opening another model stops a run in progress, also on an Arduino. Ctrl+Z can go back
to the model opened before, with its own name and file.

**Two models at once.** *File ▸ Open in new window…* (Ctrl+Shift+O) opens a second model in a KinetusLab window of its
own, and *File ▸ New model in new window* (Ctrl+Shift+N) starts a new one, e.g. to build a model from parts of an old one:
select the blocks, Ctrl+C, then Ctrl+V in the other window (Windows key + ← / → puts the two side by side; the window
title has the model's name). The wires among the blocks, what is inside a subsystem and the model parameters the blocks
use come along. A parameter the other model already has keeps its value there, and a message names it when the two
differ. A copied World Frame, or one
inside a copied subsystem, is the same frame as the new model's World: both mechanisms stand in one world, at the place
they had (a Rigid Transform after the World moves one aside). Blocks copied without their World need a wire to one. Each window has its own
runs, Scopes, Analysis window and autosave. Julia and Julia Editor work with the window opened first; when that one is
closed, another one takes over. Julia Editor closes with the last KinetusLab window.

*📂 Open…* reads a model back and also converts old System Builder designs (`.design.json`). Undo/redo (Ctrl+Z /
Ctrl+Y), Delete; the model's *Name* is on the toolbar. The canvas's bottom-right corner has the view tools, as
Simulink's zoom controls: *⊞ Arrange*, *⤢ Fit*, *−* / *+* zoom with the zoom in per cent, and *⌨ Keys*. While the
model cannot run, a red strip at the top of the canvas says why (*✖ Cannot run · …*, with *Select block* and, for
several problems, ‹ 1 of n ›). Mouse and view keys as in Simulink (its R2026b list): drag the background to select
the blocks in a rectangle (Shift/Ctrl-drag adds them to the selection); the wheel zooms about the pointer and
Shift+wheel pans sideways; Space+drag or a middle-drag pans (a right-drag on the empty canvas too); **Space** fits the
diagram and Space+F the selection; Ctrl + / Ctrl − (or Space + / −) zoom, Ctrl+0, Alt+1 or Space+0 is 100 %;
Space+arrows pan (Shift: a page). Drag a block to move it, with Shift held to keep the move horizontal or
vertical; **Ctrl+drag or a right-drag on a block copies it** (or the selection it is in). **Quick insert**, as in Simulink: start
typing a block name over the empty canvas (or double-click it) and a search box opens at the pointer; it also knows
MATLAB names and common words (*tf*, *pid*, *slider*, *spring*, *plot* …); ↑ ↓ choose, Enter adds the block there,
Esc closes. **Wires** are drawn
from a port: drop on a port to connect; release on the canvas to go on click by click, each click a bend (the wire
runs through the bends at right angles; Backspace removes the last one, Esc or right-click cancels), and a click
on a port ends it. A wire dropped on a line joins it (an input takes that line's signal, a branch dot marks the
split), and Ctrl+drag or a right-drag on a line branches a new wire off it. Dragging a segment of a drawn wire moves its bends;
*Reset route* (or a double-click) routes it automatically again. A resized block's figure and text grow and
shrink with it. Double-clicking a Scope block (or *📈 Show the Scopes* in its parameters, or *Scopes* in the
window strip) brings the Scopes window to the front. The **3-D preview** can float in its own window too (*⇱ Float* above it, or *View ▸ Float the
3-D view*), as large as you like or on a projector; *⇲ Dock* (or closing that window) puts it back in the side panel. Right-click (without dragging) opens a menu for what is under the
pointer (Shift+F10 opens it at the selection): for blocks *Block parameters…*, *Create subsystem from selection*,
*Open subsystem* / *Look under mask*, *Ungroup*, *Create mask…* / *Edit mask…*, *Flip*, *Cut* (Ctrl+X), *Copy*,
*Paste here*, *Duplicate*, *Delete*; for a wire *Reset route* and *Delete connection*; for the background *Paste
here* (at the pointer), *Select all*, *Arrange*, *Fit to view* and *Model settings…*. With several blocks selected
the side panel lists them (click a name to edit that block) with *Group into subsystem*, *Flip*, *Copy*,
*Duplicate* and *Delete n blocks*.

### Model Editor (own window)

MJCF editor with syntax colouring and line numbers; the line a compile error points at is tinted red. Compile and
preview, then *Add to system list* to analyse the model in the Analysis window (a diagram saved under the same name is
kept as `<name>.kinetus.bak`). A file opened here takes the name in
`<mujoco model="…">`. When the XML does not compile, the preview is cleared and the error comes first in plain
words for the common mistakes (a moving body without mass, a tag not closed, a misspelt attribute or element, a bad
keyword or number, a repeated name, an actuator on a missing joint, a missing mesh file, unphysical inertia, a zero
size), followed by MuJoCo's own message with the element and line; the same wording appears wherever a model fails
to compile. Can also open the model in MuJoCo's `simulate.exe`. Text that you changed and did not save (*Save XML* or
*Add to system list*) is not lost without a question: *Save…*, *Don't save* or *Cancel* comes before quitting KinetusLab,
*Load template*, *Open model* and *Open the MJCF in the Model Editor*. Closing only the Model Editor window keeps the text.
A model without a sky gets a plain light background in the preview.

### Control — ⨍ Julia Editor

*Julia drives this page* (one name for it: *⨍ Julia Editor script*). (When a controlled output runs beyond 10× its
reference — at least 1 in its unit — a ⚠ line above the plots says the loop looks unstable and to check the sign of
the gains. Until Julia has plotted something, the plot area shows the *Try it in Julia Editor* code at full width with
📋 Copy above it; afterwards it folds away in the left column as *Try it: this model's loop in Julia*. The snippet
is a PID loop for the current system (`try_snippet`): its gains with their signs, N and saturation, the controlled
output (`output = 2,  # pole_angle` on the cart-pole), the reference and the initial state (a KinetusLab model
gets its `<name>_controller.jl` instead).
Right-click an equation anywhere to copy its LaTeX.)

A Julia session — Julia Editor's command window or a script, a Pluto notebook, or any Julia REPL — connects with
KinetusLab.jl's `lab = connect_lab()` and sends what the page shows: `animate!(lab, plant, controller; T)` simulates
in Julia while the page shows it **paced to real time** (the factor achieved is printed in Julia): the 3-D view
moves and the plots grow sample by sample on a 0…T axis — one plot per unit, at most six (outputs first, the
controlled output and its reference in a plot of their own on top, even when another output has the same unit, e.g.
the Furuta pendulum angle above the arm angle; then the inputs, never in an output's plot; when there are more units the last
output plot takes the rest and is labelled with all of them, e.g. *outputs y [m/s, rad/s]*; within one run the
signals of a plot are drawn solid, dashed, dotted, long-dashed in turn, also when Julia sets the colour; a plot
with more than three curves has its legend beside it; each plot is at least 80 px high and the plot area scrolls
when they do not fit), with the controller's reference (a `PID`, `Decentralized` or `DiscreteController`) always
drawn dashed in the reference orange, which no signal takes when a reference is shown. The units come from Julia
(KinetusLab.jl sends them with every run, also for `Plant(m; outputs = :state)`: m, rad, m/s, rad/s from the joint
types), so a state-feedback run gets one plot per unit too; at the end the full-resolution result replaces them and ▶
Play replays the run; `show!(lab, simulate(…))` sends a finished result, `lab_plot!(lab, t, v)` any signal,
`frame!(lab, data)` one state, `status!(lab, text)` writes in the status bar. `m = lab_model(lab)` loads the model
the app shows (every page runs it) and `show_model!(lab, m)` makes the app show another one (listed as *Custom:
name (Julia)* for this session; `clear = false` keeps the plotted curves).

**Comparing runs:** tick *Keep previous runs* (at most 4) in the left column: each new run from Julia keeps the one
before it, renamed *x (run 1)*, *x (run 2)*, … (unticking removes them). From a script,
`show!(lab, r2; label = "kd = 3", color = :red, clear = false)` adds a run whose curves are named *theta (kd = 3)*
and drawn in one colour (its reference dashed in the reference colour), next to the earlier ones;
`lab_plot!(lab, t, v; color, linestyle = :dash or :dot, width, unit = "rad")` styles a single signal (signals with
the same unit share a panel). The time axis spans the samples (from the first one, not before 0).

**Identification:** `multisine`, `prbs` and `chirp` excitation signals, `frf(res; freqs = u)` for the measured
frequency response, `simulate(…; noise, delay)` for a real loop and `set_param!` / `with_params` for parameter
studies (*File ▸ Examples ▸ 07_identification.jl*).

The left panel shows the link: *Connected to Julia* while a session is attached, then *Last Julia session ended
14:03:07 (2 runs shown)*, and *Waiting for Julia on port …* only before anything has come. If another KinetusLab
already holds the port it says so ("Julia will talk to that one. Close it, or start this one with
MUJOCO_LAB_LINK_PORT=…"), and Julia's `connect_lab()` prints the process number and the model of the app it
reached.

The left panel also **sets the timing**: *Simulation time T* and *Sampling time Ts* —
`animate!` uses them when the script gives no `T` / `Ts` of its own (explicit keywords win; a PID uses its own
`Ts`; one line on stderr says which values were used) and `T, Ts = lab_timing(lab)` reads them. It also **runs the
page's Julia script**: *▶ Run in Julia* runs it in Julia Editor (starting Julia Editor if needed), *■ Stop* ends a
running `animate!` early (the result so far is plotted; other running code is stopped by restarting Julia), *✎ Open
in Julia Editor* and *+ New script* (a fresh `control_<model>.jl` in Julia Editor's folder: connect, `lab_model`,
`lab_timing`, a PID — `Decentralized` PIDs for several inputs, the free response without actuators — and
`animate!`).

**When another model is selected** the app asks whether to open a new control script for it in a new Julia Editor tab
(*Don't ask again*, or the checkbox on the page). A new model clears the plots.

**Figures in Julia (Makie, bundled):** `using GLMakie` in Julia Editor, then `bodeplot(G)`, `marginplot(L)`,
`stepplot(G, 5)`, `impulseplot`, `nyquistplot`, `rlocusplot`, `pzmap` or `plot(res)` for a MuJoCo run open
MATLAB-like figure windows in LaTeX (Computer Modern) fonts (typed in the command window a figure opens by itself;
a script calls `display(fig)`; *Julia ▸ Close figures* closes them; closing Julia Editor closes them). CairoMakie
saves vector PDF/SVG (`paper_theme(columns = 1)` for a journal column); on a PC without OpenGL the command window
saves the figure as `figure_<n>.pdf`/`.png` instead. *File ▸ Examples ▸ 06_plots.jl* shows them all; the
KinetusLab.jl README has the details. (`plot!(lab, t, v)` is now `lab_plot!`, so it does not clash with Makie's
`plot!`.) **Edit and export a figure from the menu:** *Julia ▸ ✎ Edit figure…* (as MATLAB's figure Property
Editor) changes the current figure's title, axis labels (`$…$` is LaTeX), x and y limits, grid, line width, legend
place and size; *Apply* updates its window (the script is not changed). *Julia ▸ 💾 Export figure (PDF, SVG,
PNG)…* saves it with CairoMakie: PDF or SVG in vector, PNG at 300 dpi.


**KinetusLab runs.** Every run uses one fixed step h (the background settings). Blocks see y(t_k); their
outputs are held over the step h (a ZOH at h). Transfer Fcn/Lead-Lag integrate their state with RK4 under that
held input, Integrator/PID with Euler; the mechanics use implicitfast or RK4: MuJoCo's `implicitfast` (first order: the error falls in proportion to h)
or, chosen in *Model settings*, **RK4** (fourth order: halving h cuts the error 16×; about 4× the cost of a
step; a frictionless double pendulum from (2, −1) rad is 6.4e-2 rad off after 2 s at 1 ms with implicitfast
and 1e-8 rad with RK4) — use h ≤ 1 ms to compare forms. A run stops, with the time and the block, when a block
signal passes 1e12 or is not finite, or when a control would be ignored by MuJoCo (non-finite or above 1e10: it
zeroes every control and the loop is no longer closed); a ⚠ says when h is coarse for the model's fastest mode
(h·|λ|max > 0.2, from the mechanics linearised about the zero state, the Transfer Fcn/Lead-Lag poles, and the loops
the signal blocks make among themselves: an Integrator fed back through a Gain, a PID's integral or filter in a
loop; the ⚠ then names the block, e.g. *fastest mode ≈ 120 rad/s in the loop through Int*).
RK4 cannot be split into MuJoCo's `mj_step1`/`mj_step2` (the second falls back to Euler), so with RK4 a step is
`mj_forward` (sensors), the blocks, then a whole `mj_step`: the same timing as Julia's `simulate`, which gives the
same motion to the last digit. The integrator is saved in the file only when it is RK4; the status line names it
("h = 1.00 ms, mechanics RK4"). **Joint nonlinearities:** a Revolute or Prismatic joint has *Coulomb friction*
[N·m or N] (MuJoCo `frictionloss`, with near-hard impedance so a body pushed below the friction force stays put:
under 1 µm of creep in 2 s), *End stops* (limited, range in ° or m; stiff joint limits: a hinge under 5 N·m comes to
rest within 0.1° of its stop after a short impact transient, since MuJoCo's limit is a soft constraint), a Prismatic
joint's *Track ends at ±* [m] (a run ends there, with a message; it adds no force, and the frequency response takes no
notice of it) and, when actuated, a *Torque/Force limit* ± (the motor's output is clipped, MuJoCo
`forcerange`; the input signal is not; a joint with a limit gets an output port *t_applied* / *f_applied* with
the torque or force it actually got, read one step h behind like every sensor; it is a plant output only while
something is wired to it, and then after the joint's angle and rate, so the Analysis window's pages and Julia never
take it as the measured output). They act without contacts. Linearisation leaves them out, as MATLAB's
`linearize` leaves out Coulomb friction, and says so: the Linearisation page, the LQR and MPC design helpers and
Julia's `linearize` print "Coulomb friction, joint limits and actuator force limits are not in the linear model."
(only the parts the model has). The whole-diagram linear model leaves them out too. It is taken where the diagram
rests with its sources held: at the joints' initial positions when nothing moves, else where it settles; a diagram
that never settles is taken with every joint at 0, and the page says so. A PID with N = 0 gets a filter N = 2/h there. A PID or Saturation that rests exactly on a limit (a heater's 0 … 100 %)
is taken without it: the linear model is for the side inside the limits, and the page says so. The new fields are left out of the file when not used, so older files read and
write back unchanged. A run ends at the last step with t ≤ stop time + h/2 (stop 5 s at
h = 0.3 s ends at 5.1 s) and has at most 2 million steps h (2000 s at h = 1 ms); a warning says when it ends before
the stop time. The *PID Controller* block differentiates the error (D on error, Simulink's form:
a reference step kicks u); KinetusLab.jl's `PID` differentiates the measurement by default. A model of signal blocks
only (Step → Transfer Fcn → Scope) runs without a World Frame. An algebraic loop is reported with the blocks on
the loop outlined in red (click the message to select them). The Sine Wave block takes f in Hz and the phase in
degrees; its dialog shows ω = 2πf in rad/s and the phase in rad.

### The `.kinetus` format

A saved model is `<name>.kinetus`; the installer links these files to KinetusLab, so a double-click opens one. Up to
0.10.20 the name ended in `.scape.json`: those files still open, and Save then writes `<name>.kinetus` beside the old
file, which stays as it is. KinetusLab 0.10.20 and earlier do not list `.kinetus` files. Inside, the file is JSON text: `{"format": "mujoco_lab_model_builder", "version": 2, "name": …, "diagram": …}`.
Compatibility: 1.0 reads every file from 0.9 on (version 1 or 2) unchanged; a file from a newer KinetusLab still
opens, with a note that settings it does not know were ignored, and any unknown field is named in a note (with the
nearest known name, e.g. *did you mean 'friction'?*). A byte-order mark is accepted. Saving writes a temporary file
and then renames it, so a crash never leaves half a file.
The diagram has `gravity` [m/s², World axes], `stop_time` and `timestep` [s] (a step below 1e-5 s or above 0.5 s
is corrected when the file is opened, with a message), `next_id`, `blocks` and `wires`. A block is
`{"id", "name", "kind", "pos"}`: `pos` is its top-left corner on the canvas, and `kind` has a `"type"` and the
block's fields, in the units of its dialog (SI, angles in degrees). A wire joins two ports,
`{"a": {"block": id, "port": name}, "b": …}`: signal wires run from an output `a` to an input `b`, frame wires
join frame ports; optional `x` / `y` keep a route the user moved. Subsystems hold their own diagram in `inner`, and a
masked subsystem a `mask` (see *Subsystems* above). The full example is
[`assets/examples/pendulum_pid.kinetus`](assets/examples/pendulum_pid.kinetus) (the *Pendulum with PID*
template; a test opens and runs it). Excerpt:

```json
{"id": 3, "name": "Hinge", "kind": {"type": "Revolute", "axis": "Y", "k": 0.0, "c": 0.05, "q_eq": 0.0,
  "q0": 0.0, "v0": 0.0, "actuated": true, "sense_q": true, "sense_v": false}, "pos": [180.0, 90.0]},
{"id": 10, "name": "PID", "kind": {"type": "Pid", "kp": 40.0, "ki": 30.0, "kd": 6.0, "n": 100.0,
  "lo": 0.0, "hi": 0.0}, "pos": [330.0, 300.0]},
…
"wires": [{"a": {"block": 1, "port": "F"}, "b": {"block": 2, "port": "R"}}, …]
```

A file that does not parse is reported by its first bad block, e.g. *Pid block 'PID': missing field kp*.

**Plots.** Every plot uses the same axes (`common::PlotAxes`): ticks at 1, 2, 2.5 or 5 × 10ᵏ chosen so
each axis carries at least three numbers, preferring a step that lands on the data's extremes (a 5 N step
reads 0 / 2.5 / 5); a constant signal gets a ±10 % band (±1 around 0) instead of a collapsed axis. Bode
plots have decade ticks with 2 and 5 between them when there is room, and phase ticks at 15°, 30°, 45° or
90°. The pole-zero map hovers each pole's value with its ωₙ and ζ. The y axes say what and in which unit,
e.g. *position [m]*, *u: torque [N·m]* (units come from the sensor and actuator types: rad, m, rad/s, m/s,
N, N·m, and V for an actuator named *voltage*; a Constant, Step, Sine or Gain block has an optional *Output unit*
that labels the Scopes' y axis, e.g. [mph] in Lab 1a). In the Scopes a reference (a Step or Constant source, or a
block named …reference, …setpoint or …target) is dashed in the reference colour, as on the Analysis window's pages,
and the measured signals are solid; a Scope whose signals have different units draws one plot per unit, stacked,
with one time axis and cursor (y limits set in *Edit plot* count only when *to* is above *from*; the y label is the signal and unit, or the unit when a plot has several signals);
the time axis ends on a labelled stop time, and the cursor's time is written
at the plot edge away from the legend. **Numbers** follow one rule everywhere (`core::fmt_num`): 4 significant
digits, a true minus sign (−26), no space before ° (60°), and ×10ⁿ below 10⁻³ or from 10⁶ on (2×10⁻⁵,
3.5×10³⁶); an axis whose values are that small or large writes its common exponent once, on its last tick
(−1.00 … −0.05×10¹⁰), never 37 digits or "0.00001". The margins grid keeps 4 significant digits with their
trailing zeros (8.480°, 287.0 rad/s), right-aligned in one font, and "—" where there is no crossing. Every ω in the margins grid and the
Frequency Results carries "rad/s". Legends list signals in port order and sit in the plot's emptiest corner;
the root locus, pole–zero map and Nyquist plot have their legend as a row above the plot with the real
×, ○, ■ and + shapes. References are named *r: position* (*r₁: …* with several loops). In the Scopes a
second signal of the same unit is dashed (traces on top of each other stay visible), the time axis starts at
0, the cursor's time is written at the bottom edge, and stacked Scopes share one left edge.
The Scopes' toolbar is one row (two in a narrow window): *▶ Run*, *■ Stop*, the mouse mode, zoom, cursors,
replay, the window buttons and *⋯ More*. *⋯ More ▸ Keep previous runs* (at most 8) keeps runs (earlier runs drawn thinner, paler and
dotted, the current run solid; each run is named by what changed, *run 2 · Kd: k 0 → 0.05*, and only the
traces that changed carry the name); *⋯ More* also has *💾 Export CSV…* (columns `t [s]`, then `Scope: signal [unit]` for each Scope's
signals in port order) and, with kept runs, *💾 Export all runs…* (one file, a first column `run` with each run's
label, the header listing every run's diagram SHA-1).
**Zoom and autoscale** (the Scopes' toolbar, as that of Simulink's Scope): the mouse-mode drop-down chooses what a drag does: ✋ Pan (drag
moves; Ctrl+wheel zooms, right-drag draws a zoom box, double-click fits), ⬚ Zoom box (drag a box), ↔ Zoom t (drag across
a time span: every plot follows, their time axes are linked) or ↕ Zoom y (drag up or down on one plot); *🔍+ / 🔍−*
halve or double the time span shown; *⤢ Autoscale* fits every plot to its data again; *⋯ More ▸ Auto-scale y* keeps each
plot's y axis fitted to the data in the time span shown, so zooming in time rescales y (a ↕ zoom turns it off).
A new run always starts fitted. **Legends and axis names:** a Scope's legend sits in a corner that covers no
curve; when every corner holds one, it is a row above the plot (click a name there to hide or show its line). A
signal name too long for a low plot is shortened on the y axis (the part after the last dot, then only the unit);
the legend keeps it whole. A block's *Output unit* (sources, Gain, Sum, Saturation and the controllers: PID,
Lead-Lag, State Feedback, MPC, State MPC, Relay) labels its signal on the axis, the legend, the cursor table and
the CSV. **Data cursors** (*📍 Cursors*, as Simulink's Cursor Measurements): a vertical line
across every plot that you drag along time (the pointer turns into ↔ over it); each signal gets a dot and its value
where the cursor crosses it, and a table under each Scope lists t and every signal's value [unit]. *Two (Δ)* adds a
second, dashed cursor and the differences Δt (with 1/Δt in Hz) and Δy: read a period, a rise time or an overshoot.

**Edit and export a Scope's plot.** *✎ Edit plot…* and *💾 Export plot ▾* are the two blue buttons beside each Scope's name. *Edit plot* (also *File ▸ Scope plot: <name>* in
the Scopes window and in KinetusLab) sets its title, the time-axis label, each
plot's y label and fixed y limits, the line width, grid and legend place, and each signal's name in the legend, line
style (solid, dashed, dotted or dash-dot, as MATLAB's `-`, `--`, `:`, `-.`), line width (its own, or the plot's) and
colour; changes show at once, Ctrl+Z undoes them and they are saved with the model. The same styles are used in the
exported figures, the plot's Julia script and the model's *Export as Julia code* script (Makie's `linestyle` and
`linewidth`). *💾 Export plot ▾* saves the
plot as a figure for a report or a paper: **PDF** or **SVG** (vector, Times, inward ticks, the light theme's
colours) or **PNG** (300 dpi), the time range as shown and y fitted to the data in it (or the fixed limits), the kept
runs dotted. Titles, axis labels and legends are **LaTeX by default**: a name with underscores gets a subscript
(`Error_MPC` → Error<sub>MPC</sub>, `y_tube` → *y*<sub>tube</sub>, `theta1` → *θ*<sub>1</sub>), a one-letter variable is
italic (*t* [s]) and units stay upright; a label you write with `$…$` (e.g. `$\omega$ [rad/s]`) is used as it is. The
same rule is used in the Julia scripts (`L"…"` strings) and by KinetusLab.jl's `plot(res)` (`texlabel`). The exported
size (432 pt = 6 in wide by default, 252 pt for one column) and whether it has a title are set in Edit plot. *Julia script (opens in Julia Editor)* writes `<model>_<scope>_plot.jl` and its data `…_plot.csv` in the
scripts folder and opens the script: a Makie figure in LaTeX fonts that draws the same plot; change anything and
run it, and it saves the figure as PDF, SVG and PNG next to the script. The CSV's header names the columns after
the signals with their units (`t [s],Slider.p [m],Reference`).
Every CSV export (*File ▸ Export CSV* on the pages and the Scopes' *💾 Export CSV…*) starts with `#` lines that
say how the data was made: `# KinetusLab 0.8.0 (MuJoCo 4.1.0) · model <name> (sha1 <SHA-1 of the MJCF>) ·
h = 0.002 s · Ts = 0.01 s · integrator RK4 · record every step · 2026-12-08 14:03 UTC`; a Builder run adds
`# diagram <name>.kinetus (sha1 …)` (the signal blocks' gains are not in the MJCF) and `# run: run 2 · Kd: k 0 → 0.05`;
then the page and a `# columns:` line. Numbers have the shortest digits that read back exactly. Read it with MATLAB
`readtable(f, "CommentStyle", "#")`, pandas `read_csv(f, comment="#")` or Julia
`readdlm(f, ','; header = true, comments = true)`; KinetusLab.jl's `write_csv(res, f)` writes the same header format.
A single output is blue and a single input purple on every page; several signals get one colour per name.

All equations are typeset from LaTeX by a small built-in TeX engine (`src/gui/tex.rs`): fractions,
scripts, accents, radicals, `\left…\right`, matrices, `aligned` and `cases`, with TeX spacing. Glyphs
come from Windows' Cambria Math font.

**View menu.** Six themes: *Light*, *Dark*, *High contrast (projector)*, *Sepia (paper)* (a warm low-glare theme for long reading), *Midnight blue* (a deep-navy dark theme) and *Colour-blind safe* (Okabe–Ito colours: blue for MuJoCo, vermillion for theory, no red–green pairs). The choice is saved in
`kinetuslab_settings.json` next to the custom-model folder, together with the window's size, position
and maximised state, but every window now opens full screen and these are no longer read. Every pane can be resized: drag the
dividers between the controls, the 3-D view, the equations and the plots (double-click a divider to
reset it, or use *View ▸ Reset pane sizes*). *View ▸ Zoom* zooms every window (in the Analysis window also Ctrl + / Ctrl − / Ctrl 0); the zoom is saved.
The left column and the right pane show solid scroll bars whenever there is more to see.

**Keyboard.** *Help ▸ Keyboard shortcuts* lists them all (also *⌨ Keys* in KinetusLab and *Help* in Julia
Editor). Analysis window: **F5** runs the page shown (▶ Run, ∂ Linearise or ▶ Run in Julia), **Ctrl+1 … Ctrl+5** open the
five page tabs. KinetusLab: F5 or Ctrl+T run, Esc stops, Ctrl+A selects every block, **Space** fits the diagram
(Space+F the selection; not while a text field is being typed in), Ctrl + / Ctrl − zoom and Ctrl+0 is 100 %, Ctrl+O / Ctrl+S open and save, Ctrl+Z / Ctrl+Y undo and redo,
Ctrl+G groups, Ctrl+M masks.

**KinetusLab menu bar.** As in Simulink, KinetusLab's window has *File* (New…, Examples…, Open…, Open in new window…, New model in new window, Save, Save as…, Add
to system list, Show in the Analysis window, Open the MJCF in the Model Editor, Export as Julia code…), *Edit* (Undo, Redo, Cut, Copy, Paste, Duplicate,
Delete, Select all, Flip), *View* (Fit to view, Arrange the blocks, Show the Scopes, the theme and the zoom), *Diagram* (Create subsystem,
Ungroup, Create/Edit mask, Look under mask, Block parameters…, Model settings…), *Simulation* (Run, Stop, stop time
and solver), *Analyse* (the pages of the Analysis window), *Windows* and *Help*, each with its shortcut; commands that need a selection are greyed without one.

3-D view: left-drag rotates, right-drag pans, the wheel zooms, double-click resets the camera.

When run from source (`cargo run`), custom models are stored in `../user_models` (`*.xml` plus
`index.json`), the same folder the Python edition uses, so models added in one edition appear in the
other. A KinetusLab model is saved as `<name>.xml` plus `<name>.kinetus`, so it can be
edited again in KinetusLab (the Python edition sees only the XML); designs from the earlier System
Builder (`<name>.design.json`) still load, with their parameter sliders and derived equations. The installed app uses `%APPDATA%\KinetusLab\user_models` instead. Set `MUJOCO_LAB_MODELS`
to use a different folder.

## Julia

Julia needs Julia (1.10 or newer) and the KinetusLab.jl package. When run from this source tree the app
and the IDE find the package by themselves: they use `julia` from PATH with the project
`../KinetusLab.jl/examples`, which has KinetusLab and ControlSystemsBase. Elsewhere, set both in the IDE's
*Julia ▸ Settings*. They are saved in `kinetuslab_settings.json` (shared by the app and the IDE). You can
also set the project with `MUJOCO_LAB_JULIA_PROJECT`.

**The KinetusLab.jl manual.** *Help ▸ KinetusLab.jl manual* (in every window, and in Julia Editor) opens
the package's manual in the browser: 13 chapters from the first script to identification and the app link,
plus a function reference built from the docstrings. It is one HTML file, with a PDF beside it
(`KinetusLab.jl/docs/KinetusLab.jl-manual.html` and `.pdf`; the installer puts them in
`KinetusLab.jl\docs`). `julia --project=examples docs/make.jl` in KinetusLab.jl rebuilds both, and runs every
example in the manual as it does: a wrong example or number stops the build.

### Julia Editor, the Julia IDE (`julia_editor.exe`)

Only one Julia Editor window runs: it listens on 127.0.0.1:47802 (`MUJOCO_LAB_IDE_PORT`) so KinetusLab can
open a script in a new tab, run it, stop it or bring the window to the front (`src/gui/ide_link.rs`:
`PING` / `OPEN path` / `RUN [path]` / `STOP` / `FOCUS`). Starting `julia_editor file.jl` while it runs
hands the file to the running window; `julia_editor --run file.jl` also runs it.

Laid out like MATLAB: the **current folder** (Julia's `pwd()`; double-click a folder to enter it, a
file to open it) and the **workspace** (the variables Julia holds: name, value, size, type — double-click one
to open it in the **variable viewer**, a table of a vector or matrix with row and column numbers, or the value
as Julia prints it; it follows the variable after each run; right-click: show it in the command window) on the
left; the **editor** (tabs, syntax colouring, line numbers; **Find / Replace** with Ctrl+F / Ctrl+H, every
match tinted, F3 / Shift+F3 next and previous, Match case, Whole word, Replace all; the files open when Julia
Lab closed open again at the next start, and *File ▸ Recent* lists the last ten) above the **command window**,
Julia's own REPL in a terminal. Everything the REPL does works: Tab completion (`\alpha` Tab types α), ↑/↓ and
Ctrl+R history (kept between starts), the `?` help, `]` package and `;` shell modes, `readline()`, colours and
progress bars. Shift+Enter starts a new line, Ctrl+C stops the running code (or copies, when text is selected),
Ctrl+V pastes (code copied from a REPL loses its `julia>` prompts), `clc` clears. **▶ Run** (F5) saves and runs the file, *▾ ▸ Run section* (Ctrl+Enter; the drop-down beside ▶ Run) runs the `##` section the
cursor is in (line numbers in errors stay right), *▾ ▸ Run selection / line* (F9) runs the selection or the current
line; code that is not complete (F9 on `for i in 1:3`) is not run, and the Command Window says so. Errors show in red with the student's own stack frames; **■ Stop** sends Ctrl+C (the
variables stay); pressed again it restarts Julia (the workspace is cleared), for code that does not stop.
`using KinetusLab` is loaded before the first prompt. ControlSystemsBase and GLMakie then load on Julia's second
thread, and a first figure is compiled, while you work (about 20 s; the status bar shows the step). Code that needs
GLMakie sooner waits for it. The prompt itself waits only for the last part of GLMakie, about 1.5 s, because its window
library must start on the first thread.
**Debugger.** A click left of a line number (or F12) sets a red dot. ▶ Run then pauses before that line: the line is highlighted,
the workspace shows the function's own variables, and the `debug>` prompt evaluates Julia there (`b = 3` changes `b`); F9 runs the
selected lines there too.
*Continue* F5, *Step* F10, *Step in* F11, *Step out* Shift+F11, *Stop* Shift+F5, or MATLAB's `dbstep`, `dbcont`, `dbstack`,
`dbquit`. Red dots work in scripts, sections, included files, functions called from the prompt, and in a controller that
`simulate` calls. JuliaInterpreter (bundled) interprets the student's code only (`assets/julia_ide_debug.jl`); MuJoCo
and the packages run compiled, so a 5 s simulation takes the same time, but a long loop in the student's own code is about
20 times slower while red dots are set. Code in `@async` or `Threads.@spawn` does not pause.
The terminal is a Windows pseudo-console (`src/pty.rs`) with its own screen (`src/term.rs`, `src/gui/ide_term.rs`);
▶ Run, the workspace and the viewer use a local socket beside it (`assets/julia_ide_server.jl`).
`tests/ide_terminal.rs` types into a real Julia and checks the screen. KinetusLab.jl's own first calls
(a model, `Plant`, `simulate`, PID, `linearize`) are compiled when the package is precompiled at install
(PrecompileTools; 6–8 s → 0.2 s). When Julia precompiles packages (once after an install or an update) the status
bar says so, with the number done and the time.
**Opening the other programs from Julia Editor.** KinetusLab is the main program (the installer starts it and makes
its desktop shortcut), and Julia Editor's toolbar opens it and the others too, each shown with its own icon (also
the icon of its window): **KinetusLab** (the main window, the diagram: blue pendulum), **Analysis** (blue Bode
plot), **Model Editor** (orange MJCF page) and **Scopes** (scope screen); Julia Editor's own icon is a purple command window
(drawn by `assets/icons`, also its desktop and Start-menu shortcut); the **Apps** menu has them too, plus the Analysis
pages (Response, Frequency response, Linearisation, Control (Julia)) and Pluto. When KinetusLab
is running the window comes to the front (Julia Editor sends `SHOW main`, `SHOW analysis` … on the app's link; `builder`
still means the main window); when it is not, Julia Editor starts it (`kinetuslab.exe --show analysis`). Each program has its own **splash screen**:
KinetusLab's is blue with its pendulum icon (*Loading the models…*, shown while the app loads), Julia Editor's purple with its
command-window icon (*Starting Julia…*, until Julia is ready, 30 s at most). A click or Esc skips it, and
*View ▸ Show the splash screen at start* in each program turns it off.
**Aa** (toolbar) and *View* set the **code font** of the editor and command window (the monospace fonts installed on
the PC: Consolas, the default, Cascadia Mono and Code, Lucida Console, Courier New, and JuliaMono, JetBrains Mono, Fira
Code … when installed; or *Other font file…*, a .ttf / .otf; a file that is not a font for code is refused with the
reason; symbols the font lacks come from Segoe UI Symbol), the **font size** (A− / A+ or a slider, 8–36 pt),
the **interface size** (60–250 %, also Ctrl + / Ctrl − / Ctrl 0) and the **theme** (the six themes of KinetusLab);
they are saved for the next start.
*File ▸ Examples*: `01_pid_with_the_app.jl` (PID on the app's model, live), `02_lqr_cartpole.jl`
(LQR designed on MuJoCo's linearisation, shown on the cart-pole), `06_plots.jl` (the Makie figures) and
`07_identification.jl` (multisine, PRBS and chirp, the measured frequency response, parameter studies). 01 and 02
are written for Julia Editor (they drive the app); 06 and 07 are KinetusLab.jl's examples of the same number, and its
01–05 (basics, PID, LQR, your own model, Furuta) are in its `examples` folder. The first
start makes `Documents\KinetusLab` with these examples as the current folder. *Help ▸ Julia Editor help* has a
MATLAB → Julia table, one row per function.

**📓 Pluto notebook mode** starts a Pluto server (in its own Julia, from the environment
`KinetusLab.jl/pluto`) and opens notebooks in the web browser. *+ New notebook* writes a notebook whose
first cell activates KinetusLab.jl's examples environment, shared by every notebook (there is none per
notebook, and Pluto's own package manager is off), and which
connects to the app, runs a PID with `animate!` and reports the overshoot — change `kp` and the
simulation runs again in the app. Notebooks in the current folder are listed with *Open in Pluto*.

How the IDE works: it runs `assets/julia_ide_server.jl` (compiled into the IDE) in Julia, with stdin for
commands (`EVAL`, `RUN`, `COMPLETE`, code escaped onto one line) and stdout for everything printed, as it is
printed; control lines (done, workspace, completions) start with `\x01`. Code is evaluated in `Main`
with `include_string`, like the REPL (the value is shown unless the line ends with `;`, `ans` is set).
Stopping kills the whole process tree (juliaup's `julia` is a launcher; Pluto has worker processes).

### The link: Julia drives KinetusLab

The app listens on `127.0.0.1:47801` (`MUJOCO_LAB_LINK_PORT` changes it, on both sides). One text line
per command, answered `OK …` or `ERR …` (`src/link.rs`, `KinetusLab.jl/src/link.jl`): `HELLO`, `MODEL`
(the app writes its current MJCF to a file — in `julia_link\` next to the settings file, or next to the
model's own file when it uses meshes — and answers its path), `LOAD name\tpath`, `FRAME t\tqpos…`
(no answer, for video-rate streaming), `TRAJ t…\tqpos…[\tpaused]`, `SERIES clear`,
`SERIES y|u\tname\tt…\tv…`, `STATUS text`. Each client gets a thread; commands reach the GUI over a
channel and are answered on the next frame.

### The app's own Julia process

The app can start `julia -e "using KinetusLab; KinetusLab.serve()"` without a console window and keep it
running (it passes its own `mujoco.dll` in `MUJOCO_LIB`, so both sides run the same MuJoCo); it served the PID
page, removed in 0.10.13. `src/julia.rs` holds the process bridge, `src/gui/julia_run.rs` the shared process and
the run engine. (`julia_templates/` holds the controller templates of the earlier in-app
Julia page, kept for reference; the IDE's examples are in `assets/ide_examples/`.)

**In the installer.** `build_installer.ps1` copies this machine's Julia installation to `julia\` and
`../KinetusLab.jl` to `KinetusLab.jl\` (with its `examples` and `pluto` environments). It does this with
`installer/bundle_julia.jl`, and nothing is downloaded. It also builds a minimal package depot in
`julia\depot` from the packages, with their binary artifacts, listed in both environments'
`Manifest.toml`. Before packaging, the script checks that the bundle works on its own, with no `~/.julia`
(KinetusLab with an LQR design, and Pluto).

Julia's compile caches are tied to the folder they were built in. So the installer compiles the
packages again in the install location (`precompile_julia.cmd`), and the uninstaller removes those
caches. The installed app and IDE find the bundled Julia by themselves. They run Julia with
`JULIA_DEPOT_PATH = %APPDATA%\KinetusLab\julia_depot;<app>\julia\depot`. Anything Julia has to
compile later goes into the writable folder in the user's profile, and the user's own Julia
installation is never touched. *Julia ▸ Settings* in the IDE can still point both at another Julia.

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


## Licence

© 2026 Sudchai Boonto. The program code is free software under the MIT licence (`LICENSE`). The teaching
material — the KinetusLab.jl manual, the Teaching guide, the lab and example texts and models, and the example
scripts — is under the Creative Commons Attribution 4.0 licence (CC BY 4.0, `LICENSE-docs.md`): share and adapt
it for any purpose, crediting "KinetusLab by Sudchai Boonto". Parts made by others keep their own licences
(MuJoCo: Apache-2.0; Julia and the Julia packages: MIT; the Rust libraries: listed in the installed
`licenses` folder).
