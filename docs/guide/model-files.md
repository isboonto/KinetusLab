# Model files

[← KinetusLab](../../README.md) · [The app](app.md) · [Julia](julia.md) · [Setup and updates](installer.md) · [Development](development.md)

The `.kinetus` file, so that you can read, write or generate models with other programs.

## The `.kinetus` format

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
masked subsystem a `mask` (see [Subsystems and masks](app.md#subsystems-and-masks)). The full example is
[`assets/examples/pendulum_pid.kinetus`](../../assets/examples/pendulum_pid.kinetus) (the *Pendulum with PID*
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
