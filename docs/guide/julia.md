# Julia and Julia Editor

[← KinetusLab](../../README.md) · [The app](app.md) · [Model files](model-files.md) · [Setup and updates](installer.md) · [Development](development.md)

How KinetusLab, Julia Editor and the [KinetusLab.jl](https://github.com/isboonto/KinetusLab.jl) package work together.

## Setting up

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
