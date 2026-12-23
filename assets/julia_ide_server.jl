# Julia Editor (the KinetusLab Julia IDE): what runs beside Julia's own REPL in its Command Window.
#
# Julia Editor starts `julia -i julia_ide_server.jl` in a terminal (a Windows pseudo-console), so the
# prompt is Julia's REPL: history, Tab, ] ? ; modes, Ctrl+C, readline(). This file loads the packages a
# first script uses and then, beside the REPL, answers Julia Editor over a local socket (port and token
# in JULIA_EDITOR_LINK). One command per line; code is escaped like a Julia string literal (\\ \n \t …):
#   PUT <id>\t<code>                      code for the prompt (Julia Editor then presses Enter)
#   FILE <id>\t<path>                     include("path") for the prompt
#   PART <id>\t<show 0|1>\t<file name>\t<title>\t<code>   part of a file (a section): the prompt shows
#                                         `# title`, Enter runs the code with the file's line numbers
#   PASTE <code>                          into what is being typed, without running it
#   DO <id>\t<print 0|1>\t<code>          evaluate in Main while the prompt waits (1: it prints)
#   BREAKS <id>\t<file>\x02<line>,<line>…\x03<file>…   the red dots
#   VIEW <id>\t<name>                     a variable for the variable viewer
# Answers, one per line:  READY <version> · SET <id> (the prompt holds the code) · BUSY / IDLE ok|err <message> (a
# command typed at the prompt started, ended) · DONE <id> ok|err <message> · WS <entries>
# · PAUSE <line>\t<file> / RESUME (the debugger) · PROG <step> <steps> <label> (loading the packages), WARM (all are loaded)
# · VIEW <id> TABLE <name>\x02<type>\x02<size>\x02<cut>\x02<row>… (cells separated by \x03)
# · VIEW <id> TEXT <name>\x02<type>\x02<line>…
# (entries and list items separated by \x02, the fields of an entry by \x03).

module JuliaLabServer      # keeps the server's own names out of the workspace (Main)

import REPL, Sockets
using REPL: LineEdit

const SEP, FLD = '\x02', '\x03'
const LINK = let (port, token) = split(pop!(ENV, "JULIA_EDITOR_LINK"), ':')
    sock = Sockets.connect(Sockets.localhost, parse(Int, port))
    println(sock, token)
    sock
end

ctrl(msg) = (write(LINK, msg * "\n"); nothing)
# every control character, newline and tab included: a WS entry must stay on its one protocol line
clean(s) = replace(s, r"\s*[\x00-\x1f\x7f]+\s*" => " ")
short(s, n) = length(s) > n ? first(s, n - 1) * "…" : s

# the debugger (julia_ide_debug.jl), once a red dot is set; paused at one; some red dot is set
const DEBUGGER = Ref{Any}(nothing)
const PAUSED = Ref(false)
const DOTS = Ref(false)

# name => value of the workspace's variables; while paused in a function, that function's (as in MATLAB)
function variables()
    here = DEBUGGER[] === nothing ? Pair{Symbol,Any}[] : Base.invokelatest(() -> DEBUGGER[].variables())
    DEBUGGER[] !== nothing && DEBUGGER[].FRAME[] !== nothing && DEBUGGER[].FRAME[].framecode.scope isa Method && return here
    seen = Set(first.(here))
    return vcat(here, Pair{Symbol,Any}[n => getfield(Main, n) for n in names(Main; all = true) if isdefined(Main, n) && !(n in seen)])
end

# the red dots of the editor: <file>\x02<line>,<line>… separated by \x03
function set_dots(text)
    list = [(f = split(e, SEP); String(f[1]) => parse.(Int, split(f[2], ','))) for e in split(text, FLD; keepempty = false)]
    DOTS[] = false
    if DEBUGGER[] === nothing
        isempty(list) && return
        if Base.find_package("JuliaInterpreter") === nothing
            return above_prompt(() -> println("Red dots need the package JuliaInterpreter: ] add JuliaInterpreter, then Julia ▸ Restart"))
        end
        DEBUGGER[] = include(replace(@__FILE__, r"\.jl$" => "_debug.jl"))
        Base.invokelatest() do
            warm = DEBUGGER[].warm
            Threads.@spawn :default warm()
        end
    end
    Base.invokelatest(() -> DEBUGGER[].set_breakpoints(list))
    DOTS[] = !isempty(list)
end

# with red dots set, code runs in the debugger
function run_debug(f, args...)
    try
        return Base.invokelatest(f, args...)
    catch e
        nameof(typeof(e)) === :Quit || rethrow()
        printstyled("Debugging stopped.\n"; color = :yellow)
        return nothing
    end
end

function workspace_entries()
    items = String[]
    for (n, v) in variables()
        s = string(n)
        (startswith(s, '#') || n in (:Base, :Core, :Main, :include, :eval)) && continue
        try
            (v isa Module || v isa Function || v isa Type) && continue
            n === :docs && nameof(typeof(v)) === :MD && continue      # left by the REPL's ? mode
            typ = short(clean(string(typeof(v))), 40)
            sz = v isa AbstractArray ? join(size(v), "×") :
                 v isa Union{AbstractString, AbstractDict, Tuple, NamedTuple, AbstractSet} ? string(length(v)) :
                 v isa Number ? "1×1" : ""
            val = try
                short(strip(clean(sprint(show, v; context = (:limit => true, :compact => true, :displaysize => (8, 80))))), 90)
            catch
                "…"
            end
            push!(items, join((s, typ, sz, val), FLD))
        catch
            # one odd variable must not drop the others
        end
    end
    ctrl("WS " * join(items, SEP))
end

# ---- Makie figures (GLMakie windows; CairoMakie files when there is no OpenGL) ----

loaded(name) = (for (id, m) in Base.loaded_modules
                    id.name == name && return m
                end; nothing)
is_figure(v) = nameof(parentmodule(typeof(v))) === :Makie && nameof(typeof(v)) in (:Figure, :FigureAxisPlot)
gl_problem(msg) = occursin(r"GLFW|OpenGL|glfw|opengl|WGL|GL_VERSION"i, msg)
const NFIG = Ref(0)

const NO_GL = "GLMakie could not open a window: this PC has no OpenGL 3.3 (an old graphics driver, " *
              "Remote Desktop or a virtual machine)."

# save with CairoMakie next to the script: figure_<n>.pdf and .png
function save_fallback(fig)
    Core.eval(Main, :(import CairoMakie))
    cm = loaded("CairoMakie")
    NFIG[] += 1
    base = joinpath(pwd(), "figure_$(NFIG[])")
    Base.invokelatest(cm.activate!)
    Base.invokelatest(cm.save, base * ".pdf", fig)
    Base.invokelatest(cm.save, base * ".png", fig; px_per_unit = 2)
    println("\n", NO_GL, " Saved it with CairoMakie instead: ", base, ".pdf and .png.")
end

# a figure typed at the prompt opens in its own window (like MATLAB's figure); without OpenGL that is
# an error, after which the figure is saved to files instead
function figure_without_gl()
    (isdefined(Main, :err) && isdefined(Main, :ans)) || return
    e, fig = Main.err, Main.ans
    (!isempty(e) && gl_problem(sprint(showerror, e[1].exception))) || return
    if is_figure(fig)
        try
            save_fallback(fig)
        catch e2
            println(NO_GL, " Saving it with CairoMakie failed too: ", sprint(showerror, e2))
        end
    else
        println("\n", NO_GL, " Draw with CairoMakie instead: using CairoMakie; CairoMakie.activate!(); ",
                "save(\"fig.pdf\", fig)  (and \"fig.png\"). Typed at the prompt, a figure is saved that way for you.")
    end
end

"""Julia ▸ Close figures: close every GLMakie window."""
function close_figures()
    gl = loaded("GLMakie")
    gl === nothing && return println("No figure windows (GLMakie is not loaded).")
    Base.invokelatest(gl.closeall)
    println("Closed the figure windows.")
end

# ---- Figure ▸ Edit figure… / Export figure… in Julia Editor: the current Makie figure ----

const NOFIG = "No figure yet: draw one first (using GLMakie, then for example lines(1:10) or plot(res))."

function current_fig()
    mk = loaded("Makie")
    mk === nothing && return nothing
    Base.invokelatest(mk.current_figure)
end

fig_axes(mk, f) = [c for c in f.content if c isa mk.Axis]
fig_legends(mk, f) = [c for c in f.content if c isa mk.Legend]
txt(x) = replace(string(x), r"[\x00-\x1f]" => " ")

"""The current figure's settings for Julia Editor's Edit figure window: one FIG line."""
function fig_props()
    f = current_fig()
    f === nothing && return ctrl("FIG NONE")
    mk = loaded("Makie")
    Base.invokelatest() do
        # the limits of a figure not shown yet
        try mk.update_state_before_display!(f) catch end
        w, h = Tuple(f.scene.viewport[].widths)
        legs = fig_legends(mk, f)
        pos = isempty(legs) ? "none" : !legs[1].blockscene.visible[] ? "hidden" :
              string(legs[1].halign[], "/", legs[1].valign[])
        fields = String["$(round(Int, w))$(FLD)$(round(Int, h))$(FLD)$pos"]
        for ax in fig_axes(mk, f)
            lim = ax.finallimits[]
            (x0, y0), (dx, dy) = lim.origin, lim.widths
            fixed = ax.limits[]
            fx = fixed isa Tuple && fixed[1] !== nothing
            fy = fixed isa Tuple && length(fixed) == 2 && fixed[2] !== nothing
            lw = 0.0
            for p in ax.scene.plots
                if p isa mk.Lines && p.linewidth[] isa Number
                    lw = Float64(p.linewidth[])
                    break
                end
            end
            push!(fields, join([txt(ax.title[]), txt(ax.xlabel[]), txt(ax.ylabel[]), x0, x0 + dx, y0, y0 + dy,
                                fx, fy, ax.xgridvisible[], lw], FLD))
        end
        ctrl("FIG " * join(fields, SEP))
    end
end

# a label as typed: with $…$ in it, LaTeX
lbl(mk, s) = occursin('$', s) && isdefined(mk, :LaTeXString) ? mk.LaTeXString(s) : s

"""Apply Julia Editor's Edit figure window: size, legend place ("keep", "hidden" or "right/top"…),
and per axis (title, x and y labels, x and y limits or nothing to fit the data, grid, line width
or 0 to keep it)."""
function fig_apply(size, legend, axes)
    f = current_fig()
    f === nothing && return println(NOFIG)
    mk = loaded("Makie")
    Base.invokelatest() do
        mk.resize!(f, size...)
        for leg in fig_legends(mk, f)
            if legend == "hidden"
                leg.blockscene.visible[] = false
            elseif legend != "keep"
                leg.blockscene.visible[] = true
                h, v = split(legend, "/")
                leg.halign[], leg.valign[] = Symbol(h), Symbol(v)
            end
        end
        for (ax, a) in zip(fig_axes(mk, f), axes)
            title, xl, yl, xlim, ylim, grid, lw = a
            ax.title[], ax.xlabel[], ax.ylabel[] = lbl(mk, title), lbl(mk, xl), lbl(mk, yl)
            ax.xgridvisible[], ax.ygridvisible[] = grid, grid
            ax.limits[] = (xlim, ylim)
            mk.reset_limits!(ax)
            if lw > 0
                for p in ax.scene.plots
                    p isa mk.Lines && (p.linewidth[] = lw)
                end
            end
        end
    end
    println("Figure updated.")
end

"""Figure ▸ Export figure…: the current figure as PDF or SVG (vector) or PNG (300 dpi), with CairoMakie."""
function fig_save(path)
    f = current_fig()
    f === nothing && return println(NOFIG)
    Core.eval(Main, :(import CairoMakie))
    cm, mk, gl = loaded("CairoMakie"), loaded("Makie"), loaded("GLMakie")
    kw = endswith(lowercase(path), ".png") ? (; px_per_unit = 300 / 72) : (;)
    Base.invokelatest(mk.save, path, f; backend = cm, kw...)
    # loading CairoMakie may make it the active backend: figures keep opening in windows
    gl === nothing || Base.invokelatest(gl.activate!)
    println("Saved the figure as ", path)
end

# part of a file, with the file's line numbers in errors; include("x.jl") and @__DIR__ inside it work
# relative to the file
function run_part(j)
    path = isabspath(j.file) ? j.file : joinpath(pwd(), j.file)
    val = DOTS[] ? run_debug(DEBUGGER[].run_text, j.code, path) : task_local_storage(() -> Base.include_string(Main, j.code, j.file), :SOURCE_PATH, path)
    j.show && !REPL.ends_with_semicolon(j.code) ? val : nothing
end

# ---- the variable viewer ----

cellstr(x) = short(clean(sprint(show, x; context = (:compact => true, :limit => true))), 40)

function view_var(id, name)
    s = Symbol(name)
    vars = variables()
    k = findfirst(p -> p.first === s, vars)
    if k === nothing
        return ctrl("VIEW $id TEXT $name$(SEP)$(SEP)$name is not defined (any more)")
    end
    v = vars[k].second
    typ = short(clean(string(typeof(v))), 80)
    if v isa AbstractArray && ndims(v) <= 2 && !(v isa AbstractString)
        m = v isa AbstractVector ? reshape(v, :, 1) : v
        rs, cs = axes(m, 1), axes(m, 2)
        r, c = min(length(rs), 1000), min(length(cs), 100)
        rows = [join((cellstr(m[i, j]) for j in cs[1:c]), FLD) for i in rs[1:r]]
        cut = r < length(rs) || c < length(cs)
        ctrl("VIEW $id TABLE $name$(SEP)$typ$(SEP)$(join(size(v), "×"))$(SEP)$cut$(SEP)" * join(rows, SEP))
    else
        txt = sprint(show, MIME"text/plain"(), v; context = (:limit => true, :displaysize => (200, 160)))
        lines = first(split(txt, '\n'), 400)
        ctrl("VIEW $id TEXT $name$(SEP)$typ$(SEP)" * join((clean(l) for l in lines), SEP))
    end
end

# ---- warm-up: the packages a first script uses, loaded while the student reads or types ----

const GL_STEP = "Loading GLMakie (plots)"
const WARM_STEPS = [
    ("Loading KinetusLab", "KinetusLab", :(using KinetusLab)),
    ("Loading ControlSystemsBase", "ControlSystemsBase", :(import ControlSystemsBase)),
    (GL_STEP, "GLMakie", :(import GLMakie)),
]
# a figure that is never shown: compiles Makie's figure, axis and line code
function first_plot()
    M = Main.GLMakie
    old = M.Makie.CURRENT_FIGURE[]
    ax = M.Axis(M.Figure()[1, 1])
    M.lines!(ax, 1:3, [0.0, 1.0, 0.5])
    M.Makie.CURRENT_FIGURE[] = old      # Edit figure… and Export are for the student's figures
    nothing
end

# KinetusLab first, before the prompt; the rest (`background`) on Julia's second thread while the student
# works. A script that needs a package sooner waits for it (Julia loads a package only once).
function warmup(steps; background = false)
    steps = filter(s -> Base.find_package(s[2]) !== nothing, steps)
    plot = background && any(s -> s[2] == "GLMakie", steps)
    n = length(steps) + plot
    for (i, (label, _, ex)) in enumerate(steps)
        ctrl("PROG $i $n $label")
        try
            if background && label == GL_STEP
                # nearly all of the time is Makie, which loads on any thread; GLMakie itself opens the window
                # library, which must run on the first thread (the prompt waits about 1.5 s)
                gl = Base.identify_package("GLMakie")
                foreach(("Makie", "MeshIO", "ModernGL")) do d
                    id = Base.identify_package(gl, d)
                    id === nothing || Base.require(id)
                end
                while RUNNING[] && !PAUSED[]
                    sleep(0.05)
                end
                wait(Threads.@spawn :interactive Core.eval(Main, ex))
            else
                Core.eval(Main, ex)
            end
        catch e
            e isa InterruptException && break
            say() = (printstyled(label, " failed: "; color = :red); Base.invokelatest(showerror, stdout, e); println())
            background ? above_prompt(say) : say()
        end
    end
    if plot && isdefined(Main, :GLMakie)
        ctrl("PROG $n $n Preparing the first plot")
        try
            Base.invokelatest(first_plot)
        catch
            # only a speed-up: a failure here shows when the student plots
        end
    end
    if background
        RUNNING[] || LineEdit.refresh_line(the_repl().mistate)
        ctrl("WARM")
    end
end

# ---- beside the REPL ----

const PART = Ref{Any}(nothing)        # the part of a file the next Enter runs
const STASH = Ref("")                 # what was being typed when Julia Editor needed the prompt
const RUNNING = Ref(false)

the_repl() = Base.active_repl
main_mode() = the_repl().interface.modes[1]
typed(s) = String(take!(copy(LineEdit.buffer(s))))

# put `code` at the julia> prompt; what was typed there comes back after it has run
function put_code(code)
    s = the_repl().mistate
    isempty(STASH[]) && s.current_mode === main_mode() && (STASH[] = typed(s))
    s.current_mode === main_mode() || LineEdit.transition(s, main_mode())
    LineEdit.replace_line(LineEdit.state(s), code)
    LineEdit.refresh_line(s)
end

# text pasted into what is being typed; code copied from a REPL loses its julia> prompts and output
function paste(text)
    text = replace(rstrip(text), "\r" => "")
    if startswith(text, r"\s*julia> ")
        keep, on = String[], false
        for l in split(text, '\n')
            l = lstrip(l, ' ') |> x -> startswith(x, "julia>") ? x : l
            if startswith(l, "julia>")
                push!(keep, chopprefix(chopprefix(l, "julia>"), " "))
                on = true
            elseif on && startswith(l, "       ")
                push!(keep, l[8:end])
            else
                on = false
            end
        end
        text = join(keep, '\n')
    end
    s = the_repl().mistate
    LineEdit.edit_insert(s, text)
    LineEdit.refresh_line(s)
end

# run f, which prints, above the prompt
function above_prompt(f)
    s = the_repl().mistate
    LineEdit.clear_input_area(LineEdit.terminal(s), LineEdit.state(s))
    try
        f()
    finally
        LineEdit.refresh_line(s)
    end
end

# clc clears the window, as in MATLAB
is_clc(x) = x === :clc || (x isa Expr && x.head === :toplevel && !isempty(x.args) && x.args[end] === :clc && length(x.args) <= 2)
function transform(ast)
    j, PART[] = PART[], nothing
    j === nothing || return :($run_part($(QuoteNode(j))))
    is_clc(ast) && !isdefined(Main, :clc) && return :(print("\e[H\e[2J\e[3J"))
    return DOTS[] ? :($run_debug($(DEBUGGER[].run_code), $(QuoteNode(ast)))) : ast
end

# the last error in one line, for the status bar
function last_error()
    try
        e = Main.err[1].exception
        while e isa LoadError
            e = e.error
        end
        nameof(typeof(e)) === :InCode && (e = e.err)
        short(clean(first(split(Base.invokelatest(sprint, showerror, e), '\n'))), 160)
    catch
        ""
    end
end

# the stack trace pushes the ERROR line out of a small Command Window: say the reason again below it
function repeat_error()
    e = Main.err[1]
    length(e.backtrace) > 2 || return
    x = e.exception
    while x isa LoadError
        x = x.error
    end
    nameof(typeof(x)) === :InCode && (x = x.err)
    x isa InterruptException && return
    msg = strip(Base.invokelatest(sprint, showerror, x))
    print("\r\e[K")    # over the prompt that is already drawn
    printstyled("What went wrong: "; color = :red, bold = true)
    println(short(join(first(split(msg, '\n'), 3), '\n'), 400))
    println()
end

# say when a command typed at a prompt (julia>, help?>, shell>) starts and ends
function watch(mode)
    old = mode.on_done
    mode.on_done = function (s, buf, ok)
        ok || return Base.invokelatest(old, s, buf, ok)
        RUNNING[] = true
        ctrl("BUSY")
        r = the_repl()
        r.waserror = false
        try
            return Base.invokelatest(old, s, buf, ok)
        finally
            PART[] = nothing
            bad = r.waserror
            try
                bad && Base.invokelatest(repeat_error)
                bad && Base.invokelatest(figure_without_gl)
                Base.invokelatest(workspace_entries)
                if !isempty(STASH[])
                    LineEdit.replace_line(LineEdit.state(s, main_mode()), STASH[])
                    STASH[] = ""
                end
            catch
            end
            RUNNING[] = false
            ctrl(bad ? "IDLE err " * last_error() : "IDLE ok")
        end
    end
end

function command(cmd, f)
    if cmd == "PUT"
        code = unescape_string(f[2])
        ast = Base.parse_input_line(code)
        if ast isa Expr && ast.head === :incomplete
            # Enter would only start a new line at the prompt, and Julia Editor would wait for its end
            why = "this code is not complete: select the whole block, up to its end, and press F9 (or Ctrl+Enter for the section)"
            above_prompt(() -> (printstyled("Not run: "; color = :yellow, bold = true); println(why); println("  ", first(split(code, '\n')))))
            return ctrl("DONE $(f[1]) err " * why)
        end
        put_code(code)
        ctrl("SET $(f[1])")
    elseif cmd == "FILE"
        path = dirname(f[2]) == pwd() ? basename(f[2]) : f[2]
        # forward slashes: a Windows path in a Julia string without doubled backslashes
        put_code("include($(repr(replace(path, '\\' => '/'))))")
        ctrl("SET $(f[1])")
    elseif cmd == "PART"
        PART[] = (; show = f[2] == "1", file = String(f[3]), code = unescape_string(f[5]))
        put_code("# " * f[4])
        ctrl("SET $(f[1])")
    elseif cmd == "PASTE"
        paste(unescape_string(f[1]))
    elseif cmd == "DO"
        run() = Base.invokelatest(Base.include_string, Main, unescape_string(f[3]), "Julia Editor")
        f[2] == "1" ? above_prompt(run) : run()
        workspace_entries()
        ctrl("DONE $(f[1]) ok")
    elseif cmd == "BREAKS"
        set_dots(f[2])
        ctrl("DONE $(f[1]) ok")
    elseif cmd == "VIEW"
        try
            view_var(f[1], f[2])
        catch e
            ctrl("VIEW $(f[1]) TEXT $(f[2])$(SEP)$(SEP)could not show it: " * clean(sprint(showerror, e)))
        end
    end
end

function serve()
    while the_repl().mistate === nothing
        sleep(0.02)
    end
    ctrl("READY $(VERSION)")
    Base.invokelatest(workspace_entries)
    Threads.@spawn :default try
        Base.invokelatest(warmup, WARM_STEPS[2:end]; background = true)
    catch
        ctrl("WARM")
    end
    while true
        line = readline(LINK)
        isempty(line) && eof(LINK) && break
        cmd, rest = occursin(' ', line) ? split(line, ' '; limit = 2) : (line, "")
        f = split(rest, '\t')
        # a command typed at the prompt comes first (but the viewer and the red dots work while paused)
        while RUNNING[] && !(PAUSED[] && cmd in ("VIEW", "BREAKS"))
            sleep(0.02)
        end
        try
            Base.invokelatest(command, cmd, f)
        catch e
            PART[] = nothing
            msg = sprint(showerror, e)
            above_prompt(() -> (printstyled("ERROR: "; color = :red, bold = true); println(msg)))
            # the message also goes to the status bar: precompiling output can scroll it away (Dyad retest N8)
            ctrl("DONE $(f[1]) err " * short(clean(msg), 160))
        end
    end
end

function start()
    printstyled("Julia ", VERSION; bold = true)
    println("  ·  ] packages   ? help   ; shell   Tab completes   ↑ Ctrl+R history   Ctrl+C stops")
    warmup(WARM_STEPS[1:1])
    push!(REPL.repl_ast_transforms, transform)
    atreplinit() do repl
        repl.interface = REPL.setup_interface(repl)
        foreach(watch, filter(m -> m isa LineEdit.Prompt && m !== nothing, repl.interface.modes[1:min(3, end)]))
        @async try
            serve()
        catch e
            @error "Julia Editor's link ended: ▶ Run and the Workspace stop working until Julia ▸ Restart" exception = e
        end
    end
end

end # module

JuliaLabServer.start()
