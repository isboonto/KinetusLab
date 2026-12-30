# Julia Editor's debugger: breakpoints (the red dots), stepping, and a debug> prompt that sees the paused
# function's variables. Loaded by julia_ide_server.jl the first time a breakpoint is set.
#
# JuliaInterpreter runs the student's code statement by statement. Everything else (MuJoCo, Makie, Base …)
# runs compiled at full speed, unless it is handed something of the student's: simulate(plant, controller)
# is interpreted so that a breakpoint inside `controller` stops.

module JuliaEditorDebugger

import JuliaInterpreter as JI
import REPL
using REPL: LineEdit
using ..JuliaLabServer: JuliaLabServer, ctrl, clean, short

struct Student <: JI.Interpreter end
const INTERP = Student()

"stop at the next function of the student's that is entered (Step in)"
const ARMED = Ref(false)
"the frame the debug> prompt is in"
const FRAME = Ref{Any}(nothing)

# ---- what is the student's ----

const OURS = IdDict{Any,Bool}()
in_main(m::Module) = (r = Base.moduleroot(m); r === Main && m !== JuliaLabServer && parentmodule(m) !== JuliaLabServer)

# a function, closure or struct defined in Main, or a type made with one (a NamedTuple of keyword
# arguments, a Broadcasted, a Vector of them …)
function ours(T)
    get!(OURS, T) do
        T isa DataType || return T isa UnionAll ? ours(Base.unwrap_unionall(T)) : false
        in_main(parentmodule(T)) && return true
        any(p -> p isa Type && ours(p), T.parameters)
    end
end
ours_value(@nospecialize(x)) = x isa Type ? ours(x) : ours(typeof(x))

function JI.evaluate_call!(interp::Student, frame::JI.Frame, fargs::Vector{Any}, enter_generated::Bool)
    f = fargs[1]
    if f isa Base.IncludeInto && length(fargs) == 2 && f.m === Main
        # a file the script includes: its red dots work too
        here = String(JI.whereis(frame)[1])
        return run_file(joinpath(isabspath(here) ? dirname(here) : pwd(), fargs[2]))
    end
    special = f === JI.eval_in_frame || JI.is_at_eval_hook(f) || f === Base.rethrow ||
              f === Base.current_exceptions || f === Core.invoke
    special || any(ours_value, fargs) || return JI.native_call(fargs, frame)
    return @invoke JI.evaluate_call!(interp::JI.Interpreter, frame::JI.Frame, fargs::Vector{Any}, enter_generated::Bool)
end

function JI.finish_and_return!(interp::Student, frame::JI.Frame, istoplevel::Bool = false)
    if ARMED[] && shown(frame)
        ARMED[] = false
        return JI.BreakpointRef(frame.framecode, 0)
    end
    return @invoke JI.finish_and_return!(interp::JI.Interpreter, frame::JI.Frame, istoplevel::Bool)
end

student_frame(fr) = in_main(JI.moduleof(fr))

# Julia splits g(a; k = 2) into a method that fills in k and one with the body, "#g#1": only the body is shown
function wrapper(fr)
    m = fr.framecode.scope
    m isa Method || return false
    m.name === :kwcall && return true
    # (in the latest world: the script may have defined g a moment ago)
    return get!(() -> Base.invokelatest(has_body, m), WRAPPERS, m)
end
function has_body(m)
    # the method with the body has a name of its own, "#g#1"
    body = Regex("^#\\Q$(m.name)\\E#\\d+\$")
    any(n -> occursin(body, string(n)) && any(b -> b.line == m.line && b.file === m.file, methods(getfield(m.module, n))),
        filter(n -> startswith(string(n), '#') && isdefined(m.module, n), names(m.module; all = true)))
end
const WRAPPERS = IdDict{Method,Bool}()
shown(fr) = student_frame(fr) && !wrapper(fr)

# "#g#1" => "g"; an anonymous function has no name
function plain_name(n)
    m = match(r"^#([^#\d][^#]*)#", n)
    return m === nothing ? (startswith(n, '#') ? "a function" : n) : String(m[1])
end

# a definition runs nothing of its own: stepping passes over it
definition(ex) = ex isa Expr && (ex.head in (:function, :macro, :struct, :abstract, :using, :import, :export, :module) ||
    (ex.head === :(=) && Meta.isexpr(ex.args[1], (:call, :where))) ||
    (ex.head === :block && all(a -> a isa LineNumberNode || definition(a), ex.args)) ||
    (ex.head === :macrocall && ex.args[1] isa GlobalRef && ex.args[1].name === Symbol("@doc")))

# ---- errors ----

"an error in the student's code, with the student's own lines only"
struct InCode <: Exception
    err::Any
    where::Vector{String}
end
function Base.showerror(io::IO, e::InCode)
    showerror(io, e.err)
    isempty(e.where) || print(io, "\nStacktrace:")
    for (i, w) in enumerate(e.where)
        print(io, "\n [", i, "] ", w)
    end
end
Base.showerror(io::IO, e::InCode, bt; backtrace = true) = showerror(io, e)

struct Quit <: Exception end
Base.showerror(io::IO, ::Quit) = print(io, "Debugging stopped.")
Base.showerror(io::IO, e::Quit, bt; backtrace = true) = showerror(io, e)

# ---- where it is paused ----

function place(fr)
    file, line = JI.whereis(fr)
    scope = fr.framecode.scope
    return String(file), Int(line), scope isa Method ? plain_name(string(scope.name)) : ""
end
function stack(fr)
    out = String[]
    while fr !== nothing
        if shown(fr)
            file, line, name = place(fr)
            push!(out, string(isempty(name) ? "script" : name, " @ ", file, ":", line))
        end
        fr = fr.caller
    end
    return unique(out)
end

function source_line(file, line)
    try
        for (i, l) in enumerate(eachline(file))
            i == line && return strip(l)
        end
    catch
    end
    return ""
end

"the variables of the paused function, as name => value"
function variables(fr = FRAME[])
    fr === nothing && return Pair{Symbol,Any}[]
    [v.name => (v.value isa Core.Box ? v.value.contents : v.value) for v in JI.locals(fr)
     if !startswith(string(v.name), r"[#@]") && v.name !== Symbol("") && !(v.value isa Core.Box && !isdefined(v.value, :contents))]
end

# ---- the debug> prompt ----

const ACTION = Ref(:none)
# what the buttons of Julia Editor send (F10, F11, Shift+F11, F5, Shift+F5), and MATLAB's words
const KEYS = ["\e[21~" => :n, "\e[23~" => :s, "\e[23;2~" => :finish, "\e[15~" => :c, "\e[15;2~" => :quit,
              # Windows: a key that arrives before the prompt has the console (a button pressed just after a
              # stop) comes through libuv, which spells Shift+F11, F5 and Shift+F5 in another way
              "\e[23\$" => :finish, "\e[[E" => :c, "\e[28~" => :quit]
const WORDS = Dict("dbstep" => :n, "dbstep in" => :s, "dbstep out" => :finish, "dbcont" => :c, "dbquit" => :quit)

# several statements (F9 on a selection) go as one block: some versions of eval_code run only the last one
statements(ex) = Meta.isexpr(ex, :toplevel) ? Any[s for a in ex.args for s in statements(a)] : Any[ex]
function evaluate(fr, text)
    ex = Base.parse_input_line(text)
    Meta.isexpr(ex, :toplevel) || return ex === nothing ? nothing : JI.eval_code(fr, text)
    JI.eval_code(fr, Expr(:block, statements(ex)...))
end

function ask(fr)
    repl = Base.active_repl
    term = repl.t
    ACTION[] = :none
    p = LineEdit.Prompt("debug> "; prompt_prefix = repl.options.hascolor ? Base.text_colors[:yellow] : "",
                        prompt_suffix = Base.text_colors[:normal], complete = REPL.REPLCompletionProvider(),
                        on_enter = REPL.return_callback)
    hist = REPL.REPLHistoryProvider(Dict{Symbol,LineEdit.Prompt}(:debug => p))
    p.hist = hist
    REPL.history_reset_state(hist)
    p.on_done = (s, buf, ok) -> begin
        ok || return LineEdit.transition(s, :abort)
        text = strip(String(take!(buf)))
        if ACTION[] === :none
            ACTION[] = get(WORDS, replace(text, r"\s+" => " "), :none)
        end
        ACTION[] === :none || return LineEdit.transition(s, :abort)
        LineEdit.reset_state(s)
        isempty(text) && return
        text == "dbstack" && return foreach(println, stack(fr))
        try
            val = Base.invokelatest(evaluate, fr, String(text))
            val === nothing || REPL.ends_with_semicolon(text) || Base.invokelatest(display, val)
        catch e
            printstyled("ERROR: "; color = :red, bold = true)
            Base.invokelatest(showerror, stdout, e)
            println()
        end
        println()
        Base.invokelatest(JuliaLabServer.workspace_entries)
    end
    keys = Dict{Any,Any}(k => ((s, o...) -> (ACTION[] = a; LineEdit.edit_clear(s); :done)) for (k, a) in KEYS)
    p.keymap_dict = LineEdit.keymap(Dict{Any,Any}[keys, LineEdit.history_keymap, LineEdit.default_keymap, LineEdit.escape_defaults])
    REPL.run_interface(term, LineEdit.ModalInterface([p]))
    return ACTION[] === :none ? :quit : ACTION[]
end

"Paused in `fr`: tell the editor, show the line, and wait for a step."
function pause(fr)
    WARMING[] && return :s
    file, line, name = place(fr)
    FRAME[] = fr
    ctrl("PAUSE $line\t$file")
    Base.invokelatest(JuliaLabServer.workspace_entries)
    printstyled("Paused"; color = :yellow, bold = true)
    println(isempty(name) ? "" : " in " * name, " at ", basename(file), ":", line, "   ", source_line(file, line))
    JuliaLabServer.PAUSED[] = true
    try
        return ask(fr)
    finally
        JuliaLabServer.PAUSED[] = false
        FRAME[] = nothing
        ctrl("RESUME")
    end
end

# ---- running ----

# the first pause compiles the interpreter (several seconds): done beforehand on the second thread
const WARMING = Ref(false)
const LOCK = ReentrantLock()
function warm()
    @lock LOCK begin
        WARMING[] = true
        try
            m = Module(:Warm)
            Core.eval(m, :(using Base))
            code = "function f(a; k = 2)\n b = a * k\n c = [b, sqrt(b)]\n for i in 1:2\n  b += c[i]\n end\n b\nend\n" *
                   "x = f(2.0)\ny = map(v -> v^2, [1, 2])\nprintln(devnull, x)\n"
            for (mod, e) in JI.ExprSplitter(m, Meta.parseall(code; filename = "warm.jl"))
                run_statement(mod, e, :n)
            end
            fr = JI.enter_call(sqrt, 2.0)
            variables(fr)
            evaluate(fr, "1 + 1")
        catch
            # only a speed-up
        finally
            WARMING[] = false
            ARMED[] = false
        end
    end
end

"""Run one top-level statement. `cmd`: :c to the next red dot, :n pause at its first line.
Gives its value and how to go on with the next statement."""
function run_statement(mod, ex, cmd)
    root = fr = JI.Frame(mod, ex)
    if (cmd === :n && !definition(ex)) || JI.shouldbreak(fr, fr.pc)
        cmd = pause(fr)
    end
    while true
        cmd === :quit && throw(Quit())
        was, top = place(fr), fr.framecode.is_toplevel_surface
        ARMED[] = cmd === :s
        ret = JI.debug_command(INTERP, fr, cmd === :s ? :n : cmd, true)
        # in library code that called the student's: go on until it is the student's again
        while ret !== nothing && !(ret[2] isa JI.BreakpointRef && ret[2].err !== nothing) && !shown(ret[1])
            ARMED[] = cmd !== :c
            ret = JI.debug_command(INTERP, ret[1], :finish, true)
        end
        ARMED[] = false
        ret === nothing && return JI.get_return(INTERP, root), cmd === :c ? :c : :n
        fr, pc = ret
        if pc isa JI.BreakpointRef && pc.err !== nothing
            pc.err isa Union{InterruptException,Quit,InCode} && throw(pc.err)
            throw(InCode(pc.err, stack(fr)))
        end
        # the same line again (a line is several steps inside Julia), or the function's own first line: go on
        red = pc isa JI.BreakpointRef && pc.stmtidx > 0
        m = fr.framecode.scope
        head = m isa Method && place(fr)[2] == m.line && place(fr) != was &&
               any(>(m.line), JI.linenumber(fr, i) for i in 1:length(fr.framecode.src.code))
        if (place(fr) == was && (top || !red)) || (head && !red)
            cmd === :s && head && (cmd = :n)
            cmd === :finish && (cmd = :n)
            continue
        end
        cmd = pause(fr)
    end
end

run_code(ex, cmd = :c) = @lock LOCK run_unlocked(ex, cmd)
function run_unlocked(ex, cmd)
    val = nothing
    old = JI.break_on_error[]
    JI.break_on_error[] = true
    try
        for (mod, e) in JI.ExprSplitter(Main, ex)
            val, cmd = run_statement(mod, e, cmd)
        end
    finally
        JI.break_on_error[] = old
        ARMED[] = false
    end
    return val
end

"Code of a file (a whole file, or a section after empty lines), with the file's line numbers."
function run_text(code, path)
    ex = Meta.parseall(code; filename = path)
    return task_local_storage(:SOURCE_PATH, path) do
        # a syntax error: as Julia reports it
        any(a -> Meta.isexpr(a, (:error, :incomplete)), ex.args) ? Base.include_string(Main, code, path) : run_code(ex)
    end
end
run_file(path) = run_text(read(path, String), path)

"The red dots: file => lines."
function set_breakpoints(list)
    JI.remove()
    for (file, lines) in list, l in lines
        JI.breakpoint(file, l)
    end
end

end # module
