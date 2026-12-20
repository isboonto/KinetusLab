@echo off
rem Run once by the installer: precompile the bundled Julia packages for this install location,
rem so the PID page, the Julia IDE (with its Makie figures) and its Pluto mode start quickly. Safe to run again (e.g. after moving the folder).
set "APP=%~dp0"
set "JULIA_DEPOT_PATH=%APP%julia\depot"
set "MUJOCO_LIB=%APP%mujoco.dll"
"%APP%julia\bin\julia.exe" --startup-file=no "--project=%APP%KinetusLab.jl\examples" -e "using KinetusLab, ControlSystemsBase, GLMakie, CairoMakie, JuliaInterpreter; println(\"KinetusLab.jl and Makie ready\")"
"%APP%julia\bin\julia.exe" --startup-file=no "--project=%APP%KinetusLab.jl\pluto" -e "import Pluto; println(\"Pluto ready\")"
rem tells the installer it has finished (it shows the progress meanwhile)
rem (redirect first: "echo 0> file" would redirect handle 0 and write nothing)
> "%APP%julia\precompile_done.txt" echo %ERRORLEVEL%
