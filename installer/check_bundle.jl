# Run by build_installer.ps1 with the bundled Julia and only the bundled depot: the bundle must work
# without the build machine's ~/.julia.
using KinetusLab, ControlSystemsBase, LinearAlgebra
@assert !any(d -> startswith(d, joinpath(homedir(), ".julia")), DEPOT_PATH) "the user's depot leaked in: $DEPOT_PATH"
p = Plant(joinpath(pkgdir(KinetusLab), "models", "furuta.xml"); outputs = :state)
K = lqr(ss(linearize(p)), I(4), I(1))
println("bundle check: MuJoCo ", mujoco_version(), ", Furuta LQR K = ", round.(K, digits = 3))

# Makie (D1, D5): GLMakie draws windows, CairoMakie vector PDF/SVG; both through KinetusLab's extensions,
# in LaTeX (Computer Modern) fonts
using GLMakie, CairoMakie
s = tf("s")
fig = bodeplot(1 / (s^2 + 2s + 20))
out = mktempdir()
GLMakie.activate!()
save(joinpath(out, "bode.png"), fig)
CairoMakie.activate!()
save(joinpath(out, "bode.pdf"), fig)
@assert isfile(joinpath(out, "bode.png")) && filesize(joinpath(out, "bode.png")) > 10_000
@assert occursin("NewCM", String(read(joinpath(out, "bode.pdf")))) "the PDF does not use the Computer Modern fonts"
println("bundle check: GLMakie ", pkgversion(GLMakie), " saved a PNG, CairoMakie ", pkgversion(CairoMakie),
        " a PDF in New Computer Modern")

# the debugger of Julia Editor (assets/julia_ide_debug.jl)
import JuliaInterpreter
@assert JuliaInterpreter.@interpret(sqrt(4.0)) == 2.0
println("bundle check: JuliaInterpreter ", pkgversion(JuliaInterpreter))
