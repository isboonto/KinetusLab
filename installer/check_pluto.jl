# Run by build_installer.ps1 with --project=<stage>/KinetusLab.jl/pluto: Pluto loads from the bundle.
# (A file, not -e: Windows PowerShell 5 strips the quotes of native arguments.)
import Pluto
println("bundle check: Pluto ", pkgversion(Pluto))
