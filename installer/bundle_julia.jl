# Stage Julia, KinetusLab.jl and a minimal package depot for the installer (nothing is downloaded:
# everything is copied from this machine's Julia installation and depot).
#
#   julia --startup-file=no --project=<KinetusLab.jl/examples> installer/bundle_julia.jl <stage> <KinetusLab.jl>
#
# Result:
#   <stage>/julia/            the Julia installation running this script (bin, lib, share, …)
#   <stage>/julia/depot/      packages, artifacts and compile caches of the examples and pluto environments
#   <stage>/KinetusLab.jl/     the package (src, ext, models, examples with its Manifest, pluto: the
#                             environment of the Julia IDE's Pluto notebook mode)
#
# After this script, build_installer.ps1 precompiles everything into <stage>/julia/depot by running the
# bundled Julia on the bundled depot, so the installed app starts quickly.
# The app runs the bundled Julia with JULIA_DEPOT_PATH = "<user depot>;<stage>/julia/depot", so
# anything Julia must (re)compile goes to the user's writable folder.

using Pkg, TOML

stage, pkgdir = abspath.(ARGS[1:2])
juliadir = normpath(joinpath(Sys.BINDIR, ".."))
depot_src = first(DEPOT_PATH)
depot = joinpath(stage, "julia", "depot")
ver = "v$(VERSION.major).$(VERSION.minor)"

function copytree(src, dst)
    isdir(dst) && return
    mkpath(dirname(dst))
    cp(src, dst; follow_symlinks = true)
end

# A package: like copytree, but without its `docs` folder (not used at run time) and skipping links
# Windows cannot follow (some packages link docs/src/NEWS.md -> ../../NEWS.md, which fails to open).
function copypkg(src, dst)
    isdir(dst) && return
    skipped = String[]
    function walk(s, d)
        mkpath(d)
        for name in readdir(s)
            a, b = joinpath(s, name), joinpath(d, name)
            if isdir(a)
                (s == src && name == "docs") || walk(a, b)
            else
                try
                    cp(a, b; follow_symlinks = true)
                catch
                    push!(skipped, relpath(a, src))
                end
            end
        end
    end
    walk(src, dst)
    isempty(skipped) || println("  ", basename(dirname(src)), ": skipped ", join(skipped, ", "))
end

println("Julia $(VERSION) from $juliadir")
copytree(juliadir, joinpath(stage, "julia"))

# --- the package itself (no test Manifest, no tools) ---
dst = joinpath(stage, "KinetusLab.jl")
mkpath(dst)
for f in ("Project.toml", "README.md", "LICENSE", "LICENSE-docs.md")
    cp(joinpath(pkgdir, f), joinpath(dst, f); force = true)
end
for d in ("src", "ext", "models", "test", "compat")   # compat/MuJoCoLab: the old package name, re-exporting KinetusLab
    copytree(joinpath(pkgdir, d), joinpath(dst, d))
end
mkpath(joinpath(dst, "examples"))
for f in readdir(joinpath(pkgdir, "examples"))
    (endswith(f, ".jl") || endswith(f, ".toml")) && !startswith(f, "_") &&
        cp(joinpath(pkgdir, "examples", f), joinpath(dst, "examples", f); force = true)
end

# the manual (Help ▸ KinetusLab.jl manual): built by docs/make.jl, not here
mkpath(joinpath(dst, "docs"))
for f in ("KinetusLab.jl-manual.html", "KinetusLab.jl-manual.pdf")
    src_ = joinpath(pkgdir, "docs", f)
    isfile(src_) ? cp(src_, joinpath(dst, "docs", f); force = true) :
        @warn "$f is missing: build it with `julia --project=examples docs/make.jl` in $pkgdir"
end

# the Pluto environment of the Julia IDE (Pluto runs from it; notebooks activate the examples environment)
mkpath(joinpath(dst, "pluto"))
for f in ("Project.toml", "Manifest.toml")
    cp(joinpath(pkgdir, "pluto", f), joinpath(dst, "pluto", f); force = true)
end

# --- packages of the examples and pluto environments ---
pkgs = String[]
nbytes = Ref(0)
for env in ("examples", "pluto"), (name, entries) in TOML.parsefile(joinpath(pkgdir, env, "Manifest.toml"))["deps"], e in entries
    haskey(e, "git-tree-sha1") || continue          # stdlibs and path (dev) packages
    uuid = Base.UUID(e["uuid"])
    slug = Base.version_slug(uuid, Base.SHA1(e["git-tree-sha1"]))
    src = joinpath(depot_src, "packages", name, slug)
    isdir(src) || error("$name is not installed at $src")
    copypkg(src, joinpath(depot, "packages", name, slug))
    name in pkgs || push!(pkgs, name)
    # artifacts (binary libraries of the _jll packages)
    af = joinpath(src, "Artifacts.toml")
    if isfile(af)
        for (_, a) in TOML.parsefile(af), entry in (a isa Vector ? a : [a])
            h = get(entry, "git-tree-sha1", nothing)
            h === nothing && continue
            asrc = joinpath(depot_src, "artifacts", h)
            isdir(asrc) && copytree(asrc, joinpath(depot, "artifacts", h))
        end
    end
end
println("bundled $(length(pkgs)) packages: ", join(sort(pkgs), ", "))
