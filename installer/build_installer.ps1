# Build the KinetusLab Windows installer: dist\KinetusLab-<version>-Setup.exe
# Needs: Rust (cargo), Visual Studio Build Tools (for the VC++ runtime DLLs) and Inno Setup 6
# (winget install JRSoftware.InnoSetup). For Julia (the PID page, the Julia IDE and its Pluto mode) it
# also bundles this machine's Julia and ..\KinetusLab.jl with its examples and pluto environments
# (Pkg.instantiate'd); -NoJulia leaves them out.
#   -ReuseStage   only compile the setup again from target\installer\stage (no cargo, no staging)
#   -Test         a test setup (dist\KinetusLab-Test-…): its own AppId, name and folder and no file
#                 associations, so it installs beside the real KinetusLab; fast compression
# Run over an install, the setup replaces only the parts that changed (KinetusLab, Julia Editor,
# KinetusLab.jl, Julia): it compares their versions and the Julia environments' Manifest.toml.
param([switch]$NoJulia, [switch]$ReuseStage, [switch]$Test)
$ErrorActionPreference = "Stop"
$root = Split-Path $PSScriptRoot -Parent
Set-Location $root

# version from Cargo.toml
$version = (Select-String -Path Cargo.toml -Pattern '^version\s*=\s*"([^"]+)"').Matches[0].Groups[1].Value
$mjver = (Select-String -Path build.rs -Pattern 'const MUJOCO: &str = "([^"]+)"').Matches[0].Groups[1].Value
$mj = Join-Path $root "third_party\$mjver"
Write-Host "KinetusLab $version with $mjver"
$stage = Join-Path $root "target\installer\stage"
if (-not $ReuseStage) {

cargo build --release
if ($LASTEXITCODE -ne 0) { throw "cargo build failed" }

# --- stage the files to install ---
$stage = Join-Path $root "target\installer\stage"
if (Test-Path $stage) { Remove-Item -Recurse -Force $stage }
New-Item -ItemType Directory -Force "$stage\licenses" | Out-Null
Copy-Item target\release\kinetuslab.exe, target\release\julia_editor.exe, assets\icon.ico, assets\icons\julia_editor.ico $stage   # the app, Julia Editor and their icons
Copy-Item "$mj\bin\mujoco.dll", "$mj\bin\simulate.exe" $stage          # simulate = "Open in MuJoCo viewer"
Copy-Item -Recurse "$mj\bin\mujoco_plugin" $stage                       # plugins used by simulate.exe
Copy-Item "$mj\LICENSE" "$stage\licenses\MuJoCo-LICENSE.txt"
Copy-Item "$mj\THIRD_PARTY_NOTICES.txt" "$stage\licenses\MuJoCo-THIRD_PARTY_NOTICES.txt"
Copy-Item README.md "$stage\README.md"
# KinetusLab's own licences (code: MIT; teaching material: CC BY 4.0) and the Rust libraries' notices
Copy-Item LICENSE "$stage\LICENSE.txt"
Copy-Item LICENSE "$stage\licenses\KinetusLab-LICENSE.txt"
Copy-Item LICENSE-docs.md "$stage\licenses\KinetusLab-teaching-material-LICENSE.md"
python "$PSScriptRoot\rust_notices.py" "$stage\licenses\Rust-libraries-NOTICES.txt"
if ($LASTEXITCODE -ne 0) { throw "writing the Rust libraries' notices failed" }

# VC++ runtime, deployed app-locally (mujoco.dll needs MSVCP140 etc.; lab PCs may lack the redistributable)
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
$crt = Get-ChildItem "$vs\VC\Redist\MSVC\*\x64\Microsoft.VC*.CRT" | Sort-Object FullName | Select-Object -Last 1
if (-not $crt) { throw "VC++ redistributable folder not found under $vs" }
foreach ($d in "msvcp140.dll", "msvcp140_atomic_wait.dll", "vcruntime140.dll", "vcruntime140_1.dll") {
    Copy-Item (Join-Path $crt.FullName $d) $stage
}

# --- Julia + KinetusLab.jl for the PID page and the Julia IDE (copied from this machine, nothing downloaded) ---
if (-not $NoJulia) {
    $julia = (Get-Command julia -ErrorAction Stop).Source
    $pkg = Join-Path (Split-Path $root -Parent) "KinetusLab.jl"
    if (-not (Test-Path "$pkg\examples\Manifest.toml")) { throw "$pkg\examples is not instantiated" }
    if (-not (Test-Path "$pkg\pluto\Manifest.toml")) { throw "$pkg\pluto (Pluto.jl for the IDE's notebook mode) is not instantiated" }
    & $julia --startup-file=no "--project=$pkg\examples" "$PSScriptRoot\bundle_julia.jl" $stage $pkg
    if ($LASTEXITCODE -ne 0) { throw "bundling Julia failed" }
    Remove-Item -Recurse -Force "$stage\julia\share\doc" -ErrorAction SilentlyContinue   # HTML manual
    Copy-Item "$stage\julia\LICENSE.md" "$stage\licenses\Julia-LICENSE.md"
    Copy-Item "$PSScriptRoot\precompile_julia.cmd" $stage
    # check the bundle works on its own (no ~/.julia), then drop the caches: they are tied to this
    # folder, so the installer precompiles again in the install location (precompile_julia.cmd)
    $env:MUJOCO_LIB = "$stage\mujoco.dll"
    $env:JULIA_DEPOT_PATH = "$stage\julia\depot"
    & "$stage\julia\bin\julia.exe" --startup-file=no "--project=$stage\KinetusLab.jl\examples" "$PSScriptRoot\check_bundle.jl"
    $ok = $LASTEXITCODE
    if ($ok -eq 0) {
        & "$stage\julia\bin\julia.exe" --startup-file=no "--project=$stage\KinetusLab.jl\pluto" "$PSScriptRoot\check_pluto.jl"
        $ok = $LASTEXITCODE
    }
    Remove-Item Env:JULIA_DEPOT_PATH, Env:MUJOCO_LIB
    if ($ok -ne 0) { throw "the bundled Julia does not work" }
    # how many packages the installer will compile (its progress bar): two lines, the number and compiled\vX.Y
    $cv = Get-ChildItem -Directory "$stage\julia\depot\compiled" | Select-Object -First 1
    if ($cv) {
        $n = (Get-ChildItem -Directory $cv.FullName).Count
        Set-Content -Encoding ascii "$stage\julia\precompile_total.txt" "$n", $cv.Name
        Write-Host "packages to precompile at install: $n ($($cv.Name))"
    }
    foreach ($d in "compiled", "logs", "scratchspaces") { Remove-Item -Recurse -Force "$stage\julia\depot\$d" -ErrorAction SilentlyContinue }
    $mb = [math]::Round(((Get-ChildItem -Recurse -File "$stage\julia", "$stage\KinetusLab.jl" | Measure-Object Length -Sum).Sum / 1MB))
    Write-Host "Julia bundle: $mb MB"
}

}   # -ReuseStage
if (-not (Test-Path "$stage\kinetuslab.exe")) { throw "no stage: run without -ReuseStage first" }

# --- the parts' versions (Help > Updates...; each part is updated on its own: src/update.rs) ---
$editorVer = (Select-String -Path src\update.rs -Pattern 'EDITOR_VERSION: &str = "([^"]+)"').Matches[0].Groups[1].Value
$parts = [ordered]@{ "KinetusLab" = $version; "Julia Editor" = $editorVer }
# the update source students' copies check (an https address or a lab folder with updates.json): installer\update_source.txt
$src = ""
if (Test-Path "$PSScriptRoot\update_source.txt") { $src = (Get-Content "$PSScriptRoot\update_source.txt" -Raw).Trim() }
# the setup writes versions.json itself (the parts it replaced get their new versions)
Remove-Item "$stage\versions.json" -ErrorAction SilentlyContinue
$pkgVer = (Select-String -Path "$stage\KinetusLab.jl\Project.toml" -Pattern '^version\s*=\s*"([^"]+)"').Matches[0].Groups[1].Value
$hash = { param($f) if (Test-Path $f) { (Get-FileHash -Algorithm SHA256 $f).Hash.ToLower() } else { "" } }
$exHash = & $hash "$stage\KinetusLab.jl\examples\Manifest.toml"
$plHash = & $hash "$stage\KinetusLab.jl\pluto\Manifest.toml"
Write-Host "parts: KinetusLab $version, Julia Editor $editorVer, KinetusLab.jl $pkgVer; update source: $(if ($src) { $src } else { '(none)' })"

# --- compile the installer ---
$iscc = @("$env:LOCALAPPDATA\Programs\Inno Setup 6\ISCC.exe", "${env:ProgramFiles(x86)}\Inno Setup 6\ISCC.exe",
          "$env:ProgramFiles\Inno Setup 6\ISCC.exe") | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $iscc) { throw "Inno Setup 6 not found (winget install JRSoftware.InnoSetup)" }
$dist = Join-Path $root "dist"
# the bundled Julia's version: the installer notes a change of minor version on its Ready page, and
# the next update reads it back from julia_version.txt
$jver = ""
if (Test-Path "$stage\julia\bin\julia.exe") {
    $jver = ((& "$stage\julia\bin\julia.exe" --version) -replace '^julia version\s*', '').Trim()
    Set-Content -Encoding ascii "$stage\julia\julia_version.txt" $jver
    Write-Host "bundled Julia $jver"
}
if (-not $jver -and (Test-Path "$stage\julia\julia_version.txt")) { $jver = (Get-Content "$stage\julia\julia_version.txt" -Raw).Trim() }
$defs = @("/DAppVersion=$version", "/DStage=$stage", "/DOutDir=$dist", "/DJuliaVersion=$jver", "/DEditorVersion=$editorVer",
          "/DPkgVersion=$pkgVer", "/DExamplesHash=$exHash", "/DPlutoHash=$plHash", "/DUpdateSource=$src")
if ($Test) { $defs += @("/DTestBuild=1", "/DFastCompress=1") }
& $iscc /Q @defs installer\kinetuslab.iss
if ($LASTEXITCODE -ne 0) { throw "ISCC failed" }
Get-ChildItem "$dist\KinetusLab-*$version*-Setup.exe" | Sort-Object LastWriteTime | Select-Object -Last 1 FullName, @{n = "MB"; e = { [math]::Round($_.Length / 1MB, 1) } }
