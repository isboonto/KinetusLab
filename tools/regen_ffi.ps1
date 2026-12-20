# Regenerate src/ffi.rs and tests/ffi_layout.rs for the MuJoCo version in third_party/.
# Needs: the `mujoco` Python package of the SAME version (pip install mujoco==X.Y.Z) and
# Visual Studio Build Tools (cl.exe) to measure the real C struct layout.
$ErrorActionPreference = "Stop"
$root = Split-Path $PSScriptRoot -Parent
Set-Location $root

python tools/gen_ffi.py gen
if ($LASTEXITCODE -ne 0) { exit 1 }

$ver = (python -c "import mujoco; print(mujoco.__version__)").Trim()
$inc = Join-Path $root "third_party\mujoco-$ver\include"
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
$vcvars = Join-Path $vs "VC\Auxiliary\Build\vcvars64.bat"
$out = Join-Path $env:TEMP "mujoco_lab_layout"
New-Item -ItemType Directory -Force $out | Out-Null

cmd /c "call `"$vcvars`" >nul && cl /nologo /TP /std:c++17 /EHsc /I`"$inc`" /Fe`"$out\layout_check.exe`" /Fo`"$out\\`" tools\layout_check.c"
if ($LASTEXITCODE -ne 0) { exit 1 }
& "$out\layout_check.exe" | Set-Content -Encoding ascii "$out\layout.txt"

python tools/gen_ffi.py layout "$out\layout.txt"
