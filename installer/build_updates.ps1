# Make the update files of KinetusLab's parts and their index, for Help > Updates... in the programs:
#   dist\updates\KinetusLab-<v>.kinetusupdate, Julia-Editor-<v>.kinetusupdate, KinetusLab.jl-<v>.kinetusupdate
#   dist\updates\updates.json   (the index: version, SHA-256 and size of each file)
# Run build_installer.ps1 first: the parts are taken from its stage (target\installer\stage), so an update
# holds exactly what the setup installs. Upload the folder to the update source (an https address or a
# shared lab folder: installer\update_source.txt), or hand out single .kinetusupdate files.
#   -Parts "KinetusLab","KinetusLab.jl"   only these (default: all three)
#   -Notes "what changed"                  shown in the Updates window
# Each program needs at least the KinetusLab.jl it was built with (it is installed first by Update all).
#   -Stage <folder> -Out <folder>          another staged install / output folder (tests)
#   -ReleaseUrl https://github.com/isboonto/KinetusLab/releases/download/v1.0.1
#                                          write each file in updates.json as that address + its name: upload
#                                          the files to that GitHub release and updates.json to the website
#                                          (docs/updates.json, the update source the setup sets)
param([string[]]$Parts = @("KinetusLab", "Julia Editor", "KinetusLab.jl"), [string]$Notes = "", [string]$Stage = "", [string]$Out = "",
      [string]$ReleaseUrl = "")
$ErrorActionPreference = "Stop"
$root = Split-Path $PSScriptRoot -Parent
Set-Location $root
$stage = if ($Stage) { $Stage } else { Join-Path $root "target\installer\stage" }
if (-not (Test-Path "$stage\kinetuslab.exe")) { throw "no stage: run installer\build_installer.ps1 first" }
$app = (Select-String -Path Cargo.toml -Pattern '^version\s*=\s*"([^"]+)"').Matches[0].Groups[1].Value
$editor = (Select-String -Path src\update.rs -Pattern 'EDITOR_VERSION: &str = "([^"]+)"').Matches[0].Groups[1].Value
$pkg = (Select-String -Path "$stage\KinetusLab.jl\Project.toml" -Pattern '^version\s*=\s*"([^"]+)"').Matches[0].Groups[1].Value
$out = if ($Out) { $Out } else { Join-Path $root "dist\updates" }
New-Item -ItemType Directory -Force $out | Out-Null
$k = "$stage\kinetuslab.exe"
$date = (Get-Date).ToString("yyyy-MM-dd")
function Make($part, $ver, $file, $req) {
    $a = @("--make-update", $part, "--from", $stage, "--version", $ver, "--out", "$out\$file", "--date", $date)
    if ($Notes) { $a += @("--notes", $Notes) }
    foreach ($r in $req) { $a += @("--requires", $r) }
    $p = Start-Process -FilePath $k -ArgumentList ($a | ForEach-Object { '"' + $_ + '"' }) -Wait -PassThru -NoNewWindow
    Remove-Item "$out\$file.log" -ErrorAction SilentlyContinue   # its message is on stderr already
    if ($p.ExitCode -ne 0) { throw "making $file failed" }
}
if ($Parts -contains "KinetusLab.jl") { Make "KinetusLab.jl" $pkg "KinetusLab.jl-$pkg.kinetusupdate" @() }
if ($Parts -contains "KinetusLab") { Make "KinetusLab" $app "KinetusLab-$app.kinetusupdate" @("KinetusLab.jl>=$pkg") }
if ($Parts -contains "Julia Editor") { Make "Julia Editor" $editor "Julia-Editor-$editor.kinetusupdate" @("KinetusLab.jl>=$pkg") }
# the index: the newest file of each part in the folder; the full setup, if it is there too
$a = @("--make-update-index", $out)
$setup = Get-ChildItem "$root\dist\KinetusLab-$app-Setup.exe" -ErrorAction SilentlyContinue
if ($setup) {
    Copy-Item $setup.FullName $out -Force
    $a += @("--setup", $setup.Name, "--setup-version", $app, "--setup-notes", "the full setup (a new Julia or MuJoCo needs it)")
}
$p = Start-Process -FilePath $k -ArgumentList ($a | ForEach-Object { '"' + $_ + '"' }) -Wait -PassThru -NoNewWindow
Remove-Item "$out\updates.log" -ErrorAction SilentlyContinue
if ($p.ExitCode -ne 0) { throw "making updates.json failed" }
if ($ReleaseUrl) {
    $j = Get-Content "$out\updates.json" -Raw | ConvertFrom-Json
    foreach ($e in $j.updates) { $e.file = $ReleaseUrl.TrimEnd('/') + "/" + $e.file }
    if ($j.setup) { $j.setup.file = $ReleaseUrl.TrimEnd('/') + "/" + $j.setup.file }
    [System.IO.File]::WriteAllText("$out\updates.json", ($j | ConvertTo-Json -Depth 6), (New-Object System.Text.UTF8Encoding $false))
}
Get-ChildItem $out | Select-Object Name, @{n = "MB"; e = { [math]::Round($_.Length / 1MB, 2) } }
