# Setup and updates

[← KinetusLab](../../README.md) · [The app](app.md) · [Model files](model-files.md) · [Julia](julia.md) · [Development](development.md)

How the setup and the update files are built, and what they do on a computer. To install KinetusLab, see the [website](https://isboonto.github.io/KinetusLab/).

## The setup

```powershell
powershell -ExecutionPolicy Bypass -File installer\build_installer.ps1
```

This builds `dist\KinetusLab-<version>-Setup.exe` with Inno Setup 6 (`winget install JRSoftware.InnoSetup`).
The installer bundles Julia, KinetusLab.jl and Pluto.jl for Julia Editor, which makes it
large (see [Julia](julia.md)). Add `-NoJulia` for the small installer without them (about 7 MB). The setup:

* installs *just for me* by default with no admin rights (`%LOCALAPPDATA%\Programs\KinetusLab`). An admin can pick *all users* (`Program Files`);
* includes the app, Julia Editor (`julia_editor.exe`), `mujoco.dll`, MuJoCo's `simulate.exe` viewer, and the VC++ runtime DLLs, so nothing else needs installing (Windows 10/11 x64);
* also includes Julia, KinetusLab.jl with the packages it uses (ControlSystemsBase and its dependencies) and Pluto.jl. It compiles them once at the end of the installation (the *Preparing Julia* page shows "Compiled 87 of 262 packages - 3 min 05 s", the last package and a progress bar; about 14 minutes on the build PC), so Julia starts in a few seconds. An update
installed over an earlier one keeps the compiled packages: Julia compiles again only the packages that changed, and the
page says *Checking the compiled packages* (about 10 s when nothing changed). An update first removes the earlier
Julia program files (not the compiled packages), so the two versions never mix; when it moves Julia to a new minor
version (1.13 → 1.14) the *Ready to install* page says so, and the old compiled packages, which the new Julia cannot
use, are removed and compiled again (about 15 minutes). Patch updates (1.13.4 → 1.13.5) are not noted. Meanwhile the page plays the app's
pendulum swinging on its cart (and the bar moves on an update), so it is plain the installer is working;
* adds Start-menu shortcuts for KinetusLab and Julia Editor (optional desktop icons) and an uninstaller under Settings → Apps.

**The setup replaces only what changed.** Run over an existing install, the setup compares four parts with what is
installed: KinetusLab (the app, MuJoCo, the viewer), Julia Editor, KinetusLab.jl (the package, its examples and manual)
and Julia with its package environments (compared by Julia's version and the SHA-256 of the examples' and Pluto's
`Manifest.toml`). A *Parts to update* page lists them ("Julia Editor 0.11.0 -> 0.11.1", "KinetusLab 0.11.0 (up to
date)") with only the changed parts ticked; ticking an up-to-date part reinstalls it (a repair). The *Ready* page
lists the parts it replaces. Julia is compiled again only when Julia or KinetusLab.jl is replaced, so an update of
KinetusLab or Julia Editor alone takes seconds. A silent setup (`/VERYSILENT`) takes the ticked parts; `/PARTS=all`
replaces everything. A new install, or an install from before 0.11 (no `versions.json`), gets every part. The setup
writes `versions.json` (each part's version as installed). `build_installer.ps1 -ReuseStage` compiles the setup again
from the last stage; `-Test` makes a test setup (`KinetusLab Test`: its own AppId, folder and Start-menu name, no file
associations, fast compression) that installs beside a real KinetusLab for trying an update.

**Updating one part (Help ▸ Updates…).** KinetusLab, Julia Editor and the KinetusLab.jl package each have their own
version (About shows them; Julia Editor's is `EDITOR_VERSION` in `src/update.rs`, KinetusLab.jl's its `Project.toml`)
and are updated one at a time without the setup: an update file (`<part>-<version>.kinetusupdate`, a zip with
`update.json` and the part's files) is about 8 MB for KinetusLab, 4 MB for Julia Editor and 0.2 MB for KinetusLab.jl
(4 MB with the manual), against 264 MB for the setup. Make them after `build_installer.ps1`:

```powershell
powershell -ExecutionPolicy Bypass -File installer\build_updates.ps1 -Notes "What changed"
```

It writes `dist\updates\` with the three files (`-Parts` picks some; for two parts call it with `-Command`, as
`powershell -Command "& '.\installer\build_updates.ps1' -Parts 'KinetusLab','Julia Editor'"`, since `-File` passes them
as one name; first move the files of an earlier release out of `dist\updates\`, or `updates.json` lists them too), `updates.json` (each file's version, size and
SHA-256, and the full setup) and a copy of the setup. Put that folder on the update source, an https address or a
shared lab folder, and write its address in `installer\update_source.txt` before building the setup (students can also
type it in the Updates window). The public releases use the website as the update source
(`https://isboonto.github.io/KinetusLab/updates.json`, the file `docs/updates.json` here) and keep the files on the
GitHub release: `build_updates.ps1 -ReleaseUrl https://github.com/isboonto/KinetusLab/releases/download/v<version>`
writes those addresses into `updates.json`; upload the `.kinetusupdate` files (and the setup) to the release and copy
`updates.json` to `docs/`. (GitHub's "latest release" skips pre-releases, so the index lives on the website.) Students then use *Help ▸ Updates…* in KinetusLab or Julia Editor: *Check for
updates* lists the newer versions (*⬇ Update to …*, *⬇ Update all*), which are downloaded (Windows' curl), checked
against their SHA-256 and installed; *Install update file…* installs a `.kinetusupdate` file handed out on the course
page. An update installs only its own part's files, never Julia, MuJoCo or KinetusLab.jl's environments; it refuses an
older version, a part whose needs are not met ("needs KinetusLab.jl >=1.0.0-beta.2": *Update all* installs
KinetusLab.jl first), a KinetusLab.jl that needs other Julia packages, and a copy installed for all users (Program
Files) unless run as an administrator; all of those need the full setup. A running program's exe is renamed
(`*.old-update`, removed at the next start) and the new one used after *Restart now*; nothing changes if any file
fails. From a terminal: `kinetuslab --apply-update <file> [--dir <folder>]`, `--make-update`, `--make-update-index`
(`src/update.rs`).

The installed app saves custom models in `%APPDATA%\KinetusLab\user_models`, which survives updates and
uninstall. The setup is not code-signed, so Windows SmartScreen may warn on first run: *More info → Run anyway*.
The version number comes from `Cargo.toml`. The icon is drawn by `tools/make_icon.py`.
