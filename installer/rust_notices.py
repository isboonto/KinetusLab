"""Write the licence notices of the Rust libraries built into kinetuslab.exe and julia_editor.exe.

Usage: python rust_notices.py <out.txt>   (run from mujoco_lab_rs; works offline)
The list comes from `cargo tree` (normal dependencies for 64-bit Windows, the ones in the program);
each library's licence files come from its source in the Cargo registry on this computer.
"""
import glob, os, subprocess, sys

out = sys.argv[1]
tree = subprocess.run(["cargo", "tree", "--offline", "-e", "normal", "--prefix", "none", "--format", "{p}|{l}",
                       "--target", "x86_64-pc-windows-msvc"], capture_output=True, text=True, encoding="utf-8", check=True).stdout
pkgs = {}
for line in tree.splitlines():
    if "|" not in line or "(*)" in line:
        line = line.replace(" (*)", "")
    p, _, lic = line.partition("|")
    parts = p.split()
    if len(parts) < 2 or parts[0] == "kinetuslab":
        continue
    name, ver = parts[0], parts[1].lstrip("v")
    pkgs[(name, ver)] = (lic.strip() or "see its files", " ".join(parts[2:]))
MIT = """Permission is hereby granted, free of charge, to any person obtaining a copy of this software and
associated documentation files (the "Software"), to deal in the Software without restriction, including
without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the
following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial
portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT
LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO
EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE
USE OR OTHER DEALINGS IN THE SOFTWARE."""

def licence_files(d):
    """Licence and notice files in a library's folder and one level below (e.g. fonts/OFL.txt)."""
    found = []
    for root, dirs, fns in os.walk(d):
        if root.count(os.sep) - d.count(os.sep) > 1:
            continue
        dirs[:] = [x for x in dirs if x not in ("src", "tests", "target", ".git", "examples", "benches")]
        for fn in sorted(fns):
            u = fn.upper()
            if u.startswith(("LICENSE", "LICENCE", "COPYING", "NOTICE", "COPYRIGHT")) or u in ("OFL.TXT", "UFL.TXT") \
                    or (u.endswith(".TXT") and "LICENSE" in u):
                found.append(os.path.join(root, fn))
    return found

def authors(d):
    try:
        t = open(os.path.join(d, "Cargo.toml"), encoding="utf-8").read()
    except OSError:
        return ""
    i = t.find("authors = [")
    if i < 0:
        return ""
    j = t.find("]", i)
    return ", ".join(a.strip().strip('"') for a in t[i + 11:j].replace("\n", " ").split('",') if a.strip().strip('"'))

reg = os.path.join(os.environ.get("CARGO_HOME", os.path.expanduser("~/.cargo")), "registry", "src")
missing = []
# the standard texts for libraries that ship none: taken from libraries with the same licence
std = {}
for d in glob.glob(os.path.join(reg, "*", "*")):
    b = os.path.basename(d)
    if "Apache" not in std and os.path.isfile(os.path.join(d, "LICENSE-APACHE")) and b.startswith("serde-1"):
        std["Apache"] = open(os.path.join(d, "LICENSE-APACHE"), encoding="utf-8").read().strip()
    if "Unicode" not in std and b.startswith("yoke-0.8") and os.path.isfile(os.path.join(d, "LICENSE")):
        std["Unicode"] = open(os.path.join(d, "LICENSE"), encoding="utf-8").read().strip()
    if "BSL" not in std and b.startswith("error-code-") and os.path.isfile(os.path.join(d, "LICENSE")):
        std["BSL"] = open(os.path.join(d, "LICENSE"), encoding="utf-8").read().strip()
with open(out, "w", encoding="utf-8", newline="\n") as f:
    f.write("Rust libraries in KinetusLab and Julia Editor\n=============================================\n\n")
    f.write("KinetusLab and Julia Editor (MIT licence, (c) 2026 Sudchai Boonto) are built with the Rust libraries\n"
            "listed below. Each keeps its own licence; their licence and notice files follow the list.\n\n")
    for (n, v), (lic, src) in sorted(pkgs.items()):
        f.write(f"  {n} {v}  —  {lic}\n")
    f.write("\n")
    for (n, v), (lic, src) in sorted(pkgs.items()):
        if src.startswith("("):  # a local path (e.g. the patched eframe): its folder in the repository
            path = src.strip("()")
            dirs = [path] if os.path.isdir(path) else []
        else:
            dirs = glob.glob(os.path.join(reg, "*", f"{n}-{v}"))
        files = licence_files(dirs[0]) if dirs else []
        f.write("=" * 78 + f"\n{n} {v} — {lic}\n" + "=" * 78 + "\n")
        if not any(os.path.basename(p).upper().startswith(("LICENSE", "LICENCE", "COPYING")) for p in files):
            who = (authors(dirs[0]) if dirs else "") or f"the {n} developers"
            f.write(f"(The published library has no licence file of its own; below is the standard text of its licence,\n"
                    f"{lic}, with its authors' copyright.)\n\nCopyright (c) {who}\n\n")
            if "MIT" in lic:
                f.write(MIT + "\n\n")
            elif "Apache" in lic and "Apache" in std:
                f.write(std["Apache"] + "\n\n")
            elif "Unicode" in lic and "Unicode" in std:
                f.write(std["Unicode"] + "\n\n")
            elif "BSL" in lic and "BSL" in std:
                f.write(std["BSL"] + "\n\n")
            else:
                missing.append(f"{n} {v}")
        for p in files:
            f.write(f"--- {os.path.basename(p)} ---\n")
            f.write(open(p, encoding="utf-8", errors="replace").read().strip() + "\n\n")
print(f"{len(pkgs)} Rust libraries, {len(missing)} without a licence file: {', '.join(missing) or 'none'}")
