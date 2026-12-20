"""Generate KinetusLab's own Rust FFI bindings for the MuJoCo C API.

Source of truth: the `mujoco.introspect` tables shipped with the official MuJoCo Python
package (machine-readable descriptions of every public struct, enum and function, generated
by Google DeepMind from the C headers). The Python package version must equal the version of
the C library in third_party/ (checked against mjVERSION_HEADER).

Usage (from mujoco_lab_rs/):
    python tools/gen_ffi.py gen               -> src/ffi.rs and tools/layout_check.c
    python tools/gen_ffi.py layout out.txt    -> tests/ffi_layout.rs (from layout_check.exe output)

`tools/regen_ffi.ps1` runs both steps, compiling layout_check.c with MSVC, so every struct size
and field offset of the Rust bindings is checked against the real C compiler's layout.
"""

import re
import sys
from pathlib import Path

import mujoco
from mujoco.introspect import enums, functions, structs
from mujoco.introspect.ast_nodes import (AnonymousStructDecl, ArrayType, PointerType,
                                         StructFieldDecl, ValueType)

ROOT = Path(__file__).resolve().parent.parent
MJ_DIR = ROOT / "third_party" / f"mujoco-{mujoco.__version__}"

PRIMS = {
    "char": "c_char", "unsigned char": "u8", "int": "i32", "unsigned int": "u32",
    "float": "f32", "double": "f64", "size_t": "usize", "uintptr_t": "usize",
    "uint64_t": "u64", "void": "c_void",
    "mjtNum": "mjtNum", "mjtByte": "mjtByte", "mjtBool": "mjtBool", "mjtSize": "mjtSize",
}
# C++ containers / plugin types that only ever appear behind pointers.
OPAQUE = {"mjString", "mjStringVec", "mjIntVec", "mjIntVecVec", "mjFloatVec", "mjFloatVecVec",
          "mjDoubleVec", "mjByteVec", "mjResource", "mjpPlugin", "mjpDecoder", "mjpEncoder",
          "mjpResourceProvider"}
FNPTR = re.compile(r"^mjf\w+$")
RUST_KW = {"as", "break", "const", "continue", "crate", "else", "enum", "extern", "false", "fn",
           "for", "if", "impl", "in", "let", "loop", "match", "mod", "move", "mut", "pub", "ref",
           "return", "self", "static", "struct", "super", "trait", "true", "type", "unsafe", "use",
           "where", "while", "async", "await", "dyn", "abstract", "become", "box", "do", "final",
           "macro", "override", "priv", "typeof", "unsized", "virtual", "yield", "try", "gen"}


class Skip(Exception):
    pass


def ident(n):
    return f"r#{n}" if n in RUST_KW else n


def base(name):
    return name.replace("struct ", "").replace("enum ", "").rstrip("_") \
        if name.startswith(("struct ", "enum ")) else name


def doc(s):
    s = " ".join((s or "").split())
    return f"/// {s}\n" if s else ""


class Gen:
    def __init__(self):
        self.structs = {}
        names = set(structs.STRUCTS)
        # drop the mjUI widget framework (anonymous unions, private item structs): not needed
        self.skip_structs = {n for n in names if n.startswith(("mjui", "mjUI"))}
        # iterate: a struct is emitted only if all its fields can be expressed
        changed = True
        while changed:
            changed = False
            self.structs, self.cpath = {}, {}
            for n, s in structs.STRUCTS.items():
                if n in self.skip_structs:
                    continue
                try:
                    self.add_struct(n, s.fields, None)
                except Skip:
                    self.skip_structs.add(n)
                    changed = True
                    break

    # --- types ------------------------------------------------------------------
    def vtype(self, t, by_value):
        n = base(t.name)
        if n in PRIMS:
            return PRIMS[n]
        if n in enums.ENUMS:
            return n
        if FNPTR.match(n):
            if by_value:
                return "Option<unsafe extern \"C\" fn()>"
            raise Skip(n)
        if n in OPAQUE:
            if by_value:
                raise Skip(n)
            return n
        if n in structs.STRUCTS:
            if n in self.skip_structs:
                raise Skip(n)
            return n
        raise Skip(n)

    def rtype(self, t, by_value=True):
        if isinstance(t, ValueType):
            return self.vtype(t, by_value)
        if isinstance(t, PointerType):
            inner = t.inner_type
            const = getattr(inner, "is_const", False)
            return f"{'*const' if const else '*mut'} {self.rtype(inner, by_value=False)}"
        if isinstance(t, ArrayType):
            r = self.rtype(t.inner_type, by_value)
            for e in reversed(t.extents):
                r = f"[{r}; {e}]"
            return r
        raise Skip(type(t).__name__)

    def add_struct(self, name, fields, cpath):
        """Register a struct; anonymous nested structs become `Parent_field` structs."""
        out = []
        for f in fields:
            if not isinstance(f, StructFieldDecl):
                raise Skip("anonymous union")
            if isinstance(f.type, AnonymousStructDecl):
                if type(f.type).__name__ != "AnonymousStructDecl":
                    raise Skip("anonymous union")
                sub = f"{name}_{f.name}"
                root, path = cpath if cpath else (name, "")
                self.add_struct(sub, f.type.fields, (root, f"{path}{f.name}."))
                out.append((f.name, sub, f.doc))
            else:
                out.append((f.name, self.rtype(f.type), f.doc))
        self.structs[name] = out
        self.cpath[name] = cpath

    def param(self, t):
        if isinstance(t, ArrayType):  # C array parameters decay to pointers
            inner = t.inner_type
            const = getattr(inner, "is_const", False)
            return f"{'*const' if const else '*mut'} {self.rtype(inner, by_value=False)}"
        if isinstance(t, ValueType) and FNPTR.match(base(t.name)):
            raise Skip("callback")  # callback signatures are not described; leave these out
        return self.rtype(t)

    # --- output -----------------------------------------------------------------
    def rust(self):
        o = [f"""//! Rust FFI bindings for the MuJoCo {mujoco.__version__} C API — generated by
//! `tools/gen_ffi.py` from the official `mujoco.introspect` tables. DO NOT EDIT.
//! Struct layouts are verified against MSVC by `tests/ffi_layout.rs`.
#![allow(non_camel_case_types, non_snake_case, non_upper_case_globals, dead_code, clippy::all)]

pub use std::ffi::c_void;
pub use std::os::raw::c_char;

pub const mjVERSION_HEADER: i32 = {header_version()};

pub type mjtNum = f64;
pub type mjtByte = u8;
/// C `bool` (1 byte); use 0/1.
pub type mjtBool = u8;
pub type mjtSize = i64;
"""]
        o.append("\n// ---- opaque types (only used behind pointers) ----\n")
        for n in sorted(OPAQUE):
            o.append(f"#[repr(C)]\npub struct {n} {{ _private: [u8; 0] }}\n")
        o.append("\n// ---- enums: `mjtX` is the C type, `mjtX_::NAME` the values ----\n")
        for n, e in enums.ENUMS.items():
            o.append(f"pub type {n} = i32;\npub mod {n}_ {{\n")
            for k, v in e.values.items():
                o.append(f"    pub const {k}: i32 = {v};\n")
            o.append("}\n")
        o.append("\n// ---- structs ----\n")
        for n, fields in self.structs.items():
            cp = self.cpath[n]
            o.append(doc(f"`{structs.STRUCTS[n].declname}`" if cp is None
                         else f"anonymous struct `{cp[0]}.{cp[1].rstrip('.')}`"))
            o.append(f"#[repr(C)]\n#[derive(Clone, Copy)]\npub struct {n} {{\n")
            for fn_, ft, fd in fields:
                if fd:
                    o.append("    " + doc(fd).replace("\n", "\n    ").rstrip(" "))
                o.append(f"    pub {ident(fn_)}: {ft},\n")
            o.append("}\n")
        o.append("\n// ---- functions ----\n#[link(name = \"mujoco\")]\nunsafe extern \"C\" {\n")
        self.skipped_fns = []
        for n, f in functions.FUNCTIONS.items():
            try:
                ps = [f"{ident(p.name or f'arg{i}')}: {self.param(p.type)}" for i, p in enumerate(f.parameters)]
                rt = self.param(f.return_type)
            except Skip:
                self.skipped_fns.append(n)
                continue
            ret = "" if rt == "c_void" else f" -> {rt}"
            if f.doc:
                o.append("    " + doc(f.doc).replace("\n", "\n    ").rstrip(" "))
            o.append(f"    pub fn {n}({', '.join(ps)}){ret};\n")
        o.append("}\n")
        return "".join(o)

    def c_check(self):
        o = ["// Generated by tools/gen_ffi.py: prints sizeof/alignof/offsetof as compiled by MSVC.\n",
             "// Compiled as C++ (cl /TP) so alignof can measure anonymous member structs.\n",
             "#include <cstddef>\n#include <cstdio>\n#include <mujoco/mujoco.h>\n\nint main() {\n"]
        for n, fields in self.structs.items():
            cp = self.cpath[n]
            if cp is None:
                o.append(f'  printf("S {n} %zu %zu\\n", sizeof({n}), alignof({n}));\n')
                for fn_, _, _ in fields:
                    o.append(f'  printf("F {n} {fn_} %zu\\n", offsetof({n}, {fn_}));\n')
            else:  # anonymous nested struct: measure it through the parent's member path
                root, path = cp
                m = path.rstrip(".")
                o.append(f'  printf("S {n} %zu %zu\\n", sizeof((({root}*)0)->{m}), '
                         f'alignof(decltype((({root}*)0)->{m})));\n')
                for fn_, _, _ in fields:
                    o.append(f'  printf("F {n} {fn_} %zu\\n", '
                             f'offsetof({root}, {path}{fn_}) - offsetof({root}, {m}));\n')
        o.append("  return 0;\n}\n")
        return "".join(o)


def header_version():
    h = (MJ_DIR / "include" / "mujoco" / "mujoco.h").read_text()
    return int(re.search(r"#define mjVERSION_HEADER (\d+)", h).group(1))


def main():
    a, b, c = (int(x) for x in mujoco.__version__.split(".")[:3])
    want = a * 1000000 + b * 1000 + c
    if header_version() != want:
        sys.exit(f"Python mujoco {mujoco.__version__} does not match headers in {MJ_DIR}")
    g = Gen()
    if sys.argv[1] == "gen":
        (ROOT / "src" / "ffi.rs").write_text(g.rust(), encoding="utf-8", newline="\n")
        (ROOT / "tools" / "layout_check.c").write_text(g.c_check(), encoding="utf-8", newline="\n")
        print(f"ffi.rs: {len(g.structs)} structs, {len(enums.ENUMS)} enums, "
              f"{len(functions.FUNCTIONS) - len(g.skipped_fns)} functions "
              f"(skipped {len(g.skipped_fns)} using callbacks/UI types; skipped structs: "
              f"{sorted(g.skip_structs)})")
    elif sys.argv[1] == "layout":
        lines = Path(sys.argv[2]).read_text().split()
        out = ["//! Generated by tools/gen_ffi.py from layout_check.exe (MSVC). DO NOT EDIT.\n",
               "//! Checks every generated struct against the C compiler's size, alignment and offsets.\n\n",
               "use kinetuslab::ffi::*;\nuse std::mem::{align_of, offset_of, size_of};\n\n",
               "#[test]\nfn ffi_struct_layout_matches_c() {\n"]
        toks = iter(lines)
        n_s = n_f = 0
        for t in toks:
            if t == "S":
                s, size, align = next(toks), next(toks), next(toks)
                out.append(f"    assert_eq!(size_of::<{s}>(), {size}, \"size of {s}\");\n")
                out.append(f"    assert_eq!(align_of::<{s}>(), {align}, \"align of {s}\");\n")
                n_s += 1
            elif t == "F":
                s, f, off = next(toks), next(toks), next(toks)
                out.append(f"    assert_eq!(offset_of!({s}, {ident(f)}), {off}, \"{s}.{f}\");\n")
                n_f += 1
        out.append("}\n")
        (ROOT / "tests" / "ffi_layout.rs").write_text("".join(out), encoding="utf-8", newline="\n")
        print(f"ffi_layout.rs: {n_s} structs, {n_f} field offsets")


if __name__ == "__main__":
    main()
