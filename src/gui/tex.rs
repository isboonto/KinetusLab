//! A small TeX math typesetter for egui.
//!
//! Equations are written in LaTeX math syntax and laid out with TeX's box model:
//! atom classes and their spacing (ord, op, bin, rel, open, close, punct, inner),
//! display/text/script/scriptscript styles, fractions on the math axis, super- and
//! subscripts, accents, radicals, growing `\left…\right` delimiters and matrix
//! environments. Glyphs come from Cambria Math (shipped with Windows), using its
//! Unicode mathematical italic/bold alphabets just like `unicode-math` in LuaLaTeX.
//!
//! Supported: `^ _ ' { } & \\`, `\frac \dfrac \tfrac \sqrt`, `\dot \ddot \hat \bar \tilde
//! \vec \overline`, `\mathrm \mathbf \mathit \text \operatorname`, `\sin \cos …`,
//! `\left \right`, `\begin{matrix|bmatrix|pmatrix|vmatrix|aligned|cases}`, Greek letters,
//! common operators/relations/arrows, `\, \: \; \! \quad \qquad`, `\displaystyle`, `\textstyle`.
//! In text, `rich()` typesets mixed prose with `$…$` math, wrapping at word boundaries.

use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use eframe::egui::{self, Color32, FontFamily, FontId, Pos2, Rect, Sense, Shape, Stroke, Ui, Vec2, pos2, vec2};
use eframe::epaint::Galley;

static MATH_FONT: AtomicBool = AtomicBool::new(false);
static BOLD_FONT: AtomicBool = AtomicBool::new(false);
const MATH_FAMILY: &str = "tex_math";
const BOLD_FAMILY: &str = "ui_bold";

/// Register the math font family (call from font setup). Falls back to the UI font when
/// Cambria Math is not available (then letters are drawn upright).
pub fn install_fonts(fonts: &mut egui::FontDefinitions) {
    let family = FontFamily::Name(MATH_FAMILY.into());
    let mut list = vec![];
    if let Ok(bytes) = std::fs::read("C:/Windows/Fonts/cambria.ttc") {
        // face 1 of cambria.ttc is Cambria Math
        fonts.font_data.insert("cambria_math".into(), Arc::new(egui::FontData {
            font: std::borrow::Cow::Owned(bytes),
            index: 1,
            tweak: Default::default(),
        }));
        list.push("cambria_math".to_string());
        MATH_FONT.store(true, Ordering::Relaxed);
    }
    let prop = fonts.families.get(&FontFamily::Proportional).cloned().unwrap_or_default();
    list.extend(prop.clone());
    fonts.families.insert(family, list);
    if let Ok(bytes) = std::fs::read("C:/Windows/Fonts/segoeuib.ttf") {
        fonts.font_data.insert("segoeui_bold".into(), Arc::new(egui::FontData::from_owned(bytes)));
        let mut l = vec!["segoeui_bold".to_string()];
        l.extend(prop);
        fonts.families.insert(FontFamily::Name(BOLD_FAMILY.into()), l);
        BOLD_FONT.store(true, Ordering::Relaxed);
    }
}

fn has_bold_font() -> bool {
    BOLD_FONT.load(Ordering::Relaxed)
}

fn has_math_font() -> bool {
    MATH_FONT.load(Ordering::Relaxed)
}

// =====================================================================================
// Parsing
// =====================================================================================

#[derive(Clone, Copy, PartialEq, Debug)]
enum Cls { Ord, Op, Bin, Rel, Open, Close, Punct, Inner }

#[derive(Clone, Copy, PartialEq, Debug)]
enum Face { Italic, Upright, Bold, Ui }

#[derive(Clone, Copy, PartialEq, Debug)]
enum Acc { Dot, Ddot, Hat, Bar, Tilde, Vec, Overline }

#[derive(Clone, Copy, PartialEq, Debug)]
enum Env { Matrix, Bmatrix, Pmatrix, Vmatrix, Aligned, Cases }

#[derive(Clone, Copy, PartialEq, Debug)]
enum St { D, T, S, SS }

impl St {
    fn scale(self) -> f32 {
        match self { St::D | St::T => 1.0, St::S => 0.71, St::SS => 0.5 }
    }
    fn sup(self) -> St {
        match self { St::D | St::T => St::S, _ => St::SS }
    }
    fn frac(self) -> St {
        match self { St::D => St::T, St::T => St::S, _ => St::SS }
    }
    fn tight(self) -> bool {
        matches!(self, St::S | St::SS)
    }
}

#[derive(Clone, Debug)]
enum Node {
    Atom { text: String, cls: Cls, face: Face, big: bool },
    Group(Vec<Node>),
    Frac(Box<Node>, Box<Node>, Option<St>),
    Sqrt(Box<Node>),
    Scripts { base: Box<Node>, sup: Option<Box<Node>>, sub: Option<Box<Node>> },
    Accent(Acc, Box<Node>),
    LeftRight(char, char, Box<Node>),
    Matrix(Env, Vec<Vec<Node>>),
    Space(f32),
    Style(St),
    Color(Color32, Box<Node>),
}

#[derive(Clone, PartialEq, Debug)]
/// `Space`: a run of whitespace. Math ignores it; `\text{…}` keeps it (WP4: "a MIMO plant" lost its spaces).
enum Tok { Cmd(String), Ch(char), Open, Close, Sup, Sub, Amp, Prime, Space }

fn tokenize(s: &str) -> Vec<Tok> {
    let cs: Vec<char> = s.chars().collect();
    let mut out = vec![];
    let mut i = 0;
    while i < cs.len() {
        let c = cs[i];
        match c {
            '\\' => {
                i += 1;
                if i >= cs.len() { break; }
                if cs[i].is_ascii_alphabetic() {
                    let st = i;
                    while i < cs.len() && cs[i].is_ascii_alphabetic() { i += 1; }
                    out.push(Tok::Cmd(cs[st..i].iter().collect()));
                    continue;
                }
                out.push(Tok::Cmd(cs[i].to_string()));
            }
            '{' => out.push(Tok::Open),
            '}' => out.push(Tok::Close),
            '^' => out.push(Tok::Sup),
            '_' => out.push(Tok::Sub),
            '&' => out.push(Tok::Amp),
            '\'' => out.push(Tok::Prime),
            c if c.is_whitespace() => {
                if !matches!(out.last(), Some(Tok::Space)) {
                    out.push(Tok::Space);
                }
            }
            c => out.push(Tok::Ch(c)),
        }
        i += 1;
    }
    out
}

struct Parser {
    t: Vec<Tok>,
    i: usize,
}

fn sym(c: char) -> Option<(&'static str, Cls)> {
    Some(match c {
        '+' => ("+", Cls::Bin),
        '-' => ("−", Cls::Bin),
        '*' => ("∗", Cls::Bin),
        '=' => ("=", Cls::Rel),
        '<' => ("<", Cls::Rel),
        '>' => (">", Cls::Rel),
        ':' => (":", Cls::Rel),
        ',' => (",", Cls::Punct),
        ';' => (";", Cls::Punct),
        '(' => ("(", Cls::Open),
        '[' => ("[", Cls::Open),
        ')' => (")", Cls::Close),
        ']' => ("]", Cls::Close),
        '!' => ("!", Cls::Close),
        '?' => ("?", Cls::Close),
        '|' => ("|", Cls::Ord),
        '/' => ("/", Cls::Ord),
        '.' => (".", Cls::Ord),
        _ => return None,
    })
}

fn command_symbol(name: &str) -> Option<(&'static str, Cls)> {
    use Cls::*;
    Some(match name {
        "cdot" => ("⋅", Bin), "times" => ("×", Bin), "pm" => ("±", Bin), "mp" => ("∓", Bin),
        "div" => ("÷", Bin), "circ" => ("∘", Bin), "ast" => ("∗", Bin),
        "approx" => ("≈", Rel), "neq" | "ne" => ("≠", Rel), "le" | "leq" => ("≤", Rel),
        "ge" | "geq" => ("≥", Rel), "ll" => ("≪", Rel), "gg" => ("≫", Rel), "equiv" => ("≡", Rel),
        "sim" => ("∼", Rel), "simeq" => ("≃", Rel), "propto" => ("∝", Rel), "in" => ("∈", Rel),
        "to" | "rightarrow" => ("→", Rel), "leftarrow" => ("←", Rel), "Rightarrow" => ("⇒", Rel),
        "Leftrightarrow" => ("⇔", Rel), "mapsto" => ("↦", Rel), "longrightarrow" => ("⟶", Rel),
        "infty" => ("∞", Ord), "nabla" => ("∇", Ord), "angle" => ("∠", Ord), "degree" => ("°", Ord),
        "prime" => ("′", Ord), "top" | "intercal" => ("⊤", Ord), "ell" => ("ℓ", Ord), "hbar" => ("ℏ", Ord),
        "ldots" | "dots" => ("…", Inner), "cdots" => ("⋯", Inner), "vdots" => ("⋮", Ord), "ddots" => ("⋱", Inner),
        "{" | "lbrace" => ("{", Open), "}" | "rbrace" => ("}", Close), "langle" => ("⟨", Open), "rangle" => ("⟩", Close),
        "|" => ("‖", Ord), "lvert" => ("|", Open), "rvert" => ("|", Close), "%" => ("%", Ord), "#" => ("#", Ord),
        "_" => ("_", Ord), "$" => ("$", Ord), "&" => ("&", Ord),
        "Re" => ("ℜ", Ord), "Im" => ("ℑ", Ord),
        _ => return None,
    })
}

fn greek(name: &str) -> Option<char> {
    Some(match name {
        "alpha" => 'α', "beta" => 'β', "gamma" => 'γ', "delta" => 'δ', "epsilon" => 'ϵ', "varepsilon" => 'ε',
        "zeta" => 'ζ', "eta" => 'η', "theta" => 'θ', "vartheta" => 'ϑ', "iota" => 'ι', "kappa" => 'κ',
        "lambda" => 'λ', "mu" => 'μ', "nu" => 'ν', "xi" => 'ξ', "pi" => 'π', "varpi" => 'ϖ', "rho" => 'ρ',
        "varrho" => 'ϱ', "sigma" => 'σ', "varsigma" => 'ς', "tau" => 'τ', "upsilon" => 'υ', "phi" => 'ϕ',
        "varphi" => 'φ', "chi" => 'χ', "psi" => 'ψ', "omega" => 'ω',
        "Gamma" => 'Γ', "Delta" => 'Δ', "Theta" => 'Θ', "Lambda" => 'Λ', "Xi" => 'Ξ', "Pi" => 'Π',
        "Sigma" => 'Σ', "Upsilon" => 'Υ', "Phi" => 'Φ', "Psi" => 'Ψ', "Omega" => 'Ω',
        "partial" => '∂',
        _ => return None,
    })
}

const FUNCS: &[&str] = &["sin", "cos", "tan", "cot", "sec", "csc", "sinh", "cosh", "tanh", "exp", "log", "ln",
                         "lg", "det", "max", "min", "sup", "inf", "lim", "arg", "deg", "dim", "ker", "rank",
                         "arcsin", "arccos", "arctan", "atan", "sgn", "diag", "tr"];

fn named_color(name: &str) -> Option<Color32> {
    if let Some(h) = name.strip_prefix('#') {
        let v = u32::from_str_radix(h, 16).ok()?;
        return Some(Color32::from_rgb((v >> 16) as u8, (v >> 8) as u8, v as u8));
    }
    Some(match name {
        "red" => super::theme::pal().bad,
        "blue" => super::theme::pal().mj,
        "green" => super::theme::pal().ok,
        "orange" => super::theme::pal().th,
        "gray" | "grey" => super::theme::pal().faint,
        "purple" => super::theme::pal().u,
        _ => return None,
    })
}

impl Parser {
    fn skip_space(&mut self) {
        while matches!(self.t.get(self.i), Some(Tok::Space)) {
            self.i += 1;
        }
    }
    fn peek(&mut self) -> Option<&Tok> {
        self.skip_space();
        self.t.get(self.i)
    }
    fn next(&mut self) -> Option<Tok> {
        self.skip_space();
        self.next_raw()
    }
    /// the next token, a space included
    fn next_raw(&mut self) -> Option<Tok> {
        let t = self.t.get(self.i).cloned();
        self.i += 1;
        t
    }

    /// Parse until `}` / `&` / `\\` / `\right` / `\end` / end of input (the stop token is not consumed).
    fn list(&mut self) -> Result<Vec<Node>, String> {
        let mut out: Vec<Node> = vec![];
        loop {
            match self.peek() {
                None | Some(Tok::Close) | Some(Tok::Amp) => break,
                Some(Tok::Cmd(c)) if c == "\\" || c == "right" || c == "end" => break,
                Some(Tok::Sup) | Some(Tok::Sub) => {
                    let base = out.pop().unwrap_or(Node::Group(vec![]));
                    let n = self.scripts(base)?;
                    out.push(n);
                }
                Some(Tok::Prime) => {
                    self.next();
                    out.push(Node::Atom { text: "′".into(), cls: Cls::Ord, face: Face::Upright, big: false });
                }
                _ => {
                    let n = self.atom()?;
                    out.push(n);
                }
            }
        }
        Ok(out)
    }

    fn scripts(&mut self, base: Node) -> Result<Node, String> {
        let (mut sup, mut sub) = (None, None);
        while let Some(t) = self.peek().cloned() {
            match t {
                Tok::Sup if sup.is_none() => { self.next(); sup = Some(Box::new(self.arg()?)); }
                Tok::Sub if sub.is_none() => { self.next(); sub = Some(Box::new(self.arg()?)); }
                Tok::Sup | Tok::Sub => return Err("double script".into()),
                _ => break,
            }
        }
        Ok(Node::Scripts { base: Box::new(base), sup, sub })
    }

    /// One argument: a `{group}` or a single token.
    fn arg(&mut self) -> Result<Node, String> {
        match self.peek() {
            Some(Tok::Open) => {
                self.next();
                let l = self.list()?;
                match self.next() {
                    Some(Tok::Close) => Ok(Node::Group(l)),
                    _ => Err("missing }".into()),
                }
            }
            Some(_) => self.atom(),
            None => Err("missing argument".into()),
        }
    }

    /// Raw text of a `{...}` argument (spaces preserved), for \text and \operatorname.
    fn raw_arg(&mut self) -> Result<String, String> {
        // re-scan from the source: find the token position's char offset by re-tokenizing is
        // complex, so collect characters from tokens instead and restore spaces from source.
        match self.next() {
            Some(Tok::Open) => {}
            _ => return Err("expected {".into()),
        }
        let mut depth = 1;
        let mut s = String::new();
        while let Some(t) = self.next_raw() {
            match t {
                Tok::Space => s.push(' '),
                Tok::Open => { depth += 1; s.push('{'); }
                Tok::Close => {
                    depth -= 1;
                    if depth == 0 { break; }
                    s.push('}');
                }
                Tok::Ch(c) => s.push(c),
                Tok::Cmd(c) if c == " " || c == "," || c == ";" => s.push(' '),
                Tok::Cmd(c) => { s.push('\\'); s.push_str(&c); }
                Tok::Sup => s.push('^'),
                Tok::Sub => s.push('_'),
                Tok::Amp => s.push('&'),
                Tok::Prime => s.push('\''),
            }
        }
        Ok(s)
    }

    fn atom(&mut self) -> Result<Node, String> {
        let t = self.next().ok_or("unexpected end")?;
        match t {
            Tok::Open => {
                let l = self.list()?;
                match self.next() {
                    Some(Tok::Close) => Ok(Node::Group(l)),
                    _ => Err("missing }".into()),
                }
            }
            Tok::Ch(c) => Ok(if c.is_ascii_digit() {
                // digits (and a decimal point between digits) form one number
                let mut s = c.to_string();
                while let Some(Tok::Ch(d)) = self.peek() {
                    let d = *d;
                    let point_then_digit = d == '.' && matches!(self.t.get(self.i + 1), Some(Tok::Ch(e)) if e.is_ascii_digit());
                    if d.is_ascii_digit() || point_then_digit { s.push(d); self.next(); } else { break; }
                }
                Node::Atom { text: s, cls: Cls::Ord, face: Face::Upright, big: false }
            } else if c.is_alphabetic() {
                Node::Atom { text: c.to_string(), cls: Cls::Ord, face: Face::Italic, big: false }
            } else if let Some((s, cls)) = sym(c) {
                Node::Atom { text: s.into(), cls, face: Face::Upright, big: false }
            } else {
                Node::Atom { text: c.to_string(), cls: Cls::Ord, face: Face::Upright, big: false }
            }),
            Tok::Cmd(name) => self.command(&name),
            Tok::Amp => Err("unexpected &".into()),
            Tok::Close => Err("unexpected }".into()),
            Tok::Sup | Tok::Sub => Err("unexpected script".into()),
            Tok::Prime => Ok(Node::Atom { text: "′".into(), cls: Cls::Ord, face: Face::Upright, big: false }),
            Tok::Space => Err("unexpected space".into()), // next() skips spaces
        }
    }

    fn delim(&mut self) -> Result<char, String> {
        match self.next() {
            Some(Tok::Ch(c)) if "()[]|./".contains(c) => Ok(c),
            Some(Tok::Cmd(c)) => Ok(match c.as_str() {
                "{" | "lbrace" => '{', "}" | "rbrace" => '}', "|" => '‖', "langle" => '⟨', "rangle" => '⟩',
                "lvert" | "rvert" => '|', _ => return Err(format!("bad delimiter \\{c}")),
            }),
            _ => Err("bad delimiter".into()),
        }
    }

    fn command(&mut self, name: &str) -> Result<Node, String> {
        if let Some(g) = greek(name) {
            let upper = g.is_uppercase();
            return Ok(Node::Atom { text: g.to_string(), cls: Cls::Ord, face: if upper { Face::Upright } else { Face::Italic }, big: false });
        }
        if let Some((s, cls)) = command_symbol(name) {
            return Ok(Node::Atom { text: s.into(), cls, face: Face::Upright, big: false });
        }
        if FUNCS.contains(&name) {
            return Ok(Node::Atom { text: name.into(), cls: Cls::Op, face: Face::Upright, big: false });
        }
        let space = |em: f32| Ok(Node::Space(em));
        match name {
            "," => space(3.0 / 18.0),
            ":" | ">" => space(4.0 / 18.0),
            ";" => space(5.0 / 18.0),
            "!" => space(-3.0 / 18.0),
            " " => space(0.3),
            "quad" => space(1.0),
            "qquad" => space(2.0),
            "int" => Ok(Node::Atom { text: "∫".into(), cls: Cls::Op, face: Face::Upright, big: true }),
            "sum" => Ok(Node::Atom { text: "∑".into(), cls: Cls::Op, face: Face::Upright, big: true }),
            "prod" => Ok(Node::Atom { text: "∏".into(), cls: Cls::Op, face: Face::Upright, big: true }),
            "displaystyle" => Ok(Node::Style(St::D)),
            "textstyle" => Ok(Node::Style(St::T)),
            "scriptstyle" => Ok(Node::Style(St::S)),
            "frac" | "dfrac" | "tfrac" | "cfrac" => {
                let n = self.arg()?;
                let d = self.arg()?;
                let st = match name { "dfrac" | "cfrac" => Some(St::D), "tfrac" => Some(St::T), _ => None };
                Ok(Node::Frac(Box::new(n), Box::new(d), st))
            }
            "sqrt" => Ok(Node::Sqrt(Box::new(self.arg()?))),
            "dot" | "ddot" | "hat" | "widehat" | "bar" | "tilde" | "widetilde" | "vec" | "overline" => {
                let a = match name {
                    "dot" => Acc::Dot, "ddot" => Acc::Ddot, "hat" | "widehat" => Acc::Hat, "bar" => Acc::Bar,
                    "tilde" | "widetilde" => Acc::Tilde, "vec" => Acc::Vec, _ => Acc::Overline,
                };
                Ok(Node::Accent(a, Box::new(self.arg()?)))
            }
            "mathrm" | "mathbf" | "mathit" | "boldsymbol" | "bm" => {
                let face = match name { "mathrm" => Face::Upright, "mathit" => Face::Italic, _ => Face::Bold };
                let n = self.arg()?;
                Ok(refont(n, face))
            }
            "text" | "textrm" | "mbox" | "textit" => {
                let s = self.raw_arg()?;
                Ok(Node::Atom { text: s, cls: Cls::Ord, face: Face::Ui, big: false })
            }
            "operatorname" => {
                let s = self.raw_arg()?;
                Ok(Node::Atom { text: s, cls: Cls::Op, face: Face::Upright, big: false })
            }
            "textcolor" | "color" => {
                let c = self.raw_arg()?;
                let col = named_color(c.trim()).ok_or(format!("unknown colour {c}"))?;
                Ok(Node::Color(col, Box::new(self.arg()?)))
            }
            "left" => {
                let l = self.delim()?;
                let body = self.list()?;
                match self.next() {
                    Some(Tok::Cmd(c)) if c == "right" => {}
                    _ => return Err("\\left without \\right".into()),
                }
                let r = self.delim()?;
                Ok(Node::LeftRight(l, r, Box::new(Node::Group(body))))
            }
            "begin" => {
                let env = self.raw_arg()?;
                let e = match env.as_str() {
                    "matrix" | "smallmatrix" => Env::Matrix, "bmatrix" => Env::Bmatrix, "pmatrix" => Env::Pmatrix,
                    "vmatrix" => Env::Vmatrix, "aligned" | "align" | "align*" | "split" | "gathered" => Env::Aligned,
                    "cases" => Env::Cases,
                    _ => return Err(format!("unknown environment {env}")),
                };
                let mut rows = vec![];
                let mut row = vec![];
                loop {
                    let cell = self.list()?;
                    row.push(Node::Group(cell));
                    match self.next() {
                        Some(Tok::Amp) => {}
                        Some(Tok::Cmd(c)) if c == "\\" => rows.push(std::mem::take(&mut row)),
                        Some(Tok::Cmd(c)) if c == "end" => {
                            let _ = self.raw_arg()?;
                            rows.push(row);
                            break;
                        }
                        _ => return Err(format!("unterminated {env}")),
                    }
                }
                // drop a trailing empty row produced by a final "\\"
                if rows.len() > 1 && rows.last().is_some_and(|r| r.len() == 1 && matches!(&r[0], Node::Group(g) if g.is_empty())) {
                    rows.pop();
                }
                Ok(Node::Matrix(e, rows))
            }
            _ => Err(format!("unknown command \\{name}")),
        }
    }
}

/// Apply \mathrm / \mathbf / \mathit to letters inside a node.
fn refont(n: Node, face: Face) -> Node {
    match n {
        Node::Atom { text, cls, face: f, big } => {
            let alpha = text.chars().all(|c| c.is_alphanumeric());
            Node::Atom { text, cls, face: if alpha { face } else { f }, big }
        }
        Node::Group(v) => Node::Group(v.into_iter().map(|x| refont(x, face)).collect()),
        Node::Scripts { base, sup, sub } => Node::Scripts { base: Box::new(refont(*base, face)), sup, sub },
        other => other,
    }
}

/// Does `src` parse as an equation? (tests of other modules)
#[cfg(test)]
pub(super) fn parses(src: &str) -> bool {
    parse(src).is_ok()
}

fn parse(src: &str) -> Result<Vec<Node>, String> {
    let mut p = Parser { t: tokenize(src), i: 0 };
    let l = p.list()?;
    if p.i < p.t.len() {
        return Err(format!("unexpected {:?}", p.t[p.i]));
    }
    Ok(l)
}

thread_local! {
    static CACHE: RefCell<HashMap<String, Rc<Result<Vec<Node>, String>>>> = RefCell::new(HashMap::new());
}

fn parse_cached(src: &str) -> Rc<Result<Vec<Node>, String>> {
    CACHE.with(|c| {
        let mut c = c.borrow_mut();
        if let Some(r) = c.get(src) {
            return r.clone();
        }
        if c.len() > 4000 {
            c.clear();
        }
        let r = Rc::new(parse(src));
        c.insert(src.to_string(), r.clone());
        r
    })
}

// =====================================================================================
// Character mapping
// =====================================================================================

fn map_char(c: char, face: Face) -> char {
    if !has_math_font() {
        return c;
    }
    let off = |base: u32, i: u32| char::from_u32(base + i).unwrap_or(c);
    match face {
        Face::Italic => match c {
            'h' => 'ℎ',
            'a'..='z' => off(0x1D44E, c as u32 - 'a' as u32),
            'A'..='Z' => off(0x1D434, c as u32 - 'A' as u32),
            'α'..='ω' => off(0x1D6FC, c as u32 - 'α' as u32),
            'ϵ' => '\u{1D716}', 'ϑ' => '\u{1D717}', 'ϕ' => '\u{1D719}', 'ϱ' => '\u{1D71A}', 'ϖ' => '\u{1D71B}',
            '∂' => '\u{1D715}',
            _ => c,
        },
        Face::Bold => match c {
            'a'..='z' => off(0x1D41A, c as u32 - 'a' as u32),
            'A'..='Z' => off(0x1D400, c as u32 - 'A' as u32),
            '0'..='9' => off(0x1D7CE, c as u32 - '0' as u32),
            'α'..='ω' => off(0x1D6C2, c as u32 - 'α' as u32),
            _ => c,
        },
        _ => c,
    }
}

/// Approximate ink ascent/descent (in em) of a run of characters.
fn char_metrics(text: &str) -> (f32, f32) {
    let mut asc: f32 = 0.0;
    let mut desc: f32 = 0.0;
    for c in text.chars() {
        let (a, d) = match c {
            'a' | 'c' | 'e' | 'm' | 'n' | 'o' | 'r' | 's' | 'u' | 'v' | 'w' | 'x' | 'z' | 'i' | 'ı'
            | 'α' | 'ε' | 'ι' | 'κ' | 'ν' | 'ο' | 'π' | 'σ' | 'τ' | 'υ' | 'ω' | 'ϵ' | 'ϖ' => (0.46, 0.0),
            'g' | 'p' | 'q' | 'y' | 'γ' | 'η' | 'μ' | 'ρ' | 'χ' | 'ϱ' | 'ς' => (0.46, 0.21),
            'j' => (0.66, 0.21),
            'f' | 'β' | 'ζ' | 'ξ' | 'φ' | 'ϕ' | 'ψ' => (0.70, 0.21),
            '(' | ')' | '[' | ']' | '{' | '}' | '|' | '‖' | '/' => (0.75, 0.25),
            '+' | '−' | '±' | '∓' | '=' | '≈' | '≠' | '<' | '>' | '≤' | '≥' | '→' | '←' | '⋅' | '×' | '∗' | '≡' => (0.58, 0.08),
            ',' | ';' => (0.10, 0.18),
            '.' | '…' | '⋯' => (0.10, 0.0),
            '′' => (0.72, 0.0),
            '∫' | '∑' | '∏' => (0.80, 0.30),
            ' ' => (0.0, 0.0),
            _ => (0.70, 0.0),
        };
        asc = asc.max(a);
        desc = desc.max(d);
    }
    (asc, desc)
}

// =====================================================================================
// Layout
// =====================================================================================

#[derive(Clone)]
enum Prim {
    Text(Arc<Galley>, f32),
    Line(Pos2, Pos2, f32),
    Path(Vec<Pos2>, f32),
    Dot(Pos2, f32),
}

/// A laid-out box: origin at the left end of the baseline, y pointing down.
#[derive(Clone, Default)]
struct LBox {
    w: f32,
    asc: f32,
    desc: f32,
    items: Vec<(Vec2, Option<Color32>, Prim)>,
    /// italic correction (for placing superscripts)
    ic: f32,
}

impl LBox {
    fn place(&mut self, b: &LBox, dx: f32, dy: f32, color: Option<Color32>) {
        for (o, c, p) in &b.items {
            self.items.push((*o + vec2(dx, dy), c.or(color), p.clone()));
        }
    }
}

struct Lay<'a> {
    ui: &'a Ui,
    base: f32,
    color: Color32,
    ui_family: FontFamily,
}

impl Lay<'_> {
    fn text(&self, s: &str, face: Face, size: f32) -> LBox {
        let mapped: String = s.chars().map(|c| map_char(c, face)).collect();
        let family = if face == Face::Ui || !has_math_font() && face != Face::Upright {
            self.ui_family.clone()
        } else if has_math_font() {
            FontFamily::Name(MATH_FAMILY.into())
        } else {
            self.ui_family.clone()
        };
        let galley = self.ui.painter().layout_no_wrap(mapped, FontId::new(super::common::font_px(size), family), self.color);
        let baseline = galley.rows.first()
            .and_then(|r| r.row.glyphs.first().map(|g| r.pos.y + g.pos.y))
            .unwrap_or(size * 0.8);
        let (a, d) = char_metrics(s);
        let w = galley.size().x;
        let ic = if face == Face::Italic && s.chars().count() == 1 { 0.06 * size } else { 0.0 };
        LBox { w, asc: a * size, desc: d * size, items: vec![(Vec2::ZERO, None, Prim::Text(galley, baseline))], ic }
    }

    fn size(&self, st: St) -> f32 {
        self.base * st.scale()
    }

    fn class(n: &Node) -> Option<Cls> {
        match n {
            Node::Atom { cls, .. } => Some(*cls),
            Node::Scripts { base, .. } => Self::class(base).or(Some(Cls::Ord)),
            Node::Frac(..) | Node::LeftRight(..) | Node::Matrix(..) => Some(Cls::Inner),
            Node::Space(_) | Node::Style(_) => None,
            Node::Color(_, b) => Self::class(b),
            _ => Some(Cls::Ord),
        }
    }

    /// Space (in mu) between two atom classes (TeXbook, chapter 18).
    fn spacing(l: Cls, r: Cls, st: St) -> f32 {
        use Cls::*;
        let (thin, med, thick) = (3.0, 4.0, 5.0);
        let s = match (l, r) {
            (Ord, Op) | (Op, Ord) | (Op, Op) | (Close, Op) | (Inner, Op) | (Ord, Inner) | (Op, Inner)
            | (Close, Inner) | (Inner, Ord) | (Inner, Open) | (Inner, Inner) => thin,
            (Inner, Punct) | (Punct, _) => if st.tight() { 0.0 } else { thin },
            (Ord, Bin) | (Bin, _) | (Close, Bin) | (Inner, Bin) => med,
            (Ord, Rel) | (Rel, Ord) | (Rel, Op) | (Rel, Open) | (Rel, Inner) | (Op, Rel) | (Close, Rel) | (Inner, Rel) => thick,
            _ => 0.0,
        };
        if st.tight() {
            if matches!((l, r), (Ord, Op) | (Op, Ord) | (Op, Op) | (Close, Op) | (Inner, Op)) { thin } else { 0.0 }
        } else {
            s
        }
    }

    fn list(&self, nodes: &[Node], mut st: St) -> LBox {
        // resolve classes, turning binary operators into ordinary atoms where TeX would
        let mut cls: Vec<Option<Cls>> = nodes.iter().map(Self::class).collect();
        let idx: Vec<usize> = (0..nodes.len()).filter(|&i| cls[i].is_some()).collect();
        for (k, &i) in idx.iter().enumerate() {
            if cls[i] == Some(Cls::Bin) {
                let prev = if k == 0 { None } else { cls[idx[k - 1]] };
                let next = idx.get(k + 1).and_then(|&j| cls[j]);
                if matches!(prev, None | Some(Cls::Bin) | Some(Cls::Op) | Some(Cls::Rel) | Some(Cls::Open) | Some(Cls::Punct))
                    || matches!(next, None | Some(Cls::Rel) | Some(Cls::Close) | Some(Cls::Punct)) {
                    cls[i] = Some(Cls::Ord);
                }
            }
        }
        let mut out = LBox::default();
        let mut prev: Option<Cls> = None;
        for (i, n) in nodes.iter().enumerate() {
            if let Node::Style(s) = n {
                st = *s;
                continue;
            }
            let size = self.size(st);
            if let Some(c) = cls[i] {
                if let Some(p) = prev {
                    out.w += Self::spacing(p, c, st) / 18.0 * size;
                }
                prev = Some(c);
            }
            let b = self.node(n, st);
            out.place(&b, out.w, 0.0, None);
            out.w += b.w;
            out.asc = out.asc.max(b.asc);
            out.desc = out.desc.max(b.desc);
            out.ic = b.ic;
        }
        out
    }

    fn node(&self, n: &Node, st: St) -> LBox {
        let s = self.size(st);
        match n {
            Node::Atom { text, face, big, .. } => {
                let size = if *big && st == St::D { s * 1.45 } else if *big { s * 1.15 } else { s };
                let mut b = self.text(text, *face, size);
                if *big {
                    // centre big operators on the math axis
                    let axis = 0.25 * s;
                    let h = b.asc + b.desc;
                    let shift = (b.asc - b.desc) / 2.0 - axis;
                    for it in &mut b.items { it.0.y += shift; }
                    b.asc = h / 2.0 + axis;
                    b.desc = h / 2.0 - axis;
                }
                b
            }
            Node::Group(v) => {
                let mut b = self.list(v, st);
                if v.is_empty() { b.asc = 0.0; }
                b
            }
            Node::Space(em) => LBox { w: em * s, ..Default::default() },
            Node::Style(_) => LBox::default(),
            Node::Color(c, inner) => {
                let b = self.node(inner, st);
                let mut out = LBox { w: b.w, asc: b.asc, desc: b.desc, ic: b.ic, items: vec![] };
                out.place(&b, 0.0, 0.0, Some(*c));
                out
            }
            Node::Frac(num, den, forced) => {
                let st = forced.unwrap_or(st);
                let s = self.size(st);
                let cs = st.frac();
                let nb = self.node(num, cs);
                let db = self.node(den, cs);
                let axis = 0.25 * s;
                let t = (0.055 * s).max(1.0);
                let gap = if st == St::D { 0.16 * s } else { 0.10 * s };
                let pad = 0.12 * s;
                let w = nb.w.max(db.w) + 2.0 * pad;
                let yn = -(axis + t / 2.0 + gap + nb.desc);
                let yd = -axis + t / 2.0 + gap + db.asc;
                let mut b = LBox { w, asc: -yn + nb.asc, desc: yd + db.desc, ..Default::default() };
                b.place(&nb, (w - nb.w) / 2.0, yn, None);
                b.place(&db, (w - db.w) / 2.0, yd, None);
                b.items.push((Vec2::ZERO, None, Prim::Line(pos2(0.04 * s, -axis), pos2(w - 0.04 * s, -axis), t)));
                b
            }
            Node::Sqrt(body) => {
                let bb = self.node(body, st);
                let t = (0.055 * s).max(1.0);
                let gap = 0.12 * s;
                let y_t = -(bb.asc.max(0.46 * s) + gap);
                let y_b = bb.desc.max(0.0) + 0.06 * s;
                let rw = 0.62 * s;
                let mid = y_t + 0.62 * (y_b - y_t);
                let pts = vec![pos2(0.02 * s, mid + 0.06 * s), pos2(0.14 * s, mid), pos2(0.30 * s, y_b), pos2(rw, y_t),
                               pos2(rw + bb.w + 0.10 * s, y_t)];
                let mut b = LBox { w: rw + bb.w + 0.14 * s, asc: -y_t + t, desc: y_b, ..Default::default() };
                b.place(&bb, rw + 0.05 * s, 0.0, None);
                b.items.push((Vec2::ZERO, None, Prim::Path(pts, t)));
                b
            }
            Node::Accent(a, body) => {
                let bb = self.node(body, st);
                // one symbol (x, θ), not a word such as \mathrm{Shoulder} (one atom, but wide)
                let single = (matches!(&**body, Node::Atom { .. }) || matches!(&**body, Node::Group(v) if v.len() == 1)) && bb.w < 0.9 * s;
                let skew = if single { 0.07 * s } else { 0.0 };
                let cx = bb.w / 2.0 + skew;
                let top = bb.asc.max(0.46 * s);
                let t = (0.05 * s).max(1.0);
                let mut b = LBox { w: bb.w, desc: bb.desc, ic: bb.ic, ..Default::default() };
                b.place(&bb, 0.0, 0.0, None);
                // over a whole word (\dot{\mathrm{Shoulder}}, F212) a larger dot, clear of the ascenders
                let top = if single { top } else { top.max(0.72 * s) };
                let y = -(top + if single { 0.13 } else { 0.2 } * s);
                let r = if single { 0.055 * s } else { 0.08 * s };
                let extra = match a {
                    Acc::Dot => { b.items.push((Vec2::ZERO, None, Prim::Dot(pos2(cx, y), r))); 0.2 }
                    Acc::Ddot => {
                        b.items.push((Vec2::ZERO, None, Prim::Dot(pos2(cx - 0.11 * s, y), r)));
                        b.items.push((Vec2::ZERO, None, Prim::Dot(pos2(cx + 0.11 * s, y), r)));
                        0.2
                    }
                    Acc::Hat => {
                        let hw = (bb.w * 0.4).clamp(0.16 * s, 0.6 * s);
                        let pts = vec![pos2(cx - hw, y + 0.06 * s), pos2(cx, y - 0.08 * s), pos2(cx + hw, y + 0.06 * s)];
                        b.items.push((Vec2::ZERO, None, Prim::Path(pts, t)));
                        0.26
                    }
                    Acc::Bar | Acc::Overline => {
                        let (x0, x1) = if *a == Acc::Bar && single { (cx - 0.2 * s, cx + 0.2 * s) } else { (0.02 * s, bb.w - 0.02 * s) };
                        b.items.push((Vec2::ZERO, None, Prim::Line(pos2(x0, y), pos2(x1, y), t)));
                        0.16
                    }
                    Acc::Tilde => {
                        let hw = (bb.w * 0.4).clamp(0.18 * s, 0.6 * s);
                        let pts: Vec<Pos2> = (0..=12).map(|k| {
                            let u = k as f32 / 12.0;
                            pos2(cx - hw + 2.0 * hw * u, y - 0.05 * s * (std::f32::consts::TAU * u).sin())
                        }).collect();
                        b.items.push((Vec2::ZERO, None, Prim::Path(pts, t)));
                        0.2
                    }
                    Acc::Vec => {
                        let hw = (bb.w * 0.45).clamp(0.2 * s, 0.7 * s);
                        let (x0, x1) = (cx - hw, cx + hw);
                        b.items.push((Vec2::ZERO, None, Prim::Line(pos2(x0, y), pos2(x1, y), t)));
                        b.items.push((Vec2::ZERO, None, Prim::Path(vec![pos2(x1 - 0.12 * s, y - 0.08 * s), pos2(x1, y), pos2(x1 - 0.12 * s, y + 0.08 * s)], t)));
                        0.2
                    }
                };
                b.asc = top + (if single { 0.13 } else { 0.2 } + extra * 0.5) * s;
                b
            }
            Node::Scripts { base, sup, sub } => {
                let bb = self.node(base, st);
                // an accent does not raise the scripts: position them as for the accented symbol
                let (small, core_asc, core_w) = match &**base {
                    Node::Atom { .. } => (true, bb.asc, bb.w),
                    Node::Accent(_, inner) => {
                        let ib = self.node(inner, st);
                        let one = matches!(&**inner, Node::Atom { .. }) || matches!(&**inner, Node::Group(v) if v.len() == 1);
                        (one, ib.asc, ib.w + if one { 0.04 * s } else { 0.0 })
                    }
                    _ => (false, bb.asc, bb.w),
                };
                let ss = st.sup();
                let sz = self.size(ss);
                let mut b = LBox { w: bb.w, asc: bb.asc, desc: bb.desc, ..Default::default() };
                b.place(&bb, 0.0, 0.0, None);
                let supb = sup.as_ref().map(|n| self.node(n, ss));
                let subb = sub.as_ref().map(|n| self.node(n, ss));
                let mut u = if small { 0.38 * s } else { (core_asc - 0.22 * s).max(0.38 * s) };
                let mut v = if small { 0.16 * s } else { (bb.desc + 0.08 * s).max(0.16 * s) };
                if let Some(p) = &supb { u = u.max(p.desc + 0.25 * s); }
                if let Some(q) = &subb { v = v.max(q.asc - 0.40 * s); }
                if let (Some(p), Some(q)) = (&supb, &subb) {
                    let gap = (u - p.desc) - (q.asc - v);
                    if gap < 0.18 * s { v += 0.18 * s - gap; }
                }
                let x = core_w.max(bb.w);
                let mut w = x;
                if let Some(p) = &supb {
                    b.place(p, x + bb.ic, -u, None);
                    b.asc = b.asc.max(u + p.asc);
                    w = w.max(x + bb.ic + p.w);
                }
                if let Some(q) = &subb {
                    let kern = if bb.ic > 0.0 { -0.03 * s } else { 0.0 };
                    b.place(q, x + kern, v, None);
                    b.desc = b.desc.max(v + q.desc);
                    w = w.max(x + kern + q.w);
                }
                b.w = w + 0.05 * sz;
                b
            }
            Node::LeftRight(l, r, body) => {
                let bb = self.node(body, st);
                self.delimited(bb, *l, *r, s)
            }
            Node::Matrix(env, rows) => self.matrix(*env, rows, st),
        }
    }

    fn delim_width(c: char, h: f32, s: f32) -> f32 {
        match c {
            '.' => 0.05 * s,
            '|' => 0.24 * s,
            '‖' => 0.36 * s,
            '[' | ']' => 0.30 * s,
            '{' | '}' => 0.42 * s,
            '⟨' | '⟩' => 0.32 * s,
            _ => 0.30 * s + 0.03 * h,
        }
    }

    /// Draw a delimiter of height h (top at y0) into box b starting at x.
    fn draw_delim(b: &mut LBox, c: char, x: f32, w: f32, y0: f32, h: f32, s: f32) {
        let t = (0.06 * s).max(1.1);
        let y1 = y0 + h;
        let ym = y0 + h / 2.0;
        let (l, r) = (x + 0.06 * s, x + w - 0.06 * s);
        let bez = |p0: Pos2, p1: Pos2, p2: Pos2, p3: Pos2| -> Vec<Pos2> {
            (0..=16).map(|k| {
                let u = k as f32 / 16.0;
                let v = 1.0 - u;
                let f = |a: f32, b: f32, c: f32, d: f32| v * v * v * a + 3.0 * v * v * u * b + 3.0 * v * u * u * c + u * u * u * d;
                pos2(f(p0.x, p1.x, p2.x, p3.x), f(p0.y, p1.y, p2.y, p3.y))
            }).collect()
        };
        let mut push = |pts: Vec<Pos2>| b.items.push((Vec2::ZERO, None, Prim::Path(pts, t)));
        match c {
            '(' => push(bez(pos2(r, y0), pos2(l - 0.02 * s, y0 + 0.2 * h), pos2(l - 0.02 * s, y1 - 0.2 * h), pos2(r, y1))),
            ')' => push(bez(pos2(l, y0), pos2(r + 0.02 * s, y0 + 0.2 * h), pos2(r + 0.02 * s, y1 - 0.2 * h), pos2(l, y1))),
            '[' => push(vec![pos2(r, y0), pos2(l + 0.04 * s, y0), pos2(l + 0.04 * s, y1), pos2(r, y1)]),
            ']' => push(vec![pos2(l, y0), pos2(r - 0.04 * s, y0), pos2(r - 0.04 * s, y1), pos2(l, y1)]),
            '|' => push(vec![pos2(x + w / 2.0, y0), pos2(x + w / 2.0, y1)]),
            '‖' => {
                push(vec![pos2(x + w / 2.0 - 0.06 * s, y0), pos2(x + w / 2.0 - 0.06 * s, y1)]);
                push(vec![pos2(x + w / 2.0 + 0.06 * s, y0), pos2(x + w / 2.0 + 0.06 * s, y1)]);
            }
            '⟨' => push(vec![pos2(r, y0), pos2(l, ym), pos2(r, y1)]),
            '⟩' => push(vec![pos2(l, y0), pos2(r, ym), pos2(l, y1)]),
            '{' | '}' => {
                let (out, inn) = if c == '{' { (r, l) } else { (l, r) };
                let m = (out + inn) / 2.0;
                let mut a = bez(pos2(out, y0), pos2(m, y0), pos2(m, y0 + 0.05 * h), pos2(m, y0 + 0.15 * h));
                a.push(pos2(m, ym - 0.12 * h));
                a.extend(bez(pos2(m, ym - 0.12 * h), pos2(m, ym - 0.02 * h), pos2(inn, ym), pos2(inn, ym)));
                let mut d = bez(pos2(inn, ym), pos2(inn, ym), pos2(m, ym + 0.02 * h), pos2(m, ym + 0.12 * h));
                d.push(pos2(m, y1 - 0.15 * h));
                d.extend(bez(pos2(m, y1 - 0.15 * h), pos2(m, y1 - 0.05 * h), pos2(m, y1), pos2(out, y1)));
                push(a);
                push(d);
            }
            _ => {}
        }
    }

    fn delimited(&self, bb: LBox, l: char, r: char, s: f32) -> LBox {
        let axis = 0.25 * s;
        let delta = (bb.asc - axis).max(bb.desc + axis).max(0.5 * s);
        let h = 2.0 * delta + 0.12 * s;
        let y0 = -(axis + h / 2.0);
        let wl = Self::delim_width(l, h, s);
        let wr = Self::delim_width(r, h, s);
        let pad = if l == '.' { 0.0 } else { 0.05 * s };
        let mut b = LBox { w: wl + pad + bb.w + pad + wr, asc: -y0, desc: y0 + h, ..Default::default() };
        Self::draw_delim(&mut b, l, 0.0, wl, y0, h, s);
        b.place(&bb, wl + pad, 0.0, None);
        Self::draw_delim(&mut b, r, wl + pad + bb.w + pad, wr, y0, h, s);
        b
    }

    fn matrix(&self, env: Env, rows: &[Vec<Node>], st: St) -> LBox {
        let s = self.size(st);
        let cst = if env == Env::Aligned { if st == St::D { St::D } else { st } } else if st == St::D { St::T } else { st };
        let cells: Vec<Vec<LBox>> = rows.iter().map(|r| r.iter().map(|c| self.node(c, cst)).collect()).collect();
        let ncol = cells.iter().map(|r| r.len()).max().unwrap_or(0);
        let mut colw = vec![0.0f32; ncol];
        for r in &cells {
            for (j, c) in r.iter().enumerate() { colw[j] = colw[j].max(c.w); }
        }
        let (colsep, rowgap) = match env {
            Env::Aligned => (0.0, 0.42 * s),
            Env::Cases => (1.0 * s, 0.3 * s),
            _ => (0.9 * s, 0.26 * s),
        };
        let mut xs = vec![0.0f32; ncol];
        let mut x = 0.0;
        for j in 0..ncol {
            if j > 0 {
                x += if env == Env::Aligned { if j % 2 == 0 { 1.6 * s } else { 0.0 } } else { colsep };
            }
            xs[j] = x;
            x += colw[j];
        }
        let width = x;
        let heights: Vec<(f32, f32)> = cells.iter().map(|r| {
            let a = r.iter().map(|c| c.asc).fold(0.70 * s, f32::max);
            let d = r.iter().map(|c| c.desc).fold(0.26 * s, f32::max);
            (a, d)
        }).collect();
        let total: f32 = heights.iter().map(|(a, d)| a + d).sum::<f32>() + rowgap * (heights.len().saturating_sub(1)) as f32;
        let axis = 0.25 * s;
        let top = -(axis + total / 2.0);
        let mut inner = LBox { w: width, asc: -top, desc: total + top, ..Default::default() };
        let mut y = top;
        for (i, r) in cells.iter().enumerate() {
            let (a, d) = heights[i];
            let base = y + a;
            for (j, c) in r.iter().enumerate() {
                let align = match env {
                    Env::Aligned => if j % 2 == 0 { 1.0 } else { 0.0 },
                    Env::Cases => 0.0,
                    _ => 0.5,
                };
                // in aligned, the left column of each pair is right-aligned; relation spacing
                // across the & is restored by the leading space of the right cell
                let dx = xs[j] + (colw[j] - c.w) * align;
                let lead = if env == Env::Aligned && j % 2 == 1 { self.lead_space(&rows[i][j], cst) } else { 0.0 };
                inner.place(c, dx + lead, base, None);
                if lead > 0.0 && j + 1 == r.len() { inner.w = inner.w.max(dx + lead + c.w); }
            }
            y = base + d + rowgap;
        }
        if env == Env::Aligned {
            // make room for the relation spacing added above
            inner.w += 0.3 * s;
        }
        match env {
            Env::Bmatrix => self.delimited(inner, '[', ']', s),
            Env::Pmatrix => self.delimited(inner, '(', ')', s),
            Env::Vmatrix => self.delimited(inner, '|', '|', s),
            Env::Cases => self.delimited(inner, '{', '.', s),
            _ => inner,
        }
    }

    /// Thick space before a cell that starts with a relation (`& = …` in aligned).
    fn lead_space(&self, cell: &Node, st: St) -> f32 {
        let first = match cell {
            Node::Group(v) => v.iter().find_map(Self::class),
            n => Self::class(n),
        };
        if first == Some(Cls::Rel) { 5.0 / 18.0 * self.size(st) } else { 0.0 }
    }
}

fn paint(painter: &egui::Painter, b: &LBox, origin: Pos2, color: Color32) {
    for (o, c, p) in &b.items {
        let col = c.unwrap_or(color);
        let at = origin + *o;
        match p {
            Prim::Text(g, baseline) => {
                painter.galley_with_override_text_color(at - vec2(0.0, *baseline), g.clone(), col);
            }
            Prim::Line(a, z, w) => {
                painter.line_segment([at + a.to_vec2(), at + z.to_vec2()], Stroke::new(*w, col));
            }
            Prim::Path(pts, w) => {
                let pts: Vec<Pos2> = pts.iter().map(|p| at + p.to_vec2()).collect();
                painter.add(Shape::line(pts, Stroke::new(*w, col)));
            }
            Prim::Dot(c, r) => {
                painter.circle_filled(at + c.to_vec2(), *r, col);
            }
        }
    }
}

fn layout(ui: &Ui, src: &str, size: f32, st: St, color: Color32) -> Result<LBox, String> {
    let nodes = parse_cached(src);
    let nodes = nodes.as_ref().as_ref().map_err(|e| e.clone())?;
    let lay = Lay { ui, base: size, color, ui_family: FontFamily::Proportional };
    Ok(lay.list(nodes, st))
}

fn show_box(ui: &mut Ui, b: &LBox, color: Color32) -> egui::Response {
    let pad = 2.0;
    let (rect, resp) = ui.allocate_exact_size(vec2(b.w.ceil() + 1.0, (b.asc + b.desc + 2.0 * pad).ceil()), Sense::click());
    if ui.is_rect_visible(rect) {
        paint(ui.painter(), b, pos2(rect.left(), rect.top() + pad + b.asc), color);
    }
    resp
}

/// Typeset a display-style equation (shrunk to fit the available width if needed).
pub fn display(ui: &mut Ui, src: &str, size: f32) -> egui::Response {
    equation(ui, src, size, true)
}

/// Typeset an equation in text style (inline-size fractions).
pub fn inline(ui: &mut Ui, src: &str, size: f32) -> egui::Response {
    equation(ui, src, size, false)
}

fn equation(ui: &mut Ui, src: &str, size: f32, disp: bool) -> egui::Response {
    let color = ui.visuals().text_color();
    let st = if disp { St::D } else { St::T };
    match layout(ui, src, size, st, color) {
        Ok(mut b) => {
            let avail = ui.available_width();
            if b.w > avail && avail > 60.0 {
                let f = (avail / b.w).max(0.55);
                if let Ok(b2) = layout(ui, src, size * f, st, color) { b = b2; }
            }
            // the LaTeX source on right-click (a tooltip would cover the plots below)
            let r = show_box(ui, &b, color);
            r.context_menu(|ui| {
                if ui.button("📋 Copy LaTeX").clicked() {
                    ui.ctx().copy_text(src.to_string());
                    ui.close();
                }
                ui.label(egui::RichText::new(src).monospace().small().weak());
            });
            r
        }
        Err(e) => ui.colored_label(super::theme::pal().bad, format!("TeX error ({e}): {src}")),
    }
}

/// Is an equation-list line prose (with inline `$…$` math) rather than a display equation?
/// Prose lines contain `$` or end with a colon.
pub fn is_prose(s: &str) -> bool {
    s.contains('$') || s.trim_end().ends_with(':')
}

/// Prose with inline `$…$` math, wrapped to the available width. `\$` is a literal dollar.
pub fn rich(ui: &mut Ui, s: &str, size: f32, color: Color32, strong: bool) -> egui::Response {
    rich_impl(ui, s, size, color, strong, true)
}

/// Like [`rich`] but on one line (for table cells).
pub fn rich_line(ui: &mut Ui, s: &str, size: f32, color: Color32, strong: bool) -> egui::Response {
    rich_impl(ui, s, size, color, strong, false)
}

fn rich_impl(ui: &mut Ui, s: &str, size: f32, color: Color32, strong: bool, wrap: bool) -> egui::Response {
    let family = FontFamily::Proportional;
    let lay = Lay { ui, base: size, color, ui_family: family.clone() };
    // split into text words and math chunks
    let mut pieces: Vec<(LBox, bool)> = vec![]; // (box, space_before)
    let mut in_math = false;
    let mut buf = String::new();
    let mut space_pending = false;
    let flush = |buf: &mut String, math: bool, pieces: &mut Vec<(LBox, bool)>, space_pending: &mut bool| {
        if math {
            let b = match parse_cached(buf).as_ref() {
                Ok(nodes) => lay.list(nodes, St::T),
                Err(e) => lay.text(&format!("[{e}]"), Face::Ui, size),
            };
            pieces.push((b, *space_pending));
            *space_pending = false;
        } else {
            let lead = buf.starts_with(char::is_whitespace);
            let trail = buf.ends_with(char::is_whitespace);
            for (k, w) in buf.split_whitespace().enumerate() {
                let fam = if strong && has_bold_font() { FontFamily::Name(BOLD_FAMILY.into()) } else { family.clone() };
                let galley = lay.ui.painter().layout_no_wrap(w.to_string(), FontId::new(super::common::font_px(size), fam), color);
                let baseline = galley.rows.first().and_then(|r| r.row.glyphs.first().map(|g| r.pos.y + g.pos.y)).unwrap_or(size * 0.8);
                let b = LBox { w: galley.size().x, asc: 0.72 * size, desc: 0.22 * size, items: vec![(Vec2::ZERO, None, Prim::Text(galley, baseline))], ic: 0.0 };
                pieces.push((b, k > 0 || lead || *space_pending));
                *space_pending = false;
            }
            *space_pending = trail || (buf.is_empty() && *space_pending);
        }
        buf.clear();
    };
    let mut chars = s.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '\\' && chars.peek() == Some(&'$') && !in_math {
            buf.push('$');
            chars.next();
        } else if c == '$' {
            flush(&mut buf, in_math, &mut pieces, &mut space_pending);
            in_math = !in_math;
        } else {
            buf.push(c);
        }
    }
    flush(&mut buf, in_math, &mut pieces, &mut space_pending);

    // flow into lines
    let maxw = if wrap { ui.available_width().max(80.0) } else { f32::INFINITY };
    let space = 0.28 * size;
    let mut lines: Vec<LBox> = vec![];
    let mut cur = LBox::default();
    for (b, sp) in pieces {
        let gap = if sp && cur.w > 0.0 { space } else { 0.0 };
        if cur.w > 0.0 && cur.w + gap + b.w > maxw {
            lines.push(std::mem::take(&mut cur));
        }
        let gap = if cur.w > 0.0 { gap } else { 0.0 };
        cur.place(&b, cur.w + gap, 0.0, None);
        cur.w += gap + b.w;
        cur.asc = cur.asc.max(b.asc);
        cur.desc = cur.desc.max(b.desc);
    }
    if cur.w > 0.0 || lines.is_empty() { lines.push(cur); }
    let lead = 0.18 * size;
    let total_h: f32 = lines.iter().map(|l| l.asc + l.desc).sum::<f32>() + lead * (lines.len() - 1) as f32;
    let w = lines.iter().map(|l| l.w).fold(0.0, f32::max);
    let (rect, resp) = ui.allocate_exact_size(vec2(w.ceil(), total_h.ceil()), Sense::hover());
    if ui.is_rect_visible(rect) {
        let mut y = rect.top();
        for l in &lines {
            paint(ui.painter(), l, pos2(rect.left(), y + l.asc), color);
            y += l.asc + l.desc + lead;
        }
    }
    resp
}

/// Bounding rect helper for tests/debug.
#[allow(dead_code)]
fn extent(b: &LBox) -> Rect {
    Rect::from_min_max(pos2(0.0, -b.asc), pos2(b.w, b.desc))
}

/// Paint an equation onto any painter (e.g. a canvas label), anchored by `align` at `pos`.
/// Returns the rectangle covered.
pub fn paint_at(ui: &Ui, painter: &egui::Painter, src: &str, size: f32, pos: Pos2, align: egui::Align2, color: Color32) -> Rect {
    let Ok(b) = layout(ui, src, size, St::T, color) else { return Rect::NOTHING };
    let r = align.anchor_size(pos, vec2(b.w, b.asc + b.desc));
    paint(painter, &b, pos2(r.left(), r.top() + b.asc), color);
    r
}

/// Check that a LaTeX string parses (for tests and validation).
pub fn check(src: &str) -> Result<(), String> {
    parse(src).map(|_| ())
}

/// Check every `$…$` chunk of prose, or the whole string when it has none.
pub fn check_mixed(s: &str) -> Result<(), String> {
    if is_prose(s) {
        s.split('$').skip(1).step_by(2).try_for_each(check)
    } else {
        check(s)
    }
}

// =====================================================================================
// Helpers to build TeX from numbers
// =====================================================================================

/// A number in TeX: 4 significant digits, `a\times10^{n}` for very large/small values.
pub fn num(x: f64) -> String {
    let s = crate::core::fmt_e(x);
    if s == "–" { return "\\text{–}".into(); }
    if s == "∞" { return "\\infty".into(); }
    if let Some((m, e)) = s.split_once('e') {
        let e: i32 = e.parse().unwrap_or(0);
        let m = m.trim_end_matches('0').trim_end_matches('.');
        if m == "1" { return format!("10^{{{e}}}"); }
        if m == "-1" { return format!("-10^{{{e}}}"); }
        return format!("{m}\\times10^{{{e}}}");
    }
    s
}

/// Polynomial in `var` (highest power first) as TeX.
pub fn poly(c: &[f64], var: &str) -> String {
    let n = c.len().saturating_sub(1);
    let mut out = String::new();
    for (i, &a) in c.iter().enumerate() {
        let p = n - i;
        if a.abs() < 1e-12 { continue; }
        let mag = if p > 0 && (a.abs() - 1.0).abs() < 1e-9 { String::new() } else { num(a.abs()) };
        let pw = match p { 0 => String::new(), 1 => var.to_string(), _ => format!("{var}^{{{p}}}") };
        let body = match (mag.is_empty(), pw.is_empty()) {
            (true, true) => "1".to_string(),
            (true, false) => pw,
            (false, true) => mag,
            (false, false) => if mag.contains("\\times") { format!("\\left({mag}\\right){pw}") } else { format!("{mag}\\,{pw}") },
        };
        if out.is_empty() {
            out = if a < 0.0 { format!("-{body}") } else { body };
        } else {
            out += &format!(" {} {body}", if a < 0.0 { "-" } else { "+" });
        }
    }
    if out.is_empty() { "0".into() } else { out }
}

/// `lhs = \dfrac{num(s)}{den(s)}`
pub fn tf(lhs: &str, num_c: &[f64], den_c: &[f64]) -> String {
    tf_in(lhs, num_c, den_c, "s")
}

/// [`tf`] in the variable `var` (`z` for a discrete model).
pub fn tf_in(lhs: &str, num_c: &[f64], den_c: &[f64], var: &str) -> String {
    format!("{lhs} = \\dfrac{{{}}}{{{}}}", poly(num_c, var), poly(den_c, var))
}

/// A matrix as a TeX bmatrix.
pub fn matrix(m: &nalgebra::DMatrix<f64>) -> String {
    let rows: Vec<String> = (0..m.nrows()).map(|i| (0..m.ncols()).map(|j| num(m[(i, j)])).collect::<Vec<_>>().join(" & ")).collect();
    format!("\\begin{{bmatrix}}{}\\end{{bmatrix}}", rows.join(" \\\\ "))
}

/// A column vector of symbols as a TeX bmatrix.
pub fn column(items: &[String]) -> String {
    format!("\\begin{{bmatrix}}{}\\end{{bmatrix}}", items.join(" \\\\ "))
}

/// TeX for a state/signal name such as `theta_dot`, `x2`, `omega`, `pole_angle`.
pub fn symbol(name: &str) -> String {
    let (core, dots) = if let Some(c) = name.strip_suffix("_ddot") { (c, 2) } else if let Some(c) = name.strip_suffix("_dot") { (c, 1) } else { (name, 0) };
    let greek_names = ["alpha", "beta", "gamma", "delta", "theta", "phi", "psi", "omega", "tau", "zeta", "eta", "lambda", "mu", "sigma"];
    let letter = |a: &str| if greek_names.contains(&a) { Some(format!("\\{a}")) } else if a.len() == 1 && a.is_ascii() { Some(a.to_string()) } else { None };
    // (base letter, optional subscript): the dot accent goes on the base letter only
    let (base, sub) = if let Some(l) = letter(core) {
        (l, None)
    } else if let Some(split) = core.find(|c: char| c.is_ascii_digit()).filter(|&i| i > 0 && core.is_ascii() && core[i..].chars().all(|c| c.is_ascii_digit())) {
        match letter(&core[..split]) {
            Some(l) => (l, Some(core[split..].to_string())),
            None => (format!("\\mathrm{{{}}}", core.replace('_', "\\_")), None),
        }
    } else if let Some((a, b)) = core.split_once('_').filter(|(a, _)| letter(a).is_some()) {
        (letter(a).unwrap(), Some(format!("\\mathrm{{{}}}", b.replace('_', "\\_"))))
    } else {
        (format!("\\mathrm{{{}}}", core.replace('_', "\\_")), None)
    };
    let base = match dots { 1 => format!("\\dot{{{base}}}"), 2 => format!("\\ddot{{{base}}}"), _ => base };
    match sub { Some(s) => format!("{base}_{{{s}}}"), None => base }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_common_constructs() {
        for s in [
            r"m\ddot{x} + c\dot{x} + kx = F",
            r"G(s) = \dfrac{1}{m s^{2} + c s + k}",
            r"\omega_n = \sqrt{k/m},\quad \zeta = \frac{c}{2\sqrt{km}}",
            r"\mathbf{A} = \begin{bmatrix} 0 & 1 \\ -k/m & -c/m \end{bmatrix}",
            r"\begin{aligned} (M+m)\ddot{x} + ml\cos\theta\,\ddot\theta &= F \\ ml^2\ddot\theta &= mgl\sin\theta \end{aligned}",
            r"M_p = e^{-\zeta\pi/\sqrt{1-\zeta^2}}, \quad t_s \approx \frac{4}{\zeta\omega_n}",
            r"\left( \frac{a}{b} \right)^{T} x'",
            r"\text{for } x \ge 0",
            r"\textcolor{red}{x}",
        ] {
            assert!(parse(s).is_ok(), "{s}: {:?}", parse(s).err());
        }
        assert!(parse(r"\frac{1}").is_err());
        assert!(parse(r"\unknowncommand").is_err());
        assert!(parse(r"\left( x").is_err());
    }

    /// `\text{…}` keeps its spaces (math does not); numbers still join across no space only
    #[test]
    fn text_keeps_spaces() {
        let atoms = |s: &str| -> Vec<String> {
            parse(s).unwrap().into_iter().filter_map(|n| match n { Node::Atom { text, .. } => Some(text), _ => None }).collect()
        };
        assert!(atoms(r"\text{a MIMO plant, } x").contains(&"a MIMO plant, ".to_string()));
        assert!(atoms(r"a  b").iter().all(|t| t != " "));
        assert_eq!(atoms(r"12 + 3")[0], "12");
    }

    #[test]
    fn builtin_equations_parse() {
        for sd in crate::models::systems() {
            let th = (sd.theory)(&sd.defaults());
            for e in &th.equations {
                if e.contains('$') {
                    for (k, m) in e.split('$').enumerate() {
                        if k % 2 == 1 { assert!(parse(m).is_ok(), "{}: {m}: {:?}", sd.key, parse(m).err()); }
                    }
                } else {
                    assert!(parse(e).is_ok(), "{}: {e}: {:?}", sd.key, parse(e).err());
                }
            }
        }
    }

    #[test]
    fn numbers_and_polynomials() {
        assert_eq!(num(0.00012), "1.2\\times10^{-4}");
        assert_eq!(num(2.5), "2.5");
        assert_eq!(poly(&[1.0, 0.1, -19.62], "s"), "s^{2} + 0.1\\,s - 19.62");
        assert_eq!(symbol("theta_dot"), "\\dot{\\theta}");
        assert_eq!(symbol("x2"), "x_{2}");
        assert_eq!(symbol("pole_angle"), "\\mathrm{pole\\_angle}");
        // F212: a speed's dot over the whole state name; the activation keeps its name
        assert_eq!(symbol("Shoulder_dot"), "\\dot{\\mathrm{Shoulder}}");
        assert_eq!(symbol("Motor_act"), "\\mathrm{Motor\\_act}");
        for s in [poly(&[1e-5, 2.0, 1.0], "s"), matrix(&nalgebra::DMatrix::from_row_slice(2, 2, &[1.0, -2e-7, 3.0, 4.0]))] {
            assert!(parse(&s).is_ok(), "{s}");
        }
    }
}

