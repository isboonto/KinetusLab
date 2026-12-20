//! Plots as files. One [`Figure`] (stacked panels sharing the time axis, as a Scope draws them) is
//! written as SVG or PDF (vector; Times, as a printed paper), as PNG (the SVG rendered by resvg), or as
//! a Julia script that draws the same figure with Makie, to edit it further and save it from there.

use std::fmt::Write as _;

/// A line's dash pattern.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Dash {
    #[default]
    Solid,
    Dashed,
    Dotted,
    /// MATLAB's '-.'
    DashDot,
}

/// Where a panel's legend goes.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum Legend {
    #[default]
    TopRight,
    TopLeft,
    BottomRight,
    BottomLeft,
    /// beside the axes on the right (the figure grows wider): never over the data (WP56)
    Outside,
    Hidden,
}

#[derive(Clone, Debug)]
pub struct Series {
    pub label: String,
    pub x: Vec<f64>,
    pub y: Vec<f64>,
    pub rgb: [u8; 3],
    pub dash: Dash,
    /// line width [pt]
    pub width: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Panel {
    pub ylabel: String,
    /// None: fitted to the data in the time range (5 % margin)
    pub ylim: Option<[f64; 2]>,
    pub series: Vec<Series>,
    pub legend: Legend,
}

#[derive(Clone, Debug)]
pub struct Figure {
    pub title: String,
    pub xlabel: String,
    pub xlim: [f64; 2],
    pub panels: Vec<Panel>,
    pub grid: bool,
    /// size [pt]: the width, and the height of one panel
    pub width: f64,
    pub panel_h: f64,
}

impl Default for Figure {
    fn default() -> Self {
        Figure { title: String::new(), xlabel: "t [s]".into(), xlim: [0.0, 1.0], panels: vec![], grid: true,
                 width: 432.0, panel_h: 160.0 }
    }
}

// ---------------------------------------------------------------------------------------------
// Layout (shared by SVG and PDF): points from the top left corner
// ---------------------------------------------------------------------------------------------

const TICK: f64 = 9.0;
const LABEL: f64 = 10.0;
const TITLE: f64 = 11.5;
const LEG: f64 = 9.0;

/// The width of `s` in Times at size 1 (close enough to place labels and size the legend box).
pub fn text_width(s: &str) -> f64 {
    s.chars().map(|c| match c {
        '0'..='9' | '$' => 0.5,
        '.' | ',' | ':' | ';' | ' ' | '\'' | '·' => 0.25,
        '-' | '(' | ')' | '[' | ']' | '/' => 0.333,
        '−' | '+' | '=' | '<' | '>' | '°' => 0.56,
        'i' | 'j' | 'l' | 't' | 'f' | 'r' => 0.3,
        'm' | 'w' | 'M' | 'W' => 0.8,
        'A'..='Z' => 0.68,
        'a'..='z' => 0.46,
        _ => 0.55,
    }).sum()
}

/// Round axis ticks over [lo, hi]: about five, at 1, 2 or 5 × 10ⁿ, and the decimals to print them.
pub fn ticks(lo: f64, hi: f64) -> (Vec<f64>, usize) {
    if !(hi > lo) || !lo.is_finite() || !hi.is_finite() {
        return (vec![lo], 0);
    }
    let raw = (hi - lo) / 5.0;
    let e = raw.log10().floor();
    let p = 10f64.powf(e);
    let step = [1.0, 2.0, 5.0, 10.0].into_iter().map(|m| m * p).find(|s| *s >= raw * 0.999).unwrap_or(10.0 * p);
    let dec = if step >= 1.0 { 0 } else { (-step.log10().floor()) as usize + usize::from((step / 10f64.powf(step.log10().floor()) - 2.5).abs() < 0.1) };
    let first = (lo / step - 1e-9).ceil() as i64;
    let last = (hi / step + 1e-9).floor() as i64;
    ((first..=last).map(|k| k as f64 * step).collect(), dec)
}

fn tick_text(v: f64, dec: usize, minus: &str) -> String {
    let s = format!("{:.*}", dec, if v.abs() < 1e-12 { 0.0 } else { v });
    match s.strip_prefix('-') {
        Some(r) => format!("{minus}{r}"),
        None => s,
    }
}

/// The y range of a panel: as set, else the data in the time range with 5 % margins.
pub fn y_range(p: &Panel, xlim: [f64; 2]) -> [f64; 2] {
    if let Some(l) = p.ylim.filter(|l| l[1] > l[0]) {
        return l;
    }
    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
    for s in &p.series {
        for (x, y) in s.x.iter().zip(&s.y) {
            if *x >= xlim[0] && *x <= xlim[1] && y.is_finite() {
                lo = lo.min(*y);
                hi = hi.max(*y);
            }
        }
    }
    if lo > hi {
        return [-1.0, 1.0];
    }
    let pad = if hi - lo > 1e-12 { 0.05 * (hi - lo) } else { 0.1 * lo.abs().max(1.0) };
    [lo - pad, hi + pad]
}

#[derive(Clone, Copy)]
enum Anchor {
    Start,
    Middle,
    End,
}

/// Drawing commands, the same for SVG and PDF.
trait Pen {
    fn line(&mut self, pts: &[[f64; 2]], rgb: [u8; 3], width: f64, dash: Dash);
    fn rect(&mut self, r: [f64; 4], fill: Option<[u8; 3]>, stroke: Option<([u8; 3], f64)>);
    fn text(&mut self, at: [f64; 2], size: f64, anchor: Anchor, vertical: bool, bold: bool, rgb: [u8; 3], s: &str);
    fn clip(&mut self, r: Option<[f64; 4]>);
    fn minus(&self) -> &'static str;
}

/// The figure's size [pt] and where its panels go.
struct Layout {
    w: f64,
    h: f64,
    left: f64,
    right: f64,
    top: f64,
    ph: f64,
    gap: f64,
}

fn layout(f: &Figure) -> Layout {
    let n = f.panels.len().max(1) as f64;
    // room for the widest tick label and the rotated y label
    let wide = f.panels.iter().map(|p| {
        let r = y_range(p, f.xlim);
        let (t, d) = ticks(r[0], r[1]);
        t.iter().map(|v| text_width(&tick_text(*v, d, "−")) * TICK).fold(0.0, f64::max)
    }).fold(0.0, f64::max);
    let has_y = f.panels.iter().any(|p| !p.ylabel.is_empty());
    let left = 8.0 + if has_y { LABEL + 6.0 } else { 0.0 } + wide + 6.0;
    let top = if f.title.is_empty() { 8.0 } else { 8.0 + TITLE + 8.0 };
    let gap = 10.0;
    let bottom = 6.0 + TICK + 4.0 + if f.xlabel.is_empty() { 0.0 } else { LABEL + 6.0 };
    let h = top + n * f.panel_h + (n - 1.0) * gap + bottom;
    // a legend outside the axes: the figure keeps its width and the axes give up the room
    let out = f.panels.iter().filter(|p| p.legend == Legend::Outside).map(legend_width).fold(0.0, f64::max);
    let right = if out > 0.0 { 12.0 + out + 6.0 } else { 12.0 };
    Layout { w: f.width, h, left, right, top, ph: f.panel_h, gap }
}

/// The width of a panel's legend box [pt].
fn legend_width(p: &Panel) -> f64 {
    8.0 + 20.0 + 5.0 + p.series.iter().filter(|s| !s.label.is_empty()).map(|s| tex_width(&tex_label(&s.label), LEG)).fold(0.0, f64::max) + 8.0
}

fn draw(f: &Figure, pen: &mut dyn Pen) {
    let l = layout(f);
    let ink = [0, 0, 0];
    let grey = [110, 110, 110];
    let (x0, x1) = (l.left, l.w - l.right);
    let [t0, t1] = if f.xlim[1] > f.xlim[0] { f.xlim } else { [f.xlim[0], f.xlim[0] + 1.0] };
    let sx = |t: f64| x0 + (t - t0) / (t1 - t0) * (x1 - x0);
    if !f.title.is_empty() {
        pen.text([(x0 + x1) / 2.0, 8.0 + TITLE * 0.8], TITLE, Anchor::Middle, false, true, ink, &tex_label(&f.title));
    }
    let (xt, xd) = ticks(t0, t1);
    let np = f.panels.len();
    for (k, p) in f.panels.iter().enumerate() {
        let y0 = l.top + k as f64 * (l.ph + l.gap);
        let y1 = y0 + l.ph;
        let [lo, hi] = y_range(p, [t0, t1]);
        let sy = |v: f64| y1 - (v - lo) / (hi - lo) * (y1 - y0);
        let (yt, yd) = ticks(lo, hi);
        if f.grid {
            for t in &xt {
                pen.line(&[[sx(*t), y0], [sx(*t), y1]], [225, 225, 225], 0.5, Dash::Solid);
            }
            for v in &yt {
                pen.line(&[[x0, sy(*v)], [x1, sy(*v)]], [225, 225, 225], 0.5, Dash::Solid);
            }
        }
        // the data, clipped to the panel
        pen.clip(Some([x0, y0, x1 - x0, y1 - y0]));
        for s in &p.series {
            let pts: Vec<[f64; 2]> = s.x.iter().zip(&s.y).filter(|(x, y)| x.is_finite() && y.is_finite())
                .map(|(x, y)| [sx(*x), sy(*y)]).collect();
            if pts.len() > 1 {
                pen.line(&pts, s.rgb, s.width, s.dash);
            }
        }
        pen.clip(None);
        pen.rect([x0, y0, x1 - x0, y1 - y0], None, Some((ink, 0.7)));
        // ticks: inside, as in a journal figure
        for t in &xt {
            pen.line(&[[sx(*t), y1], [sx(*t), y1 - 3.5]], ink, 0.6, Dash::Solid);
            pen.line(&[[sx(*t), y0], [sx(*t), y0 + 3.5]], ink, 0.6, Dash::Solid);
            if k + 1 == np {
                pen.text([sx(*t), y1 + 4.0 + TICK * 0.8], TICK, Anchor::Middle, false, false, ink, &tick_text(*t, xd, pen.minus()));
            }
        }
        for v in &yt {
            pen.line(&[[x0, sy(*v)], [x0 + 3.5, sy(*v)]], ink, 0.6, Dash::Solid);
            pen.line(&[[x1, sy(*v)], [x1 - 3.5, sy(*v)]], ink, 0.6, Dash::Solid);
            pen.text([x0 - 4.0, sy(*v) + TICK * 0.32], TICK, Anchor::End, false, false, ink, &tick_text(*v, yd, pen.minus()));
        }
        if !p.ylabel.is_empty() {
            pen.text([8.0 + LABEL * 0.8, (y0 + y1) / 2.0], LABEL, Anchor::Middle, true, false, ink, &tex_label(&p.ylabel));
        }
        if k + 1 == np && !f.xlabel.is_empty() {
            pen.text([(x0 + x1) / 2.0, y1 + 4.0 + TICK + 6.0 + LABEL * 0.8], LABEL, Anchor::Middle, false, false, ink, &tex_label(&f.xlabel));
        }
        // the legend: a line sample and the label per series, in a box in a corner
        let items: Vec<&Series> = p.series.iter().filter(|s| !s.label.is_empty()).collect();
        if p.legend != Legend::Hidden && !items.is_empty() {
            let row = LEG + 4.0;
            let bw = legend_width(p);
            let bh = 6.0 + row * items.len() as f64 + 2.0;
            let bx = match p.legend { Legend::TopLeft | Legend::BottomLeft => x0 + 6.0, Legend::Outside => x1 + 6.0, _ => x1 - 6.0 - bw };
            let by = match p.legend { Legend::BottomLeft | Legend::BottomRight => y1 - 6.0 - bh, _ => y0 + 6.0 };
            pen.rect([bx, by, bw, bh], Some([255, 255, 255]), Some((grey, 0.5)));
            for (i, s) in items.iter().enumerate() {
                let yy = by + 6.0 + row * i as f64 + row / 2.0 - 1.0;
                pen.line(&[[bx + 8.0, yy], [bx + 28.0, yy]], s.rgb, s.width.min(2.5), s.dash);
                pen.text([bx + 33.0, yy + LEG * 0.33], LEG, Anchor::Start, false, false, ink, &tex_label(&s.label));
            }
        }
    }
}

// ---------------------------------------------------------------------------------------------
// LaTeX labels (titles, axis labels and legends are LaTeX by default; user note 2026-12-13)
// ---------------------------------------------------------------------------------------------

const GREEK: [&str; 24] = ["alpha", "beta", "gamma", "delta", "epsilon", "zeta", "eta", "theta", "iota", "kappa", "lambda",
                           "mu", "nu", "xi", "pi", "rho", "sigma", "tau", "upsilon", "phi", "chi", "psi", "omega", "varphi"];
const GREEK_UP: [&str; 10] = ["Gamma", "Delta", "Theta", "Lambda", "Xi", "Pi", "Sigma", "Phi", "Psi", "Omega"];
/// Subscript tags kept as a subscript after a word: Error_MPC → Error_MPC with MPC lowered.
const TAGS: [&str; 8] = ["ref", "des", "max", "min", "d", "dot", "ss", "0"];

/// A variable: one letter (x, F, θ) or a Greek name (theta, Omega), then digits (x1, q12).
fn as_var(w: &str) -> Option<String> {
    let head: String = w.chars().take_while(|c| !c.is_ascii_digit()).collect();
    let digits = &w[head.len()..];
    if !digits.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let sym = if head.chars().count() == 1 && head.chars().all(char::is_alphabetic) {
        head.clone()
    } else if GREEK.contains(&head.as_str()) || GREEK_UP.contains(&head.as_str()) {
        format!("\\{head}")
    } else {
        return None;
    };
    Some(if digits.is_empty() { sym } else { format!("{sym}_{{{digits}}}") })
}

/// A subscript tag after a word: upper case or digits (MPC, 2), a known tag (ref, max), or, as the
/// last part only, a short lower-case word (Error_tube: 2 to 4 letters); a longer word (position,
/// steering) or an inner one (Off_path_MPC) stays a word.
fn tag_like(s: &str, last: bool) -> bool {
    !s.is_empty() && (s.chars().all(|c| c.is_ascii_uppercase() || c.is_ascii_digit()) || TAGS.contains(&s)
        || (last && (2..=4).contains(&s.chars().count()) && s.chars().all(|c| c.is_ascii_lowercase())))
}

fn tex_word(w: &str) -> String {
    let segs: Vec<&str> = w.split('_').filter(|s| !s.is_empty()).collect();
    let Some((base, rest)) = segs.split_first() else { return w.to_string() };
    if let Some(v) = as_var(base) {
        if rest.is_empty() {
            return format!("${v}$");
        }
        // x1_ref → x_{1,ref}: the variable's digits and the rest in one subscript
        let (sym, mut sub) = match v.split_once("_{") {
            Some((s, d)) => (s.to_string(), vec![d.trim_end_matches('}').to_string()]),
            None => (v, vec![]),
        };
        sub.extend(rest.iter().map(|r| if r.chars().all(|c| c.is_ascii_digit()) { r.to_string() } else { format!("\\mathrm{{{r}}}") }));
        return format!("${sym}_{{{}}}$", sub.join(","));
    }
    // a word: the trailing tags (MPC, 1, ref) as a subscript, the other parts as words
    let ntag = rest.iter().rev().enumerate().take_while(|(k, r)| tag_like(r, *k == 0)).count();
    let (mid, tags) = rest.split_at(rest.len() - ntag);
    let mut out = base.to_string();
    for m in mid {
        out.push(' ');
        out += &match as_var(m) {
            Some(v) => format!("${v}$"),
            None => m.to_string(),
        };
    }
    if !tags.is_empty() {
        out += &format!("$_{{\\mathrm{{{}}}}}$", tags.join(","));
    }
    out
}

/// A plain label as LaTeX (the text outside `$…$` stays upright text): `Error_MPC [m]` →
/// `Error$_{\mathrm{MPC}}$ [m]`, `y_tube` → `$y_{\mathrm{tube}}$`, `theta1` → `$\theta_{1}$`,
/// `t [s]` → `$t$ [s]`, `Lane_position` → `Lane position`. A label with `$` in it is LaTeX already.
pub fn tex_label(s: &str) -> String {
    if s.contains('$') || s.is_empty() {
        return s.to_string();
    }
    let (name, unit) = match s.rfind(" [") {
        Some(i) if s.ends_with(']') => (&s[..i], &s[i..]),
        _ => (s, ""),
    };
    // a name ends at the first sign that is not a letter, digit or _: v_C(t) → $v_{\mathrm{C}}$(t), not a
    // subscript C(t) (Simscape review L6)
    let words: Vec<String> = name.split(' ').map(|w| {
        let i = w.find(|c: char| !(c.is_alphanumeric() || c == '_')).unwrap_or(w.len());
        format!("{}{}", tex_word(&w[..i]), &w[i..])
    }).collect();
    format!("{}{unit}", words.join(" "))
}

/// A label as a Julia string literal: `L"…"` (LaTeXStrings: backslashes as typed) when it has math.
pub fn jl_label(s: &str) -> String {
    let t = tex_label(s);
    if t.contains('$') { format!("L\"{}\"", t.replace('"', "\\\"")) } else { jl_str(&t) }
}

/// A piece of a label as drawn: its text, italic (math letters), and raised or lowered.
#[derive(Clone, Debug, PartialEq)]
struct Run {
    text: String,
    italic: bool,
    /// -1 subscript, 0 the line, 1 superscript
    shift: i8,
}

fn greek_char(name: &str) -> Option<char> {
    let lower = "αβγδεζηθικλμνξπρστυφχψω";
    if let Some(i) = GREEK[..23].iter().position(|g| *g == name) {
        return lower.chars().nth(i);
    }
    if name == "varphi" {
        return Some('φ');
    }
    GREEK_UP.iter().position(|g| *g == name).and_then(|i| "ΓΔΘΛΞΠΣΦΨΩ".chars().nth(i))
}

/// A LaTeX label as runs of text (the little LaTeX the labels use: math letters italic, \mathrm,
/// Greek letters, _ and ^ with or without braces, \, \; spaces); other commands are shown by name.
fn tex_runs(s: &str) -> Vec<Run> {
    fn push(out: &mut Vec<Run>, c: &str, italic: bool, shift: i8) {
        match out.last_mut() {
            Some(r) if r.italic == italic && r.shift == shift => r.text.push_str(c),
            _ => out.push(Run { text: c.to_string(), italic, shift }),
        }
    }
    // math: chars → runs; `upright` inside \mathrm
    fn math(cs: &[char], i: &mut usize, end: Option<char>, upright: bool, shift: i8, out: &mut Vec<Run>) {
        while *i < cs.len() {
            let c = cs[*i];
            if Some(c) == end {
                *i += 1;
                return;
            }
            *i += 1;
            match c {
                '\\' => {
                    let name: String = cs[*i..].iter().take_while(|c| c.is_ascii_alphabetic()).collect();
                    *i += name.chars().count();
                    if name.is_empty() {
                        // \, \; \: \! and \_ \{ \}
                        if let Some(n) = cs.get(*i) {
                            *i += 1;
                            match n {
                                ',' | ';' | ':' | ' ' => push(out, " ", false, shift),
                                '!' => {}
                                o => push(out, &o.to_string(), false, shift),
                            }
                        }
                    } else if name == "mathrm" || name == "text" || name == "textrm" || name == "mathit" {
                        if cs.get(*i) == Some(&'{') {
                            *i += 1;
                            math(cs, i, Some('}'), name != "mathit", shift, out);
                        }
                    } else if let Some(g) = greek_char(&name) {
                        push(out, &g.to_string(), !upright && g.is_lowercase(), shift);
                    } else {
                        let sym = match name.as_str() {
                            "circ" => "°", "cdot" => "·", "times" => "×", "pm" => "±", "infty" => "∞", "partial" => "∂",
                            "leq" | "le" => "≤", "geq" | "ge" => "≥", "approx" => "≈", "quad" => "  ", _ => "",
                        };
                        push(out, if sym.is_empty() { &name } else { sym }, false, shift);
                    }
                }
                '_' | '^' => {
                    let sh = if c == '_' { -1 } else { 1 };
                    if cs.get(*i) == Some(&'{') {
                        *i += 1;
                        math(cs, i, Some('}'), upright, sh, out);
                    } else if *i < cs.len() {
                        // one character (or one command)
                        let mut one = vec![];
                        let mut j = *i;
                        if cs[j] == '\\' {
                            j += 1;
                            while j < cs.len() && cs[j].is_ascii_alphabetic() {
                                j += 1;
                            }
                        } else {
                            j += 1;
                        }
                        one.extend_from_slice(&cs[*i..j]);
                        *i = j;
                        let mut k = 0;
                        math(&one, &mut k, None, upright, sh, out);
                    }
                }
                '{' => math(cs, i, Some('}'), upright, shift, out),
                ' ' => {}
                c if c.is_alphabetic() && !upright => push(out, &c.to_string(), true, shift),
                '-' => push(out, "−", false, shift),
                c => push(out, &c.to_string(), false, shift),
            }
        }
    }
    let mut out = vec![];
    let cs: Vec<char> = s.chars().collect();
    let mut i = 0;
    while i < cs.len() {
        if cs[i] == '$' {
            i += 1;
            math(&cs, &mut i, Some('$'), false, 0, &mut out);
        } else {
            push(&mut out, &cs[i].to_string(), false, 0);
            i += 1;
        }
    }
    out
}

/// The size of a run: smaller when raised or lowered.
fn run_size(r: &Run, size: f64) -> f64 {
    if r.shift == 0 { size } else { 0.72 * size }
}

/// The width of a LaTeX label at `size`.
fn tex_width(s: &str, size: f64) -> f64 {
    tex_runs(s).iter().map(|r| text_width(&r.text) * run_size(r, size)).sum()
}

// ---------------------------------------------------------------------------------------------
// SVG
// ---------------------------------------------------------------------------------------------

struct Svg {
    s: String,
    clips: usize,
    open_clip: bool,
}

fn esc(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

fn dash_svg(d: Dash, w: f64) -> String {
    match d {
        Dash::Solid => String::new(),
        Dash::Dashed => format!(" stroke-dasharray=\"{:.1} {:.1}\"", 4.0 * w.max(1.0), 2.5 * w.max(1.0)),
        Dash::Dotted => format!(" stroke-dasharray=\"0.1 {:.1}\" stroke-linecap=\"round\"", 2.2 * w.max(1.0)),
        Dash::DashDot => {
            let u = w.max(1.0);
            format!(" stroke-dasharray=\"{:.1} {:.1} 0.1 {:.1}\" stroke-linecap=\"round\"", 4.0 * u, 2.0 * u, 2.0 * u)
        }
    }
}

impl Pen for Svg {
    fn line(&mut self, pts: &[[f64; 2]], rgb: [u8; 3], width: f64, dash: Dash) {
        let mut d = String::with_capacity(pts.len() * 14);
        for (i, p) in pts.iter().enumerate() {
            let _ = write!(d, "{}{:.2},{:.2}", if i == 0 { "M" } else { " L" }, p[0], p[1]);
        }
        let _ = writeln!(self.s, "<path d=\"{d}\" fill=\"none\" stroke=\"rgb({},{},{})\" stroke-width=\"{width:.2}\" stroke-linejoin=\"round\"{}/>",
                         rgb[0], rgb[1], rgb[2], dash_svg(dash, width));
    }
    fn rect(&mut self, r: [f64; 4], fill: Option<[u8; 3]>, stroke: Option<([u8; 3], f64)>) {
        let f = fill.map_or("none".to_string(), |c| format!("rgb({},{},{})", c[0], c[1], c[2]));
        let s = stroke.map_or(String::new(), |(c, w)| format!(" stroke=\"rgb({},{},{})\" stroke-width=\"{w:.2}\"", c[0], c[1], c[2]));
        let _ = writeln!(self.s, "<rect x=\"{:.2}\" y=\"{:.2}\" width=\"{:.2}\" height=\"{:.2}\" fill=\"{f}\"{s}/>", r[0], r[1], r[2], r[3]);
    }
    fn text(&mut self, at: [f64; 2], size: f64, anchor: Anchor, vertical: bool, bold: bool, rgb: [u8; 3], s: &str) {
        let a = match anchor { Anchor::Start => "start", Anchor::Middle => "middle", Anchor::End => "end" };
        let rot = if vertical { format!(" transform=\"rotate(-90 {:.2} {:.2})\"", at[0], at[1]) } else { String::new() };
        let w = if bold { " font-weight=\"bold\"" } else { "" };
        // the label's LaTeX as runs: italic math letters, sub- and superscripts (dy moves the baseline)
        let mut body = String::new();
        let mut off = 0.0;
        for r in tex_runs(s) {
            let want = -0.3 * size * r.shift as f64;
            let dy = if (want - off).abs() > 1e-9 { format!(" dy=\"{:.2}\"", want - off) } else { String::new() };
            off = want;
            let it = if r.italic { " font-style=\"italic\"" } else { "" };
            let fs = if r.shift != 0 { format!(" font-size=\"{:.2}\"", run_size(&r, size)) } else { String::new() };
            let _ = write!(body, "<tspan{it}{fs}{dy}>{}</tspan>", esc(&r.text));
        }
        let _ = writeln!(self.s, "<text x=\"{:.2}\" y=\"{:.2}\" font-size=\"{size}\" text-anchor=\"{a}\" fill=\"rgb({},{},{})\"{w}{rot}>{body}</text>",
                         at[0], at[1], rgb[0], rgb[1], rgb[2]);
    }
    fn clip(&mut self, r: Option<[f64; 4]>) {
        if self.open_clip {
            self.s.push_str("</g>\n");
            self.open_clip = false;
        }
        if let Some(r) = r {
            self.clips += 1;
            let _ = writeln!(self.s, "<clipPath id=\"c{}\"><rect x=\"{:.2}\" y=\"{:.2}\" width=\"{:.2}\" height=\"{:.2}\"/></clipPath>\n<g clip-path=\"url(#c{})\">",
                             self.clips, r[0], r[1], r[2], r[3], self.clips);
            self.open_clip = true;
        }
    }
    fn minus(&self) -> &'static str {
        "−"
    }
}

/// The figure as SVG (sizes in pt).
pub fn to_svg(f: &Figure) -> String {
    let l = layout(f);
    let mut pen = Svg { s: String::new(), clips: 0, open_clip: false };
    let _ = writeln!(pen.s, "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{:.0}pt\" height=\"{:.0}pt\" viewBox=\"0 0 {:.2} {:.2}\" \
                             font-family=\"'CMU Serif', 'Latin Modern Roman', 'Times New Roman', Times, serif\">", l.w, l.h, l.w, l.h);
    let _ = writeln!(pen.s, "<rect width=\"100%\" height=\"100%\" fill=\"white\"/>");
    draw(f, &mut pen);
    pen.s.push_str("</svg>\n");
    pen.s
}

/// The figure as PNG at `scale` pixels per point (the SVG drawn by resvg, with the system's fonts).
pub fn to_png(f: &Figure, scale: f32) -> Result<Vec<u8>, String> {
    use resvg::{tiny_skia, usvg};
    let mut opt = usvg::Options::default();
    opt.fontdb_mut().load_system_fonts();
    let tree = usvg::Tree::from_str(&to_svg(f), &opt).map_err(|e| e.to_string())?;
    let size = tree.size().to_int_size().scale_by(scale).ok_or("the figure is empty")?;
    let mut pm = tiny_skia::Pixmap::new(size.width(), size.height()).ok_or("the figure is too large")?;
    pm.fill(tiny_skia::Color::WHITE);
    resvg::render(&tree, tiny_skia::Transform::from_scale(scale, scale), &mut pm.as_mut());
    pm.encode_png().map_err(|e| e.to_string())
}

// ---------------------------------------------------------------------------------------------
// PDF (one page, vector, the standard Times fonts in WinAnsi encoding)
// ---------------------------------------------------------------------------------------------

struct Pdf {
    s: Vec<u8>,
    h: f64,
    clipped: bool,
}

/// A character in WinAnsi (Windows-1252), the standard fonts' encoding; Greek letters by name.
fn win_ansi(c: char, out: &mut Vec<u8>) {
    let greek = ["alpha", "beta", "gamma", "delta", "epsilon", "zeta", "eta", "theta", "iota", "kappa", "lambda", "mu",
                 "nu", "xi", "omicron", "pi", "rho", "sigma", "sigma", "tau", "upsilon", "phi", "chi", "psi", "omega"];
    let u = c as u32;
    let b = match c {
        '\x20'..='\x7e' => Some(u as u8),
        '\u{a0}'..='\u{ff}' => Some(u as u8),
        '−' | '‐' => Some(b'-'),
        '–' => Some(0x96),
        '—' => Some(0x97),
        '•' => Some(0x95),
        '…' => Some(0x85),
        '‘' => Some(0x91),
        '’' => Some(0x92),
        '“' => Some(0x93),
        '”' => Some(0x94),
        '€' => Some(0x80),
        _ => None,
    };
    match b {
        Some(b) => {
            if matches!(b, b'(' | b')' | b'\\') {
                out.push(b'\\');
            }
            out.push(b);
        }
        None if (0x3b1..=0x3c9).contains(&u) => out.extend_from_slice(greek[(u - 0x3b1) as usize].as_bytes()),
        None if (0x391..=0x3a9).contains(&u) => {
            let g = greek[(u - 0x391) as usize];
            out.extend_from_slice(g[..1].to_uppercase().as_bytes());
            out.extend_from_slice(g[1..].as_bytes());
        }
        None if c == '₀' || ('₁'..='₉').contains(&c) => out.push(b'0' + (u - 0x2080) as u8),
        None => out.push(b'?'),
    }
}

impl Pdf {
    fn y(&self, y: f64) -> f64 {
        self.h - y
    }
    fn put(&mut self, s: &str) {
        self.s.extend_from_slice(s.as_bytes());
    }
}

impl Pen for Pdf {
    fn line(&mut self, pts: &[[f64; 2]], rgb: [u8; 3], width: f64, dash: Dash) {
        let c = |v: u8| v as f64 / 255.0;
        let d = match dash {
            Dash::Solid => "[] 0 d 0 J".to_string(),
            Dash::Dashed => format!("[{:.1} {:.1}] 0 d 0 J", 4.0 * width.max(1.0), 2.5 * width.max(1.0)),
            Dash::Dotted => format!("[0 {:.1}] 0 d 1 J", 2.2 * width.max(1.0)),
            Dash::DashDot => {
                let u = width.max(1.0);
                format!("[{:.1} {:.1} 0 {:.1}] 0 d 1 J", 4.0 * u, 2.0 * u, 2.0 * u)
            }
        };
        let mut s = format!("{:.3} {:.3} {:.3} RG {width:.2} w 1 j {d}\n", c(rgb[0]), c(rgb[1]), c(rgb[2]));
        for (i, p) in pts.iter().enumerate() {
            let _ = writeln!(s, "{:.2} {:.2} {}", p[0], self.y(p[1]), if i == 0 { "m" } else { "l" });
        }
        s.push_str("S\n");
        self.put(&s);
    }
    fn rect(&mut self, r: [f64; 4], fill: Option<[u8; 3]>, stroke: Option<([u8; 3], f64)>) {
        let c = |v: u8| v as f64 / 255.0;
        let mut s = String::new();
        if let Some(f) = fill {
            let _ = write!(s, "{:.3} {:.3} {:.3} rg ", c(f[0]), c(f[1]), c(f[2]));
        }
        if let Some((k, w)) = stroke {
            let _ = write!(s, "{:.3} {:.3} {:.3} RG {w:.2} w [] 0 d ", c(k[0]), c(k[1]), c(k[2]));
        }
        let op = match (fill.is_some(), stroke.is_some()) { (true, true) => "B", (true, false) => "f", (false, true) => "S", _ => "n" };
        let _ = writeln!(s, "{:.2} {:.2} {:.2} {:.2} re {op}", r[0], self.y(r[1] + r[3]), r[2], r[3]);
        self.put(&s);
    }
    fn text(&mut self, at: [f64; 2], size: f64, anchor: Anchor, vertical: bool, bold: bool, rgb: [u8; 3], s: &str) {
        let c = |v: u8| v as f64 / 255.0;
        let w = tex_width(s, size);
        let shift = match anchor { Anchor::Start => 0.0, Anchor::Middle => w / 2.0, Anchor::End => w };
        let (x, y) = (at[0], self.y(at[1]));
        let tm = if vertical { format!("0 1 -1 0 {x:.2} {:.2}", y - shift) } else { format!("1 0 0 1 {:.2} {y:.2}", x - shift) };
        self.put(&format!("BT {:.3} {:.3} {:.3} rg {tm} Tm ", c(rgb[0]), c(rgb[1]), c(rgb[2])));
        // the label's LaTeX as runs; Greek letters in the Symbol font, math letters in Times-Italic
        const SYM: &str = "αβγδεζηθικλμνξπρστυφχψωΓΔΘΛΞΠΣΦΨΩ";
        const SYM_TO: &[u8] = b"abgdezhqiklmnxprstufcywGDQLXPSFYW";
        for r in tex_runs(s) {
            let sz = run_size(&r, size);
            let rise = 0.3 * size * r.shift as f64;
            let mut pieces: Vec<(bool, String)> = vec![];
            for ch in r.text.chars() {
                let g = SYM.contains(ch);
                match pieces.last_mut() {
                    Some((pg, t)) if *pg == g => t.push(ch),
                    _ => pieces.push((g, ch.to_string())),
                }
            }
            for (g, t) in pieces {
                let font = if g { "F5" } else { match (bold, r.italic) { (false, false) => "F1", (true, false) => "F2", (false, true) => "F3", (true, true) => "F4" } };
                self.put(&format!("/{font} {sz:.2} Tf {rise:.2} Ts ("));
                let mut b = vec![];
                for ch in t.chars() {
                    match SYM.chars().position(|x| x == ch) {
                        Some(i) if g => b.push(SYM_TO[i]),
                        _ => win_ansi(ch, &mut b),
                    }
                }
                self.s.extend_from_slice(&b);
                self.put(") Tj ");
            }
        }
        self.put("ET\n");
    }
    fn clip(&mut self, r: Option<[f64; 4]>) {
        if self.clipped {
            self.put("Q\n");
            self.clipped = false;
        }
        if let Some(r) = r {
            let s = format!("q {:.2} {:.2} {:.2} {:.2} re W n\n", r[0], self.y(r[1] + r[3]), r[2], r[3]);
            self.put(&s);
            self.clipped = true;
        }
    }
    fn minus(&self) -> &'static str {
        "−"
    }
}

/// The figure as a one-page PDF the size of the figure (vector; the standard Times fonts, italic for
/// math letters, and Symbol for Greek letters, so nothing is embedded).
pub fn to_pdf(f: &Figure) -> Vec<u8> {
    let l = layout(f);
    let mut pen = Pdf { s: vec![], h: l.h, clipped: false };
    draw(f, &mut pen);
    let content = pen.s;
    let mut out: Vec<u8> = b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n".to_vec();
    let mut offs = vec![];
    let objs: Vec<Vec<u8>> = vec![
        b"<< /Type /Catalog /Pages 2 0 R >>".to_vec(),
        b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>".to_vec(),
        format!("<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {:.2} {:.2}] /Contents 4 0 R \
                 /Resources << /Font << /F1 5 0 R /F2 6 0 R /F3 8 0 R /F4 9 0 R /F5 10 0 R >> >> >>", l.w, l.h).into_bytes(),
        [format!("<< /Length {} >>\nstream\n", content.len()).into_bytes(), content, b"\nendstream".to_vec()].concat(),
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Times-Roman /Encoding /WinAnsiEncoding >>".to_vec(),
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Times-Bold /Encoding /WinAnsiEncoding >>".to_vec(),
        format!("<< /Producer (KinetusLab {}) >>", env!("CARGO_PKG_VERSION")).into_bytes(),
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Times-Italic /Encoding /WinAnsiEncoding >>".to_vec(),
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Times-BoldItalic /Encoding /WinAnsiEncoding >>".to_vec(),
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Symbol >>".to_vec(),
    ];
    for (i, o) in objs.iter().enumerate() {
        offs.push(out.len());
        out.extend_from_slice(format!("{} 0 obj\n", i + 1).as_bytes());
        out.extend_from_slice(o);
        out.extend_from_slice(b"\nendobj\n");
    }
    let xref = out.len();
    let mut x = format!("xref\n0 {}\n0000000000 65535 f \n", objs.len() + 1);
    for o in offs {
        let _ = write!(x, "{o:010} 00000 n \n");
    }
    let _ = write!(x, "trailer\n<< /Size {} /Root 1 0 R /Info 7 0 R >>\nstartxref\n{xref}\n%%EOF\n", objs.len() + 1);
    out.extend_from_slice(x.as_bytes());
    out
}

// ---------------------------------------------------------------------------------------------
// Julia (Makie) script
// ---------------------------------------------------------------------------------------------

/// A Julia string literal.
pub fn jl_str(s: &str) -> String {
    let mut o = String::from("\"");
    for c in s.chars() {
        match c {
            '"' | '\\' | '$' => {
                o.push('\\');
                o.push(c);
            }
            '\n' => o.push_str("\\n"),
            _ => o.push(c),
        }
    }
    o.push('"');
    o
}

fn jl_num(v: f64) -> String {
    let s = format!("{v}");
    if s.contains('.') || s.contains('e') || s.contains("inf") || s.contains("NaN") { s } else { format!("{s}.0") }
}

/// The CSV the Julia script reads: t, then every series of every panel (a header row of names).
pub fn data_csv(f: &Figure) -> String {
    let t: &[f64] = f.panels.iter().flat_map(|p| p.series.iter()).map(|s| s.x.as_slice()).max_by_key(|x| x.len()).unwrap_or(&[]);
    let cols: Vec<&Series> = f.panels.iter().flat_map(|p| p.series.iter()).collect();
    // the columns carry the signals' names and units (Dyad review L6: was t,y1,y2), with no comma or
    // quote inside a name, so readdlm and spreadsheets split the row the same way
    let mut s = String::from("t [s]");
    for (i, c) in cols.iter().enumerate() {
        let name: String = c.label.chars().map(|ch| if matches!(ch, ',' | '"' | '\n' | '\r') { ';' } else { ch }).collect();
        let name = name.trim();
        if name.is_empty() { let _ = write!(s, ",y{}", i + 1); } else { let _ = write!(s, ",{name}"); }
    }
    s.push('\n');
    for (k, tk) in t.iter().enumerate() {
        // the run's clock is a sum of h: 12 significant digits drop its rounding (6, not
        // 6.000000000000338: Simscape review L8)
        let tr = if *tk != 0.0 && tk.is_finite() {
            let e = 10f64.powi(11 - tk.abs().log10().floor() as i32);
            (tk * e).round() / e
        } else { *tk };
        let _ = write!(s, "{tr}");
        for c in &cols {
            match c.y.get(k) {
                Some(v) if v.is_finite() => { let _ = write!(s, ",{v}"); }
                _ => s.push_str(",NaN"),
            }
        }
        s.push('\n');
    }
    s
}

/// A Julia script that draws `f` with Makie from `csv` (next to the script) and saves it as PDF, SVG
/// and PNG: change the labels, limits, colours or size there and run it again.
pub fn to_julia(f: &Figure, csv: &str, stem: &str, source: &str) -> String {
    let mut s = String::new();
    let _ = writeln!(s, "# {}", if f.title.is_empty() { stem } else { &f.title });
    let _ = writeln!(s, "# {source}");
    let _ = writeln!(s, "# Run it (F5) to draw the figure; change anything below (labels, limits, colours, line styles,");
    let _ = writeln!(s, "# size) and run it again. The last lines save it as PDF, SVG and PNG next to this script.");
    s.push_str("using GLMakie, CairoMakie        # GLMakie: the window; CairoMakie: the PDF and SVG files\n");
    s.push_str("using DelimitedFiles\nGLMakie.activate!()\nset_theme!(theme_latexfonts())\n\n");
    let _ = writeln!(s, "data = readdlm(joinpath(@__DIR__, {}), ',', Float64; header = true)[1]", jl_str(csv));
    s.push_str("t = data[:, 1]\n\n");
    let n = f.panels.len().max(1);
    let h = (f.panel_h * n as f64 + if f.title.is_empty() { 50.0 } else { 75.0 }).round();
    let _ = writeln!(s, "fig = Figure(size = ({}, {h}))", f.width.round());
    let row0 = if f.title.is_empty() { 1 } else {
        let _ = writeln!(s, "Label(fig[1, 1], {}, fontsize = 16, font = :bold, tellwidth = false)", jl_label(&f.title));
        2
    };
    let col = |c: [u8; 3]| format!("RGBf({:.3}, {:.3}, {:.3})", c[0] as f64 / 255.0, c[1] as f64 / 255.0, c[2] as f64 / 255.0);
    let mut k = 1;
    for (i, p) in f.panels.iter().enumerate() {
        let last = i + 1 == f.panels.len();
        let _ = writeln!(s, "\nax{} = Axis(fig[{}, 1], ylabel = {}{}{})", i + 1, row0 + i, jl_label(&p.ylabel),
                         if last { format!(", xlabel = {}", jl_label(&f.xlabel)) } else { String::new() },
                         if f.grid { "" } else { ", xgridvisible = false, ygridvisible = false" });
        for se in &p.series {
            k += 1;
            let ls = match se.dash {
                Dash::Solid => "",
                Dash::Dashed => ", linestyle = :dash",
                Dash::Dotted => ", linestyle = :dot",
                Dash::DashDot => ", linestyle = :dashdot",
            };
            let _ = writeln!(s, "lines!(ax{}, t, data[:, {k}], label = {}, color = {}, linewidth = {}{ls})",
                             i + 1, jl_label(&se.label), col(se.rgb), jl_num((se.width * 10.0).round() / 10.0));
        }
        let pos = match p.legend { Legend::TopRight => Some(":rt"), Legend::TopLeft => Some(":lt"), Legend::BottomRight => Some(":rb"),
                                   Legend::BottomLeft => Some(":lb"), Legend::Outside | Legend::Hidden => None };
        if p.legend == Legend::Outside && p.series.iter().any(|s| !s.label.is_empty()) {
            let _ = writeln!(s, "Legend(fig[{}, 2], ax{}, framevisible = false)   # beside the axes: never over the data", row0 + i, i + 1);
        }
        if let Some(pos) = pos.filter(|_| !p.series.is_empty()) {
            let _ = writeln!(s, "axislegend(ax{}, position = {pos}, framevisible = true)", i + 1);
        }
        if let Some(l) = p.ylim {
            let _ = writeln!(s, "ylims!(ax{}, {}, {})", i + 1, jl_num(l[0]), jl_num(l[1]));
        }
        let _ = writeln!(s, "xlims!(ax{}, {}, {})", i + 1, jl_num(f.xlim[0]), jl_num(f.xlim[1]));
        if !last {
            let _ = writeln!(s, "hidexdecorations!(ax{}, grid = false, ticks = false)", i + 1);
        }
    }
    if f.panels.len() > 1 {
        let axes: Vec<String> = (1..=f.panels.len()).map(|i| format!("ax{i}")).collect();
        let _ = writeln!(s, "linkxaxes!({})", axes.join(", "));
    }
    s.push_str("\ndisplay(fig)\n\n# the figure as files, next to this script (vector PDF and SVG; PNG at 3 px per pt)\n");
    let _ = writeln!(s, "save(joinpath(@__DIR__, {}), fig; backend = CairoMakie)", jl_str(&format!("{stem}.pdf")));
    let _ = writeln!(s, "save(joinpath(@__DIR__, {}), fig; backend = CairoMakie)", jl_str(&format!("{stem}.svg")));
    let _ = writeln!(s, "save(joinpath(@__DIR__, {}), fig; backend = CairoMakie, px_per_unit = 3)", jl_str(&format!("{stem}.png")));
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn fig() -> Figure {
        let x: Vec<f64> = (0..101).map(|k| k as f64 * 0.1).collect();
        let y: Vec<f64> = x.iter().map(|t| (t * 1.3).sin()).collect();
        Figure {
            title: "Lane (θ, 1 − 2)".into(),
            xlim: [0.0, 10.0],
            panels: vec![Panel { ylabel: "y [m]".into(), ylim: None, legend: Legend::TopRight,
                                 series: vec![Series { label: "sin".into(), x: x.clone(), y, rgb: [0, 0, 255], dash: Dash::Dashed, width: 1.5 }] }],
            ..Default::default()
        }
    }

    #[test]
    fn ticks_are_round() {
        assert_eq!(ticks(0.0, 16.0).0, vec![0.0, 5.0, 10.0, 15.0]);
        let (t, d) = ticks(-0.12, 0.31);
        assert_eq!(d, 1);
        assert!((t[0] + 0.1).abs() < 1e-12 && t.len() == 5);
        assert_eq!(ticks(0.0, 1.0).1, 1);
        assert_eq!(ticks(0.0, 0.5).1, 1);
        assert_eq!(ticks(0.0, 0.1).1, 2);
    }

    #[test]
    fn svg_pdf_png_and_julia() {
        let f = fig();
        let svg = to_svg(&f);
        assert!(svg.starts_with("<svg") && svg.contains("stroke-dasharray") && svg.contains("θ"));
        let pdf = to_pdf(&f);
        let s = String::from_utf8_lossy(&pdf);
        assert!(s.starts_with("%PDF-1.4") && s.contains("Times-Roman") && s.contains("(Lane \\() Tj") && s.contains("/F5 11.50 Tf 0.00 Ts (q) Tj"));
        // the xref offsets point at the objects
        let xref: usize = s.rsplit("startxref\n").next().unwrap().lines().next().unwrap().parse().unwrap();
        assert!(pdf[xref..].starts_with(b"xref"));
        let png = to_png(&f, 1.0).unwrap();
        assert_eq!(&png[1..4], b"PNG");
        let jl = to_julia(&f, "a.csv", "a", "test");
        assert!(jl.contains("linestyle = :dash") && jl.contains("axislegend(ax1, position = :rt"));
        assert_eq!(data_csv(&f).lines().count(), 102);
        assert_eq!(jl_str("a\"$b"), "\"a\\\"\\$b\"");
    }
}

#[cfg(test)]
mod tex_tests {
    use super::*;

    #[test]
    fn plain_labels_become_latex() {
        assert_eq!(tex_label("Error_MPC [m]"), "Error$_{\\mathrm{MPC}}$ [m]");
        assert_eq!(tex_label("y_tube [m]"), "$y_{\\mathrm{tube}}$ [m]");
        assert_eq!(tex_label("t [s]"), "$t$ [s]");
        assert_eq!(tex_label("theta1"), "$\\theta_{1}$");
        assert_eq!(tex_label("x1_ref"), "$x_{1,\\mathrm{ref}}$");
        assert_eq!(tex_label("v_C(t) [V]"), "$v_{\\mathrm{C}}$(t) [V]");
        assert_eq!(tex_label("Slider.p [m]"), "Slider.p [m]");
        assert_eq!(tex_label("Lane_position"), "Lane position");
        assert_eq!(tex_label("Error_tube [m]"), "Error$_{\\mathrm{tube}}$ [m]");
        assert_eq!(tex_label("Error_and_steering"), "Error and steering");
        assert_eq!(tex_label("Off_path_MPC"), "Off path$_{\\mathrm{MPC}}$");
        assert_eq!(tex_label("Shoulder_q"), "Shoulder $q$");
        assert_eq!(tex_label("Speed [mph]"), "Speed [mph]");
        assert_eq!(tex_label("$\\omega$ [rad/s]"), "$\\omega$ [rad/s]");
        assert_eq!(jl_label("Error_MPC"), "L\"Error$_{\\mathrm{MPC}}$\"");
        assert_eq!(jl_label("Lane_position"), "\"Lane position\"");
    }

    #[test]
    fn latex_runs() {
        let r = tex_runs("Error$_{\\mathrm{MPC}}$ [m]");
        assert_eq!(r.iter().map(|r| (r.text.as_str(), r.italic, r.shift)).collect::<Vec<_>>(),
                   vec![("Error", false, 0), ("MPC", false, -1), (" [m]", false, 0)]);
        let r = tex_runs("$\\theta_{1}$ and $x^2$");
        assert_eq!(r[0], Run { text: "θ".into(), italic: true, shift: 0 });
        assert_eq!(r[1], Run { text: "1".into(), italic: false, shift: -1 });
        assert!(r.iter().any(|x| x.text == "2" && x.shift == 1));
    }
}
