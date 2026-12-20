//! Julia syntax colouring (VS Code-like token classes) and a code editor with line numbers.

use eframe::egui::{self, Color32, FontId, text::LayoutJob};

use super::theme::pal;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tok {
    Plain,
    Keyword,
    String,
    Comment,
    Number,
    Func,
    Type,
    /// literals (true, nothing, …), :symbols, @macros and $interpolation
    Const,
}

const KEYWORDS: &[&str] = &[
    "function", "end", "if", "else", "elseif", "for", "while", "return", "begin", "let", "local", "global",
    "const", "struct", "mutable", "module", "baremodule", "using", "import", "export", "public", "do", "try",
    "catch", "finally", "quote", "macro", "abstract", "primitive", "type", "break", "continue", "in", "isa",
    "where", "outer",
];

const CONSTANTS: &[&str] = &["true", "false", "nothing", "missing", "Inf", "NaN", "π", "pi", "im", "ℯ"];

fn ident_start(c: char) -> bool {
    c == '_' || c.is_alphabetic() || (!c.is_ascii() && !c.is_whitespace() && !is_op(c) && !c.is_numeric())
}

fn ident_char(c: char) -> bool {
    ident_start(c) || c.is_numeric() || c == '!' || c == '\u{2032}'
}

/// Unicode operators that must not be taken for identifier characters.
fn is_op(c: char) -> bool {
    matches!(c, '←' | '→' | '≤' | '≥' | '≠' | '≈' | '∈' | '∉' | '⊆' | '⊂' | '∘' | '⋅' | '×' | '÷' | '√' | '∛' | '∪' | '∩' | '⊗' | '⊕' | '≡' | '↦' | '′')
}

/// Split `src` into coloured spans (byte ranges); spans cover the whole text in order.
pub fn tokenize(src: &str) -> Vec<(std::ops::Range<usize>, Tok)> {
    let b: Vec<(usize, char)> = src.char_indices().collect();
    let n = b.len();
    let at = |i: usize| if i < n { b[i].1 } else { '\0' };
    let pos = |i: usize| if i < n { b[i].0 } else { src.len() };
    let mut out: Vec<(std::ops::Range<usize>, Tok)> = Vec::new();
    let push = |out: &mut Vec<(std::ops::Range<usize>, Tok)>, s: usize, e: usize, t: Tok| {
        if e > s {
            match out.last_mut() {
                Some((r, lt)) if *lt == t && r.end == s => r.end = e,
                _ => out.push((s..e, t)),
            }
        }
    };
    // previous significant (non-space) character: decides ' (char vs transpose) and :symbol
    let mut prev_sig = '\0';
    let mut after_function = false;
    // after `::`, `<:` or `struct`: the next name is a type
    let mut want_type = false;
    let mut i = 0;
    while i < n {
        let c = at(i);
        let start = pos(i);
        // comments
        if c == '#' && at(i + 1) == '=' {
            let mut depth = 0;
            let mut j = i;
            while j < n {
                if at(j) == '#' && at(j + 1) == '=' {
                    depth += 1;
                    j += 2;
                } else if at(j) == '=' && at(j + 1) == '#' {
                    depth -= 1;
                    j += 2;
                    if depth == 0 {
                        break;
                    }
                } else {
                    j += 1;
                }
            }
            push(&mut out, start, pos(j), Tok::Comment);
            i = j;
            continue;
        }
        if c == '#' {
            let mut j = i;
            while j < n && at(j) != '\n' {
                j += 1;
            }
            push(&mut out, start, pos(j), Tok::Comment);
            i = j;
            continue;
        }
        // strings (also prefixed ones like r"…", raw"…"; the prefix is coloured as a string too)
        if c == '"' || c == '`' {
            let q = c;
            let triple = at(i + 1) == q && at(i + 2) == q;
            let mut j = if triple { i + 3 } else { i + 1 };
            let mut seg = pos(i);
            loop {
                if j >= n {
                    push(&mut out, seg, src.len(), Tok::String);
                    break;
                }
                let d = at(j);
                if d == '\\' {
                    j += 2;
                    continue;
                }
                if d == '$' && (at(j + 1) == '(' || ident_start(at(j + 1))) {
                    push(&mut out, seg, pos(j), Tok::String);
                    let s0 = pos(j);
                    let mut k = j + 1;
                    if at(k) == '(' {
                        let mut depth = 0;
                        while k < n {
                            match at(k) {
                                '(' => depth += 1,
                                ')' => {
                                    depth -= 1;
                                    if depth == 0 {
                                        k += 1;
                                        break;
                                    }
                                }
                                _ => {}
                            }
                            k += 1;
                        }
                    } else {
                        while k < n && ident_char(at(k)) && at(k) != '!' {
                            k += 1;
                        }
                    }
                    push(&mut out, s0, pos(k), Tok::Const);
                    j = k;
                    seg = pos(j);
                    continue;
                }
                if d == q && (!triple || (at(j + 1) == q && at(j + 2) == q)) {
                    let e = if triple { j + 3 } else { j + 1 };
                    push(&mut out, seg, pos(e), Tok::String);
                    j = e;
                    break;
                }
                j += 1;
            }
            i = j;
            prev_sig = q;
            continue;
        }
        // character literal (not the transpose operator x')
        if c == '\'' && !(ident_char(prev_sig) || matches!(prev_sig, ')' | ']' | '}' | '\'' | '.')) {
            let mut j = i + 1;
            if at(j) == '\\' {
                j += 2;
            } else {
                j += 1;
            }
            while j < n && at(j) != '\'' && at(j) != '\n' && j < i + 12 {
                j += 1;
            }
            let e = if at(j) == '\'' { j + 1 } else { i + 1 };
            push(&mut out, start, pos(e), if e > i + 1 { Tok::String } else { Tok::Plain });
            i = e;
            prev_sig = '\'';
            continue;
        }
        // numbers
        if c.is_ascii_digit() || (c == '.' && at(i + 1).is_ascii_digit() && !ident_char(prev_sig)) {
            let mut j = i;
            if c == '0' && matches!(at(i + 1), 'x' | 'b' | 'o') {
                j += 2;
                while j < n && (at(j).is_ascii_hexdigit() || at(j) == '_') {
                    j += 1;
                }
            } else {
                while j < n && (at(j).is_ascii_digit() || at(j) == '_') {
                    j += 1;
                }
                if at(j) == '.' && at(j + 1) != '.' && !(ident_start(at(j + 1)) && !matches!(at(j + 1), 'e' | 'f')) {
                    j += 1;
                    while j < n && (at(j).is_ascii_digit() || at(j) == '_') {
                        j += 1;
                    }
                }
                if matches!(at(j), 'e' | 'E' | 'f')
                    && (at(j + 1).is_ascii_digit() || (matches!(at(j + 1), '+' | '-') && at(j + 2).is_ascii_digit())) {
                    j += 2;
                    while j < n && at(j).is_ascii_digit() {
                        j += 1;
                    }
                }
                if at(j) == 'i' && at(j + 1) == 'm' && !ident_char(at(j + 2)) {
                    j += 2;
                }
            }
            push(&mut out, start, pos(j), Tok::Number);
            i = j;
            prev_sig = '0';
            continue;
        }
        // macros
        if c == '@' && ident_start(at(i + 1)) {
            let mut j = i + 1;
            while j < n && (ident_char(at(j)) || at(j) == '.') {
                j += 1;
            }
            push(&mut out, start, pos(j), Tok::Const);
            i = j;
            prev_sig = 'a';
            continue;
        }
        // :symbols (not ranges like 1:n, not a ? b : c, not ::Type)
        if c == ':' && at(i + 1) != ':' && ident_start(at(i + 1)) && prev_sig != ':'
            && !(ident_char(prev_sig) || prev_sig.is_ascii_digit() || matches!(prev_sig, ')' | ']' | '}' | '\'' | '"'))
        {
            let mut j = i + 1;
            while j < n && ident_char(at(j)) {
                j += 1;
            }
            push(&mut out, start, pos(j), Tok::Const);
            i = j;
            prev_sig = 'a';
            continue;
        }
        // identifiers
        if ident_start(c) {
            let mut j = i;
            while j < n && ident_char(at(j)) {
                j += 1;
            }
            let word = &src[start..pos(j)];
            let called = at(j) == '(' || (at(j) == '.' && at(j + 1) == '(') || (at(j) == '{' && word.chars().next().is_some_and(|c| c.is_lowercase()));
            let prev_is_dot = prev_sig == '.' && i > 0 && at(i - 1) == '.';
            let tok = if KEYWORDS.contains(&word) && !prev_is_dot {
                Tok::Keyword
            } else if CONSTANTS.contains(&word) {
                Tok::Const
            } else if want_type {
                Tok::Type
            } else if after_function || called {
                Tok::Func
            } else if word.chars().next().is_some_and(|c| c.is_uppercase()) && word.chars().any(|c| c.is_lowercase()) {
                // CamelCase names are types (Float64, Diagonal); single capitals (K, Q, A) stay variables
                Tok::Type
            } else {
                Tok::Plain
            };
            push(&mut out, start, pos(j), tok);
            after_function = word == "function" || word == "macro";
            want_type = matches!(word, "struct" | "type") && tok == Tok::Keyword;
            i = j;
            prev_sig = 'a';
            continue;
        }
        push(&mut out, start, pos(i + 1), Tok::Plain);
        if !c.is_whitespace() {
            want_type = (c == ':' && i > 0 && matches!(at(i - 1), ':' | '<')) || (want_type && c == '{');
            if c != '.' {
                after_function = false;
            }
            prev_sig = c;
        }
        i += 1;
    }
    out
}

pub fn color(t: Tok) -> Color32 {
    let p = pal();
    match t {
        Tok::Plain => p.code_plain,
        Tok::Keyword => p.jl_keyword,
        Tok::String => p.jl_string,
        Tok::Comment => p.jl_comment,
        Tok::Number => p.jl_number,
        Tok::Func => p.jl_func,
        Tok::Type => p.jl_type,
        Tok::Const => p.jl_const,
    }
}

/// Coloured layout of Julia source in the editor's monospace font.
pub fn highlight(src: &str, size: f32) -> LayoutJob {
    let font = FontId::monospace(size);
    let mut job = LayoutJob::default();
    for (r, t) in tokenize(src) {
        let fmt = egui::TextFormat { font_id: font.clone(), color: color(t), italics: t == Tok::Comment, ..Default::default() };
        job.append(&src[r], 0.0, fmt);
    }
    job
}

#[cfg(test)]
mod tests {
    use super::*;

    fn toks(src: &str) -> Vec<(String, Tok)> {
        tokenize(src).into_iter().map(|(r, t)| (src[r].to_string(), t)).filter(|(s, t)| !(s.trim().is_empty() && *t == Tok::Plain)).collect()
    }

    /// Class of the first occurrence of `word`, which must lie inside one token.
    fn kind(src: &str, word: &str) -> Tok {
        let at = src.find(word).unwrap_or_else(|| panic!("'{word}' not in source"));
        tokenize(src).into_iter().find(|(r, _)| r.start <= at && at + word.len() <= r.end).map(|(_, t)| t)
            .unwrap_or_else(|| panic!("'{word}' is split across tokens in {:?}", toks(src)))
    }

    #[test]
    fn covers_all_text() {
        let src = "function f(x::Float64)\n  y = x' * 2.5e-3 # c\n  \"a $(x+1) b\" #= blk #= in =# =#\nend";
        let v = tokenize(src);
        let mut at = 0;
        for (r, _) in &v {
            assert_eq!(r.start, at);
            at = r.end;
        }
        assert_eq!(at, src.len());
    }

    #[test]
    fn classes() {
        let src = "function swing(t, y)\n    K = lqr(ss(lin), Q, R)  # gain\n    return clamp.(u, -1.0, 1e-3), :state, @show x, 'c', A'\nend";
        assert_eq!(kind(src, "function"), Tok::Keyword);
        assert_eq!(kind(src, "swing"), Tok::Func);
        assert_eq!(kind(src, "lqr"), Tok::Func);
        assert_eq!(kind(src, "clamp"), Tok::Func);
        assert_eq!(kind(src, "K"), Tok::Plain);
        assert_eq!(kind("mutable struct SwingUp\n  umax::Float64\nend", "SwingUp"), Tok::Type);
        assert_eq!(kind("x = y::Real", "Real"), Tok::Type);
        assert_eq!(kind(src, "# gain"), Tok::Comment);
        assert_eq!(kind(src, "1.0"), Tok::Number);
        assert_eq!(kind(src, "1e-3"), Tok::Number);
        assert_eq!(kind(src, ":state"), Tok::Const);
        assert_eq!(kind(src, "@show"), Tok::Const);
        assert_eq!(kind(src, "'c'"), Tok::String);
        assert_eq!(kind(src, "end"), Tok::Keyword);
    }

    #[test]
    fn strings_ranges_and_ternary() {
        let src = "s = \"θ = $θ, $(round(x))\"\nr = 1:n\nz = a ? b : c\nT = x::Float64\nq = \"\"\"multi\nline\"\"\"";
        assert_eq!(kind(src, "$θ"), Tok::Const);
        assert_eq!(kind(src, "$(round(x))"), Tok::Const);
        assert!(toks(src).iter().all(|(s, t)| !(s.starts_with(":n") && *t == Tok::Const)));
        assert!(toks(src).iter().all(|(s, t)| !(s.starts_with(": c") && *t == Tok::Const)));
        assert_eq!(kind(src, "Float64"), Tok::Type);
        assert_eq!(kind(src, "\"\"\"multi\nline\"\"\""), Tok::String);
    }
}

/// The code font size [points] of the editors and the command window (Julia Editor: View ▸ Font size).
pub const DEFAULT_CODE_SIZE: f32 = 13.5;
static CODE_SIZE_BITS: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0x4158_0000); // 13.5

pub fn code_size() -> f32 {
    f32::from_bits(CODE_SIZE_BITS.load(std::sync::atomic::Ordering::Relaxed))
}

pub fn set_code_size(v: f32) {
    CODE_SIZE_BITS.store(v.clamp(8.0, 36.0).to_bits(), std::sync::atomic::Ordering::Relaxed);
}

/// Julia code editor with a line-number gutter (no line wrapping, scrolls both ways). Returns the
/// text edit's response and its cursor (or selection) as character indices.
pub fn code_editor(ui: &mut egui::Ui, text: &mut String, id_salt: &str) -> (Option<egui::Response>, Option<(usize, usize)>) {
    let size = code_size();
    code_editor_ex(ui, text, id_salt, size, &|src: &str| highlight(src, size), None, &Marks::default())
}

/// Find results drawn in a code editor: every match tinted, the current one stronger, and a
/// selection to set (scrolled into view, the editor focused when `focus`). Character indices.
#[derive(Default)]
pub struct Marks {
    pub found: Vec<(usize, usize)>,
    pub current: Option<usize>,
    pub select: Option<(usize, usize)>,
    pub focus: bool,
    /// Breakpoints (red dots) in the margin, by line from 1; `None`: no margin for them.
    pub dots: Option<Vec<usize>>,
    /// The line the debugger is paused at, and whether to scroll to it.
    pub paused: Option<(usize, bool)>,
    /// Set when the margin was clicked: the line.
    pub clicked: std::cell::Cell<Option<usize>>,
}

/// A code editor with a line-number gutter (Julia Editor and the Model Editor share it, F110).
/// `highlight` colours the text; `mark` (1-based) tints that line and its number, e.g. the line
/// an error points at.
pub fn code_editor_ex(ui: &mut egui::Ui, text: &mut String, id_salt: &str, size: f32,
                      highlight: &dyn Fn(&str) -> egui::text::LayoutJob, mark: Option<usize>, marks: &Marks)
                      -> (Option<egui::Response>, Option<(usize, usize)>) {
    let mut out = (None, None);
    let row_h = ui.fonts_mut(|f| f.row_height(&egui::FontId::monospace(size)));
    let avail = ui.available_size();
    egui::Frame::new().fill(ui.visuals().extreme_bg_color).corner_radius(4.0).show(ui, |ui| {
        egui::ScrollArea::both().id_salt(id_salt).auto_shrink(false).show(ui, |ui| {
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = 6.0;
                // the tint goes under the gutter and the text: reserve its place first
                let tint = ui.painter().add(egui::Shape::Noop);
                let found = ui.painter().add(egui::Shape::Noop);
                let left = ui.cursor().min.x;
                let lines = text.split('\n').count().max(1);
                let digits = lines.to_string().len().max(2);
                let mut nums = egui::text::LayoutJob::default();
                for i in 1..=lines {
                    let c = if Some(i) == mark { pal().bad } else { pal().jl_gutter };
                    let sep = if i < lines { "\n" } else { "" };
                    nums.append(&format!("{i:>digits$}{sep}"), 0.0, egui::TextFormat::simple(egui::FontId::monospace(size), c));
                }
                let dot_w = if marks.dots.is_some() { row_h * 0.8 } else { 0.0 };
                ui.vertical(|ui| {
                    ui.add_space(2.0); // the text edit's top margin
                    ui.horizontal_top(|ui| {
                        ui.add_space(dot_w);
                        ui.add(egui::Label::new(nums).selectable(false).wrap_mode(egui::TextWrapMode::Extend));
                    });
                });
                let margin = left..=ui.cursor().min.x;
                let mut layouter = |ui: &egui::Ui, buf: &dyn egui::TextBuffer, _wrap: f32| {
                    let mut job = highlight(buf.as_str());
                    job.wrap.max_width = f32::INFINITY;
                    ui.fonts_mut(|f| f.layout_job(job))
                };
                let rows = ((avail.y - 12.0) / row_h).floor().max(4.0) as usize;
                let o = egui::TextEdit::multiline(text).code_editor().frame(egui::Frame::NONE).lock_focus(true)
                    .id_salt(id_salt).desired_width(f32::INFINITY).desired_rows(rows).layouter(&mut layouter).show(ui);
                if let Some(n) = mark.filter(|&n| n >= 1) {
                    // no wrapping, so row n-1 is line n
                    if let Some(r) = o.galley.rows.get(n - 1) {
                        let rr = r.rect().translate(o.galley_pos.to_vec2());
                        let band = egui::Rect::from_x_y_ranges(left - 2.0..=ui.clip_rect().right(), rr.y_range());
                        ui.painter().set(tint, egui::Shape::rect_filled(band, 2.0, pal().bad.gamma_multiply(0.18)));
                    }
                }
                let row = |n: usize| o.galley.rows.get(n.wrapping_sub(1)).map(|r| r.rect().translate(o.galley_pos.to_vec2()));
                if let Some((n, scroll)) = marks.paused {
                    if let Some(r) = row(n) {
                        let band = egui::Rect::from_x_y_ranges(left - 2.0..=ui.clip_rect().right(), r.y_range());
                        ui.painter().set(tint, egui::Shape::rect_filled(band, 2.0, pal().ok.gamma_multiply(0.22)));
                        if scroll {
                            ui.scroll_to_rect(r.expand(60.0), None);
                        }
                    }
                }
                if let Some(dots) = &marks.dots {
                    let area = egui::Rect::from_x_y_ranges(margin.clone(), o.response.response.rect.y_range());
                    let m = ui.interact(area, ui.id().with((id_salt, "margin")), egui::Sense::click())
                        .on_hover_cursor(egui::CursorIcon::PointingHand);
                    let at = |p: egui::Pos2| (1..=o.galley.rows.len()).find(|&n| row(n).is_some_and(|r| r.y_range().contains(p.y)));
                    let centre = |r: egui::Rect| egui::pos2(left + dot_w * 0.5 + 1.0, r.center().y);
                    if let Some(p) = m.hover_pos() {
                        if let Some(r) = at(p).filter(|n| !dots.contains(n)).and_then(row) {
                            ui.painter().circle_stroke(centre(r), row_h * 0.26, egui::Stroke::new(1.2, pal().bad.gamma_multiply(0.6)));
                        }
                    }
                    if m.clicked() {
                        marks.clicked.set(m.interact_pointer_pos().and_then(at));
                    }
                    m.on_hover_text("Click: red dot on or off (F12). Run pauses there, before the line runs.");
                    for r in dots.iter().filter_map(|&n| row(n)) {
                        ui.painter().circle_filled(centre(r), row_h * 0.30, pal().bad);
                    }
                    // paused here: an arrowhead (inside the dot when there is one)
                    if let Some((n, r)) = marks.paused.and_then(|(n, _)| Some((n, row(n)?))) {
                        let dot = dots.contains(&n);
                        let (c, h) = (centre(r), row_h * if dot { 0.17 } else { 0.28 });
                        let tri = vec![c + egui::vec2(-h * 0.7, -h), c + egui::vec2(h, 0.0), c + egui::vec2(-h * 0.7, h)];
                        let fill = if dot { pal().canvas } else { pal().ok };
                        ui.painter().add(egui::Shape::convex_polygon(tri, fill, egui::Stroke::NONE));
                    }
                }
                // find results under the text; the current one stronger
                if !marks.found.is_empty() {
                    let at = |c: usize| o.galley.pos_from_cursor(egui::text::CCursor::new(c)).translate(o.galley_pos.to_vec2());
                    let shapes = marks.found.iter().enumerate().map(|(k, &(a, b))| {
                        let (ra, rb) = (at(a), at(b));
                        let r = egui::Rect::from_min_max(ra.min, egui::pos2(rb.max.x.max(ra.min.x + 3.0), ra.max.y));
                        let c = if Some(k) == marks.current { pal().select.gamma_multiply(0.55) } else { pal().warn.gamma_multiply(0.28) };
                        egui::Shape::rect_filled(r.expand2(egui::vec2(1.0, 0.0)), 2.0, c)
                    }).collect();
                    ui.painter().set(found, egui::Shape::Vec(shapes));
                }
                if let Some((a, b)) = marks.select {
                    let mut st = o.state.clone();
                    st.cursor.set_char_range(Some(egui::text::CCursorRange::two(egui::text::CCursor::new(a), egui::text::CCursor::new(b))));
                    st.store(ui.ctx(), o.response.response.id);
                    let r = o.galley.pos_from_cursor(egui::text::CCursor::new(a)).translate(o.galley_pos.to_vec2());
                    ui.scroll_to_rect(r.expand(40.0), Some(egui::Align::Center));
                    if marks.focus {
                        o.response.response.request_focus();
                    }
                }
                out.1 = o.cursor_range.map(|r| {
                    let (a, b) = (r.primary.index.0, r.secondary.index.0);
                    (a.min(b), a.max(b))
                });
                out.0 = Some(o.response.response);
            });
        });
    });
    out
}
