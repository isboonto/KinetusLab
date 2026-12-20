//! Colour themes: Light (default), Dark, High contrast (for projectors), Sepia (warm paper, low glare),
//! Midnight (deep blue dark theme) and Colour-blind safe (Okabe–Ito plot colours).
//!
//! Every hand-drawn colour in the GUI comes from [`pal`], so switching the theme recolours plots,
//! equations, the System Builder canvas and the MJCF editor together with egui's own widgets.

use std::sync::atomic::{AtomicU8, Ordering};

use eframe::egui::{self, Color32, Stroke};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Theme {
    Light,
    Dark,
    Contrast,
    Sepia,
    Midnight,
    ColourBlind,
}

impl Theme {
    pub const ALL: [Theme; 6] = [Theme::Light, Theme::Dark, Theme::Contrast, Theme::Sepia, Theme::Midnight, Theme::ColourBlind];

    pub fn label(self) -> &'static str {
        match self {
            Theme::Light => "Light",
            Theme::Dark => "Dark",
            Theme::Contrast => "High contrast (projector)",
            Theme::Sepia => "Sepia (paper)",
            Theme::Midnight => "Midnight blue",
            Theme::ColourBlind => "Colour-blind safe",
        }
    }

    pub fn key(self) -> &'static str {
        match self {
            Theme::Light => "light",
            Theme::Dark => "dark",
            Theme::Contrast => "contrast",
            Theme::Sepia => "sepia",
            Theme::Midnight => "midnight",
            Theme::ColourBlind => "colourblind",
        }
    }

    pub fn from_key(s: &str) -> Option<Theme> {
        let k = s.trim().to_ascii_lowercase();
        let k = if k == "colorblind" { "colourblind".to_string() } else { k };
        Theme::ALL.into_iter().find(|t| t.key() == k)
    }
}

/// Colours used by hand-drawn parts of the GUI.
pub struct Palette {
    pub dark: bool,
    // plots and results
    pub mj: Color32,
    pub th: Color32,
    pub reference: Color32,
    pub ok: Color32,
    pub bad: Color32,
    pub warn: Color32,
    pub u: Color32,
    pub heading: Color32,
    pub cursor: Color32,
    pub axis: Color32,
    pub marker: Color32,
    pub runs: [Color32; 8],
    // System Builder canvas
    pub canvas: Color32,
    pub grid_major: Color32,
    pub grid_minor: Color32,
    pub rail: Color32,
    pub ink: Color32,
    pub select: Color32,
    pub hover: Color32,
    pub mass_fill: Color32,
    pub spring: Color32,
    pub force: Color32,
    pub bob: Color32,
    pub wall: Color32,
    pub hatch: Color32,
    pub muted: Color32,
    pub faint: Color32,
    pub tile: Color32,
    pub tile_stroke: Color32,
    pub overlay: Color32,
    // MJCF syntax colouring
    pub code_tag: Color32,
    pub code_attr: Color32,
    pub code_string: Color32,
    pub code_comment: Color32,
    pub code_plain: Color32,
    // Julia syntax colouring (VS Code-like)
    pub jl_keyword: Color32,
    pub jl_string: Color32,
    pub jl_comment: Color32,
    pub jl_number: Color32,
    pub jl_func: Color32,
    pub jl_type: Color32,
    pub jl_const: Color32,
    pub jl_gutter: Color32,
}

const fn rgb(r: u8, g: u8, b: u8) -> Color32 {
    Color32::from_rgb(r, g, b)
}
const fn gray(v: u8) -> Color32 {
    Color32::from_rgb(v, v, v)
}

static LIGHT: Palette = Palette {
    dark: false,
    mj: rgb(31, 95, 191),
    th: rgb(224, 96, 42),
    reference: rgb(205, 100, 0),
    ok: rgb(10, 122, 47),
    bad: rgb(176, 0, 32),
    warn: rgb(150, 100, 0),
    u: rgb(122, 63, 176),
    heading: rgb(31, 63, 127),
    cursor: gray(150),
    axis: gray(170),
    marker: rgb(230, 0, 0),
    runs: [rgb(31, 119, 180), rgb(205, 100, 0), rgb(0, 128, 128), rgb(190, 40, 150),
           rgb(118, 72, 170), rgb(140, 86, 75), gray(110), rgb(135, 120, 0)],
    canvas: rgb(252, 252, 253),
    grid_major: gray(228),
    grid_minor: gray(242),
    rail: gray(150),
    ink: rgb(40, 44, 52),
    select: rgb(31, 110, 230),
    hover: rgb(90, 140, 220),
    mass_fill: rgb(214, 228, 248),
    spring: rgb(214, 130, 20),
    force: rgb(200, 50, 40),
    bob: rgb(240, 128, 40),
    wall: gray(205),
    hatch: gray(120),
    muted: gray(90),
    faint: gray(140),
    tile: rgb(238, 242, 250),
    tile_stroke: rgb(170, 185, 215),
    overlay: Color32::from_rgba_premultiplied(255, 255, 255, 220),
    code_tag: rgb(31, 79, 160),
    code_attr: rgb(160, 82, 45),
    code_string: rgb(10, 122, 47),
    code_comment: gray(136),
    code_plain: gray(30),
    jl_keyword: rgb(175, 0, 219),
    jl_string: rgb(163, 21, 21),
    jl_comment: rgb(0, 128, 0),
    jl_number: rgb(9, 134, 88),
    jl_func: rgb(121, 94, 38),
    jl_type: rgb(38, 127, 153),
    jl_const: rgb(0, 112, 193),
    jl_gutter: rgb(150, 150, 150),
};

static DARK: Palette = Palette {
    dark: true,
    mj: rgb(96, 160, 255),
    th: rgb(255, 140, 80),
    reference: rgb(255, 165, 60),
    ok: rgb(90, 210, 120),
    bad: rgb(255, 105, 115),
    warn: rgb(240, 195, 70),
    u: rgb(195, 145, 255),
    heading: rgb(140, 185, 255),
    cursor: gray(130),
    axis: gray(105),
    marker: rgb(255, 80, 80),
    runs: [rgb(100, 170, 255), rgb(255, 160, 60), rgb(60, 210, 200), rgb(240, 120, 220),
           rgb(190, 150, 240), rgb(205, 150, 130), gray(175), rgb(220, 220, 90)],
    canvas: rgb(30, 32, 37),
    grid_major: gray(60),
    grid_minor: gray(43),
    rail: gray(125),
    ink: rgb(222, 226, 232),
    select: rgb(95, 165, 255),
    hover: rgb(140, 180, 235),
    mass_fill: rgb(45, 70, 112),
    spring: rgb(240, 165, 55),
    force: rgb(255, 95, 85),
    bob: rgb(255, 150, 60),
    wall: gray(88),
    hatch: gray(160),
    muted: gray(185),
    faint: gray(130),
    tile: rgb(44, 49, 60),
    tile_stroke: rgb(90, 102, 128),
    overlay: Color32::from_rgba_premultiplied(26, 28, 32, 220),
    code_tag: rgb(115, 175, 255),
    code_attr: rgb(235, 155, 105),
    code_string: rgb(125, 210, 135),
    code_comment: gray(135),
    code_plain: gray(225),
    jl_keyword: rgb(197, 134, 192),
    jl_string: rgb(206, 145, 120),
    jl_comment: rgb(106, 153, 85),
    jl_number: rgb(181, 206, 168),
    jl_func: rgb(220, 220, 170),
    jl_type: rgb(78, 201, 176),
    jl_const: rgb(86, 156, 214),
    jl_gutter: rgb(110, 110, 110),
};

static CONTRAST: Palette = Palette {
    dark: false,
    mj: rgb(0, 70, 205),
    th: rgb(215, 60, 0),
    reference: rgb(200, 90, 0),
    ok: rgb(0, 105, 30),
    bad: rgb(190, 0, 0),
    warn: rgb(150, 95, 0),
    u: rgb(115, 0, 175),
    heading: rgb(0, 30, 110),
    cursor: gray(80),
    axis: gray(70),
    marker: rgb(225, 0, 0),
    runs: [rgb(0, 90, 180), rgb(195, 85, 0), rgb(0, 120, 120), rgb(180, 0, 140),
           rgb(110, 50, 180), rgb(120, 70, 40), gray(80), rgb(120, 105, 0)],
    canvas: gray(255),
    grid_major: gray(205),
    grid_minor: gray(232),
    rail: gray(60),
    ink: gray(0),
    select: rgb(0, 90, 235),
    hover: rgb(50, 120, 235),
    mass_fill: rgb(195, 218, 255),
    spring: rgb(200, 105, 0),
    force: rgb(210, 0, 0),
    bob: rgb(230, 95, 0),
    wall: gray(165),
    hatch: gray(30),
    muted: gray(35),
    faint: gray(80),
    tile: gray(255),
    tile_stroke: gray(60),
    overlay: Color32::from_rgba_premultiplied(255, 255, 255, 235),
    code_tag: rgb(0, 50, 160),
    code_attr: rgb(140, 50, 0),
    code_string: rgb(0, 105, 30),
    code_comment: gray(85),
    code_plain: gray(0),
    jl_keyword: rgb(130, 0, 170),
    jl_string: rgb(150, 0, 0),
    jl_comment: rgb(0, 100, 0),
    jl_number: rgb(0, 100, 60),
    jl_func: rgb(95, 70, 0),
    jl_type: rgb(0, 95, 120),
    jl_const: rgb(0, 70, 170),
    jl_gutter: rgb(90, 90, 90),
};

static SEPIA: Palette = Palette {
    dark: false,
    mj: rgb(28, 82, 150),
    th: rgb(196, 82, 28),
    reference: rgb(200, 100, 20),
    ok: rgb(48, 112, 40),
    bad: rgb(168, 32, 28),
    warn: rgb(135, 88, 0),
    u: rgb(112, 58, 140),
    heading: rgb(110, 58, 22),
    cursor: rgb(165, 148, 125),
    axis: rgb(178, 162, 140),
    marker: rgb(200, 30, 30),
    runs: [rgb(40, 90, 150), rgb(180, 90, 20), rgb(30, 115, 110), rgb(165, 55, 125),
           rgb(120, 80, 160), rgb(140, 90, 50), rgb(110, 100, 90), rgb(120, 105, 15)],
    canvas: rgb(252, 247, 236),
    grid_major: rgb(228, 216, 194),
    grid_minor: rgb(241, 233, 216),
    rail: rgb(150, 132, 110),
    ink: rgb(58, 44, 30),
    select: rgb(28, 95, 190),
    hover: rgb(95, 130, 185),
    mass_fill: rgb(234, 216, 178),
    spring: rgb(188, 108, 18),
    force: rgb(178, 40, 28),
    bob: rgb(212, 108, 38),
    wall: rgb(206, 192, 168),
    hatch: rgb(118, 98, 78),
    muted: rgb(96, 80, 64),
    faint: rgb(150, 134, 114),
    tile: rgb(244, 235, 216),
    tile_stroke: rgb(190, 168, 135),
    overlay: Color32::from_rgba_premultiplied(242, 237, 226, 225),
    code_tag: rgb(30, 80, 150),
    code_attr: rgb(150, 70, 30),
    code_string: rgb(50, 110, 40),
    code_comment: rgb(150, 134, 114),
    code_plain: rgb(55, 42, 30),
    jl_keyword: rgb(140, 40, 130),
    jl_string: rgb(150, 50, 30),
    jl_comment: rgb(100, 120, 70),
    jl_number: rgb(40, 110, 70),
    jl_func: rgb(120, 85, 30),
    jl_type: rgb(30, 110, 120),
    jl_const: rgb(40, 80, 150),
    jl_gutter: rgb(160, 145, 125),
};

static MIDNIGHT: Palette = Palette {
    dark: true,
    mj: rgb(110, 175, 255),
    th: rgb(255, 160, 90),
    reference: rgb(255, 180, 80),
    ok: rgb(100, 220, 160),
    bad: rgb(255, 115, 130),
    warn: rgb(245, 205, 90),
    u: rgb(200, 160, 255),
    heading: rgb(150, 200, 255),
    cursor: rgb(110, 130, 165),
    axis: rgb(80, 98, 132),
    marker: rgb(255, 90, 100),
    runs: [rgb(110, 175, 255), rgb(255, 170, 90), rgb(90, 225, 215), rgb(255, 140, 220),
           rgb(190, 160, 255), rgb(230, 170, 120), rgb(170, 185, 210), rgb(225, 225, 110)],
    canvas: rgb(16, 24, 42),
    grid_major: rgb(42, 56, 86),
    grid_minor: rgb(27, 37, 60),
    rail: rgb(120, 140, 175),
    ink: rgb(215, 228, 248),
    select: rgb(100, 180, 255),
    hover: rgb(150, 195, 245),
    mass_fill: rgb(38, 72, 128),
    spring: rgb(250, 180, 70),
    force: rgb(255, 105, 95),
    bob: rgb(255, 160, 70),
    wall: rgb(62, 78, 110),
    hatch: rgb(150, 168, 200),
    muted: rgb(175, 190, 215),
    faint: rgb(115, 132, 165),
    tile: rgb(30, 42, 68),
    tile_stroke: rgb(72, 92, 135),
    overlay: Color32::from_rgba_premultiplied(14, 20, 36, 225),
    code_tag: rgb(120, 185, 255),
    code_attr: rgb(240, 170, 115),
    code_string: rgb(130, 220, 160),
    code_comment: rgb(115, 132, 165),
    code_plain: rgb(220, 230, 245),
    jl_keyword: rgb(205, 145, 220),
    jl_string: rgb(230, 160, 130),
    jl_comment: rgb(115, 160, 120),
    jl_number: rgb(185, 215, 170),
    jl_func: rgb(230, 225, 165),
    jl_type: rgb(100, 210, 190),
    jl_const: rgb(120, 180, 255),
    jl_gutter: rgb(100, 115, 145),
};

/// Okabe–Ito colours: distinguishable with red–green and blue–yellow colour blindness.
static COLOURBLIND: Palette = Palette {
    dark: false,
    mj: rgb(0, 114, 178),
    th: rgb(213, 94, 0),
    reference: rgb(185, 115, 0),
    ok: rgb(0, 114, 178),
    bad: rgb(200, 80, 0),
    warn: rgb(140, 95, 0),
    u: rgb(204, 121, 167),
    heading: rgb(0, 70, 125),
    cursor: gray(150),
    axis: gray(170),
    marker: rgb(213, 94, 0),
    runs: [rgb(0, 114, 178), rgb(213, 94, 0), rgb(0, 140, 100), rgb(170, 80, 140),
           gray(0), rgb(180, 120, 0), rgb(30, 130, 190), rgb(135, 120, 0)],
    canvas: rgb(252, 252, 253),
    grid_major: gray(228),
    grid_minor: gray(242),
    rail: gray(150),
    ink: rgb(30, 34, 40),
    select: rgb(0, 114, 178),
    hover: rgb(86, 180, 233),
    mass_fill: rgb(205, 230, 245),
    spring: rgb(230, 159, 0),
    force: rgb(213, 94, 0),
    bob: rgb(230, 159, 0),
    wall: gray(205),
    hatch: gray(110),
    muted: gray(85),
    faint: gray(140),
    tile: rgb(236, 244, 250),
    tile_stroke: rgb(150, 185, 210),
    overlay: Color32::from_rgba_premultiplied(255, 255, 255, 220),
    code_tag: rgb(0, 100, 160),
    code_attr: rgb(190, 85, 0),
    code_string: rgb(0, 130, 95),
    code_comment: gray(130),
    code_plain: gray(25),
    jl_keyword: rgb(170, 70, 130),
    jl_string: rgb(190, 85, 0),
    jl_comment: rgb(100, 100, 100),
    jl_number: rgb(0, 114, 178),
    jl_func: rgb(130, 100, 0),
    jl_type: rgb(0, 130, 95),
    jl_const: rgb(0, 90, 160),
    jl_gutter: rgb(150, 150, 150),
};

static CURRENT: AtomicU8 = AtomicU8::new(0);

pub fn current() -> Theme {
    match CURRENT.load(Ordering::Relaxed) {
        1 => Theme::Dark,
        2 => Theme::Contrast,
        3 => Theme::Sepia,
        4 => Theme::Midnight,
        5 => Theme::ColourBlind,
        _ => Theme::Light,
    }
}

/// The palette for paper (exported figures): the current one, or the light one under a dark theme.
pub fn paper() -> &'static Palette {
    if pal().dark { &LIGHT } else { pal() }
}

/// The palette of the current theme.
pub fn pal() -> &'static Palette {
    match current() {
        Theme::Light => &LIGHT,
        Theme::Dark => &DARK,
        Theme::Contrast => &CONTRAST,
        Theme::Sepia => &SEPIA,
        Theme::Midnight => &MIDNIGHT,
        Theme::ColourBlind => &COLOURBLIND,
    }
}

/// The egui visuals of theme `t`, with weak (hint) text at ≥ 4.5 : 1 on the panel (F100).
pub fn visuals(t: Theme) -> egui::Visuals {
    let (mut v, weak) = match t {
        Theme::Light => (egui::Visuals::light(), gray(105)),
        Theme::Dark => (egui::Visuals::dark(), gray(150)),
        Theme::Contrast => (contrast_visuals(), gray(70)),
        Theme::Sepia => (sepia_visuals(), rgb(100, 80, 60)),
        Theme::Midnight => (midnight_visuals(), rgb(150, 165, 195)),
        Theme::ColourBlind => {
            let mut v = egui::Visuals::light();
            v.selection.bg_fill = rgb(170, 215, 240);
            v.selection.stroke = Stroke::new(1.0, rgb(0, 70, 125));
            v.hyperlink_color = rgb(0, 114, 178);
            (v, gray(105))
        }
    };
    v.weak_text_color = Some(weak);
    v
}

/// Switch the whole GUI to `t`.
pub fn apply(ctx: &egui::Context, t: Theme) {
    CURRENT.store(t as u8, Ordering::Relaxed);
    let v = visuals(t);
    let et = if v.dark_mode { egui::Theme::Dark } else { egui::Theme::Light };
    ctx.set_visuals_of(et, v);
    ctx.set_theme(et);
}

/// The palette of theme `t`.
pub fn palette(t: Theme) -> &'static Palette {
    match t {
        Theme::Light => &LIGHT,
        Theme::Dark => &DARK,
        Theme::Contrast => &CONTRAST,
        Theme::Sepia => &SEPIA,
        Theme::Midnight => &MIDNIGHT,
        Theme::ColourBlind => &COLOURBLIND,
    }
}

/// WCAG 2 contrast ratio of two colours (1 … 21).
/// The SYSTEM card's fill, opaque: the selection colour at 45 % over the panel.
pub fn card_fill(v: &egui::Visuals) -> Color32 {
    mix(v.panel_fill, v.selection.bg_fill, 0.45)
}

/// Weak (hint) text on [`card_fill`]: the strong text colour faded towards the fill as far as a
/// contrast of 4.6 : 1 allows (F273).
pub fn card_weak(v: &egui::Visuals) -> Color32 {
    fade_to(v.strong_text_color(), card_fill(v), 4.6)
}

/// Body text on [`card_fill`]: the theme's text colour when it reads at 7 : 1 there, else the
/// strong text colour faded as far as 7 : 1 allows (the Dark theme's grey text is 3.7 : 1, F273).
pub fn card_text(v: &egui::Visuals) -> Color32 {
    let fill = card_fill(v);
    if contrast_ratio(v.text_color(), fill) >= 7.0 { v.text_color() } else { fade_to(v.strong_text_color(), fill, 7.0) }
}

/// `ink` moved towards `fill` as far as a contrast of `min` : 1 allows.
fn fade_to(ink: Color32, fill: Color32, min: f64) -> Color32 {
    let mut k = 0.8f32;
    while k > 0.0 {
        let c = mix(ink, fill, k);
        if contrast_ratio(c, fill) >= min {
            return c;
        }
        k -= 0.02;
    }
    ink
}

/// `a` → `b` by `t` (0 … 1), per channel, opaque.
fn mix(a: Color32, b: Color32, t: f32) -> Color32 {
    let f = |x: u8, y: u8| (x as f32 + (y as f32 - x as f32) * t).round() as u8;
    Color32::from_rgb(f(a.r(), b.r()), f(a.g(), b.g()), f(a.b(), b.b()))
}

/// Text on a button filled with `fill` (▶ Run on `ok`, the Group chip on `select`): white, or near
/// black when white would not reach 4.5 : 1 (the light accents of the dark themes).
pub fn on_fill(fill: Color32) -> Color32 {
    let dark = Color32::from_gray(20);
    if contrast_ratio(Color32::WHITE, fill) >= 4.5 || contrast_ratio(Color32::WHITE, fill) >= contrast_ratio(dark, fill) {
        Color32::WHITE
    } else {
        dark
    }
}

pub fn contrast_ratio(a: Color32, b: Color32) -> f64 {
    let lum = |c: Color32| {
        let ch = |v: u8| {
            let s = v as f64 / 255.0;
            if s <= 0.04045 { s / 12.92 } else { ((s + 0.055) / 1.055).powf(2.4) }
        };
        0.2126 * ch(c.r()) + 0.7152 * ch(c.g()) + 0.0722 * ch(c.b())
    };
    let (la, lb) = (lum(a), lum(b));
    (la.max(lb) + 0.05) / (la.min(lb) + 0.05)
}

/// Hue in degrees (0 … 360) of an opaque colour; None for grays.
pub fn hue(c: Color32) -> Option<f64> {
    let (r, g, b) = (c.r() as f64 / 255.0, c.g() as f64 / 255.0, c.b() as f64 / 255.0);
    let (mx, mn) = (r.max(g).max(b), r.min(g).min(b));
    let d = mx - mn;
    if d < 0.08 {
        return None;
    }
    let h = if mx == r { 60.0 * (((g - b) / d) % 6.0) } else if mx == g { 60.0 * ((b - r) / d + 2.0) } else { 60.0 * ((r - g) / d + 4.0) };
    Some(if h < 0.0 { h + 360.0 } else { h })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn red(c: Color32) -> bool {
        hue(c).is_some_and(|h| !(20.0..340.0).contains(&h))
    }
    fn green(c: Color32) -> bool {
        hue(c).is_some_and(|h| (75.0..165.0).contains(&h))
    }

    #[test]
    fn theme_contrast() {
        for t in Theme::ALL {
            let (v, p) = (visuals(t), palette(t));
            let panel = v.panel_fill;
            let weak = v.weak_text_color();
            assert!(contrast_ratio(weak, panel) >= 4.5, "{t:?}: weak text {:.2}", contrast_ratio(weak, panel));
            assert!(contrast_ratio(p.warn, panel) >= 4.5, "{t:?}: warn {:.2}", contrast_ratio(p.warn, panel));
            // hints on the SYSTEM card's fill (F273)
            let (cw, cf) = (card_weak(&v), card_fill(&v));
            assert!(contrast_ratio(cw, cf) >= 4.5, "{t:?}: weak text on the card {:.2}", contrast_ratio(cw, cf));
            let ct = card_text(&v);
            assert!(contrast_ratio(ct, cf) >= 4.5, "{t:?}: text on the card {:.2}", contrast_ratio(ct, cf));
            assert!(contrast_ratio(ct, cf) > contrast_ratio(cw, cf), "{t:?}: hints as strong as the text");
            // text on the filled accent buttons (▶ Run, ⧉ Group) (audit 2026-12-11)
            for (what, f) in [("ok", p.ok), ("select", p.select)] {
                assert!(contrast_ratio(on_fill(f), f) >= 4.5, "{t:?}: text on {what} {:.2}", contrast_ratio(on_fill(f), f));
            }
            // the plots are drawn on extreme_bg_color
            let bg = v.extreme_bg_color;
            for (i, c) in p.runs.iter().enumerate() {
                assert!(contrast_ratio(*c, bg) >= 3.0, "{t:?}: runs[{i}] {:.2}", contrast_ratio(*c, bg));
            }
            for k in 0..p.runs.len() - 1 {
                let (a, b) = (p.runs[k], p.runs[k + 1]);
                assert!(!((red(a) && green(b)) || (green(a) && red(b))), "{t:?}: runs[{k}], runs[{}] red/green", k + 1);
            }
            assert!(!red(p.runs[0]) && !green(p.runs[0]), "{t:?}: runs[0] is red or green");
            // the dashed reference r is read against the curves: 3:1 on the plot background (F216)
            assert!(contrast_ratio(p.reference, bg) >= 3.0, "{t:?}: reference {:.2}", contrast_ratio(p.reference, bg));
        }
    }
}

/// Deep navy panels with cool blue accents.
fn midnight_visuals() -> egui::Visuals {
    let mut v = egui::Visuals::dark();
    let panel = rgb(20, 29, 50);
    v.override_text_color = Some(rgb(212, 224, 244));
    v.panel_fill = panel;
    v.window_fill = rgb(24, 34, 58);
    v.extreme_bg_color = rgb(12, 18, 33);
    v.faint_bg_color = rgb(28, 40, 66);
    v.code_bg_color = rgb(28, 40, 66);
    v.window_stroke = Stroke::new(1.0, rgb(60, 80, 120));
    v.selection.bg_fill = rgb(40, 95, 170);
    v.selection.stroke = Stroke::new(1.0, rgb(200, 225, 255));
    v.hyperlink_color = rgb(120, 185, 255);
    let w = &mut v.widgets;
    w.noninteractive.bg_fill = panel;
    w.noninteractive.weak_bg_fill = panel;
    w.noninteractive.bg_stroke = Stroke::new(1.0, rgb(48, 64, 98));
    w.noninteractive.fg_stroke = Stroke::new(1.0, rgb(212, 224, 244));
    for (s, fill) in [(&mut w.inactive, rgb(36, 52, 86)), (&mut w.hovered, rgb(48, 70, 112)),
                      (&mut w.active, rgb(60, 88, 140)), (&mut w.open, rgb(40, 58, 95))] {
        s.bg_fill = fill;
        s.weak_bg_fill = fill;
        s.fg_stroke = Stroke::new(s.fg_stroke.width, rgb(225, 235, 250));
    }
    w.hovered.bg_stroke = Stroke::new(1.0, rgb(110, 150, 210));
    w.active.bg_stroke = Stroke::new(1.0, rgb(150, 190, 245));
    v
}

/// Warm paper background with brown ink: less glare for long reading sessions.
fn sepia_visuals() -> egui::Visuals {
    let mut v = egui::Visuals::light();
    let paper = rgb(246, 239, 224);
    v.override_text_color = Some(rgb(62, 46, 32));
    v.panel_fill = paper;
    v.window_fill = rgb(250, 244, 231);
    v.extreme_bg_color = rgb(252, 247, 236);
    v.faint_bg_color = rgb(238, 228, 208);
    v.code_bg_color = rgb(238, 228, 208);
    v.window_stroke = Stroke::new(1.0, rgb(190, 170, 140));
    v.selection.bg_fill = rgb(228, 196, 130);
    v.selection.stroke = Stroke::new(1.0, rgb(90, 55, 20));
    v.hyperlink_color = rgb(28, 82, 150);
    let w = &mut v.widgets;
    w.noninteractive.bg_fill = paper;
    w.noninteractive.weak_bg_fill = paper;
    w.noninteractive.bg_stroke = Stroke::new(1.0, rgb(210, 194, 168));
    w.noninteractive.fg_stroke = Stroke::new(1.0, rgb(62, 46, 32));
    for (s, fill) in [(&mut w.inactive, rgb(234, 222, 198)), (&mut w.hovered, rgb(224, 208, 178)),
                      (&mut w.active, rgb(212, 192, 158)), (&mut w.open, rgb(228, 214, 186))] {
        s.bg_fill = fill;
        s.weak_bg_fill = fill;
        s.fg_stroke = Stroke::new(s.fg_stroke.width, rgb(58, 42, 28));
    }
    w.hovered.bg_stroke = Stroke::new(1.0, rgb(150, 120, 80));
    w.active.bg_stroke = Stroke::new(1.0, rgb(110, 80, 45));
    v
}

/// Black on white with strong outlines: readable on a washed-out projector.
fn contrast_visuals() -> egui::Visuals {
    let mut v = egui::Visuals::light();
    v.override_text_color = Some(Color32::BLACK);
    v.panel_fill = Color32::WHITE;
    v.window_fill = Color32::WHITE;
    v.extreme_bg_color = Color32::WHITE;
    v.faint_bg_color = gray(236);
    v.window_stroke = Stroke::new(1.5, gray(40));
    v.selection.bg_fill = rgb(255, 225, 80);
    v.selection.stroke = Stroke::new(2.0, Color32::BLACK);
    v.hyperlink_color = rgb(0, 50, 190);
    let w = &mut v.widgets;
    w.noninteractive.bg_stroke = Stroke::new(1.2, gray(70));
    w.noninteractive.fg_stroke = Stroke::new(1.2, Color32::BLACK);
    for s in [&mut w.inactive, &mut w.hovered, &mut w.active, &mut w.open] {
        s.fg_stroke = Stroke::new(1.6, Color32::BLACK);
    }
    w.inactive.bg_fill = gray(225);
    w.inactive.weak_bg_fill = gray(225);
    w.inactive.bg_stroke = Stroke::new(1.2, gray(60));
    w.hovered.bg_fill = gray(205);
    w.hovered.weak_bg_fill = gray(205);
    w.hovered.bg_stroke = Stroke::new(2.0, Color32::BLACK);
    w.active.bg_fill = gray(185);
    w.active.weak_bg_fill = gray(185);
    w.active.bg_stroke = Stroke::new(2.0, Color32::BLACK);
    v
}
