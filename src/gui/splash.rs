//! The old-style splash screens of KinetusLab and Julia Editor: a borderless picture with the
//! program's icon, name and version and a status line, shown while the program loads. The window
//! then becomes the program's own window (`finish`). Each program has its own look (`Look`).

use std::time::Instant;

use eframe::egui::{self, Color32, Ui, vec2};

/// Size of a splash window.
pub const SIZE: [f32; 2] = [620.0, 340.0];

/// The colours and words of one program's splash.
pub struct Look {
    pub title: &'static str,
    pub subtitle: &'static str,
    pub footer: &'static str,
    /// gradient, top and bottom
    pub top: Color32,
    pub bottom: Color32,
    /// the line above the status band, and the spinner
    pub accent: Color32,
    /// the subtitle, version and footer
    pub soft: Color32,
}

/// KinetusLab: deep blue, like its pendulum icon.
pub const MUJOCO_LAB: Look = Look {
    title: "KinetusLab",
    subtitle: "System Modelling and Analysis",
    footer: "MuJoCo and Control blocks  ·  Analysis  ·  Model Editor  ·  Scopes",
    top: Color32::from_rgb(22, 40, 78),
    bottom: Color32::from_rgb(10, 18, 38),
    accent: Color32::from_rgb(90, 150, 235),
    soft: Color32::from_rgb(160, 182, 220),
};

/// Julia Editor: deep purple, like its command-window icon.
pub const JULIA_LAB: Look = Look {
    title: "Julia Editor",
    subtitle: "Julia IDE for KinetusLab",
    footer: "Julia  ·  Makie  ·  Pluto  ·  KinetusLab.jl",
    top: Color32::from_rgb(58, 30, 92),
    bottom: Color32::from_rgb(24, 12, 42),
    accent: Color32::from_rgb(190, 140, 250),
    soft: Color32::from_rgb(200, 180, 230),
};

/// What the status line shows.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum State {
    Busy,
    Ready,
    Failed,
}

pub struct Splash {
    pub since: Instant,
    pub look: &'static Look,
    pub logo: Option<egui::TextureHandle>,
    /// stays up (MUJOCO_LAB_SPLASH / MUJOCO_LAB_IDE_SPLASH = hold, for screenshots)
    pub hold: bool,
}

impl Splash {
    pub fn new(ctx: &egui::Context, look: &'static Look, icon: super::Icon, hold: bool) -> Splash {
        Splash { since: Instant::now(), look, logo: super::icon_texture(ctx, icon), hold }
    }

    pub fn secs(&self) -> f32 {
        self.since.elapsed().as_secs_f32()
    }

    /// Did the user click it or press Esc (skip it)?
    pub fn skipped(ui: &Ui) -> bool {
        ui.input(|i| i.pointer.any_click() || i.key_pressed(egui::Key::Escape))
    }

    /// Draw the splash over the whole window.
    pub fn draw(&self, ui: &mut Ui, status: &str, state: State) {
        let l = self.look;
        let t = self.secs();
        ui.ctx().request_repaint_after(std::time::Duration::from_millis(40));
        let rect = ui.max_rect();
        let p = ui.painter();
        let mut mesh = egui::Mesh::default();
        mesh.colored_vertex(rect.left_top(), l.top);
        mesh.colored_vertex(rect.right_top(), l.top);
        mesh.colored_vertex(rect.left_bottom(), l.bottom);
        mesh.colored_vertex(rect.right_bottom(), l.bottom);
        mesh.add_triangle(0, 1, 2);
        mesh.add_triangle(1, 2, 3);
        p.add(mesh);
        let band = egui::Rect::from_min_max(egui::pos2(rect.left(), rect.top() + rect.height() * 0.68), rect.right_bottom());
        p.rect_filled(band, 0.0, Color32::from_rgba_unmultiplied(255, 255, 255, 14));
        p.line_segment([band.left_top(), band.right_top()], egui::Stroke::new(1.0, l.accent));
        let pad = 34.0;
        let logo_rect = egui::Rect::from_min_size(egui::pos2(rect.left() + pad, rect.top() + pad + 6.0), vec2(112.0, 112.0));
        if let Some(logo) = &self.logo {
            p.image(logo.id(), logo_rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
        }
        let x = logo_rect.right() + 26.0;
        let white = Color32::from_rgb(240, 244, 252);
        p.text(egui::pos2(x, logo_rect.top() + 4.0), egui::Align2::LEFT_TOP, l.title, egui::FontId::proportional(44.0), white);
        p.text(egui::pos2(x, logo_rect.top() + 60.0), egui::Align2::LEFT_TOP, l.subtitle, egui::FontId::proportional(18.0), l.soft);
        p.text(egui::pos2(x, logo_rect.top() + 86.0), egui::Align2::LEFT_TOP,
               format!("Version {}", env!("CARGO_PKG_VERSION")), egui::FontId::proportional(14.0), l.soft);
        // the status line with a spinner (a dot when it is done)
        let y = band.top() + 30.0;
        let c = egui::pos2(rect.left() + pad + 9.0, y);
        match state {
            State::Busy => {
                let a0 = t * 5.0;
                let pts: Vec<egui::Pos2> = (0..=24).map(|k| {
                    let a = a0 + k as f32 / 24.0 * 4.4;
                    c + 9.0 * vec2(a.cos(), a.sin())
                }).collect();
                p.add(egui::Shape::line(pts, egui::Stroke::new(2.5, l.accent)));
            }
            State::Ready => {
                p.circle_filled(c, 6.0, Color32::from_rgb(110, 210, 130));
            }
            State::Failed => {
                p.circle_filled(c, 6.0, Color32::from_rgb(230, 110, 100));
            }
        }
        p.text(egui::pos2(c.x + 22.0, y), egui::Align2::LEFT_CENTER, status, egui::FontId::proportional(16.0), white);
        p.text(egui::pos2(rect.left() + pad, rect.bottom() - 18.0), egui::Align2::LEFT_CENTER, l.footer,
               egui::FontId::proportional(12.5), l.soft);
        p.text(egui::pos2(rect.right() - pad, rect.bottom() - 18.0), egui::Align2::RIGHT_CENTER, "Click to skip",
               egui::FontId::proportional(12.5), l.soft);
        // drag the borderless window
        let r = ui.interact(rect, ui.id().with("splash_drag"), egui::Sense::drag());
        if r.drag_started() {
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::StartDrag);
        }
    }
}

/// "Loading..." with 1 to 3 dots that move.
pub fn dots(text: &str, t: f32) -> String {
    format!("{text}{}", ".".repeat(1 + (t * 2.0) as usize % 3))
}

/// Turn the splash window into the program's window: frame, size, place (centred when `pos` is
/// None), maximized.
pub fn finish(ctx: &egui::Context, size: [f32; 2], min: [f32; 2], pos: Option<egui::Pos2>, maximized: bool) {
    let size = vec2(size[0], size[1]);
    ctx.send_viewport_cmd(egui::ViewportCommand::Decorations(true));
    ctx.send_viewport_cmd(egui::ViewportCommand::Resizable(true));
    ctx.send_viewport_cmd(egui::ViewportCommand::MinInnerSize(vec2(min[0], min[1])));
    ctx.send_viewport_cmd(egui::ViewportCommand::InnerSize(size));
    let pos = pos.or_else(|| ctx.input(|i| i.viewport().monitor_size)
        .map(|m| ((m - size) * 0.5 - vec2(0.0, 20.0)).max(egui::Vec2::ZERO).to_pos2()));
    if let Some(p) = pos {
        ctx.send_viewport_cmd(egui::ViewportCommand::OuterPosition(p));
    }
    if maximized {
        ctx.send_viewport_cmd(egui::ViewportCommand::Maximized(true));
    }
    ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
}

/// Is the splash wanted? `env` (0 / 1 / hold) overrides the setting `key` (on unless turned off);
/// screenshots and size tests have none unless the variable asks for it. Returns (show, hold).
pub fn wanted(env: &str, key: &str) -> (bool, bool) {
    let v = std::env::var(env).ok();
    let hold = v.as_deref() == Some("hold");
    let show = match v.as_deref() {
        Some("0") => false,
        Some(_) => true,
        None => std::env::var_os("MUJOCO_LAB_SCREENSHOT").is_none() && std::env::var_os("MUJOCO_LAB_SIZE").is_none()
            && setting_on(key),
    };
    (show, hold)
}

/// The setting `key` (on unless turned off).
pub fn setting_on(key: &str) -> bool {
    super::read_settings().get(key).and_then(|v| v.as_bool()).unwrap_or(true)
}
