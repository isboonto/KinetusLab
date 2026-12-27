//! Embedded MuJoCo 3-D view: renders with MuJoCo's own OpenGL renderer straight into the
//! egui window (paint callback), with mouse camera control and trajectory playback.

use std::sync::{Arc, Mutex};
use std::time::Instant;

use eframe::egui::{self, Sense, Ui, vec2};
use eframe::glow::{self, HasContext};

use crate::core::Plant;
use crate::mj::{GlScene, mjtGeom_};

/// The background of a model without a sky: the middle of the built-in models' sky.
const BACKGROUND: [f32; 3] = [0.87, 0.89, 0.95];

/// The GL objects of [`fill_background`], made at the first use.
type Backdrop = Option<(glow::Program, glow::VertexArray, Option<glow::UniformLocation>)>;

/// MuJoCo leaves what it does not draw transparent, which shows as black or white by chance: put
/// `color` ([`BACKGROUND`]) behind its drawing in the view `[left, bottom, width, height]` (only where the alpha
/// is below 1; the rest of the window stays as it is).
unsafe fn fill_background(gl: &glow::Context, made: &mut Backdrop, v: [i32; 4], color: [f32; 3]) {
    unsafe {
        if made.is_none() {
            let vertex = "#version 130\nvoid main() { gl_Position = vec4(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0, 0.0, 1.0); }";
            let fragment = "#version 130\nuniform vec3 c;\nvoid main() { gl_FragColor = vec4(c, 1.0); }";
            let link = || -> Result<_, String> {
                let p = gl.create_program()?;
                for (kind, source) in [(glow::VERTEX_SHADER, vertex), (glow::FRAGMENT_SHADER, fragment)] {
                    let s = gl.create_shader(kind)?;
                    gl.shader_source(s, source);
                    gl.compile_shader(s);
                    gl.attach_shader(p, s);
                    gl.delete_shader(s);
                }
                gl.link_program(p);
                if !gl.get_program_link_status(p) {
                    return Err(gl.get_program_info_log(p));
                }
                Ok((p, gl.create_vertex_array()?, gl.get_uniform_location(p, "c")))
            };
            match link() {
                Ok(x) => *made = Some(x),
                Err(e) => return super::log_line(&format!("3-D background: {e}")),
            }
        }
        let Some((program, vao, place)) = made.as_ref() else { return };
        let depth = gl.is_enabled(glow::DEPTH_TEST);
        let cull = gl.is_enabled(glow::CULL_FACE);
        gl.disable(glow::DEPTH_TEST);
        gl.disable(glow::CULL_FACE);
        gl.viewport(v[0], v[1], v[2], v[3]);
        gl.enable(glow::SCISSOR_TEST);
        gl.scissor(v[0], v[1], v[2], v[3]);
        gl.enable(glow::BLEND);
        gl.blend_equation(glow::FUNC_ADD);
        gl.blend_func(glow::ONE_MINUS_DST_ALPHA, glow::ONE);
        gl.use_program(Some(*program));
        gl.uniform_3_f32(place.as_ref(), color[0], color[1], color[2]);
        gl.bind_vertex_array(Some(*vao));
        gl.draw_arrays(glow::TRIANGLES, 0, 3);
        gl.bind_vertex_array(None);
        gl.use_program(None);
        gl.disable(glow::BLEND);
        if depth {
            gl.enable(glow::DEPTH_TEST);
        }
        if cull {
            gl.enable(glow::CULL_FACE);
        }
    }
}

/// MuJoCo's free camera as a formula, to draw over its picture.
#[derive(Clone, Copy)]
pub struct Projection {
    pos: [f64; 3],
    pub forward: [f64; 3],
    pub right: [f64; 3],
    pub up: [f64; 3],
    /// tan of half the vertical field of view
    half: f64,
    pub distance: f64,
    rect: egui::Rect,
}

impl Projection {
    /// Where the world's point `p` is on the screen (None: behind the camera).
    pub fn at(&self, p: [f64; 3]) -> Option<egui::Pos2> {
        let d: [f64; 3] = std::array::from_fn(|k| p[k] - self.pos[k]);
        let dot = |a: &[f64; 3]| (0..3).map(|k| a[k] * d[k]).sum::<f64>();
        let z = dot(&self.forward);
        if z < 1e-3 * self.distance {
            return None;
        }
        let k = self.rect.height() as f64 / 2.0 / (z * self.half);
        let c = self.rect.center();
        Some(egui::pos2(c.x + (dot(&self.right) * k) as f32, c.y - (dot(&self.up) * k) as f32))
    }

    /// The height of the picture in the world, where the camera looks [m].
    pub fn height(&self) -> f64 {
        2.0 * self.distance * self.half
    }
}

pub struct View3D {
    id: &'static str,
    scene: Option<Arc<Mutex<GlScene>>>,
    backdrop: Arc<Mutex<Backdrop>>,
    name: String,
    pub traj_t: Vec<f64>,
    traj_q: Vec<f64>,
    nq: usize,
    idx: usize,
    playing: bool,
    play_wall: Instant,
    play_sim: f64,
    speed: f64,
    looping: bool,
    /// the camera follows a body (set automatically when a run carries a body far away)
    follow: bool,
    /// (qpos index, body) of every slide joint and free-joint position: what can travel far
    slides: Vec<(usize, i32)>,
    /// where the picture was drawn in the last frame
    rect: egui::Rect,
    /// a double click asks for the starting view (a view of one part has its own, see `take_reset`)
    reset: bool,
    /// the replay was moved to the time now in this frame already (see `advance_now`)
    advanced: bool,
}

impl View3D {
    pub fn new(id: &'static str) -> Self {
        View3D { id, scene: None, backdrop: Default::default(), name: String::new(), traj_t: vec![], traj_q: vec![], nq: 0, idx: 0,
                 playing: false, play_wall: Instant::now(), play_sim: 0.0, speed: 1.0, looping: true,
                 follow: false, slides: vec![], rect: egui::Rect::NOTHING, reset: false, advanced: false }
    }

    pub fn set_plant(&mut self, plant: &Plant) {
        match &self.scene {
            None => self.scene = Some(Arc::new(Mutex::new(GlScene::new(&plant.model)))),
            Some(s) => {
                // built-in systems only change numeric parameters -> keep the GL context
                let keep = plant.name == self.name && plant.sysdef.is_some();
                s.lock().unwrap().set_model(&plant.model, keep)
            }
        }
        if plant.name != self.name {
            self.name = plant.name.clone();
            self.reset_camera();
        }
        self.traj_t.clear();
        self.traj_q.clear();
        self.nq = plant.nq();
        let m = &plant.model;
        self.slides = (0..m.njnt()).flat_map(|j| {
            let (a, b) = (m.jnt_qposadr()[j] as usize, m.jnt_bodyid()[j]);
            match m.jnt_type()[j] {
                0 => vec![(a, b), (a + 1, b), (a + 2, b)], // free joint: x, y, z
                2 => vec![(a, b)],                          // slide joint
                _ => vec![],
            }
        }).collect();
        self.set_follow(None);
        self.playing = false;
    }

    /// Model name and camera, to give another view of the same model the same viewpoint.
    pub fn camera(&self) -> Option<(String, crate::ffi::mjvCamera)> {
        let s = self.scene.as_ref()?;
        Some((self.name.clone(), s.lock().unwrap().cam))
    }

    /// Use the camera of another view if it shows the same model; true when applied.
    pub fn set_camera(&mut self, name: &str, cam: crate::ffi::mjvCamera) -> bool {
        match &self.scene {
            Some(s) if self.name == name => {
                s.lock().unwrap().cam = cam;
                true
            }
            _ => false,
        }
    }

    pub fn reset_camera(&mut self) {
        let Some(s) = &self.scene else { return };
        let mut s = s.lock().unwrap();
        let m = s.model().clone();
        s.data.forward();
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        let mut any = false;
        // the moving parts first; then the small static parts near them (a base, a post), not the
        // scenery far away (the cones along a road would push the camera hundreds of metres back)
        let (mut mlo, mut mhi) = ([f64::MAX; 3], [f64::MIN; 3]);
        let mut moving = false;
        for g in 0..m.ngeom() {
            if m.geom_type()[g] != mjtGeom_::mjGEOM_PLANE as i32 && m.body_weldid()[m.geom_bodyid()[g] as usize] != 0 {
                let r = if m.geom_rbound()[g] > 0.0 { m.geom_rbound()[g] } else { 0.1 };
                let p = s.data.geom_xpos(g);
                for k in 0..3 {
                    mlo[k] = mlo[k].min(p[k] - r);
                    mhi[k] = mhi[k].max(p[k] + r);
                }
                moving = true;
            }
        }
        for g in 0..m.ngeom() {
            if m.geom_type()[g] == mjtGeom_::mjGEOM_PLANE as i32 {
                continue;
            }
            let r = if m.geom_rbound()[g] > 0.0 { m.geom_rbound()[g] } else { 0.1 };
            let stat = m.body_weldid()[m.geom_bodyid()[g] as usize] == 0;
            if stat && (r > 0.6 || m.geom_group()[g] == 1) {
                continue; // long static scenery (rails, posts), or marked as scenery, shouldn't dictate the framing
            }
            let p = s.data.geom_xpos(g);
            if stat && moving && (0..3).any(|k| p[k] < mlo[k] - 2.0 || p[k] > mhi[k] + 2.0) {
                continue;
            }
            // a moving part may turn: the ball around it; a fixed one: its real size (the ball around a
            // rig's long legs would push the camera back)
            let (p, h) = if stat { s.data.geom_world_box(g) } else { (p, [r; 3]) };
            for k in 0..3 {
                lo[k] = lo[k].min(p[k] - h[k]);
                hi[k] = hi[k].max(p[k] + h[k]);
            }
            any = true;
        }
        let (center, extent) = if any {
            ([(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0],
             (0..3).map(|k| hi[k] - lo[k]).fold(0.0, f64::max))
        } else {
            (m.stat_center(), 2.0 * m.stat_extent())
        };
        s.cam.r#type = crate::ffi::mjtCamera_::mjCAMERA_FREE;
        s.cam.lookat = center;
        s.cam.distance = (1.5 * extent).max(1.0);
        s.cam.azimuth = 90.0;
        s.cam.elevation = -12.0;
    }

    /// Follow `body` with the camera (None: free camera).
    fn set_follow(&mut self, body: Option<i32>) {
        self.follow = body.is_some();
        if let Some(s) = &self.scene {
            let mut s = s.lock().unwrap();
            match body {
                Some(b) => {
                    s.cam.r#type = crate::ffi::mjtCamera_::mjCAMERA_TRACKING;
                    s.cam.trackbodyid = b;
                }
                None => s.cam.r#type = crate::ffi::mjtCamera_::mjCAMERA_FREE,
            }
        }
    }

    /// Move the camera back far enough to show all that turns with `body` when the view follows it
    /// (the camera looks at its centre of mass): a cart's pole, upright or fallen.
    fn step_back(&mut self, body: i32) {
        let Some(s) = &self.scene else { return };
        let mut s = s.lock().unwrap();
        let m = s.model().clone();
        s.data.forward();
        let c = s.data.body_xpos(body as usize);
        let root = m.body_rootid()[body as usize];
        let reach = (0..m.ngeom()).filter(|&g| m.body_rootid()[m.geom_bodyid()[g] as usize] == root).map(|g| {
            let p = s.data.geom_xpos(g);
            (0..3).map(|k| (p[k] - c[k]).powi(2)).sum::<f64>().sqrt() + m.geom_rbound()[g].max(0.0)
        }).fold(0.0, f64::max);
        // half of MuJoCo's 45° view, with a margin
        let d = 1.15 * reach / 22.5f64.to_radians().tan();
        s.cam.distance = s.cam.distance.max(d);
    }

    /// Draw one part alone on the plain background of the block diagram (None: the whole model).
    pub fn set_only(&mut self, part: Option<crate::mj::OnlyPart>) {
        if let Some(s) = &self.scene {
            s.lock().unwrap().only = part;
        }
    }

    /// Look at `p` from `distance`, `azimuth` and `elevation` [deg] (None: as it is).
    pub fn look_at(&mut self, p: [f64; 3], from: Option<(f64, f64, f64)>) {
        let Some(s) = &self.scene else { return };
        let mut s = s.lock().unwrap();
        s.cam.r#type = crate::ffi::mjtCamera_::mjCAMERA_FREE;
        s.cam.lookat = p;
        if let Some((d, az, el)) = from {
            (s.cam.distance, s.cam.azimuth, s.cam.elevation) = (d, az, el);
        }
    }

    /// The point the camera looks at.
    pub fn target(&self) -> Option<[f64; 3]> {
        self.scene.as_ref().map(|s| s.lock().unwrap().cam.lookat)
    }

    /// Was the picture double-clicked since the last call?
    pub fn take_reset(&mut self) -> bool {
        std::mem::take(&mut self.reset)
    }

    /// The index of the moment shown in the trajectory.
    pub fn index(&self) -> usize {
        self.idx
    }

    /// Where the picture is on the screen.
    pub fn rect(&self) -> egui::Rect {
        self.rect
    }

    /// The camera as it draws the picture: points of the world → points of the screen.
    pub fn projection(&self) -> Option<Projection> {
        let s = self.scene.as_ref()?.lock().unwrap();
        let (az, el) = (s.cam.azimuth.to_radians(), s.cam.elevation.to_radians());
        let forward = [el.cos() * az.cos(), el.cos() * az.sin(), el.sin()];
        let right = [az.sin(), -az.cos(), 0.0];
        let up = [right[1] * forward[2] - right[2] * forward[1], right[2] * forward[0] - right[0] * forward[2],
                  right[0] * forward[1] - right[1] * forward[0]];
        let half = (s.model().raw().vis.global.fovy as f64 / 2.0).to_radians().tan();
        Some(Projection { pos: std::array::from_fn(|k| s.cam.lookat[k] - s.cam.distance * forward[k]), forward, right, up, half,
                          distance: s.cam.distance, rect: self.rect })
    }

    /// The body that travels furthest in the trajectory, if it leaves the 3-D view: more than 0.8 of the
    /// camera's distance (the picture is about 1.3 of it wide), or 2.5 m.
    fn far_body(&self) -> Option<i32> {
        let n = self.traj_t.len();
        if self.nq == 0 || n == 0 {
            return None;
        }
        let far = self.scene.as_ref().map_or(2.5, |s| (0.8 * s.lock().unwrap().cam.distance).clamp(1.0, 2.5));
        self.slides.iter().map(|&(i, b)| {
            let col = (0..n).map(|k| self.traj_q[k * self.nq + i]);
            let (lo, hi) = col.fold((f64::MAX, f64::MIN), |(lo, hi), v| (lo.min(v), hi.max(v)));
            (hi - lo, b)
        }).filter(|(r, _)| *r > far).max_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, b)| b)
    }

    pub fn set_trajectory(&mut self, t: Vec<f64>, qpos: Vec<f64>, autoplay: bool) {
        self.traj_t = t;
        self.traj_q = qpos;
        if let Some(b) = self.far_body() {
            if !self.follow {
                self.step_back(b);
            }
            self.set_follow(Some(b));
        }
        self.idx = 0;
        self.show_index(0);
        if autoplay { self.play() } else { self.playing = false }
    }

    pub fn show_qpos(&mut self, q: &[f64]) {
        if let Some(s) = &self.scene {
            let mut s = s.lock().unwrap();
            let n = s.data.qpos().len().min(q.len());
            s.data.qpos()[..n].copy_from_slice(&q[..n]);
        }
    }

    /// How far into the run the picture is [s] (its propellers turn with it).
    pub fn show_time(&mut self, t: f64) {
        if let Some(s) = &self.scene {
            s.lock().unwrap().time = t;
        }
    }

    fn show_index(&mut self, i: usize) {
        if self.traj_t.is_empty() {
            return;
        }
        let i = i.min(self.traj_t.len() - 1);
        // the time moves on even with nothing to draw (nq = 0)
        self.idx = i;
        if self.nq == 0 || self.traj_q.len() < (i + 1) * self.nq {
            return;
        }
        let q = self.traj_q[i * self.nq..(i + 1) * self.nq].to_vec();
        self.show_qpos(&q);
        self.show_time(self.traj_t[i] - self.traj_t[0]);
    }

    pub fn play(&mut self) {
        if self.traj_t.is_empty() {
            return;
        }
        if self.idx + 1 >= self.traj_t.len() {
            self.idx = 0;
        }
        self.play_sim = self.traj_t[self.idx];
        self.play_wall = Instant::now();
        self.playing = true;
    }

    pub fn stop(&mut self) {
        self.playing = false;
    }

    /// Whether the replay is playing.
    pub fn is_playing(&self) -> bool {
        self.playing
    }

    /// Stop and show the start of the trajectory (▶ Run starts over).
    pub fn rewind(&mut self) {
        self.playing = false;
        self.show_index(0);
    }

    /// Current playback time (for the plot cursor), if a trajectory is loaded.
    pub fn time(&self) -> Option<f64> {
        self.traj_t.get(self.idx).copied()
    }

    /// The replay speed (1 = real time).
    pub fn speed(&self) -> f64 {
        self.speed
    }

    /// Set the replay speed, carrying on from the frame shown.
    pub fn set_speed(&mut self, s: f64) {
        self.play_sim = self.time().unwrap_or(0.0);
        self.play_wall = Instant::now();
        self.speed = s;
    }

    /// Move the replay to the time now (called each frame by the view, and by the Scopes, which follow
    /// the replay even while the 3-D view is not drawn). True while it plays.
    pub fn advance(&mut self) -> bool {
        if !self.playing || self.traj_t.is_empty() {
            return false;
        }
        let t0 = self.traj_t[0];
        let t1 = *self.traj_t.last().unwrap();
        let mut t = self.play_sim + self.play_wall.elapsed().as_secs_f64() * self.speed;
        if t > t1 {
            if self.looping {
                self.play_sim = t0;
                self.play_wall = Instant::now();
                t = t0;
            } else {
                t = t1;
                self.playing = false;
            }
        }
        let i = self.traj_t.partition_point(|&x| x < t);
        self.show_index(i);
        true
    }

    /// [`advance`](Self::advance) before the view is drawn, so what a page writes beside it is for the
    /// moment it shows.
    pub fn advance_now(&mut self) {
        self.advance();
        self.advanced = true;
    }

    pub fn ui(&mut self, ui: &mut Ui, height: f32, playback: bool) {
        // advance playback
        if !std::mem::take(&mut self.advanced) {
            self.advance();
        }
        if self.playing {
            ui.ctx().request_repaint();
        }

        let bar_h = if playback { 26.0 } else { 0.0 };
        let size = vec2(ui.available_width(), (height - bar_h).max(120.0));
        let (rect, resp) = ui.allocate_exact_size(size, Sense::click_and_drag());
        self.rect = rect;
        if let Some(s) = self.scene.clone() {
            {
                let mut s = s.lock().unwrap();
                let d = resp.drag_delta();
                if resp.dragged_by(egui::PointerButton::Primary) {
                    s.cam.azimuth -= 0.4 * d.x as f64;
                    s.cam.elevation = (s.cam.elevation - 0.4 * d.y as f64).clamp(-89.0, 89.0);
                } else if resp.dragged_by(egui::PointerButton::Secondary) || resp.dragged_by(egui::PointerButton::Middle) {
                    let (az, el) = (s.cam.azimuth.to_radians(), s.cam.elevation.to_radians());
                    let right = [az.sin(), -az.cos(), 0.0];
                    let fwd = [el.cos() * az.cos(), el.cos() * az.sin(), el.sin()];
                    let up = [right[1] * fwd[2] - right[2] * fwd[1], right[2] * fwd[0] - right[0] * fwd[2],
                              right[0] * fwd[1] - right[1] * fwd[0]];
                    let k = s.cam.distance / rect.height().max(1.0) as f64;
                    for i in 0..3 {
                        s.cam.lookat[i] += k * (-(d.x as f64) * right[i] + d.y as f64 * up[i]);
                    }
                }
                if resp.hovered() {
                    let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                    if scroll != 0.0 {
                        s.cam.distance = (s.cam.distance * (1.0 - 0.0015 * scroll as f64)).clamp(0.05, 100.0);
                    }
                }
            }
            if resp.double_clicked() {
                self.reset_camera();
                self.reset = true;
            }
            let sc = s.clone();
            let canvas = super::theme::pal().canvas;
            let backdrop = self.backdrop.clone();
            let cb = egui_glow::CallbackFn::new(move |info, painter| {
                let gl = painter.gl();
                // WP57: a GL error left by egui before MuJoCo draws (logged, then cleared)
                let e0 = unsafe { gl.get_error() };
                if e0 != glow::NO_ERROR {
                    super::log_line(&format!("GL error 0x{e0:x} before MuJoCo's drawing"));
                }
                // MuJoCo draws with the fixed-function pipeline: clear egui's shader/buffer bindings first.
                unsafe {
                    gl.use_program(None);
                    gl.bind_vertex_array(None);
                    gl.bind_buffer(glow::ARRAY_BUFFER, None);
                    gl.bind_buffer(glow::ELEMENT_ARRAY_BUFFER, None);
                    gl.active_texture(glow::TEXTURE0);
                    gl.bind_texture(glow::TEXTURE_2D, None);
                    gl.disable(glow::BLEND);
                }
                let vp = info.viewport_in_pixels();
                if let Ok(mut s) = sc.lock() {
                    unsafe { s.paint((vp.left_px, vp.from_bottom_px, vp.width_px, vp.height_px)) };
                    if s.only.is_some() || !s.model().has_skybox() {
                        let color = if s.only.is_some() { [canvas.r(), canvas.g(), canvas.b()].map(|c| c as f32 / 255.0) } else { BACKGROUND };
                        if let Ok(mut b) = backdrop.lock() {
                            unsafe { fill_background(gl, &mut b, [vp.left_px, vp.from_bottom_px, vp.width_px, vp.height_px], color) };
                        }
                    }
                }
                // WP57 (F315): give egui back the pixel-store state its texture uploads assume. egui_glow
                // sets only UNPACK_ALIGNMENT before uploading new glyphs; a row length, skip or unpack
                // buffer left by MuJoCo (it uploads its own fonts and textures when a model arrives)
                // would scramble the glyphs drawn from then on, in every window.
                unsafe {
                    let e1 = gl.get_error();
                    if e1 != glow::NO_ERROR {
                        super::log_line(&format!("GL error 0x{e1:x} after MuJoCo's drawing"));
                    }
                    gl.bind_buffer(glow::PIXEL_UNPACK_BUFFER, None);
                    gl.bind_buffer(glow::PIXEL_PACK_BUFFER, None);
                    gl.pixel_store_i32(glow::UNPACK_ROW_LENGTH, 0);
                    gl.pixel_store_i32(glow::UNPACK_SKIP_ROWS, 0);
                    gl.pixel_store_i32(glow::UNPACK_SKIP_PIXELS, 0);
                    gl.pixel_store_i32(glow::UNPACK_ALIGNMENT, 4);
                    gl.pixel_store_i32(glow::PACK_ALIGNMENT, 4);
                    gl.active_texture(glow::TEXTURE0);
                    gl.bind_texture(glow::TEXTURE_2D, None);
                    gl.use_program(None);
                    gl.bind_framebuffer(glow::FRAMEBUFFER, None);
                }
            });
            ui.painter().add(egui::PaintCallback { rect, callback: Arc::new(cb) });
        }

        if playback {
            ui.horizontal(|ui| {
                let enabled = self.traj_t.len() > 1;
                ui.add_enabled_ui(enabled, |ui| {
                    if ui.button(if self.playing { "⏸ Pause" } else { "▶ Play" }).clicked() {
                        if self.playing { self.stop() } else { self.play() }
                    }
                    let n = self.traj_t.len().max(1);
                    let mut i = self.idx;
                    let w = (ui.available_width() - 295.0).max(30.0); // room for t, speed, Loop and Follow
                    ui.spacing_mut().slider_width = w;
                    if ui.add(egui::Slider::new(&mut i, 0..=n - 1).show_value(false)).changed() {
                        self.show_index(i);
                        if self.playing {
                            self.play_sim = self.traj_t[self.idx];
                            self.play_wall = Instant::now();
                        }
                    }
                    ui.label(format!("t = {:.3} s", self.time().unwrap_or(0.0)));
                    egui::ComboBox::from_id_salt((self.id, "speed")).width(56.0)
                        .selected_text(format!("{}x", self.speed))
                        .show_ui(ui, |ui| {
                            for s in [0.1, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0] {
                                if ui.selectable_label(self.speed == s, format!("{s}x")).clicked() {
                                    self.set_speed(s);
                                }
                            }
                        });
                    ui.checkbox(&mut self.looping, "Loop");
                    let mut f = self.follow;
                    if ui.checkbox(&mut f, "Follow").on_hover_text("The camera follows the moving body (on by itself when a body \
                                                                    travels out of view, like a car)").changed() {
                        let b = if f { Some(self.far_body().or_else(|| self.slides.first().map(|s| s.1)).unwrap_or(1)) } else { None };
                        self.set_follow(b);
                    }
                });
            });
        }
    }
}
