//! Thin, safe(ish) wrapper over the MuJoCo C API (our own bindings in [`crate::ffi`]).
//!
//! Only what KinetusLab needs: compiling models, owning `mjData`, state get/set,
//! stepping, finite-difference linearisation and the OpenGL renderer.

use std::ffi::{CStr, CString};
use std::path::Path;
use std::sync::{Arc, Mutex};

use crate::ffi;
use nalgebra::DMatrix;

pub use ffi::{mjtGeom_, mjtJoint_, mjtObj_, mjtState_};

pub const STATE_FULL: i32 = mjtState_::mjSTATE_FULLPHYSICS;
pub const STATE_QPOS: i32 = mjtState_::mjSTATE_QPOS;
pub const STATE_QVEL: i32 = mjtState_::mjSTATE_QVEL;
pub const STATE_ACT: i32 = mjtState_::mjSTATE_ACT;

static CWD_LOCK: Mutex<()> = Mutex::new(());

/// A compiled MuJoCo model (owns its `mjModel*`). MuJoCo never mutates `mjModel`
/// during simulation, so sharing it read-only between threads is safe.
pub struct Model {
    raw: *mut ffi::mjModel,
}
unsafe impl Send for Model {}
unsafe impl Sync for Model {}

impl Drop for Model {
    fn drop(&mut self) {
        unsafe { ffi::mj_deleteModel(self.raw) }
    }
}

fn c_message(buf: &[std::os::raw::c_char]) -> String {
    unsafe { CStr::from_ptr(buf.as_ptr()) }.to_string_lossy().trim().to_string()
}

impl Model {
    /// Compile MJCF text (parse to an mjSpec, then compile). Relative asset paths are
    /// resolved from `base_dir`.
    pub fn from_xml(xml: &str, base_dir: Option<&Path>) -> Result<Arc<Model>, String> {
        let cxml = CString::new(xml).map_err(|_| "XML contains a NUL byte".to_string())?;
        let _g = CWD_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let old = std::env::current_dir().ok();
        if let Some(d) = base_dir {
            let _ = std::env::set_current_dir(d);
        }
        let res = unsafe {
            let mut err = [0 as std::os::raw::c_char; 1024];
            let spec = ffi::mj_parseXMLString(cxml.as_ptr(), std::ptr::null(), err.as_mut_ptr(), err.len() as i32);
            if spec.is_null() {
                Err(c_message(&err))
            } else {
                let m = ffi::mj_compile(spec, std::ptr::null());
                let r = if m.is_null() {
                    let e = ffi::mjs_getError(spec);
                    Err(if e.is_null() { "compilation failed".into() } else { CStr::from_ptr(e).to_string_lossy().trim().to_string() })
                } else {
                    Ok(m)
                };
                ffi::mj_deleteSpec(spec);
                r
            }
        };
        if let Some(o) = old {
            let _ = std::env::set_current_dir(o);
        }
        let raw = res.map_err(|e| if e.is_empty() { "unknown MuJoCo error".into() } else { e })?;
        unsafe {
            // large offscreen buffer for crisp shadows in the embedded view
            (*raw).vis.global.offwidth = (*raw).vis.global.offwidth.max(2048);
            (*raw).vis.global.offheight = (*raw).vis.global.offheight.max(2048);
        }
        Ok(Arc::new(Model { raw }))
    }

    /// A private copy for linearisation: explicit Euler with implicit damping off, first-order
    /// activations integrated by Euler (filterexact → filter) and no `actearly`. One step of this
    /// copy is exactly  v⁺ = v + h·q̈(x, u),  act⁺ = act + h·ȧct(x, u),  so finite differences of
    /// it give the continuous-time Jacobians without discretisation error (the model's own
    /// integrator, implicit damping and exact filters only change how a step is taken).
    pub fn linearization_copy(&self) -> Arc<Model> {
        unsafe {
            let raw = ffi::mj_copyModel(std::ptr::null_mut(), self.raw);
            assert!(!raw.is_null(), "mj_copyModel failed");
            (*raw).opt.integrator = ffi::mjtIntegrator_::mjINT_EULER;
            // Coulomb friction and joint limits are left out of the linear model, as MATLAB's
            // linearize ignores Coulomb friction (they are not smooth at rest)
            (*raw).opt.disableflags |= ffi::mjtDisableBit_::mjDSBL_EULERDAMP | ffi::mjtDisableBit_::mjDSBL_FRICTIONLOSS
                                       | ffi::mjtDisableBit_::mjDSBL_LIMIT;
            let nu = (*raw).nu as usize;
            for i in 0..nu {
                let dt = (*raw).actuator_dyntype.add(i);
                if *dt == ffi::mjtDyn_::mjDYN_FILTEREXACT {
                    *dt = ffi::mjtDyn_::mjDYN_FILTER;
                }
                *(*raw).actuator_actearly.add(i) = 0;
            }
            Arc::new(Model { raw })
        }
    }

    /// [`linearization_copy`](Self::linearization_copy) with dense constraint Jacobians, as
    /// [`crate::closed`] reads them.
    pub fn constraint_copy(&self) -> Arc<Model> {
        let m = self.linearization_copy();
        unsafe { (*m.raw).opt.jacobian = ffi::mjtJacobian_::mjJAC_DENSE };
        m
    }

    /// Number of equality constraints.
    pub fn neq(&self) -> usize { self.raw().neq as usize }

    #[inline]
    pub fn raw(&self) -> &ffi::mjModel {
        unsafe { &*self.raw }
    }
    #[inline]
    pub fn ptr(&self) -> *const ffi::mjModel {
        self.raw
    }

    pub fn nq(&self) -> usize { self.raw().nq as usize }
    pub fn nv(&self) -> usize { self.raw().nv as usize }
    pub fn nu(&self) -> usize { self.raw().nu as usize }
    pub fn na(&self) -> usize { self.raw().na as usize }
    pub fn njnt(&self) -> usize { self.raw().njnt as usize }
    pub fn ngeom(&self) -> usize { self.raw().ngeom as usize }
    /// A sky texture: MuJoCo then paints the background itself.
    pub fn has_skybox(&self) -> bool {
        self.islice(self.raw().tex_type, self.raw().ntex as usize).contains(&ffi::mjtTexture_::mjTEXTURE_SKYBOX)
    }
    pub fn nsensor(&self) -> usize { self.raw().nsensor as usize }
    pub fn nsensordata(&self) -> usize { self.raw().nsensordata as usize }
    pub fn nbody(&self) -> usize { self.raw().nbody as usize }
    pub fn timestep(&self) -> f64 { self.raw().opt.timestep }
    #[allow(non_upper_case_globals)]
    pub fn integrator_name(&self) -> &'static str {
        use ffi::mjtIntegrator_::*;
        match self.raw().opt.integrator {
            mjINT_EULER => "euler",
            mjINT_RK4 => "rk4",
            mjINT_IMPLICIT => "implicit",
            mjINT_IMPLICITFAST => "implicitfast",
            mjINT_DISCRETE => "discrete",
            _ => "?",
        }
    }
    /// The non-smooth parts the linear model leaves out: "Coulomb friction", "joint limits",
    /// "actuator force limits" (empty if none).
    pub fn nonsmooth(&self) -> Vec<&'static str> {
        let r = self.raw();
        let mut v = vec![];
        // (a closed mechanism's loop joint carries its friction and stops on a fixed tendon)
        let nt = r.ntendon as usize;
        if self.fslice(r.dof_frictionloss, self.nv()).iter().chain(self.fslice(r.tendon_frictionloss, nt)).any(|f| *f > 0.0) {
            v.push("Coulomb friction");
        }
        let lim = |p: *const u8, n: usize| n > 0 && !p.is_null() && unsafe { std::slice::from_raw_parts(p, n) }.iter().any(|b| *b != 0);
        if lim(r.jnt_limited as *const u8, self.njnt()) || lim(r.tendon_limited as *const u8, nt) {
            v.push("joint limits");
        }
        if lim(r.actuator_forcelimited as *const u8, self.nu()) {
            v.push("actuator force limits");
        }
        v
    }
    /// One sentence for the pages that use the linear model, or None.
    pub fn nonsmooth_note(&self) -> Option<String> {
        let v = self.nonsmooth();
        (!v.is_empty()).then(|| format!("{} {} not in the linear model (as MATLAB's linearize leaves out Coulomb friction).",
                                        join_and(&v), if v == ["Coulomb friction"] { "is" } else { "are" }))
    }
    pub fn stat_center(&self) -> [f64; 3] { self.raw().stat.center }
    pub fn stat_extent(&self) -> f64 { self.raw().stat.extent }

    fn islice(&self, p: *const i32, n: usize) -> &[i32] {
        if n == 0 || p.is_null() { &[] } else { unsafe { std::slice::from_raw_parts(p, n) } }
    }
    fn fslice(&self, p: *const f64, n: usize) -> &[f64] {
        if n == 0 || p.is_null() { &[] } else { unsafe { std::slice::from_raw_parts(p, n) } }
    }
    pub fn jnt_type(&self) -> &[i32] { self.islice(self.raw().jnt_type, self.njnt()) }
    pub fn jnt_qposadr(&self) -> &[i32] { self.islice(self.raw().jnt_qposadr, self.njnt()) }
    pub fn jnt_bodyid(&self) -> &[i32] { self.islice(self.raw().jnt_bodyid, self.njnt()) }
    pub fn jnt_dofadr(&self) -> &[i32] { self.islice(self.raw().jnt_dofadr, self.njnt()) }
    pub fn sensor_adr(&self) -> &[i32] { self.islice(self.raw().sensor_adr, self.nsensor()) }
    pub fn sensor_dim(&self) -> &[i32] { self.islice(self.raw().sensor_dim, self.nsensor()) }
    pub fn sensor_objtype(&self) -> &[i32] { self.islice(self.raw().sensor_objtype, self.nsensor()) }
    pub fn sensor_objid(&self) -> &[i32] { self.islice(self.raw().sensor_objid, self.nsensor()) }
    pub fn sensor_type(&self) -> &[i32] { self.islice(self.raw().sensor_type, self.nsensor()) }
    pub fn actuator_trntype(&self) -> &[i32] { self.islice(self.raw().actuator_trntype, self.nu()) }
    /// two ids per actuator (the transmission target first)
    /// Coulomb friction (frictionloss) per DoF.
    pub fn dof_frictionloss(&self) -> &[f64] { self.fslice(self.raw().dof_frictionloss, self.nv()) }
    /// actuator gears, 6 per actuator
    pub fn actuator_gear(&self) -> &[f64] { self.fslice(self.raw().actuator_gear, 6 * self.nu()) }
    pub fn actuator_trnid(&self) -> &[i32] { self.islice(self.raw().actuator_trnid, 2 * self.nu()) }
    /// first activation of each actuator (−1: none) and how many it has
    pub fn actuator_actadr(&self) -> &[i32] { self.islice(self.raw().actuator_actadr, self.nu()) }
    pub fn actuator_actnum(&self) -> &[i32] { self.islice(self.raw().actuator_actnum, self.nu()) }
    pub fn geom_type(&self) -> &[i32] { self.islice(self.raw().geom_type, self.ngeom()) }
    pub fn geom_bodyid(&self) -> &[i32] { self.islice(self.raw().geom_bodyid, self.ngeom()) }
    /// For each body, the body it is welded to (0: fixed to the world)
    pub fn body_weldid(&self) -> &[i32] { self.islice(self.raw().body_weldid, self.nbody()) }
    /// The top body of the tree each body belongs to
    pub fn body_rootid(&self) -> &[i32] { self.islice(self.raw().body_rootid, self.nbody()) }
    /// Visualisation group of each geom (0 unless the XML says otherwise)
    pub fn geom_group(&self) -> &[i32] { self.islice(self.raw().geom_group, self.ngeom()) }
    pub fn geom_rbound(&self) -> &[f64] { self.fslice(self.raw().geom_rbound, self.ngeom()) }

    /// Control range of each actuator as MuJoCo applies it: (lo, hi), ±∞ when not limited
    /// (or when control clamping is disabled).
    pub fn ctrl_range(&self) -> Vec<(f64, f64)> {
        let nu = self.nu();
        let r = self.fslice(self.raw().actuator_ctrlrange, 2 * nu);
        let lim = self.raw().actuator_ctrllimited;
        let clamp = self.raw().opt.disableflags & ffi::mjtDisableBit_::mjDSBL_CLAMPCTRL == 0;
        (0..nu).map(|i| {
            let limited = clamp && !lim.is_null() && unsafe { *lim.add(i) } != 0;
            if limited { (r[2 * i], r[2 * i + 1]) } else { (f64::NEG_INFINITY, f64::INFINITY) }
        }).collect()
    }

    pub fn name(&self, obj: ffi::mjtObj, id: usize) -> Option<String> {
        unsafe {
            let p = ffi::mj_id2name(self.ptr(), obj, id as i32);
            if p.is_null() {
                None
            } else {
                let s = CStr::from_ptr(p).to_string_lossy().into_owned();
                if s.is_empty() { None } else { Some(s) }
            }
        }
    }

    pub fn name2id(&self, obj: ffi::mjtObj, name: &str) -> Option<usize> {
        let c = CString::new(name).ok()?;
        let id = unsafe { ffi::mj_name2id(self.ptr(), obj, c.as_ptr()) };
        (id >= 0).then_some(id as usize)
    }

    pub fn state_size(&self, spec: i32) -> usize {
        unsafe { ffi::mj_stateSize(self.ptr(), spec) as usize }
    }
}

/// Owned `mjData` tied to a shared model.
pub struct Data {
    raw: *mut ffi::mjData,
    pub model: Arc<Model>,
}
unsafe impl Send for Data {}

impl Drop for Data {
    fn drop(&mut self) {
        unsafe { ffi::mj_deleteData(self.raw) }
    }
}

macro_rules! dslice {
    ($name:ident, $field:ident, $len:ident) => {
        pub fn $name(&mut self) -> &mut [f64] {
            let n = self.model.$len();
            let p = unsafe { (*self.raw).$field };
            if n == 0 || p.is_null() { &mut [] } else { unsafe { std::slice::from_raw_parts_mut(p, n) } }
        }
    };
}

impl Data {
    pub fn new(model: &Arc<Model>) -> Data {
        let raw = unsafe { ffi::mj_makeData(model.ptr()) };
        assert!(!raw.is_null(), "mj_makeData failed");
        Data { raw, model: model.clone() }
    }
    #[inline]
    pub fn ptr(&mut self) -> *mut ffi::mjData { self.raw }

    dslice!(qpos, qpos, nq);
    dslice!(qvel, qvel, nv);
    dslice!(act, act, na);
    dslice!(ctrl, ctrl, nu);
    dslice!(qacc, qacc, nv);
    dslice!(qfrc_applied, qfrc_applied, nv);
    dslice!(actuator_force, actuator_force, nu);
    dslice!(sensordata, sensordata, nsensordata);
    dslice!(act_dot, act_dot, na);

    pub fn geom_xpos(&mut self, g: usize) -> [f64; 3] {
        unsafe {
            let p = (*self.raw).geom_xpos.add(3 * g);
            [*p, *p.add(1), *p.add(2)]
        }
    }
    /// Half the size of geom `g`'s box along the world's x, y and z axes, and that box's centre (from
    /// the bounding box MuJoCo keeps for every geom).
    pub fn geom_world_box(&mut self, g: usize) -> ([f64; 3], [f64; 3]) {
        unsafe {
            let a = self.model.raw().geom_aabb.add(6 * g);
            let r = (*self.raw).geom_xmat.add(9 * g);
            let p = self.geom_xpos(g);
            let row = |k: usize, v: usize, abs: bool| (0..3).map(|i| {
                let c = *r.add(3 * k + i);
                (if abs { c.abs() } else { c }) * *a.add(v + i)
            }).sum::<f64>();
            ([0, 1, 2].map(|k| p[k] + row(k, 0, false)), [0, 1, 2].map(|k| row(k, 3, true)))
        }
    }
    pub fn body_xpos(&mut self, b: usize) -> [f64; 3] {
        unsafe {
            let p = (*self.raw).xpos.add(3 * b);
            [*p, *p.add(1), *p.add(2)]
        }
    }
    pub fn time(&self) -> f64 { unsafe { (*self.raw).time } }
    /// How often MuJoCo raised warning `w` (mjtWarning) in this data.
    pub fn warning_count(&self, w: i32) -> i32 { unsafe { (*self.raw).warning[w as usize].number } }
    pub fn set_time(&mut self, t: f64) { unsafe { (*self.raw).time = t } }

    pub fn reset(&mut self) { unsafe { ffi::mj_resetData(self.model.ptr(), self.raw) } }
    pub fn forward(&mut self) { unsafe { ffi::mj_forward(self.model.ptr(), self.raw) } }
    /// The joint-space inertia matrix M (nv × nv, row-major; after `forward`). For one hinge: the
    /// moment of inertia about its axis.
    pub fn full_m(&self) -> Vec<f64> {
        let nv = self.model.nv();
        let mut m = vec![0.0; nv * nv];
        if nv > 0 {
            unsafe { ffi::mj_fullM(self.model.ptr(), self.raw, m.as_mut_ptr()) }
        }
        m
    }
    pub fn step(&mut self) { unsafe { ffi::mj_step(self.model.ptr(), self.raw) } }
    pub fn step1(&mut self) { unsafe { ffi::mj_step1(self.model.ptr(), self.raw) } }
    pub fn step2(&mut self) { unsafe { ffi::mj_step2(self.model.ptr(), self.raw) } }

    pub fn get_state(&mut self, spec: i32) -> Vec<f64> {
        let mut s = vec![0.0; self.model.state_size(spec)];
        unsafe { ffi::mj_getState(self.model.ptr(), self.raw, s.as_mut_ptr(), spec) };
        s
    }
    pub fn set_state(&mut self, s: &[f64], spec: i32) {
        assert_eq!(s.len(), self.model.state_size(spec));
        unsafe { ffi::mj_setState(self.model.ptr(), self.raw, s.as_ptr(), spec) };
    }

    /// Finite-differenced discrete transition matrices (row-major from MuJoCo).
    /// Returns (A, B, C, D) with C, D for `sensordata`.
    pub fn transition_fd(&mut self, eps: f64, centered: bool) -> (DMatrix<f64>, DMatrix<f64>, DMatrix<f64>, DMatrix<f64>) {
        let m = &self.model;
        let (nv, na, nu, ns) = (m.nv(), m.na(), m.nu(), m.nsensordata());
        let nx = 2 * nv + na;
        let mut a = vec![0.0; nx * nx];
        let mut b = vec![0.0; nx * nu];
        let mut c = vec![0.0; ns * nx];
        let mut d = vec![0.0; ns * nu];
        let nn = |v: &mut Vec<f64>| if v.is_empty() { std::ptr::null_mut() } else { v.as_mut_ptr() };
        unsafe {
            ffi::mjd_transitionFD(m.ptr(), self.raw, eps, centered as ffi::mjtBool, nn(&mut a), nn(&mut b),
                                  if ns > 0 { nn(&mut c) } else { std::ptr::null_mut() },
                                  if ns > 0 { nn(&mut d) } else { std::ptr::null_mut() });
        }
        (
            DMatrix::from_row_slice(nx, nx, &a),
            DMatrix::from_row_slice(nx, nu, &b),
            DMatrix::from_row_slice(ns, nx, &c),
            DMatrix::from_row_slice(ns, nu, &d),
        )
    }
}

/// qvel-space difference: (qpos2 - qpos1) / dt
/// mjWARN_BADCTRL (MuJoCo zeroed a non-finite or huge control).
pub fn ffi_warn_badctrl() -> i32 {
    ffi::mjtWarning_::mjWARN_BADCTRL
}

pub fn differentiate_pos(m: &Model, qpos1: &[f64], qpos2: &[f64], dt: f64) -> Vec<f64> {
    let mut out = vec![0.0; m.nv()];
    unsafe { ffi::mj_differentiatePos(m.ptr(), out.as_mut_ptr(), dt, qpos1.as_ptr(), qpos2.as_ptr()) };
    out
}

/// qpos += qvel * dt on the configuration manifold.
pub fn integrate_pos(m: &Model, qpos: &mut [f64], qvel: &[f64], dt: f64) {
    unsafe { ffi::mj_integratePos(m.ptr(), qpos.as_mut_ptr(), qvel.as_ptr(), dt) };
}

// ---------------------------------------------------------------------------
// OpenGL rendering into the host (eframe/glow) context
// ---------------------------------------------------------------------------

/// MuJoCo visualisation state. All `mjr_*` calls must happen while the host GL
/// context is current, i.e. inside an egui_glow paint callback.
pub struct GlScene {
    model: Arc<Model>,
    pub data: Data,
    scn: Box<ffi::mjvScene>,
    con: Box<ffi::mjrContext>,
    opt: Box<ffi::mjvOption>,
    pert: Box<ffi::mjvPerturb>,
    pub cam: ffi::mjvCamera,
    gl_ready: bool,
    pending_model: Option<Arc<Model>>,
    keep_gl: bool,
    pub error: Option<String>,
}
unsafe impl Send for GlScene {}

impl GlScene {
    pub fn new(model: &Arc<Model>) -> GlScene {
        unsafe {
            let mut scn: Box<ffi::mjvScene> = Box::new(std::mem::zeroed());
            let mut con: Box<ffi::mjrContext> = Box::new(std::mem::zeroed());
            let mut opt: Box<ffi::mjvOption> = Box::new(std::mem::zeroed());
            let mut pert: Box<ffi::mjvPerturb> = Box::new(std::mem::zeroed());
            let mut cam: ffi::mjvCamera = std::mem::zeroed();
            ffi::mjv_defaultScene(&mut *scn);
            ffi::mjr_defaultContext(&mut *con);
            ffi::mjv_defaultOption(&mut *opt);
            ffi::mjv_defaultPerturb(&mut *pert);
            ffi::mjv_defaultCamera(&mut cam);
            ffi::mjv_makeScene(model.ptr(), &mut *scn, 2000);
            let mut data = Data::new(model);
            data.forward();
            GlScene { model: model.clone(), data, scn, con, opt, pert, cam, gl_ready: false,
                      pending_model: None, keep_gl: false, error: None }
        }
    }

    pub fn model(&self) -> &Arc<Model> {
        self.pending_model.as_ref().unwrap_or(&self.model)
    }

    /// Switch to a new model (GL resources are rebuilt at the next paint). `keep_gl`
    /// reuses the uploaded GL context (meshes/textures/fonts) — valid when only numeric
    /// parameters of the same model changed, which keeps slider drags cheap.
    pub fn set_model(&mut self, model: &Arc<Model>, keep_gl: bool) {
        self.keep_gl = self.pending_model.is_none() && keep_gl || self.keep_gl && keep_gl;
        self.pending_model = Some(model.clone());
        self.data = Data::new(model);
        self.data.forward();
    }

    /// Render into the current framebuffer. `rect` = (left, bottom, width, height) in pixels.
    /// SAFETY: must be called with the host GL context current.
    pub unsafe fn paint(&mut self, rect: (i32, i32, i32, i32)) {
        unsafe {
            if let Some(m) = self.pending_model.take() {
                ffi::mjv_freeScene(&mut *self.scn);
                ffi::mjv_makeScene(m.ptr(), &mut *self.scn, 2000);
                if self.gl_ready && !self.keep_gl {
                    ffi::mjr_freeContext(&mut *self.con);
                    ffi::mjr_defaultContext(&mut *self.con);
                    self.gl_ready = false;
                }
                self.keep_gl = false;
                self.model = m;
            }
            if !self.gl_ready {
                ffi::mjr_makeContext(self.model.ptr(), &mut *self.con, ffi::mjtFontScale_::mjFONTSCALE_100);
                self.gl_ready = true;
            }
            self.data.forward();
            ffi::mjv_updateScene(self.model.ptr(), self.data.ptr(), &*self.opt, &*self.pert, &mut self.cam,
                                 ffi::mjtCatBit_::mjCAT_ALL, &mut *self.scn);
            ffi::mjr_setBuffer(ffi::mjtFramebuffer_::mjFB_WINDOW, &mut *self.con);
            let vp = ffi::mjrRect { left: rect.0, bottom: rect.1, width: rect.2, height: rect.3 };
            ffi::mjr_render(vp, &mut *self.scn, &*self.con);
        }
    }
}

impl Drop for GlScene {
    fn drop(&mut self) {
        // The GL context may not be current here; MuJoCo's GPU objects are released
        // together with the GL context when the app exits, so only free CPU memory.
        unsafe { ffi::mjv_freeScene(&mut *self.scn) }
    }
}

/// MuJoCo library version string, e.g. "4.1.0".
pub fn version() -> String {
    unsafe { std::ffi::CStr::from_ptr(ffi::mj_versionString()).to_string_lossy().into_owned() }
}

/// "a", "a and b", "a, b and c"; the first word capitalised.
fn join_and(v: &[&str]) -> String {
    let s = match v.len() {
        0 => String::new(),
        1 => v[0].to_string(),
        n => format!("{} and {}", v[..n - 1].join(", "), v[n - 1]),
    };
    let mut c = s.chars();
    c.next().map(|f| f.to_uppercase().collect::<String>() + c.as_str()).unwrap_or_default()
}
