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

/// How often a warning of MuJoCo is passed on when it repeats, and how many in all.
const SAME_WARNING: u32 = 3;
const ALL_WARNINGS: usize = 200;

/// Whether to pass on a warning: the first few of each text.
fn pass_warning(seen: &mut std::collections::HashMap<String, u32>, text: &str) -> bool {
    if let Some(n) = seen.get_mut(text) {
        *n += 1;
        return *n <= SAME_WARNING;
    }
    let new = seen.len() < ALL_WARNINGS;
    if new {
        seen.insert(text.to_string(), 1);
    }
    new
}

type LogHandler = Option<unsafe extern "C" fn(*const ffi::mjLogMessage)>;
unsafe extern "C" {
    /// (not in the generated bindings: they leave out functions that take a callback)
    fn mju_setLogHandler(handler: LogHandler) -> LogHandler;
}

/// MuJoCo writes every warning on the console and into MUJOCO_LOG.TXT, opening the file each time
/// (about 13 ms). Its solver can warn at every iteration, thousands of times for one page, and the
/// program then seems to hang. So the first ones of each text are passed on, the rest are dropped. (The
/// warnings a run reports come from `mjData.warning`, not from here.) Errors go on as before.
fn quiet_warnings() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    static SEEN: Mutex<Option<std::collections::HashMap<String, u32>>> = Mutex::new(None);
    unsafe extern "C" fn handler(m: *const ffi::mjLogMessage) {
        let Some(m) = (unsafe { m.as_ref() }) else { return };
        // (MuJoCo's own handler leaves out the information and debug messages too, unless asked for)
        let (kind, error) = match m.level {
            ffi::mjtLogLevel_::mjLOG_ERROR => ("ERROR", true),
            ffi::mjtLogLevel_::mjLOG_WARNING => ("WARNING", false),
            _ => return,
        };
        let text = c_message(&m.subject);
        if !error && !pass_warning(SEEN.lock().unwrap_or_else(|e| e.into_inner()).get_or_insert_default(), &text) {
            return;
        }
        use std::io::Write;
        let _ = writeln!(std::io::stderr(), "{kind}: {text}");
        if let (Ok(k), Ok(t)) = (CString::new(kind), CString::new(text)) {
            unsafe { ffi::mju_writeLog(k.as_ptr(), t.as_ptr()) };
        }
    }
    ONCE.call_once(|| unsafe {
        mju_setLogHandler(Some(handler));
    });
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_repeated_warning_is_passed_on_a_few_times() {
        let mut seen = Default::default();
        let n = (0..1000).filter(|_| super::pass_warning(&mut seen, "Linesearch objective is not convex")).count();
        assert_eq!(n as u32, super::SAME_WARNING);
        assert!(super::pass_warning(&mut seen, "another"));
        let n = (0..1000).filter(|i| super::pass_warning(&mut seen, &format!("Time = {i}"))).count();
        assert_eq!(n, super::ALL_WARNINGS - 2);
    }
}

/// A compiled MuJoCo model (owns its `mjModel*`). MuJoCo never mutates `mjModel`
/// during simulation, so sharing it read-only between threads is safe.
pub struct Model {
    raw: *mut ffi::mjModel,
}
unsafe impl Send for Model {}
unsafe impl Sync for Model {}

/// The largest shadow map of a 3-D view [pixels]; a model may ask for a smaller one (0: no shadows).
const MAX_SHADOW: i32 = 2048;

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
        quiet_warnings();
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
            // The 3-D views draw into the window, so MuJoCo's off-screen buffer is never used: at
            // 2048 × 2048 with 4 samples it took about 170 MB in every view.
            (*raw).vis.global.offwidth = 0;
            (*raw).vis.global.offheight = 0;
            (*raw).vis.quality.offsamples = 0;
            // the shadow map takes 160 MB in every view at 4096 (MuJoCo's default), 40 MB at 2048
            (*raw).vis.quality.shadowsize = (*raw).vis.quality.shadowsize.min(MAX_SHADOW);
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

    /// The same model with contacts and friction solved as exactly as MuJoCo can (the free-body diagram
    /// adds the forces up; the runs keep the model's own tolerance).
    pub fn accurate_copy(&self) -> Arc<Model> {
        unsafe {
            let raw = ffi::mj_copyModel(std::ptr::null_mut(), self.raw);
            assert!(!raw.is_null(), "mj_copyModel failed");
            (*raw).opt.tolerance = 1e-15;
            (*raw).opt.iterations = (*raw).opt.iterations.max(300);
            Arc::new(Model { raw })
        }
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
    /// The values of the MJCF's `<custom><numeric name="…" data="…"/>`.
    pub fn numeric(&self, name: &str) -> Option<Vec<f64>> {
        let r = self.raw();
        let i = (0..r.nnumeric as usize).find(|&i| self.name(ffi::mjtObj_::mjOBJ_NUMERIC, i).as_deref() == Some(name))?;
        let (adr, n) = (self.islice(r.numeric_adr, r.nnumeric as usize)[i] as usize, self.islice(r.numeric_size, r.nnumeric as usize)[i] as usize);
        // SAFETY: MuJoCo keeps nnumericdata values there, and [adr, adr + n) lies inside them
        Some((adr..adr + n).map(|k| unsafe { *r.numeric_data.add(k) }).collect())
    }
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

/// What a tendon stands for in the 3-D view.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TendonLook {
    Spring,
    Damper,
}

impl Model {
    /// How the 3-D view draws tendon `i`: a coil spring or a damper when its name says so or it has
    /// a stiffness or a damping, else MuJoCo's plain line. Only a straight tendon between two sites.
    pub fn tendon_look(&self, i: usize) -> Option<TendonLook> {
        let r = self.raw();
        if i >= r.ntendon as usize || unsafe { *r.tendon_num.add(i) } != 2 {
            return None;
        }
        let name = self.name(ffi::mjtObj_::mjOBJ_TENDON, i).unwrap_or_default().to_lowercase();
        let (k, c) = unsafe { (*r.tendon_stiffness.add(i), *r.tendon_damping.add(i)) };
        if name.contains("spring") || k > 0.0 {
            Some(TendonLook::Spring)
        } else if name.contains("damper") || c > 0.0 {
            Some(TendonLook::Damper)
        } else {
            None
        }
    }
}

/// The middle line of a coil spring from `a` to `b`: straight ends, and `turns` turns of radius `r`
/// in between, 12 points each. The coils spread as the spring gets longer.
pub fn coil(a: [f64; 3], b: [f64; 3], r: f64, turns: usize) -> Vec<[f64; 3]> {
    let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let l = d.iter().map(|v| v * v).sum::<f64>().sqrt();
    if l < 1e-9 {
        return vec![a, b];
    }
    let e = d.map(|v| v / l);
    // two directions across the spring
    let h = if e[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
    let cross = |p: [f64; 3], q: [f64; 3]| [p[1] * q[2] - p[2] * q[1], p[2] * q[0] - p[0] * q[2], p[0] * q[1] - p[1] * q[0]];
    let u = cross(e, h);
    let n = u.iter().map(|v| v * v).sum::<f64>().sqrt();
    let u = u.map(|v| v / n);
    let v = cross(e, u);
    let lead = 0.08 * l;
    let m = turns * 12;
    let mut out = vec![a];
    for i in 0..=m {
        let (s, f) = (lead + (l - 2.0 * lead) * i as f64 / m as f64, i as f64 / 12.0 * std::f64::consts::TAU);
        out.push(std::array::from_fn(|k| a[k] + e[k] * s + r * (f.cos() * u[k] + f.sin() * v[k])));
    }
    out.push(b);
    out
}

/// Replace the straight lines MuJoCo draws for springs and dampers by a coil, and by a cylinder with
/// a rod. Drawing only: the model does not change.
unsafe fn draw_springs(m: &Model, scn: &mut ffi::mjvScene) {
    unsafe {
        for gi in 0..scn.ngeom as usize {
            let g = *scn.geoms.add(gi);
            if g.objtype != ffi::mjtObj_::mjOBJ_TENDON || g.r#type != ffi::mjtGeom_::mjGEOM_CAPSULE {
                continue;
            }
            let Some(look) = m.tendon_look(g.objid as usize) else { continue };
            // the capsule runs along its local z; size = (radius, half length, …)
            let half = g.size[2] as f64;
            let (w, z) = (g.size[0] as f64, [g.mat[2] as f64, g.mat[5] as f64, g.mat[8] as f64]);
            let end = |s: f64| -> [f64; 3] { std::array::from_fn(|k| g.pos[k] as f64 + s * half * z[k]) };
            let (a, b) = (end(-1.0), end(1.0));
            let rest = *m.raw().tendon_length0.add(g.objid as usize);
            let mut put = |slot: Option<usize>, kind: i32, r: f64, p: [f64; 3], q: [f64; 3], rgba: Option<[f32; 4]>| {
                let i = slot.unwrap_or(scn.ngeom as usize);
                if i >= scn.maxgeom as usize {
                    return;
                }
                let mut n = g;
                n.rgba = rgba.unwrap_or(g.rgba);
                ffi::mjv_connector(&mut n, kind, r, p.as_ptr(), q.as_ptr());
                *scn.geoms.add(i) = n;
                if slot.is_none() {
                    scn.ngeom += 1;
                }
            };
            match look {
                TendonLook::Spring => {
                    let r = 3.2 * w;
                    let turns = ((rest / (1.6 * r)).round() as usize).clamp(5, 12);
                    for (k, s) in coil(a, b, r, turns).windows(2).enumerate() {
                        put((k == 0).then_some(gi), ffi::mjtGeom_::mjGEOM_CAPSULE, 0.45 * w, s[0], s[1], None);
                    }
                }
                TendonLook::Damper => {
                    let l = 2.0 * half;
                    let f = if l > 0.0 { (0.55 * rest / l).min(0.92) } else { 0.5 };
                    let c: [f64; 3] = std::array::from_fn(|k| a[k] + f * (b[k] - a[k]));
                    put(Some(gi), ffi::mjtGeom_::mjGEOM_CYLINDER, 1.3 * w, a, c, Some([0.2, 0.21, 0.24, 1.0]));
                    put(None, ffi::mjtGeom_::mjGEOM_CAPSULE, 0.45 * w, c, b, Some([0.75, 0.76, 0.79, 1.0]));
                }
            }
        }
    }
}

/// How many turns a second a propeller is drawn with: slow enough to see which way it turns (a real
/// one makes about 100, a blur).
const PROPELLER_TURNS: f64 = 3.0;

impl Model {
    /// The way a geom turns when it is drawn as a propeller: a flat cylinder whose name (or its
    /// body's) contains *propeller*, clockwise from above (−1) with *cw* in the name, else +1.
    pub fn propeller(&self, geom: usize) -> Option<f64> {
        let size = unsafe { std::slice::from_raw_parts(self.raw().geom_size.add(3 * geom), 2) };
        let flat = unsafe { *self.raw().geom_type.add(geom) } == ffi::mjtGeom_::mjGEOM_CYLINDER as i32 && size[1] < 0.2 * size[0];
        let name = self.name(ffi::mjtObj_::mjOBJ_GEOM, geom)
            .or_else(|| self.name(ffi::mjtObj_::mjOBJ_BODY, self.geom_bodyid()[geom] as usize))?.to_lowercase();
        (flat && name.contains("propeller")).then(|| if name.contains("cw") && !name.contains("ccw") { -1.0 } else { 1.0 })
    }
}

/// Draw each propeller ([`Model::propeller`]) as a hub with two blades, `t` seconds into a run; while
/// it turns, a faint disc shows the blur. The model keeps its disc: only the picture turns.
unsafe fn draw_propellers(m: &Model, scn: &mut ffi::mjvScene, t: f64) {
    unsafe {
        for gi in 0..scn.ngeom as usize {
            let g = *scn.geoms.add(gi);
            if g.objtype != ffi::mjtObj_::mjOBJ_GEOM || g.r#type != ffi::mjtGeom_::mjGEOM_CYLINDER as i32 {
                continue;
            }
            let Some(way) = m.propeller(g.objid as usize) else { continue };
            // a cylinder's scene size is (radius, radius, half height)
            let (r, h) = (g.size[0], g.size[2]);
            let column = |k: usize| [g.mat[k], g.mat[3 + k], g.mat[6 + k]];
            let (x, y, z) = (column(0), column(1), column(2));
            let mix = |a: f32, u: [f32; 3], b: f32, v: [f32; 3]| -> [f32; 3] { std::array::from_fn(|k| a * u[k] + b * v[k]) };
            let mut put = |slot: Option<usize>, kind, size: [f32; 3], pos: [f32; 3], ax: [[f32; 3]; 3], rgba: [f32; 4]| {
                let i = slot.unwrap_or(scn.ngeom as usize);
                if i >= scn.maxgeom as usize {
                    return;
                }
                let mut n = g;
                n.r#type = kind;
                (n.size, n.pos, n.rgba) = (size, pos, rgba);
                n.mat = std::array::from_fn(|k| ax[k % 3][k / 3]);
                if rgba[3] < 1.0 {
                    n.transparent = 1;
                    n.reflectance = 0.0;
                }
                *scn.geoms.add(i) = n;
                if slot.is_none() {
                    scn.ngeom += 1;
                }
            };
            let hub = 0.09 * r;
            put(Some(gi), ffi::mjtGeom_::mjGEOM_CYLINDER as i32, [hub, hub, h.max(0.035 * r)], g.pos, [x, y, z], [0.12, 0.12, 0.13, g.rgba[3]]);
            let turn = way * std::f64::consts::TAU * PROPELLER_TURNS * t;
            for k in 0..2 {
                let (sn, cs) = ((turn + std::f64::consts::PI * k as f64).sin() as f32, (turn + std::f64::consts::PI * k as f64).cos() as f32);
                let out = mix(cs, x, sn, y);
                let side = mix(-sn * way as f32, x, cs * way as f32, y); // the way the blade moves
                // the leading edge is the higher one, so the blade pushes air down
                let (st, ct) = 14f32.to_radians().sin_cos();
                let (chord, face) = (mix(ct, side, st, z), mix(-st, side, ct, z));
                // (out, chord, face) stays right-handed for either way of turning
                let ax = if way > 0.0 { [out, chord, face] } else { [out, face, chord] };
                let (c, th) = (0.11 * r, 0.018 * r);
                let size = if way > 0.0 { [0.48 * r, c, th] } else { [0.48 * r, th, c] };
                put(None, ffi::mjtGeom_::mjGEOM_ELLIPSOID as i32, size, mix(1.0, g.pos, 0.52 * r, out), ax, g.rgba);
            }
            if t > 0.0 {
                put(None, ffi::mjtGeom_::mjGEOM_CYLINDER as i32, [r, r, 0.004 * r], g.pos, [x, y, z], [g.rgba[0], g.rgba[1], g.rgba[2], 0.16 * g.rgba[3]]);
            }
        }
    }
}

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
    /// draw this part only (a free-body diagram)
    pub only: Option<OnlyPart>,
    /// the time into the run that is shown [s] (it turns the propellers; 0: they stand still)
    pub time: f64,
}
unsafe impl Send for GlScene {}

/// One part of the mechanism drawn alone: a body with all that is fixed to it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OnlyPart {
    /// the part's first body
    pub body: i32,
    /// how much of the other moving parts still shows (0: nothing)
    pub others: f32,
}

/// Leave out of the scene all but one part; no sky, floor or springs either.
unsafe fn draw_only(m: &Model, scn: &mut ffi::mjvScene, part: OnlyPart) {
    unsafe {
        let mut n = 0;
        for i in 0..scn.ngeom as usize {
            let mut g = *scn.geoms.add(i);
            if g.objtype != ffi::mjtObj_::mjOBJ_GEOM {
                continue;
            }
            let w = m.body_weldid()[m.geom_bodyid()[g.objid as usize] as usize];
            if w != part.body {
                if part.others <= 0.0 || w == 0 {
                    continue;
                }
                g.rgba[3] *= part.others;
                g.transparent = 1;
                g.reflectance = 0.0;
            }
            *scn.geoms.add(n) = g;
            n += 1;
        }
        scn.ngeom = n as i32;
        for f in [ffi::mjtRndFlag_::mjRND_SKYBOX, ffi::mjtRndFlag_::mjRND_HAZE, ffi::mjtRndFlag_::mjRND_FOG, ffi::mjtRndFlag_::mjRND_SHADOW] {
            scn.flags[f as usize] = 0;
        }
    }
}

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
            ffi::mjv_makeScene(model.ptr(), &mut *scn, 8000);
            let mut data = Data::new(model);
            data.forward();
            GlScene { model: model.clone(), data, scn, con, opt, pert, cam, gl_ready: false,
                      pending_model: None, keep_gl: false, error: None, only: None, time: 0.0 }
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
        self.time = 0.0;
    }

    /// Render into the current framebuffer. `rect` = (left, bottom, width, height) in pixels.
    /// SAFETY: must be called with the host GL context current.
    pub unsafe fn paint(&mut self, rect: (i32, i32, i32, i32)) {
        unsafe {
            if let Some(m) = self.pending_model.take() {
                ffi::mjv_freeScene(&mut *self.scn);
                ffi::mjv_makeScene(m.ptr(), &mut *self.scn, 8000);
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
            draw_springs(&self.model, &mut self.scn);
            draw_propellers(&self.model, &mut self.scn, self.time);
            if let Some(part) = self.only {
                draw_only(&self.model, &mut self.scn, part);
            }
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
