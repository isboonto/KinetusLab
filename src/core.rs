//! Simulation & analysis engine (no GUI code). Mirrors the Python `mujoco_lab.core`.

use std::f64::consts::PI;
use std::path::PathBuf;
use std::sync::Arc;

use nalgebra::{DMatrix, DVector};
use num_complex::Complex64;

use crate::linalg::{self, Mat};
use crate::mj::{self, Data, Model, mjtJoint_, mjtObj_};
use crate::models::{Params, SystemDef, Theory};

/// The app-wide physics time step (f64 bits; 0 = each model's own `<option timestep>`).
static PHYSICS_DT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Use this MuJoCo time step for every model built from now on (None: the model's own).
pub fn set_physics_dt(dt: Option<f64>) {
    let bits = dt.filter(|d| *d > 0.0).map(f64::to_bits).unwrap_or(0);
    PHYSICS_DT.store(bits, std::sync::atomic::Ordering::Relaxed);
}

pub fn physics_dt() -> Option<f64> {
    match PHYSICS_DT.load(std::sync::atomic::Ordering::Relaxed) {
        0 => None,
        b => Some(f64::from_bits(b)),
    }
}

/// The MJCF with its `<option timestep>` set to `dt` (added when the model has none).
pub fn with_timestep(xml: &str, dt: f64) -> String {
    let val = format!("{dt:e}");
    if let Some(start) = xml.find("<option") {
        let end = start + xml[start..].find('>').unwrap_or(0);
        let tag = &xml[start..end];
        if let Some(i) = tag.find("timestep=") {
            let q0 = start + i + "timestep=".len();
            let quote = &xml[q0..q0 + 1];
            if let Some(len) = xml[q0 + 1..].find(quote) {
                return format!("{}{quote}{val}{quote}{}", &xml[..q0], &xml[q0 + 1 + len + 1..]);
            }
        }
        let at = start + "<option".len();
        return format!("{} timestep=\"{val}\"{}", &xml[..at], &xml[at..]);
    }
    match xml.find("<mujoco").and_then(|i| xml[i..].find('>').map(|j| i + j + 1)) {
        Some(at) => format!("{}\n  <option timestep=\"{val}\"/>{}", &xml[..at], &xml[at..]),
        None => xml.to_string(),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutKind {
    Sensor,
    Qpos,
    Qvel,
}

/// "name [unit]", or just the name when the unit is unknown.
pub fn with_unit(name: &str, unit: Option<&str>) -> String {
    match unit {
        Some(u) if !u.is_empty() => format!("{name} [{u}]"),
        _ => name.to_string(),
    }
}

#[derive(Clone, Debug)]
pub struct Output {
    pub name: String,
    pub kind: OutKind,
    /// sensordata address, or DoF index for qpos/qvel
    pub index: usize,
    /// qpos address (for Qpos outputs)
    pub qposadr: usize,
}

#[derive(Clone, Debug)]
pub struct Joint1 {
    pub name: String,
    pub qposadr: usize,
    pub dofadr: usize,
    pub hinge: bool,
}

/// A compiled model plus the signals students can pick as inputs / outputs.
pub struct Plant {
    pub model: Arc<Model>,
    pub xml: String,
    pub name: String,
    pub theory: Option<Theory>,
    pub base_dir: Option<PathBuf>,
    pub sysdef: Option<&'static SystemDef>,
    pub params: Vec<(&'static str, f64)>,
    pub dt: f64,
    pub nx: usize,
    pub inputs: Vec<String>,
    pub joints: Vec<Joint1>,
    /// the drawn tracks whose end ends a run
    pub travel: Vec<Travel>,
    pub outputs: Vec<Output>,
    pub default_input: usize,
    pub default_output: usize,
    pub state_names: Vec<String>,
    off_qpos: usize,
    off_qvel: usize,
    off_act: usize,
}

pub struct SimResult {
    pub t: Vec<f64>,
    /// row-major (n, nout)
    pub y: Vec<f64>,
    pub nout: usize,
    /// row-major (n, nq)
    pub qpos: Vec<f64>,
    pub nq: usize,
    /// the time at which the run diverged and MuJoCo reset it (see [`Plant::run`]); the
    /// samples stop there
    pub diverged_at: Option<f64>,
    /// the run stopped because MuJoCo would ignore the control (non-finite or huge, F171)
    pub badctrl: bool,
    /// the run stopped at the end of a drawn track (see [`Travel`]): the sentence that says so
    pub track_end: Option<String>,
}

/// How far a joint can go on the track that is drawn for it, from the MJCF's
/// `<custom><numeric name="travel_<joint>" data="lo hi"/></custom>`. It is no joint limit: the
/// equations stay those of a free joint, and a run ends where the joint passes `lo` or `hi`.
#[derive(Clone, Debug, PartialEq)]
pub struct Travel {
    pub joint: String,
    pub qposadr: usize,
    pub lo: f64,
    pub hi: f64,
}

impl Travel {
    /// The tracks a model's MJCF marks.
    pub fn of(m: &Model) -> Vec<Travel> {
        (0..m.njnt()).filter_map(|j| {
            let joint = m.name(mjtObj_::mjOBJ_JOINT, j)?;
            match m.numeric(&format!("travel_{joint}")).as_deref() {
                Some(&[lo, hi]) if lo < hi => Some(Travel { joint, qposadr: m.jnt_qposadr()[j] as usize, lo, hi }),
                _ => None,
            }
        }).collect()
    }

    /// The end that a step from `before` to `after` (positions) passed. A joint that already was
    /// past its end (an initial state out there) does not count.
    pub fn passed<'a>(all: &'a [Travel], before: &[f64], after: &[f64]) -> Option<&'a Travel> {
        all.iter().find(|tr| tr.inside(before) && !tr.inside(after))
    }

    fn inside(&self, qpos: &[f64]) -> bool {
        qpos.get(self.qposadr).is_none_or(|q| (self.lo..=self.hi).contains(q))
    }

    /// The sentence for a run that ended at `t` at this track's end.
    pub fn text(&self, qpos: &[f64], t: f64) -> String {
        let end = if qpos[self.qposadr] > self.hi { self.hi } else { self.lo };
        format!("{} reached the end of its track ({} m) at t = {} s: the run ends there, because the equations do not \
                 describe hitting the end.", self.joint, fmt(end), fmt(t))
    }
}

/// The sentence for a run that diverged at `t`.
pub fn diverged_text(t: f64) -> String {
    format!("The simulation became unstable at t = {} s (MuJoCo stopped it: NaN/Inf or huge accelerations); \
             the results are shown up to there.", fmt(t))
}

/// The sentence for a run that stopped at `t` because MuJoCo would ignore the control (F171).
pub fn badctrl_text(t: f64) -> String {
    format!("MuJoCo ignored the control from t = {} s (non-finite or huge u): the loop is no longer closed; the \
             results are shown up to there.", fmt(t))
}

/// [`diverged_text`] or [`badctrl_text`].
pub fn stop_text(t: f64, badctrl: bool) -> String {
    if badctrl { badctrl_text(t) } else { diverged_text(t) }
}

/// A control MuJoCo does not take (mjMAXVAL; it then zeroes every control, mjWARN_BADCTRL).
pub const BADCTRL_MAX: f64 = 1e10;

/// The fastest mode [rad/s] of the mechanics' poles for the step-size guard: max |λ| over the
/// oscillatory and unstable modes (a fast decaying real mode, a damper on a small inertia, is
/// integrated implicitly and does not make the run inaccurate).
pub fn fastest_mode(poles: &[Complex64]) -> f64 {
    poles.iter().filter(|z| z.im.abs() > 1e-6 * z.norm() || z.re > 0.0)
        .map(|z| z.norm()).filter(|v| v.is_finite()).fold(0.0, f64::max)
}

fn step_text(x: f64) -> String {
    if x >= 1.0 { format!("{} s", fmt(x)) } else { format!("{} ms", fmt(x * 1e3)) }
}

/// `x` rounded down to two significant digits.
fn two_digits_down(x: f64) -> f64 {
    let e = 10f64.powf(x.log10().floor() - 1.0);
    (x / e).floor() * e
}

/// The step-size guard for a closed loop: a line when the time step `h` is longer than `hmax`, set
/// by the loop's fastest pole |λ| = `lam` (review 2026-12-18: "Use h ≤ 44 ms", from the pendulum
/// alone, was still unstable with its PID).
pub fn coarse_loop_text(h: f64, lam: f64, hmax: f64) -> Option<String> {
    (h > hmax && hmax > 0.0).then(|| format!(
        "Use h ≤ {}: h = {} is coarse for this control loop (its fastest pole: |λ| ≈ {} rad/s, h·|λ| = {}), so the results are \
         inaccurate and the run can even become unstable.",
        step_text(two_digits_down(hmax)), step_text(h), fmt((lam * 100.0).round() / 100.0), fmt((h * lam * 100.0).round() / 100.0)))
}

/// The step-size guard (F172): a line when the time step `h` is coarse for the fastest mode
/// `lam` = max |λ| [rad/s] (h·|λ| > 0.2), with the largest h that is not.
pub fn coarse_step_text(h: f64, lam: f64) -> Option<String> {
    if !(lam.is_finite() && h * lam > 0.2) {
        return None;
    }
    let t = step_text;
    let hmax = two_digits_down(0.2 / lam);
    Some(format!("h = {} is coarse for this model (fastest mode ≈ {} rad/s, h·ω = {}): results are inaccurate. Use h ≤ {}.",
                 t(h), fmt((lam * 100.0).round() / 100.0), fmt((h * lam * 100.0).round() / 100.0), t(hmax)))
}

impl SimResult {
    /// Output `j` over time (zeros when the model has no output `j`).
    pub fn col(&self, j: usize) -> Vec<f64> {
        if j >= self.nout {
            return vec![0.0; self.t.len()];
        }
        (0..self.t.len()).map(|i| self.y[i * self.nout + j]).collect()
    }
}

/// The names of the state x = [δq (per DoF); q̇; act], one rule in the app and in Julia
/// (KinetusLab.jl `state_labels`, F212): a hinge or slide is its joint's name ("Shoulder"), a ball
/// joint `<name>_rx/_ry/_rz`, a free joint `<name>_x … _rz`; a speed is the position's name with
/// "_dot" ("Shoulder_dot"); an actuator's activation is `<joint>_act` for an actuator on a joint,
/// else `<actuator>_act` (a second activation of the same actuator `_act2`, …).
pub fn state_labels(m: &crate::mj::Model) -> Vec<String> {
    use crate::ffi::mjtTrn_;
    let mut q = vec![];
    for j in 0..m.njnt() {
        let n = m.name(mjtObj_::mjOBJ_JOINT, j).filter(|s| !s.is_empty()).unwrap_or_else(|| format!("joint{}", q.len() + 1));
        match m.jnt_type()[j] {
            t if t == mjtJoint_::mjJNT_FREE as i32 => q.extend(["_x", "_y", "_z", "_rx", "_ry", "_rz"].map(|s| format!("{n}{s}"))),
            t if t == mjtJoint_::mjJNT_BALL as i32 => q.extend(["_rx", "_ry", "_rz"].map(|s| format!("{n}{s}"))),
            _ => q.push(n),
        }
    }
    let mut x: Vec<String> = q.iter().cloned().chain(q.iter().map(|n| format!("{n}_dot"))).collect();
    let mut act = vec![String::new(); m.na()];
    let (adr, num, trn, id) = (m.actuator_actadr(), m.actuator_actnum(), m.actuator_trntype(), m.actuator_trnid());
    for i in 0..m.nu() {
        if adr[i] < 0 {
            continue;
        }
        let an = m.name(mjtObj_::mjOBJ_ACTUATOR, i).filter(|s| !s.is_empty());
        let on_joint = trn[i] == mjtTrn_::mjTRN_JOINT as i32 || trn[i] == mjtTrn_::mjTRN_JOINTINPARENT as i32;
        let target = if on_joint { m.name(mjtObj_::mjOBJ_JOINT, id[2 * i] as usize).filter(|s| !s.is_empty()) } else { None };
        let base = target.or(an).unwrap_or_else(|| format!("actuator{}", i + 1));
        for k in 0..num[i].max(0) as usize {
            if let Some(slot) = act.get_mut(adr[i] as usize + k) {
                *slot = if k == 0 { format!("{base}_act") } else { format!("{base}_act{}", k + 1) };
            }
        }
    }
    // two actuators on one joint: their actuator names instead
    for i in 0..act.len() {
        if !act[i].is_empty() && act.iter().filter(|a| **a == act[i]).count() > 1 {
            let dup = act[i].clone();
            for (k, a) in act.iter_mut().enumerate() {
                if *a == dup {
                    let u = (0..m.nu()).find(|&u| adr[u] >= 0 && (adr[u] as usize..(adr[u] + num[u]) as usize).contains(&k)).unwrap_or(0);
                    *a = format!("{}_act", m.name(mjtObj_::mjOBJ_ACTUATOR, u).unwrap_or_else(|| format!("actuator{}", u + 1)));
                }
            }
        }
    }
    for (k, a) in act.iter_mut().enumerate() {
        if a.is_empty() {
            *a = format!("act{}", k + 1);
        }
    }
    x.extend(act);
    x
}

impl Plant {
    /// The joint (index into `joints`) that output `o` measures: a joint position/velocity output
    /// or a joint sensor (jointpos, jointvel, …). None for other sensors.
    /// Physical unit of input `i` (the actuator's control): "V" for a voltage input, else the
    /// generalised force of the joint it drives ("N·m" on a hinge, "N" on a slide).
    pub fn input_unit(&self, i: usize) -> Option<&'static str> {
        let name = self.inputs.get(i)?.to_lowercase();
        if name.contains("volt") {
            return Some("V");
        }
        let m = &self.model;
        if m.actuator_trntype().get(i).copied() == Some(crate::ffi::mjtTrn_::mjTRN_TENDON) && name.ends_with("_t") {
            return Some("N·m"); // a closed mechanism's loop joint (a fixed tendon of hinge angles)
        }
        if m.actuator_trntype().get(i).copied() != Some(crate::ffi::mjtTrn_::mjTRN_JOINT) {
            return None;
        }
        let j = m.actuator_trnid()[2 * i] as usize;
        match m.jnt_type().get(j).copied()? {
            mjtJoint_::mjJNT_HINGE => Some("N·m"),
            mjtJoint_::mjJNT_SLIDE => Some("N"),
            _ => None,
        }
    }

    /// Physical unit of output `o` (from the sensor type and the joint it measures).
    pub fn output_unit(&self, o: usize) -> Option<&'static str> {
        use crate::ffi::mjtSensor_ as S;
        let out = self.outputs.get(o)?;
        let m = &self.model;
        let hinge_of_dof = |dof: usize| self.joints.iter().find(|j| j.dofadr == dof).map(|j| j.hinge);
        let pick = |hinge: Option<bool>, rot: &'static str, lin: &'static str| hinge.map(|h| if h { rot } else { lin });
        match out.kind {
            OutKind::Qpos => pick(hinge_of_dof(out.index), "rad", "m"),
            OutKind::Qvel => pick(hinge_of_dof(out.index), "rad/s", "m/s"),
            OutKind::Sensor => {
                let (adr, dim) = (m.sensor_adr(), m.sensor_dim());
                let s = (0..m.nsensor()).find(|&s| {
                    let a = adr[s] as usize;
                    out.index >= a && out.index < a + dim[s] as usize
                })?;
                let joint_hinge = || {
                    (m.sensor_objtype()[s] == mjtObj_::mjOBJ_JOINT)
                        .then(|| m.jnt_type()[m.sensor_objid()[s] as usize] == mjtJoint_::mjJNT_HINGE)
                };
                match m.sensor_type()[s] {
                    S::mjSENS_JOINTPOS => pick(joint_hinge(), "rad", "m"),
                    S::mjSENS_JOINTVEL => pick(joint_hinge(), "rad/s", "m/s"),
                    // a closed mechanism's loop joint is measured through a fixed tendon of hinge angles
                    S::mjSENS_TENDONPOS if out.name.ends_with("_q") => Some("rad"),
                    S::mjSENS_TENDONVEL if out.name.ends_with("_w") => Some("rad/s"),
                    S::mjSENS_FRAMEPOS => Some("m"),
                    S::mjSENS_VELOCIMETER | S::mjSENS_FRAMELINVEL => Some("m/s"),
                    S::mjSENS_GYRO | S::mjSENS_FRAMEANGVEL => Some("rad/s"),
                    S::mjSENS_ACCELEROMETER => Some("m/s²"),
                    S::mjSENS_FORCE => Some("N"),
                    S::mjSENS_TORQUE => Some("N·m"),
                    S::mjSENS_ACTUATORFRC => self.input_unit(m.sensor_objid()[s] as usize).filter(|u| *u != "V"),
                    _ => None,
                }
            }
        }
    }

    /// "name [unit]" for output `o` (just the name when the unit is unknown).
    pub fn output_label(&self, o: usize) -> String {
        let n = self.outputs.get(o).map(|x| x.name.clone()).unwrap_or_default();
        with_unit(&n, self.output_unit(o))
    }

    /// "name [unit]" for input `i`.
    pub fn input_label(&self, i: usize) -> String {
        let n = self.inputs.get(i).cloned().unwrap_or_default();
        with_unit(&n, self.input_unit(i))
    }

    /// The output called `name`; an old name `q(j)` / `qdot(j)` that is now measured by a sensor
    /// (F153: each signal listed once) finds that sensor, so saved selections stay valid.
    pub fn output_index(&self, name: &str) -> Option<usize> {
        if let Some(i) = self.outputs.iter().position(|o| o.name == name) {
            return Some(i);
        }
        let (kind, j) = if let Some(j) = name.strip_prefix("q(").and_then(|r| r.strip_suffix(')')) {
            (crate::ffi::mjtSensor_::mjSENS_JOINTPOS, j)
        } else if let Some(j) = name.strip_prefix("qdot(").and_then(|r| r.strip_suffix(')')) {
            (crate::ffi::mjtSensor_::mjSENS_JOINTVEL, j)
        } else {
            return None;
        };
        let m = &self.model;
        let jid = (0..m.njnt()).find(|&k| m.name(mjtObj_::mjOBJ_JOINT, k).as_deref() == Some(j))?;
        let s = (0..m.nsensor()).find(|&s| m.sensor_type()[s] == kind && m.sensor_objtype()[s] == mjtObj_::mjOBJ_JOINT
            && m.sensor_objid()[s] as usize == jid)?;
        let adr = m.sensor_adr()[s] as usize;
        self.outputs.iter().position(|o| o.kind == OutKind::Sensor && o.index == adr)
    }

    pub fn output_joint(&self, o: usize) -> Option<usize> {
        let out = self.outputs.get(o)?;
        let m = &self.model;
        let dof = match out.kind {
            OutKind::Qpos | OutKind::Qvel => out.index,
            OutKind::Sensor => {
                let s = m.sensor_adr().iter().position(|&a| a as usize == out.index)?;
                if m.sensor_objtype()[s] != crate::ffi::mjtObj_::mjOBJ_JOINT {
                    return None;
                }
                m.jnt_dofadr()[m.sensor_objid()[s] as usize] as usize
            }
        };
        self.joints.iter().position(|j| j.dofadr == dof)
    }

    pub fn new(xml: &str, name: &str, theory: Option<Theory>, base_dir: Option<PathBuf>,
               default_output: Option<&str>) -> Result<Plant, String> {
        let patched = physics_dt().map(|dt| with_timestep(xml, dt));
        let xml = patched.as_deref().unwrap_or(xml);
        let model = Model::from_xml(xml, base_dir.as_deref()).map_err(|e| explain_mj_error(&e))?;
        let m = &model;
        let inputs = (0..m.nu())
            .map(|i| m.name(mjtObj_::mjOBJ_ACTUATOR, i).unwrap_or_else(|| format!("actuator {i}")))
            .collect();
        let mut joints = vec![];
        for j in 0..m.njnt() {
            let t = m.jnt_type()[j];
            if t == mjtJoint_::mjJNT_HINGE as i32 || t == mjtJoint_::mjJNT_SLIDE as i32 {
                joints.push(Joint1 {
                    name: m.name(mjtObj_::mjOBJ_JOINT, j).unwrap_or_else(|| format!("joint{j}")),
                    qposadr: m.jnt_qposadr()[j] as usize,
                    dofadr: m.jnt_dofadr()[j] as usize,
                    hinge: t == mjtJoint_::mjJNT_HINGE as i32,
                });
            }
        }
        let mut outputs = vec![];
        for s in 0..m.nsensor() {
            let nm = m.name(mjtObj_::mjOBJ_SENSOR, s).unwrap_or_else(|| format!("sensor{s}"));
            let (dim, adr) = (m.sensor_dim()[s] as usize, m.sensor_adr()[s] as usize);
            for k in 0..dim {
                let name = if dim == 1 { nm.clone() } else { format!("{nm}[{k}]") };
                outputs.push(Output { name, kind: OutKind::Sensor, index: adr + k, qposadr: 0 });
            }
        }
        // q(j) and qdot(j) for every joint, unless a jointpos / jointvel sensor already measures it:
        // each signal is listed once (F153)
        let sensed = |ty: i32, jid: usize| (0..m.nsensor()).any(|s| m.sensor_type()[s] == ty
            && m.sensor_objtype()[s] == mjtObj_::mjOBJ_JOINT && m.sensor_objid()[s] as usize == jid);
        for j in &joints {
            let jid = (0..m.njnt()).find(|&k| m.jnt_dofadr()[k] as usize == j.dofadr).unwrap_or(0);
            if !sensed(crate::ffi::mjtSensor_::mjSENS_JOINTPOS, jid) {
                outputs.push(Output { name: format!("q({})", j.name), kind: OutKind::Qpos, index: j.dofadr, qposadr: j.qposadr });
            }
            if !sensed(crate::ffi::mjtSensor_::mjSENS_JOINTVEL, jid) {
                outputs.push(Output { name: format!("qdot({})", j.name), kind: OutKind::Qvel, index: j.dofadr, qposadr: j.qposadr });
            }
        }
        // WP40: without a named default, the first output that is not an applied force (t_applied)
        let default_output = default_output
            .and_then(|n| outputs.iter().position(|o| o.name == n))
            .or_else(|| outputs.iter().position(|o| !o.name.ends_with("_applied")))
            .unwrap_or(0);
        let state_names = state_labels(m);
        let off = |bit: i32| m.state_size(mj::STATE_FULL & (bit - 1));
        Ok(Plant {
            dt: m.timestep(),
            nx: 2 * m.nv() + m.na(),
            off_qpos: off(mj::STATE_QPOS),
            off_qvel: off(mj::STATE_QVEL),
            off_act: off(mj::STATE_ACT),
            model: model.clone(),
            xml: xml.to_string(),
            name: name.to_string(),
            theory,
            base_dir,
            sysdef: None,
            params: vec![],
            inputs,
            travel: Travel::of(m),
            joints,
            outputs,
            default_input: 0,
            default_output,
            state_names,
        })
    }

    pub fn from_system(sd: &'static SystemDef, params: &Params) -> Result<Plant, String> {
        let mut p = sd.defaults();
        for (k, v) in params {
            p.insert(k, *v);
        }
        let xml = (sd.build_xml)(&p);
        let mut plant = Plant::new(&xml, sd.name, Some((sd.theory)(&p)), None, Some(sd.default_output))?;
        plant.sysdef = Some(sd);
        plant.params = sd.params.iter().map(|q| (q.key, p[q.key])).collect();
        Ok(plant)
    }

    pub fn nu(&self) -> usize { self.model.nu() }
    pub fn nq(&self) -> usize { self.model.nq() }
    pub fn output_names(&self) -> Vec<String> { self.outputs.iter().map(|o| o.name.clone()).collect() }

    /// FULLPHYSICS state at qpos0 with the 1-DoF joints offset by q0 and given velocities v0.
    pub fn make_state(&self, q0: &[f64], v0: &[f64]) -> Vec<f64> {
        let mut d = Data::new(&self.model);
        for (j, v) in self.joints.iter().zip(q0) {
            d.qpos()[j.qposadr] += v;
        }
        for (j, v) in self.joints.iter().zip(v0) {
            d.qvel()[j.dofadr] = *v;
        }
        // a closed mechanism: the other joints follow the ones that were set, so its loops stay closed
        if crate::closed::is_closed(&self.model) && q0.iter().chain(v0).any(|v| *v != 0.0) {
            let set = |x: &[f64]| self.joints.iter().zip(x).filter(|(_, v)| **v != 0.0).map(|(j, _)| j.dofadr).collect::<Vec<_>>();
            let mut c = Data::new(&self.model.constraint_copy());
            c.qpos().copy_from_slice(d.qpos());
            c.qvel().copy_from_slice(d.qvel());
            crate::closed::assemble(&mut c, &[set(q0)], &set(v0));
            d.qpos().copy_from_slice(c.qpos());
            d.qvel().copy_from_slice(c.qvel());
        }
        d.forward();
        d.get_state(mj::STATE_FULL)
    }

    pub fn zero_state(&self) -> Vec<f64> {
        self.make_state(&[], &[])
    }

    /// Where the start state is, in words: "q = 0", or a closed mechanism's assembled position.
    pub fn start_text(&self) -> &'static str {
        if crate::closed::is_closed(&self.model) { "the assembled start position" } else { "q = 0" }
    }

    /// Let the unforced system come to rest from `x0` (at most `t_max` s).
    /// Returns the rest state and the time it took; else Err(None) when it does not settle, or
    /// Err(Some(t)) when the search ran out of time at `t`, so that it is not known.
    pub fn rest_state(&self, x0: &[f64], t_max: f64) -> Result<(Vec<f64>, f64), Option<f64>> {
        let mut d = Data::new(&self.model);
        d.set_state(x0, mj::STATE_FULL);
        let check = ((0.05 / self.dt) as usize).max(1);
        let n = (t_max / self.dt) as usize;
        // WP61 (F331): the search runs on the UI thread, so it gives up after 1.5 s of wall-clock
        // time, and as soon as the motion blows up
        let start = std::time::Instant::now();
        for i in 0..n {
            d.ctrl().fill(0.0);
            d.step();
            if i % check == 0 {
                if d.qpos().iter().any(|q| !q.is_finite() || q.abs() > 1e3) {
                    return Err(None);
                }
                if start.elapsed().as_secs_f64() > 1.5 {
                    return Err(Some(d.time()));
                }
                d.forward();
                let v = d.qvel().iter().fold(0.0f64, |m, x| m.max(x.abs()));
                let a = d.qacc().iter().fold(0.0f64, |m, x| m.max(x.abs()));
                if v < 1e-7 && a < 1e-6 {
                    let t = d.time();
                    return Ok((d.get_state(mj::STATE_FULL), t));
                }
            }
        }
        Err(None)
    }

    pub fn qpos_of<'a>(&self, state: &'a [f64]) -> &'a [f64] {
        &state[self.off_qpos..self.off_qpos + self.nq()]
    }

    /// Tangent-space deviation dx = state - reference (linearisation coordinates).
    pub fn deviation(&self, state: &[f64], reference: &[f64]) -> Vec<f64> {
        let (nv, na) = (self.model.nv(), self.model.na());
        let mut dx = mj::differentiate_pos(&self.model, self.qpos_of(reference), self.qpos_of(state), 1.0);
        for i in 0..nv {
            dx.push(state[self.off_qvel + i] - reference[self.off_qvel + i]);
        }
        for i in 0..na {
            dx.push(state[self.off_act + i] - reference[self.off_act + i]);
        }
        dx
    }

    #[inline]
    pub fn output_value(&self, d: &mut Data, i: usize) -> f64 {
        let o = &self.outputs[i];
        match o.kind {
            OutKind::Sensor => d.sensordata()[o.index],
            OutKind::Qpos => d.qpos()[o.qposadr],
            OutKind::Qvel => d.qvel()[o.index],
        }
    }

    pub fn read_outputs(&self, d: &mut Data) -> Vec<f64> {
        (0..self.outputs.len()).map(|i| self.output_value(d, i)).collect()
    }

    /// Core loop: for each step set ctrl, compute positions/velocities/sensors (mj_step1),
    /// record (sample i = state at t_i), then integrate (mj_step2).
    /// Returns the time at which the run diverged: MuJoCo resets the data (its clock jumps back
    /// to 0) when the accelerations blow up, so the clock must advance by one step; the run stops
    /// there, after recording the last good sample. See [`run_ex`](Self::run_ex).
    pub fn run<F, G>(&self, x0: &[f64], n: usize, set_ctrl: F, record: G) -> Option<f64>
    where
        F: FnMut(usize, f64, &mut [f64]),
        G: FnMut(usize, f64, &mut Data),
    {
        self.run_ex(x0, n, set_ctrl, record).map(|s| s.0)
    }

    /// [`run`](Self::run) that also says why it stopped: (t, true) when MuJoCo would ignore the
    /// control (non-finite or above mjMAXVAL: it zeroes every control and runs on, so the loop is
    /// no longer closed, F171); that sample is not recorded.
    pub fn run_ex<F, G>(&self, x0: &[f64], n: usize, set_ctrl: F, record: G) -> Option<(f64, bool)>
    where
        F: FnMut(usize, f64, &mut [f64]),
        G: FnMut(usize, f64, &mut Data),
    {
        self.run_until(x0, n, set_ctrl, record, |_, _| false)
    }

    /// The end of a drawn track that a step passed (see [`Travel::passed`]).
    pub fn track_end(&self, before: &[f64], after: &[f64]) -> Option<&Travel> {
        Travel::passed(&self.travel, before, after)
    }

    /// [`run_ex`](Self::run_ex) that also stops when `ended(positions before the step, data after
    /// it)` says so (it then returns None, as a run that went to its end does).
    pub(crate) fn run_until<F, G, E>(&self, x0: &[f64], n: usize, mut set_ctrl: F, mut record: G, mut ended: E) -> Option<(f64, bool)>
    where
        F: FnMut(usize, f64, &mut [f64]),
        G: FnMut(usize, f64, &mut Data),
        E: FnMut(&[f64], &mut Data) -> bool,
    {
        let mut before = vec![0.0; self.nq()];
        let mut d = Data::new(&self.model);
        d.set_state(x0, mj::STATE_FULL);
        let h = self.model.timestep();
        let bad = mj::ffi_warn_badctrl();
        for i in 0..n {
            let t = d.time();
            set_ctrl(i, t, d.ctrl());
            if d.ctrl().iter().any(|v| !v.is_finite() || v.abs() > BADCTRL_MAX) {
                return Some((t, true));
            }
            let w0 = d.warning_count(bad);
            d.step1();
            record(i, t, &mut d);
            before.copy_from_slice(d.qpos());
            d.step2();
            if d.warning_count(bad) > w0 {
                return Some((t, true));
            }
            if d.time() < t + 0.5 * h || !d.qpos().iter().all(|v| v.is_finite()) {
                return Some((t, false));
            }
            if ended(&before, &mut d) {
                return None;
            }
        }
        None
    }

    /// Open-loop simulation. `u` is row-major (n, nu). It ends early where a joint passes the end
    /// of its drawn track ([`Travel`]).
    pub fn simulate(&self, u: &[f64], n: usize, x0: &[f64]) -> SimResult {
        let nu = self.nu();
        let nout = self.outputs.len();
        let nq = self.nq();
        let mut t = Vec::with_capacity(n);
        let mut y = Vec::with_capacity(n * nout);
        let mut qpos = Vec::with_capacity(n * nq);
        let mut track_end = None;
        let stop = self.run_until(x0, n, |i, _, ctrl| ctrl.copy_from_slice(&u[i * nu..(i + 1) * nu]), |_, ti, d| {
            t.push(ti);
            for j in 0..nout {
                y.push(self.output_value(d, j));
            }
            qpos.extend_from_slice(d.qpos());
        }, |before, d| {
            let t = d.time();
            track_end = self.track_end(before, d.qpos()).map(|tr| tr.text(d.qpos(), t));
            track_end.is_some()
        });
        SimResult { t, y, nout, qpos, nq, diverged_at: stop.map(|s| s.0), badctrl: stop.is_some_and(|s| s.1), track_end }
    }
}

// ---------------------------------------------------------------------------
// Input signals
// ---------------------------------------------------------------------------

pub const INPUT_KINDS: [&str; 6] = ["Step", "Impulse", "Ramp", "Sine", "Square", "Free response"];

pub fn make_input(kind: &str, t: &[f64], amp: f64, t0: f64, freq_hz: f64, dt: f64) -> Vec<f64> {
    let mut u = vec![0.0; t.len()];
    match kind {
        "Impulse" => {
            if let Some(i0) = t.iter().position(|&ti| ti >= t0 - 1e-12) {
                u[i0] = amp / dt; // area = amp, applied over one time step
            }
        }
        _ => {
            for (k, &ti) in t.iter().enumerate() {
                let tt = ti - t0;
                if tt < -1e-12 {
                    continue;
                }
                u[k] = match kind {
                    "Step" => amp,
                    "Ramp" => amp * tt,
                    "Sine" => amp * (2.0 * PI * freq_hz * tt).sin(),
                    "Square" => amp * (2.0 * PI * freq_hz * tt + 1e-12).sin().signum(),
                    _ => 0.0,
                };
            }
        }
    }
    u
}

// ---------------------------------------------------------------------------
// Linearisation
// ---------------------------------------------------------------------------

pub struct LinearModel {
    pub ad: Mat,
    pub bd: Mat,
    pub a: Mat,
    pub b: Mat,
    /// rows = plant.outputs
    pub c: Mat,
    pub d: Mat,
    pub dt: f64,
    pub x_op: Vec<f64>,
    pub u_op: Vec<f64>,
    pub y_op: Vec<f64>,
    pub qacc_norm: f64,
    pub state_names: Vec<String>,
    /// which of the plant's states [δq; q̇; act] these are: all of them, except for a closed
    /// mechanism (a linkage), where only the independent joints are states
    pub kept: Vec<usize>,
    pub method: &'static str,
}

impl LinearModel {
    pub fn poles(&self) -> Vec<Complex64> {
        linalg::eig(&self.a)
    }
    pub fn b_col(&self, i: usize) -> DVector<f64> {
        if self.b.ncols() == 0 { DVector::zeros(self.a.nrows()) } else { self.b.column(i).into_owned() }
    }
    pub fn c_row(&self, j: usize) -> DVector<f64> {
        self.c.row(j).transpose().into_owned()
    }
    pub fn d_elem(&self, j: usize, i: usize) -> f64 {
        if self.d.ncols() == 0 { 0.0 } else { self.d[(j, i)] }
    }
    pub fn tf(&self, i_in: usize, i_out: usize) -> (Vec<f64>, Vec<f64>) {
        linalg::ss2tf(&self.a, &self.b_col(i_in), &self.c_row(i_out), self.d_elem(i_out, i_in))
    }

    /// The transfer function in minimal form (zeros on poles cancelled, see `linalg::minreal`).
    pub fn tf_min(&self, i_in: usize, i_out: usize) -> (Vec<f64>, Vec<f64>) {
        linalg::ss2tf_min(&self.a, &self.b_col(i_in), &self.c_row(i_out), self.d_elem(i_out, i_in))
    }
}

/// Linearise the plant about (x_op, u_op): ẋ = A x + B u, y = C x + D u in deviations, with the
/// state x = [δq (per DoF); q̇; act].
///
/// Method (the same as KinetusLab.jl's `linearize`): finite differences (`mjd_transitionFD`) of one
/// step of a private model copy that takes an explicit Euler step with implicit damping off and
/// Euler-integrated activations ([`Model::linearization_copy`]). Its velocity and activation rows
/// are x⁺ = x + h·f(x, u), so A and B follow from (Ad − I)/h and Bd/h exactly; the kinematic rows
/// are δq̇ = q̇. `Ad`, `Bd` are then the zero-order hold of (A, B) over one physics step.
pub fn linearize(plant: &Plant, x_op: &[f64], u_op: &[f64], eps: f64, centered: bool) -> LinearModel {
    if crate::closed::is_closed(&plant.model) {
        if let Some(l) = linearize_closed(plant, x_op, u_op, eps) {
            return l;
        }
    }
    let m = &plant.model.linearization_copy();
    let mut d = Data::new(m);
    d.set_state(x_op, mj::STATE_FULL);
    for (c, u) in d.ctrl().iter_mut().zip(u_op) {
        *c = *u;
    }
    d.forward();
    let y_op = plant.read_outputs(&mut d);
    let qacc_norm = d.qacc().iter().map(|v| v * v).sum::<f64>().sqrt();
    let (ae, be, cs, ds) = d.transition_fd(eps, centered);
    let (nx, nu, nv) = (plant.nx, m.nu(), m.nv());
    let h = plant.dt;
    let mut a = Mat::zeros(nx, nx);
    let mut b = Mat::zeros(nx, nu);
    for i in 0..nv {
        a[(i, nv + i)] = 1.0; // δq̇ = q̇
    }
    for i in nv..nx {
        for j in 0..nx {
            a[(i, j)] = (ae[(i, j)] - if i == j { 1.0 } else { 0.0 }) / h;
        }
        for j in 0..nu {
            b[(i, j)] = be[(i, j)] / h;
        }
    }
    // with ball or free joints the kinematic rows δq̇ = q̇ hold exactly only at rest
    let hinge_slide = m.jnt_type().iter().all(|&t| t == 2 || t == 3);
    let moving = x_op.iter().skip(nv).take(nv).any(|v| v.abs() > 0.0);
    let method = if hinge_slide || !moving { "exact continuous-time finite differences" }
                 else { "continuous-time finite differences (ball/free joint moving: kinematic rows approximate)" };
    let (ad, bd) = zoh(&a, &b, h);
    let mut c = Mat::zeros(plant.outputs.len(), nx);
    let mut dd = Mat::zeros(plant.outputs.len(), nu);
    for (i, o) in plant.outputs.iter().enumerate() {
        match o.kind {
            OutKind::Sensor => {
                c.row_mut(i).copy_from(&cs.row(o.index));
                if nu > 0 {
                    dd.row_mut(i).copy_from(&ds.row(o.index));
                }
            }
            OutKind::Qpos => c[(i, o.index)] = 1.0,
            OutKind::Qvel => c[(i, nv + o.index)] = 1.0,
        }
    }
    let mut u = u_op.to_vec();
    u.resize(nu, 0.0);
    LinearModel { ad, bd, a, b, c, d: dd, dt: plant.dt, x_op: x_op.to_vec(), u_op: u, y_op, qacc_norm,
                  state_names: plant.state_names.clone(), kept: (0..nx).collect(), method }
}

/// [`linearize`] for a closed mechanism (loops held by equality constraints): the state is
/// [δq_i; q̇_i; act] of the independent joints only (see [`crate::closed`]), by central differences
/// of the exact constrained dynamics.
fn linearize_closed(plant: &Plant, x_op: &[f64], u_op: &[f64], eps: f64) -> Option<LinearModel> {
    let m = plant.model.constraint_copy();
    let mut d = Data::new(&m);
    d.set_state(x_op, mj::STATE_FULL);
    crate::closed::assemble(&mut d, &[], &[]);
    let cl = crate::closed::Closed::new(&mut d)?;
    let (nv, nu, na, ni) = (m.nv(), m.nu(), m.na(), cl.ind.len());
    let mut u = u_op.to_vec();
    u.resize(nu, 0.0);
    let n = 2 * ni + na;
    if n == 0 {
        return None;
    }
    let mut x0 = vec![0.0; n];
    for (k, i) in cl.ind.iter().enumerate() {
        x0[ni + k] = d.qvel()[*i];
    }
    x0[2 * ni..].copy_from_slice(d.act());
    let mut f = |x: &[f64], u: &[f64]| -> (Vec<f64>, Vec<f64>, f64) {
        let vi = &x[ni..2 * ni];
        let t = cl.set(&mut d, &x[..ni], vi);
        d.act().copy_from_slice(&x[2 * ni..]);
        d.ctrl().copy_from_slice(u);
        d.forward();
        let y = plant.read_outputs(&mut d);
        let a = cl.qdd(&mut d, &t, vi);
        let mut dx = vi.to_vec();
        dx.extend(cl.ind.iter().map(|i| a[*i]));
        dx.extend_from_slice(d.act_dot());
        (dx, y, a.norm())
    };
    let (_, y_op, qacc_norm) = f(&x0, &u);
    let ny = plant.outputs.len();
    let e = eps.max(1e-7);
    let (mut a, mut b, mut c, mut dd) = (Mat::zeros(n, n), Mat::zeros(n, nu), Mat::zeros(ny, n), Mat::zeros(ny, nu));
    for j in 0..n + nu {
        let (mut xp, mut xm, mut up, mut um) = (x0.clone(), x0.clone(), u.clone(), u.clone());
        if j < n {
            xp[j] += e;
            xm[j] -= e;
        } else {
            up[j - n] += e;
            um[j - n] -= e;
        }
        let ((fp, yp, _), (fm, ym, _)) = (f(&xp, &up), f(&xm, &um));
        for i in 0..n {
            let v = (fp[i] - fm[i]) / (2.0 * e);
            if j < n { a[(i, j)] = v } else { b[(i, j - n)] = v }
        }
        for i in 0..ny {
            let v = (yp[i] - ym[i]) / (2.0 * e);
            if j < n { c[(i, j)] = v } else { dd[(i, j - n)] = v }
        }
    }
    let (ad, bd) = zoh(&a, &b, plant.dt);
    let kept: Vec<usize> = cl.ind.iter().copied().chain(cl.ind.iter().map(|i| nv + i)).chain((0..na).map(|i| 2 * nv + i)).collect();
    Some(LinearModel { ad, bd, a, b, c, d: dd, dt: plant.dt, x_op: x_op.to_vec(), u_op: u, y_op, qacc_norm,
                       state_names: kept.iter().map(|i| plant.state_names[*i].clone()).collect(), kept,
                       method: "closed mechanism: the independent joints only, exact constrained dynamics" })
}

/// Zero-order-hold discretisation: exp([A B; 0 0]·dt) = [Ad Bd; 0 I].
pub fn zoh(a: &Mat, b: &Mat, dt: f64) -> (Mat, Mat) {
    let (nx, nu) = (a.nrows(), b.ncols());
    let mut m = Mat::zeros(nx + nu, nx + nu);
    m.view_mut((0, 0), (nx, nx)).copy_from(a);
    if nu > 0 {
        m.view_mut((0, nx), (nx, nu)).copy_from(b);
    }
    let e = linalg::expm(&(m * dt));
    (e.view((0, 0), (nx, nx)).into_owned(), e.view((0, nx), (nx, nu)).into_owned())
}

pub struct PoleInfo {
    pub pole: Complex64,
    pub pair: bool,
    pub wn: f64,
    pub zeta: f64,
    pub tau: f64,
    pub stable: bool,
    pub marginal: bool,
}

/// A pole on the imaginary axis that repeats without as many eigenvectors (a Jordan block, e.g.
/// two poles at s = 0 with rank(A) = n − 1): the response grows like t, so the system is unstable
/// (MATLAB's `isstable` is false), not marginally stable. Returns that pole and its multiplicity
/// (review 2026-12-14, F1: the cart-pole PID loop's cart drifts like t).
pub fn defective_marginal(a: &crate::linalg::Mat) -> Option<(Complex64, usize)> {
    let n = a.nrows();
    let poles = crate::linalg::eig(a);
    let tol = marginal_tol(&poles);
    let scale = a.abs().max().max(1e-12);
    let mut seen: Vec<Complex64> = vec![];
    // WP54 (F311): a Jordan block of size ≥ 2 at λ exists exactly when nullity((λI − A)²) >
    // nullity(λI − A). Counting the poles "near" λ instead (within 1 % of the fastest pole, as
    // before) took slow stable poles such as −0.12 for repeated poles at 0 and called stable
    // models unstable.
    for &l in poles.iter().filter(|z| z.re.abs() <= tol && z.im >= -tol) {
        if seen.iter().any(|s| (s - l).norm() <= 10.0 * tol) {
            continue;
        }
        seen.push(l);
        if poles.iter().filter(|z| (**z - l).norm() <= 10.0 * tol).count() < 2 {
            continue;
        }
        let li = nalgebra::DMatrix::<Complex64>::from_fn(n, n, |i, j| {
            Complex64::new(if i == j { l.re } else { 0.0 }, if i == j { l.im } else { 0.0 }) - a[(i, j)]
        });
        let s1 = scale.max(l.norm());
        let nullity1 = linalg::svd(li.clone(), false, false).singular_values.iter().filter(|v| **v <= 1e-7 * s1).count();
        let nullity2 = linalg::svd(&li * &li, false, false).singular_values.iter().filter(|v| **v <= 1e-7 * s1 * s1).count();
        if nullity2 > nullity1 {
            return Some((l, nullity2));
        }
    }
    None
}

/// A pole this close to the imaginary axis counts as on it. The size of the rounding error of a
/// computed pole: a double pole at 0 beside a fast pole p comes out at about √(ε·|p|). (It was 1e-5
/// of the fastest pole: a tank with a time constant of minutes beside a fast valve was called an
/// integrator, bug hunt B1.)
pub fn marginal_tol(poles: &[Complex64]) -> f64 {
    let fast = poles.iter().map(|p| p.norm()).fold(1.0, f64::max);
    (10.0 * (f64::EPSILON * fast).sqrt()).max(1e-5)
}

/// The time `t` of a sample (k·h) as its decimal number: 0.7000000000000001 s is 0.7 s, so a step at
/// 0.7 s happens at that sample (Julia's simulate rounds its times the same way).
pub fn snap_time(t: f64) -> f64 {
    let q = if t.abs() < 4000.0 { 1e12 } else { 1e9 };
    if t.abs() < 4e6 { (t * q).round() / q } else { t }
}

pub fn describe_poles(poles: &[Complex64]) -> Vec<PoleInfo> {
    let tol = marginal_tol(poles);
    let mut ps: Vec<Complex64> = poles.to_vec();
    ps.sort_by(|a, b| a.re.partial_cmp(&b.re).unwrap().then(b.im.abs().partial_cmp(&a.im.abs()).unwrap()));
    ps.iter()
        .filter(|p| p.im >= -1e-9)
        .map(|&p| {
            let wn = p.norm();
            PoleInfo {
                pole: p,
                pair: p.im.abs() > 1e-9,
                wn,
                zeta: if wn > 1e-12 { -p.re / wn } else { f64::NAN },
                tau: if p.re.abs() > tol { -1.0 / p.re } else { f64::INFINITY },
                stable: p.re < -tol,
                marginal: p.re.abs() <= tol,
            }
        })
        .collect()
}

pub fn ctrb_obsv_rank(a: &Mat, b: &Mat, c: &Mat) -> (usize, usize) {
    let n = a.nrows();
    let mut cm = Mat::zeros(n, n * b.ncols());
    let mut om = Mat::zeros(n * c.nrows(), n);
    let mut ak = Mat::identity(n, n);
    for k in 0..n {
        let blk = &ak * b;
        cm.view_mut((0, k * b.ncols()), (n, b.ncols())).copy_from(&blk);
        let oblk = c * &ak;
        om.view_mut((k * c.nrows(), 0), (c.nrows(), n)).copy_from(&oblk);
        ak = &ak * a;
    }
    (linalg::rank(&cm), linalg::rank(&om))
}

/// Zero-order-hold simulation of a continuous SISO LTI model (matches MuJoCo sampling).
pub fn linear_response(a: &Mat, b: &DVector<f64>, c: &DVector<f64>, d: f64, t: &[f64], u: &[f64], x0: &[f64]) -> Vec<f64> {
    let nx = a.nrows();
    if t.len() < 2 {
        return vec![0.0; t.len()];
    }
    let dt = t[1] - t[0];
    let mut m = Mat::zeros(nx + 1, nx + 1);
    m.view_mut((0, 0), (nx, nx)).copy_from(a);
    m.view_mut((0, nx), (nx, 1)).copy_from(b);
    let e = linalg::expm(&(m * dt));
    let ad = e.view((0, 0), (nx, nx)).into_owned();
    let bd: DVector<f64> = e.view((0, nx), (nx, 1)).column(0).into_owned();
    let mut x = DVector::from_iterator(nx, (0..nx).map(|i| x0.get(i).copied().unwrap_or(0.0)));
    let mut y = Vec::with_capacity(t.len());
    for &ui in u {
        y.push(c.dot(&x) + d * ui);
        x = &ad * &x + &bd * ui;
    }
    y
}

// ---------------------------------------------------------------------------
// Time-domain metrics
// ---------------------------------------------------------------------------

/// Whether a step response has a steady state that the metrics can be measured against.
#[derive(Default, Clone, Copy, Debug, PartialEq)]
pub enum Settle {
    /// within ±2 % of its final value for at least the last 10 % of the window
    #[default]
    Settled,
    /// still moving at the end of the window: overshoot and settling time would be wrong
    NotSettled,
    /// a pole at s = 0: the output ramps and has no final value
    Integrator,
    /// a pole in the right half-plane: the output grows without bound (MATLAB stepinfo gives NaN)
    Unstable,
}

#[derive(Default, Clone, Debug)]
pub struct Metrics {
    pub settle: Settle,
    pub initial: Option<f64>,
    pub final_value: Option<f64>,
    pub rise_time: Option<f64>,
    pub peak: Option<f64>,
    pub peak_time: Option<f64>,
    pub overshoot_pct: Option<f64>,
    pub settling_time: Option<f64>,
    pub zeta_est: Option<f64>,
    pub wn_est: Option<f64>,
    pub tau63: Option<f64>,
    pub log_decrement: Option<f64>,
    pub period: Option<f64>,
}

fn mean_tail(y: &[f64], frac: usize) -> f64 {
    let k = (y.len() / frac).max(3).min(y.len());
    y[y.len() - k..].iter().sum::<f64>() / k as f64
}

/// WP2: true when a step response is still moving at the end of the run: over the last 10 % of
/// the time after the step at `tstart`, it is more than 0.5 % of its range (largest − smallest
/// value after the step) away from its last value. The range, not end − start: a speed that returns
/// to 0 has end = start, and every leftover then counted as motion (review 2026-12-18, W5).
/// Then the last sample is not yet the final value, and stepinfo-style numbers measured against it
/// (overshoot, settling) are not the final ones either.
pub fn still_moving(t: &[f64], y: &[f64], tstart: f64) -> bool {
    let n = t.len().min(y.len());
    let Some(i0) = t[..n].iter().position(|&x| x >= tstart - 1e-12) else { return false };
    if n < i0 + 10 {
        return false;
    }
    let t90 = t[i0] + 0.9 * (t[n - 1] - t[i0]);
    let i90 = t[..n].iter().position(|&x| x >= t90).unwrap_or(n - 1);
    let (lo, hi) = y[i0..n].iter().fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(*v), b.max(*v)));
    let dy = hi - lo;
    dy > 1e-12 && y[i90..n].iter().any(|v| (y[n - 1] - v).abs() > 0.005 * dy)
}

pub fn step_metrics(t: &[f64], y: &[f64], y0: Option<f64>, yf: Option<f64>, tstart: f64) -> Metrics {
    let (t, y): (Vec<f64>, Vec<f64>) = t.iter().zip(y).filter(|(ti, _)| **ti >= tstart - 1e-12)
        .map(|(ti, yi)| (ti - tstart, *yi)).unzip();
    let mut out = Metrics::default();
    if y.len() < 3 {
        return out;
    }
    let y0 = y0.unwrap_or(y[0]);
    // the last sample, as MATLAB's stepinfo(y, t) (a tail mean gave a monotone response overshoot, F178)
    let yf = yf.unwrap_or(y[y.len() - 1]);
    let dy = yf - y0;
    if dy.abs() < 1e-12 {
        return out;
    }
    out.initial = Some(y0);
    out.final_value = Some(yf);
    let yn: Vec<f64> = y.iter().map(|v| (v - y0) / dy).collect();
    let first = |thr: f64| yn.iter().position(|&v| v >= thr);
    if let (Some(i10), Some(i90)) = (first(0.1), first(0.9)) {
        out.rise_time = Some(t[i90] - t[i10]);
    }
    let ip = yn.iter().enumerate().fold(0, |b, (i, v)| if *v > yn[b] { i } else { b });
    out.peak = Some(y[ip]);
    out.peak_time = Some(t[ip]);
    let os = ((yn[ip] - 1.0) * 100.0).max(0.0);
    out.overshoot_pct = Some(os);
    out.settling_time = match yn.iter().rposition(|v| (v - 1.0).abs() > 0.02) {
        None => Some(0.0),
        Some(i) if i < t.len() - 1 => Some(t[i + 1]),
        _ => Some(f64::NAN), // not settled within the window
    };
    if os > 0.05 && ip < t.len() - 1 {
        let ln = (os / 100.0).ln();
        let zeta = -ln / (PI * PI + ln * ln).sqrt();
        let wd = PI / t[ip];
        out.zeta_est = Some(zeta);
        out.wn_est = Some(wd / (1.0 - zeta * zeta).sqrt());
    }
    out.tau63 = first(0.632).map(|i| t[i]);
    // settled only when the response stays in the 2 % band over the last 10 % of the window
    let window = t[t.len() - 1];
    if out.settling_time.is_none_or(|ts| !ts.is_finite() || ts > 0.9 * window) {
        out.settle = Settle::NotSettled;
    }
    out
}

/// A state-space realisation (controllable canonical form) of a proper SISO transfer function.
pub fn tf2ss(num: &[f64], den: &[f64]) -> Option<(Mat, DVector<f64>, DVector<f64>, f64)> {
    let den = linalg::trim_leading(den);
    let num = linalg::trim_leading(num);
    let n = den.len().checked_sub(1)?;
    if n == 0 || num.len() > den.len() || den[0] == 0.0 {
        return None;
    }
    let a: Vec<f64> = den.iter().map(|v| v / den[0]).collect();
    let mut b = vec![0.0; den.len() - num.len()];
    b.extend(num.iter().map(|v| v / den[0]));
    let d = b[0];
    let mut am = Mat::zeros(n, n);
    for j in 0..n {
        am[(0, j)] = -a[j + 1];
    }
    for i in 1..n {
        am[(i, i - 1)] = 1.0;
    }
    let mut bm = DVector::zeros(n);
    bm[0] = 1.0;
    let cm = DVector::from_iterator(n, (0..n).map(|i| b[i + 1] - d * a[i + 1]));
    Some((am, bm, cm, d))
}

/// The step response of a linear model G(s) = num/den for an input step du, as MATLAB `stepinfo`
/// measures it: final value G(0)·du, on a window long enough to settle (8 time constants of the
/// slowest pole). Returns the verdict and, for a stable model without an integrator, the metrics.
/// `t_needed` is ≈ 4/σ of the slowest pole, the time the response needs to settle.
pub fn linear_step(num: &[f64], den: &[f64], du: f64) -> (Settle, Option<Metrics>, Option<f64>) {
    let (num, den) = linalg::minreal(num, den, linalg::MINREAL_TOL);
    let poles = linalg::roots(&den);
    let tol = marginal_tol(&poles);
    if poles.iter().any(|p| p.re > tol) {
        return (Settle::Unstable, None, None);
    }
    if poles.iter().any(|p| p.norm() <= tol) {
        return (Settle::Integrator, None, None);
    }
    if poles.iter().any(|p| p.re.abs() <= tol) {
        return (Settle::NotSettled, None, None); // poles on the imaginary axis: it oscillates for ever
    }
    let sigma = poles.iter().map(|p| -p.re).fold(f64::MAX, f64::min);
    let t_needed = if sigma.is_finite() && sigma > 0.0 { Some(4.0 / sigma) } else { None };
    let Some((a, b, c, d)) = tf2ss(&num, &den) else { return (Settle::Settled, None, t_needed) };
    let horizon = (8.0 / sigma).clamp(1e-3, 5000.0);
    let fastest = poles.iter().map(|p| p.norm()).fold(0.0, f64::max).max(1e-9);
    let n = ((horizon * fastest * 200.0) as usize).clamp(20_000, 400_000);
    let t: Vec<f64> = (0..n).map(|i| horizon * i as f64 / (n - 1) as f64).collect();
    let u = vec![du; n];
    let y = linear_response(&a, &b, &c, d, &t, &u, &vec![0.0; a.nrows()]);
    let g0 = linalg::polyval_c(&num, Complex64::new(0.0, 0.0)).re / linalg::polyval_c(&den, Complex64::new(0.0, 0.0)).re;
    let mut m = step_metrics(&t, &y, Some(0.0), Some(g0 * du), 0.0);
    m.settle = Settle::Settled;
    (Settle::Settled, Some(m), t_needed)
}

/// The DC gain G(0) of num/den (after cancelling common factors); None with a pole at s = 0.
pub fn dc_gain(num: &[f64], den: &[f64]) -> Option<f64> {
    let (num, den) = linalg::minreal(num, den, linalg::MINREAL_TOL);
    let z = Complex64::new(0.0, 0.0);
    let d = linalg::polyval_c(&den, z).re;
    let scale = den.iter().fold(0.0f64, |m, v| m.max(v.abs())).max(1e-300);
    (d.abs() > 1e-12 * scale).then(|| linalg::polyval_c(&num, z).re / d)
}

/// num/den (after cancelling common factors) has a pole at s = 0: G(0) is infinite.
pub fn integrating(num: &[f64], den: &[f64]) -> bool {
    let (num, den) = linalg::minreal(num, den, linalg::MINREAL_TOL);
    let scale = den.iter().fold(0.0f64, |m, v| m.max(v.abs())).max(1e-300);
    let d0 = linalg::polyval_c(&den, Complex64::new(0.0, 0.0)).re;
    d0.abs() <= 1e-12 * scale && num.iter().any(|v| v.abs() > 0.0)
}

/// The resonance of num/den: the largest |G(jω)| [dB] and its ω, between `lo` and `hi` rad/s,
/// refined by golden-section search; None when the largest value is at an end of the range
/// (no resonant peak there). A model that starts at its largest value because of an integrator can
/// still have a peak further on (a crane's swing): the highest one that rises 1 dB or more.
pub fn resonance(num: &[f64], den: &[f64], lo: f64, hi: f64) -> Option<(f64, f64)> {
    if !(lo > 0.0 && hi > lo) {
        return None;
    }
    let g = |w: f64| {
        let s = Complex64::new(0.0, w);
        20.0 * (linalg::polyval_c(num, s) / linalg::polyval_c(den, s)).norm().log10()
    };
    let n = 2000;
    let x: Vec<f64> = (0..n).map(|i| lo.ln() + (hi.ln() - lo.ln()) * i as f64 / (n - 1) as f64).collect();
    let v: Vec<f64> = x.iter().map(|&l| g(l.exp())).collect();
    let mut i = v.iter().enumerate().filter(|(_, y)| y.is_finite())
        .max_by(|a, b| a.1.total_cmp(b.1))?.0;
    if i == 0 && integrating(num, den) {
        let mut low = v[0];
        for k in 1..n - 1 {
            low = low.min(v[k]);
            if v[k] > v[k - 1] && v[k] >= v[k + 1] && v[k] > low + 1.0 && (i == 0 || v[k] > v[i]) {
                i = k;
            }
        }
    }
    if i == 0 || i == n - 1 {
        return None;
    }
    // golden section on ln ω in [x[i−1], x[i+1]]
    let (mut a, mut b) = (x[i - 1], x[i + 1]);
    let r = (5f64.sqrt() - 1.0) / 2.0;
    for _ in 0..60 {
        let (c, d) = (b - r * (b - a), a + r * (b - a));
        if g(c.exp()) > g(d.exp()) { b = d; } else { a = c; }
    }
    let w = ((a + b) / 2.0).exp();
    Some((w, g(w)))
}

/// Logarithmic-decrement identification of zeta and wn from a decaying oscillation.
pub fn free_response_metrics(t: &[f64], y: &[f64], tstart: f64) -> Metrics {
    let (t, y): (Vec<f64>, Vec<f64>) = t.iter().zip(y).filter(|(ti, _)| **ti >= tstart - 1e-12)
        .map(|(a, b)| (*a, *b)).unzip();
    let mut out = Metrics::default();
    if y.len() < 5 {
        return out;
    }
    let yf = mean_tail(&y, 20);
    out.final_value = Some(yf);
    let e: Vec<f64> = y.iter().map(|v| v - yf).collect();
    let amp = e.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    if amp < 1e-12 {
        return out;
    }
    let pk: Vec<usize> = (1..e.len() - 1)
        .filter(|&i| e[i] > e[i - 1] && e[i] >= e[i + 1] && e[i] > 1e-3 * amp)
        .collect();
    if pk.len() >= 2 {
        let n = (pk.len() - 1).min(5);
        let delta = (e[pk[0]] / e[pk[n]]).ln() / n as f64;
        let zeta = delta / (4.0 * PI * PI + delta * delta).sqrt();
        let td = (t[pk[n]] - t[pk[0]]) / n as f64;
        out.log_decrement = Some(delta);
        out.zeta_est = Some(zeta);
        out.period = Some(td);
        out.wn_est = Some(2.0 * PI / td / (1.0 - zeta * zeta).sqrt());
    }
    out
}

// ---------------------------------------------------------------------------
// Frequency response (stepped sine)
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
pub struct FreqPoint {
    pub w: f64,
    pub gain: f64,
    pub phase_deg: f64,
    pub r2: f64,
    pub t: Vec<f64>,
    pub u: Vec<f64>,
    pub y: Vec<f64>,
    pub qpos: Vec<f64>,
    /// the run diverged at this time (the point is not valid)
    pub diverged_at: Option<f64>,
}

/// Fit y ≈ a sin(wt) + b cos(wt) + c + d (t - t0). Returns (amplitude, phase rad, R²).
pub fn sine_fit(t: &[f64], y: &[f64], w: f64) -> (f64, f64, f64) {
    let n = t.len();
    let x = DMatrix::from_fn(n, 4, |i, j| match j {
        0 => (w * t[i]).sin(),
        1 => (w * t[i]).cos(),
        2 => 1.0,
        _ => t[i] - t[0],
    });
    let yv = DVector::from_column_slice(y);
    let coef = linalg::lstsq(&x, &yv);
    let resid = &yv - &x * &coef;
    let mean = y.iter().sum::<f64>() / n as f64;
    let ss: f64 = y.iter().map(|v| (v - mean).powi(2)).sum();
    let r2 = if ss > 0.0 { 1.0 - resid.norm_squared() / ss } else { 0.0 };
    (coef[0].hypot(coef[1]), coef[1].atan2(coef[0]), r2)
}

#[allow(clippy::too_many_arguments)]
pub fn frequency_point(plant: &Plant, x0: &[f64], i_in: usize, i_out: usize, w: f64, amp: f64,
                       settle_cycles: f64, meas_cycles: f64, settle_time: f64) -> FreqPoint {
    let dt = plant.dt;
    let period = 2.0 * PI / w;
    let max_steps = 3_000_000usize;
    let n_meas = ((meas_cycles * period / dt).round() as usize).max(20);
    let n_settle = (((settle_cycles * period).max(settle_time) / dt) as usize).min(max_steps.saturating_sub(n_meas));
    let n = n_settle + n_meas;
    let keep = 1500usize;
    let step = (n_meas / keep).max(1);
    let (mut tt, mut uu, mut yy, mut qq) = (vec![], vec![], vec![], vec![]);
    let (mut tf, mut yf) = (Vec::with_capacity(n_meas), Vec::with_capacity(n_meas));
    let diverged_at = plant.run(x0, n, |_, t, ctrl| {
        ctrl.fill(0.0);
        ctrl[i_in] = amp * (w * t).sin();
    }, |i, t, d| {
        if i >= n_settle {
            let y = plant.output_value(d, i_out);
            tf.push(t);
            yf.push(y);
            if (i - n_settle) % step == 0 {
                tt.push(t);
                uu.push(amp * (w * t).sin());
                yy.push(y);
                qq.extend_from_slice(d.qpos());
            }
        }
    });
    let (g, ph, r2) = if tf.len() >= 4 { sine_fit(&tf, &yf, w) } else { (f64::NAN, f64::NAN, 0.0) };
    FreqPoint { w, gain: g / amp, phase_deg: ph.to_degrees(), r2, t: tt, u: uu, y: yy, qpos: qq, diverged_at }
}

pub fn unwrap_deg(prev: Option<f64>, mut ph: f64) -> f64 {
    // the first point: a negative real value (1/s², a negative gain) is −180°, as MATLAB's bode shows
    // it, not +180° (atan2's sign of −0.0 decided it before: +180° on one page, −180° on another,
    // Dyad review L3)
    if prev.is_none() && ph > 180.0 - 1e-6 {
        ph -= 360.0;
    }
    if let Some(p) = prev {
        while ph - p > 180.0 {
            ph -= 360.0;
        }
        while ph - p < -180.0 {
            ph += 360.0;
        }
    }
    ph
}

/// Theoretical Bode magnitude (abs) and unwrapped phase (deg) from a transfer function.
pub fn bode_tf(num: &[f64], den: &[f64], w: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let mut mag = vec![];
    let mut ph = vec![];
    let mut prev: Option<f64> = None;
    for &wk in w {
        let s = Complex64::new(0.0, wk);
        let h = linalg::polyval_c(num, s) / linalg::polyval_c(den, s);
        mag.push(h.norm());
        let p = unwrap_deg(prev, h.arg().to_degrees());
        ph.push(p);
        prev = Some(p);
    }
    (mag, ph)
}

/// The −3 dB bandwidth of G(s) = num/den relative to |G(0)| (F175): None when G has a pole at
/// s = 0 (an integrator has no DC gain to refer to) or never falls 3 dB below it.
pub fn bandwidth_tf(num: &[f64], den: &[f64]) -> Option<f64> {
    let g0 = dc_gain(num, den)?.abs();
    if !(g0 > 0.0 && g0.is_finite()) {
        return None;
    }
    let target = g0 / 2f64.sqrt();
    let g = |w: f64| (linalg::polyval_c(num, Complex64::new(0.0, w)) / linalg::polyval_c(den, Complex64::new(0.0, w))).norm();
    // the first crossing on a fine log grid, then bisection
    let (lo, hi, n) = (1e-6f64, 1e7f64, 2600usize);
    let mut prev = lo;
    for i in 1..=n {
        let w = 10f64.powf(lo.log10() + (hi.log10() - lo.log10()) * i as f64 / n as f64);
        if g(w) < target {
            let (mut a, mut b) = (prev, w);
            for _ in 0..80 {
                let m = (a * b).sqrt();
                if g(m) < target { b = m } else { a = m }
            }
            return Some((a * b).sqrt());
        }
        prev = w;
    }
    None
}

/// −3 dB bandwidth of measured points relative to the lowest-frequency one (a measured
/// estimate: it is the model's bandwidth only when the lowest frequency is in the flat band).
pub fn bandwidth(w: &[f64], mag_db: &[f64]) -> f64 {
    if w.is_empty() {
        return f64::NAN;
    }
    let r = mag_db[0] - 3.0;
    match mag_db.iter().position(|&v| v < r) {
        Some(i) if i > 0 => {
            let (x0, x1) = (w[i - 1].log10(), w[i].log10());
            let (y0, y1) = (mag_db[i - 1], mag_db[i]);
            10f64.powf(x0 + (r - y0) * (x1 - x0) / (y1 - y0))
        }
        _ => f64::NAN,
    }
}

/// The small-signal limit of the measured output: ±0.05 rad for an angle, ±0.01 m for a position
/// (Builder and custom models; the built-in linear models keep their own amplitude); None for
/// other outputs.
pub fn small_signal_limit(p: &Plant, i_out: usize) -> Option<f64> {
    match p.output_unit(i_out) {
        Some("rad") => Some(0.05),
        Some("m") if p.sysdef.is_none() => Some(0.01),
        _ => None,
    }
}

/// The Coulomb friction (MuJoCo frictionloss) of the joint actuator `i_in` drives, on the input
/// side (divided by the gear), with its unit: None when there is none (F177).
pub fn input_friction(p: &Plant, i_in: usize) -> Option<(f64, &'static str)> {
    let m = &p.model;
    if i_in >= m.nu() || m.actuator_trntype()[i_in] != crate::ffi::mjtTrn_::mjTRN_JOINT {
        return None;
    }
    let j = m.actuator_trnid()[2 * i_in] as usize;
    let dof = m.jnt_dofadr()[j] as usize;
    let fl = m.dof_frictionloss().get(dof).copied().unwrap_or(0.0);
    let gear = m.actuator_gear()[6 * i_in].abs();
    if !(fl > 0.0 && gear > 0.0) {
        return None;
    }
    let unit = if m.jnt_type()[j] == mjtJoint_::mjJNT_SLIDE { "N" } else { "N·m" };
    Some((fl / gear, unit))
}

/// Two significant digits, rounded (`up`: up).
fn two_sig(a: f64, up: bool) -> f64 {
    let e = 10f64.powf(a.log10().floor() - 1.0);
    if up { (a / e - 1e-9).ceil() * e } else { (a / e).round() * e }
}

/// The default sine amplitude A for a sweep over [`w_lo`, `w_hi`]: small enough that the
/// predicted peak output |G|max·A over the sweep's own range stays in the small-signal range
/// (F152, F176), from the analytical model or else MuJoCo's linearisation, at most `default`;
/// raised to 3× the driven joint's Coulomb friction when the swing allows it (F177). Two
/// significant digits.
pub fn small_signal_amplitude(p: &Plant, i_in: usize, i_out: usize, default: f64, w_lo: f64, w_hi: f64) -> f64 {
    if p.nu() == 0 || i_in >= p.nu() {
        return default;
    }
    let fr = input_friction(p, i_in).map(|f| 3.0 * f.0);
    let Some(limit) = small_signal_limit(p, i_out) else {
        return fr.map_or(default, |a| default.max(two_sig(a, true)));
    };
    let out = &p.outputs[i_out].name;
    let (n, d) = match p.theory.as_ref().filter(|t| t.a.nrows() > 0 && i_in < t.b.ncols()).and_then(|t| {
        let c = t.output(out)?;
        Some(linalg::ss2tf_min(&t.a, &t.b.column(i_in).into_owned(), &DVector::from_column_slice(c), 0.0))
    }) {
        Some(tf) => tf,
        None => linearize(p, &p.zero_state(), &vec![0.0; p.nu()], 1e-6, true).tf_min(i_in, i_out),
    };
    let (lo, hi) = if w_lo > 0.0 && w_hi > w_lo { (w_lo, w_hi) } else { (1e-2, 1e3) };
    let w: Vec<f64> = (0..2000).map(|i| 10f64.powf(lo.log10() + (hi.log10() - lo.log10()) * i as f64 / 1999.0)).collect();
    let (mag, _) = bode_tf(&n, &d, &w);
    let gmax = mag.iter().cloned().filter(|v| v.is_finite()).fold(0.0f64, f64::max);
    if !(gmax > 0.0) {
        return default;
    }
    let a = two_sig((limit / gmax).min(default), false);
    match fr {
        Some(amin) if amin > a && amin * gmax <= limit * (1.0 + 1e-9) => two_sig(amin, true).max(a),
        _ => a,
    }
}

/// The warning when the sweep amplitude `a` is too small for the driven joint's friction (F177).
pub fn friction_note(a: f64, (f, unit): (f64, &str)) -> Option<String> {
    if a < f {
        Some(format!("The input ({} {unit}) is below the joint's Coulomb friction ({} {unit}): the joint may not move; raise A.",
                     fmt(a), fmt(f)))
    } else if a < 3.0 * f {
        Some(format!("The input ({} {unit}) is less than 3× the joint's Coulomb friction ({} {unit}): friction distorts the \
                      points; raise A if the swing allows.", fmt(a), fmt(f)))
    } else {
        None
    }
}

// ---------------------------------------------------------------------------
// PID control
// ---------------------------------------------------------------------------

/// Parallel PID: u = Kp e + Ki ∫e + Kd s/(Tf s + 1)(·), Tf = 1/N.
#[derive(Clone, Debug)]
pub struct Pid {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub n: f64,
    pub umin: f64,
    pub umax: f64,
    pub d_on_measurement: bool,
    pub antiwindup: bool,
    i_term: f64,
    d_term: f64,
    prev: Option<f64>,
}

impl Pid {
    pub fn new(kp: f64, ki: f64, kd: f64, n: f64) -> Pid {
        Pid { kp, ki, kd, n, umin: f64::NEG_INFINITY, umax: f64::INFINITY, d_on_measurement: true,
              antiwindup: true, i_term: 0.0, d_term: 0.0, prev: None }
    }

    pub fn update(&mut self, r: f64, y: f64, dt: f64) -> f64 {
        let e = r - y;
        let x = if self.d_on_measurement { -y } else { e };
        let prev = self.prev.unwrap_or(x);
        let tf = if self.n > 0.0 { 1.0 / self.n } else { 0.0 };
        self.d_term = (tf * self.d_term + self.kd * (x - prev)) / (tf + dt);
        self.prev = Some(x);
        let p = self.kp * e;
        let i_new = self.i_term + self.ki * e * dt;
        let u = p + i_new + self.d_term;
        let u_sat = u.clamp(self.umin, self.umax);
        let winding = self.antiwindup && u != u_sat && (e * self.ki).signum() == (u - u_sat).signum();
        if winding {
            (p + self.i_term + self.d_term).clamp(self.umin, self.umax)
        } else {
            self.i_term = i_new;
            u_sat
        }
    }

    /// Continuous controller C(s) = num/den.
    pub fn tf(&self) -> (Vec<f64>, Vec<f64>) {
        let tf = if self.n > 0.0 { 1.0 / self.n } else { 0.0 };
        // no D term: the filter (tf s + 1) would cancel top and bottom and leave a fictitious pole at −N
        if tf == 0.0 || self.kd == 0.0 {
            return (linalg::trim_leading(&[self.kd, self.kp, self.ki]), vec![1.0, 0.0]);
        }
        // [Kp s (tf s+1) + Ki (tf s+1) + Kd s²] / [s (tf s+1)]
        let num = linalg::polyadd(&linalg::polyadd(&[self.kp * tf, self.kp, 0.0], &[0.0, self.ki * tf, self.ki]),
                                  &[self.kd, 0.0, 0.0]);
        (linalg::trim_leading(&num), vec![tf, 1.0, 0.0])
    }
}

/// Stability margins of a loop L(s) (see [`loop_margins`]); None where L never crosses.
/// As MATLAB's `margin`: of several crossings, the gain margin closest to 0 dB and the phase
/// margin closest to 0° (wrapped into (−180°, 180°]) are reported; all are in `LoopFreq::crossings`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Margins {
    /// gain margin −20·log10|L(jω_pc)| [dB] at the phase crossover ω_pc [rad/s] (∠L = −180° mod 360°)
    pub gm_db: Option<f64>,
    pub w_pc: Option<f64>,
    /// phase margin 180° + ∠L(jω_gc) [deg] at the gain crossover ω_gc [rad/s] (|L| = 1)
    pub pm_deg: Option<f64>,
    pub w_gc: Option<f64>,
}

/// L(jω) on a frequency grid: magnitude [dB] and continuous phase [deg].
#[derive(Clone, Debug, Default)]
pub struct LoopFreq {
    pub w: Vec<f64>,
    pub mag_db: Vec<f64>,
    pub phase_deg: Vec<f64>,
    /// every crossing, in order of ω (MATLAB `allmargin`)
    pub crossings: Vec<Crossing>,
}

/// One crossing of a loop: a gain crossover (|L| = 1, value = phase margin [deg]) or a phase
/// crossover (∠L = −180° mod 360°, value = gain margin [dB]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossing {
    pub gain_crossover: bool,
    pub w: f64,
    pub value: f64,
}

/// An angle in degrees wrapped into (−180°, 180°].
pub fn wrap_deg(x: f64) -> f64 {
    x - 360.0 * ((x - 180.0) / 360.0).ceil()
}

/// A loop L(s) = num/den · e^(−s·delay) as gain, zeros and poles, evaluated with a continuous
/// phase: each factor (jω − r) contributes atan2(ω − Im r, −Re r), so an integrator starts at −90°
/// (ControlSystemsBase's `margin` with `adjust_phase_start` does the same) and the phase never
/// jumps by 360°.
struct LoopFn {
    k: f64,
    zeros: Vec<Complex64>,
    poles: Vec<Complex64>,
    delay: f64,
    /// Some(Ts): a discrete loop L(z) in z, evaluated on z = e^(jωTs) up to the Nyquist frequency π/Ts
    ts: Option<f64>,
}

impl LoopFn {
    fn new(num: &[f64], den: &[f64], delay: f64) -> Option<Self> {
        let (n, d) = (linalg::trim_leading(num), linalg::trim_leading(den));
        if n.is_empty() || d.is_empty() || d[0] == 0.0 || n.iter().all(|v| *v == 0.0) {
            return None;
        }
        Some(LoopFn { k: n[0] / d[0], zeros: linalg::roots(&n), poles: linalg::roots(&d), delay: delay.max(0.0), ts: None })
    }
    fn new_z(num: &[f64], den: &[f64], ts: f64) -> Option<Self> {
        let mut l = Self::new(num, den, 0.0)?;
        l.ts = Some(ts);
        Some(l)
    }
    /// s = jω, or z = e^(jωTs) for a discrete loop.
    fn at(&self, w: f64) -> Complex64 {
        match self.ts {
            None => Complex64::new(0.0, w),
            Some(t) => Complex64::from_polar(1.0, w * t),
        }
    }
    fn mag_db(&self, w: f64) -> f64 {
        let s = self.at(w);
        let m = self.k.abs() * self.zeros.iter().map(|z| (s - z).norm()).product::<f64>()
                / self.poles.iter().map(|p| (s - p).norm()).product::<f64>();
        20.0 * m.log10()
    }
    /// The phase; for a discrete loop modulo 360° (callers unwrap along ω).
    fn phase_deg(&self, w: f64) -> f64 {
        if self.ts.is_some() {
            let z = self.at(w);
            let ang = |r: &Complex64| (z - r).arg().to_degrees();
            let mut ph = if self.k < 0.0 { -180.0 } else { 0.0 };
            ph += self.zeros.iter().map(ang).sum::<f64>();
            ph -= self.poles.iter().map(ang).sum::<f64>();
            return ph;
        }
        let ang = |r: &Complex64| if r.norm() < 1e-12 { 90.0 } else { (w - r.im).atan2(-r.re).to_degrees() };
        let mut ph = if self.k < 0.0 { -180.0 } else { 0.0 };
        ph += self.zeros.iter().map(ang).sum::<f64>();
        ph -= self.poles.iter().map(ang).sum::<f64>();
        ph - (w * self.delay).to_degrees()
    }
    /// A log grid that covers the corner frequencies (and the delay) two decades either side.
    fn grid(&self, n: usize) -> Vec<f64> {
        if let Some(t) = self.ts {
            // the z-roots' equivalent s = ln z / Ts set the low end; the top is the Nyquist frequency
            let corners: Vec<f64> = self.zeros.iter().chain(&self.poles).filter(|r| r.norm() > 1e-9)
                .map(|r| r.ln().norm() / t).filter(|v| *v > 1e-9).collect();
            let hi = PI / t * (1.0 - 1e-9);
            let lo = (corners.iter().cloned().fold(1.0, f64::min) / 100.0).max(1e-4).min(hi / 1e3);
            let (a, b) = (lo.log10(), hi.log10());
            return (0..n).map(|i| 10f64.powf(a + (b - a) * i as f64 / (n - 1) as f64)).collect();
        }
        let corners: Vec<f64> = self.zeros.iter().chain(&self.poles).map(|r| r.norm()).filter(|v| *v > 1e-9).collect();
        let (mut lo, mut hi) = if corners.is_empty() { (1.0, 1.0) }
                               else { (corners.iter().cloned().fold(f64::MAX, f64::min), corners.iter().cloned().fold(0.0, f64::max)) };
        lo = (lo.min(1.0) / 100.0).max(1e-4);
        hi = (hi.max(1.0) * 100.0).min(1e6);
        if self.delay > 0.0 {
            hi = hi.max(20.0 / self.delay).min(1e6);
        } else {
            // WP41 (F247): a crossover far above the corners (a PID's Kd·N against a first-order
            // plant crosses |L| = 1 near 10⁵ rad/s): extend by decades while |L| ≥ 0.5, up to 1e8
            while hi < 1e8 && self.mag_db(hi) > -6.0206 {
                hi *= 10.0;
            }
        }
        let (a, b) = (lo.log10(), hi.log10());
        (0..n).map(|i| 10f64.powf(a + (b - a) * i as f64 / (n - 1) as f64)).collect()
    }
}

/// Find ω in [a, b] where f changes sign (bisection on log ω).
fn bisect_log(f: &dyn Fn(f64) -> f64, mut a: f64, mut b: f64) -> f64 {
    let mut fa = f(a);
    for _ in 0..80 {
        let m = (a * b).sqrt();
        let fm = f(m);
        if (fm > 0.0) == (fa > 0.0) { a = m; fa = fm; } else { b = m; }
    }
    (a * b).sqrt()
}

/// Gain and phase margins of the loop L(s) = num/den · e^(−s·delay), and its frequency response.
/// As MATLAB's `margin`: of several crossings, the gain margin closest to 0 dB (the one lost first
/// when the gain changes) and the phase margin closest to 0° are reported; ties go to the lower ω.
pub fn loop_margins(num: &[f64], den: &[f64], delay: f64) -> (Margins, LoopFreq) {
    match LoopFn::new(num, den, delay) {
        Some(l) => margins_of(&l),
        None => (Margins::default(), LoopFreq::default()),
    }
}

/// [`loop_margins`] of a discrete loop L(z) = num/den (polynomials in z) sampled at `ts`, on
/// z = e^(jωTs) for ω up to the Nyquist frequency π/Ts (MATLAB's `margin` of a discrete model).
pub fn loop_margins_z(num: &[f64], den: &[f64], ts: f64) -> (Margins, LoopFreq) {
    match LoopFn::new_z(num, den, ts) {
        Some(l) => margins_of(&l),
        None => (Margins::default(), LoopFreq::default()),
    }
}

fn margins_of(l: &LoopFn) -> (Margins, LoopFreq) {
    let w = l.grid(4000);
    let mag: Vec<f64> = w.iter().map(|&x| l.mag_db(x)).collect();
    // unwrapped along ω (a discrete loop's factors can jump by 360°)
    let near = |p: f64, q: f64| p + 360.0 * ((q - p) / 360.0).round();
    let mut ph: Vec<f64> = Vec::with_capacity(w.len());
    for &x in &w {
        let p = l.phase_deg(x);
        ph.push(match ph.last() { Some(&q) => near(p, q), None => p });
    }
    let mut m = Margins::default();
    let mut crossings = vec![];
    for i in 0..w.len() - 1 {
        // gain crossover |L| = 1
        if mag[i].is_finite() && mag[i + 1].is_finite() && (mag[i] > 0.0) != (mag[i + 1] > 0.0) {
            let wc = bisect_log(&|x| l.mag_db(x), w[i], w[i + 1]);
            let pm = wrap_deg(180.0 + l.phase_deg(wc));
            crossings.push(Crossing { gain_crossover: true, w: wc, value: pm });
            if m.pm_deg.is_none_or(|p| pm.abs() < p.abs() - 1e-9) {
                m.pm_deg = Some(pm);
                m.w_gc = Some(wc);
            }
        }
        // phase crossover ∠L = −180° + k·360°
        let (c0, c1) = (((ph[i] + 180.0) / 360.0).floor(), ((ph[i + 1] + 180.0) / 360.0).floor());
        if c0 != c1 {
            let level = c0.max(c1) * 360.0 - 180.0;
            let q = ph[i];
            let wp = bisect_log(&|x| near(l.phase_deg(x), q) - level, w[i], w[i + 1]);
            let gm = -l.mag_db(wp);
            if gm.is_finite() {
                crossings.push(Crossing { gain_crossover: false, w: wp, value: gm });
            }
            if gm.is_finite() && m.gm_db.is_none_or(|g| gm.abs() < g.abs() - 1e-9) {
                m.gm_db = Some(gm);
                m.w_pc = Some(wp);
            }
        }
    }
    // WP41 (F247): a sampled loop with L(−1) real and negative crosses −180° exactly at the Nyquist
    // frequency, which the grid (it stops just below π/Ts) cannot see change sign
    if let Some(t) = l.ts {
        let wn = PI / t;
        let p = l.phase_deg(wn);
        let k = (p + 180.0) / 360.0;
        let gm = -l.mag_db(wn);
        let seen = crossings.iter().any(|c| !c.gain_crossover && (c.w - wn).abs() < 1e-6 * wn);
        if (k - k.round()).abs() < 1e-6 && gm.is_finite() && !seen {
            crossings.push(Crossing { gain_crossover: false, w: wn, value: gm });
            if m.gm_db.is_none_or(|g| gm.abs() < g.abs() - 1e-9) {
                m.gm_db = Some(gm);
                m.w_pc = Some(wn);
            }
        }
    }
    (m, LoopFreq { w, mag_db: mag, phase_deg: ph, crossings })
}

/// WP41 (F245): what a negative gain margin says about this loop, for the PID page. `p_rhp` is the
/// number of unstable open-loop poles of the plant; `col` = (column name, margins, closed loop
/// unstable) of the loop the page leads with (the exact sampled loop when there is one).
/// A stable loop on an unstable plant with GM < 0 is stable only while the gain stays high enough;
/// an unstable loop on a stable plant with GM < 0 becomes stable when the gain is lowered by more
/// than |GM|. Nothing is said otherwise.
pub fn gm_notes(p_rhp: usize, col: (&str, &Margins, bool), sampled: bool) -> Vec<String> {
    let (name, m, unstable) = col;
    let Some(g) = m.gm_db.filter(|g| *g < 0.0) else { return vec![] };
    let f = crate::core::fmt;
    if !unstable && p_rhp > 0 {
        vec![format!("Negative GM ({name}): the loop is stable only while the gain stays high enough; lowering it by \
                      more than {} dB makes it unstable (the plant has {p_rhp} unstable open-loop pole{}).",
                     f(-g), if p_rhp == 1 { "" } else { "s" })]
    } else if unstable && p_rhp == 0 {
        vec![format!("GM < 0 dB ({name}) here means the loop is unstable: lower the gain by more than {} dB{}.",
                     f(-g), if sampled { " (or lower Ts)" } else { "" })]
    } else {
        vec![]
    }
}

/// MuJoCo's compile error with a plain-language first line for the common mistakes (the original
/// message, with its element and line, follows). Unknown messages are returned as they are.
pub fn explain_mj_error(e: &str) -> String {
    let quoted = |key: &str| -> Option<String> {
        let i = e.find(key)? + key.len();
        let rest = &e[i..];
        let j = rest.find('\'')?;
        Some(rest[..j].to_string())
    };
    let elem = quoted("Element name '").filter(|n| !n.is_empty()).map(|n| format!(" '{n}'")).unwrap_or_default();
    let line = e.find("line ").and_then(|i| e[i + 5..].split(|c: char| !c.is_ascii_digit()).next().map(str::to_string))
        .or_else(|| e.find("Line number=").and_then(|i| e[i + 12..].split(|c: char| !c.is_ascii_digit()).next().map(str::to_string)))
        .filter(|l| !l.is_empty()).map(|l| format!(" (line {l})")).unwrap_or_default();
    let hint = if e.contains("mjMINVAL") {
        format!("Body{elem} moves (it has a joint) but has no mass: add a geom to it, or an <inertial> with a mass{line}.")
    } else if e.contains("XML parse error") || e.contains("XML_ERROR") {
        format!("The XML is not well formed{line}: look for a tag that is not closed (<geom …/> needs the /), a missing quote or a misspelt closing tag.")
    } else if let Some(a) = e.contains("unrecognized attribute").then(|| quoted("unrecognized attribute: '")).flatten() {
        format!("MuJoCo has no attribute '{a}' here{line}: check its spelling in the MJCF reference (e.g. rgba, not colour).")
    } else if e.contains("unrecognized element") {
        let el = quoted("Element '").map(|n| format!(" <{n}>")).unwrap_or_default();
        format!("MuJoCo does not know the element{el}{line}, or it is not allowed at this place: check its spelling and where it sits.")
    } else if let Some(k) = quoted("invalid keyword: '") {
        // the allowed values of the element the error names (audit: a joint type got the geom types)
        let allowed = match quoted("Element '").as_deref() {
            Some("joint") => " Use hinge, slide, ball or free.",
            Some("geom") => " A geom type is plane, sphere, capsule, ellipsoid, cylinder, box or mesh.",
            Some("option") => " Check the value against the MJCF reference (e.g. integrator: Euler, RK4, implicit, implicitfast).",
            _ => "",
        };
        format!("'{k}' is not one of the allowed values of this attribute{line}.{allowed}")
    } else if let Some(a) = quoted("bad format in attribute '") {
        format!("The value of '{a}' is not a number or has the wrong count of numbers{line}.")
    } else if let Some(n) = quoted("repeated name '") {
        format!("Two elements of the same kind are called '{n}'{line}: names must be unique.")
    } else if let Some(t) = quoted("unknown transmission target '") {
        format!("An actuator acts on '{t}', which does not exist{line}: use the name of a joint (or tendon, site) in the model.")
    } else if let Some(f) = quoted("Error opening file '") {
        format!("The file '{f}' was not found: meshes, textures and includes are looked up next to the XML file (or in its meshdir).")
    } else if e.contains("A + B >= C") {
        format!("The inertia{elem} is not physical{line}: each principal moment must be at most the sum of the other two.")
    } else if e.contains("must be positive") {
        format!("A size{elem} is zero or negative{line}: geom sizes must be positive.")
    } else {
        return e.to_string();
    };
    format!("{hint}\nMuJoCo: {e}")
}

impl Pid {
    /// The controller exactly as simulated (KinetusLab.jl's `PID`), C(z) = num/den in z acting on e:
    /// I by forward Euler Ki·Ts/(z − 1); D by backward Euler with the filter Tf = 1/N,
    /// Kd (z − 1)/((Tf + Ts) z − Tf) (on −y in the simulation; on e for the loop gain).
    pub fn tf_z(&self, ts: f64) -> (Vec<f64>, Vec<f64>) {
        let tf = if self.n > 0.0 && self.n.is_finite() { 1.0 / self.n } else { 0.0 };
        let a = tf + ts;
        let (kp, ki, kd) = (self.kp, self.ki * ts, self.kd);
        match (ki != 0.0, kd != 0.0) {
            (false, false) => (vec![kp], vec![1.0]),
            (true, false) => (vec![kp, ki - kp], vec![1.0, -1.0]),
            (false, true) => (vec![kp * a + kd, -kp * tf - kd], vec![a, -tf]),
            (true, true) => {
                let den = vec![a, -tf - a, tf];
                let num = linalg::polyadd(&linalg::polyadd(&linalg::polyscale(&den, kp), &[0.0, ki * a, -ki * tf]),
                                          &[kd, -2.0 * kd, kd]);
                (num, den)
            }
        }
    }
}

/// The controller [`tune_pid`] designs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TuneForm {
    Pi,
    Pid,
}

/// Gains from [`tune_pid`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tuned {
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    /// the derivative filter N [rad/s] (PID; None for a PI, which has no D term)
    pub n: Option<f64>,
    /// the phase the controller adds at ωc [deg]
    pub phase_deg: f64,
    /// the loop sign the design uses: +1, or −1 for negative gains (F160)
    pub sign: f64,
    /// the design used the other sign than the plant's low-frequency gain suggests, because only
    /// that one gives a stable closed loop (an open-loop unstable plant such as the cart-pole)
    pub sign_switched: bool,
}

/// Which loop sign [`tune_pid_with`] may use.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum TuneSign {
    /// try both; keep the one whose closed loop is stable (the plant's low-frequency sign first)
    #[default]
    Auto,
    Plus,
    Minus,
}

/// Ti = TUNE_TI_TD · Td in the PID [`tune_pid`] designs (Åström and Hägglund's usual ratio).
pub const TUNE_TI_TD: f64 = 4.0;
/// N = TUNE_N_TD / Td: the derivative filter 10 times faster than the derivative time.
pub const TUNE_N_TD: f64 = 10.0;

/// The controller's shape C(jωc)/Kp of the PID [`tune_pid`] designs, x = ωc·Td, with the filter
/// time ωc·Tf = max(x/10, ωc/N_max).
fn tune_shape(x: f64, r: f64) -> Complex64 {
    let j = Complex64::new(0.0, 1.0);
    let tf = (x / TUNE_N_TD).max(r);
    1.0 + 1.0 / (j * TUNE_TI_TD * x) + j * x / (1.0 + j * tf)
}

/// Frequency-domain PI/PID design at the crossover (F115, MATLAB `pidtune(G, type, wc)` with a phase
/// margin target; Åström and Hägglund): with G(jωc) = M∠φ, the controller must give
/// C(jωc) = (1/M)∠θ, θ = −180° + PM − φ, so that |L(jωc)| = 1 and ∠L(jωc) = −180° + PM.
/// - PI, C = Kp + Ki/s: θ in (−90°, 0°], Kp = cos θ / M, Ki = −ωc sin θ / M.
/// - PID, C = Kp (1 + 1/(Ti s) + Td s/(Tf s + 1)) with Ti = 4 Td and Tf = Td/10 (N = 10/Td, at most
///   `n_max`): Td from the phase on the rising side of the controller's phase curve (the least
///   derivative that does it), then Kp from the magnitude.
///
/// The loop sign: both are tried and the design whose closed loop is stable is kept (the plant's
/// low-frequency sign first, so a plant with a negative gain gets negative gains; an open-loop
/// unstable plant such as the cart-pole may need the other sign). Err (in words) when the phase
/// cannot be reached, with the PM range this form gives at ωc.
pub fn tune_pid(num: &[f64], den: &[f64], wc: f64, pm_deg: f64, form: TuneForm, n_max: f64) -> Result<Tuned, String> {
    tune_pid_with(num, den, wc, pm_deg, form, n_max, None, TuneSign::Auto)
}

/// [`tune_pid`] with the loop sign chosen (`sign`) and, when `ts` is given, the sampled loop (ZOH
/// plant, PID as simulated) also required to be stable for a sign to qualify (F160).
#[allow(clippy::too_many_arguments)]
pub fn tune_pid_with(num: &[f64], den: &[f64], wc: f64, pm_deg: f64, form: TuneForm, n_max: f64, ts: Option<f64>,
                     sign: TuneSign) -> Result<Tuned, String> {
    let low = |p: &[f64]| p.iter().rev().find(|v| v.abs() > 1e-300).copied().unwrap_or(1.0);
    let pref = if low(num) / low(den) < 0.0 { -1.0 } else { 1.0 };
    let order: Vec<f64> = match sign {
        TuneSign::Auto => vec![pref, -pref],
        TuneSign::Plus => vec![1.0],
        TuneSign::Minus => vec![-1.0],
    };
    // a design qualifies when its closed loop is stable (a pole at s = 0 that the output cannot see,
    // such as the cart position, is allowed) and, with ts, its sampled loop too
    let stable = |t: &Tuned| {
        let pid = Pid::new(t.kp, t.ki, t.kd, t.n.unwrap_or(0.0));
        let cl = closed_loop_poles(num, den, &pid);
        let tol = marginal_tol(&cl);
        let cont = cl.iter().all(|s| s.re < -tol || s.norm() <= tol);
        cont && ts.is_none_or(|ts| discrete_loop(num, den, &pid, ts).is_none_or(|d| !d.unstable()))
    };
    let results: Vec<Result<Tuned, String>> = order.iter().map(|&s| tune_signed(num, den, wc, pm_deg, form, n_max, s)).collect();
    if let Some(t) = results.iter().flatten().find(|t| stable(t)) {
        let mut t = *t;
        t.sign_switched = sign == TuneSign::Auto && t.sign != pref;
        return Ok(t);
    }
    // WP42 (F248): both signs refused: report the sign a stable design needs, i.e. the one whose
    // design at its largest reachable PM is stable; else the one that fails on the lead side (the
    // controller phase needed is above −90°); else the preferred sign
    let cap = |e: &String| match ts {
        Some(ts) if (n_max * ts - 0.5).abs() < 1e-9 => e.replace("the derivative filter N ≤ ", "the derivative filter N ≤ 0.5/Ts = "),
        _ => e.clone(),
    };
    if results.len() == 2 && results.iter().all(|r| r.is_err()) {
        let best_stable = |s: f64| {
            let (theta, _, hi) = tune_range(num, den, wc, pm_deg, form, n_max, s)?;
            let best = pm_deg - (theta - hi);
            if theta <= hi || best <= 0.05 {
                return None;
            }
            tune_signed(num, den, wc, best - 0.05, form, n_max, s).ok().filter(|t| stable(t))
        };
        let lead = |s: f64| tune_range(num, den, wc, pm_deg, form, n_max, s).is_some_and(|(theta, lo, _)| theta > lo);
        let k = if best_stable(order[0]).is_some() {
            0
        } else if best_stable(order[1]).is_some() {
            1
        } else if lead(order[0]) {
            0
        } else if lead(order[1]) {
            1
        } else {
            0
        };
        let e = cap(results[k].as_ref().unwrap_err());
        let sg = if order[k] < 0.0 { "−" } else { "+" };
        if k == 0 {
            return Err(format!("{e} (The other loop sign cannot reach it either.)"));
        }
        // the other sign than the plant's low-frequency gain suggests: named in the short line
        let (short, why) = e.split_once('\n').unwrap_or((e.as_str(), ""));
        let short = match short.split_once(" Try:") {
            Some((a, b)) => format!("{a} Loop sign {sg} (gains of sign {sg}: the other sign gives no stable loop). Try:{b}"),
            None => format!("{short} Loop sign {sg}."),
        };
        return Err(format!("{short}\n{why}"));
    }
    // none is stable: the preferred sign's design (the preview shows its closed loop), or its refusal
    // with one line on what the other sign gives
    match (&results[0], results.get(1)) {
        (Ok(t), _) => Ok(*t),
        (Err(e), Some(Ok(other))) => Err(format!("{e} (With the other loop sign, gains of sign {}, the target is reachable but the \
                                                  closed loop is not stable.)",
                                                 if other.sign < 0.0 { "−" } else { "+" })),
        (Err(e), Some(Err(_))) => Err(format!("{e} (The other loop sign cannot reach it either.)")),
        (Err(e), None) => Err(cap(e)),
    }
}

/// (θ, lo, hi): the controller phase the target needs and the reachable range (lo, hi] of `form`
/// at ωc for the loop sign `sgn` [deg]; None when the inputs are not valid.
fn tune_range(num: &[f64], den: &[f64], wc: f64, pm_deg: f64, form: TuneForm, n_max: f64, sgn: f64) -> Option<(f64, f64, f64)> {
    if !(wc > 0.0 && wc.is_finite() && pm_deg > 0.0 && pm_deg < 180.0) {
        return None;
    }
    let g = linalg::polyval_c(num, Complex64::new(0.0, wc)) / linalg::polyval_c(den, Complex64::new(0.0, wc));
    if !(g.norm() > 0.0 && g.norm().is_finite()) {
        return None;
    }
    let theta = wrap_deg(-180.0 + pm_deg - (g * sgn).arg().to_degrees());
    let r = if n_max > 0.0 && n_max.is_finite() { wc / n_max } else { 0.0 };
    let hi = match form {
        TuneForm::Pi => 0.0,
        TuneForm::Pid => pid_top(r).1,
    };
    Some((theta, -90.0, hi))
}

/// The top of the PID shape's phase curve for the filter ratio r = ωc/N_max: (x = ωc·Td, phase [deg]).
fn pid_top(r: f64) -> (f64, f64) {
    (0..=4000).map(|i| 10f64.powf(-3.0 + 6.0 * i as f64 / 4000.0)).map(|x| (x, tune_shape(x, r).arg().to_degrees()))
        .fold((0.0, f64::NEG_INFINITY), |a, b| if b.1 > a.1 { b } else { a })
}

/// WP42 (F249): a Tune design that meets its target but is fragile: |GM| < 3 dB in a column (the
/// continuous loop or the exact sampled one), or the sampled PM more than 10° below the target.
/// One line with the numbers, or None.
pub fn tune_fragile(m: &Margins, dm: Option<&Margins>, pm_target: f64) -> Option<String> {
    let mut why = vec![];
    for (name, mm) in [("continuous", Some(m)), ("sampled", dm)] {
        if let Some(g) = mm.and_then(|x| x.gm_db).filter(|g| g.abs() < 3.0) {
            why.push(format!("{name} GM {} dB", fmt(g)));
        }
    }
    if let Some(p) = dm.and_then(|d| d.pm_deg).filter(|p| *p < pm_target - 10.0) {
        why.push(format!("sampled PM {}° (target {}°)", fmt(p), fmt(pm_target)));
    }
    (!why.is_empty()).then(|| format!("⚠ Fragile design: {}. A small change of gain or Ts can make it unstable; \
                                       try a lower ωc or a lower Ts.", why.join(", ")))
}

/// The design for one loop sign `sgn` (+1: positive gains on a plant whose G(jωc)·sgn is used).
fn tune_signed(num: &[f64], den: &[f64], wc: f64, pm_deg: f64, form: TuneForm, n_max: f64, sgn: f64) -> Result<Tuned, String> {
    if !(wc > 0.0 && wc.is_finite()) {
        return Err("The crossover ωc must be a positive frequency.".into());
    }
    if !(pm_deg > 0.0 && pm_deg < 180.0) {
        return Err("The phase margin must be between 0° and 180°.".into());
    }
    let g = linalg::polyval_c(num, Complex64::new(0.0, wc)) / linalg::polyval_c(den, Complex64::new(0.0, wc));
    let m = g.norm();
    if !(m > 0.0 && m.is_finite()) {
        return Err(format!("G(jωc) is {} at ωc = {wc} rad/s: pick another crossover.", if m == 0.0 { "zero" } else { "infinite" }));
    }
    let phi = (g * sgn).arg().to_degrees();
    let theta = wrap_deg(-180.0 + pm_deg - phi);
    let r = if n_max > 0.0 && n_max.is_finite() { wc / n_max } else { 0.0 };
    // the reachable controller phase (lo, hi] and the x = ωc·Td of the top (PID)
    let (lo, hi, x_top) = match form {
        TuneForm::Pi => (-90.0, 0.0, 0.0),
        TuneForm::Pid => {
            let (x, ph) = pid_top(r);
            (-90.0, ph, x)
        }
    };
    // F249: the filter cap N ≤ n_max costs lead (more than 1°): say so
    let capped = form == TuneForm::Pid && r > 0.0 && pid_top(0.0).1 - hi > 1.0;
    // a refusal is one short line (what, and what to try), then "\n" and the arithmetic (the UI's tooltip)
    let name = if form == TuneForm::Pi { "a PI" } else { "this PID (Ti = 4·Td, N = 10/Td)" };
    let who = if form == TuneForm::Pi { "A PI" } else { "This PID" };
    let target = format!("PM {}° at {} rad/s", fmt_g(pm_deg), fmt_g(wc));
    let at = format!("at ωc = {} rad/s (∠G = {}°)", fmt_g(wc), format!("{phi:.1}").replace('-', "−"));
    let pid_hint = if form == TuneForm::Pi { " · use PID" } else { "" };
    if theta > hi + 1e-9 {
        let best = pm_deg - (theta - hi);
        if capped {
            let lim = format!("the derivative filter N ≤ {} rad/s limits the lead", fmt_g(n_max));
            return Err(if best > 0.0 {
                format!("{who} cannot reach {target} (at most {best:.1}°: {lim}). Try: lower PM · lower ωc · lower Ts.\n\
                         PM {}° {at} needs {:.1}° of phase from the controller, but {name} gives at most {:.1}° with N \
                         capped ({:.1}° without the cap): the largest phase margin it reaches at this ωc is {:.1}°.",
                        fmt_g(pm_deg), theta, hi, pid_top(0.0).1, best)
            } else {
                format!("{who} cannot reach {target} (no positive PM: {lim}). Try: lower ωc · lower Ts.\n\
                         PM {}° {at} needs {:.1}° of phase from the controller, but {name} gives at most {:.1}° with N \
                         capped: no positive phase margin is reachable at this ωc.", fmt_g(pm_deg), theta, hi)
            });
        }
        return Err(if best > 0.0 {
            format!("{who} cannot reach {target} (at most {best:.1}°). Try: lower ωc · lower PM{pid_hint}.\n\
                     PM {}° {at} needs {:.1}° of phase from the controller, but {name} gives at most {:.1}°: the largest \
                     phase margin {name} reaches at this ωc is {:.1}°.", fmt_g(pm_deg), theta, hi, best)
        } else {
            format!("{who} cannot reach {target} (no positive PM at this ωc). Try: lower ωc{pid_hint}.\n\
                     PM {}° {at} needs {:.1}° of phase from the controller, but {name} gives at most {:.1}°: no positive \
                     phase margin is reachable at this ωc.", fmt_g(pm_deg), theta, hi)
        });
    }
    if theta <= lo + 1e-9 {
        let least = (pm_deg + (lo - theta)).min(180.0);
        return Err(format!("{who} cannot reach {target} (at least {least:.1}°). Try: raise ωc · raise PM.\n\
                            PM {}° {at} needs {:.1}° of phase from the controller, more lag than {name}'s −90°: the \
                            smallest phase margin it gives at this ωc is {least:.1}°.", fmt_g(pm_deg), theta));
    }
    let t = theta.to_radians();
    match form {
        TuneForm::Pi => Ok(Tuned { kp: sgn * t.cos() / m, ki: -sgn * wc * t.sin() / m, kd: 0.0, n: None, phase_deg: theta,
                                   sign: sgn, sign_switched: false }),
        TuneForm::Pid => {
            // bisection on log x over the rising side: the phase goes from −90° (x → 0) up to the top
            let f = |x: f64| tune_shape(x, r).arg().to_degrees() - theta;
            let x = bisect_log(&f, 1e-6 * x_top.max(1e-3), x_top);
            let c = tune_shape(x, r);
            let kp = sgn / (m * c.norm());
            let td = x / wc;
            let n = (TUNE_N_TD / td).min(if r > 0.0 { n_max } else { f64::INFINITY });
            Ok(Tuned { kp, ki: kp / (TUNE_TI_TD * td), kd: kp * td, n: Some(n), phase_deg: theta, sign: sgn, sign_switched: false })
        }
    }
}

/// A number for a sentence: up to 4 significant digits.
fn fmt_g(x: f64) -> String {
    let d = if x == 0.0 { 0 } else { (3 - x.abs().log10().floor() as i32).clamp(0, 12) as usize };
    let s = format!("{:.*}", d, x);
    if s.contains('.') { s.trim_end_matches('0').trim_end_matches('.').to_string() } else { s }
}

/// The sampled loop as it runs: the plant G(s) held by a zero-order hold and sampled every Ts, and
/// the page's PID in z (F113).
#[derive(Clone, Debug, Default)]
pub struct DiscreteLoop {
    pub ts: f64,
    /// margins of L(z) = C(z) G(z) on z = e^(jωTs), ω up to π/Ts
    pub m: Margins,
    pub f: LoopFreq,
    /// closed-loop poles in z (a pole at z = 0, the derivative's one-sample memory, left out)
    pub poles_z: Vec<Complex64>,
    /// the ZOH plant G(z) = gnz/gdz, not reduced (descending powers of z)
    pub gnz: Vec<f64>,
    pub gdz: Vec<f64>,
}

impl DiscreteLoop {
    /// The equivalent s = ln z / Ts of each z-pole.
    pub fn poles_s(&self) -> Vec<Complex64> {
        self.poles_z.iter().map(|z| z.ln() / self.ts).collect()
    }
    /// All closed-loop poles inside the unit circle.
    pub fn stable(&self) -> bool {
        self.poles_z.iter().all(|z| z.norm() < 1.0 - Self::ON_CIRCLE)
    }
    /// A pole outside the unit circle.
    pub fn unstable(&self) -> bool {
        self.poles_z.iter().any(|z| z.norm() > 1.0 + Self::ON_CIRCLE)
    }
    /// |z| within this of 1 is on the unit circle (marginal, e.g. the s = 0 mode of a cart position
    /// the loop does not see).
    pub const ON_CIRCLE: f64 = 1e-7;
}

/// The exact discrete loop of the plant num/den (continuous) and `pid` sampled at `ts` (F113).
pub fn discrete_loop(gn: &[f64], gd: &[f64], pid: &Pid, ts: f64) -> Option<DiscreteLoop> {
    if !(ts > 0.0) || linalg::trim_leading(gd).len() < 2 || linalg::trim_leading(gn).iter().all(|v| *v == 0.0) {
        return None;
    }
    let (a, b, c, d) = tf2ss(gn, gd)?;
    let (ad, bd) = zoh(&a, &Mat::from_column_slice(b.len(), 1, b.as_slice()), ts);
    let bd = bd.column(0).into_owned();
    // F161: not reduced. A z-domain minreal with an absolute tolerance cancels a zero at z = 1
    // against a slow pole near it (at Ts = 1 ms every slow pole is within 1e-4 of z = 1) and moves
    // the margins; exact cancellations leave L(e^(jωTs)) unchanged, and the poles come from the
    // state matrix anyway.
    let (gnz, gdz) = linalg::ss2tf(&ad, &bd, &c, d);
    let (cn, cd) = pid.tf_z(ts);
    let (ln, ld) = (linalg::polymul(&cn, &gnz), linalg::polymul(&cd, &gdz));
    let (m, f) = loop_margins_z(&ln, &ld, ts);
    let poles_z = if d == 0.0 {
        // the states as simulated: plant x, integrator I, derivative state D and the last y (P)
        let n = ad.nrows();
        let tf = if pid.n > 0.0 && pid.n.is_finite() { 1.0 / pid.n } else { 0.0 };
        let al = tf + ts;
        let (has_i, has_d) = (pid.ki != 0.0, pid.kd != 0.0);
        let (ii, id, ip) = (n, n + has_i as usize, n + has_i as usize + 1);
        let dim = n + has_i as usize + 2 * has_d as usize;
        // d_k = (Tf D − Kd (c x − P)) / (Tf + Ts);  u = −Kp c x + I + d_k
        let mut dk = DVector::<f64>::zeros(dim);
        let mut u = DVector::<f64>::zeros(dim);
        for j in 0..n {
            u[j] = -pid.kp * c[j];
        }
        if has_i {
            u[ii] = 1.0;
        }
        if has_d {
            for j in 0..n {
                dk[j] = -pid.kd / al * c[j];
            }
            dk[id] = tf / al;
            dk[ip] = pid.kd / al;
            u += &dk;
        }
        let mut mm = DMatrix::<f64>::zeros(dim, dim);
        for r in 0..n {
            for j in 0..n {
                mm[(r, j)] = ad[(r, j)];
            }
            for j in 0..dim {
                mm[(r, j)] += bd[r] * u[j];
            }
        }
        if has_i {
            mm[(ii, ii)] = 1.0;
            for j in 0..n {
                mm[(ii, j)] = -pid.ki * ts * c[j];
            }
        }
        if has_d {
            for j in 0..dim {
                mm[(id, j)] = dk[j];
            }
            for j in 0..n {
                mm[(ip, j)] = c[j];
            }
        }
        linalg::eig(&mm)
    } else {
        linalg::roots(&linalg::polyadd(&linalg::polymul(&cd, &gdz), &linalg::polymul(&cn, &gnz)))
    };
    let poles_z = poles_z.into_iter().filter(|z| z.norm() > 1e-9).collect();
    Some(DiscreteLoop { ts, m, f, poles_z, gnz, gdz })
}

impl DiscreteLoop {
    /// The set-point response Y/R(z) of the sampled loop with `pid` (derivative on y):
    /// (Kp + Ki·Ts/(z − 1)) G(z) / (1 + C(z) G(z)), not reduced.
    pub fn setpoint_tf(&self, pid: &Pid) -> (Vec<f64>, Vec<f64>) {
        let (cn, cd) = pid.tf_z(self.ts);
        let (pn, pd) = if pid.ki != 0.0 { (vec![pid.kp, pid.ki * self.ts - pid.kp], vec![1.0, -1.0]) } else { (vec![pid.kp], vec![1.0]) };
        let num = linalg::polymul(&linalg::polymul(&pn, &self.gnz), &cd);
        let den = linalg::polymul(&pd, &linalg::polyadd(&linalg::polymul(&cd, &self.gdz), &linalg::polymul(&cn, &self.gnz)));
        (num, den)
    }
}

/// The step response of a sampled loop's Y/R(z) = num/den (descending powers of z, sample time `ts`)
/// for a step `du`, as [`linear_step`] does for G(s): the verdict from `poles_z` (the loop's poles as
/// simulated; a pole on the unit circle that the response does not see is allowed), and the metrics
/// on samples over 8 time constants of the slowest pole inside the circle (F162).
pub fn linear_step_z(num: &[f64], den: &[f64], ts: f64, poles_z: &[Complex64], du: f64) -> (Settle, Option<Metrics>, Option<f64>) {
    if poles_z.iter().any(|z| z.norm() > 1.0 + DiscreteLoop::ON_CIRCLE) {
        return (Settle::Unstable, None, None);
    }
    let inside: Vec<f64> = poles_z.iter().map(|z| z.norm()).filter(|r| *r < 1.0 - DiscreteLoop::ON_CIRCLE).collect();
    let rmax = inside.iter().copied().fold(0.0, f64::max);
    let tau = if rmax > 0.0 { -ts / rmax.ln() } else { ts };
    let t_needed = Some(4.0 * tau);
    let (num, den) = (linalg::trim_leading(num), linalg::trim_leading(den));
    if num.len() > den.len() || den.is_empty() {
        return (Settle::Settled, None, t_needed);
    }
    let Some((a, b, c, d)) = tf2ss(&num, &den) else { return (Settle::Settled, None, t_needed) };
    let n = ((8.0 * tau / ts).ceil() as usize + 2).clamp(50, 400_000);
    let mut x = DVector::<f64>::zeros(a.nrows());
    let (mut t, mut y) = (Vec::with_capacity(n), Vec::with_capacity(n));
    for k in 0..n {
        t.push(k as f64 * ts);
        y.push(c.dot(&x) + d * du);
        x = &a * &x + &b * du;
    }
    if !y.iter().all(|v| v.is_finite()) {
        return (Settle::Unstable, None, None);
    }
    let yf = *y.last().unwrap();
    let mut m = step_metrics(&t, &y, Some(0.0), Some(yf), 0.0);
    m.settle = Settle::Settled;
    (Settle::Settled, Some(m), t_needed)
}

/// Root locus of 1 + K·num/den = 0 for K ≥ 0 (K = 1 is the current controller, F114).
#[derive(Clone, Debug, Default)]
pub struct RootLocus {
    /// the gains, from 0 up, refined where the roots move fast; contains 1.0 exactly
    pub k: Vec<f64>,
    /// one branch per closed-loop pole: its position at each k
    pub branches: Vec<Vec<Complex64>>,
    pub poles: Vec<Complex64>,
    pub zeros: Vec<Complex64>,
    /// num/den has a negative high-frequency gain: the locus of K > 0 is the 0° locus
    pub negative: bool,
}

impl RootLocus {
    /// The branch point nearest to `s`: (k, root).
    pub fn nearest(&self, s: Complex64) -> Option<(f64, Complex64)> {
        let mut best: Option<(f64, f64, Complex64)> = None;
        for br in &self.branches {
            for (i, r) in br.iter().enumerate() {
                let d = (r - s).norm();
                if best.is_none_or(|b| d < b.0) {
                    best = Some((d, self.k[i], *r));
                }
            }
        }
        best.map(|b| (b.1, b.2))
    }
}

pub fn root_locus(num: &[f64], den: &[f64]) -> RootLocus {
    let (num, den) = (linalg::trim_leading(num), linalg::trim_leading(den));
    if den.len() < 2 || num.is_empty() || num.iter().all(|v| *v == 0.0) || num.len() > den.len() {
        return RootLocus::default();
    }
    let roots_at = |k: f64| linalg::roots(&linalg::trim_leading(&linalg::polyadd(&den, &linalg::polyscale(&num, k))));
    let poles = linalg::roots(&den);
    let zeros = linalg::roots(&num);
    let scale = poles.iter().chain(&zeros).map(|r| r.norm()).fold(1.0, f64::max);
    // match `new` to the previous roots: greedy nearest pairs
    let follow = |prev: &[Complex64], new: Vec<Complex64>| -> Vec<Complex64> {
        let mut out = vec![Complex64::new(f64::NAN, 0.0); prev.len()];
        let mut free: Vec<bool> = vec![true; new.len()];
        let mut pairs: Vec<(f64, usize, usize)> = vec![];
        for (i, p) in prev.iter().enumerate() {
            for (j, q) in new.iter().enumerate() {
                pairs.push(((p - q).norm(), i, j));
            }
        }
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut done = vec![false; prev.len()];
        for (_, i, j) in pairs {
            if !done[i] && free[j] {
                out[i] = new[j];
                done[i] = true;
                free[j] = false;
            }
        }
        out
    };
    let mut ks: Vec<f64> = vec![0.0];
    ks.extend((0..=160).map(|i| 10f64.powf(-4.0 + 8.0 * i as f64 / 160.0)));
    if !ks.contains(&1.0) {
        ks.push(1.0);
        ks.sort_by(|a, b| a.total_cmp(b));
    }
    let mut kk = vec![ks[0]];
    let mut rows = vec![poles.clone()];
    for &k in &ks[1..] {
        // refine between the last gain and k while the roots jump
        let mut stack = vec![k];
        while let Some(kn) = stack.pop() {
            let prev = rows.last().unwrap().clone();
            let next = follow(&prev, roots_at(kn));
            let jump = prev.iter().zip(&next).map(|(a, b)| (a - b).norm()).fold(0.0, f64::max);
            let k0 = *kk.last().unwrap();
            if jump > 0.03 * scale && kn - k0 > 1e-9 * kn.max(1e-9) && kk.len() < 4000 {
                stack.push(kn);
                stack.push(if k0 > 0.0 { (k0 * kn).sqrt() } else { kn / 2.0 });
                continue;
            }
            kk.push(kn);
            rows.push(next);
        }
    }
    let n = poles.len();
    let branches = (0..n).map(|b| rows.iter().map(|r| r[b]).collect()).collect();
    RootLocus { k: kk, branches, poles, zeros, negative: num[0] / den[0] < 0.0 }
}

/// The Nyquist curve L(jω) of a loop num/den and the encirclement count (F68).
#[derive(Clone, Debug, Default)]
pub struct Nyquist {
    pub w: Vec<f64>,
    /// L(jω) for ω > 0 (the ω < 0 half is its mirror image)
    pub l: Vec<Complex64>,
    /// open-loop poles in the right half plane
    pub p_rhp: usize,
    /// clockwise encirclements of −1 by the whole contour (counter-clockwise ones count negative)
    pub n_cw: i32,
    /// closed-loop poles in the right half plane, Z = N + P
    pub z_rhp: i32,
    /// closed-loop poles on the imaginary axis (roots of den + num): modes the curve cannot show,
    /// such as a pole–zero cancellation at s = 0
    pub z_axis: usize,
    /// open-loop poles on the imaginary axis (the contour goes round them on the right)
    pub imag_poles: usize,
}

pub fn nyquist(num: &[f64], den: &[f64]) -> Option<Nyquist> {
    let l = LoopFn::new(num, den, 0.0)?;
    let (num, den) = (linalg::trim_leading(num), linalg::trim_leading(den));
    let w = l.grid(3000);
    let lval = |s: Complex64| linalg::polyval_c(&num, s) / linalg::polyval_c(&den, s);
    let lw: Vec<Complex64> = w.iter().map(|&x| lval(Complex64::new(0.0, x))).collect();
    let scale = l.poles.iter().chain(&l.zeros).map(|r| r.norm()).fold(1.0, f64::max);
    let tol = 1e-7 * scale;
    let p_rhp = l.poles.iter().filter(|p| p.re > tol).count();
    let mut on_axis: Vec<f64> = l.poles.iter().filter(|p| p.re.abs() <= tol).map(|p| p.im).collect();
    on_axis.sort_by(|a, b| a.total_cmp(b));
    on_axis.dedup_by(|a, b| (*a - *b).abs() < tol);
    let big = 1e4 * scale;
    let eps = 1e-5 * l.poles.iter().chain(&l.zeros).map(|r| r.norm()).filter(|v| *v > tol).fold(1.0, f64::min);
    // F = 1 + L along the contour; the change of arg F is summed over adaptively fine steps
    let f = |s: Complex64| Complex64::new(1.0, 0.0) + lval(s);
    let mut total = 0.0;
    let mut seg = |path: &dyn Fn(f64) -> Complex64| {
        let mut t: f64 = 0.0;
        let mut prev = f(path(0.0)).arg();
        let mut dt: f64 = 1.0 / 256.0;
        while t < 1.0 {
            let tn = (t + dt).min(1.0);
            let a = f(path(tn)).arg();
            let mut da = a - prev;
            da -= 2.0 * PI * (da / (2.0 * PI)).round();
            if da.abs() > 0.3 && dt > 1e-9 {
                dt /= 2.0;
                continue;
            }
            total += da;
            prev = a;
            t = tn;
            if da.abs() < 0.05 {
                dt = (dt * 2.0).min(1.0 / 64.0);
            }
        }
    };
    // up the imaginary axis from −j·big to +j·big, round each axis pole on the right
    let mut y0 = -big;
    for &b in &on_axis {
        let (lo, hi) = (y0, b - eps);
        if hi > lo {
            // log-spaced in distance from the pole would be nicer; adaptive steps cover it
            seg(&|t: f64| Complex64::new(0.0, lo + (hi - lo) * t));
        }
        seg(&|t: f64| Complex64::new(0.0, b) + Complex64::from_polar(eps, -PI / 2.0 + PI * t));
        y0 = b + eps;
    }
    seg(&|t: f64| Complex64::new(0.0, y0 + (big - y0) * t));
    // the large arc through the right half plane, clockwise
    seg(&|t: f64| Complex64::from_polar(big, PI / 2.0 - PI * t));
    let n_cw = (-total / (2.0 * PI)).round() as i32;
    let cl = linalg::roots(&linalg::trim_leading(&linalg::polyadd(&den, &num)));
    let z_axis = cl.iter().filter(|r| r.re.abs() <= marginal_tol(&cl)).count();
    Some(Nyquist { w, l: lw, p_rhp, n_cw, z_rhp: n_cw + p_rhp as i32, imag_poles: on_axis.len(), z_axis })
}

pub fn closed_loop_poles(pn: &[f64], pd: &[f64], pid: &Pid) -> Vec<Complex64> {
    let (cn, cd) = pid.tf();
    let ch = linalg::trim_leading(&linalg::polyadd(&linalg::polymul(pd, &cd), &linalg::polymul(pn, &cn)));
    linalg::roots(&ch)
}

#[derive(Default, Clone)]
pub struct LoopTrace {
    pub t: Vec<f64>,
    pub r: Vec<f64>,
    pub y: Vec<f64>,
    pub u: Vec<f64>,
    pub w: Vec<f64>,
    pub qpos: Vec<f64>,
}

/// Step-by-step closed-loop simulation (batch runs and live mode).
pub struct ClosedLoopSim {
    pub plant: Arc<Plant>,
    pub data: Data,
    pub i_in: usize,
    pub i_out: usize,
    pub pid: Pid,
    /// open loop (free run): the reference drives the actuator directly, u = r, no feedback
    pub open_loop: bool,
    every: usize,
    ts: f64,
    k: usize,
    u_ctrl: f64,
    kick_force: f64,
    kick_steps: usize,
}

impl ClosedLoopSim {
    pub fn new(plant: Arc<Plant>, x0: &[f64], i_in: usize, i_out: usize, pid: Pid, ts: f64) -> Self {
        let mut data = Data::new(&plant.model);
        data.set_state(x0, mj::STATE_FULL);
        data.forward();
        let every = ((ts / plant.dt).round() as usize).max(1);
        let ts = every as f64 * plant.dt;
        ClosedLoopSim { plant, data, i_in, i_out, pid, open_loop: false, every, ts, k: 0, u_ctrl: 0.0, kick_force: 0.0, kick_steps: 0 }
    }

    pub fn time(&self) -> f64 {
        self.data.time()
    }

    /// Disturbance pulse: generalised force on the output DoF (or DoF 0) for `duration` s.
    pub fn kick(&mut self, force: f64, duration: f64) {
        self.kick_force = force;
        self.kick_steps = ((duration / self.plant.dt) as usize).max(1);
    }

    pub fn advance(&mut self, n: usize, reference: &dyn Fn(f64) -> f64, dist: &dyn Fn(f64) -> f64, out: &mut LoopTrace) {
        self.advance_io(n, reference, dist, &|_| 0.0, out)
    }

    /// As [`advance`](Self::advance) with an output disturbance too: the measured output is
    /// y = plant output + `dist_out(t)` (it is what the controller sees and what is recorded).
    pub fn advance_io(&mut self, n: usize, reference: &dyn Fn(f64) -> f64, dist: &dyn Fn(f64) -> f64,
                      dist_out: &dyn Fn(f64) -> f64, out: &mut LoopTrace) {
        let plant = self.plant.clone();
        let o = &plant.outputs[self.i_out];
        let dof = if o.kind == OutKind::Sensor { 0 } else { o.index };
        let nu = plant.nu();
        for _ in 0..n {
            self.data.step1();
            let t = self.data.time();
            let r = reference(t);
            let y = plant.output_value(&mut self.data, self.i_out) + dist_out(t);
            if self.open_loop {
                self.u_ctrl = r;
            } else if self.k % self.every == 0 {
                self.u_ctrl = self.pid.update(r, y, self.ts);
            }
            let w = dist(t);
            if nu > 0 {
                let ctrl = self.data.ctrl();
                ctrl.fill(0.0);
                ctrl[self.i_in] = self.u_ctrl + w;
            }
            let nv = plant.model.nv();
            if nv > 0 {
                let qf = self.data.qfrc_applied();
                qf.fill(0.0);
                if self.kick_steps > 0 {
                    qf[dof] = self.kick_force;
                    self.kick_steps -= 1;
                }
            }
            out.t.push(t);
            out.r.push(r);
            out.y.push(y);
            out.u.push(self.u_ctrl);
            out.w.push(w);
            out.qpos.extend_from_slice(self.data.qpos());
            self.data.step2();
            self.k += 1;
        }
    }
}

// ---------------------------------------------------------------------------
// Text formatting helpers (shared by GUI and tests)
// ---------------------------------------------------------------------------

/// A number for display (F214, F238): 4 significant digits, "−" (U+2212) for a negative value,
/// and `m×10ⁿ` below 1e-3 or at and above 1e6 ("2×10⁻⁵", "3.5×10³⁶"); NaN "–", ±∞ "∞".
pub fn fmt_num(x: f64) -> String {
    if x.is_nan() {
        return "–".into();
    }
    if x.is_infinite() {
        return if x > 0.0 { "∞".into() } else { "−∞".into() };
    }
    let a = x.abs();
    if a < 1e-12 {
        return "0".into();
    }
    let sign = if x < 0.0 { "−" } else { "" };
    if (1e-3..1e6).contains(&a) {
        let digits = (3 - a.log10().floor() as i32).max(0) as usize;
        let mut t = format!("{:.*}", digits, a);
        if t.contains('.') {
            t = t.trim_end_matches('0').trim_end_matches('.').to_string();
        }
        // rounding up to the next decade (0.99996 → "1")
        if t == "1000000" {
            return format!("{sign}1×10⁶");
        }
        return format!("{sign}{t}");
    }
    let s = format!("{:.3e}", a);
    let (m, e) = s.split_once('e').unwrap_or((&s, "0"));
    let m = if m.contains('.') { m.trim_end_matches('0').trim_end_matches('.') } else { m };
    let e: i32 = e.parse().unwrap_or(0);
    format!("{sign}{m}×10{}", superscript(e))
}

/// [`fmt_num`] keeping the trailing zeros of its 4 significant digits, for columns of numbers
/// (F271): 8.48 → "8.480", 287 → "287.0", 46 → "46.00"; 10⁴ and up as fmt_num ("12345").
pub fn fmt_sig4(x: f64) -> String {
    let a = x.abs();
    if !x.is_finite() || a < 1e-12 || !(1e-3..1e4).contains(&a) {
        return fmt_num(x);
    }
    let sign = if x < 0.0 { "−" } else { "" };
    let mut digits = (3 - a.log10().floor() as i32).max(0) as usize;
    let mut t = format!("{:.*}", digits, a);
    // rounding into the next decade (9.9996 → "10.000"): one decimal fewer
    if t.replace('.', "").trim_start_matches('0').len() > 4 && digits > 0 {
        digits -= 1;
        t = format!("{:.*}", digits, a);
    }
    format!("{sign}{t}")
}

/// An integer in superscript digits ("⁻⁵", "³⁶").
pub fn superscript(n: i32) -> String {
    let d = ['⁰', '¹', '²', '³', '⁴', '⁵', '⁶', '⁷', '⁸', '⁹'];
    let mut s: String = n.unsigned_abs().to_string().chars().map(|c| d[c.to_digit(10).unwrap() as usize]).collect();
    if n < 0 {
        s.insert(0, '⁻');
    }
    s
}

/// A number for display: [`fmt_num`].
pub fn fmt(x: f64) -> String {
    fmt_num(x)
}

/// 4 significant digits with an ASCII exponent ("1.2340e-4") for TeX and machine-read text.
pub fn fmt_e(x: f64) -> String {
    if x.is_nan() {
        "–".into()
    } else if x.is_infinite() {
        "∞".into()
    } else if x.abs() < 1e-12 {
        "0".into()
    } else {
        let s = format!("{:.4e}", x);
        // 4 significant digits, plain notation when reasonable
        let a = x.abs();
        if (1e-3..1e5).contains(&a) {
            let digits = (3 - a.log10().floor() as i32).max(0) as usize;
            let mut t = format!("{:.*}", digits, x);
            if t.contains('.') {
                t = t.trim_end_matches('0').trim_end_matches('.').to_string();
            }
            t
        } else {
            s
        }
    }
}

pub fn fmt_c(z: Complex64) -> String {
    if z.im.abs() < 1e-9 {
        fmt(z.re)
    } else {
        format!("{} {} j{}", fmt(z.re), if z.im >= 0.0 { "+" } else { "−" }, fmt(z.im.abs()))
    }
}

fn sup(n: usize) -> String {
    const D: [char; 10] = ['⁰', '¹', '²', '³', '⁴', '⁵', '⁶', '⁷', '⁸', '⁹'];
    n.to_string().chars().map(|c| D[c.to_digit(10).unwrap() as usize]).collect()
}

pub fn poly_str(c: &[f64]) -> String {
    let n = c.len().saturating_sub(1);
    let mut out = String::new();
    for (i, &a) in c.iter().enumerate() {
        let p = n - i;
        if a.abs() < 1e-12 {
            continue;
        }
        let mag = if p > 0 && (a.abs() - 1.0).abs() < 1e-9 { String::new() } else { fmt(a.abs()) };
        let pw = match p { 0 => String::new(), 1 => "s".into(), _ => format!("s{}", sup(p)) };
        let body = if mag.is_empty() { pw } else if pw.is_empty() { mag } else { format!("{mag} {pw}") };
        let body = if body.is_empty() { "1".into() } else { body };
        if out.is_empty() {
            out = if a < 0.0 { format!("−{body}") } else { body };
        } else {
            out += &format!(" {} {body}", if a < 0.0 { "−" } else { "+" });
        }
    }
    if out.is_empty() { "0".into() } else { out }
}

#[cfg(test)]
mod tests {
    use super::with_timestep;

    #[test]
    fn timestep_patch() {
        let a = with_timestep(r#"<mujoco model="m">
  <option timestep="0.001" integrator="implicitfast"/>
</mujoco>"#, 0.002);
        assert!(a.contains(r#"timestep="2e-3" integrator"#), "{a}");
        let b = with_timestep("<mujoco><option integrator='RK4'><flag contact='disable'/></option></mujoco>", 0.005);
        assert!(b.contains(r#"<option timestep="5e-3" integrator='RK4'>"#), "{b}");
        let c = with_timestep("<mujoco model='x'><worldbody/></mujoco>", 0.01);
        assert!(c.contains(r#"<option timestep="1e-2"/>"#), "{c}");
        let d = with_timestep("<mujoco><option timestep='0.1'/></mujoco>", 0.004);
        assert!(d.contains("timestep='4e-3'"), "{d}");
    }
}
