//! Model Builder engine (Simscape style, no GUI code).
//!
//! A [`Diagram`] is a block diagram with two kinds of connections:
//!
//! * **frame connections** (physical, undirected) between the frame ports of multibody blocks —
//!   World Frame, Rigid Transform, Solid, Revolute / Prismatic / Spherical / 6-DOF joints,
//!   Spring-Damper, External Force and Transform Sensor. Connected frames coincide, as in
//!   Simscape Multibody: a joint moves its follower frame `F` relative to its base frame `B`;
//! * **signal connections** (directed) from an output port to an input port — sources (Constant,
//!   Step, Sine, Ramp, Signal Generator), Gain, Sum, PID, Integrator, Transfer Fcn, Saturation and Scope, plus the
//!   actuation inputs and sensing outputs of the joints.
//!
//! [`Diagram::physics`] turns the frame network into a MuJoCo MJCF model (a body per joint, a
//! jointless child body per Solid, motors for actuated joints, sensors for sensed quantities);
//! [`Diagram::simulate`] runs it with MuJoCo and evaluates the signal blocks at every physics step
//! (sensors are read after `mj_step1`, the controls written before `mj_step2`).

use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use serde::{Deserialize, Serialize};

use crate::builder;
use crate::mj::{Data, Model, mjtObj_};

// =====================================================================================
// Blocks
// =====================================================================================

/// A direction along an axis of a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Axis { X, Y, Z, NX, NY, NZ }

impl Axis {
    pub const ALL: [Axis; 6] = [Axis::X, Axis::Y, Axis::Z, Axis::NX, Axis::NY, Axis::NZ];
    pub fn vec(self) -> [f64; 3] {
        match self {
            Axis::X => [1.0, 0.0, 0.0],
            Axis::Y => [0.0, 1.0, 0.0],
            Axis::Z => [0.0, 0.0, 1.0],
            Axis::NX => [-1.0, 0.0, 0.0],
            Axis::NY => [0.0, -1.0, 0.0],
            Axis::NZ => [0.0, 0.0, -1.0],
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Axis::X => "+x",
            Axis::Y => "+y",
            Axis::Z => "+z",
            Axis::NX => "−x",
            Axis::NY => "−y",
            Axis::NZ => "−z",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Shape { Box, Cylinder, Sphere, Capsule }

impl Shape {
    pub const ALL: [Shape; 4] = [Shape::Box, Shape::Cylinder, Shape::Sphere, Shape::Capsule];
    pub fn label(self) -> &'static str {
        match self {
            Shape::Box => "Box",
            Shape::Cylinder => "Cylinder",
            Shape::Sphere => "Sphere",
            Shape::Capsule => "Capsule",
        }
    }
    /// Names of the used entries of `Solid::size`.
    pub fn dims(self) -> &'static [&'static str] {
        match self {
            Shape::Box => &["length x", "width y", "height z"],
            Shape::Cylinder | Shape::Capsule => &["radius", "length (z)"],
            Shape::Sphere => &["radius"],
        }
    }
}

/// How a Solid's inertia is found.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Inertia {
    /// uniform density over the shape
    FromShape,
    /// all the mass at the frame (textbook point mass); the shape is only drawn
    PointMass,
    /// principal moments about the frame axes [kg m²]
    Custom([f64; 3]),
}

/// Parameters of a Revolute or Prismatic joint (angles in degrees, lengths in metres).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointSpec {
    /// motion axis, in the base frame B
    pub axis: Axis,
    /// spring stiffness [N m/rad or N/m] and damping [N m s/rad or N s/m]
    pub k: f64,
    pub c: f64,
    /// spring equilibrium position [deg or m]
    pub q_eq: f64,
    /// initial position [deg or m] and velocity [deg/s or m/s]
    pub q0: f64,
    pub v0: f64,
    /// torque / force provided by the input port
    pub actuated: bool,
    /// position / velocity sensing output ports
    pub sense_q: bool,
    pub sense_v: bool,
    /// Coulomb friction [N m or N] (MuJoCo `frictionloss`; 0 = none)
    #[serde(default, skip_serializing_if = "is_zero")]
    pub friction: f64,
    /// end stops at `range` [deg or m] (MuJoCo joint limits)
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub limited: bool,
    #[serde(default, skip_serializing_if = "is_zero2")]
    pub range: [f64; 2],
    /// the actuator's torque / force is clipped to ± this [N m or N] (None: unlimited)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub force_limit: Option<f64>,
    /// a slider's drawn track ends at ± this [m] (0: no track): a run ends there. It is no end
    /// stop: the motion up to there and the linear model are those of a free slider, and the
    /// frequency response takes no notice of it.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub track: f64,
}

/// The impedance of the joints' friction-loss constraint (see the MJCF writer).
pub const FRICTION_SOLIMP: &str = "0.9999 0.9999 0.001 0.5 2";

/// The impedance of the joints' limit constraint (see the MJCF writer).
pub const LIMIT_SOLIMP: &str = "0.99 0.9999 0.001 0.5 2";

fn display_digits() -> u8 {
    4
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}
fn yes() -> bool {
    true
}
fn is_yes(v: &bool) -> bool {
    *v
}

/// The Signal Generator's waveforms; each runs between −1 and 1 over one period, as MATLAB's `sin`,
/// `square` and `sawtooth` (the triangle is `sawtooth(·, 0.5)`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Wave {
    #[default]
    Sine,
    Square,
    Sawtooth,
    Triangle,
}

impl Wave {
    pub const ALL: [Wave; 4] = [Wave::Sine, Wave::Square, Wave::Sawtooth, Wave::Triangle];
    pub fn label(self) -> &'static str {
        match self { Wave::Sine => "Sine", Wave::Square => "Square", Wave::Sawtooth => "Sawtooth", Wave::Triangle => "Triangle" }
    }
    /// amp·w(f t) + bias with w the unit wave of period 1 (t ≥ 0). The phase is (f t) mod 1, written
    /// the same way in the exported Julia code (`rem`), so both give the same numbers.
    pub fn value(self, amp: f64, freq: f64, bias: f64, t: f64) -> f64 {
        let ph = (freq * t) % 1.0;
        // a jump falls on its sample although freq·t is rounded (2.9999999999999996 periods are 3; B11)
        let jump = (1e9 * freq * t).round() / 1e9 % 1.0;
        let w = match self {
            Wave::Sine => (2.0 * std::f64::consts::PI * freq * t).sin(),
            Wave::Square => if jump < 0.5 { 1.0 } else { -1.0 },
            Wave::Sawtooth => 2.0 * jump - 1.0,
            Wave::Triangle => 1.0 - 4.0 * (ph - 0.5).abs(),
        };
        amp * w + bias
    }
    /// The same as a Julia expression of t (amp, freq, bias already Julia expressions).
    pub fn julia(self, amp: &str, freq: &str, bias: &str) -> String {
        let ph = format!("rem({freq} * t, 1.0)");
        let jump = format!("rem(round(1e9 * {freq} * t) / 1e9, 1.0)");
        match self {
            Wave::Sine => format!("{amp} * sin(2pi * {freq} * t) + {bias}"),
            Wave::Square => format!("({jump} < 0.5 ? {amp} : -({amp})) + {bias}"),
            Wave::Sawtooth => format!("{amp} * (2 * {jump} - 1) + {bias}"),
            Wave::Triangle => format!("{amp} * (1 - 4 * abs({ph} - 0.5)) + {bias}"),
        }
    }
}

impl BKind {
    /// A Voltage or Current Source set to a constant (its `input` off): that value.
    pub fn fixed_source(&self) -> Option<f64> {
        match self {
            BKind::VoltageSource { input: false, value } | BKind::CurrentSource { input: false, value } => Some(*value),
            _ => None,
        }
    }
}

fn is_zero2(v: &[f64; 2]) -> bool {
    v[0] == 0.0 && v[1] == 0.0
}

impl JointSpec {
    pub fn new(axis: Axis) -> Self {
        JointSpec { axis, k: 0.0, c: 0.0, q_eq: 0.0, q0: 0.0, v0: 0.0, actuated: false, sense_q: true, sense_v: false,
                    friction: 0.0, limited: false, range: [0.0, 0.0], force_limit: None, track: 0.0 }
    }
    /// The end stops in use (lo < hi), in the joint's units [deg or m].
    pub fn stops(&self) -> Option<(f64, f64)> {
        (self.limited && self.range[0] < self.range[1]).then_some((self.range[0], self.range[1]))
    }
}

/// How the Builder integrates the multibody mechanics (F143).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Integrator {
    /// MuJoCo implicitfast: first order, robust with stiff springs and dampers
    #[default]
    #[serde(rename = "implicitfast")]
    ImplicitFast,
    /// MuJoCo RK4: fourth order, about 4× the cost
    #[serde(rename = "RK4")]
    Rk4,
}

impl Integrator {
    pub const ALL: [Integrator; 2] = [Integrator::ImplicitFast, Integrator::Rk4];
    /// MJCF `integrator` attribute
    pub fn mjcf(self) -> &'static str {
        match self { Integrator::ImplicitFast => "implicitfast", Integrator::Rk4 => "RK4" }
    }
    /// for the status line and the Guide
    pub fn label(self) -> &'static str {
        match self {
            Integrator::ImplicitFast => "implicitfast (first order)",
            Integrator::Rk4 => "RK4 (fourth order)",
        }
    }
    pub fn is_default(&self) -> bool {
        *self == Integrator::ImplicitFast
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type")]
pub enum BKind {
    // --- multibody ---
    World,
    /// rigid offset: F = B translated by `t` [m], then rotated by `angle` [deg] about `axis`
    Transform { t: [f64; 3], axis: Axis, angle: f64 },
    Solid { shape: Shape, size: [f64; 3], mass: f64, inertia: Inertia, color: [f32; 3] },
    Revolute(JointSpec),
    Prismatic(JointSpec),
    /// ball joint with viscous damping [N m s/rad]
    Spherical { c: f64 },
    /// free-floating follower (must hang off the World frame)
    Free,
    /// linear spring-damper between the origins of frames B and F; `l0 <= 0`: rest length = initial distance
    SpringDamper { k: f64, c: f64, l0: f64 },
    /// force from the input signal, applied at the frame along a World direction, or (`body`) along
    /// an axis of the frame itself, so it turns with the body (a rotor's thrust)
    Force {
        dir: Axis,
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        body: bool,
        /// a torque [N·m] about `dir` instead of a force (a rotor's drag torque)
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        torque: bool,
    },
    /// position of the frame in World coordinates (outputs x, y, z); with `rotation` also its
    /// orientation as roll, pitch, yaw (ZYX Euler angles, from MuJoCo's framequat)
    Sensor {
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        rotation: bool,
    },
    // --- signals ---
    Constant { v: f64 },
    Step { t0: f64, y0: f64, y1: f64 },
    Sine { amp: f64, freq: f64, phase: f64, bias: f64 },
    Ramp { t0: f64, slope: f64 },
    /// Signal Generator (as Simulink's): a periodic `wave` of amplitude `amp` and frequency `freq` [Hz]
    /// about `bias` (see [`Wave::value`])
    SigGen {
        #[serde(default)]
        wave: Wave,
        amp: f64,
        freq: f64,
        #[serde(default, skip_serializing_if = "is_zero")]
        bias: f64,
    },
    Gain { k: f64 },
    /// one input per sign character ('+' or '-')
    Sum { signs: String },
    /// parallel PID with derivative filter coefficient `n` (0 = pure derivative); output limited to
    /// [lo, hi] when lo < hi (with anti-windup)
    Pid { kp: f64, ki: f64, kd: f64, n: f64, lo: f64, hi: f64 },
    Integrator { x0: f64 },
    /// num(s) / den(s), coefficients in descending powers of s
    TransferFcn { num: Vec<f64>, den: Vec<f64> },
    Saturation { lo: f64, hi: f64 },
    /// on-off control with hysteresis (Simulink Relay): the output switches to `y_on` when the input
    /// reaches `on` and back to `y_off` when it falls to `off`; it starts off
    Relay { on: f64, off: f64, y_on: f64, y_off: f64 },
    /// lead-lag compensator k·(s/z + 1)/(s/p + 1): lead when z < p (phase advance), lag when z > p
    LeadLag { k: f64, z: f64, p: f64 },
    /// full state feedback u = nbar·r − (k1·x1 + … + kn·xn): inputs r, x1 … xn (e.g. LQR gains)
    StateFeedback { k: Vec<f64>, nbar: f64 },
    /// model predictive control of a SISO plant (see [`MpcSpec`]): inputs ref and mo (measured output)
    Mpc(MpcSpec),
    /// model predictive control from the measured state, optionally tube-based (see [`StateMpcSpec`]):
    /// inputs ref and x1 … xn
    StateMpc(StateMpcSpec),
    /// N2: a custom controller written in Julia (as Simulink's MATLAB Function block): `n_in` inputs
    /// u1 … un, `n_out` outputs y1 … ym. Its code is the file [`julia_fcn_file`] next to the model's
    /// Julia controller; it runs in Julia (▶ Run runs such a model in Julia Editor).
    JuliaFcn { n_in: u8, n_out: u8 },
    Scope { n: u8 },
    /// Display (as Simulink's): shows its input's latest value on the block, `digits` significant digits
    Display {
        #[serde(default = "display_digits")]
        digits: u8,
    },
    /// To File (as Simulink's, but CSV): after each run, writes its input to `file` (columns t and the
    /// signal); a relative name is in the model's folder (or the models folder for an unsaved model)
    ToFile { file: String },
    /// To Workspace (as Simulink's): after each run, its input is in Julia Editor's workspace as
    /// `var.time` and `var.data` (see [`workspace_script`])
    ToWorkspace { var: String },
    /// Stop Simulation (as Simulink's, with a limit): ends the run when |u| > `limit` (0: any non-zero
    /// input). On an Arduino run every output is switched off
    StopSim {
        #[serde(default, skip_serializing_if = "is_zero")]
        limit: f64,
    },
    // --- electrical (Dyad gaps 1–2; see [`crate::circuit`]): terminals p, n wired acausally ---
    /// resistance r [Ω]
    Resistor { r: f64 },
    /// capacitance c [F], initial voltage v0 [V]
    Capacitor { c: f64, v0: f64 },
    /// inductance l [H], initial current i0 [A]
    Inductor { l: f64, i0: f64 },
    /// Voltage Source: v(p) − v(n) = the input signal v [V] (as Simscape's Controlled Voltage Source),
    /// or the constant `value` when `input` is off (DC Voltage Source)
    VoltageSource {
        #[serde(default = "yes", skip_serializing_if = "is_yes")]
        input: bool,
        #[serde(default, skip_serializing_if = "is_zero")]
        value: f64,
    },
    /// Current Source: the current from p through the source to n = the input signal i [A], or the
    /// constant `value` when `input` is off
    CurrentSource {
        #[serde(default = "yes", skip_serializing_if = "is_yes")]
        input: bool,
        #[serde(default, skip_serializing_if = "is_zero")]
        value: f64,
    },
    /// Electrical Reference (ground, 0 V): one terminal
    ElecRef,
    /// output v = v(p) − v(n) [V]; draws no current
    VoltageSensor,
    /// output i = the current from p through the sensor to n [A]; in series, no voltage across it
    CurrentSensor,
    /// Rotational Electromechanical Converter (a DC motor's armature-to-shaft coupling): back-EMF
    /// v(p) − v(n) = k·w (input w [rad/s], wired from a joint's speed), torque t = k·i (output [N·m],
    /// wired to the joint's torque input)
    EmConverter { k: f64 },
    // --- Arduino Connected IO (see [`crate::arduino`]): the board's pins, read and written over USB while ▶ Run runs ---
    /// Analog Input: analogRead of pin A`pin`, 0 … 1023 (10 bits of 0 … 5 V on an Uno), as Simulink's Arduino block
    ArduinoAnalogIn { pin: u8 },
    /// Digital Input: digitalRead of pin `pin`, 0 or 1
    ArduinoDigitalIn { pin: u8 },
    /// Digital Output: pin `pin` HIGH when the input is ≥ 0.5, else LOW
    ArduinoDigitalOut { pin: u8 },
    /// PWM: analogWrite of pin `pin`, duty 0 … 255 (the input rounded and limited)
    ArduinoPwm { pin: u8 },
    /// Encoder: the counts of a quadrature encoder on pins `pin_a` (an interrupt pin) and `pin_b`
    ArduinoEncoder { pin_a: u8, pin_b: u8 },
    /// Motor Driver: a DC motor on an H-bridge with two PWM inputs (DRV8833, as on the MinSeg): the input
    /// is the motor voltage [V], limited to ± the `supply` voltage; positive drives pin A high
    ArduinoMotor { pin_a: u8, pin_b: u8, supply: f64 },
    /// IMU: one axis of a motion sensor (MPU6050) on SDA and SCL, in m/s² or rad/s
    ArduinoImu { signal: crate::arduino::ImuSignal },
    // --- subsystems ---
    /// a group of blocks shown as one block; its ports are the Inport, Outport and Connection Port
    /// blocks inside it (top to bottom). Simulation expands it in place ([`Diagram::flatten`]).
    Subsystem {
        inner: Diagram,
        /// a Simulink-style mask: its own icon and parameter dialog (see [`Mask`])
        #[serde(default, skip_serializing_if = "Option::is_none")]
        mask: Option<Mask>,
    },
    /// a signal entering the subsystem: an input port on the subsystem block, output y inside
    Inport,
    /// a signal leaving the subsystem: input u inside, an output port on the subsystem block
    Outport,
    /// a physical (frame) connection through the subsystem boundary: frame F inside, a frame port on
    /// the subsystem block (on its left, or on its right when `right`)
    ConnPort {
        #[serde(default)]
        right: bool,
        /// an electrical terminal instead of a frame
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        elec: bool,
    },
}

/// Model predictive control. Every `ts` seconds the block predicts the plant output over `np`
/// samples with its internal model num(s)/den(s) (discretised with a zero-order hold), and chooses
/// the next `nc` moves that minimise
///   Σ q·(ref − ŷ)²  +  Σ r·Δu²,   lo ≤ u ≤ hi (when lo < hi),
/// a box-constrained QP. The first move is applied and held until the next sample (receding
/// horizon). The model's output error at the current sample is taken as a constant output
/// disturbance over the horizon. That removes steady-state error only for a stable model without a
/// pole at 0: an integrating model keeps one under a constant disturbance at the plant's input, and
/// an unstable one runs away (the model runs open loop; `signal_graph` warns).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MpcSpec {
    /// the controller's model of the plant: numerator and denominator in descending powers of s
    pub num: Vec<f64>,
    pub den: Vec<f64>,
    /// sample time [s]
    pub ts: f64,
    /// prediction horizon and control horizon [samples]
    pub np: u32,
    pub nc: u32,
    /// weights on the tracking error and on the input moves
    pub q: f64,
    pub r: f64,
    /// input limits (none when lo >= hi)
    pub lo: f64,
    pub hi: f64,
}

/// State-space model predictive control. Every `ts` seconds the block predicts the state over `np`
/// samples with its model x' = A x + B u (discretised with a zero-order hold) and chooses the next `nc`
/// moves (the last held) that minimise
///   Σ (x − x_ref)ᵀ Q (x − x_ref)  +  x_Nᵀ P x_N  +  Σ r·u²  +  Σ rd·Δu²,   lo ≤ u ≤ hi,
/// with x_ref = (ref, 0, …, 0): the first state is taken to the reference, the others to 0, and the
/// terminal weight P from the discrete Riccati equation (as dlqr). The first move is applied.
///
/// Tube MPC (`tube`, as Mayne et al. 2005): the plan is made for the model's own nominal state z,
/// which follows the model exactly (z⁺ = Ad z + Bd v), with the limits tightened by `margin`; the
/// block applies u = v − K (x − z), the ancillary feedback K = dlqr(Ad, Bd, Q, rho·r) keeping the real
/// state in a tube around z whatever the disturbance or the model error.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StateMpcSpec {
    /// the controller's model: A (n×n, row by row) and B (n)
    pub a: Vec<f64>,
    pub b: Vec<f64>,
    /// sample time [s], prediction and control horizons [samples]
    pub ts: f64,
    pub np: u32,
    pub nc: u32,
    /// state weights (the diagonal of Q), input weight r, move weight rd
    pub q: Vec<f64>,
    pub r: f64,
    pub rd: f64,
    /// input limits (none when lo >= hi)
    pub lo: f64,
    pub hi: f64,
    /// tube MPC: on, the tightening of the limits for the plan, the ancillary weight factor
    pub tube: bool,
    pub margin: f64,
    pub rho: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BType {
    World, Transform, Solid, Revolute, Prismatic, Spherical, Free, SpringDamper, Force, Sensor,
    Constant, Step, Sine, Ramp, SigGen, Gain, Sum, Pid, Integrator, TransferFcn, Saturation, Scope,
    Relay, LeadLag, StateFeedback, Mpc, StateMpc, JuliaFcn, Display, ToFile, ToWorkspace, StopSim,
    Resistor, Capacitor, Inductor, VoltageSource, CurrentSource, ElecRef, VoltageSensor, CurrentSensor, EmConverter,
    AnalogIn, DigitalIn, DigitalOut, Pwm, Encoder, MotorDriver, Imu,
    Subsystem, Inport, Outport, ConnPort,
}

/// Library groups, in the order the library browser shows them.
pub const LIBRARY: &[(&str, &[BType])] = &[
    ("Frames & Transforms", &[BType::World, BType::Transform]),
    ("Body Elements", &[BType::Solid]),
    ("Joints", &[BType::Revolute, BType::Prismatic, BType::Spherical, BType::Free]),
    ("Forces & Sensors", &[BType::SpringDamper, BType::Force, BType::Sensor]),
    ("Sources", &[BType::Constant, BType::Step, BType::Sine, BType::Ramp, BType::SigGen]),
    ("Math", &[BType::Sum, BType::Gain, BType::Integrator, BType::TransferFcn, BType::Saturation]),
    ("Controllers", &[BType::Pid, BType::LeadLag, BType::StateFeedback, BType::Mpc, BType::StateMpc, BType::Relay, BType::JuliaFcn]),
    ("Sinks", &[BType::Scope, BType::Display, BType::ToFile, BType::ToWorkspace, BType::StopSim]),
    ("Electrical Elements", &[BType::Resistor, BType::Capacitor, BType::Inductor, BType::ElecRef]),
    ("Electrical Sources", &[BType::VoltageSource, BType::CurrentSource]),
    ("Electrical Sensors", &[BType::VoltageSensor, BType::CurrentSensor]),
    ("Electromechanical", &[BType::EmConverter]),
    ("Arduino I/O", &[BType::AnalogIn, BType::DigitalIn, BType::Encoder, BType::Imu, BType::DigitalOut, BType::Pwm, BType::MotorDriver]),
    ("Subsystems", &[BType::Subsystem, BType::Inport, BType::Outport, BType::ConnPort]),
];

/// N6: the two block libraries, as Simscape Multibody and Simulink are two: name, tooltip, the
/// [`LIBRARY`] groups each holds. Subsystems belong to both.
// Control first (2026-12-12, user): KinetusLab is now more about control than about MuJoCo
pub const LIBRARIES: &[(&str, &str, &[&str])] = &[
    ("Control", "Signal blocks: sources, math, controllers and Scopes (as Simulink). They connect by signals \
      (triangles); Force and Sensor link them to the MuJoCo blocks.",
     &["Sources", "Math", "Controllers", "Sinks"]),
    ("MuJoCo", "Physical blocks simulated by MuJoCo: frames, bodies, joints, springs, forces and sensors \
      (as Simscape Multibody). They connect by frames (blue squares).",
     &["Frames & Transforms", "Body Elements", "Joints", "Forces & Sensors"]),
    ("Electrical", "Circuits (as Simscape Electrical): resistors, capacitors, inductors, sources and sensors. Their terminals \
      (orange circles) join into nodes, without a direction. A signal sets a source; a sensor gives a signal; the \
      Electromechanical Converter couples a circuit to a joint (a DC motor).",
     &["Electrical Elements", "Electrical Sources", "Electrical Sensors", "Electromechanical"]),
    ("Arduino", "A real Arduino board's pins (as Simulink's Arduino support package, Connected IO): the model runs on the PC \
      and reads and writes the pins over USB while ▶ Run runs, in real time. Upload the KinetusLab IO sketch once \
      (Help ▸ Arduino sketch) and choose the port in Model settings.",
     &["Arduino I/O"]),
    ("Subsystems", "Group blocks of either library into a subsystem, with its ports", &["Subsystems"]),
];

/// The blocks that link the two libraries: a signal into a MuJoCo force, a MuJoCo measurement out as a signal.
pub const BRIDGES: &[BType] = &[BType::Force, BType::Sensor];

impl BType {
    pub fn label(self) -> &'static str {
        match self {
            BType::World => "World Frame",
            BType::Transform => "Rigid Transform",
            BType::Solid => "Solid",
            BType::Revolute => "Revolute Joint",
            BType::Prismatic => "Prismatic Joint",
            BType::Spherical => "Spherical Joint",
            BType::Free => "6-DOF Joint",
            BType::SpringDamper => "Spring-Damper",
            BType::Force => "External Force",
            BType::Sensor => "Transform Sensor",
            BType::Constant => "Constant",
            BType::Step => "Step",
            BType::Sine => "Sine Wave",
            BType::Ramp => "Ramp",
            BType::SigGen => "Signal Generator",
            BType::Gain => "Gain",
            BType::Sum => "Sum",
            BType::Pid => "PID Controller",
            BType::Integrator => "Integrator",
            BType::TransferFcn => "Transfer Fcn",
            BType::Saturation => "Saturation",
            BType::Relay => "Relay (on-off)",
            BType::LeadLag => "Lead-Lag",
            BType::StateFeedback => "State Feedback",
            BType::Mpc => "MPC Controller",
            BType::StateMpc => "State MPC (tube)",
            BType::JuliaFcn => "Julia Function",
            BType::Scope => "Scope",
            BType::Display => "Display",
            BType::ToFile => "To File",
            BType::ToWorkspace => "To Workspace",
            BType::StopSim => "Stop Simulation",
            BType::Resistor => "Resistor",
            BType::Capacitor => "Capacitor",
            BType::Inductor => "Inductor",
            BType::VoltageSource => "Voltage Source",
            BType::CurrentSource => "Current Source",
            BType::ElecRef => "Electrical Reference",
            BType::VoltageSensor => "Voltage Sensor",
            BType::CurrentSensor => "Current Sensor",
            BType::EmConverter => "Electromechanical Converter",
            BType::AnalogIn => "Analog Input",
            BType::DigitalIn => "Digital Input",
            BType::DigitalOut => "Digital Output",
            BType::Pwm => "PWM",
            BType::Encoder => "Encoder",
            BType::MotorDriver => "Motor Driver",
            BType::Imu => "IMU (MPU6050)",
            BType::Subsystem => "Subsystem",
            BType::Inport => "Inport",
            BType::Outport => "Outport",
            BType::ConnPort => "Connection Port",
        }
    }
    pub fn prefix(self) -> &'static str {
        match self {
            BType::World => "World",
            BType::Transform => "Transform",
            BType::Solid => "Solid",
            BType::Revolute => "Revolute",
            BType::Prismatic => "Prismatic",
            BType::Spherical => "Spherical",
            BType::Free => "Free",
            BType::SpringDamper => "Spring",
            BType::Force => "Force",
            BType::Sensor => "Sensor",
            BType::Constant => "Constant",
            BType::Step => "Step",
            BType::Sine => "Sine",
            BType::Ramp => "Ramp",
            BType::SigGen => "SigGen",
            BType::Gain => "Gain",
            BType::Sum => "Sum",
            BType::Pid => "PID",
            BType::Integrator => "Integrator",
            BType::TransferFcn => "TF",
            BType::Saturation => "Sat",
            BType::Relay => "Relay",
            BType::LeadLag => "LeadLag",
            BType::StateFeedback => "StateFB",
            BType::JuliaFcn => "JuliaFcn",
            BType::Mpc => "MPC",
            BType::StateMpc => "StateMPC",
            BType::Scope => "Scope",
            BType::Display => "Display",
            BType::ToFile => "ToFile",
            BType::ToWorkspace => "ToWorkspace",
            BType::StopSim => "Stop",
            BType::Resistor => "R",
            BType::Capacitor => "C",
            BType::Inductor => "L",
            BType::VoltageSource => "V",
            BType::CurrentSource => "I",
            BType::ElecRef => "Gnd",
            BType::VoltageSensor => "Voltmeter",
            BType::CurrentSensor => "Ammeter",
            BType::EmConverter => "Motor",
            BType::AnalogIn => "AnalogIn",
            BType::DigitalIn => "DigitalIn",
            BType::DigitalOut => "DigitalOut",
            BType::Pwm => "PWM",
            BType::Encoder => "Encoder",
            BType::MotorDriver => "MotorDriver",
            BType::Imu => "IMU",
            BType::Subsystem => "Subsystem",
            BType::Inport => "In",
            BType::Outport => "Out",
            BType::ConnPort => "Conn",
        }
    }
    pub fn tip(self) -> &'static str {
        match self {
            BType::World => "The fixed inertial frame. Every mechanism hangs off it. Several World Frames are the same frame. Gravity is set in the model settings.",
            BType::Transform => "A rigid offset between frames B and F: a translation, then a rotation about an axis.",
            BType::Solid => "A rigid body (box, cylinder, sphere or capsule) with mass, attached at its centre frame R.",
            BType::Revolute => "One rotational degree of freedom about an axis of the base frame B. Optional spring and damper, torque input, angle and rate outputs.",
            BType::Prismatic => "One translational degree of freedom along an axis of the base frame B. Optional spring and damper, force input, position and velocity outputs.",
            BType::Spherical => "Three rotational degrees of freedom (ball joint) with viscous damping.",
            BType::Free => "Six degrees of freedom: the follower flies freely (connect B to the World frame).",
            BType::SpringDamper => "A linear spring and damper between the origins of frames B and F: a 3-D point-to-point element \
                                    that pulls along the line between them, whatever their joints (not along a joint axis).",
            BType::Force => "A force (or, ticked, a torque) from the input signal f, applied at the frame along a World direction (or, ticked, along the frame's own axis: it turns with the body, as a rotor's thrust).",
            BType::Sensor => "Outputs the position x, y, z of the frame in World coordinates [m] and, ticked, its orientation as roll, pitch, yaw [rad].",
            BType::Constant => "A constant signal.",
            BType::Step => "Steps from an initial to a final value at the step time.",
            BType::Sine => "amp·sin(2π f t + phase) + bias.",
            BType::Ramp => "Rises with a constant slope from the start time.",
            BType::SigGen => "A sine, square, sawtooth or triangle wave: amp·wave(f t) + bias.",
            BType::Gain => "Multiplies the input by k.",
            BType::Sum => "Adds and subtracts its inputs (one input per sign, e.g. +-).",
            BType::Pid => "u = Kp·e + Ki∫e + Kd·de/dt (D on the error, as Simulink; filtered), with optional output limits. A step in the reference gives a spike in u. KinetusLab.jl's PID uses D on y (no spike).",
            BType::Integrator => "Integrates the input: y = x0 + ∫u dt.",
            BType::TransferFcn => "A linear transfer function num(s)/den(s).",
            BType::Saturation => "Limits the signal to [lower, upper].",
            BType::Relay => "On-off control with hysteresis: switches to the on value when the input reaches the switch-on point, back to the off value when it falls to the switch-off point.",
            BType::LeadLag => "Lead-lag compensator k·(s/z + 1)/(s/p + 1): phase lead when z < p, lag when z > p.",
            BType::JuliaFcn => "A controller you write in Julia (as Simulink's MATLAB Function block): y = f(t, u, s) with the inputs u1 … un and the outputs y1 … ym. Its parameters open the code in Julia Editor, from a template with these ports. A model with this block runs in Julia Editor.",
            BType::StateFeedback => "Full state feedback u = N·r − (k1·x1 + … + kn·xn). Wire each state (positions, velocities) to an x input; its Design K (LQR) button computes LQR gains from the model.",
            BType::Mpc => "Model predictive control: every sample it predicts the output with its model G(s) over the prediction horizon and solves a constrained QP for the moves that best track ref; the first move is applied. Its Model from linearisation button fills G(s) from the plant.",
            BType::StateMpc => "Model predictive control from the measured state x1 … xn with a model x' = A x + B u: every sample it \
                                plans the input over the horizon (first state to ref, the others to 0, within the input limits) and applies \
                                the first move. Tube MPC: it plans for the model's own nominal state and adds the feedback −K(x − z), which \
                                keeps the real state in a tube around the plan despite disturbances and model errors.",
            BType::Scope => "Plots its inputs after ▶ Run.",
            BType::Display => "Shows its input's value on the block: the last value of a run, and live while a model runs on an Arduino.",
            BType::ToFile => "Writes its input to a CSV file (columns t and the signal) after each run, as Simulink's To File (which writes a MAT-file).",
            BType::StopSim => "Ends the run when the size of its input is above a limit, as Simulink's Stop Simulation; on an Arduino run every output is switched off.",
            BType::ToWorkspace => "Puts its input into Julia Editor's workspace after each run, as Simulink's To Workspace: var.time and var.data.",
            BType::Resistor => "An ideal resistor: v = R·i (v = v(p) − v(n), i from p through it to n).",
            BType::Capacitor => "An ideal capacitor: i = C·dv/dt, starting at its initial voltage.",
            BType::Inductor => "An ideal inductor: v = L·di/dt, starting at its initial current.",
            BType::VoltageSource => "Ideal voltage source: v(p) − v(n) = v [V], from its input or a constant.",
            BType::CurrentSource => "Ideal current source: i [A] from p through it to n, from its input or a constant.",
            BType::ElecRef => "Ground, 0 V. Every circuit needs one.",
            BType::VoltageSensor => "Measures v = v(p) − v(n) [V] as a signal (for a Scope or a controller). It draws no current.",
            BType::CurrentSensor => "Measures the current from p through it to n [A] as a signal. Put it in series; it has no voltage across it.",
            BType::EmConverter => "Couples a circuit to a joint, as a DC motor's armature: back-EMF v(p) − v(n) = K·w and torque t = K·i. \
                                   Wire the joint's speed w (Revolute: tick rate w) to w and t to the joint's torque input (tick Actuation).",
            BType::AnalogIn => "Arduino: reads an analog pin (A0 … A5) every sample time, 0 … 1023 for 0 … 5 V (as Simulink's Arduino Analog Input).",
            BType::DigitalIn => "Arduino: reads a digital pin every sample time, 0 or 1 (as Simulink's Arduino Digital Input).",
            BType::DigitalOut => "Arduino: sets a digital pin HIGH when its input is ≥ 0.5, else LOW (as Simulink's Arduino Digital Output).",
            BType::Pwm => "Arduino: PWM on a ~ pin, duty 0 … 255 from its input (rounded and limited; as Simulink's Arduino PWM). \
                           Drive a motor through a driver board, never straight from the pin.",
            BType::Encoder => "Arduino: counts a quadrature encoder on two pins (channel A on an interrupt pin), 4 counts per line (as Simulink's Arduino Encoder).",
            BType::MotorDriver => "Arduino: drives a DC motor both ways through an H-bridge with two inputs (DRV8833, as on the MinSeg). The input is the motor voltage [V].",
            BType::Imu => "Arduino: one axis of an MPU6050 motion sensor (on SDA and SCL): acceleration [m/s²] or angular rate [rad/s].",
            BType::Subsystem => "A group of blocks shown as one block. Double-click it to open it in a tab; its Inport, Outport and Connection Port blocks are its ports. Make one from a selection with ⧉ Group (Ctrl+G).",
            BType::Inport => "Inside a subsystem: a signal coming in. It appears as an input port on the subsystem block.",
            BType::Outport => "Inside a subsystem: a signal going out. It appears as an output port on the subsystem block.",
            BType::ConnPort => "Inside a subsystem: a physical connection (a frame or an electrical terminal) through its boundary. It appears as a port on the subsystem block.",
        }
    }
    pub fn is_physical(self) -> bool {
        matches!(self, BType::World | BType::Transform | BType::Solid | BType::Revolute | BType::Prismatic
            | BType::Spherical | BType::Free | BType::SpringDamper | BType::Force | BType::Sensor | BType::ConnPort)
    }
    /// A sink: it takes signals and gives none (Scope, Display, To File, To Workspace, Stop Simulation). Sinks are not
    /// part of the controller: the analyses and the Julia export leave them out.
    pub fn is_sink(self) -> bool {
        matches!(self, BType::Scope | BType::Display | BType::ToFile | BType::ToWorkspace | BType::StopSim)
    }
    /// A block of the Arduino library: it reads or writes a real board's pin.
    pub fn is_arduino(self) -> bool {
        matches!(self, BType::AnalogIn | BType::DigitalIn | BType::DigitalOut | BType::Pwm | BType::Encoder
            | BType::MotorDriver | BType::Imu)
    }
    /// A block of the Electrical library (its terminals join into circuit nodes).
    pub fn is_electrical(self) -> bool {
        matches!(self, BType::Resistor | BType::Capacitor | BType::Inductor | BType::VoltageSource | BType::CurrentSource
            | BType::ElecRef | BType::VoltageSensor | BType::CurrentSensor | BType::EmConverter)
    }
    /// A new block of this type with typical values.
    pub fn default_kind(self) -> BKind {
        match self {
            BType::World => BKind::World,
            BType::Transform => BKind::Transform { t: [0.0, 0.0, -0.5], axis: Axis::Z, angle: 0.0 },
            BType::Solid => BKind::Solid { shape: Shape::Box, size: [0.1, 0.1, 0.1], mass: 1.0, inertia: Inertia::FromShape,
                                           color: [0.16, 0.44, 0.84] },
            BType::Revolute => BKind::Revolute(JointSpec::new(Axis::Y)),
            BType::Prismatic => BKind::Prismatic(JointSpec::new(Axis::X)),
            BType::Spherical => BKind::Spherical { c: 0.0 },
            BType::Free => BKind::Free,
            BType::SpringDamper => BKind::SpringDamper { k: 50.0, c: 1.0, l0: 0.0 },
            BType::Force => BKind::Force { dir: Axis::X, body: false, torque: false },
            BType::Sensor => BKind::Sensor { rotation: false },
            BType::Constant => BKind::Constant { v: 1.0 },
            BType::Step => BKind::Step { t0: 1.0, y0: 0.0, y1: 1.0 },
            BType::Sine => BKind::Sine { amp: 1.0, freq: 0.5, phase: 0.0, bias: 0.0 },
            BType::Ramp => BKind::Ramp { t0: 0.0, slope: 1.0 },
            BType::SigGen => BKind::SigGen { wave: Wave::Square, amp: 1.0, freq: 0.5, bias: 0.0 },
            BType::Gain => BKind::Gain { k: 1.0 },
            BType::Sum => BKind::Sum { signs: "+-".into() },
            BType::Pid => BKind::Pid { kp: 1.0, ki: 0.0, kd: 0.0, n: 100.0, lo: 0.0, hi: 0.0 },
            BType::Integrator => BKind::Integrator { x0: 0.0 },
            BType::TransferFcn => BKind::TransferFcn { num: vec![1.0], den: vec![1.0, 1.0] },
            BType::Saturation => BKind::Saturation { lo: -1.0, hi: 1.0 },
            BType::Relay => BKind::Relay { on: 0.01, off: -0.01, y_on: 1.0, y_off: -1.0 },
            BType::JuliaFcn => BKind::JuliaFcn { n_in: 1, n_out: 1 },
            BType::LeadLag => BKind::LeadLag { k: 1.0, z: 1.0, p: 10.0 },
            BType::StateFeedback => BKind::StateFeedback { k: vec![1.0, 1.0], nbar: 1.0 },
            BType::Mpc => BKind::Mpc(MpcSpec { num: vec![1.0], den: vec![1.0, 1.0], ts: 0.05, np: 20, nc: 3, q: 1.0, r: 0.01, lo: -1.0, hi: 1.0 }),
            // a mass: x = [position, speed], force u
            BType::StateMpc => BKind::StateMpc(StateMpcSpec { a: vec![0.0, 1.0, 0.0, 0.0], b: vec![0.0, 1.0], ts: 0.05, np: 30, nc: 5,
                                                            q: vec![10.0, 1.0], r: 0.1, rd: 0.0, lo: -1.0, hi: 1.0,
                                                            tube: false, margin: 0.2, rho: 0.1 }),
            BType::Scope => BKind::Scope { n: 1 },
            BType::Display => BKind::Display { digits: 4 },
            BType::ToFile => BKind::ToFile { file: "untitled.csv".into() },
            BType::ToWorkspace => BKind::ToWorkspace { var: "simout".into() },
            BType::StopSim => BKind::StopSim { limit: 0.0 },
            BType::Resistor => BKind::Resistor { r: 1000.0 },
            BType::Capacitor => BKind::Capacitor { c: 1e-3, v0: 0.0 },
            BType::Inductor => BKind::Inductor { l: 0.01, i0: 0.0 },
            BType::VoltageSource => BKind::VoltageSource { input: true, value: 0.0 },
            BType::CurrentSource => BKind::CurrentSource { input: true, value: 0.0 },
            BType::ElecRef => BKind::ElecRef,
            BType::VoltageSensor => BKind::VoltageSensor,
            BType::CurrentSensor => BKind::CurrentSensor,
            BType::EmConverter => BKind::EmConverter { k: 0.05 },
            BType::AnalogIn => BKind::ArduinoAnalogIn { pin: 0 },
            BType::DigitalIn => BKind::ArduinoDigitalIn { pin: 2 },
            BType::DigitalOut => BKind::ArduinoDigitalOut { pin: 13 },
            BType::Pwm => BKind::ArduinoPwm { pin: 9 },
            BType::Encoder => BKind::ArduinoEncoder { pin_a: 2, pin_b: 3 },
            BType::MotorDriver => BKind::ArduinoMotor { pin_a: 5, pin_b: 6, supply: 5.0 },
            BType::Imu => BKind::ArduinoImu { signal: Default::default() },
            BType::Subsystem => {
                // like Simulink's: In1 → Out1
                let mut inner = Diagram::default();
                let i = inner.add_named("In1", BKind::Inport, [40.0, 80.0]);
                let o = inner.add_named("Out1", BKind::Outport, [300.0, 80.0]);
                inner.wires.push(Wire::new(PortRef::new(i, "y"), PortRef::new(o, "u")));
                BKind::Subsystem { inner, mask: None }
            }
            BType::Inport => BKind::Inport,
            BType::Outport => BKind::Outport,
            BType::ConnPort => BKind::ConnPort { right: false, elec: false },
        }
    }
}

impl BKind {
    pub fn btype(&self) -> BType {
        match self {
            BKind::World => BType::World,
            BKind::Transform { .. } => BType::Transform,
            BKind::Solid { .. } => BType::Solid,
            BKind::Revolute(_) => BType::Revolute,
            BKind::Prismatic(_) => BType::Prismatic,
            BKind::Spherical { .. } => BType::Spherical,
            BKind::Free => BType::Free,
            BKind::SpringDamper { .. } => BType::SpringDamper,
            BKind::Force { .. } => BType::Force,
            BKind::Sensor { .. } => BType::Sensor,
            BKind::Constant { .. } => BType::Constant,
            BKind::Step { .. } => BType::Step,
            BKind::Sine { .. } => BType::Sine,
            BKind::Ramp { .. } => BType::Ramp,
            BKind::SigGen { .. } => BType::SigGen,
            BKind::Gain { .. } => BType::Gain,
            BKind::Sum { .. } => BType::Sum,
            BKind::Pid { .. } => BType::Pid,
            BKind::Integrator { .. } => BType::Integrator,
            BKind::TransferFcn { .. } => BType::TransferFcn,
            BKind::Saturation { .. } => BType::Saturation,
            BKind::Relay { .. } => BType::Relay,
            BKind::JuliaFcn { .. } => BType::JuliaFcn,
            BKind::LeadLag { .. } => BType::LeadLag,
            BKind::StateFeedback { .. } => BType::StateFeedback,
            BKind::Mpc(_) => BType::Mpc,
            BKind::StateMpc(_) => BType::StateMpc,
            BKind::Scope { .. } => BType::Scope,
            BKind::Display { .. } => BType::Display,
            BKind::ToFile { .. } => BType::ToFile,
            BKind::ToWorkspace { .. } => BType::ToWorkspace,
            BKind::StopSim { .. } => BType::StopSim,
            BKind::Resistor { .. } => BType::Resistor,
            BKind::Capacitor { .. } => BType::Capacitor,
            BKind::Inductor { .. } => BType::Inductor,
            BKind::VoltageSource { .. } => BType::VoltageSource,
            BKind::CurrentSource { .. } => BType::CurrentSource,
            BKind::ElecRef => BType::ElecRef,
            BKind::VoltageSensor => BType::VoltageSensor,
            BKind::CurrentSensor => BType::CurrentSensor,
            BKind::EmConverter { .. } => BType::EmConverter,
            BKind::ArduinoAnalogIn { .. } => BType::AnalogIn,
            BKind::ArduinoDigitalIn { .. } => BType::DigitalIn,
            BKind::ArduinoDigitalOut { .. } => BType::DigitalOut,
            BKind::ArduinoPwm { .. } => BType::Pwm,
            BKind::ArduinoEncoder { .. } => BType::Encoder,
            BKind::ArduinoMotor { .. } => BType::MotorDriver,
            BKind::ArduinoImu { .. } => BType::Imu,
            BKind::Subsystem { .. } => BType::Subsystem,
            BKind::Inport => BType::Inport,
            BKind::Outport => BType::Outport,
            BKind::ConnPort { .. } => BType::ConnPort,
        }
    }

    /// An Inport, Outport or Connection Port (a subsystem's port, seen from inside).
    pub fn is_port(&self) -> bool {
        matches!(self, BKind::Inport | BKind::Outport | BKind::ConnPort { .. })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PortKind {
    Frame,
    In,
    Out,
    /// an electrical terminal: wires join terminals into a node, without a direction
    Elec,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Port {
    pub name: String,
    pub kind: PortKind,
    /// drawn on the right edge of the block (otherwise the left)
    pub right: bool,
    /// unit of a signal port ("" for frames)
    pub unit: &'static str,
}

fn port(name: &str, kind: PortKind, right: bool, unit: &'static str) -> Port {
    Port { name: name.into(), kind, right, unit }
}

impl BKind {
    /// The block's ports, in drawing order (top to bottom on each side).
    pub fn ports(&self) -> Vec<Port> {
        use PortKind::*;
        let mut v = vec![];
        match self {
            BKind::World => v.push(port("F", Frame, true, "")),
            BKind::Transform { .. } | BKind::Spherical { .. } | BKind::Free | BKind::SpringDamper { .. } => {
                v.push(port("B", Frame, false, ""));
                v.push(port("F", Frame, true, ""));
            }
            BKind::Solid { .. } => v.push(port("R", Frame, false, "")),
            BKind::Revolute(j) | BKind::Prismatic(j) => {
                let rev = matches!(self, BKind::Revolute(_));
                v.push(port("B", Frame, false, ""));
                if j.actuated {
                    v.push(if rev { port("t", In, false, "N·m") } else { port("f", In, false, "N") });
                }
                v.push(port("F", Frame, true, ""));
                if j.sense_q {
                    v.push(if rev { port("q", Out, true, "rad") } else { port("p", Out, true, "m") });
                }
                if j.sense_v {
                    v.push(if rev { port("w", Out, true, "rad/s") } else { port("v", Out, true, "m/s") });
                }
                // F195: with a torque/force limit, what the joint actually got (the command clipped; like
                // every sensor it is read at t_k before u(t_k) is applied, so it shows the step before)
                if j.actuated && j.force_limit.is_some_and(|f| f > 0.0) {
                    v.push(if rev { port("t_applied", Out, true, "N·m") } else { port("f_applied", Out, true, "N") });
                }
            }
            BKind::Force { torque, .. } => {
                v.push(port("F", Frame, false, ""));
                v.push(port("f", In, false, if *torque { "N·m" } else { "N" }));
            }
            BKind::Sensor { rotation } => {
                v.push(port("F", Frame, false, ""));
                for n in ["x", "y", "z"] {
                    v.push(port(n, Out, true, "m"));
                }
                if *rotation {
                    for n in ["roll", "pitch", "yaw"] {
                        v.push(port(n, Out, true, "rad"));
                    }
                }
            }
            BKind::Constant { .. } | BKind::Step { .. } | BKind::Sine { .. } | BKind::Ramp { .. } | BKind::SigGen { .. } => v.push(port("y", Out, true, "")),
            BKind::Gain { .. } | BKind::Pid { .. } | BKind::Integrator { .. } | BKind::TransferFcn { .. } | BKind::Saturation { .. }
            | BKind::Relay { .. } | BKind::LeadLag { .. } => {
                v.push(port("u", In, false, ""));
                v.push(port("y", Out, true, ""));
            }
            BKind::StateFeedback { k, .. } => {
                v.push(port("r", In, false, ""));
                for i in 0..k.len().max(1) {
                    v.push(port(&format!("x{}", i + 1), In, false, ""));
                }
                v.push(port("y", Out, true, ""));
            }
            BKind::JuliaFcn { n_in, n_out } => {
                for i in 0..(*n_in).max(1) {
                    v.push(port(&format!("u{}", i + 1), In, false, ""));
                }
                for i in 0..(*n_out).max(1) {
                    v.push(port(&format!("y{}", i + 1), Out, true, ""));
                }
            }
            BKind::Mpc(_) => {
                v.push(port("ref", In, false, ""));
                v.push(port("mo", In, false, ""));
                v.push(port("y", Out, true, ""));
            }
            BKind::StateMpc(m) => {
                v.push(port("ref", In, false, ""));
                for i in 0..m.b.len().max(1) {
                    v.push(port(&format!("x{}", i + 1), In, false, ""));
                }
                v.push(port("y", Out, true, ""));
            }
            BKind::Sum { signs } => {
                for (i, _) in sum_signs(signs).iter().enumerate() {
                    v.push(port(&format!("in{}", i + 1), In, false, ""));
                }
                v.push(port("y", Out, true, ""));
            }
            BKind::Scope { n } => {
                for i in 0..(*n).max(1) {
                    v.push(port(&format!("in{}", i + 1), In, false, ""));
                }
            }
            BKind::Display { .. } | BKind::ToFile { .. } | BKind::ToWorkspace { .. } | BKind::StopSim { .. } => v.push(port("u", In, false, "")),
            BKind::Resistor { .. } | BKind::Capacitor { .. } | BKind::Inductor { .. } => {
                v.push(port("p", Elec, false, ""));
                v.push(port("n", Elec, true, ""));
            }
            BKind::VoltageSource { input, .. } | BKind::CurrentSource { input, .. } => {
                let vs = matches!(self, BKind::VoltageSource { .. });
                if *input {
                    v.push(if vs { port("v", In, false, "V") } else { port("i", In, false, "A") });
                }
                v.push(port("p", Elec, true, ""));
                v.push(port("n", Elec, true, ""));
            }
            BKind::ElecRef => v.push(port("g", Elec, false, "")),
            BKind::VoltageSensor => {
                v.push(port("p", Elec, false, ""));
                v.push(port("n", Elec, false, ""));
                v.push(port("v", Out, true, "V"));
            }
            BKind::CurrentSensor => {
                v.push(port("p", Elec, false, ""));
                v.push(port("n", Elec, true, ""));
                v.push(port("i", Out, true, "A"));
            }
            BKind::EmConverter { .. } => {
                v.push(port("p", Elec, false, ""));
                v.push(port("n", Elec, false, ""));
                v.push(port("w", In, false, "rad/s"));
                v.push(port("t", Out, true, "N·m"));
            }
            BKind::ArduinoAnalogIn { .. } | BKind::ArduinoDigitalIn { .. } | BKind::ArduinoEncoder { .. }
            | BKind::ArduinoImu { .. } => v.push(port("y", Out, true, "")),
            BKind::ArduinoDigitalOut { .. } | BKind::ArduinoPwm { .. } | BKind::ArduinoMotor { .. } => v.push(port("u", In, false, "")),
            BKind::Subsystem { inner, .. } => {
                for b in inner.port_blocks() {
                    v.push(match b.kind {
                        BKind::Inport => port(&b.name, In, false, ""),
                        BKind::Outport => port(&b.name, Out, true, ""),
                        BKind::ConnPort { right, elec } => port(&b.name, if elec { Elec } else { Frame }, right, ""),
                        _ => unreachable!(),
                    });
                }
            }
            BKind::Inport => v.push(port("y", Out, true, "")),
            BKind::Outport => v.push(port("u", In, false, "")),
            // seen from inside, the frame faces the other way
            BKind::ConnPort { right, elec } => v.push(port("F", if *elec { Elec } else { Frame }, !right, "")),
        }
        v
    }
}

/// The signs of a Sum block (other characters ignored; at least one '+').
pub fn sum_signs(s: &str) -> Vec<f64> {
    let v: Vec<f64> = s.chars().filter_map(|c| match c { '+' => Some(1.0), '-' | '−' => Some(-1.0), _ => None }).collect();
    if v.is_empty() { vec![1.0] } else { v }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Block {
    pub id: u32,
    pub name: String,
    pub kind: BKind,
    /// top-left corner on the canvas (canvas units = pixels at 100 %)
    pub pos: [f32; 2],
    /// mirrored left to right (Ctrl+I): inputs on the right, outputs on the left (drawing only)
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub flip: bool,
    /// the expression typed into a field (field label → text, e.g. "2*pi"), kept beside its value
    /// so it can be edited again; dropped when the value is changed another way
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty", deserialize_with = "read_exprs")]
    pub exprs: BTreeMap<String, String>,
    /// the unit of the block's output, for the kinds of [`has_source_unit`] (one of [`SOURCE_UNITS`]);
    /// it labels the Scopes' y axis (F215)
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub unit: String,
    /// the size the user dragged the block to (canvas units); None: the default for its kind
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub size: Option<[f32; 2]>,
}

/// The units a block's output can be given (Properties ▸ Output unit).
pub const SOURCE_UNITS: [&str; 13] = ["", "rad", "°", "m", "rad/s", "m/s", "N", "N·m", "V", "A", "W", "mph", "rpm"];

/// Whether a block kind's output may carry a unit: the sources, a Gain (which often converts
/// one: Speed_mph = 2.237·m/s, ToDegrees; F267), a Sum or Saturation, and every controller block,
/// whose output is a command: a torque [N·m], a voltage [V], a rotor force [N] (WP56). A Julia
/// Function has none: its outputs may differ.
pub fn has_source_unit(k: &BKind) -> bool {
    matches!(k, BKind::Constant { .. } | BKind::Step { .. } | BKind::Sine { .. } | BKind::SigGen { .. } | BKind::Gain { .. }
        | BKind::Pid { .. } | BKind::Sum { .. } | BKind::Saturation { .. } | BKind::LeadLag { .. } | BKind::StateFeedback { .. }
        | BKind::Mpc(_) | BKind::StateMpc(_) | BKind::Relay { .. })
}

/// The key an expression typed into the panel's field `label` is stored under: the field's label in
/// [`mask_fields`]. (Up to 1.0.0-beta.20 these fields stored it under the panel's longer text, where nothing
/// evaluated it again when a model parameter changed.)
pub fn expr_key(label: &str) -> &str {
    match label {
        "Frequency f" => "Frequency",
        "Output lower limit (equal = off)" => "Output lower limit",
        "Output upper limit (equal = off)" => "Output upper limit",
        "Rest length (0 = initial)" | "Rest length (0 = at q = 0)" => "Rest length",
        l => l,
    }
}

fn read_exprs<'de, D: serde::Deserializer<'de>>(d: D) -> Result<BTreeMap<String, String>, D::Error> {
    Ok(BTreeMap::<String, String>::deserialize(d)?.into_iter().map(|(k, v)| (expr_key(&k).to_string(), v)).collect())
}

/// A field's label as the panel and the run tags show it: "Gain K" (as on the canvas, "K = 100")
/// for the stored "Gain k", which also keys the saved expressions (F294).
pub fn shown_label(l: &str) -> String {
    match l.strip_prefix("Gain k") {
        Some(r) => format!("Gain K{r}"),
        None => l.to_string(),
    }
}

// =====================================================================================
// Expressions in number fields
// =====================================================================================

/// A field expression that does not evaluate: what is wrong and where (character position, from 1).
#[derive(Clone, Debug, PartialEq)]
pub struct ExprError {
    pub pos: usize,
    pub msg: String,
}

/// The names an expression uses (other than numbers): "-L/2*pi" → ["L", "pi"].
pub fn expr_names(text: &str) -> Vec<String> {
    let c: Vec<char> = text.chars().collect();
    let mut v = vec![];
    let mut i = 0;
    while i < c.len() {
        if c[i].is_ascii_digit() || c[i] == '.' {
            // a number, with its exponent ("2e-3" names nothing)
            while i < c.len() && (c[i].is_ascii_digit() || c[i] == '.') {
                i += 1;
            }
            if i < c.len() && matches!(c[i], 'e' | 'E') {
                let mut j = i + 1;
                if j < c.len() && matches!(c[j], '+' | '-') {
                    j += 1;
                }
                if j < c.len() && c[j].is_ascii_digit() {
                    while j < c.len() && c[j].is_ascii_digit() {
                        j += 1;
                    }
                    i = j;
                }
            }
        } else if c[i].is_alphabetic() && c[i] != 'π' {
            let s = i;
            while i < c.len() && (c[i].is_alphanumeric() || c[i] == '_') {
                i += 1;
            }
            let w: String = c[s..i].iter().collect();
            // a function call (sqrt(…)) is not a name
            let call = c[i..].iter().find(|x| !x.is_whitespace()) == Some(&'(') && EXPR_FUNCS.contains(&w.as_str());
            if !call && !v.contains(&w) {
                v.push(w);
            }
        } else {
            i += 1;
        }
    }
    v
}

/// Does an expression name a value (a parameter), not only the constants pi and e? A parameter that is
/// itself called `e` or `pi` wins over the constant, as in [`eval_expr_with`] (bug hunt B9).
pub fn names_value(text: &str, vars: &[(String, f64)]) -> bool {
    expr_names(text).iter().any(|n| (n != "pi" && n != "e") || vars.iter().any(|v| v.0 == *n))
}

impl std::fmt::Display for ExprError {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        write!(f, "{} at character {}", self.msg, self.pos)
    }
}

/// The functions a field expression may call (WP44: `sqrt(k/m)`); angles in radians.
pub const EXPR_FUNCS: &[&str] = &["sqrt", "exp", "log", "log10", "abs", "sin", "cos", "tan", "asin", "acos", "atan"];

/// Evaluate a number field's text: numbers (1.5, 2e-3), + − * / ^ (right-associative, above unary
/// minus: -2^2 = −4), parentheses, pi and e (also π, ×, ·, −), and the functions in
/// [`EXPR_FUNCS`] (`sqrt(2)`). No variables.
pub fn eval_expr(text: &str) -> Result<f64, ExprError> {
    eval_expr_with(text, &[])
}

/// [`eval_expr`] with named values: the mask parameters of the subsystem a block is in (F146).
pub fn eval_expr_with(text: &str, vars: &[(String, f64)]) -> Result<f64, ExprError> {
    struct P<'v> {
        c: Vec<char>,
        i: usize,
        vars: &'v [(String, f64)],
    }
    impl P<'_> {
        fn err<T>(&self, msg: &str) -> Result<T, ExprError> {
            Err(ExprError { pos: self.i + 1, msg: msg.into() })
        }
        fn skip(&mut self) {
            while self.i < self.c.len() && self.c[self.i].is_whitespace() {
                self.i += 1;
            }
        }
        fn peek(&mut self) -> Option<char> {
            self.skip();
            self.c.get(self.i).copied()
        }
        fn expr(&mut self) -> Result<f64, ExprError> {
            let mut v = self.term()?;
            while let Some(op) = self.peek().filter(|c| matches!(c, '+' | '-' | '−')) {
                self.i += 1;
                let r = self.term()?;
                v = if op == '+' { v + r } else { v - r };
            }
            Ok(v)
        }
        fn term(&mut self) -> Result<f64, ExprError> {
            let mut v = self.unary()?;
            while let Some(op) = self.peek().filter(|c| matches!(c, '*' | '/' | '×' | '·')) {
                self.i += 1;
                let at = self.i;
                let r = self.unary()?;
                if op == '/' {
                    if r == 0.0 {
                        return Err(ExprError { pos: at + 1, msg: "division by zero".into() });
                    }
                    v /= r;
                } else {
                    v *= r;
                }
            }
            Ok(v)
        }
        fn unary(&mut self) -> Result<f64, ExprError> {
            match self.peek() {
                Some('-' | '−') => { self.i += 1; Ok(-self.unary()?) }
                Some('+') => { self.i += 1; self.unary() }
                _ => self.power(),
            }
        }
        fn power(&mut self) -> Result<f64, ExprError> {
            let b = self.atom()?;
            if self.peek() == Some('^') {
                self.i += 1;
                let e = self.unary()?;
                return Ok(b.powf(e));
            }
            Ok(b)
        }
        fn atom(&mut self) -> Result<f64, ExprError> {
            match self.peek() {
                None => self.err("expected a number"),
                Some('(') => {
                    self.i += 1;
                    let v = self.expr()?;
                    if self.peek() != Some(')') {
                        return self.err("expected ')'");
                    }
                    self.i += 1;
                    Ok(v)
                }
                Some('π') => { self.i += 1; Ok(std::f64::consts::PI) }
                Some(c) if c.is_ascii_digit() || c == '.' => {
                    let start = self.i;
                    while self.i < self.c.len() && (self.c[self.i].is_ascii_digit() || self.c[self.i] == '.') {
                        self.i += 1;
                    }
                    // an exponent only when digits follow (so "2e" is 2 times e: an error, not 2e0)
                    if self.i < self.c.len() && matches!(self.c[self.i], 'e' | 'E') {
                        let mut j = self.i + 1;
                        if j < self.c.len() && matches!(self.c[j], '+' | '-') {
                            j += 1;
                        }
                        if j < self.c.len() && self.c[j].is_ascii_digit() {
                            while j < self.c.len() && self.c[j].is_ascii_digit() {
                                j += 1;
                            }
                            self.i = j;
                        }
                    }
                    let t: String = self.c[start..self.i].iter().collect();
                    t.parse::<f64>().or_else(|_| { self.i = start; self.err("not a number") })
                }
                Some(c) if c.is_alphabetic() => {
                    let start = self.i;
                    while self.i < self.c.len() && (self.c[self.i].is_alphanumeric() || self.c[self.i] == '_') {
                        self.i += 1;
                    }
                    let w: String = self.c[start..self.i].iter().collect();
                    if EXPR_FUNCS.contains(&w.as_str()) && self.peek() == Some('(') {
                        self.i += 1;
                        let at = self.i;
                        let x = self.expr()?;
                        if self.peek() != Some(')') {
                            return self.err("expected ')'");
                        }
                        self.i += 1;
                        let y = match w.as_str() {
                            "sqrt" => x.sqrt(),
                            "exp" => x.exp(),
                            "log" => x.ln(),
                            "log10" => x.log10(),
                            "abs" => x.abs(),
                            "sin" => x.sin(),
                            "cos" => x.cos(),
                            "tan" => x.tan(),
                            "asin" => x.asin(),
                            "acos" => x.acos(),
                            _ => x.atan(),
                        };
                        if !y.is_finite() {
                            return Err(ExprError { pos: at, msg: format!("{w}({}) is not defined", crate::core::fmt_num(x)) });
                        }
                        return Ok(y);
                    }
                    if let Some((_, v)) = self.vars.iter().find(|(n, _)| *n == w) {
                        return Ok(*v);
                    }
                    match w.as_str() {
                        "pi" => Ok(std::f64::consts::PI),
                        "e" => Ok(std::f64::consts::E),
                        _ if self.vars.is_empty() => { self.i = start; self.err(&format!("unknown name '{w}' (only pi and e)")) }
                        _ => {
                            self.i = start;
                            let names: Vec<&str> = self.vars.iter().map(|(n, _)| n.as_str()).collect();
                            // the likeliest typo is the case (K for k): suggest that parameter
                            let hint = names.iter().find(|n| n.eq_ignore_ascii_case(&w))
                                .map(|n| format!(" Did you mean {n}?")).unwrap_or_default();
                            self.err(&format!("'{w}' is not a parameter.{hint} (Parameters here: {}; and pi, e)", names.join(", ")))
                        }
                    }
                }
                Some(_) => self.err("expected a number"),
            }
        }
    }
    let mut p = P { c: text.chars().collect(), i: 0, vars };
    if p.peek().is_none() {
        return p.err("empty");
    }
    let v = p.expr()?;
    if p.peek() == Some(',') {
        return p.err("write decimals with a point, not a comma (2.237)");
    }
    if p.peek().is_some() {
        return p.err("unexpected character");
    }
    if !v.is_finite() {
        return Err(ExprError { pos: 1, msg: "the result is not a finite number".into() });
    }
    Ok(v)
}

/// Is the field text more than a plain number (so it is worth keeping beside the value)?
pub fn is_expression(text: &str) -> bool {
    let t = text.trim();
    !t.is_empty() && t.parse::<f64>().is_err()
}

#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct PortRef {
    pub block: u32,
    pub port: String,
}

impl PortRef {
    pub fn new(block: u32, port: &str) -> Self {
        PortRef { block, port: port.into() }
    }
}

/// A connection. Signal wires run from an output (`a`) to an input (`b`); frame wires are undirected.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Wire {
    pub a: PortRef,
    pub b: PortRef,
    /// where the user moved the wire to (canvas units; None: routed automatically): `x` places its
    /// vertical segment, `y` sends it along a horizontal lane at that height
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub x: Option<f32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub y: Option<f32>,
    /// the bends the user placed while drawing the wire (N9, canvas units, from `a` towards `b`):
    /// the wire runs through them; empty: routed by `x` / `y` or automatically
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pts: Vec<[f32; 2]>,
}

impl Wire {
    pub fn new(a: PortRef, b: PortRef) -> Wire {
        Wire { a, b, x: None, y: None, pts: vec![] }
    }

    /// The wire moved by `off` (a copy pasted or grouped elsewhere): its user route goes along.
    pub fn moved(&self, a: PortRef, b: PortRef, off: [f32; 2]) -> Wire {
        Wire { a, b, x: self.x.map(|v| v + off[0]), y: self.y.map(|v| v + off[1]),
               pts: self.pts.iter().map(|p| [p[0] + off[0], p[1] + off[1]]).collect() }
    }

    /// Back to the automatic route (Reset route, double-click).
    pub fn reset_route(&mut self) {
        (self.x, self.y) = (None, None);
        self.pts.clear();
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Diagram {
    pub blocks: Vec<Block>,
    pub wires: Vec<Wire>,
    pub next_id: u32,
    /// gravity [m/s²] in World coordinates
    pub gravity: [f64; 3],
    /// simulation stop time [s] and physics/controller time step [s]
    pub stop_time: f64,
    pub timestep: f64,
    /// how the mechanics are integrated (left out of the file when implicitfast)
    #[serde(default, skip_serializing_if = "Integrator::is_default")]
    pub integrator: Integrator,
    /// the task of a lab or template (shown above the canvas and in the main window's System card)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub card: Option<LabCard>,
    /// the model's own parameters (Simulink's model workspace, F225): name, value, unit and a
    /// description (`prompt`); every field expression in the diagram, under masks too, can use them
    /// (`b/2.237`). `targets` is unused here. Left out of the file when empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub params: Vec<MaskParam>,
    /// set by [`flatten`](Self::flatten): the MuJoCo name of a sensor output or actuator input that
    /// was wired straight to a subsystem's port, as the parent sees it ((block, port) → "Arm.Q1")
    #[serde(skip)]
    pub io_names: BTreeMap<(u32, String), String>,
    /// how each Scope's plots look (title, labels, limits, lines, legend), by Scope name; set in
    /// the Scopes window's ✎ Edit plot, used on screen and in the exported figures
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub scope_styles: BTreeMap<String, ScopeStyle>,
    /// the Arduino blocks' board: its serial port and sample time (left out of the file when as default)
    #[serde(default, skip_serializing_if = "ArduinoCfg::is_default")]
    pub arduino: ArduinoCfg,
}

/// Where the Arduino blocks' board is and how often they read and write it (Model settings).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ArduinoCfg {
    /// the serial port ("COM3"); empty: the first port where a board answers
    #[serde(default)]
    pub port: String,
    /// the sample time Ts [s]: the pins are read and written every Ts (a multiple of the time step h)
    #[serde(default = "ArduinoCfg::default_ts")]
    pub ts: f64,
    /// the board type for uploading the sketch (an FQBN, e.g. "arduino:avr:uno"); empty: the board
    /// arduino-cli recognises
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub board: String,
}

impl Default for ArduinoCfg {
    fn default() -> Self {
        ArduinoCfg { port: String::new(), ts: Self::default_ts(), board: String::new() }
    }
}

impl ArduinoCfg {
    fn default_ts() -> f64 {
        0.01
    }
    pub fn is_default(&self) -> bool {
        *self == ArduinoCfg::default()
    }
    /// The shortest sample time the Arduino blocks take [s]: a sample is a read and a write over USB
    /// at 115200 baud, about 2 … 4 ms (reading seven inputs of a MinSegMega takes 6 ms, up to 8.6 ms).
    pub const MIN_TS: f64 = 0.005;
}

/// What [`Diagram::paste_copied`] did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Pasted {
    /// the new blocks, in the order copied
    pub ids: Vec<u32>,
    /// the model parameters added with them
    pub added: Vec<String>,
    /// the parameters this model already had with another value: (name, the value here, the value copied)
    pub differ: Vec<(String, f64, f64)>,
}

/// How a Scope's plots look: every field empty or zero means "as drawn by default".
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ScopeStyle {
    /// "" the Scope's name
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub title: String,
    /// an exported figure has no title (a paper's figure has a caption instead)
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub no_title: bool,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub xlabel: String,
    /// per stacked plot (one per unit), top first: the y label ("" the default)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ylabels: Vec<String>,
    /// per stacked plot: fixed y limits (None: fitted to the data)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ylims: Vec<Option<[f64; 2]>>,
    /// line width [px on screen, pt in a file]; 0: the default
    #[serde(default, skip_serializing_if = "is_zero_f32")]
    pub width: f32,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub no_grid: bool,
    /// 0 the emptiest corner, 1 top right, 2 top left, 3 bottom right, 4 bottom left, 5 no legend
    #[serde(default, skip_serializing_if = "is_zero_u8")]
    pub legend: u8,
    /// per signal, by its name
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub traces: BTreeMap<String, TraceStyle>,
    /// an exported figure's width and the height of one plot [pt]; 0: 432 × 160 (6 in wide)
    #[serde(default, skip_serializing_if = "is_zero_f32")]
    pub fig_w: f32,
    #[serde(default, skip_serializing_if = "is_zero_f32")]
    pub fig_h: f32,
}

impl ScopeStyle {
    /// The fixed y limits of stacked plot `gi`, when they are a range (else the plot fits its data).
    pub fn ylim(&self, gi: usize) -> Option<[f64; 2]> {
        self.ylims.get(gi).copied().flatten().filter(|l| l[1] > l[0])
    }
}

/// A Scope's name in a run, and the name of the signal at each of its wired ports.
#[derive(Clone, Debug, PartialEq)]
pub struct PlotNames {
    pub scope: String,
    pub signals: Vec<(String, String)>,
}

impl PlotNames {
    /// What signal `name` of this Scope is called in `now`, the same Scope after a change of names.
    pub fn renamed(&self, now: &PlotNames, name: &str) -> String {
        self.signals.iter().find(|s| s.1 == name).and_then(|s| now.signals.iter().find(|n| n.0 == s.0))
            .map_or_else(|| name.to_string(), |n| n.1.clone())
    }
}

/// One signal's look in a Scope: its name in the legend, line style and colour.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TraceStyle {
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub label: String,
    /// 0 as by default, 1 solid, 2 dashed, 3 dotted, 4 dash-dot
    #[serde(default, skip_serializing_if = "is_zero_u8")]
    pub dash: u8,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub colour: Option<[u8; 3]>,
    /// this signal's line width [px on screen, pt in a file]; 0: the Scope's
    #[serde(default, skip_serializing_if = "is_zero_f32")]
    pub width: f32,
}

/// The names of the line styles a signal can have (TraceStyle::dash 1…4), as MATLAB's '-', '--', ':', '-.'.
pub const LINE_STYLES: [&str; 5] = ["Default", "Solid", "Dashed", "Dotted", "Dash-dot"];

impl ScopeStyle {
    /// Signal `name`'s line width: its own, else the Scope's, else `default` (the style's own default).
    pub fn width_of(&self, name: &str, default: f32) -> f32 {
        let own = self.traces.get(name).map_or(0.0, |t| t.width);
        if own > 0.0 { own } else if self.width > 0.0 { self.width } else { default }
    }
}

fn is_zero_f32(v: &f32) -> bool {
    *v == 0.0
}

fn is_zero_u8(v: &u8) -> bool {
    *v == 0
}

/// A lab's task card: what it is for, what to change, what to look at, and the numbers to expect.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LabCard {
    pub goal: String,
    pub change: String,
    pub observe: String,
    pub expect: String,
}

fn card(goal: &str, change: &str, observe: &str, expect: &str) -> Option<LabCard> {
    Some(LabCard { goal: goal.into(), change: change.into(), observe: observe.into(), expect: expect.into() })
}

impl Default for Diagram {
    fn default() -> Self {
        Diagram { blocks: vec![], wires: vec![], next_id: 1, gravity: [0.0, 0.0, -9.81], stop_time: 10.0, timestep: 0.001,
                  integrator: Integrator::ImplicitFast, card: None, params: vec![], io_names: BTreeMap::new(),
                  scope_styles: BTreeMap::new(), arduino: ArduinoCfg::default() }
    }
}

/// Block sizes on the canvas (canvas units).
pub const BLOCK_W: f32 = 96.0;
pub const PORT_DY: f32 = 18.0;

impl Block {
    /// Width of the block on the canvas: as dragged, else the default for its kind.
    pub fn width(&self) -> f32 {
        self.size.map_or_else(|| self.default_size()[0], |s| s[0])
    }

    /// Height of the block on the canvas: as dragged, else the default for its kind.
    pub fn height(&self) -> f32 {
        self.size.map_or_else(|| self.default_size()[1], |s| s[1])
    }

    /// The default size: room for the ports; a Sum is a small circle.
    pub fn default_size(&self) -> [f32; 2] {
        let ps = self.kind.ports();
        let l = ps.iter().filter(|p| !p.right).count();
        let r = ps.iter().filter(|p| p.right).count();
        let n = l.max(r).max(1) as f32;
        match self.kind {
            BKind::Sum { .. } => {
                let d = (n * 14.0 + 12.0).max(40.0);
                [d, d]
            }
            _ => [BLOCK_W, (n * PORT_DY + 22.0).max(46.0)],
        }
    }

    /// The smallest size a block can be dragged to: its ports stay apart.
    /// How much the block's contents (its figure, the text inside it) grow or shrink with its size
    /// (N10): the smaller of the width and height ratios to the default size, so they still fit.
    pub fn content_scale(&self) -> f32 {
        let d = self.default_size();
        (self.width() / d[0]).min(self.height() / d[1]).clamp(0.5, 4.0)
    }

    pub fn min_size(&self) -> [f32; 2] {
        let ps = self.kind.ports();
        let n = ps.iter().filter(|p| !p.right).count().max(ps.iter().filter(|p| p.right).count()).max(1) as f32;
        [30.0, (n * 10.0 + 10.0).max(26.0)]
    }
}

impl Diagram {
    /// An empty model with only a World frame.
    pub fn new() -> Self {
        let mut d = Diagram::default();
        d.add(BKind::World, [40.0, 120.0]);
        d
    }

    pub fn block(&self, id: u32) -> Option<&Block> {
        self.blocks.iter().find(|b| b.id == id)
    }
    pub fn block_mut(&mut self, id: u32) -> Option<&mut Block> {
        self.blocks.iter_mut().find(|b| b.id == id)
    }
    pub fn by_name(&self, name: &str) -> Option<&Block> {
        self.blocks.iter().find(|b| b.name == name)
    }

    /// A name not used yet: the type's prefix plus a number ("World" alone for the world frame).
    pub fn fresh_name(&self, t: BType) -> String {
        let p = t.prefix();
        if t == BType::World && self.by_name(p).is_none() {
            return p.into();
        }
        (1..).map(|i| format!("{p}{i}")).find(|n| self.by_name(n).is_none()).unwrap()
    }

    pub fn add(&mut self, kind: BKind, pos: [f32; 2]) -> u32 {
        let name = self.fresh_name(kind.btype());
        self.add_named(&name, kind, pos)
    }

    pub fn add_named(&mut self, name: &str, kind: BKind, pos: [f32; 2]) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        self.blocks.push(Block { id, name: name.into(), kind, pos, flip: false, exprs: BTreeMap::new(), unit: String::new(), size: None });
        id
    }

    /// Paste copies of `blocks` (with the `wires` among them) shifted by `offset`: new ids, the
    /// old name when it is free, else a fresh one. Returns the new ids in the order given.
    pub fn paste(&mut self, blocks: &[Block], wires: &[Wire], offset: [f32; 2]) -> Vec<u32> {
        let mut map: HashMap<u32, u32> = HashMap::new();
        let mut ids = vec![];
        for b in blocks {
            let name = if self.by_name(&b.name).is_none() { b.name.clone() } else { self.fresh_name(b.kind.btype()) };
            let id = self.add_named(&name, b.kind.clone(), [b.pos[0] + offset[0], b.pos[1] + offset[1]]);
            if let Some(nb) = self.block_mut(id) {
                nb.flip = b.flip;
                nb.unit = b.unit.clone();
                nb.exprs = b.exprs.clone();
                nb.size = b.size;
            }
            map.insert(b.id, id);
            ids.push(id);
        }
        for w in wires {
            if let (Some(&a), Some(&b)) = (map.get(&w.a.block), map.get(&w.b.block)) {
                self.wires.push(w.moved(PortRef::new(a, &w.a.port), PortRef::new(b, &w.b.port), offset));
            }
        }
        ids
    }

    /// The blocks `ids` and the wires that run between two of them (what Ctrl+C copies).
    pub fn copy_of(&self, ids: &[u32]) -> (Vec<Block>, Vec<Wire>) {
        let blocks: Vec<Block> = self.blocks.iter().filter(|b| ids.contains(&b.id))
            .cloned().collect();
        let has = |id: u32| blocks.iter().any(|b| b.id == id);
        let wires = self.wires.iter().filter(|w| has(w.a.block) && has(w.b.block)).cloned().collect();
        (blocks, wires)
    }

    /// What Ctrl+C copies from level `path` of this model: the blocks `ids`, the wires among them, and
    /// the parameters their expressions use (as `params`, with the ones those are derived from), so
    /// they can be pasted into another model. A parameter of a mask around them becomes a plain one.
    pub fn copied(&self, path: &[u32], ids: &[u32]) -> Diagram {
        let mut clip = Diagram { blocks: vec![], wires: vec![], params: vec![], ..Default::default() };
        let Some(level) = self.at_path(path) else { return clip };
        (clip.blocks, clip.wires) = level.copy_of(ids);
        clip.next_id = clip.blocks.iter().map(|b| b.id + 1).max().unwrap_or(1);
        let mut need = BTreeSet::new();
        free_expr_names(&clip, &mut need);
        let masks = self.mask_params_at(path);
        let mut own = vec![];
        need.retain(|n| match masks.iter().find(|p| p.name == *n) {
            Some(p) => {
                own.push(MaskParam { targets: vec![], expr: String::new(), ..(*p).clone() });
                false
            }
            None => true,
        });
        // from the last one up: a derived parameter needs the ones above it
        let vars = self.param_vars();
        for (p, (_, x)) in self.params.iter().zip(&vars).rev() {
            if need.contains(&p.name) {
                need.extend(expr_names(&p.expr));
                clip.params.push(MaskParam { value: *x, ..p.clone() });
            }
        }
        clip.params.reverse();
        clip.params.extend(own);
        clip
    }

    /// The parameters of the masks around level `path`, the innermost first.
    fn mask_params_at(&self, path: &[u32]) -> Vec<&MaskParam> {
        let mut v = vec![];
        for k in (0..path.len()).rev() {
            if let Some(BKind::Subsystem { mask: Some(m), .. }) = self.at_path(&path[..k]).and_then(|d| d.block(path[k])).map(|b| &b.kind) {
                v.extend(m.params.iter());
            }
        }
        v
    }

    /// Paste `clip` (from [`copied`](Self::copied), of this or another model) at level `path`, shifted
    /// by `offset`. Parameters this model does not have are added; one it has keeps its value here, and
    /// is reported when that differs.
    pub fn paste_copied(&mut self, path: &[u32], clip: &Diagram, offset: [f32; 2]) -> Pasted {
        let mut out = Pasted::default();
        let vars = self.param_vars();
        for p in &clip.params {
            let here = self.mask_params_at(path).iter().find(|q| q.name == p.name).map(|q| q.value)
                .or_else(|| vars.iter().find(|v| v.0 == p.name).map(|v| v.1));
            match here {
                Some(x) if (x - p.value).abs() > 1e-12 * x.abs().max(p.value.abs()) => out.differ.push((p.name.clone(), x, p.value)),
                Some(_) => {}
                None => {
                    self.params.push(p.clone());
                    out.added.push(p.name.clone());
                }
            }
        }
        if let Some(level) = self.at_path_mut(path) {
            out.ids = level.paste(&clip.blocks, &clip.wires, offset);
        }
        self.apply_params();
        out
    }

    pub fn remove(&mut self, id: u32) {
        self.blocks.retain(|b| b.id != id);
        self.wires.retain(|w| w.a.block != id && w.b.block != id);
    }

    pub fn port(&self, r: &PortRef) -> Option<Port> {
        let b = self.block(r.block)?;
        let mut p = b.kind.ports().into_iter().find(|p| p.name == r.port)?;
        // the block's unit is its output's: an input (a state x1, the reference) has its source's
        if has_source_unit(&b.kind) && p.kind == PortKind::Out && p.unit.is_empty() {
            p.unit = SOURCE_UNITS.iter().find(|u| **u == b.unit).copied().unwrap_or("");
        }
        Some(p)
    }

    /// Connect two ports. Frame ports join frame ports; an output joins an input (either order).
    /// An input that is already driven gets the new source instead.
    /// [`connect`](Self::connect) through the bends `pts` placed from `a` towards `b` (N9); they are
    /// reversed when the wire is stored the other way round (from the output).
    pub fn connect_via(&mut self, a: PortRef, b: PortRef, pts: Vec<[f32; 2]>) -> Result<(), String> {
        self.connect(a.clone(), b)?;
        if let Some(w) = self.wires.last_mut() {
            w.pts = if w.a == a { pts } else { pts.into_iter().rev().collect() };
        }
        Ok(())
    }

    /// Join the port `p` to wire `i` in its middle (N9): an input gets that wire's source, a frame
    /// joins that wire's first frame. An output cannot: the line already has a source.
    pub fn connect_to_wire(&mut self, p: PortRef, i: usize, pts: Vec<[f32; 2]>) -> Result<(), String> {
        let w = self.wires.get(i).ok_or("no such wire")?.clone();
        let kind = self.port(&p).ok_or("no such port")?.kind;
        match kind {
            PortKind::Out => Err("an output cannot join a signal line: the line already has a source".into()),
            _ => {
                if w.a == p || w.b == p {
                    return Err("the port is already on this line".into());
                }
                self.connect_via(p, w.a.clone(), pts)
            }
        }
    }

    pub fn connect(&mut self, a: PortRef, b: PortRef) -> Result<(), String> {
        if a.block == b.block && a.port == b.port {
            return Err("a port cannot connect to itself".into());
        }
        let (pa, pb) = (self.port(&a).ok_or("no such port")?, self.port(&b).ok_or("no such port")?);
        let w = match (pa.kind, pb.kind) {
            (PortKind::Frame, PortKind::Frame) => {
                if a.block == b.block {
                    return Err("connect the frames of a block to other blocks".into());
                }
                Wire::new(a, b)
            }
            (PortKind::Out, PortKind::In) => Wire::new(a, b),
            (PortKind::In, PortKind::Out) => Wire::new(b, a),
            (PortKind::Elec, PortKind::Elec) => {
                if a.block == b.block {
                    return Err("connect a block's terminals to other blocks".into());
                }
                Wire::new(a, b)
            }
            (PortKind::Frame, _) | (_, PortKind::Frame) => return Err("frame ports connect only to frame ports (physical connection)".into()),
            (PortKind::Elec, _) | (_, PortKind::Elec) => return Err("electrical terminals connect only to electrical terminals \
                (a sensor turns a voltage or current into a signal; a controlled source takes a signal)".into()),
            (PortKind::Out, PortKind::Out) => return Err("connect an output to an input".into()),
            (PortKind::In, PortKind::In) => return Err("connect an input to an output".into()),
        };
        if self.wires.iter().any(|x| (x.a == w.a && x.b == w.b) || (x.a == w.b && x.b == w.a)) {
            return Err("already connected".into());
        }
        if self.port(&w.b).is_some_and(|p| p.kind == PortKind::In) {
            self.wires.retain(|x| x.b != w.b);
        }
        self.wires.push(w);
        Ok(())
    }

    /// Remove wires whose ports no longer exist (after a block lost a port). Returns one line per
    /// dropped wire ("wire CartJ.t → K.u dropped: Prismatic ports are f, p, v", F173).
    pub fn prune_wires(&mut self) -> Vec<String> {
        let ok: Vec<bool> = self.wires.iter().map(|w| self.port(&w.a).is_some() && self.port(&w.b).is_some()).collect();
        let mut notes = vec![];
        for (w, _) in self.wires.iter().zip(&ok).filter(|(_, ok)| !**ok) {
            let end = |r: &PortRef| self.block(r.block).map_or(format!("block {}", r.block), |b| format!("{}.{}", b.name, r.port));
            let why = [&w.a, &w.b].into_iter().find(|r| self.port(r).is_none()).map(|r| match self.block(r.block) {
                None => format!("there is no block {}", r.block),
                Some(b) => {
                    let ports: Vec<String> = b.kind.ports().iter().map(|p| p.name.to_string()).collect();
                    if ports.is_empty() { format!("{} has no ports", b.kind.btype().label()) }
                    else { format!("{} ports are {}", b.kind.btype().label(), ports.join(", ")) }
                }
            }).unwrap_or_default();
            notes.push(format!("wire {} → {} dropped: {why}", end(&w.a), end(&w.b)));
        }
        let mut it = ok.iter();
        self.wires.retain(|_| *it.next().unwrap());
        notes
    }

    /// The output driving input `r`, if connected.
    pub fn source_of(&self, r: &PortRef) -> Option<&PortRef> {
        self.wires.iter().find(|w| &w.b == r).map(|w| &w.a)
    }

    /// Display name of a signal output ("Revolute1.q", or "Step1" for a block's only output).
    pub fn signal_name(&self, r: &PortRef) -> String {
        let Some(b) = self.block(r.block) else { return "?".into() };
        let outs = b.kind.ports().iter().filter(|p| p.kind == PortKind::Out).count();
        let sub = matches!(b.kind, BKind::Subsystem { .. });
        if outs <= 1 && !b.kind.btype().is_physical() && !sub { b.name.clone() } else { format!("{}.{}", b.name, r.port) }
    }
}

// =====================================================================================
// Subsystems
// =====================================================================================

impl Diagram {
    /// The Inport, Outport and Connection Port blocks, top to bottom (the subsystem's port order).
    pub fn port_blocks(&self) -> Vec<&Block> {
        let mut v: Vec<&Block> = self.blocks.iter().filter(|b| b.kind.is_port()).collect();
        v.sort_by(|a, b| a.pos[1].total_cmp(&b.pos[1]).then(a.pos[0].total_cmp(&b.pos[0])).then(a.id.cmp(&b.id)));
        v
    }

    pub fn has_subsystems(&self) -> bool {
        self.blocks.iter().any(|b| matches!(b.kind, BKind::Subsystem { .. } | BKind::Inport | BKind::Outport | BKind::ConnPort { .. }))
    }

    /// Whether the model is built from [`flatten`](Self::flatten)'s copy: it has subsystems, or model
    /// parameters whose expressions must be evaluated first.
    pub fn needs_flatten(&self) -> bool {
        self.has_subsystems() || !self.params.is_empty()
    }

    /// The model parameters as named values for [`eval_expr_with`]; a derived one (`expr`) is
    /// evaluated with the parameters above it (F282), and keeps its stored value when it does not.
    pub fn param_vars(&self) -> Vec<(String, f64)> {
        let mut v: Vec<(String, f64)> = vec![];
        for p in &self.params {
            let x = if p.expr.trim().is_empty() { p.value } else { eval_expr_with(&p.expr, &v).unwrap_or(p.value) };
            v.push((p.name.clone(), x));
        }
        v
    }

    /// The derived parameters' problems: an expression that does not evaluate with the parameters
    /// above it (a forward or circular reference is named as such).
    pub fn derived_param_errors(&self) -> Vec<String> {
        let mut out = vec![];
        let mut v: Vec<(String, f64)> = vec![];
        for (i, p) in self.params.iter().enumerate() {
            if !p.expr.trim().is_empty() {
                if let Err(e) = eval_expr_with(&p.expr, &v) {
                    let names = expr_names(&p.expr);
                    let later = names.iter().find(|n| self.params[i..].iter().any(|q| &q.name == *n));
                    out.push(match later {
                        Some(n) if *n == p.name => format!("model parameter {} = {}: it uses itself (a circular reference)", p.name, p.expr),
                        Some(n) => format!("model parameter {} = {}: {n} is defined below it (a parameter can only use the ones above)",
                                           p.name, p.expr),
                        None => format!("model parameter {} = {}: {e}", p.name, p.expr),
                    });
                }
            }
            v.push((p.name.clone(), self.param_vars()[i].1));
        }
        out
    }

    /// Evaluate every field expression that uses a model parameter, here and in the subsystems (under
    /// a mask with the mask's parameters too, which win over a model parameter of the same name), and
    /// write the values into the fields. Returns the expressions that do not evaluate.
    pub fn apply_params(&mut self) -> Vec<String> {
        self.apply_params_noted().0
    }

    /// [`apply_params`](Self::apply_params), also run on an opened file (F251): derived parameters
    /// take their values, the masks pass theirs on, and the fields follow their expressions. Returns
    /// (what does not evaluate, the fields whose stored value changed: "Controller Gain k 100 →
    /// 134.1 from b/2.237").
    pub fn apply_params_noted(&mut self) -> (Vec<String>, Vec<String>) {
        let vars = self.param_vars();
        for (p, (_, x)) in self.params.iter_mut().zip(&vars) {
            if !p.expr.trim().is_empty() {
                p.value = *x;
            }
        }
        let mut changes = vec![];
        let errs = eval_exprs_in(self, &vars, "", &[], &mut changes);
        (errs.into_iter().map(|e| e.msg).collect(), changes)
    }

    /// The diagram inside the subsystems `path` (block ids from this diagram down); `[]` is this one.
    pub fn at_path(&self, path: &[u32]) -> Option<&Diagram> {
        let mut d = self;
        for id in path {
            match &d.block(*id)?.kind {
                BKind::Subsystem { inner, .. } => d = inner,
                _ => return None,
            }
        }
        Some(d)
    }

    /// A copy with a hidden Scope on each of these signals (the path of the diagram the output is in, the
    /// output), so an analysis of the copy reports them; the copy is only analysed, never shown.
    pub fn with_probes(&self, signals: &[(Vec<u32>, PortRef)]) -> Diagram {
        let mut d = self.clone();
        for (k, (path, r)) in signals.iter().enumerate() {
            let Some(at) = d.at_path_mut(path) else { continue };
            let s = at.add_named(&format!("klprobe{k}"), BKind::Scope { n: 1 }, [0.0, 0.0]);
            at.wires.push(Wire::new(r.clone(), PortRef::new(s, "in1")));
        }
        d
    }

    /// The analyses' names of the output `r` in the diagram at `path`: (its name on the canvas, whether it is on
    /// a Scope of the model). None when nothing drives it (a subsystem's port without a wire inside).
    pub fn analysis_signal(&self, path: &[u32], r: &PortRef) -> Option<(String, bool)> {
        let mut full = path.to_vec();
        full.push(self.at_path(path)?.next_id);
        let d = self.with_probes(&[(path.to_vec(), r.clone())]);
        let (flat, names) = d.flat_names();
        let id = *d.flatten().1.iter().find(|(_, p)| **p == full)?.0;
        let src = flat.source_of(&PortRef::new(id, "in1"))?;
        let n = flat.signal_name(src);
        let on_scope = flat.wires.iter().any(|w| w.a == *src && w.b.block != id
            && flat.block(w.b.block).is_some_and(|b| b.kind.btype() == BType::Scope));
        Some((names.get(&n).cloned().unwrap_or(n), on_scope))
    }

    pub fn at_path_mut(&mut self, path: &[u32]) -> Option<&mut Diagram> {
        let mut d = self;
        for id in path {
            match &mut d.block_mut(*id)?.kind {
                BKind::Subsystem { inner, .. } => d = inner,
                _ => return None,
            }
        }
        Some(d)
    }

    /// [`prune_wires`](Self::prune_wires) here and inside every subsystem (a port block removed
    /// inside a subsystem drops the wires to that port outside).
    pub fn prune_all(&mut self) {
        for b in self.blocks.iter_mut() {
            if let BKind::Subsystem { inner, .. } = &mut b.kind {
                inner.prune_all();
            }
        }
        self.prune_wires();
    }

    /// The model with every subsystem expanded in place (names prefixed with the subsystem's name),
    /// and for each block of the result the path of block ids it came from.
    pub fn flatten(&self) -> (Diagram, HashMap<u32, Vec<u32>>) {
        let mut d = self.clone();
        // the parameters of the model and of the masks go into every field that uses them (F225): here, where
        // the names of the masks further out are known too
        d.apply_params();
        d.params.clear();
        let mut origin: HashMap<u32, Vec<u32>> = d.blocks.iter().map(|b| (b.id, vec![b.id])).collect();
        while let Some(s) = d.blocks.iter().find(|b| matches!(b.kind, BKind::Subsystem { .. })).map(|b| b.id) {
            let base = origin.get(&s).cloned().unwrap_or_default();
            for (old, new) in d.unpack(s, true) {
                let mut p = base.clone();
                p.push(old);
                origin.insert(new, p);
            }
        }
        // port blocks outside any subsystem connect nothing
        let stray: Vec<u32> = d.blocks.iter().filter(|b| b.kind.is_port()).map(|b| b.id).collect();
        for id in stray {
            d.remove(id);
        }
        // sensors and actuators wired straight to a subsystem's port take the port's name (F145)
        let by_path: HashMap<&Vec<u32>, u32> = origin.iter().map(|(id, p)| (p, *id)).collect();
        for (path, port, name) in self.port_leaves() {
            if let Some(&id) = by_path.get(&path) {
                d.io_names.insert((id, port), name);
            }
        }
        (d, origin)
    }

    /// For each port of a top-level subsystem wired straight (also through the ports of nested
    /// subsystems) to one block's port inside: (path of block ids to that block, its port, "Sub.Port").
    fn port_leaves(&self) -> Vec<(Vec<u32>, String, String)> {
        fn trace_out(d: &Diagram, outport: u32, path: Vec<u32>) -> Option<(Vec<u32>, String)> {
            let src = d.source_of(&PortRef::new(outport, "u"))?;
            let b = d.block(src.block)?;
            let mut p = path;
            p.push(b.id);
            match &b.kind {
                BKind::Subsystem { inner, .. } => {
                    let o = inner.blocks.iter().find(|x| x.kind == BKind::Outport && x.name == src.port)?;
                    trace_out(inner, o.id, p)
                }
                k if k.is_port() => None,
                _ => Some((p, src.port.clone())),
            }
        }
        fn trace_in(d: &Diagram, inport: u32, path: &[u32]) -> Vec<(Vec<u32>, String)> {
            let mut v = vec![];
            for w in d.wires.iter().filter(|w| w.a == PortRef::new(inport, "y")) {
                let Some(b) = d.block(w.b.block) else { continue };
                let mut p = path.to_vec();
                p.push(b.id);
                match &b.kind {
                    BKind::Subsystem { inner, .. } => {
                        if let Some(i) = inner.blocks.iter().find(|x| x.kind == BKind::Inport && x.name == w.b.port) {
                            v.extend(trace_in(inner, i.id, &p));
                        }
                    }
                    k if k.is_port() => {}
                    _ => v.push((p, w.b.port.clone())),
                }
            }
            v
        }
        let mut v = vec![];
        for s in &self.blocks {
            let BKind::Subsystem { inner, .. } = &s.kind else { continue };
            for p in &inner.blocks {
                let name = format!("{}.{}", s.name, p.name);
                match p.kind {
                    BKind::Outport => {
                        if let Some((path, port)) = trace_out(inner, p.id, vec![s.id]) {
                            v.push((path, port, name));
                        }
                    }
                    BKind::Inport => {
                        let leaves = trace_in(inner, p.id, &[s.id]);
                        if let [(path, port)] = &leaves[..] {
                            v.push((path.clone(), port.clone(), name));
                        }
                    }
                    _ => {}
                }
            }
        }
        v
    }

    /// The flattened diagram and, for the signals wired to top-level Scopes, the name each gets in
    /// the flattened diagram → the name it has on the canvas ("Car_Car.v" → "Car.Speed"), so Scope
    /// traces, Julia probes and legends read as the canvas does.
    pub fn flat_names(&self) -> (Diagram, HashMap<String, String>) {
        let (flat, _) = self.flatten();
        let mut map = HashMap::new();
        for b in self.blocks.iter().filter(|b| b.kind.btype() == BType::Scope) {
            for p in b.kind.ports() {
                let port = PortRef::new(b.id, &p.name);
                if let (Some(top), Some(fl)) = (self.source_of(&port), flat.source_of(&port)) {
                    let (t, f) = (self.signal_name(top), flat.signal_name(fl));
                    if t != f {
                        map.insert(f, t);
                    }
                }
            }
        }
        (flat, map)
    }

    /// Replace subsystem `s` by its blocks (Ungroup; also how [`flatten`](Self::flatten) works). The
    /// wires through its ports join their two sides. Names get the subsystem's name in front when
    /// `prefix` (or when taken). Returns (id inside the subsystem, new id) of each block.
    pub fn expand(&mut self, s: u32, prefix: bool) -> Vec<(u32, u32)> {
        // a mask's parameter values go into the blocks under it, which then stand on their own
        if let Some(BKind::Subsystem { inner, mask: Some(m) }) = self.block_mut(s).map(|b| &mut b.kind) {
            m.release(inner);
        }
        self.unpack(s, prefix)
    }

    /// [`expand`](Self::expand) with the blocks as they are: the masks' values are in them already.
    fn unpack(&mut self, s: u32, prefix: bool) -> Vec<(u32, u32)> {
        let Some(sb) = self.block(s).cloned() else { return vec![] };
        let BKind::Subsystem { inner, .. } = sb.kind else { return vec![] };
        let (mut minx, mut miny) = (f32::MAX, f32::MAX);
        for b in inner.blocks.iter().filter(|b| !b.kind.is_port()) {
            minx = minx.min(b.pos[0]);
            miny = miny.min(b.pos[1]);
        }
        let off = if minx == f32::MAX { [0.0, 0.0] } else { [sb.pos[0] - minx, sb.pos[1] - miny] };
        let mut idmap: HashMap<u32, u32> = HashMap::new();
        let mut out = vec![];
        for b in inner.blocks.iter().filter(|b| !b.kind.is_port()) {
            // (a block named like its subsystem keeps the name: "Car" in subsystem "Car" stays "Car")
            let mut name = if prefix && b.name != sb.name { format!("{}_{}", sb.name, b.name) } else { b.name.clone() };
            if !builder::valid_name(&name) {
                // too long for MuJoCo/Julia names: a shorter unique one
                name = format!("{}_{s}", b.name);
                if !builder::valid_name(&name) {
                    name = format!("B{s}_{}", b.id);
                }
            }
            // the subsystem itself goes away: its name is free
            let taken = |d: &Diagram, n: &str| d.blocks.iter().any(|x| x.id != s && x.name == n);
            if taken(self, &name) {
                let base = if prefix { name.clone() } else { format!("{}_{}", sb.name, b.name) };
                name = (1..).map(|i| if i == 1 { base.clone() } else { format!("{base}_{i}") }).find(|n| !taken(self, n)).unwrap();
            }
            let nid = self.add_named(&name, b.kind.clone(), [b.pos[0] + off[0], b.pos[1] + off[1]]);
            if let Some(nb) = self.block_mut(nid) {
                (nb.exprs, nb.flip, nb.unit, nb.size) = (b.exprs.clone(), b.flip, b.unit.clone(), b.size);
            }
            idmap.insert(b.id, nid);
            out.push((b.id, nid));
        }
        let map = |r: &PortRef| idmap.get(&r.block).map(|&id| PortRef::new(id, &r.port));
        let mut new_wires = vec![];
        for w in &inner.wires {
            if let (Some(a), Some(b)) = (map(&w.a), map(&w.b)) {
                new_wires.push(w.moved(a, b, off));
            }
        }
        // The block output that drives a port, followed through ports wired straight to each other and through
        // wires from the subsystem's own outputs back to its inputs (a feedback around it).
        let port_in = |name: &str| self.wires.iter().find(|w| w.b.block == s && w.b.port == name).map(|w| &w.a);
        let source = |start: &PortRef| -> Option<PortRef> {
            // (a source outside, or the port `u` of an Outport or `y` of an Inport inside)
            let (mut r, mut inside) = (start.clone(), true);
            for _ in 0..=2 * inner.blocks.len() + 1 {
                if inside {
                    if let Some(m) = map(&r) {
                        return Some(m);
                    }
                    let p = inner.block(r.block).filter(|b| b.kind == BKind::Inport)?;
                    (r, inside) = (port_in(&p.name)?.clone(), false);
                } else if r.block != s {
                    return Some(r);
                } else {
                    let o = inner.blocks.iter().find(|b| b.kind == BKind::Outport && b.name == r.port)?;
                    (r, inside) = (inner.source_of(&PortRef::new(o.id, "u"))?.clone(), true);
                }
            }
            None // ports that only feed each other
        };
        for p in inner.blocks.iter().filter(|b| b.kind == BKind::Inport) {
            let me = PortRef::new(p.id, "y");
            let Some(src) = source(&me) else { continue };
            for dst in inner.wires.iter().filter(|w| w.a == me).filter_map(|w| map(&w.b)) {
                new_wires.push(Wire::new(src.clone(), dst));
            }
        }
        for p in inner.blocks.iter().filter(|b| b.kind == BKind::Outport) {
            let Some(src) = inner.source_of(&PortRef::new(p.id, "u")).and_then(&source) else { continue };
            for w in self.wires.iter().filter(|w| w.a.block == s && w.a.port == p.name && w.b.block != s) {
                new_wires.push(Wire::new(src.clone(), w.b.clone()));
            }
        }
        // what meets at a Connection Port coincides, also across ports wired to each other inside or outside
        let conn: Vec<&Block> = inner.blocks.iter().filter(|b| matches!(b.kind, BKind::ConnPort { .. })).collect();
        let mut seen = vec![false; conn.len()];
        for first in 0..conn.len() {
            let (mut ends, mut todo) = (Vec::<PortRef>::new(), vec![first]);
            while let Some(k) = todo.pop() {
                if std::mem::replace(&mut seen[k], true) {
                    continue;
                }
                let (me, outer) = (PortRef::new(conn[k].id, "F"), PortRef::new(s, &conn[k].name));
                for r in inner.wires.iter().filter_map(|w| if w.a == me { Some(&w.b) } else if w.b == me { Some(&w.a) } else { None }) {
                    match conn.iter().position(|c| c.id == r.block) {
                        Some(j) => todo.push(j),
                        None => ends.extend(map(r)),
                    }
                }
                for r in self.wires.iter().filter_map(|w| if w.a == outer { Some(&w.b) } else if w.b == outer { Some(&w.a) } else { None }) {
                    match conn.iter().position(|c| r.block == s && c.name == r.port) {
                        Some(j) => todo.push(j),
                        None => ends.push(r.clone()),
                    }
                }
            }
            // join them all to the first
            if let Some((first, rest)) = ends.split_first() {
                for e in rest {
                    new_wires.push(Wire::new(first.clone(), e.clone()));
                }
            }
        }
        self.remove(s);
        self.wires.extend(new_wires);
        out
    }

    /// A new Inport / Outport's name for the signal at `r` (a block port in this diagram):
    /// "<block>_<port>" when that is a valid, free block name, else the usual In1 / Out1.
    fn port_name_for(&self, r: &PortRef, t: BType) -> String {
        let name = self.block(r.block).map(|b| format!("{}_{}", b.name, r.port)).unwrap_or_default();
        if builder::valid_name(&name) && self.by_name(&name).is_none() {
            name
        } else {
            self.fresh_name(t)
        }
    }

    /// Put blocks `ids` into a new subsystem (Group). Wires that cross its boundary go through new
    /// Inport, Outport and Connection Port blocks, so the subsystem shows them as ports. Returns the
    /// subsystem's id.
    pub fn group(&mut self, ids: &[u32]) -> Result<u32, String> {
        let set: Vec<u32> = ids.iter().copied().filter(|id| self.block(*id).is_some()).collect();
        if set.is_empty() {
            return Err("select the blocks to group first".into());
        }
        let inside = |r: &PortRef| set.contains(&r.block);
        let (mut lo, mut hi) = ([f32::MAX; 2], [f32::MIN; 2]);
        for b in self.blocks.iter().filter(|b| set.contains(&b.id)) {
            lo = [lo[0].min(b.pos[0]), lo[1].min(b.pos[1])];
            hi = [hi[0].max(b.pos[0] + b.width()), hi[1].max(b.pos[1] + b.height())];
        }
        let shift = [180.0 - lo[0], 60.0 - lo[1]];
        let mut inner = Diagram { blocks: vec![], wires: vec![], next_id: 1, gravity: self.gravity,
                                  stop_time: self.stop_time, timestep: self.timestep, integrator: self.integrator, card: None,
                                  params: vec![], io_names: BTreeMap::new(), scope_styles: BTreeMap::new(),
                                  arduino: ArduinoCfg::default() };
        let mut idmap: HashMap<u32, u32> = HashMap::new();
        for b in self.blocks.iter().filter(|b| set.contains(&b.id)) {
            let nid = inner.add_named(&b.name, b.kind.clone(), [b.pos[0] + shift[0], b.pos[1] + shift[1]]);
            // the typed expressions and the mirroring go along
            let nb = inner.block_mut(nid).unwrap();
            (nb.exprs, nb.flip, nb.unit, nb.size) = (b.exprs.clone(), b.flip, b.unit.clone(), b.size);
            idmap.insert(b.id, nid);
        }
        let m = |r: &PortRef| PortRef::new(idmap[&r.block], &r.port);
        // (port name, outside end, the outside end is the signal source / frame)
        let mut outer: Vec<(String, PortRef, bool)> = vec![];
        let mut ins: Vec<(PortRef, u32)> = vec![];
        let mut outs: Vec<(PortRef, u32)> = vec![];
        let mut conns: Vec<(PortRef, u32)> = vec![];
        let mut conn_outside: Vec<(PortRef, u32)> = vec![];
        let (x_in, x_out) = (20.0, hi[0] + shift[0] + 120.0);
        let mut y_next = [f32::MIN; 2];
        let mut place = |side: usize, y: f32| -> [f32; 2] {
            let y = y.max(y_next[side]);
            y_next[side] = y + 80.0;
            [if side == 0 { x_in } else { x_out }, y]
        };
        for w in &self.wires {
            let frame = self.port(&w.a).is_some_and(|p| matches!(p.kind, PortKind::Frame | PortKind::Elec));
            let elec = self.port(&w.a).is_some_and(|p| p.kind == PortKind::Elec);
            match (inside(&w.a), inside(&w.b)) {
                (true, true) => inner.wires.push(w.moved(m(&w.a), m(&w.b), shift)),
                (false, false) => {}
                (a_in, _) if frame => {
                    let (ir, or) = if a_in { (&w.a, &w.b) } else { (&w.b, &w.a) };
                    let r = m(ir);
                    // an outside frame already brought in (e.g. one World for two blocks): the same
                    // Connection Port, as Simulink shares one port per source (F147)
                    if let Some(&(_, id)) = conn_outside.iter().find(|(o, _)| *o == *or) {
                        if !conns.iter().any(|(k, i)| *k == r && *i == id) {
                            inner.wires.push(Wire::new(r.clone(), PortRef::new(id, "F")));
                            conns.push((r, id));
                        }
                        continue;
                    }
                    let pid = match conns.iter().find(|(k, _)| *k == r) {
                        Some((_, id)) => *id,
                        None => {
                            let y = inner.block(r.block).map(|b| b.pos[1]).unwrap_or(60.0);
                            let name = inner.fresh_name(BType::ConnPort);
                            let id = inner.add_named(&name, BKind::ConnPort { right: false, elec }, place(0, y));
                            inner.wires.push(Wire::new(r.clone(), PortRef::new(id, "F")));
                            conns.push((r, id));
                            id
                        }
                    };
                    outer.push((inner.block(pid).unwrap().name.clone(), or.clone(), true));
                    conn_outside.push((or.clone(), pid));
                }
                (false, true) => {
                    let pid = match ins.iter().find(|(k, _)| *k == w.a) {
                        Some((_, id)) => *id,
                        None => {
                            let y = inner.block(idmap[&w.b.block]).map(|b| b.pos[1]).unwrap_or(60.0);
                            // named after where it goes (Hinge_t), else In1 (F208)
                            let name = inner.port_name_for(&m(&w.b), BType::Inport);
                            let id = inner.add_named(&name, BKind::Inport, place(0, y));
                            outer.push((name, w.a.clone(), true));
                            ins.push((w.a.clone(), id));
                            id
                        }
                    };
                    inner.wires.push(Wire::new(PortRef::new(pid, "y"), m(&w.b)));
                }
                (true, false) => {
                    let r = m(&w.a);
                    let pid = match outs.iter().find(|(k, _)| *k == r) {
                        Some((_, id)) => *id,
                        None => {
                            let y = inner.block(r.block).map(|b| b.pos[1]).unwrap_or(60.0);
                            // named after the signal it carries (Pivot_q), else Out1 (F208)
                            let name = inner.port_name_for(&r, BType::Outport);
                            let id = inner.add_named(&name, BKind::Outport, place(1, y));
                            inner.wires.push(Wire::new(r.clone(), PortRef::new(id, "u")));
                            outs.push((r, id));
                            id
                        }
                    };
                    outer.push((inner.block(pid).unwrap().name.clone(), w.b.clone(), false));
                }
            }
        }
        self.blocks.retain(|b| !set.contains(&b.id));
        self.wires.retain(|w| !inside(&w.a) && !inside(&w.b));
        let name = self.fresh_name(BType::Subsystem);
        let sid = self.add_named(&name, BKind::Subsystem { inner, mask: None }, lo);
        for (port, end, src_outside) in outer {
            let me = PortRef::new(sid, &port);
            let frame = self.port(&end).is_some_and(|p| matches!(p.kind, PortKind::Frame | PortKind::Elec));
            self.wires.push(if frame || src_outside { Wire::new(end, me) } else { Wire::new(me, end) });
        }
        Ok(sid)
    }
}

// =====================================================================================
// Masks (Simulink-style): a subsystem shown as one block with its own icon and parameters
// =====================================================================================

/// A mask on a subsystem, as in Simulink: the block shows `icon` instead of its contents, and its
/// parameters are edited in one dialog. Each parameter is *promoted* to fields of blocks inside the
/// subsystem (like Simulink's promoted parameters): its value is written into them before the model
/// is built, so the blocks under the mask always use the mask's values.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Mask {
    /// text drawn on the block (several lines allowed); `{name}` shows the value of parameter `name`.
    /// Empty: the parameters are listed.
    #[serde(default)]
    pub icon: String,
    /// help text shown at the top of the parameter dialog
    #[serde(default)]
    pub description: String,
    #[serde(default)]
    pub params: Vec<MaskParam>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MaskParam {
    /// variable name (letters, digits, _), used in the icon as `{name}`
    pub name: String,
    /// the label in the dialog, e.g. "Pendulum mass"
    #[serde(default)]
    pub prompt: String,
    #[serde(default)]
    pub unit: String,
    pub value: f64,
    /// the block fields that take this value
    #[serde(default)]
    pub targets: Vec<MaskTarget>,
    /// a model parameter derived from the ones above it (`sqrt(k/m)`, WP44/F282): `value` follows
    /// it. Left out of the file when empty, so older files are unchanged.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub expr: String,
}

/// A field of a block inside the subsystem: `block` is its name, `field` a key from
/// [`mask_fields`] (e.g. `mass`, `t[2]`, `kp`), or `@p` for parameter `p` of a masked subsystem inside.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MaskTarget {
    pub block: String,
    pub field: String,
}

/// A numeric field of a block that a mask parameter can be promoted to.
#[derive(Clone, Debug, PartialEq)]
pub struct FieldInfo {
    pub key: String,
    pub label: String,
    pub unit: String,
}

/// The numeric parameters of a block (keys for [`get_field`] / [`set_field`]), with the labels and
/// units of its parameter panel. For a masked subsystem: its mask parameters (`@name`).
pub fn mask_fields(kind: &BKind) -> Vec<FieldInfo> {
    let f = |key: &str, label: &str, unit: &str| FieldInfo { key: key.into(), label: label.into(), unit: unit.into() };
    let xyz = ["x", "y", "z"];
    match kind {
        BKind::Transform { .. } => {
            let mut v: Vec<FieldInfo> = (0..3).map(|i| f(&format!("t[{i}]"), &format!("Translation {}", xyz[i]), "m")).collect();
            v.push(f("angle", "Rotation angle", "°"));
            v
        }
        BKind::Solid { shape, inertia, .. } => {
            let mut v: Vec<FieldInfo> = shape.dims().iter().enumerate().map(|(i, d)| f(&format!("size[{i}]"), d, "m")).collect();
            v.push(f("mass", "Mass", "kg"));
            if let Inertia::Custom(_) = inertia {
                for (i, n) in ["Ixx", "Iyy", "Izz"].iter().enumerate() {
                    v.push(f(&format!("inertia.Custom[{i}]"), n, "kg·m²"));
                }
            }
            v
        }
        BKind::Revolute(j) | BKind::Prismatic(j) => {
            let rev = matches!(kind, BKind::Revolute(_));
            let (pu, vu, ku, cu, fu) = if rev { ("°", "°/s", "N·m/rad", "N·m·s/rad", "N·m") } else { ("m", "m/s", "N/m", "N·s/m", "N") };
            let mut v = vec![f("k", "Spring stiffness", ku), f("c", "Damping", cu), f("q_eq", "Spring equilibrium", pu),
                             f("q0", "Initial position", pu), f("v0", "Initial velocity", vu), f("friction", "Coulomb friction", fu)];
            // the fields the dialog shows only when they are on (F168)
            if j.limited {
                v.push(f("range[0]", "Range from", pu));
                v.push(f("range[1]", "Range to", pu));
            }
            if !rev {
                v.push(f("track", "Track ends at ±", pu));
            }
            if j.actuated && j.force_limit.is_some() {
                v.push(f("force_limit", if rev { "Torque limit" } else { "Force limit" }, fu));
            }
            v
        }
        BKind::Spherical { .. } => vec![f("c", "Damping", "N·m·s/rad")],
        BKind::SpringDamper { .. } => vec![f("k", "Stiffness", "N/m"), f("c", "Damping", "N·s/m"), f("l0", "Rest length", "m")],
        BKind::Constant { .. } => vec![f("v", "Value", "")],
        BKind::Step { .. } => vec![f("t0", "Step time", "s"), f("y0", "Initial value", ""), f("y1", "Final value", "")],
        BKind::Sine { .. } => vec![f("amp", "Amplitude", ""), f("freq", "Frequency", "Hz"), f("phase", "Phase", "°"), f("bias", "Bias", "")],
        BKind::Ramp { .. } => vec![f("t0", "Start time", "s"), f("slope", "Slope", "/s")],
        BKind::SigGen { .. } => vec![f("amp", "Amplitude", ""), f("freq", "Frequency", "Hz"), f("bias", "Bias", "")],
        BKind::VoltageSource { input: false, .. } => vec![f("value", "Voltage", "V")],
        BKind::CurrentSource { input: false, .. } => vec![f("value", "Current", "A")],
        BKind::Gain { .. } => vec![f("k", "Gain k", "")],
        BKind::Pid { .. } => vec![f("kp", "Proportional Kp", ""), f("ki", "Integral Ki", ""), f("kd", "Derivative Kd", ""),
                                  f("n", "Filter coefficient N", "rad/s"), f("lo", "Output lower limit", ""), f("hi", "Output upper limit", "")],
        BKind::Integrator { .. } => vec![f("x0", "Initial condition", "")],
        BKind::TransferFcn { num, den } => {
            let mut v: Vec<FieldInfo> = (0..num.len()).map(|i| f(&format!("num[{i}]"), &format!("Numerator coefficient {}", i + 1), "")).collect();
            v.extend((0..den.len()).map(|i| f(&format!("den[{i}]"), &format!("Denominator coefficient {}", i + 1), "")));
            v
        }
        BKind::StopSim { .. } => vec![f("limit", "Limit", "")],
        BKind::Saturation { .. } => vec![f("lo", "Lower limit", ""), f("hi", "Upper limit", "")],
        BKind::Relay { .. } => vec![f("on", "Switch-on point", ""), f("off", "Switch-off point", ""), f("y_on", "Output when on", ""),
                                    f("y_off", "Output when off", "")],
        BKind::LeadLag { .. } => vec![f("k", "Gain k", ""), f("z", "Zero z", "rad/s"), f("p", "Pole p", "rad/s")],
        BKind::Resistor { .. } => vec![f("r", "Resistance", "Ω")],
        BKind::Capacitor { .. } => vec![f("c", "Capacitance", "F"), f("v0", "Initial voltage", "V")],
        BKind::Inductor { .. } => vec![f("l", "Inductance", "H"), f("i0", "Initial current", "A")],
        BKind::EmConverter { .. } => vec![f("k", "Constant K", "V·s/rad")],
        BKind::ArduinoMotor { .. } => vec![f("supply", "Supply voltage", "V")],
        BKind::StateFeedback { k, .. } => {
            let mut v = vec![f("nbar", "Reference gain N", "")];
            v.extend((0..k.len()).map(|i| f(&format!("k[{i}]"), &format!("Gain k{}", i + 1), "")));
            v
        }
        BKind::Mpc(m) => {
            let mut v = vec![f("ts", "Sample time", "s"), f("q", "Tracking weight Q", ""), f("r", "Move weight R", ""),
                             f("lo", "Input lower limit", ""), f("hi", "Input upper limit", "")];
            v.extend((0..m.num.len()).map(|i| f(&format!("num[{i}]"), &format!("Model numerator coefficient {}", i + 1), "")));
            v.extend((0..m.den.len()).map(|i| f(&format!("den[{i}]"), &format!("Model denominator coefficient {}", i + 1), "")));
            v
        }
        BKind::StateMpc(m) => {
            let mut v = vec![f("ts", "Sample time", "s"), f("r", "Input weight r", ""), f("rd", "Move weight rd", ""),
                             f("lo", "Input lower limit", ""), f("hi", "Input upper limit", ""), f("margin", "Tube: limit tightening", ""),
                             f("rho", "Tube: feedback weight factor ρ", "")];
            let n = m.b.len();
            v.extend((0..m.q.len()).map(|i| f(&format!("q[{i}]"), &format!("State weight q{}", i + 1), "")));
            v.extend((0..m.a.len()).map(|i| f(&format!("a[{i}]"), &format!("Model A{}{}", i / n.max(1) + 1, i % n.max(1) + 1), "")));
            v.extend((0..n).map(|i| f(&format!("b[{i}]"), &format!("Model B{}", i + 1), "")));
            v
        }
        BKind::Subsystem { mask: Some(m), .. } => m.params.iter()
            .map(|p| f(&format!("@{}", p.name), if p.prompt.is_empty() { &p.name } else { &p.prompt }, &p.unit)).collect(),
        _ => vec![],
    }
}

/// What changed between two runs of a model: "Kd.k 0 → 0.05" per changed numeric field of a
/// top-level block (matched by id), then the stop time and time step.
pub fn field_diff(old: &Diagram, new: &Diagram) -> Vec<String> {
    let f = crate::core::fmt;
    let mut out = vec![];
    // the model parameters that changed come first (F225): "b 150 → 75 N·s/m"; the fields whose
    // expression uses one follow it and are not listed
    let mut moved: Vec<&str> = vec![];
    for p in &new.params {
        if let Some(q) = old.params.iter().find(|q| q.name == p.name) {
            if q.value != p.value {
                let u = match p.unit.as_str() { "" => String::new(), "°" => "°".into(), u => format!(" {u}") };
                out.push(format!("{} {} → {}{u}", p.name, f(q.value), f(p.value)));
                moved.push(&p.name);
            }
        }
    }
    for b in &new.blocks {
        let Some(a) = old.blocks.iter().find(|a| a.id == b.id) else { continue };
        for fi in mask_fields(&b.kind) {
            let follows = b.exprs.get(&fi.label).is_some_and(|e| expr_names(e).iter().any(|n| moved.contains(&n.as_str())));
            if follows {
                continue;
            }
            if let (Some(x), Some(y)) = (get_field(&a.kind, &fi.key), get_field(&b.kind, &fi.key)) {
                if x != y {
                    // the panel's symbol ("Gain K" → "K"), or its whole label when it has none
                    let label = shown_label(&fi.label);
                    let sym = label.rsplit(' ').next().filter(|w| w.chars().count() <= 3 && label.contains(' '))
                        .unwrap_or(&label);
                    let u = match fi.unit.as_str() { "" => String::new(), "°" => "°".into(), u => format!(" {u}") };
                    out.push(format!("{}: {sym} {} → {}{u}", b.name, f(x), f(y)));
                }
            }
        }
    }
    if old.stop_time != new.stop_time {
        out.push(format!("stop time {} → {} s", f(old.stop_time), f(new.stop_time)));
    }
    if old.timestep != new.timestep {
        out.push(format!("step {} → {} s", f(old.timestep), f(new.timestep)));
    }
    out
}

/// The Scopes' name of run `n`: "run 2 · Kd: k 0 → 0.05" (at most two changes, then "…").
pub fn run_label(n: u32, changes: &[String]) -> String {
    if changes.is_empty() {
        return format!("run {n}");
    }
    let more = if changes.len() > 2 { ", …" } else { "" };
    format!("run {n} · {}{more}", changes.iter().take(2).cloned().collect::<Vec<_>>().join(", "))
}

/// A field expression that does not evaluate: the block ids from the top down to its block, the
/// message (with the subsystem path, "Car/Engine: Gain k = …"), and whether it is under a mask (the
/// mask's own check reports those).
#[derive(Clone, Debug)]
struct ExprErr {
    path: Vec<u32>,
    msg: String,
    masked: bool,
}

/// Evaluate the field expressions in `d` that name a value (not only pi and e) with `vars`, and
/// write them into their fields; a masked subsystem's blocks get its parameters first (they win).
/// Returns what does not evaluate; `changes` gets every field whose value changed. `pre` is the
/// subsystem path of `d` ("Car/"), `ids` its block ids.
fn eval_exprs_in(d: &mut Diagram, vars: &[(String, f64)], pre: &str, ids: &[u32], changes: &mut Vec<String>) -> Vec<ExprErr> {
    let mut errors = vec![];
    for b in d.blocks.iter_mut() {
        let name = b.name.clone();
        let mut path = ids.to_vec();
        path.push(b.id);
        if let BKind::Subsystem { inner, mask } = &mut b.kind {
            match mask {
                Some(m) => {
                    let (e, _) = m.apply_split_with(inner, vars);
                    errors.extend(e.into_iter().map(|x| ExprErr { path: path.clone(), msg: format!("{pre}{name}: {x}"), masked: true }));
                    // nested subsystems: the mask's names and the outer ones
                    let mut inner_vars = m.vars();
                    inner_vars.extend(vars.iter().cloned());
                    let sub = format!("{pre}{name}/");
                    for nb in inner.blocks.iter_mut().filter(|x| matches!(x.kind, BKind::Subsystem { .. })) {
                        let mut one = Diagram { blocks: vec![nb.clone()], ..Default::default() };
                        errors.extend(eval_exprs_in(&mut one, &inner_vars, &sub, &path, changes).into_iter()
                            .map(|mut x| { x.masked = true; x }));
                        *nb = one.blocks.remove(0);
                    }
                }
                None => errors.extend(eval_exprs_in(inner, vars, &format!("{pre}{name}/"), &path, changes)),
            }
            continue;
        }
        if b.exprs.is_empty() {
            continue;
        }
        let fields = mask_fields(&b.kind);
        for (label, text) in &b.exprs {
            if !names_value(text, vars) {
                continue;
            }
            let Some(fi) = fields.iter().find(|f| f.label == *label) else { continue };
            match eval_expr_with(text, vars) {
                Ok(v) => {
                    let old = get_field(&b.kind, &fi.key);
                    if set_field(&mut b.kind, &fi.key, v) {
                        if let Some(o) = old.filter(|o| (o - v).abs() > 1e-12 * v.abs().max(1.0)) {
                            changes.push(format!("{pre}{} {label} {} → {} from {text}", b.name, crate::core::fmt_num(o), crate::core::fmt_num(v)));
                        }
                    }
                }
                Err(e) => errors.push(ExprErr { path: path.clone(), msg: format!("{pre}{}: {} = '{text}': {e}", b.name, label), masked: false }),
            }
        }
    }
    errors
}

/// Every name used in a field expression anywhere in `d`.
fn collect_expr_names(d: &Diagram, out: &mut BTreeSet<String>) {
    for b in &d.blocks {
        for e in b.exprs.values() {
            out.extend(expr_names(e));
        }
        if let BKind::Subsystem { inner, mask } = &b.kind {
            collect_expr_names(inner, out);
            out.extend(mask.iter().flat_map(|m| &m.params).flat_map(|p| expr_names(&p.expr)));
        }
    }
}

/// The names the field expressions in `d` take from outside it: a masked subsystem's own parameters are not.
fn free_expr_names(d: &Diagram, out: &mut BTreeSet<String>) {
    for b in &d.blocks {
        out.extend(b.exprs.values().flat_map(|e| expr_names(e)));
        if let BKind::Subsystem { inner, mask } = &b.kind {
            let mut v = BTreeSet::new();
            free_expr_names(inner, &mut v);
            let own = |n: &String| mask.as_ref().is_some_and(|m| m.params.iter().any(|p| p.name == *n));
            out.extend(v.into_iter().filter(|n| !own(n)));
        }
    }
}

/// Walk a field key (`a.b[2]`) into the JSON form of a block.
fn field_ptr<'a>(v: &'a mut serde_json::Value, key: &str) -> Option<&'a mut serde_json::Value> {
    let mut cur = v;
    for seg in key.split('.') {
        let (name, idx) = match seg.find('[') {
            Some(i) => (&seg[..i], Some(seg[i + 1..].trim_end_matches(']').parse::<usize>().ok()?)),
            None => (seg, None),
        };
        cur = cur.get_mut(name)?;
        if let Some(i) = idx {
            cur = cur.get_mut(i)?;
        }
    }
    Some(cur)
}

/// The value of a numeric block field (see [`mask_fields`]).
pub fn get_field(kind: &BKind, key: &str) -> Option<f64> {
    if let (Some(p), BKind::Subsystem { mask: Some(m), .. }) = (key.strip_prefix('@'), kind) {
        return m.params.iter().find(|q| q.name == p).map(|q| q.value);
    }
    if !mask_fields(kind).iter().any(|f| f.key == key) {
        return None;
    }
    let mut v = serde_json::to_value(kind).ok()?;
    // the JSON form leaves out a field that is zero (friction, bias, range): there it is 0 (bug hunt B10)
    field_ptr(&mut v, key).map_or(Some(0.0), |x| x.as_f64())
}

/// Set a numeric block field; false if the block has no such field.
pub fn set_field(kind: &mut BKind, key: &str, value: f64) -> bool {
    if !value.is_finite() || !mask_fields(kind).iter().any(|f| f.key == key) {
        return false;
    }
    if let (Some(p), BKind::Subsystem { mask: Some(m), inner }) = (key.strip_prefix('@'), &mut *kind) {
        let Some(q) = m.params.iter_mut().find(|q| q.name == p) else { return false };
        q.value = value;
        // nested masks pass the value on at once (so looking under them shows it)
        m.apply(inner);
        return true;
    }
    let Ok(mut v) = serde_json::to_value(&*kind) else { return false };
    // a field the JSON form leaves out while it is zero (friction, range) is created first
    if let Some(obj) = v.as_object_mut() {
        if !key.contains('.') {
            let (name, idx) = match key.find('[') {
                Some(i) => (&key[..i], key[i + 1..].trim_end_matches(']').parse::<usize>().ok()),
                None => (key, None),
            };
            if !obj.contains_key(name) {
                let z = match idx { Some(i) => serde_json::Value::from(vec![0.0; (i + 1).max(2)]), None => serde_json::Value::from(0.0) };
                obj.insert(name.to_string(), z);
            }
        }
    }
    let Some(slot) = field_ptr(&mut v, key) else { return false };
    *slot = serde_json::Value::from(value);
    match serde_json::from_value::<BKind>(v) {
        Ok(k) => {
            *kind = k;
            true
        }
        Err(_) => false,
    }
}

impl Mask {
    /// The parameters as named values for [`eval_expr_with`].
    pub fn vars(&self) -> Vec<(String, f64)> {
        self.params.iter().map(|p| (p.name.clone(), p.value)).collect()
    }

    /// Write the parameter values into the blocks they are promoted to, then evaluate the inner
    /// blocks' field expressions that use a parameter (`-L/2`, F146). Returns the problems (a block
    /// or field that no longer exists, an expression that does not evaluate).
    pub fn apply(&self, inner: &mut Diagram) -> Vec<String> {
        let (mut e, w) = self.apply_split(inner);
        e.extend(w);
        e
    }

    /// [`apply`](Self::apply), with the expressions that do not evaluate (errors: the model would
    /// run with the old value, F169) apart from the other problems (warnings).
    pub fn apply_split(&self, inner: &mut Diagram) -> (Vec<String>, Vec<String>) {
        self.apply_split_with(inner, &[])
    }

    /// [`apply_split`](Self::apply_split) where the expressions may also use `outer`, the model
    /// parameters (F225; the mask's own parameters win over an outer one of the same name).
    pub fn apply_split_with(&self, inner: &mut Diagram, outer: &[(String, f64)]) -> (Vec<String>, Vec<String>) {
        let mut errors = vec![];
        let mut problems = vec![];
        for p in &self.params {
            for t in &p.targets {
                let ok = match inner.blocks.iter_mut().find(|b| b.name == t.block) {
                    Some(b) => set_field(&mut b.kind, &t.field, p.value),
                    None => false,
                };
                if !ok {
                    problems.push(format!("mask parameter {} is promoted to {}.{}, which does not exist", p.name, t.block, t.field));
                }
            }
        }
        if self.params.is_empty() && outer.is_empty() {
            return (errors, problems);
        }
        let mut vars = self.vars();
        vars.extend(outer.iter().cloned());
        for b in inner.blocks.iter_mut() {
            if b.exprs.is_empty() {
                continue;
            }
            let fields = mask_fields(&b.kind);
            for (label, text) in &b.exprs {
                // only expressions that name something other than pi and e
                if !names_value(text, &vars) {
                    continue;
                }
                let Some(fi) = fields.iter().find(|f| f.label == *label) else {
                    problems.push(format!("{}.{label} = '{text}' is not applied: this field cannot take a mask expression", b.name));
                    continue;
                };
                let promoted = self.params.iter().any(|p| p.targets.iter().any(|t| t.block == b.name && t.field == fi.key));
                if promoted {
                    problems.push(format!("{}.{} is both promoted to a mask parameter and the expression '{text}': \
                                           use one or the other", b.name, label));
                    continue;
                }
                match eval_expr_with(text, &vars) {
                    Ok(v) => {
                        set_field(&mut b.kind, &fi.key, v);
                    }
                    Err(e) => errors.push(format!("{}: {} = '{text}': {e}", b.name, label)),
                }
            }
        }
        (errors, problems)
    }

    /// Before the mask goes away (Ungroup, Remove mask): the blocks under it keep its values, and the
    /// expressions that use its parameters go, or a model parameter of the same name would change them.
    pub fn release(&self, inner: &mut Diagram) {
        fn drop_exprs(d: &mut Diagram, names: &[&str]) {
            for b in d.blocks.iter_mut() {
                b.exprs.retain(|_, e| !expr_names(e).iter().any(|n| names.contains(&n.as_str())));
                if let BKind::Subsystem { inner, mask } = &mut b.kind {
                    // (a mask further in with a parameter of that name keeps its own)
                    let own: Vec<&str> = mask.iter().flat_map(|m| &m.params).map(|p| p.name.as_str()).collect();
                    let left: Vec<&str> = names.iter().copied().filter(|n| !own.contains(n)).collect();
                    drop_exprs(inner, &left);
                }
            }
        }
        self.apply(inner);
        drop_exprs(inner, &self.params.iter().map(|p| p.name.as_str()).collect::<Vec<_>>());
    }

    /// The problems [`apply`](Self::apply) would report, and invalid or repeated names.
    pub fn problems(&self, inner: &Diagram) -> Vec<String> {
        let (mut e, w) = self.problems_split(inner);
        e.extend(w);
        e
    }

    /// [`problems`](Self::problems) as (errors, warnings).
    pub fn problems_split(&self, inner: &Diagram) -> (Vec<String>, Vec<String>) {
        self.problems_split_with(inner, &[])
    }

    /// [`problems_split`](Self::problems_split) with the model parameters `outer` in scope.
    pub fn problems_split_with(&self, inner: &Diagram, outer: &[(String, f64)]) -> (Vec<String>, Vec<String>) {
        let (errors, mut v) = self.apply_split_with(&mut inner.clone(), outer);
        for (i, p) in self.params.iter().enumerate() {
            if !builder::valid_name(&p.name) {
                v.push(format!("mask parameter name '{}' must be letters, digits and _, starting with a letter", p.name));
            } else if self.params[..i].iter().any(|q| q.name == p.name) {
                v.push(format!("two mask parameters are called {}", p.name));
            }
            let in_expr = inner.blocks.iter().any(|b| b.exprs.values().any(|e| expr_names(e).contains(&p.name)));
            if p.targets.is_empty() && !in_expr {
                v.push(format!("mask parameter {} is not promoted to any block field or used in an expression", p.name));
            }
        }
        (errors, v)
    }

    /// After a promoted field was edited under the mask: take its value into the parameter (and
    /// pass it on to the parameter's other fields). Returns true if a parameter changed.
    pub fn pull(&mut self, inner: &mut Diagram, block: &str) -> bool {
        let mut changed = false;
        for p in self.params.iter_mut() {
            for t in p.targets.iter().filter(|t| t.block == block) {
                if let Some(v) = inner.by_name(block).and_then(|b| get_field(&b.kind, &t.field)) {
                    if v != p.value {
                        p.value = v;
                        changed = true;
                    }
                }
            }
        }
        if changed {
            self.apply(inner);
        }
        changed
    }

    /// The text drawn on the block.
    pub fn icon_text(&self) -> String {
        let fmt = |x: f64| {
            let s = format!("{x:.4}");
            let s = s.trim_end_matches('0').trim_end_matches('.');
            if s == "-0" { "0".to_string() } else { s.replacen('-', "−", 1) }
        };
        if self.icon.trim().is_empty() {
            return self.params.iter().map(|p| format!("{} = {}{}", p.name, fmt(p.value),
                if p.unit.is_empty() { String::new() } else { format!(" {}", p.unit) })).collect::<Vec<_>>().join("\n");
        }
        let mut t = self.icon.clone();
        for p in &self.params {
            t = t.replace(&format!("{{{}}}", p.name), &fmt(p.value));
        }
        t
    }

    /// A first mask for a subsystem: one parameter per numeric field of its blocks would be too many,
    /// so it starts empty with the subsystem's name as the icon.
    pub fn new_for(name: &str) -> Mask {
        Mask { icon: name.to_string(), ..Default::default() }
    }
}

impl Diagram {
    /// Problems with the masks of the subsystems here and inside them, for the block at the top.
    pub fn mask_issues(&self) -> Vec<Issue> {
        let mut v = self.param_issues();
        v.extend(self.mask_issues_with(&self.param_vars()));
        v
    }

    /// The model parameters' problems (F225): a bad or repeated name is an error, as is an
    /// expression that uses them and does not evaluate (the model would run with the old value).
    pub fn param_issues(&self) -> Vec<Issue> {
        let mut v = vec![];
        for (i, p) in self.params.iter().enumerate() {
            if !builder::valid_name(&p.name) || p.name == "pi" || p.name == "e" {
                v.push(err(None, format!("model parameter name '{}' must be letters, digits and _, starting with a letter \
                                          (not pi or e)", p.name)));
            } else if self.params[..i].iter().any(|q| q.name == p.name) {
                v.push(err(None, format!("two model parameters are called {}", p.name)));
            }
            if !p.value.is_finite() {
                v.push(err(None, format!("model parameter {} has no finite value", p.name)));
            }
        }
        for e in self.derived_param_errors() {
            v.push(err(None, e));
        }
        if !self.params.is_empty() {
            // only the expressions outside masks: those under a mask are checked with their mask;
            // the issue points at the top-level block and keeps the path to the block (F284)
            for e in eval_exprs_in(&mut self.clone(), &self.param_vars(), "", &[], &mut vec![]).into_iter().filter(|e| !e.masked) {
                let mut i = err(e.path.first().copied(), e.msg);
                i.path = e.path;
                v.push(i);
            }
            let mut used = BTreeSet::new();
            collect_expr_names(self, &mut used);
            // also those another parameter's expression uses
            used.extend(self.params.iter().flat_map(|p| expr_names(&p.expr)));
            for p in &self.params {
                if !used.contains(&p.name) {
                    v.push(warn(None, format!("model parameter {} is not used in any expression", p.name)));
                }
            }
        }
        v
    }

    /// [`mask_issues`](Self::mask_issues) with the model parameters `outer` in scope.
    pub fn mask_issues_with(&self, outer: &[(String, f64)]) -> Vec<Issue> {
        let mut v = vec![];
        for b in &self.blocks {
            if let BKind::Subsystem { inner, mask } = &b.kind {
                if let Some(m) = mask {
                    let (errors, warnings) = m.problems_split_with(inner, outer);
                    for msg in errors {
                        v.push(err(Some(b.id), msg));
                    }
                    for msg in warnings {
                        v.push(warn(Some(b.id), format!("{}: {msg}", b.name)));
                    }
                }
                let mut inner_vars = mask.as_ref().map(|m| m.vars()).unwrap_or_default();
                inner_vars.extend(outer.iter().cloned());
                for mut i in inner.mask_issues_with(&inner_vars) {
                    i.block = Some(b.id);
                    i.msg = format!("{}: {}", b.name, i.msg);
                    v.push(i);
                }
            }
        }
        v
    }

    /// Mask of subsystem block `id` here.
    pub fn mask_of(&self, id: u32) -> Option<&Mask> {
        match &self.block(id)?.kind {
            BKind::Subsystem { mask, .. } => mask.as_ref(),
            _ => None,
        }
    }
}

// =====================================================================================
// Poses
// =====================================================================================

#[derive(Clone, Copy, Debug, PartialEq)]
struct Pose {
    p: [f64; 3],
    /// unit quaternion (w, x, y, z)
    q: [f64; 4],
}

const IDENT: Pose = Pose { p: [0.0; 3], q: [1.0, 0.0, 0.0, 0.0] };

fn qmul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

fn qconj(q: [f64; 4]) -> [f64; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}

fn qrot(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let r = qmul(qmul(q, [0.0, v[0], v[1], v[2]]), qconj(q));
    [r[1], r[2], r[3]]
}

fn qaxis(axis: [f64; 3], angle: f64) -> [f64; 4] {
    let (s, c) = (angle / 2.0).sin_cos();
    [c, axis[0] * s, axis[1] * s, axis[2] * s]
}

impl Pose {
    fn then(&self, b: &Pose) -> Pose {
        let r = qrot(self.q, b.p);
        Pose { p: [self.p[0] + r[0], self.p[1] + r[1], self.p[2] + r[2]], q: qmul(self.q, b.q) }
    }
    fn inverse(&self) -> Pose {
        let qi = qconj(self.q);
        let r = qrot(qi, self.p);
        Pose { p: [-r[0], -r[1], -r[2]], q: qi }
    }
    fn attrs(&self) -> String {
        let mut s = format!("pos=\"{}\"", v3(self.p));
        if (self.q[0] - 1.0).abs() > 1e-12 {
            s += &format!(" quat=\"{} {} {} {}\"", g(self.q[0]), g(self.q[1]), g(self.q[2]), g(self.q[3]));
        }
        s
    }
}

fn g(x: f64) -> String {
    let x = if x.abs() < 1e-12 { 0.0 } else { x };
    format!("{}", (x * 1e9).round() / 1e9)
}

fn v3(v: [f64; 3]) -> String {
    format!("{} {} {}", g(v[0]), g(v[1]), g(v[2]))
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

// =====================================================================================
// Diagnostics
// =====================================================================================

#[derive(Clone, Debug, PartialEq)]
pub struct Issue {
    pub block: Option<u32>,
    pub msg: String,
    pub error: bool,
    /// every block the problem involves (an algebraic loop: all its blocks); `block` is the first
    pub blocks: Vec<u32>,
    /// the block ids from the top down to the block inside subsystems the problem is in (an
    /// expression error, F284): each level outlines its block on that path; empty otherwise
    pub path: Vec<u32>,
}

fn err(block: Option<u32>, msg: impl Into<String>) -> Issue {
    Issue { block, msg: msg.into(), error: true, blocks: block.into_iter().collect(), path: vec![] }
}

fn warn(block: Option<u32>, msg: impl Into<String>) -> Issue {
    Issue { block, msg: msg.into(), error: false, blocks: block.into_iter().collect(), path: vec![] }
}

// =====================================================================================
// Physics: frame network -> MJCF
// =====================================================================================

/// The MuJoCo model of a diagram and where its signals live in it.
#[derive(Clone, Debug)]
pub struct Physics {
    pub xml: String,
    /// (joint block, MuJoCo joint name, initial position, initial velocity) — revolute in rad
    pub joints: Vec<(u32, String, f64, f64)>,
    /// (block, input port, actuator name)
    pub actuators: Vec<(u32, String, String)>,
    /// (block, output port, sensor name, component)
    pub sensors: Vec<(u32, String, String, usize)>,
    /// the joint blocks that close the mechanism's loops: constraints, not joints of the MuJoCo model
    pub loops: Vec<u32>,
    pub warnings: Vec<Issue>,
}

/// A joint's start in a closed mechanism, as assembled: the pose change it makes, its position and
/// its velocity (SI).
type Refs = HashMap<u32, (Pose, f64, f64)>;

#[derive(Clone, Copy)]
enum Edge {
    Rigid(Pose),
    Joint(u32),
}

struct BodyNode {
    parent: usize,
    /// pose relative to the parent body
    pose: Pose,
    /// world pose at the initial (zero) configuration
    world: Pose,
    /// joint block and whether it was traversed from F to B
    joint: Option<(u32, bool)>,
    xml: String,
}

impl Diagram {
    /// Give sensors and actuators wired straight to a subsystem's port that port's name
    /// ([`io_names`](Self::io_names)): in the MJCF and in the I/O lists, so the main window, Julia
    /// and the canvas use one name. A sensor read by several ports, or a name already taken, is left.
    fn rename_io(&self, ph: &mut Physics) {
        if self.io_names.is_empty() {
            return;
        }
        let mut renames: Vec<(String, String)> = vec![];
        for (b, p, sn, _) in &ph.sensors {
            if let Some(new) = self.io_names.get(&(*b, p.clone())) {
                if ph.sensors.iter().filter(|s| s.2 == *sn).count() == 1 {
                    renames.push((sn.clone(), new.clone()));
                }
            }
        }
        for (b, p, an) in &ph.actuators {
            if let Some(new) = self.io_names.get(&(*b, p.clone())) {
                renames.push((an.clone(), new.clone()));
            }
        }
        for (old, new) in renames {
            let (o, n) = (format!(" name=\"{old}\""), format!(" name=\"{new}\""));
            if ph.xml.matches(&o).count() != 1 || ph.xml.contains(&n) {
                continue;
            }
            ph.xml = ph.xml.replacen(&o, &n, 1);
            // an actuatorfrc sensor (t_applied, F195) refers to the actuator by name
            ph.xml = ph.xml.replace(&format!(" actuator=\"{old}\""), &format!(" actuator=\"{new}\""));
            for s in ph.sensors.iter_mut().filter(|s| s.2 == old) {
                s.2 = new.clone();
            }
            for a in ph.actuators.iter_mut().filter(|a| a.2 == old) {
                a.2 = new.clone();
            }
        }
    }

    fn is_valid_name(name: &str) -> bool {
        builder::valid_name(name)
    }

    /// Basic checks shared by [`Diagram::physics`] and the editor.
    pub fn check_names(&self) -> Vec<Issue> {
        let mut v = vec![];
        for b in &self.blocks {
            if !Self::is_valid_name(&b.name) {
                v.push(err(Some(b.id), format!("'{}': names use letters, digits and _, start with a letter (≤ 24 characters)", b.name)));
            }
            if self.blocks.iter().filter(|c| c.name == b.name).count() > 1 {
                v.push(err(Some(b.id), format!("two blocks are called '{}'", b.name)));
            }
        }
        v.dedup();
        v
    }

    /// Build the MuJoCo model. Errors stop the build; warnings come with the result.
    pub fn physics(&self, model_name: &str) -> Result<Physics, Vec<Issue>> {
        self.physics_at(model_name, None)
    }

    /// [`physics`](Self::physics); `refs`: a closed mechanism's assembled start, which the model is
    /// built at (its qpos0) once the first pass has found it.
    fn physics_at(&self, model_name: &str, refs: Option<&Refs>) -> Result<Physics, Vec<Issue>> {
        if self.needs_flatten() {
            // build the expanded model; problems point at the top-level block (the subsystem)
            let (flat, origin) = self.flatten();
            let top = |mut v: Vec<Issue>| -> Vec<Issue> {
                self.name_as_seen(&flat, &origin, &mut v);
                v.into_iter().map(|mut i| {
                    i.block = i.block.and_then(|b| origin.get(&b)).and_then(|p| p.first().copied());
                    i
                }).collect()
            };
            let mask = self.mask_issues();
            if mask.iter().any(|i| i.error) {
                return Err(mask.into_iter().filter(|i| i.error).collect());
            }
            return match flat.physics(model_name) {
                Ok(mut ph) => {
                    ph.warnings = top(std::mem::take(&mut ph.warnings));
                    ph.warnings.extend(mask);
                    Ok(ph)
                }
                Err(e) => Err(top(e)),
            };
        }
        let mut errors = self.check_names();
        let mut warnings = vec![];
        let worlds: Vec<&Block> = self.blocks.iter().filter(|b| b.kind == BKind::World).collect();
        // a model of signal blocks only (Step → Transfer Fcn → Scope) needs no mechanism: it runs
        // with an implicit, empty world
        if worlds.is_empty() && errors.is_empty() && !self.blocks.is_empty()
            && !self.blocks.iter().any(|b| b.kind.btype().is_physical()) {
            let mut d = self.clone();
            let id = d.next_id.max(d.blocks.iter().map(|b| b.id + 1).max().unwrap_or(1));
            d.next_id = id + 1;
            let name = (0..).map(|k| if k == 0 { "World".to_string() } else { format!("World{k}") })
                .find(|n| !d.blocks.iter().any(|b| &b.name == n)).unwrap();
            d.blocks.push(Block { id, name, kind: BKind::World, pos: [-1.0e4, -1.0e4], flip: false, exprs: BTreeMap::new(), unit: String::new(), size: None });
            return d.physics(model_name);
        }
        if worlds.is_empty() {
            errors.push(err(None, "add a World Frame: every mechanism hangs off it"));
        }
        if worlds.len() > 1 {
            // every World Frame is the same frame, as in Simscape (a pasted plant brings its own): one
            // block stands for all
            let ids: Vec<u32> = worlds.iter().map(|w| w.id).collect();
            let mut d = self.clone();
            for w in d.wires.iter_mut() {
                for r in [&mut w.a, &mut w.b] {
                    if ids.contains(&r.block) {
                        r.block = ids[0];
                    }
                }
            }
            d.wires.retain(|w| w.a.block != w.b.block || w.a.block != ids[0]);
            d.blocks.retain(|b| b.id == ids[0] || !ids.contains(&b.id));
            return d.physics(model_name);
        }
        if !errors.is_empty() {
            return Err(errors);
        }
        let world = worlds[0].id;

        // --- nets: frame ports joined by frame wires (union-find) ---
        let mut fports: Vec<PortRef> = vec![];
        for b in &self.blocks {
            for p in b.kind.ports() {
                if p.kind == PortKind::Frame {
                    fports.push(PortRef::new(b.id, &p.name));
                }
            }
        }
        let index: HashMap<PortRef, usize> = fports.iter().cloned().enumerate().map(|(i, r)| (r, i)).collect();
        let mut parent: Vec<usize> = (0..fports.len()).collect();
        fn find(p: &mut Vec<usize>, i: usize) -> usize {
            let mut r = i;
            while p[r] != r {
                r = p[r];
            }
            let mut j = i;
            while p[j] != r {
                let n = p[j];
                p[j] = r;
                j = n;
            }
            r
        }
        for w in &self.wires {
            if let (Some(&i), Some(&j)) = (index.get(&w.a), index.get(&w.b)) {
                let (ri, rj) = (find(&mut parent, i), find(&mut parent, j));
                parent[ri] = rj;
            }
        }
        let net_of = |parent: &mut Vec<usize>, b: u32, p: &str| -> usize { find(parent, index[&PortRef::new(b, p)]) };

        // --- edges between nets ---
        let mut adj: HashMap<usize, Vec<(usize, usize, bool)>> = HashMap::new(); // net -> (edge, other net, at B side)
        let mut edges: Vec<(Edge, u32)> = vec![];
        for b in &self.blocks {
            let e = match &b.kind {
                BKind::Transform { t, axis, angle } => Edge::Rigid(Pose { p: *t, q: qaxis(axis.vec(), angle.to_radians()) }),
                BKind::Revolute(_) | BKind::Prismatic(_) | BKind::Spherical { .. } | BKind::Free => Edge::Joint(b.id),
                _ => continue,
            };
            let (nb, nf) = (net_of(&mut parent, b.id, "B"), net_of(&mut parent, b.id, "F"));
            if nb == nf {
                errors.push(err(Some(b.id), format!("{}: its B and F frames are connected to each other", b.name)));
                continue;
            }
            let k = edges.len();
            edges.push((e, b.id));
            adj.entry(nb).or_default().push((k, nf, true));
            adj.entry(nf).or_default().push((k, nb, false));
        }

        // --- loops: which joints close them ---
        // The tree holds every edge but one of each loop. The joint left out becomes a constraint:
        // a plain Revolute or Spherical joint if the loop has one (a joint whose angle is measured,
        // driven or given a start stays a joint of the tree), and the one farthest from the World.
        let wnet = net_of(&mut parent, world, "F");
        let wired = |id: u32, p: &str| self.wires.iter().any(|w| w.a.block == id && w.a.port == p);
        let in_tree: Vec<bool> = {
            let (mut order, mut seen_e) = (vec![], vec![false; edges.len()]);
            let mut seen_n = BTreeSet::from([wnet]);
            let mut queue = VecDeque::from([wnet]);
            while let Some(n) = queue.pop_front() {
                for &(k, other, _) in adj.get(&n).map(|v| v.as_slice()).unwrap_or(&[]) {
                    if !std::mem::replace(&mut seen_e[k], true) {
                        order.push(k);
                    }
                    if seen_n.insert(other) {
                        queue.push_back(other);
                    }
                }
            }
            let class = |k: &usize| match (&edges[*k].0, self.block(edges[*k].1).map(|b| &b.kind)) {
                (Edge::Rigid(_), _) => 0,
                (_, Some(BKind::Free)) => 1,
                (_, Some(BKind::Prismatic(_))) => 2,
                (_, Some(BKind::Revolute(j))) => {
                    if wired(edges[*k].1, "q") || j.q0 != 0.0 || j.v0 != 0.0 { 3 }
                    else if j.actuated || j.k != 0.0 || j.stops().is_some() || wired(edges[*k].1, "w") { 4 }
                    else if j.c != 0.0 || j.friction > 0.0 { 5 } else { 6 }
                }
                (_, Some(BKind::Spherical { c })) => if *c != 0.0 { 2 } else { 7 },
                _ => 0,
            };
            order.sort_by_key(class);
            let mut p: Vec<usize> = (0..fports.len()).collect();
            let mut t = vec![false; edges.len()];
            for k in order {
                let id = edges[k].1;
                let (a, b) = (net_of(&mut parent, id, "B"), net_of(&mut parent, id, "F"));
                let (ra, rb) = (find(&mut p, a), find(&mut p, b));
                if ra != rb {
                    p[ra] = rb;
                    t[k] = true;
                }
            }
            t
        };

        // --- spanning tree from the World frame ---
        let mut bodies: Vec<BodyNode> = vec![BodyNode { parent: 0, pose: IDENT, world: IDENT, joint: None, xml: String::new() }];
        let mut placed: HashMap<usize, (usize, Pose)> = HashMap::new(); // net -> (body, pose in body)
        let mut used = vec![false; edges.len()];
        let mut cuts: Vec<u32> = vec![];
        placed.insert(wnet, (0, IDENT));
        let mut queue = VecDeque::from([wnet]);
        while let Some(n) = queue.pop_front() {
            let (body, pose) = placed[&n];
            for &(k, other, at_b) in adj.get(&n).map(|v| v.as_slice()).unwrap_or(&[]) {
                if used[k] {
                    continue;
                }
                used[k] = true;
                let (e, bid) = edges[k];
                if !in_tree[k] {
                    let b = self.block(bid).unwrap();
                    if matches!(b.kind, BKind::Revolute(_)) || matches!(b.kind, BKind::Spherical { c } if c == 0.0) {
                        cuts.push(bid);
                    } else {
                        errors.push(err(Some(bid), format!("{} closes a loop that has no Revolute joint (and no Spherical joint without \
                            damping): the parts cannot move or cannot be assembled. Put a Revolute joint in the loop, or remove one connection", b.name)));
                    }
                    continue;
                }
                match e {
                    Edge::Rigid(t) => {
                        let p2 = if at_b { pose.then(&t) } else { pose.then(&t.inverse()) };
                        placed.insert(other, (body, p2));
                    }
                    Edge::Joint(jid) => {
                        if self.block(jid).unwrap().kind == BKind::Free && body != 0 {
                            errors.push(err(Some(jid), format!("{}: a 6-DOF joint must hang off the World frame (directly or through Rigid Transforms)",
                                                               self.block(jid).unwrap().name)));
                        }
                        let pose = match refs.and_then(|r| r.get(&jid)) { Some((d, _, _)) => pose.then(d), None => pose };
                        let world = bodies[body].world.then(&pose);
                        bodies.push(BodyNode { parent: body, pose, world, joint: Some((jid, !at_b)), xml: String::new() });
                        placed.insert(other, (bodies.len() - 1, IDENT));
                    }
                }
                queue.push_back(other);
            }
        }

        // --- blocks attached to frames ---
        let mut site_xml: Vec<String> = vec![String::new(); bodies.len()];
        let mut joints = vec![];
        let mut actuators = vec![];
        let mut sensors = vec![];
        let (mut act_xml, mut sens_xml, mut tendon_xml) = (String::new(), String::new(), String::new());
        let mut custom_xml = String::new();
        let mut body_mass = vec![0.0; bodies.len()];
        let mut lowest = f64::INFINITY;
        // the lowest point of the parts fixed to the world (a rig's base can stand on the floor)
        let mut lowest_fixed = f64::INFINITY;
        // the lowest point of the moving parts as built (not swinging)
        let mut lowest_ref = f64::INFINITY;
        let mut need_world_site = false;
        let site = |site_xml: &mut Vec<String>, placed: &HashMap<usize, (usize, Pose)>, net: usize, name: &str| {
            let (b, p) = placed[&net];
            site_xml[b] += &format!("<site name=\"{name}\" {} size=\".012\" rgba=\".9 .3 .2 .8\"/>\n", p.attrs());
        };
        for b in &self.blocks {
            let frames: Vec<String> = b.kind.ports().into_iter().filter(|p| p.kind == PortKind::Frame).map(|p| p.name).collect();
            if frames.is_empty() || b.kind == BKind::World {
                continue;
            }
            let nets: Vec<usize> = frames.iter().map(|f| net_of(&mut parent, b.id, f)).collect();
            if nets.iter().any(|n| !placed.contains_key(n)) {
                let all_free = nets.iter().all(|n| !placed.contains_key(n));
                let msg = if all_free { format!("{} is not connected to the World frame", b.name) }
                          else { format!("{}: one of its frames is not connected to the World frame", b.name) };
                // a dangling follower frame of a joint/transform is harmless
                let harmless = !all_free && matches!(b.kind.btype(), BType::Transform | BType::Revolute | BType::Prismatic | BType::Spherical | BType::Free)
                    && placed.contains_key(&nets[0]);
                if harmless { warnings.push(warn(Some(b.id), format!("{}: frame F is not connected", b.name))); } else { errors.push(err(Some(b.id), msg)); }
                continue;
            }
            match &b.kind {
                BKind::Solid { shape, size, mass, inertia, color } => {
                    let (body, pose) = placed[&nets[0]];
                    // mass 0 = look only (no mass, no inertia): a part that only changes the look
                    if *mass < 0.0 || !mass.is_finite() {
                        errors.push(err(Some(b.id), format!("{}: the mass must be positive (0 = look only)", b.name)));
                    }
                    if size.iter().take(shape.dims().len()).any(|&s| s <= 0.0) {
                        errors.push(err(Some(b.id), format!("{}: sizes must be positive", b.name)));
                        continue;
                    }
                    let gsize = match shape {
                        Shape::Box => format!("{} {} {}", g(size[0] / 2.0), g(size[1] / 2.0), g(size[2] / 2.0)),
                        Shape::Cylinder | Shape::Capsule => format!("{} {}", g(size[0]), g(size[1] / 2.0)),
                        Shape::Sphere => g(size[0]),
                    };
                    let gtype = shape.label().to_lowercase();
                    let rgba = format!("{} {} {} 1", color[0], color[1], color[2]);
                    let m = if *mass > 0.0 { mass.max(1e-9) } else { 0.0 };
                    let inner = match inertia {
                        Inertia::FromShape => format!("<geom type=\"{gtype}\" size=\"{gsize}\" mass=\"{}\" rgba=\"{rgba}\"/>", g(m)),
                        Inertia::PointMass => format!("<inertial pos=\"0 0 0\" mass=\"{}\" diaginertia=\"1e-7 1e-7 1e-7\"/><geom type=\"{gtype}\" size=\"{gsize}\" mass=\"0\" rgba=\"{rgba}\"/>", g(m)),
                        Inertia::Custom(i) => format!("<inertial pos=\"0 0 0\" mass=\"{}\" diaginertia=\"{}\"/><geom type=\"{gtype}\" size=\"{gsize}\" mass=\"0\" rgba=\"{rgba}\"/>",
                                                      g(m), v3([i[0].max(1e-9), i[1].max(1e-9), i[2].max(1e-9)])),
                    };
                    if m == 0.0 {
                        // look only: a plain geom of the parent body (a body of its own would get the
                        // compiler's boundmass, a tiny mass off the joint axis)
                        site_xml[body] +=&format!("<geom name=\"{}\" {} type=\"{gtype}\" size=\"{gsize}\" mass=\"0\" rgba=\"{rgba}\"/>\n", b.name, pose.attrs());
                    } else {
                        site_xml[body] += &format!("<body name=\"{}\" {}>{inner}</body>\n", b.name, pose.attrs());
                    }
                    body_mass[body] += m;
                    // lowest point it can reach (for the floor): swinging about the joints above it
                    let wpose = bodies[body].world.then(&pose);
                    let wp = wpose.p;
                    // how far it reaches below its centre, as placed
                    let az = |e: [f64; 3]| qrot(wpose.q, e)[2].abs();
                    let down = match shape {
                        Shape::Box => (az([1.0, 0.0, 0.0]) * size[0] + az([0.0, 1.0, 0.0]) * size[1] + az([0.0, 0.0, 1.0]) * size[2]) / 2.0,
                        Shape::Sphere => size[0],
                        Shape::Cylinder => {
                            let a = az([0.0, 0.0, 1.0]).min(1.0);
                            size[0] * (1.0 - a * a).sqrt() + size[1] / 2.0 * a
                        }
                        Shape::Capsule => size[0] + size[1] / 2.0 * az([0.0, 0.0, 1.0]),
                    };
                    if body == 0 {
                        lowest_fixed = lowest_fixed.min(wp[2] - down);
                        continue;
                    }
                    let bound = match shape {
                        Shape::Box => (size[0].powi(2) + size[1].powi(2) + size[2].powi(2)).sqrt() / 2.0,
                        Shape::Sphere => size[0],
                        _ => size[0] + size[1] / 2.0,
                    };
                    lowest = lowest.min(wp[2] - down);
                    lowest_ref = lowest_ref.min(wp[2] - down);
                    let mut a = body;
                    while a != 0 {
                        if let Some((jid, _)) = bodies[a].joint {
                            if matches!(self.block(jid).map(|x| &x.kind), Some(BKind::Revolute(_) | BKind::Spherical { .. })) {
                                let jp = bodies[a].world.p;
                                lowest = lowest.min(jp[2] - dist(jp, wp) - bound);
                            }
                        }
                        a = bodies[a].parent;
                    }
                }
                BKind::SpringDamper { k, c, l0 } => {
                    let (sa, sb) = (format!("s_{}_B", b.name), format!("s_{}_F", b.name));
                    site(&mut site_xml, &placed, nets[0], &sa);
                    site(&mut site_xml, &placed, nets[1], &sb);
                    let rest = if *l0 > 0.0 { format!(" springlength=\"{}\"", g(*l0)) } else { String::new() };
                    tendon_xml += &format!("<spatial name=\"{}\" stiffness=\"{}\" damping=\"{}\"{rest} width=\".008\" rgba=\".92 .62 .1 1\"><site site=\"{sa}\"/><site site=\"{sb}\"/></spatial>\n",
                                           b.name, g(*k), g(*c));
                }
                BKind::Force { dir, body, torque } => {
                    let s = format!("s_{}_F", b.name);
                    site(&mut site_xml, &placed, nets[0], &s);
                    let an = format!("{}_f", b.name);
                    // the 6-D gear: force then torque
                    let gear = if *torque { format!("0 0 0 {}", v3(dir.vec())) } else { format!("{} 0 0 0", v3(dir.vec())) };
                    if *body {
                        // without refsite the gear is in the site's own frame: it turns with the body
                        act_xml += &format!("<motor name=\"{an}\" site=\"{s}\" gear=\"{gear}\"/>\n");
                    } else {
                        need_world_site = true;
                        act_xml += &format!("<motor name=\"{an}\" site=\"{s}\" refsite=\"s_world\" gear=\"{gear}\"/>\n");
                    }
                    actuators.push((b.id, "f".to_string(), an));
                }
                BKind::Sensor { rotation } => {
                    let s = format!("s_{}_F", b.name);
                    site(&mut site_xml, &placed, nets[0], &s);
                    let sn = format!("{}_p", b.name);
                    sens_xml += &format!("<framepos name=\"{sn}\" objtype=\"site\" objname=\"{s}\"/>\n");
                    for (i, p) in ["x", "y", "z"].iter().enumerate() {
                        sensors.push((b.id, p.to_string(), sn.clone(), i));
                    }
                    if *rotation {
                        // the orientation quaternion; the angles are computed from it ([`sensor_read`])
                        let qn = format!("{}_q", b.name);
                        sens_xml += &format!("<framequat name=\"{qn}\" objtype=\"site\" objname=\"{s}\"/>\n");
                        for (i, p) in ["roll", "pitch", "yaw"].iter().enumerate() {
                            sensors.push((b.id, p.to_string(), qn.clone(), EULER + i));
                        }
                    }
                }
                _ => {}
            }
        }

        // --- joints ---
        let step_h = if self.timestep > 0.0 { self.timestep } else { 0.001 };
        for bn in bodies.iter_mut().skip(1) {
            let (jid, rev) = bn.joint.unwrap();
            let blk = self.block(jid).unwrap();
            let sign = if rev { -1.0 } else { 1.0 };
            let xml = match &blk.kind {
                BKind::Revolute(j) | BKind::Prismatic(j) => {
                    let hinge = matches!(blk.kind, BKind::Revolute(_));
                    let a = j.axis.vec();
                    let ax = [a[0] * sign, a[1] * sign, a[2] * sign];
                    let to_si = |v: f64| if hinge { v.to_radians() } else { v };
                    let mut s = format!("<joint name=\"{}\" type=\"{}\" axis=\"{}\"", blk.name, if hinge { "hinge" } else { "slide" }, v3(ax));
                    if j.k != 0.0 {
                        s += &format!(" stiffness=\"{}\" springref=\"{}\"", g(j.k), g(to_si(j.q_eq)));
                    }
                    if j.c != 0.0 {
                        s += &format!(" damping=\"{}\"", g(j.c));
                    }
                    if j.friction > 0.0 {
                        // MuJoCo's friction loss is a soft constraint: with the default impedance a
                        // body pushed below the friction force creeps (1 mm in 2 s); near-hard
                        // impedance keeps it at rest, as Coulomb friction should
                        s += &format!(" frictionloss=\"{}\" solimpfriction=\"{FRICTION_SOLIMP}\"", g(j.friction));
                    }
                    if let Some((lo, hi)) = j.stops() {
                        // end stops as hard as a step allows: time constant 2h (MuJoCo's safe minimum)
                        // and near-hard impedance (the default 0.02 s lets a hinge run 3° past a stop)
                        s += &format!(" limited=\"true\" range=\"{} {}\" solreflimit=\"{} 1\" solimplimit=\"{LIMIT_SOLIMP}\"",
                                      g(to_si(lo)), g(to_si(hi)), g(2.0 * step_h));
                    }
                    if !hinge && j.track > 0.0 {
                        custom_xml += &format!("<numeric name=\"travel_{}\" data=\"{} {}\"/>\n", blk.name, g(-j.track), g(j.track));
                    }
                    s += "/>\n";
                    if let Some((_, q, _)) = refs.and_then(|r| r.get(&jid)).filter(|r| r.1 != 0.0) {
                        s.insert_str(s.len() - 3, &format!(" ref=\"{}\"", g(*q)));
                    }
                    joints.push(match refs.and_then(|r| r.get(&jid)) {
                        Some((_, q, v)) => (jid, blk.name.clone(), *q, *v),
                        None => (jid, blk.name.clone(), to_si(j.q0), to_si(j.v0)),
                    });
                    let (tin, qo, vo) = if hinge { ("t", "q", "w") } else { ("f", "p", "v") };
                    if j.actuated {
                        let an = format!("{}_{tin}", blk.name);
                        let lim = match j.force_limit {
                            Some(f) if f > 0.0 => format!(" forcelimited=\"true\" forcerange=\"{} {}\"", g(-f), g(f)),
                            _ => String::new(),
                        };
                        act_xml += &format!("<motor name=\"{an}\" joint=\"{}\" gear=\"1\"{lim}/>\n", blk.name);
                        actuators.push((jid, tin.to_string(), an));
                    }
                    if j.sense_q {
                        let sn = format!("{}_{qo}", blk.name);
                        sens_xml += &format!("<jointpos name=\"{sn}\" joint=\"{}\"/>\n", blk.name);
                        sensors.push((jid, qo.to_string(), sn, 0));
                    }
                    if j.sense_v {
                        let sn = format!("{}_{vo}", blk.name);
                        sens_xml += &format!("<jointvel name=\"{sn}\" joint=\"{}\"/>\n", blk.name);
                        sensors.push((jid, vo.to_string(), sn, 0));
                    }
                    // F195: the force after the limit (actuator_force) on the t_applied / f_applied port,
                    // a plant output only when that port is wired, and after q and w (WP40: an unwired
                    // sensor changed the plant's outputs and their order, and the main window's pages and
                    // Julia scripts then read the actuator force as the first output)
                    let pn = format!("{tin}_applied");
                    if j.actuated && j.force_limit.is_some_and(|f| f > 0.0)
                        && self.wires.iter().any(|w| w.a.block == jid && w.a.port == pn) {
                        let sn = format!("{}_{pn}", blk.name);
                        sens_xml += &format!("<actuatorfrc name=\"{sn}\" actuator=\"{}_{tin}\"/>\n", blk.name);
                        sensors.push((jid, pn, sn, 0));
                    }
                    s
                }
                BKind::Spherical { c } => format!("<joint name=\"{}\" type=\"ball\" damping=\"{}\"/>\n", blk.name, g(*c)),
                BKind::Free => format!("<freejoint name=\"{}\"/>\n", blk.name),
                _ => unreachable!(),
            };
            bn.xml = xml;
        }
        // --- the joints that close loops: constraints ---
        let mut eq_xml = String::new();
        let mut eq_of: Vec<u32> = vec![];
        for &jid in &cuts {
            let blk = self.block(jid).unwrap();
            let (nb, nf) = (net_of(&mut parent, jid, "B"), net_of(&mut parent, jid, "F"));
            let ((bb, pb), (bf, pf)) = (placed[&nb], placed[&nf]);
            let up = |mut i: usize| { let mut v = vec![]; while i != 0 { v.push(i); i = bodies[i].parent; } v };
            let (ub, uf) = (up(bb), up(bf));
            // stiff and as hard as a step allows (2h, as the end stops)
            let hard = format!("solref=\"{} 1\" solimp=\"0.9999 0.9999 0.001 0.5 2\"", g(2.0 * step_h));
            let mut connect = |site_xml: &mut Vec<String>, tag: &str, off: [f64; 3]| {
                let (sa, sb) = (format!("s_{}_B{tag}", blk.name), format!("s_{}_F{tag}", blk.name));
                let o = Pose { p: off, q: IDENT.q };
                for (i, p, s) in [(bb, pb.then(&o), &sa), (bf, pf.then(&o), &sb)] {
                    site_xml[i] += &format!("<site name=\"{s}\" {} size=\".004\" rgba=\"0 0 0 0\"/>\n", p.attrs());
                }
                eq_xml += &format!("<connect name=\"{}{tag}\" site1=\"{sa}\" site2=\"{sb}\" {hard}/>\n", blk.name);
                eq_of.push(jid);
            };
            connect(&mut site_xml, "", [0.0; 3]);
            let BKind::Revolute(j) = &blk.kind else { continue };
            let a = j.axis.vec();
            let (qb, qf) = (bodies[bb].world.then(&pb).q, bodies[bf].world.then(&pf).q);
            let dot = |x: [f64; 3], y: [f64; 3]| x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
            let aw = qrot(qb, a);
            // the joints between the two sides; a planar loop has every hinge parallel to this one
            let mut planar = true;
            let mut coef: Vec<(String, f64, f64)> = vec![]; // hinge, ±1, its start angle
            for (i, s) in uf.iter().filter(|i| !ub.contains(i)).map(|i| (*i, 1.0)).chain(ub.iter().filter(|i| !uf.contains(i)).map(|i| (*i, -1.0))) {
                let (id, rev) = bodies[i].joint.unwrap();
                let jb = self.block(id).unwrap();
                match &jb.kind {
                    BKind::Revolute(k) | BKind::Prismatic(k) => {
                        let c = dot(qrot(bodies[i].world.q, k.axis.vec()), aw) * if rev { -1.0 } else { 1.0 };
                        if matches!(jb.kind, BKind::Prismatic(_)) {
                            planar &= c.abs() < 1e-6;
                        } else {
                            planar &= (c.abs() - 1.0).abs() < 1e-9;
                            coef.push((jb.name.clone(), s * c.signum(), refs.and_then(|r| r.get(&id)).map_or(0.0, |r| r.1)));
                        }
                    }
                    _ => planar = false,
                }
            }
            let special = j.k != 0.0 || j.c != 0.0 || j.friction > 0.0 || j.stops().is_some() || j.actuated || wired(jid, "q") || wired(jid, "w");
            if !planar {
                // a hinge in space: its axis is held at a second point
                connect(&mut site_xml, "2", [0.1 * a[0], 0.1 * a[1], 0.1 * a[2]]);
                if special {
                    errors.push(err(Some(jid), format!("{} closes a loop in space (its Revolute axes are not parallel): there it must be a plain \
                        joint, without spring, damping, friction, stops, actuation or a wired angle. Give one joint of the loop none of these", blk.name)));
                }
                continue;
            }
            if dot(qrot(qf, a), aw) < 1.0 - 1e-6 {
                errors.push(err(Some(jid), format!("{}: its axis points in different directions on its B and F sides, so the loop cannot close. \
                    Check the rotations of the Rigid Transforms in the loop", blk.name)));
                continue;
            }
            if j.q0 != 0.0 || j.v0 != 0.0 {
                warnings.push(warn(Some(jid), format!("{} closes the loop: its initial position and velocity follow from the other joints, \
                    and its own are not used", blk.name)));
            }
            if coef.is_empty() {
                if special {
                    errors.push(err(Some(jid), format!("{} cannot turn: the loop it closes has no other Revolute joint", blk.name)));
                }
                continue;
            }
            // in a planar loop its angle is a sum of the other hinges' angles: q = θc + Σ ±q_i, so a
            // MuJoCo fixed tendon carries its damping, spring, stops, actuator and sensors exactly
            let rel = qmul(qconj(qb), qf);
            let ang = 2.0 * (rel[1] * a[0] + rel[2] * a[1] + rel[3] * a[2]).atan2(rel[0]);
            let two_pi = 2.0 * std::f64::consts::PI;
            let mut tc = ang - coef.iter().map(|c| c.1 * c.2).sum::<f64>();
            tc -= two_pi * (tc / two_pi).round();
            if tc.abs() < 1e-7 {
                tc = 0.0;
            }
            let fixed = |name: &str, attrs: &str, sign: f64| {
                let js: String = coef.iter().map(|c| format!("<joint joint=\"{}\" coef=\"{}\"/>", c.0, g(sign * c.1))).collect();
                format!("<fixed name=\"{name}\"{attrs}>{js}</fixed>\n")
            };
            let mut at = String::new();
            if j.c != 0.0 {
                at += &format!(" damping=\"{}\"", g(j.c));
            }
            if j.friction > 0.0 {
                at += &format!(" frictionloss=\"{}\" solimpfriction=\"{FRICTION_SOLIMP}\"", g(j.friction));
            }
            if let Some((lo, hi)) = j.stops() {
                at += &format!(" limited=\"true\" range=\"{} {}\" solreflimit=\"{} 1\" solimplimit=\"{LIMIT_SOLIMP}\"",
                               g(lo.to_radians() - tc), g(hi.to_radians() - tc), g(2.0 * step_h));
            }
            let tn = format!("{}_angle", blk.name);
            tendon_xml += &fixed(&tn, &at, 1.0);
            if j.k != 0.0 {
                // MuJoCo takes a spring length ≥ 0 only: turn the sum round when it is negative
                let l = j.q_eq.to_radians() - tc;
                tendon_xml += &fixed(&format!("{}_spring", blk.name), &format!(" stiffness=\"{}\" springlength=\"{}\"", g(j.k), g(l.abs())),
                                     if l < 0.0 { -1.0 } else { 1.0 });
            }
            if j.actuated {
                let an = format!("{}_t", blk.name);
                let lim = match j.force_limit {
                    Some(f) if f > 0.0 => format!(" forcelimited=\"true\" forcerange=\"{} {}\"", g(-f), g(f)),
                    _ => String::new(),
                };
                act_xml += &format!("<motor name=\"{an}\" tendon=\"{tn}\" gear=\"1\"{lim}/>\n");
                actuators.push((jid, "t".to_string(), an));
            }
            if j.sense_q && tc == 0.0 {
                let sn = format!("{}_q", blk.name);
                sens_xml += &format!("<tendonpos name=\"{sn}\" tendon=\"{tn}\"/>\n");
                sensors.push((jid, "q".to_string(), sn, 0));
            } else if wired(jid, "q") {
                errors.push(err(Some(jid), format!("{} closes the loop and its angle starts at an offset ({}°), so it cannot be measured there: \
                    wire the angle of another joint of the loop", blk.name, crate::core::fmt(tc.to_degrees()))));
            }
            if j.sense_v {
                let sn = format!("{}_w", blk.name);
                sens_xml += &format!("<tendonvel name=\"{sn}\" tendon=\"{tn}\"/>\n");
                sensors.push((jid, "w".to_string(), sn, 0));
            }
            if j.actuated && j.force_limit.is_some_and(|f| f > 0.0) && wired(jid, "t_applied") {
                let sn = format!("{}_t_applied", blk.name);
                sens_xml += &format!("<actuatorfrc name=\"{sn}\" actuator=\"{}_t\"/>\n", blk.name);
                sensors.push((jid, "t_applied".to_string(), sn, 0));
            }
        }
        // every joint must move some mass
        // (bodies are created parents first)
        let mut sub_mass = body_mass.clone();
        for i in (1..bodies.len()).rev() {
            let m = sub_mass[i];
            sub_mass[bodies[i].parent] += m;
        }
        for (i, bn) in bodies.iter().enumerate().skip(1) {
            if sub_mass[i] <= 0.0 {
                let jid = bn.joint.unwrap().0;
                errors.push(err(Some(jid), format!("{} moves no mass: attach a Solid to its follower side", self.block(jid).unwrap().name)));
            }
        }
        // unconnected signal inputs of physical blocks
        for (bid, p, _) in &actuators {
            if self.source_of(&PortRef::new(*bid, p)).is_none() {
                warnings.push(warn(Some(*bid), format!("{}.{p} is not connected (input 0)", self.block(*bid).unwrap().name)));
            }
        }
        if !errors.is_empty() {
            errors.dedup();
            return Err(errors);
        }

        // --- write the MJCF ---
        fn emit(i: usize, bodies: &[BodyNode], sites: &[String], ind: usize, out: &mut String, names: &dyn Fn(usize) -> String) {
            let pad = "  ".repeat(ind);
            for (j, b) in bodies.iter().enumerate().skip(1) {
                if b.parent != i {
                    continue;
                }
                *out += &format!("{pad}<body name=\"{}\" {}>\n", names(j), b.pose.attrs());
                *out += &format!("{pad}  {}", b.xml);
                for l in sites[j].lines() {
                    *out += &format!("{pad}  {l}\n");
                }
                emit(j, bodies, sites, ind + 1, out, names);
                *out += &format!("{pad}</body>\n");
            }
        }
        let names = |j: usize| format!("b_{}", self.block(bodies[j].joint.unwrap().0).unwrap().name);
        // under the lowest point a body can reach; a rig whose base reaches the ground stands on the
        // floor (a pendulum on it could only swing down to it anyway)
        let floor_z = match (lowest.is_finite(), lowest_fixed.is_finite()) {
            (_, true) if lowest_fixed <= 0.05 => lowest_fixed.min(lowest_ref).min(0.0),
            (_, true) => lowest_fixed.min(lowest).min(0.0),
            (true, false) => (lowest - 0.05).min(0.0),
            _ => 0.0,
        };
        let gv = self.gravity;
        let dt = if self.timestep > 0.0 { self.timestep } else { 0.001 };
        // a slider with no spring (a vehicle) or a free body can travel far: a large floor
        let roams = self.blocks.iter().any(|b| matches!(&b.kind, BKind::Prismatic(j) if j.k == 0.0 && matches!(j.axis, Axis::X | Axis::Y | Axis::NX | Axis::NY)) || b.kind == BKind::Free);
        let floor = if roams { 1000 } else { 3 };
        let mut x = format!(
            "<mujoco model=\"{model_name}\">\n\
             <!-- made in KinetusLab -->\n\
             <compiler angle=\"radian\" boundmass=\"1e-7\" boundinertia=\"1e-10\"/>\n\
             <option timestep=\"{}\" integrator=\"{}\" gravity=\"{}\">\n  <flag contact=\"disable\"/>\n</option>\n\
             <visual>\n  <global offwidth=\"2048\" offheight=\"2048\"/>\n  <quality shadowsize=\"4096\"/>\n  <headlight ambient=\".35 .35 .35\" diffuse=\".5 .5 .5\"/>\n</visual>\n\
             <asset>\n  <texture name=\"sky\" type=\"skybox\" builtin=\"gradient\" rgb1=\".96 .97 1\" rgb2=\".78 .82 .9\" width=\"256\" height=\"256\"/>\n  \
             <texture name=\"grid\" type=\"2d\" builtin=\"checker\" rgb1=\".93 .93 .93\" rgb2=\".84 .85 .88\" width=\"512\" height=\"512\"/>\n  \
             <material name=\"grid\" texture=\"grid\" texrepeat=\"1.6667 1.6667\" texuniform=\"true\"/>\n</asset>\n\
             <worldbody>\n  {}\n  <geom name=\"floor\" type=\"plane\" size=\"{floor} {floor} .1\" pos=\"0 0 {}\" material=\"grid\"/>\n",
            g(dt), self.integrator.mjcf(), v3(gv), crate::models::LIGHT, g(floor_z));
        if roams {
            // MuJoCo scales the clipping planes with the model's extent, which the big floor would
            // inflate (near objects vanish): keep the extent of the mechanism itself
            x = x.replacen("<visual>", "<statistic extent=\"4\"/>\n<visual>", 1);
        }
        if need_world_site {
            x += "  <site name=\"s_world\" pos=\"0 0 0\" size=\".001\" rgba=\"0 0 0 0\"/>\n";
        }
        for l in site_xml[0].lines() {
            x += &format!("  {l}\n");
        }
        // MuJoCo's compiler gives a joint's own body its minimum mass (boundmass; the Solids are bodies
        // of their own). Put it at the origin, on the joint axis: left alone it lands off the axis, at
        // the parent's origin or at the centre of the look-only parts, and a mere drawing would then
        // change the motion (by some 1e-6 rad).
        for s in site_xml.iter_mut().skip(1) {
            s.insert_str(0, "<inertial pos=\"0 0 0\" mass=\"1e-7\" diaginertia=\"1e-10 1e-10 1e-10\"/>\n");
        }
        emit(0, &bodies, &site_xml, 1, &mut x, &names);
        x += "</worldbody>\n";
        let block = |tag: &str, body: &str| if body.is_empty() { String::new() } else {
            format!("<{tag}>\n{}</{tag}>\n", body.lines().map(|l| format!("  {l}\n")).collect::<String>())
        };
        x += &block("equality", &eq_xml);
        x += &block("tendon", &tendon_xml);
        x += &block("custom", &custom_xml);
        x += &block("actuator", &act_xml);
        x += &block("sensor", &sens_xml);
        x += "</mujoco>\n";
        let poses: HashMap<u32, Pose> = bodies.iter().skip(1).map(|b| (b.joint.unwrap().0, b.pose)).collect();
        let rev: HashMap<u32, bool> = bodies.iter().skip(1).map(|b| b.joint.unwrap()).collect();
        let mut ph = Physics { xml: x, joints, actuators, sensors, loops: cuts, warnings };
        if !ph.loops.is_empty() && refs.is_none() {
            let (r, w) = self.assemble_loops(&ph, &eq_of, &poses, &rev).map_err(|e| vec![e])?;
            let mut ph = self.physics_at(model_name, Some(&r))?;
            ph.warnings.extend(w);
            return Ok(ph);
        }
        self.rename_io(&mut ph);
        Ok(ph)
    }

    /// The start of a closed mechanism: joints moved from their initial positions until the loops
    /// close, keeping the given initial positions and the driven joints where possible. `eq_of`: the
    /// joint block of each constraint; `poses`, `rev`: each tree joint's body pose and direction.
    fn assemble_loops(&self, ph: &Physics, eq_of: &[u32], poses: &HashMap<u32, Pose>, rev: &HashMap<u32, bool>)
        -> Result<(Refs, Vec<Issue>), Issue> {
        let model = Model::from_xml(&ph.xml, None).map_err(|e| err(None, format!("MuJoCo could not compile the model: {e}")))?;
        let m = model.constraint_copy();
        let mut d = Data::new(&m);
        let (qadr, vadr, jtype) = (m.jnt_qposadr().to_vec(), m.jnt_dofadr().to_vec(), m.jnt_type().to_vec());
        let spec = |id: u32| match self.block(id).map(|b| &b.kind) {
            Some(BKind::Revolute(j) | BKind::Prismatic(j)) => Some(j),
            _ => None,
        };
        let (mut given, mut driven, mut given_v) = (vec![], vec![], vec![]);
        let mut ids = vec![];
        for (b, jn, q0, v0) in &ph.joints {
            let Some(j) = m.name2id(mjtObj_::mjOBJ_JOINT, jn) else { continue };
            let (qa, va) = (qadr[j] as usize, vadr[j] as usize);
            d.qpos()[qa] = *q0;
            d.qvel()[va] = *v0;
            if *q0 != 0.0 {
                given.push(va);
            }
            if *q0 != 0.0 || spec(*b).is_some_and(|j| j.actuated) {
                driven.push(va);
            }
            if *v0 != 0.0 {
                given_v.push(va);
            }
            ids.push((*b, qa, va, *q0, *v0));
        }
        let gap = crate::closed::assemble(&mut d, &[driven, given], &given_v);
        if !(gap < 1e-7) {
            let r = unsafe { &*d.ptr() };
            let k = (0..r.ne as usize).max_by(|a, b| unsafe { (*r.efc_pos.add(*a)).abs().total_cmp(&(*r.efc_pos.add(*b)).abs()) }).unwrap_or(0);
            let jid = eq_of.get(unsafe { *r.efc_id.add(k) } as usize).copied();
            let name = jid.and_then(|j| self.block(j)).map(|b| b.name.clone()).unwrap_or_default();
            return Err(err(jid, format!("the loop closed by {name} cannot be assembled: its two sides stay {} m apart. Check the lengths between \
                the joints of the loop, and that a flat mechanism's parts all lie in one plane", crate::core::fmt(gap))));
        }
        let mut refs = Refs::new();
        let mut warnings = vec![];
        let round = |v: f64, want: f64| if (v - want).abs() < 1e-9 { want } else { g(v).parse().unwrap_or(v) };
        for (b, qa, va, q0, v0) in ids {
            let (q, v) = (round(d.qpos()[qa], q0), round(d.qvel()[va], v0));
            let blk = self.block(b).unwrap();
            let Some(j) = spec(b) else { continue };
            let hinge = matches!(blk.kind, BKind::Revolute(_));
            let a = j.axis.vec();
            let s = if rev.get(&b).copied().unwrap_or(false) { -1.0 } else { 1.0 };
            let delta = if hinge { Pose { p: [0.0; 3], q: qaxis([a[0] * s, a[1] * s, a[2] * s], q) } }
                        else { Pose { p: [a[0] * s * q, a[1] * s * q, a[2] * s * q], q: IDENT.q } };
            let show = |x: f64, u: &str| if hinge { format!("{}°{u}", crate::core::fmt(x.to_degrees())) } else { format!("{} m{u}", crate::core::fmt(x)) };
            if q0 != 0.0 && (q - q0).abs() > 1e-6 {
                warnings.push(warn(Some(b), format!("{}: its initial position {} does not fit the loop; it starts at {}", blk.name, show(q0, ""), show(q, ""))));
            }
            if v0 != 0.0 && (v - v0).abs() > 1e-6 {
                warnings.push(warn(Some(b), format!("{}: its initial velocity {} does not fit the loop; it starts at {}", blk.name, show(v0, "/s"), show(v, "/s"))));
            }
            refs.insert(b, (delta, q, v));
        }
        // ball and free joints start at their assembled pose
        for (b, pose) in poses {
            let blk = self.block(*b).unwrap();
            let Some(j) = m.name2id(mjtObj_::mjOBJ_JOINT, &blk.name) else { continue };
            let qa = qadr[j] as usize;
            let q = d.qpos();
            if jtype[j] == crate::mj::mjtJoint_::mjJNT_BALL {
                refs.insert(*b, (Pose { p: [0.0; 3], q: [q[qa], q[qa + 1], q[qa + 2], q[qa + 3]] }, 0.0, 0.0));
            } else if jtype[j] == crate::mj::mjtJoint_::mjJNT_FREE {
                let new = Pose { p: [q[qa], q[qa + 1], q[qa + 2]], q: [q[qa + 3], q[qa + 4], q[qa + 5], q[qa + 6]] };
                refs.insert(*b, (pose.inverse().then(&new), 0.0, 0.0));
            }
        }
        Ok((refs, warnings))
    }
}

// =====================================================================================
// Simulation: MuJoCo + signal blocks
// =====================================================================================

#[derive(Clone, Debug, Default)]
pub struct ScopeData {
    pub block: u32,
    pub name: String,
    /// (signal name, unit, samples)
    pub traces: Vec<(String, String, Vec<f64>)>,
    /// per trace: a reference (a Step or Constant source, or a block named …reference/setpoint/
    /// target…), drawn dashed in the reference colour as on the main window's pages (F267)
    pub reference: Vec<bool>,
}

#[derive(Clone, Debug, Default)]
pub struct SimOut {
    pub t: Vec<f64>,
    /// row-major (n, nq)
    pub qpos: Vec<f64>,
    pub nq: usize,
    pub scopes: Vec<ScopeData>,
    pub warnings: Vec<Issue>,
    pub xml: String,
    /// the run was stopped (■ Stop, or a Stop Simulation block) at this time
    pub stopped_at: Option<f64>,
    /// the Stop Simulation block that ended the run, and why: "Fallen: |u| went above 0.6"
    pub stopped_by: Option<String>,
    /// the simulation blew up (non-finite state or block signal, or MuJoCo reset it) after this time
    pub unstable_at: Option<f64>,
    /// MuJoCo ignored a non-finite or huge control at this time (mjWARN_BADCTRL); unstable_at too
    pub badctrl_at: Option<f64>,
    /// physics time step [s] and integrator of the run (for the CSV header)
    pub h: f64,
    pub integrator: String,
    /// the state at the end of a run that finished (WP55: the operating point a held run settles at)
    pub end_state: Option<EndState>,
    /// a run with Arduino blocks: the board and how well the run kept to real time
    pub hw_note: Option<String>,
    /// its sample time Ts [s]
    pub hw_ts: Option<f64>,
    /// what the Display, To File and To Workspace blocks received
    pub sinks: Vec<SinkData>,
}

/// What a Display, To File or To Workspace block received in a run (one value per time of
/// [`SimOut::t`]).
#[derive(Clone, Debug, Default)]
pub struct SinkData {
    /// the block in the model that was run
    pub block: u32,
    /// the block's path on the canvas: its id, after the ids of the subsystems it is in
    pub path: Vec<u32>,
    pub name: String,
    pub kind: Option<BType>,
    /// To File: the file name; To Workspace: the variable name; Display: empty
    pub target: String,
    /// Display: significant digits
    pub digits: u8,
    /// the signal wired to it, and its unit
    pub signal: String,
    pub unit: String,
    pub values: Vec<f64>,
}

impl SinkData {
    /// The value it shows (a Display): its latest value with its significant digits.
    pub fn shown(&self) -> Option<String> {
        self.values.last().map(|v| fmt_digits(*v, self.digits))
    }
}

/// `v` with `digits` significant digits (as a Display block shows it): 0.1235, 14.99, 1.235e+06.
pub fn fmt_digits(v: f64, digits: u8) -> String {
    let d = digits.clamp(1, 15) as i32;
    if !v.is_finite() {
        return format!("{v}");
    }
    if v == 0.0 {
        return "0".into();
    }
    // the exponent after rounding: 9.9996 with 4 digits is 10.00, not 10.000
    let sci = format!("{:.*e}", (d - 1) as usize, v);
    let e: i32 = sci.rsplit('e').next().and_then(|x| x.parse().ok()).unwrap_or(0);
    if !(-4..9).contains(&e) {
        return sci;
    }
    format!("{:.*}", (d - 1 - e).max(0) as usize, v)
}

/// Is `v` a name a To Workspace block can give its variable in Julia?
pub fn julia_var_ok(v: &str) -> Result<(), String> {
    const KEYWORDS: &[&str] = &["begin", "while", "if", "for", "try", "return", "break", "continue", "function", "macro",
        "quote", "let", "local", "global", "const", "do", "struct", "module", "baremodule", "using", "import", "export",
        "end", "else", "elseif", "catch", "finally", "true", "false"];
    let ok = v.chars().next().is_some_and(|c| c.is_ascii_alphabetic() || c == '_')
        && v.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
    if !ok {
        return Err(format!("'{v}' is not a Julia variable name: use letters, digits and _, starting with a letter (e.g. simout)"));
    }
    if KEYWORDS.contains(&v) {
        return Err(format!("'{v}' is a Julia keyword: choose another variable name"));
    }
    // Julia cannot read a name of underscores only; the others are the modules everything comes from
    if v.chars().all(|c| c == '_') || ["Base", "Core", "Main"].contains(&v) {
        return Err(format!("'{v}' has a special meaning in Julia: choose another variable name"));
    }
    Ok(())
}

/// Does `v` hide a Julia function students use? The variable still works (the script says `Base.…`), but
/// `length(x)` no longer does after it.
pub fn julia_hides(v: &str) -> bool {
    ["abs", "all", "any", "atan", "collect", "cos", "diff", "display", "eachline", "exp", "extrema", "filter", "findfirst", "first",
     "include", "last", "length", "lines", "log", "map", "max", "maximum", "min", "minimum", "ones", "parse", "pi", "plot",
     "print", "println", "push", "range", "read", "round", "sin", "size", "split", "sqrt", "step", "sum", "tan", "zeros",
     "Float64", "Int", "String", "Vector", "Matrix"].contains(&v)
}

/// Where a To File block's `file` goes: as given when absolute, else in `dir`. ".csv" is added to a name
/// without an extension; the "5" of "run1.5" is not one (an extension starts with a letter).
pub fn sink_file_path(file: &str, dir: &std::path::Path) -> std::path::PathBuf {
    let f = file.trim().trim_end_matches('.');
    let has_ext = std::path::Path::new(f).extension().and_then(|e| e.to_str())
        .is_some_and(|e| e.starts_with(|c: char| c.is_ascii_alphabetic()) && e.chars().all(|c| c.is_ascii_alphanumeric()));
    let p = std::path::PathBuf::from(if has_ext { f.to_string() } else { format!("{f}.csv") });
    if p.is_absolute() { p } else { dir.join(p) }
}

/// The same text for every way to write one file: "out", "Out.csv", "./out.csv", "a/../out.csv".
fn file_key(p: &std::path::Path) -> String {
    use std::path::Component as C;
    let mut v: Vec<String> = vec![];
    for c in p.components() {
        match c {
            C::CurDir => {}
            C::ParentDir if v.last().is_some_and(|l| l != "..") => { v.pop(); }
            c => v.push(c.as_os_str().to_string_lossy().to_lowercase()),
        }
    }
    v.join("/")
}

/// The CSV text of one sink: a header `t,<signal>` and one row per time.
fn sink_csv(t: &[f64], sk: &SinkData) -> String {
    let mut s = String::with_capacity(24 * t.len() + 32);
    s.push_str(&format!("t,{}\n", sk.signal.replace(',', ";")));
    for (t, v) in t.iter().zip(&sk.values) {
        s.push_str(&format!("{t},{v}\n"));
    }
    s
}

/// After a run: write each To File block's signal to its CSV file (a relative name in `dir`). One
/// line per block for the status bar: "untitled.csv: 2001 rows" or what went wrong.
pub fn write_sink_files(out: &SimOut, dir: &std::path::Path) -> Vec<(bool, String)> {
    let mut written: Vec<(String, &str)> = vec![];
    out.sinks.iter().filter(|s| s.kind == Some(BType::ToFile)).map(|sk| {
        let p = sink_file_path(&sk.target, dir);
        // a full path can name the file another block writes by its short name
        let key = file_key(&p);
        if let Some((_, o)) = written.iter().find(|(k, _)| *k == key) {
            return (false, format!("{} was not written: {o} writes the same file, {}", sk.name, p.display()));
        }
        written.push((key, &sk.name));
        match std::fs::write(&p, sink_csv(&out.t, sk)) {
            Ok(()) => (true, format!("{} wrote {} ({} rows)", sk.name, p.display(), sk.values.len())),
            Err(e) => (false, format!("{} could not write {}: {e}", sk.name, p.display())),
        }
    }).collect()
}

/// After a run with To Workspace blocks: write each one's signal to `<dir>/<model>_<var>.csv` and a
/// Julia script `<dir>/<model>_workspace.jl` that loads them, `var = (time = [...], data = [...])` (as
/// Simulink's timeseries `var.Time`, `var.Data`), with only Base Julia. Ok(None) without such blocks.
pub fn workspace_script(out: &SimOut, dir: &std::path::Path, model: &str) -> Result<Option<std::path::PathBuf>, String> {
    let ws: Vec<&SinkData> = out.sinks.iter().filter(|s| s.kind == Some(BType::ToWorkspace)).collect();
    if ws.is_empty() {
        return Ok(None);
    }
    let mut jl = format!("# KinetusLab: the To Workspace blocks of '{model}', written after its run.\n\
                          # Each variable has .time [s] and .data (as Simulink's timeseries .Time and .Data).\n");
    let mut files: Vec<String> = vec![];
    for sk in &ws {
        // Y and y are two variables, but one file name on Windows: the second gets a number
        let low = sk.target.to_lowercase();
        let n = files.iter().filter(|f| **f == low).count();
        files.push(low);
        let csv = dir.join(if n == 0 { format!("{model}_{}.csv", sk.target) } else { format!("{model}_{}.{}.csv", sk.target, n + 1) });
        std::fs::write(&csv, sink_csv(&out.t, sk)).map_err(|e| format!("could not write {}: {e}", csv.display()))?;
        let unit = if sk.unit.is_empty() { String::new() } else { format!(" [{}]", sk.unit) };
        jl.push_str(&format!("{v} = let rows = [Base.parse.(Base.Float64, Base.split(l, ',')) for l in Base.Iterators.drop(Base.eachline(raw\"{f}\"), 1)]\n    \
                              (time = Base.first.(rows), data = Base.last.(rows), signal = \"{sig}{unit}\")\nend\n\
                              Base.println(\"{v}: \", {sig:?}, \"{unit}, \", Base.length({v}.time), \" samples, t = \", Base.first({v}.time), \" … \", Base.last({v}.time), \" s\")\n",
                             v = sk.target, f = csv.display(), sig = sk.signal));
    }
    let path = dir.join(format!("{model}_workspace.jl"));
    std::fs::write(&path, jl).map_err(|e| format!("could not write {}: {e}", path.display()))?;
    Ok(Some(path))
}

/// A run with Arduino blocks ([`Diagram::simulate_hw`]): the board, real-time pacing, and what the
/// Model Builder shows while it runs.
pub struct HwRun<'a> {
    pub board: &'a mut dyn crate::arduino::Board,
    /// keep to the wall clock (off in tests with a [`crate::arduino::FakeBoard`]: as fast as it goes)
    pub real_time: bool,
    /// the run so far, for the Scopes and the 3-D view while it runs
    pub live: Option<std::sync::Arc<std::sync::Mutex<Live>>>,
}

/// A run with Arduino blocks so far ([`HwRun::live`]): its samples and its latest pose.
#[derive(Clone, Debug, Default)]
pub struct Live {
    /// the board is set up and the run has begun
    pub started: bool,
    pub t: Vec<f64>,
    pub scopes: Vec<ScopeData>,
    /// each Display, To File and To Workspace block with its latest value only (`path`: the block in the
    /// model run; the Model Builder maps it to the canvas)
    pub sinks: Vec<SinkData>,
    /// the latest qpos (empty without moving parts)
    pub qpos: Vec<f64>,
}

/// The PID block's states in a linear model: (integral, derivative filter). No integral when Ki = 0
/// and no filter when Kd = 0 (as MATLAB's pid(Kp, 0, 0)), so no hidden poles at 0 or −N.
fn pid_states(ki: f64, kd: f64, n: f64) -> (bool, bool) {
    (ki != 0.0, kd != 0.0 && n > 0.0)
}

/// |q̈| below which a linear model's operating point counts as an equilibrium [rad/s² or m/s²]:
/// small against gravity, above what rounding (a hover thrust typed with 6 digits) and the tail of
/// a settling run leave.
pub const REST_QACC: f64 = 1e-3;

/// The full state at the end of a run: the mechanics (qpos, qvel, act) and each signal block's
/// states in the order of the linear model (Integrator x; PID integral (if Ki ≠ 0), filter (if
/// Kd ≠ 0 and N > 0); Transfer Fcn / Lead-Lag x).
#[derive(Clone, Debug, Default)]
pub struct EndState {
    pub t: f64,
    pub mech: Vec<f64>,
    pub blocks: HashMap<u32, Vec<f64>>,
}

/// WP56 (F316): the one style rule of a Scope signal, shared by the Scopes window, its figure
/// export and the exported Julia script. `reference[j]`: trace j of the Scope is a reference
/// (a source's setpoint). Returns (colour, dash): colour `None` = the reference colour (the first
/// reference only), else `Some(k)`, the k-th colour of a palette of `ncolours` colours that leaves
/// the reference colour out, counted over all the Scope's traces so no two signals share one;
/// dash 1 solid, 2 dashed (references only: a dashed line never means a measured signal), 3 dotted
/// (a measured signal past the palette's length, the second pass).
pub fn trace_style(reference: &[bool], i: usize, ncolours: usize) -> (Option<usize>, u8) {
    let is_ref = |j: usize| reference.get(j).copied().unwrap_or(false);
    let first_ref = (0..reference.len()).find(|j| is_ref(*j));
    if Some(i) == first_ref {
        return (None, 2);
    }
    let k = (0..i).filter(|j| Some(*j) != first_ref).count();
    let n = ncolours.max(1);
    let dash = if is_ref(i) { 2 } else if k >= n { 3 } else { 1 };
    (Some(k % n), dash)
}

/// WP55: where a diagram is when every source holds its value at t = 0
/// ([`Diagram::settle_point`]).
#[derive(Clone, Debug)]
pub enum Settle {
    /// nothing moves: the start (the joints' initial positions) is the operating point, in `state`,
    /// with these measured signal values
    AtRest { state: EndState, values: Vec<(String, f64)> },
    /// it comes to rest after `t` seconds, in `state`, with these measured signal values
    Settled { t: f64, state: EndState, values: Vec<(String, f64)> },
    /// it is still moving (or blew up) at the end of the settling run
    Moving,
    /// the settling run was stopped at `t` of `max_t` seconds: whether it comes to rest is not known
    TimeOut { t: f64, max_t: f64 },
}

/// Wall-clock time the search for an operating point may take ([`SettleRun`]); KinetusLab.jl's
/// `lab_linearize` waits 60 s for the whole answer.
pub const SETTLE_LIMIT: std::time::Duration = std::time::Duration::from_secs(45);

/// The search for a diagram's operating point ([`Diagram::settle_point`]) on a thread of its own: a page
/// polls it every frame. Dropped, it stops.
pub struct SettleRun {
    rx: std::sync::mpsc::Receiver<Settle>,
    cancel: std::sync::Arc<AtomicBool>,
    progress: std::sync::Arc<AtomicU32>,
    end: std::time::Instant,
    max_t: f64,
}

impl SettleRun {
    /// `d`: a flat diagram; it runs for up to 3 × its stop time (10 s to 300 s of model time).
    pub fn start(d: &Diagram, model_name: &str, limit: std::time::Duration) -> SettleRun {
        let (tx, rx) = std::sync::mpsc::channel();
        let (cancel, progress) = (std::sync::Arc::new(AtomicBool::new(false)), std::sync::Arc::new(AtomicU32::new(0)));
        let max_t = (3.0 * d.stop_time).clamp(10.0, 300.0);
        let (d, name, c2, p2) = (d.clone(), model_name.to_string(), cancel.clone(), progress.clone());
        std::thread::spawn(move || {
            let _ = tx.send(d.settle_point_with(&name, max_t, &c2, &p2));
        });
        SettleRun { rx, cancel, progress, end: std::time::Instant::now() + limit, max_t }
    }

    /// The result, waiting at most `wait` for it; None while the search goes on.
    pub fn poll(&self, wait: std::time::Duration) -> Option<Settle> {
        use std::sync::mpsc::RecvTimeoutError as E;
        let left = self.end.saturating_duration_since(std::time::Instant::now());
        let r = match self.rx.recv_timeout(wait.min(left)) {
            // out of time: it stops within a few steps
            Err(E::Timeout) if wait >= left => {
                self.cancel.store(true, Ordering::Relaxed);
                self.rx.recv().map_err(|_| E::Disconnected)
            }
            r => r,
        };
        match r {
            Ok(s) => Some(s),
            Err(E::Timeout) => None,
            Err(E::Disconnected) => Some(Settle::Moving),
        }
    }

    /// The model time reached and the time the run may take [s].
    pub fn reached(&self) -> (f64, f64) {
        (f64::from(self.progress.load(Ordering::Relaxed)) / 1000.0 * self.max_t, self.max_t)
    }
}

impl Drop for SettleRun {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

impl Settle {
    /// The operating point to linearise about; None (all positions and speeds 0) when the diagram
    /// does not come to rest.
    pub fn state(&self) -> Option<&EndState> {
        match self {
            Settle::AtRest { state, .. } | Settle::Settled { state, .. } => Some(state),
            Settle::Moving | Settle::TimeOut { .. } => None,
        }
    }
}

impl SimOut {
    /// Samples of a scope trace by block and signal name.
    pub fn trace(&self, scope: &str, signal: &str) -> Option<&[f64]> {
        self.scopes.iter().find(|s| s.name == scope)?.traces.iter().find(|t| t.0 == signal).map(|t| t.2.as_slice())
    }
}

/// Per-block state of the signal blocks.
enum St {
    None,
    Int(f64),
    Pid { i: f64, f: f64, e_prev: Option<f64> },
    /// a PID fed by a board's input: its D term `d` is computed at the board's samples, every Ts
    PidTs { i: f64, f: f64, d: f64, started: bool },
    Tf { x: Vec<f64>, a: Vec<f64>, c: Vec<f64>, d: f64 },
    Relay(bool),
    Mpc(Box<MpcState>),
    SMpc(Box<SMpcState>),
}

impl Diagram {
    /// The diagram's circuit (Electrical blocks; call on a flat diagram), None without one: its
    /// terminals joined into nodes by the wires, the Electrical Reference terminals into node 0.
    /// Also the unconnected terminals (warnings).
    pub fn circuit(&self) -> Result<Option<(crate::circuit::Circuit, Vec<Issue>)>, Issue> {
        use crate::circuit::{ElKind, Element};
        let els: Vec<&Block> = self.blocks.iter().filter(|b| b.kind.btype().is_electrical()).collect();
        if els.is_empty() {
            return Ok(None);
        }
        let mut terms: Vec<PortRef> = vec![];
        for b in &els {
            for p in b.kind.ports().into_iter().filter(|p| p.kind == PortKind::Elec) {
                terms.push(PortRef::new(b.id, &p.name));
            }
        }
        let index: HashMap<PortRef, usize> = terms.iter().cloned().enumerate().map(|(i, r)| (r, i)).collect();
        let mut parent: Vec<usize> = (0..terms.len()).collect();
        fn find(p: &mut [usize], i: usize) -> usize {
            let mut r = i;
            while p[r] != r { r = p[r]; }
            r
        }
        let mut wired = vec![false; terms.len()];
        for w in &self.wires {
            if let (Some(&a), Some(&b)) = (index.get(&w.a), index.get(&w.b)) {
                let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
                parent[ra] = rb;
                wired[a] = true;
                wired[b] = true;
            }
        }
        // nodes: the reference first (every ground terminal), then the others in terminal order
        let mut node_of_root: HashMap<usize, usize> = HashMap::new();
        for (i, t) in terms.iter().enumerate() {
            if matches!(self.block(t.block).map(|b| &b.kind), Some(BKind::ElecRef)) {
                let r = find(&mut parent, i);
                node_of_root.insert(r, 0);
            }
        }
        let mut n_nodes = 1;
        let mut node = vec![0usize; terms.len()];
        for i in 0..terms.len() {
            let r = find(&mut parent, i);
            let nd = *node_of_root.entry(r).or_insert_with(|| { n_nodes += 1; n_nodes - 1 });
            node[i] = nd;
        }
        let term_node = |b: u32, p: &str| index.get(&PortRef::new(b, p)).map(|&i| node[i]).unwrap_or(0);
        let mut warnings = vec![];
        for (i, t) in terms.iter().enumerate() {
            if !wired[i] {
                let name = self.block(t.block).map(|b| b.name.clone()).unwrap_or_default();
                warnings.push(warn(Some(t.block), format!("{name}.{} is not connected", t.port)));
            }
        }
        // every part of the circuit needs a reference
        let mut comp: Vec<usize> = (0..n_nodes).collect();
        let mut elements = vec![];
        for b in &els {
            let kind = match &b.kind {
                BKind::Resistor { r } => ElKind::Resistor(*r),
                BKind::Capacitor { c, v0 } => ElKind::Capacitor(*c, *v0),
                BKind::Inductor { l, i0 } => ElKind::Inductor(*l, *i0),
                BKind::VoltageSource { .. } => ElKind::VoltageSource,
                BKind::CurrentSource { .. } => ElKind::CurrentSource,
                BKind::VoltageSensor => ElKind::VoltageSensor,
                BKind::CurrentSensor => ElKind::CurrentSensor,
                BKind::EmConverter { k } => ElKind::Converter(*k),
                _ => continue,
            };
            let (p, n) = (term_node(b.id, "p"), term_node(b.id, "n"));
            let (rp, rn) = (find(&mut comp, p), find(&mut comp, n));
            comp[rp] = rn;
            elements.push(Element { block: b.id, name: b.name.clone(), kind, p, n });
        }
        let r0 = find(&mut comp, 0);
        let floating: Vec<&Element> = elements.iter().filter(|e| find(&mut comp.clone(), e.p) != r0).collect();
        if !floating.is_empty() {
            let mut e = err(Some(floating[0].block), format!("{} {} no Electrical Reference (ground): add one and connect it to the circuit",
                floating.iter().map(|e| e.name.as_str()).collect::<Vec<_>>().join(", "),
                if elements.len() == floating.len() { "have" } else { "are in a circuit with" }));
            e.blocks = floating.iter().map(|e| e.block).collect();
            return Err(e);
        }
        // the Electromechanical Converter couples both ways: without the shaft speed the circuit
        // sees no back-EMF (v = K·w = 0) and the results are wrong without any other sign (Dyad
        // review 2026-12-18 H1), so a missing w wire is an error; a missing t wire a warning
        let mut warnings = warnings;
        for b in &els {
            if !matches!(b.kind, BKind::EmConverter { .. }) {
                continue;
            }
            if self.source_of(&PortRef::new(b.id, "w")).is_none() {
                return Err(err(Some(b.id), format!("{0}.w (the shaft speed) is not connected: wire the joint's w output to it. \
                    Without it the circuit has no back-EMF (v = K·w) and the motor's results are wrong. For a stalled motor, \
                    wire a Constant 0 to {0}.w", b.name)));
            }
            if !self.wires.iter().any(|w| w.a == PortRef::new(b.id, "t") || w.b == PortRef::new(b.id, "t")) {
                warnings.push(warn(Some(b.id), format!("{0}.t is not connected: the motor's torque drives nothing. \
                    Wire it to the joint's t input", b.name)));
            }
        }
        let terminal = |nd: usize| -> String {
            let at: Vec<String> = terms.iter().enumerate().filter(|(i, _)| node[*i] == nd)
                .map(|(_, t)| format!("{}.{}", self.block(t.block).map(|b| b.name.as_str()).unwrap_or("?"), t.port)).collect();
            at.join(", ")
        };
        match crate::circuit::analyse(&elements, n_nodes, &terminal) {
            Ok(c) => {
                warnings.extend(c.notes.iter().map(|(b, m)| warn(Some(*b), m.clone())));
                Ok(Some((c, warnings)))
            }
            Err(ce) => {
                let mut e = err(ce.blocks.first().copied(), ce.msg);
                e.blocks = ce.blocks;
                Err(e)
            }
        }
    }
}

/// The transfer function of a linear signal block (Transfer Fcn, Lead-Lag).
pub fn block_tf(k: &BKind) -> Option<(Vec<f64>, Vec<f64>)> {
    match k {
        BKind::TransferFcn { num, den } => Some((num.clone(), den.clone())),
        // k (s/z + 1)/(s/p + 1) = (k/z s + k)/(s/p + 1)
        BKind::LeadLag { k, z, p } => Some((vec![k / z, *k], vec![1.0 / p, 1.0])),
        _ => None,
    }
}

/// Coordinate-descent sweeps of the MPC's QP (it stops earlier when the moves no longer change).
pub const MPC_ITERS: usize = 200;

/// Minimise ½ Uᵀ h U + gᵀ U within `lim` (row-major h, positive definite) from the start `u`:
/// coordinate descent, and when that has not settled (a long control horizon or a small R makes h
/// ill-conditioned, bug hunt B7) an active-set solve, which ends at the exact optimum. The generated
/// Julia `box_qp!` does the same.
pub fn box_qp(h: &[f64], g: &[f64], u: &mut [f64], lim: Option<(f64, f64)>) {
    let n = u.len();
    for _ in 0..MPC_ITERS {
        let mut big = 0.0f64;
        for i in 0..n {
            let mut acc = g[i];
            for j in 0..n {
                acc += h[i * n + j] * u[j];
            }
            let mut v = u[i] - acc / h[i * n + i];
            if let Some((lo, hi)) = lim {
                v = v.clamp(lo, hi);
            }
            big = big.max((v - u[i]).abs());
            u[i] = v;
        }
        if big < 1e-12 {
            return;
        }
    }
    let (lo, hi) = lim.unwrap_or((f64::NEG_INFINITY, f64::INFINITY));
    // the moves held at a limit (−1 the lower, 1 the upper, 0 free)
    let mut at: Vec<i8> = u.iter().map(|v| if *v <= lo { -1 } else if *v >= hi { 1 } else { 0 }).collect();
    let tol = 1e-10 * g.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    let grad = |u: &[f64]| -> Vec<f64> { (0..n).map(|i| g[i] + (0..n).map(|j| h[i * n + j] * u[j]).sum::<f64>()).collect() };
    for _ in 0..20 * n + 20 {
        let free: Vec<usize> = (0..n).filter(|&i| at[i] == 0).collect();
        if !free.is_empty() {
            let q = grad(u);
            let hf = nalgebra::DMatrix::from_fn(free.len(), free.len(), |a, b| h[free[a] * n + free[b]]);
            let Some(c) = hf.cholesky() else { return };
            let p = c.solve(&nalgebra::DVector::from_iterator(free.len(), free.iter().map(|&i| -q[i])));
            // the longest part of the step inside the limits
            let (mut part, mut stop) = (1.0f64, None);
            for (a, &i) in free.iter().enumerate() {
                let (b, side) = if p[a] > 0.0 { (hi, 1) } else { (lo, -1) };
                if p[a] != 0.0 && (b - u[i]) / p[a] < part {
                    part = ((b - u[i]) / p[a]).max(0.0);
                    stop = Some((i, side, b));
                }
            }
            for (a, &i) in free.iter().enumerate() {
                u[i] = (u[i] + part * p[a]).clamp(lo, hi);
            }
            if let Some((i, side, b)) = stop {
                u[i] = b;
                at[i] = side;
                continue;
            }
        }
        // the best within these limits: let go of the limit that costs most, or done
        let q = grad(u);
        let worst = (0..n).filter(|&i| at[i] != 0).map(|i| (i, q[i] * f64::from(at[i]))).max_by(|a, b| a.1.total_cmp(&b.1));
        match worst {
            Some((i, v)) if v > tol => at[i] = 0,
            _ => return,
        }
    }
}

/// The MPC's offline part: the discretised model and the condensed QP (see [`MpcSpec`]).
#[derive(Clone, Debug)]
pub struct MpcDesign {
    /// model order, control horizon, physics steps per sample
    pub n: usize,
    pub nc: usize,
    pub m: usize,
    /// x⁺ = ad·x + bd·u, y = c·x + d·u (row-major ad)
    pub ad: Vec<f64>,
    pub bd: Vec<f64>,
    pub c: Vec<f64>,
    pub d: f64,
    /// QP: ½ Uᵀ h U + gᵀ U with g = −(ref − d̂)·mr + mf·x − r·u_prev·e1 (row-major h, mf)
    pub h: Vec<f64>,
    pub mr: Vec<f64>,
    pub mf: Vec<f64>,
    pub rw: f64,
    pub lo: f64,
    pub hi: f64,
}

/// Design the MPC for a physics step `dt` (it samples every round(ts/dt) steps).
pub fn mpc_design(spec: &MpcSpec, dt: f64) -> Result<MpcDesign, String> {
    use nalgebra::DMatrix;
    let (a, c, d) = tf_ss(&spec.num, &spec.den)?;
    let n = a.len();
    if n == 0 {
        return Err("the MPC model needs a denominator of degree 1 or more".into());
    }
    if !(spec.ts > 0.0) || !(dt > 0.0) {
        return Err("the MPC sample time must be > 0".into());
    }
    let (np, nc) = (spec.np as usize, spec.nc as usize);
    if np == 0 || nc == 0 || nc > np {
        return Err("MPC horizons: 1 ≤ control horizon ≤ prediction horizon".into());
    }
    if np > 2000 || nc > 50 {
        return Err("MPC horizons: at most 2000 prediction and 50 control samples".into());
    }
    if !(spec.q > 0.0) || spec.r < 0.0 {
        return Err("MPC weights: Q > 0 and R ≥ 0".into());
    }
    let m = ((spec.ts / dt).round() as usize).max(1);
    let ts = m as f64 * dt;
    // x' = A x + B u in controllable canonical form (as tf_deriv)
    let mut aug = DMatrix::<f64>::zeros(n + 1, n + 1);
    for i in 0..n - 1 {
        aug[(i, i + 1)] = 1.0;
    }
    for j in 0..n {
        aug[(n - 1, j)] = -a[j];
    }
    aug[(n - 1, n)] = 1.0;
    let e = (aug * ts).exp();
    let ad = e.view((0, 0), (n, n)).into_owned();
    let bd = e.view((0, n), (n, 1)).into_owned();
    let cr = DMatrix::from_row_slice(1, n, &c);
    // predictions y(k+i) = F_i x + Σ_j Φ_ij U_j  (i = 1..np; inputs beyond nc held)
    let mut f = DMatrix::<f64>::zeros(np, n);
    let mut phi = DMatrix::<f64>::zeros(np, nc);
    let mut apow = DMatrix::<f64>::identity(n, n); // ad^(i-1)
    let mut cab: Vec<f64> = vec![]; // c ad^j bd, j = 0..
    for i in 1..=np {
        cab.push((&cr * &apow * &bd)[(0, 0)]);
        apow = &ad * &apow;
        f.row_mut(i - 1).copy_from(&(&cr * &apow).row(0));
        for j in 0..i {
            phi[(i - 1, j.min(nc - 1))] += cab[i - 1 - j];
        }
        phi[(i - 1, i.min(nc - 1))] += d;
    }
    let mut l = DMatrix::<f64>::identity(nc, nc);
    for j in 1..nc {
        l[(j, j - 1)] = -1.0;
    }
    let h = phi.transpose() * &phi * spec.q + l.transpose() * &l * spec.r;
    if (0..nc).any(|i| !(h[(i, i)] > 1e-14)) {
        return Err("the MPC problem is singular: make the move weight R > 0".into());
    }
    let mr = phi.transpose() * DMatrix::<f64>::from_element(np, 1, 1.0) * spec.q;
    let mf = phi.transpose() * &f * spec.q;
    let rows = |x: &DMatrix<f64>| -> Vec<f64> { (0..x.nrows()).flat_map(|i| (0..x.ncols()).map(move |j| (i, j))).map(|(i, j)| x[(i, j)]).collect() };
    let out = MpcDesign { n, nc, m, ad: rows(&ad), bd: bd.iter().copied().collect(), c, d, h: rows(&h), mr: mr.iter().copied().collect(),
                          mf: rows(&mf), rw: spec.r, lo: spec.lo, hi: spec.hi };
    if out.ad.iter().chain(&out.h).chain(&out.mf).any(|v| !v.is_finite()) {
        return Err("the MPC model gives non-finite predictions (an unstable model over a long horizon?)".into());
    }
    Ok(out)
}

/// The MPC's online part: model state, last move, warm start, sample counter.
#[derive(Clone, Debug)]
pub struct MpcState {
    pub p: MpcDesign,
    pub x: Vec<f64>,
    pub u: f64,
    pub uu: Vec<f64>,
    pub cnt: usize,
}

impl MpcState {
    pub fn new(p: MpcDesign) -> Self {
        MpcState { x: vec![0.0; p.n], u: 0.0, uu: vec![0.0; p.nc], cnt: 0, p }
    }

    /// One physics step: at a sample, estimate the disturbance, solve the QP and apply the first
    /// move; in between, hold it. (The generated Julia `mpc_step!` does exactly the same.)
    pub fn step(&mut self, r: f64, y: f64) -> f64 {
        if self.cnt == 0 {
            let p = &self.p;
            let (n, nc) = (p.n, p.nc);
            let mut ym = p.d * self.u;
            for j in 0..n {
                ym += p.c[j] * self.x[j];
            }
            let dh = y - ym;
            let mut g = vec![0.0; nc];
            for i in 0..nc {
                let mut acc = -(r - dh) * p.mr[i];
                for j in 0..n {
                    acc += p.mf[i * n + j] * self.x[j];
                }
                g[i] = acc;
            }
            g[0] -= p.rw * self.u;
            for i in 0..nc - 1 {
                self.uu[i] = self.uu[i + 1];
            }
            if p.lo < p.hi {
                for i in 0..nc {
                    self.uu[i] = self.uu[i].clamp(p.lo, p.hi);
                }
            }
            box_qp(&p.h, &g, &mut self.uu, (p.lo < p.hi).then_some((p.lo, p.hi)));
            let u = self.uu[0];
            let mut xn = vec![0.0; n];
            for i in 0..n {
                let mut acc = p.bd[i] * u;
                for j in 0..n {
                    acc += p.ad[i * n + j] * self.x[j];
                }
                xn[i] = acc;
            }
            self.x = xn;
            self.u = u;
        }
        self.cnt = (self.cnt + 1) % self.p.m;
        self.u
    }
}

/// The State MPC's offline part (see [`StateMpcSpec`]): the discretised model, the condensed QP
/// ½ Uᵀ h U + gᵀ U with g = gx·x − ref·gr − rd·u_prev·e1, and the tube's feedback gain.
#[derive(Clone, Debug)]
pub struct SMpcDesign {
    /// model order, control horizon, physics steps per sample
    pub n: usize,
    pub nc: usize,
    pub m: usize,
    /// x⁺ = ad·x + bd·u (row-major ad)
    pub ad: Vec<f64>,
    pub bd: Vec<f64>,
    /// row-major h (nc × nc) and gx (nc × n)
    pub h: Vec<f64>,
    pub gx: Vec<f64>,
    pub gr: Vec<f64>,
    pub rd: f64,
    /// the plan's limits (tightened for tube MPC; none when lo >= hi) and the applied input's
    pub vlo: f64,
    pub vhi: f64,
    pub lo: f64,
    pub hi: f64,
    /// tube MPC and its ancillary feedback u = v − k·(x − z)
    pub tube: bool,
    pub k: Vec<f64>,
}

/// Solve the discrete algebraic Riccati equation P = Q + AᵀPA − AᵀPB (r + BᵀPB)⁻¹ BᵀPA by iteration
/// (single input); returns P and the dlqr gain K = (r + BᵀPB)⁻¹ BᵀPA.
fn dare(a: &nalgebra::DMatrix<f64>, b: &nalgebra::DMatrix<f64>, q: &nalgebra::DMatrix<f64>, r: f64)
        -> Option<(nalgebra::DMatrix<f64>, nalgebra::DMatrix<f64>)> {
    // WP62 (F335): the structure-preserving doubling algorithm converges quadratically (about 30
    // steps) where the plain fixed point below needed more than 20 000 for slow, lightly weighted
    // models (Ts = 5 ms, r = 1e4); the fixed point stays as the fallback
    if let Some(pk) = dare_sda(a, b, q, r) {
        return Some(pk);
    }
    let mut p = q.clone();
    for _ in 0..20000 {
        let bp = b.transpose() * &p;
        let s = r + (&bp * b)[(0, 0)];
        if !(s > 0.0) {
            return None;
        }
        let k = (&bp * a) / s;
        let pn = q + a.transpose() * &p * a - (a.transpose() * &p * b) * &k;
        let diff = (&pn - &p).abs().max();
        p = pn;
        if !p.iter().all(|v| v.is_finite()) {
            return None;
        }
        if diff <= 1e-10 * p.abs().max().max(1.0) {
            let bp = b.transpose() * &p;
            let k = (&bp * a) / (r + (&bp * b)[(0, 0)]);
            return Some((p, k));
        }
    }
    None
}

/// The discrete Riccati solution P and gain K = (r + BᵀPB)⁻¹BᵀPA by the doubling algorithm:
/// A₀ = A, G₀ = B r⁻¹ Bᵀ, H₀ = Q; W = I + GₖHₖ; Aₖ₊₁ = AₖW⁻¹Aₖ, Gₖ₊₁ = Gₖ + AₖW⁻¹GₖAₖᵀ,
/// Hₖ₊₁ = Hₖ + AₖᵀHₖW⁻¹Aₖ → P. None when it does not converge or the result does not satisfy
/// the equation.
fn dare_sda(a: &nalgebra::DMatrix<f64>, b: &nalgebra::DMatrix<f64>, q: &nalgebra::DMatrix<f64>, r: f64)
        -> Option<(nalgebra::DMatrix<f64>, nalgebra::DMatrix<f64>)> {
    use nalgebra::DMatrix;
    if !(r > 0.0) {
        return None;
    }
    let n = a.nrows();
    let id = DMatrix::<f64>::identity(n, n);
    let (mut ak, mut gk, mut hk) = (a.clone(), b * b.transpose() / r, q.clone());
    for _ in 0..100 {
        let w = (&id + &gk * &hk).lu();
        let wa = w.solve(&ak)?;
        let wg = w.solve(&gk)?;
        let a1 = &ak * &wa;
        let g1 = &gk + &ak * wg * ak.transpose();
        let h1 = &hk + ak.transpose() * &hk * &wa;
        if !h1.iter().chain(a1.iter()).all(|v| v.is_finite()) {
            return None;
        }
        let diff = (&h1 - &hk).abs().max();
        (ak, gk, hk) = (a1, g1, h1);
        if diff <= 1e-12 * hk.abs().max().max(1.0) {
            break;
        }
    }
    let p = (&hk + hk.transpose()) * 0.5;
    let bp = b.transpose() * &p;
    let s = r + (&bp * b)[(0, 0)];
    if !(s > 0.0) {
        return None;
    }
    let k = (&bp * a) / s;
    // the residual of P = Q + AᵀPA − AᵀPB K
    let res = (q + a.transpose() * &p * a - (a.transpose() * &p * b) * &k - &p).abs().max();
    (res <= 1e-8 * p.abs().max().max(1.0)).then_some((p, k))
}

#[cfg(test)]
mod dare_tests {
    /// WP62: a double integrator sampled at 5 ms with r = 1e4 (MATLAB/CSB dlqr: K = [0.0099965, 0.1414]).
    #[test]
    fn dare_converges_for_slow_models() {
        use nalgebra::DMatrix;
        let ts = 0.005;
        let a = DMatrix::from_row_slice(2, 2, &[1.0, ts, 0.0, 1.0]);
        let b = DMatrix::from_row_slice(2, 1, &[ts * ts / 2.0, ts]);
        let q = DMatrix::from_row_slice(2, 2, &[1.0, 0.0, 0.0, 0.0]);
        let (_, k) = super::dare(&a, &b, &q, 1e4).expect("converges");
        assert!((k[(0, 0)] - 0.0099965).abs() < 1e-6 && (k[(0, 1)] - 0.1414).abs() < 1e-4, "{k}");
    }
}

/// Design the State MPC for a physics step `dt` (it samples every round(ts/dt) steps).
pub fn smpc_design(spec: &StateMpcSpec, dt: f64) -> Result<SMpcDesign, String> {
    use nalgebra::DMatrix;
    let n = spec.b.len();
    if n == 0 {
        return Err("the model needs at least one state (B has one entry per state)".into());
    }
    if spec.a.len() != n * n {
        return Err(format!("A must be {n}×{n} ({} numbers) for the {n} states of B; it has {}", n * n, spec.a.len()));
    }
    if spec.q.len() != n {
        return Err(format!("give one state weight per state ({n})"));
    }
    if spec.q.iter().any(|v| !(*v >= 0.0)) || spec.q.iter().all(|v| *v == 0.0) {
        return Err("state weights: q ≥ 0, and at least one > 0".into());
    }
    if !(spec.r >= 0.0) || !(spec.rd >= 0.0) || spec.r + spec.rd == 0.0 {
        return Err("input weights: r ≥ 0 and rd ≥ 0, not both 0".into());
    }
    if !(spec.ts > 0.0) || !(dt > 0.0) {
        return Err("the MPC sample time must be > 0".into());
    }
    let (np, nc) = (spec.np as usize, spec.nc as usize);
    if np == 0 || nc == 0 || nc > np {
        return Err("MPC horizons: 1 ≤ control horizon ≤ prediction horizon".into());
    }
    if np > 500 || nc > 50 {
        return Err("MPC horizons: at most 500 prediction and 50 control samples".into());
    }
    let limited = spec.lo < spec.hi;
    if spec.tube {
        if !(spec.margin >= 0.0) || (limited && spec.lo + spec.margin >= spec.hi - spec.margin) {
            return Err("tube MPC: the tightening must be ≥ 0 and leave room between the limits (lo + margin < hi − margin)".into());
        }
        if !(spec.rho > 0.0) || !(spec.r > 0.0) {
            return Err("tube MPC: the feedback weight factor ρ and the input weight r must be > 0".into());
        }
    }
    let m = ((spec.ts / dt).round() as usize).max(1);
    let ts = m as f64 * dt;
    let mut aug = DMatrix::<f64>::zeros(n + 1, n + 1);
    for i in 0..n {
        for j in 0..n {
            aug[(i, j)] = spec.a[i * n + j];
        }
        aug[(i, n)] = spec.b[i];
    }
    let e = (aug * ts).exp();
    let ad = e.view((0, 0), (n, n)).into_owned();
    let bd = e.view((0, n), (n, 1)).into_owned();
    let qm = DMatrix::from_diagonal(&nalgebra::DVector::from_column_slice(&spec.q));
    // terminal weight: the infinite-horizon cost of the unconstrained LQR (dlqr's P)
    let (pt, _) = dare(&ad, &bd, &qm, spec.r.max(1e-9 * spec.rd)).ok_or(
        "the discrete Riccati equation has no solution for this model and these weights: check that every unstable \
         state can be moved by the input (B) and is weighted (q > 0)")?;
    // predictions x(k+i) = ad^i x + Σ Φ_ij U_j  (i = 1..np; inputs beyond nc held)
    let mut f = DMatrix::<f64>::zeros(np * n, n);
    let mut phi = DMatrix::<f64>::zeros(np * n, nc);
    let mut apow = DMatrix::<f64>::identity(n, n);
    let mut ab: Vec<DMatrix<f64>> = vec![];
    for i in 1..=np {
        ab.push(&apow * &bd);
        apow = &ad * &apow;
        f.view_mut(((i - 1) * n, 0), (n, n)).copy_from(&apow);
        for j in 0..i {
            let col = j.min(nc - 1);
            let blk = &ab[i - 1 - j];
            for r in 0..n {
                phi[((i - 1) * n + r, col)] += blk[(r, 0)];
            }
        }
    }
    let mut w = DMatrix::<f64>::zeros(np * n, np * n);
    for i in 0..np {
        let blk = if i + 1 == np { &pt } else { &qm };
        w.view_mut((i * n, i * n), (n, n)).copy_from(blk);
    }
    let mut l = DMatrix::<f64>::identity(nc, nc);
    for j in 1..nc {
        l[(j, j - 1)] = -1.0;
    }
    let pw = phi.transpose() * &w;
    let h = &pw * &phi + DMatrix::<f64>::identity(nc, nc) * spec.r + l.transpose() * &l * spec.rd;
    if (0..nc).any(|i| !(h[(i, i)] > 1e-14)) {
        return Err("the MPC problem is singular: make the input weight r > 0".into());
    }
    let gx = &pw * &f;
    // the steady state that holds x1 at 1 (x_ss = Ad·x_ss + Bd·u_ss): the cost is on the deviations from
    // r·(x_ss, u_ss), so a plant that needs an input to stay there reaches r without offset
    let (xss, uss) = steady_state(&ad, &bd);
    let xr = DMatrix::<f64>::from_fn(np * n, 1, |i, _| xss[i % n]);
    let mut gr = &pw * xr;
    if uss != 0.0 {
        gr.add_scalar_mut(spec.r * uss);
    }
    let k = if spec.tube {
        dare(&ad, &bd, &qm, spec.rho * spec.r).ok_or("tube MPC: no stabilising feedback K for these weights")?.1.iter().copied().collect()
    } else {
        vec![0.0; n]
    };
    let rows = |x: &DMatrix<f64>| -> Vec<f64> { (0..x.nrows()).flat_map(|i| (0..x.ncols()).map(move |j| (i, j))).map(|(i, j)| x[(i, j)]).collect() };
    let (vlo, vhi) = if spec.tube && limited { (spec.lo + spec.margin, spec.hi - spec.margin) } else { (spec.lo, spec.hi) };
    let out = SMpcDesign { n, nc, m, ad: rows(&ad), bd: bd.iter().copied().collect(), h: rows(&h), gx: rows(&gx),
                           gr: gr.iter().copied().collect(), rd: spec.rd, vlo, vhi, lo: spec.lo, hi: spec.hi, tube: spec.tube, k };
    if out.ad.iter().chain(&out.h).chain(&out.gx).chain(&out.k).any(|v| !v.is_finite()) {
        return Err("the MPC model gives non-finite predictions (an unstable model over a long horizon?)".into());
    }
    Ok(out)
}

/// The state and input at which x(k+1) = Ad·x + Bd·u holds still with x1 = 1. (e1, 0) exactly when
/// that already holds (a position with nothing pulling it back), and when there is no one answer.
fn steady_state(ad: &nalgebra::DMatrix<f64>, bd: &nalgebra::DMatrix<f64>) -> (Vec<f64>, f64) {
    let n = ad.nrows();
    let mut e1 = vec![0.0; n];
    e1[0] = 1.0;
    let still = (0..n).all(|i| (ad[(i, 0)] - e1[i]).abs() <= 1e-12 * ad.amax().max(1.0));
    if still {
        return (e1, 0.0);
    }
    let m = nalgebra::DMatrix::<f64>::from_fn(n + 1, n + 1, |i, j| match (i < n, j < n) {
        (true, true) => f64::from(u8::from(i == j)) - ad[(i, j)],
        (true, false) => -bd[(i, 0)],
        (false, true) => f64::from(u8::from(j == 0)),
        (false, false) => 0.0,
    });
    let sv = m.clone().svd(false, false).singular_values;
    let rhs = nalgebra::DVector::<f64>::from_fn(n + 1, |i, _| f64::from(u8::from(i == n)));
    match (sv.min() > 1e-12 * sv.max()).then(|| m.lu().solve(&rhs)).flatten() {
        Some(x) => (x.iter().take(n).copied().collect(), x[n]),
        None => (e1, 0.0),
    }
}

/// The State MPC's online part: the plan's state (z: the nominal state for tube MPC), the last plan
/// input, the applied input, warm start, sample counter.
#[derive(Clone, Debug)]
pub struct SMpcState {
    pub p: SMpcDesign,
    pub z: Vec<f64>,
    pub started: bool,
    pub v: f64,
    pub u: f64,
    pub uu: Vec<f64>,
    pub cnt: usize,
}

impl SMpcState {
    pub fn new(p: SMpcDesign) -> Self {
        SMpcState { z: vec![0.0; p.n], started: false, v: 0.0, u: 0.0, uu: vec![0.0; p.nc], cnt: 0, p }
    }

    /// One physics step: at a sample, plan from the measured state (tube MPC: from the nominal state
    /// z, which then moves on with the plan) and apply the first move (tube MPC: plus −K(x − z)); in
    /// between, hold it. (The generated Julia `smpc_step!` does exactly the same.)
    pub fn step(&mut self, r: f64, x: &[f64]) -> f64 {
        if self.cnt == 0 {
            let p = &self.p;
            let (n, nc) = (p.n, p.nc);
            let xm: Vec<f64> = (0..n).map(|i| x.get(i).copied().unwrap_or(0.0)).collect();
            if !self.started {
                self.z = xm.clone();
                self.started = true;
            }
            let base = if p.tube { self.z.clone() } else { xm.clone() };
            let mut g = vec![0.0; nc];
            for i in 0..nc {
                let mut acc = -r * p.gr[i];
                for j in 0..n {
                    acc += p.gx[i * n + j] * base[j];
                }
                g[i] = acc;
            }
            g[0] -= p.rd * self.v;
            for i in 0..nc - 1 {
                self.uu[i] = self.uu[i + 1];
            }
            let lim = p.vlo < p.vhi;
            if lim {
                for i in 0..nc {
                    self.uu[i] = self.uu[i].clamp(p.vlo, p.vhi);
                }
            }
            box_qp(&p.h, &g, &mut self.uu, lim.then_some((p.vlo, p.vhi)));
            let v = self.uu[0];
            let mut u = v;
            if p.tube {
                for j in 0..n {
                    u -= p.k[j] * (xm[j] - self.z[j]);
                }
                if p.lo < p.hi {
                    u = u.clamp(p.lo, p.hi);
                }
                let mut zn = vec![0.0; n];
                for i in 0..n {
                    let mut acc = p.bd[i] * v;
                    for j in 0..n {
                        acc += p.ad[i * n + j] * self.z[j];
                    }
                    zn[i] = acc;
                }
                self.z = zn;
            }
            self.v = v;
            self.u = u;
        }
        self.cnt = (self.cnt + 1) % self.p.m;
        self.u
    }
}

/// Controllable canonical form of num/den: (a1..an, c1..cn, d) for x' = A x + B u, y = C x + d u.
fn tf_ss(num: &[f64], den: &[f64]) -> Result<(Vec<f64>, Vec<f64>, f64), String> {
    let den: Vec<f64> = den.iter().copied().skip_while(|v| *v == 0.0).collect();
    let num: Vec<f64> = num.iter().copied().skip_while(|v| *v == 0.0).collect();
    if den.is_empty() {
        return Err("the denominator is zero".into());
    }
    if num.len() > den.len() {
        return Err("improper transfer function (numerator degree > denominator degree)".into());
    }
    let n = den.len() - 1;
    let a: Vec<f64> = den.iter().map(|v| v / den[0]).collect(); // a[0] = 1
    let mut b = vec![0.0; n + 1];
    for (i, v) in num.iter().enumerate() {
        b[n + 1 - num.len() + i] = v / den[0];
    }
    let d = b[0];
    // y = sum_i (b_{n+1-i} - a_{n+1-i} d) x_i ; x_n' = -sum a_{n+1-i} x_i + u
    let ai: Vec<f64> = (1..=n).map(|i| a[n + 1 - i]).collect();
    let ci: Vec<f64> = (1..=n).map(|i| b[n + 1 - i] - a[n + 1 - i] * d).collect();
    Ok((ai, ci, d))
}

fn tf_deriv(x: &[f64], a: &[f64], u: f64) -> Vec<f64> {
    let n = x.len();
    let mut dx = vec![0.0; n];
    for i in 0..n.saturating_sub(1) {
        dx[i] = x[i + 1];
    }
    if n > 0 {
        dx[n - 1] = u - a.iter().zip(x).map(|(a, x)| a * x).sum::<f64>();
    }
    dx
}

impl BKind {
    /// Problems with a signal block's parameters (a transfer function that cannot be realised, an
    /// MPC that cannot be designed …) for a physics step `dt`.
    pub fn check_signal(&self, dt: f64) -> Result<(), String> {
        match self {
            BKind::LeadLag { z, p, .. } if *z == 0.0 || *p == 0.0 => Err("the zero and the pole must not be 0".into()),
            BKind::StateFeedback { k, .. } if k.is_empty() => Err("give at least one gain".into()),
            BKind::Mpc(m) => mpc_design(m, dt).map(|_| ()),
            BKind::StateMpc(m) => smpc_design(m, dt).map(|_| ()),
            k => match block_tf(k) {
                Some((num, den)) => tf_ss(&num, &den).map(|_| ()),
                None => Ok(()),
            },
        }
    }
}

impl BKind {
    /// Problems with an Arduino block's pins on the board chosen in Model settings.
    pub fn check_pins(&self, p: &crate::arduino::Pins) -> Result<(), String> {
        use crate::arduino::{pin_list, MEGA};
        // a pin that only the Mega has: say where to choose it
        let mega = |on_mega: bool| if on_mega && p != &MEGA {
            ". A Mega 2560 (MinSeg) can: choose it as the Board in Model settings ▸ Arduino"
        } else { "" };
        let digital = |pin: u8| if p.digital.contains(&pin) { Ok(()) } else {
            Err(format!("pin {pin} cannot be used on {}: use digital pins 2 … {} (0 and 1 carry the USB serial){}", p.name,
                        p.digital.last().unwrap(), mega(MEGA.digital.contains(&pin))))
        };
        let pwm = |pin: u8| if p.pwm.contains(&pin) { Ok(()) } else {
            Err(format!("pin {pin} has no PWM on {}: use a pin marked ~ ({}){}", p.name, pin_list(p.pwm), mega(MEGA.pwm.contains(&pin))))
        };
        match *self {
            BKind::ArduinoAnalogIn { pin } if !p.analog.contains(&pin) =>
                Err(format!("A{pin} is not an analog input of {}: use A0 … A{}{}", p.name, p.analog.last().unwrap(), mega(MEGA.analog.contains(&pin)))),
            BKind::ArduinoDigitalIn { pin } | BKind::ArduinoDigitalOut { pin } => digital(pin),
            BKind::ArduinoPwm { pin } => pwm(pin),
            BKind::ArduinoEncoder { pin_a, pin_b } => {
                if !p.interrupt.contains(&pin_a) {
                    return Err(format!("channel A must be an interrupt pin ({} on {}){}", pin_list(p.interrupt), p.name,
                                       mega(MEGA.interrupt.contains(&pin_a))));
                }
                digital(pin_b)?;
                if pin_a == pin_b { Err("channels A and B must be two different pins".into()) } else { Ok(()) }
            }
            BKind::ArduinoMotor { pin_a, pin_b, supply } => {
                pwm(pin_a)?;
                pwm(pin_b)?;
                if pin_a == pin_b {
                    return Err("inputs A and B must be two different pins".into());
                }
                if supply.is_finite() && supply > 0.0 { Ok(()) } else { Err("the supply voltage must be more than 0 V".into()) }
            }
            _ => Ok(()),
        }
    }
}

impl Diagram {
    /// Does the block's output depend directly (in the same step) on its inputs?
    fn feedthrough(k: &BKind) -> bool {
        match k {
            BKind::Integrator { .. } => false,
            // Ki only: the output is the integral so far
            BKind::Pid { kp, kd, .. } => *kp != 0.0 || *kd != 0.0,
            BKind::TransferFcn { .. } | BKind::LeadLag { .. } => block_tf(k).and_then(|(n, d)| tf_ss(&n, &d).ok()).map(|(_, _, d)| d != 0.0).unwrap_or(true),
            _ => true,
        }
    }

    /// The blocks evaluated as signal blocks, in diagram order: everything but the MuJoCo blocks,
    /// sinks (Scope, Display, To File, To Workspace) and the Electrical blocks without a signal port (resistors, capacitors …).
    fn signal_blocks(&self) -> Vec<&Block> {
        self.blocks.iter().filter(|b| !b.kind.btype().is_physical() && !b.kind.btype().is_sink()
            && (!b.kind.btype().is_electrical() || b.kind.fixed_source().is_some()
                || b.kind.ports().iter().any(|p| matches!(p.kind, PortKind::In | PortKind::Out)))).collect()
    }

    /// The physics step h the diagram runs at.
    fn step_h(&self) -> f64 {
        if self.timestep > 0.0 { self.timestep } else { 0.001 }
    }

    /// The signal blocks' problems, found without building the mechanics (F117): parameter errors
    /// and an algebraic loop (errors), unconnected inputs and MPC sample times (warnings), and the
    /// evaluation order (empty when there is an error).
    fn signal_graph(&self, dt: f64) -> (Vec<Issue>, Vec<Issue>, Vec<u32>) {
        // signal blocks in evaluation order (with the Electrical blocks that have a signal port:
        // sources, sensors, converters)
        let sig: Vec<&Block> = self.signal_blocks();
        let mut errors = vec![];
        let mut warnings = vec![];
        let circ = match self.circuit() {
            Ok(Some((c, w))) => {
                warnings.extend(w);
                Some(c)
            }
            Ok(None) => None,
            Err(e) => {
                errors.push(e);
                None
            }
        };
        let dt_model = dt;
        for b in &sig {
            if let Err(e) = b.kind.check_signal(dt_model).and_then(|_| b.kind.check_pins(crate::arduino::pins(&self.arduino.board))) {
                errors.push(err(Some(b.id), format!("{}: {e}", b.name)));
            }
            // the model runs open loop (no state estimate): an unstable one drifts from the plant for good
            if let BKind::Mpc(m) = &b.kind {
                let poles = crate::linalg::roots(&m.den);
                let tol = crate::core::marginal_tol(&poles);
                if let Some(p) = poles.iter().filter(|p| p.re > tol).max_by(|a, b| a.re.total_cmp(&b.re)) {
                    let im = if p.im.abs() > tol { format!(" ± {}j", crate::core::fmt(p.im.abs())) } else { String::new() };
                    warnings.push(warn(Some(b.id), format!("{}: its model G(s) is unstable (a pole at s = {}{im}). The MPC predicts with \
                        the model alone, so a small disturbance or model error makes the output run away. Use State MPC or State \
                        Feedback, which work from the measured state", b.name, crate::core::fmt(p.re))));
                }
            }
            let mpc_ts = match &b.kind { BKind::Mpc(m) => Some(m.ts), BKind::StateMpc(m) => Some(m.ts), _ => None };
            if let Some(ts) = mpc_ts {
                let r = ts / dt_model;
                if ts > 0.0 && (r - r.round()).abs() > 1e-6 * r.max(1.0) {
                    let every = r.round().max(1.0);
                    warnings.push(warn(Some(b.id), format!("{}: sample time {} s is not a multiple of the step h = {} s; it runs every {} steps = {} s",
                        b.name, ts, dt_model, every, crate::core::fmt(every * dt_model))));
                }
            }
            for p in b.kind.ports().iter().filter(|p| p.kind == PortKind::In) {
                if self.source_of(&PortRef::new(b.id, &p.name)).is_none() {
                    warnings.push(warn(Some(b.id), format!("{}.{} is not connected (input 0)", b.name, p.name)));
                }
            }
        }
        // Arduino: a pin used by two blocks, one of them writing it or counting on it
        let mut used: Vec<(u8, bool, &Block)> = vec![]; // (digital pin, read-only use, block)
        for b in &sig {
            let pins: Vec<(u8, bool)> = match b.kind {
                BKind::ArduinoDigitalIn { pin } => vec![(pin, true)],
                BKind::ArduinoDigitalOut { pin } | BKind::ArduinoPwm { pin } => vec![(pin, false)],
                BKind::ArduinoEncoder { pin_a, pin_b } | BKind::ArduinoMotor { pin_a, pin_b, .. } => vec![(pin_a, false), (pin_b, false)],
                _ => continue,
            };
            for (pin, ro) in pins {
                if let Some((_, _, o)) = used.iter().find(|(p, r, o)| *p == pin && !(*r && ro) && o.id != b.id) {
                    errors.push(err(Some(b.id), format!("{}: pin D{pin} is also used by {}: give each output and encoder a pin of its own",
                                                        b.name, o.name)));
                }
                used.push((pin, ro, b));
            }
        }
        // what the sketch has room for: 16 channels (one per block), 2 encoders
        let io: Vec<&Block> = sig.iter().filter(|b| matches!(b.kind, BKind::ArduinoAnalogIn { .. } | BKind::ArduinoDigitalIn { .. }
            | BKind::ArduinoDigitalOut { .. } | BKind::ArduinoPwm { .. } | BKind::ArduinoEncoder { .. } | BKind::ArduinoMotor { .. }
            | BKind::ArduinoImu { .. })).copied().collect();
        let encs: Vec<&Block> = io.iter().filter(|b| matches!(b.kind, BKind::ArduinoEncoder { .. })).copied().collect();
        for (list, most, what) in [(&io, crate::arduino::MAX_CHANNELS, "Arduino blocks"), (&encs, crate::arduino::MAX_ENCODERS, "Encoder blocks")] {
            if list.len() > most {
                errors.push(err(Some(list[most].id), format!("the model has {} {what}, and the board's sketch takes at most {most}: remove {} ({} is \
                                                               the first too many)", list.len(), list.len() - most, list[most].name)));
            }
        }
        // the motion sensor's two wires carry nothing else
        if let Some(imu) = sig.iter().find(|b| matches!(b.kind, BKind::ArduinoImu { .. })) {
            let p = crate::arduino::pins(&self.arduino.board);
            for (pin, _, b) in used.iter().filter(|u| p.i2c.contains(&u.0)) {
                errors.push(err(Some(b.id), format!("{}: pin D{pin} is SDA or SCL, used by {}: use another pin", b.name, imu.name)));
            }
            for b in &sig {
                if let BKind::ArduinoAnalogIn { pin } = b.kind && p.i2c_analog.contains(&pin) {
                    errors.push(err(Some(b.id), format!("{}: A{pin} is SDA or SCL, used by {}: use another pin", b.name, imu.name)));
                }
            }
        }
        // Display, To File, To Workspace: a name each, and something to show or write
        let mut targets: Vec<(String, &Block)> = vec![];
        for b in self.blocks.iter() {
            let target = match &b.kind {
                BKind::ToWorkspace { var } => {
                    if let Err(e) = julia_var_ok(var) {
                        errors.push(err(Some(b.id), format!("{}: {e}", b.name)));
                    } else if julia_hides(var) {
                        warnings.push(warn(Some(b.id), format!("{}: the variable '{var}' hides Julia's own {var} in Julia Editor: \
                                                                another name is safer, e.g. {var}_out", b.name)));
                    }
                    format!("var {var}")
                }
                BKind::ToFile { file } => {
                    if file.trim().is_empty() {
                        errors.push(err(Some(b.id), format!("{}: give the file a name, e.g. out.csv", b.name)));
                    }
                    format!("file {}", file_key(&sink_file_path(file, std::path::Path::new(""))))
                }
                BKind::StopSim { limit } => {
                    if !limit.is_finite() || *limit < 0.0 {
                        errors.push(err(Some(b.id), format!("{}: the limit must be 0 or more (it is compared with the size of u)", b.name)));
                    }
                    if let Some(j) = self.blocks.iter().find(|b| matches!(b.kind, BKind::JuliaFcn { .. })) {
                        warnings.push(warn(Some(b.id), format!("{} does not act in this model: with the Julia Function {} it runs in \
                                                                Julia, which leaves Stop Simulation blocks out", b.name, j.name)));
                    }
                    String::new()
                }
                BKind::Display { .. } => String::new(),
                _ => continue,
            };
            if self.source_of(&PortRef::new(b.id, "u")).is_none() {
                warnings.push(warn(Some(b.id), format!("{}.u is not connected: it has nothing to {}", b.name,
                    match b.kind { BKind::Display { .. } => "show", BKind::StopSim { .. } => "watch", _ => "write" })));
            }
            if !target.is_empty() {
                if let Some((_, o)) = targets.iter().find(|(t, _)| *t == target) {
                    let what = if target.starts_with("var") { "variable" } else { "file" };
                    errors.push(err(Some(b.id), format!("{}: {} also writes this {what}: give each block its own", b.name, o.name)));
                }
                targets.push((target, b));
            }
        }
        if !errors.is_empty() {
            return (errors, warnings, vec![]);
        }
        let ids: Vec<u32> = sig.iter().map(|b| b.id).collect();
        let mut indeg: HashMap<u32, usize> = ids.iter().map(|&i| (i, 0)).collect();
        let mut deps: HashMap<u32, Vec<u32>> = HashMap::new();
        for b in &sig {
            if !Self::feedthrough(&b.kind) {
                continue;
            }
            for p in b.kind.ports().iter().filter(|p| p.kind == PortKind::In) {
                if let Some(r) = self.source_of(&PortRef::new(b.id, &p.name)) {
                    if indeg.contains_key(&r.block) {
                        *indeg.get_mut(&b.id).unwrap() += 1;
                        deps.entry(r.block).or_default().push(b.id);
                    }
                }
            }
        }
        // a circuit's output follows its inputs at once where D ≠ 0 (a sensor across a source)
        if let Some(c) = &circ {
            for (j, o) in c.outputs.iter().enumerate() {
                for (i, inp) in c.inputs.iter().enumerate() {
                    if c.d[(j, i)] != 0.0 && inp.0 != o.0 && indeg.contains_key(&o.0) && indeg.contains_key(&inp.0) {
                        *indeg.get_mut(&o.0).unwrap() += 1;
                        deps.entry(inp.0).or_default().push(o.0);
                    }
                }
            }
        }
        let mut order = vec![];
        let mut q: VecDeque<u32> = ids.iter().copied().filter(|i| indeg[i] == 0).collect();
        while let Some(i) = q.pop_front() {
            order.push(i);
            for &j in deps.get(&i).map(|v| v.as_slice()).unwrap_or(&[]) {
                let e = indeg.get_mut(&j).unwrap();
                *e -= 1;
                if *e == 0 {
                    q.push_back(j);
                }
            }
        }
        if order.len() < ids.len() {
            // the blocks left are on a loop or downstream of one: drop those that feed nothing left
            let mut left: Vec<u32> = ids.iter().copied().filter(|i| !order.contains(i)).collect();
            loop {
                let keep: Vec<u32> = left.iter().copied()
                    .filter(|i| deps.get(i).is_some_and(|d| d.iter().any(|j| left.contains(j)))).collect();
                if keep.len() == left.len() {
                    break;
                }
                left = keep;
            }
            let names: Vec<String> = left.iter().map(|i| self.block(*i).unwrap().name.clone()).collect();
            let through_circuit = left.iter().any(|i| self.block(*i).is_some_and(|b| b.kind.btype().is_electrical()));
            let mut e = err(left.first().copied(), format!("algebraic loop through {} (outlined in red) — put an Integrator, a Transfer Fcn \
                with more poles than zeros or a PID with Ki only (Kp = Kd = 0) in the loop{}", names.join(" → "),
                if through_circuit { "; in a circuit, an inductor or capacitor between the source and the sensor also breaks it" } else { "" }));
            e.blocks = left;
            return (vec![e], warnings, vec![]);
        }
        (vec![], warnings, order)
    }

    /// Every problem of the diagram, as the Model Builder lists it: the signal blocks' first, then
    /// the mechanics' (errors and warnings), each pointing at a top-level block.
    pub fn issues(&self, model_name: &str) -> Vec<Issue> {
        let mut v = self.signal_issues();
        match self.physics(model_name) {
            Ok(ph) => v.extend(ph.warnings),
            Err(e) => v.extend(e),
        }
        v.dedup();
        v
    }

    /// The names of the blocks down `path`, as the canvas shows them ("Motor/Armature").
    fn path_name(&self, path: &[u32]) -> String {
        let mut at = self;
        let mut names = vec![];
        for id in path {
            let Some(b) = at.block(*id) else { break };
            names.push(b.name.clone());
            if let BKind::Subsystem { inner, .. } = &b.kind {
                at = inner;
            }
        }
        names.join("/")
    }

    /// `text` with the flat copy's block names ("MinSeg_Tilt") replaced by paths ("MinSeg/Tilt").
    fn paths_for_copies(&self, flat: &Diagram, origin: &HashMap<u32, Vec<u32>>, mut text: String) -> String {
        let mut inner: Vec<(&str, String)> = flat.blocks.iter()
            .filter_map(|b| origin.get(&b.id).filter(|p| p.len() > 1).map(|p| (b.name.as_str(), self.path_name(p)))).collect();
        inner.sort_by_key(|(name, _)| std::cmp::Reverse(name.len()));
        for (name, path) in inner {
            text = text.replace(name, &path);
        }
        text
    }

    /// Problems found on the flat copy, named as the canvas shows them: a block inside a subsystem
    /// by its path ("Motor/Armature", not the copy's "Motor_Armature"), and an input left open by
    /// the outermost port that is really unconnected ("Motor: input V"), once however many inner
    /// blocks it feeds.
    fn name_as_seen(&self, flat: &Diagram, origin: &HashMap<u32, Vec<u32>>, issues: &mut Vec<Issue>) {
        let path_name = |path: &[u32]| self.path_name(path);
        // what is open behind the input `port` of the block at `path`
        let open_at = |path: &[u32], port: &str| -> Option<String> {
            let (mut path, mut port) = (path.to_vec(), port.to_string());
            for _ in 0..100 {
                let (&id, up) = path.split_last()?;
                let level = self.at_path(up)?;
                let Some(src) = level.source_of(&PortRef::new(id, &port)) else {
                    return Some(match level.block(id) {
                        Some(b) if b.kind == BKind::Outport => format!("{}: output {} is not connected inside (it is 0)", path_name(up), b.name),
                        _ => format!("{}: input {port} is not connected (it is 0)", path_name(&path)),
                    });
                };
                let s = level.block(src.block)?;
                match &s.kind {
                    BKind::Inport => {
                        port = s.name.clone();
                        path = up.to_vec();
                    }
                    BKind::Subsystem { inner, .. } => {
                        let o = inner.blocks.iter().find(|x| x.kind == BKind::Outport && x.name == src.port)?;
                        path = [up, &[s.id, o.id]].concat();
                        port = "u".into();
                    }
                    _ => return None,
                }
            }
            None
        };
        for i in issues.iter_mut() {
            let Some((b, path)) = i.block.and_then(|id| Some((flat.block(id)?, origin.get(&id)?))).filter(|(_, p)| p.len() > 1) else { continue };
            // "<name>.<port> is not connected…": a signal input is traced out to the open port
            let open = i.msg.strip_prefix(&format!("{}.", b.name)).and_then(|rest| rest.split_once(" is not connected"))
                .filter(|(port, _)| b.kind.ports().iter().any(|p| p.name == *port && p.kind == PortKind::In))
                .and_then(|(port, _)| open_at(path, port));
            match open {
                Some(msg) => i.msg = msg,
                None => i.msg = i.msg.replace(&b.name, &path_name(path)),
            }
        }
        let mut seen = std::collections::HashSet::new();
        issues.retain(|i| seen.insert((i.msg.clone(), i.error)));
    }

    /// The signal blocks' errors and warnings (see `signal_graph`); inside a subsystem they point
    /// at the subsystem block.
    pub fn signal_issues(&self) -> Vec<Issue> {
        if self.needs_flatten() {
            let (flat, origin) = self.flatten();
            let top = |b: u32| origin.get(&b).and_then(|p| p.first().copied());
            let mut v = flat.signal_issues();
            self.name_as_seen(&flat, &origin, &mut v);
            return v.into_iter().map(|mut i| {
                i.block = i.block.and_then(top);
                let mut bl: Vec<u32> = i.blocks.iter().filter_map(|b| top(*b)).collect();
                bl.dedup();
                i.blocks = bl;
                i
            }).collect();
        }
        let (mut e, w, _) = self.signal_graph(self.step_h());
        e.extend(w);
        e
    }

    /// Simulate for `stop_time` seconds. Returns the time, the joint positions (for 3-D replay)
    /// and every Scope's traces.
    pub fn simulate(&self, model_name: &str) -> Result<SimOut, Vec<Issue>> {
        self.simulate_with(model_name, &AtomicBool::new(false), &AtomicU32::new(0))
    }

    /// [`simulate`](Self::simulate) that can be stopped from another thread: setting `cancel` ends
    /// the run early (the result so far is returned, with `stopped_at`), and `progress` is kept at
    /// the done fraction × 1000.
    pub fn simulate_with(&self, model_name: &str, cancel: &AtomicBool, progress: &AtomicU32) -> Result<SimOut, Vec<Issue>> {
        self.run_inner(model_name, cancel, progress, None)
    }

    /// A run with Arduino blocks (Connected IO): as [`simulate_with`](Self::simulate_with), but the
    /// Arduino blocks read and write `hw.board` every sample time Ts ([`ArduinoCfg`]), the run keeps
    /// to the wall clock, and `hw.live` follows it. Every output is switched off when the run ends.
    pub fn simulate_hw(&self, model_name: &str, cancel: &AtomicBool, progress: &AtomicU32, hw: &mut HwRun) -> Result<SimOut, Vec<Issue>> {
        self.run_inner(model_name, cancel, progress, Some(hw))
    }

    /// Does the model (or a subsystem in it) have an Arduino block?
    pub fn has_arduino(&self) -> bool {
        self.blocks.iter().any(|b| b.kind.btype().is_arduino()
            || matches!(&b.kind, BKind::Subsystem { inner, .. } if inner.has_arduino()))
    }

    fn run_inner(&self, model_name: &str, cancel: &AtomicBool, progress: &AtomicU32, mut hw: Option<&mut HwRun>) -> Result<SimOut, Vec<Issue>> {
        if self.needs_flatten() {
            // problems inside a subsystem point at the subsystem block
            let (flat, origin) = self.flatten();
            let (_, names) = self.flat_names();
            let top = |b: u32| origin.get(&b).and_then(|p| p.first().copied());
            // F169: the masks' problems belong to this run too (the flat model has no masks)
            let mask = self.mask_issues();
            if mask.iter().any(|i| i.error) {
                return Err(mask.into_iter().filter(|i| i.error).collect());
            }
            return flat.run_inner(model_name, cancel, progress, hw).map(|mut out| {
                for t in out.scopes.iter_mut().flat_map(|sd| sd.traces.iter_mut()) {
                    if let Some(n) = names.get(&t.0) { t.0 = n.clone(); }
                }
                for sk in out.sinks.iter_mut() {
                    if let Some(p) = origin.get(&sk.block) { sk.path = p.clone(); }
                    if let Some(n) = names.get(&sk.signal) { sk.signal = n.clone(); }
                }
                for w in out.warnings.iter_mut() {
                    w.block = w.block.and_then(top);
                }
                out.warnings.extend(mask);
                out
            }).map_err(|v| v.into_iter().map(|mut i| {
                i.block = i.block.and_then(top);
                let mut bl: Vec<u32> = i.blocks.iter().filter_map(|b| top(*b)).collect();
                bl.dedup();
                i.blocks = bl;
                i
            }).collect());
        }
        // N2: a Julia Function block's code is Julia: such a model runs in Julia (KinetusLab's ▶ Run
        // sends it to Julia Editor)
        if let Some(b) = self.blocks.iter().find(|b| matches!(b.kind, BKind::JuliaFcn { .. })) {
            return Err(vec![Issue { block: Some(b.id), msg: format!("{}: a Julia Function block runs in Julia: run this model \
                in Julia Editor (KinetusLab's ▶ Run does it for you)", b.name), error: true, blocks: vec![], path: vec![] }]);
        }
        // the signal blocks first and on their own, so an algebraic loop is reported even when the
        // mechanics do not build (F117)
        let (sig_errors, sig_warnings, order) = self.signal_graph(self.step_h());
        let ph = match self.physics(model_name) {
            Ok(ph) => ph,
            Err(mut e) => {
                let mut all = sig_errors;
                all.append(&mut e);
                return Err(all);
            }
        };
        if !sig_errors.is_empty() {
            return Err(sig_errors);
        }
        // Arduino blocks talk to a real board: only ▶ Run (simulate_hw) gives them one
        let io_blocks: Vec<&Block> = self.blocks.iter().filter(|b| b.kind.btype().is_arduino()).collect();
        if hw.is_none() {
            if let Some(b) = io_blocks.first() {
                return Err(vec![err(Some(b.id), format!("{}: an Arduino block reads or writes a real board, so only ▶ Run in the \
                    Model Builder runs this model (with the board connected)", b.name))]);
            }
        }
        let model = Model::from_xml(&ph.xml, None).map_err(|e| vec![err(None, format!("MuJoCo could not compile the model: {e}"))])?;
        let mut warnings = sig_warnings;
        warnings.extend(ph.warnings.iter().cloned());
        if let Some(w) = crate::core::Plant::new(&ph.xml, &format!("scape:{model_name}"), None, None, None).ok()
            .and_then(|p| self.coarse_step(&p)) {
            warnings.push(warn(None, w));
        }

        // value slots: one per output port
        let mut slot: HashMap<PortRef, usize> = HashMap::new();
        for b in &self.blocks {
            for p in b.kind.ports() {
                if p.kind == PortKind::Out {
                    let n = slot.len();
                    slot.insert(PortRef::new(b.id, &p.name), n);
                }
            }
        }
        let src = |b: u32, p: &str| -> Option<usize> { self.source_of(&PortRef::new(b, p)).and_then(|r| slot.get(r).copied()) };

        // plant outputs
        let mut sens: Vec<(usize, usize, usize)> = vec![]; // (slot, sensor address, component)
        for (b, p, sn, comp) in &ph.sensors {
            let id = model.name2id(mjtObj_::mjOBJ_SENSOR, sn).ok_or_else(|| vec![err(Some(*b), format!("sensor {sn} missing"))])?;
            sens.push((slot[&PortRef::new(*b, p)], model.sensor_adr()[id] as usize, *comp));
        }
        // plant inputs
        let mut acts: Vec<(Option<usize>, usize)> = vec![];
        for (b, p, an) in &ph.actuators {
            let id = model.name2id(mjtObj_::mjOBJ_ACTUATOR, an).ok_or_else(|| vec![err(Some(*b), format!("actuator {an} missing"))])?;
            acts.push((src(*b, p), id));
        }

        let blocks: Vec<&Block> = order.iter().map(|i| self.block(*i).unwrap()).collect();
        let inputs: Vec<Vec<Option<usize>>> = blocks.iter()
            .map(|b| b.kind.ports().iter().filter(|p| p.kind == PortKind::In).map(|p| src(b.id, &p.name)).collect()).collect();
        // each block's (first) output; a circuit's source block has none
        let outs: Vec<Option<usize>> = blocks.iter()
            .map(|b| b.kind.ports().iter().find(|p| p.kind == PortKind::Out).and_then(|p| slot.get(&PortRef::new(b.id, &p.name)).copied())).collect();
        // the circuit, stepped exactly over h with its inputs held (zero-order hold)
        let mut circ = match self.circuit() {
            Ok(Some((c, _))) => Some(CircuitRun::new(c, model.timestep())),
            Ok(None) => None,
            Err(e) => return Err(vec![e]),
        };
        let mut states: Vec<St> = blocks.iter().map(|b| match &b.kind {
            BKind::Integrator { x0 } => St::Int(*x0),
            BKind::Pid { .. } => St::Pid { i: 0.0, f: 0.0, e_prev: None },
            BKind::TransferFcn { .. } | BKind::LeadLag { .. } => {
                let (num, den) = block_tf(&b.kind).unwrap();
                let (a, c, d) = tf_ss(&num, &den).unwrap();
                St::Tf { x: vec![0.0; a.len()], a, c, d }
            }
            BKind::Relay { .. } => St::Relay(false),
            BKind::Mpc(m) => St::Mpc(Box::new(MpcState::new(mpc_design(m, model.timestep()).unwrap()))),
            BKind::StateMpc(m) => St::SMpc(Box::new(SMpcState::new(smpc_design(m, model.timestep()).unwrap()))),
            _ => St::None,
        }).collect();

        // scopes
        let mut scopes: Vec<(ScopeData, Vec<Option<usize>>)> = vec![];
        for b in self.blocks.iter().filter(|b| b.kind.btype() == BType::Scope) {
            let mut sd = ScopeData { block: b.id, name: b.name.clone(), traces: vec![], reference: vec![] };
            let mut srcs = vec![];
            for p in b.kind.ports() {
                if let Some(r) = self.source_of(&PortRef::new(b.id, &p.name)) {
                    let unit = self.port(r).map(|p| p.unit).unwrap_or("");
                    sd.traces.push((self.signal_name(r), unit.to_string(), vec![]));
                    sd.reference.push(self.is_reference(r));
                    srcs.push(slot.get(r).copied());
                }
            }
            scopes.push((sd, srcs));
        }
        // Display, To File and To Workspace
        let mut sinks: Vec<(SinkData, Option<usize>)> = self.sink_sources().into_iter().map(|(sk, r)| (sk, slot.get(&r).copied())).collect();

        // Stop Simulation blocks: name, input, limit
        let stops: Vec<(String, Option<usize>, f64)> = self.blocks.iter().filter_map(|b| match b.kind {
            BKind::StopSim { limit } => self.source_of(&PortRef::new(b.id, "u")).map(|r| (b.name.clone(), slot.get(r).copied(), limit)),
            _ => None,
        }).collect();

        // initial state
        let mut d = Data::new(&model);
        let (qadr, vadr) = (model.jnt_qposadr().to_vec(), model.jnt_dofadr().to_vec());
        for (b, jn, q0, v0) in &ph.joints {
            if let Some(j) = model.name2id(mjtObj_::mjOBJ_JOINT, jn) {
                d.qpos()[qadr[j] as usize] = *q0;
                d.qvel()[vadr[j] as usize] = *v0;
            } else {
                return Err(vec![err(Some(*b), format!("joint {jn} missing"))]);
            }
        }
        let dt = model.timestep();
        let rk4 = self.integrator == Integrator::Rk4;
        let n = steps_for(self.stop_time, dt);
        let t_last = (n - 1) as f64 * dt;
        if n == MAX_STEPS && t_last < self.stop_time - 0.6 * dt {
            warnings.push(warn(None, format!("the run ends at t = {} s, not at the stop time {} s: with h = {} s that is the most a run \
                can have (2 million steps). Make the stop time shorter or the time step h longer",
                crate::core::fmt(t_last), crate::core::fmt(self.stop_time), crate::core::fmt(dt))));
        }
        let nq = model.nq();
        let mut out = SimOut { nq, xml: ph.xml.clone(), h: dt, integrator: if rk4 { "rk4".into() } else { model.integrator_name().into() },
                               ..Default::default() };
        out.t.reserve(n);
        out.qpos.reserve(n * nq);
        let mut val = vec![0.0; slot.len()];
        let get = |val: &[f64], s: Option<usize>| s.map_or(0.0, |s| val[s]);

        // Arduino Connected IO: the channels (inputs and outputs in block order), the block → channel
        // maps, every how many steps the board is read and written
        let mut chans = vec![];
        let mut hw_in_idx: Vec<Option<usize>> = vec![None; blocks.len()];
        // (block index, kind, block input → value sent), in channel order; board reading → block output
        let mut hw_out: Vec<(usize, crate::arduino::IoKind, f64)> = vec![];
        let mut hw_scale: Vec<f64> = vec![];
        for (k, b) in blocks.iter().enumerate() {
            use crate::arduino::{IoChan, IoKind};
            let ch = match b.kind {
                BKind::ArduinoAnalogIn { pin } => IoChan { kind: IoKind::AnalogIn, pin, pin2: 0 },
                BKind::ArduinoDigitalIn { pin } => IoChan { kind: IoKind::DigitalIn, pin, pin2: 0 },
                BKind::ArduinoEncoder { pin_a, pin_b } => IoChan { kind: IoKind::Encoder, pin: pin_a, pin2: pin_b },
                BKind::ArduinoDigitalOut { pin } => IoChan { kind: IoKind::DigitalOut, pin, pin2: 0 },
                BKind::ArduinoPwm { pin } => IoChan { kind: IoKind::Pwm, pin, pin2: 0 },
                BKind::ArduinoMotor { pin_a, pin_b, .. } => IoChan { kind: IoKind::Motor, pin: pin_a, pin2: pin_b },
                BKind::ArduinoImu { signal } => IoChan { kind: IoKind::Imu, pin: signal as u8, pin2: 0 },
                _ => continue,
            };
            if ch.kind.is_input() {
                hw_in_idx[k] = Some(hw_scale.len());
                hw_scale.push(if let BKind::ArduinoImu { signal } = b.kind { signal.scale() } else { 1.0 });
            } else {
                hw_out.push((k, ch.kind, if let BKind::ArduinoMotor { supply, .. } = b.kind { 255.0 / supply } else { 1.0 }));
            }
            chans.push(ch);
        }
        let io_every = ((self.arduino.ts / dt).round() as usize).max(1);
        if !chans.is_empty() {
            let ts = io_every as f64 * dt;
            if (ts - self.arduino.ts).abs() > 1e-9 + 1e-6 * self.arduino.ts {
                warnings.push(warn(None, format!("Arduino: the sample time Ts = {} s is not a multiple of the time step h = {} s: \
                    the board is read and written every {} s", crate::core::fmt(self.arduino.ts), crate::core::fmt(dt), crate::core::fmt(ts))));
            }
            if let Some(h) = hw.as_mut() {
                if let Err(e) = h.board.configure(&chans) {
                    return Err(vec![err(io_blocks.first().map(|b| b.id), format!("Arduino: {e}"))]);
                }
                if let Some(l) = &h.live {
                    if let Ok(mut l) = l.lock() {
                        *l = Live { started: true, scopes: scopes.iter().map(|(sd, _)| ScopeData {
                            traces: sd.traces.iter().map(|(a, u, _)| (a.clone(), u.clone(), vec![])).collect(), ..sd.clone() }).collect(),
                            ..Default::default() };
                    }
                }
            }
        }
        let hw_on = !chans.is_empty() && hw.is_some();
        // B3: a board's input is held between its samples, a staircase: the D term of a PID that follows one is
        // computed once per sample with Ts, or it would see a jump of Ts·ė in one step h (ten times ė). P and
        // I stay at h: a filter between the board and the PID ripples within Ts, and the PID needs its mean
        if hw_on {
            let mut fed: BTreeSet<u32> = blocks.iter().zip(&hw_in_idx).filter(|(_, i)| i.is_some()).map(|(b, _)| b.id).collect();
            loop {
                let more: Vec<u32> = blocks.iter().filter(|b| !fed.contains(&b.id) && b.kind.ports().iter()
                    .any(|p| p.kind == PortKind::In && self.source_of(&PortRef::new(b.id, &p.name)).is_some_and(|r| fed.contains(&r.block))))
                    .map(|b| b.id).collect();
                if more.is_empty() {
                    break;
                }
                fed.extend(more);
            }
            for (b, st) in blocks.iter().zip(states.iter_mut()) {
                if matches!(b.kind, BKind::Pid { kd, .. } if kd != 0.0) && fed.contains(&b.id) {
                    *st = St::PidTs { i: 0.0, f: 0.0, d: 0.0, started: false };
                }
            }
        }
        let ts_io = io_every as f64 * dt;
        let mut hw_vals: Vec<f64> = vec![0.0; hw_in_idx.iter().flatten().count()];
        let wall0 = std::time::Instant::now();
        let (mut late_max, mut late_n, mut io_n, mut flushed) = (0.0f64, 0usize, 0usize, 0usize);
        let mut hw_err: Option<String> = None;
        let tracks = crate::core::Travel::of(&d.model);
        let mut before = vec![0.0; if tracks.is_empty() { 0 } else { d.qpos().len() }];

        for step in 0..n {
            let t = crate::core::snap_time(step as f64 * dt);
            let io_step = hw_on && step % io_every == 0;
            if io_step {
                let h = hw.as_mut().unwrap();
                if h.real_time {
                    // keep to the wall clock: wait for t, and note how late the sample is
                    // (in short sleeps: with a long Ts the board must still hear from the PC, or its
                    // watchdog switches the outputs off; ■ Stop acts at once)
                    let part = f64::from(crate::arduino::WATCHDOG_MS) / 2500.0;
                    let mut kept = wall0.elapsed().as_secs_f64();
                    loop {
                        let now = wall0.elapsed().as_secs_f64();
                        if now >= t || cancel.load(Ordering::Relaxed) {
                            break;
                        }
                        if now - kept >= part {
                            kept = now;
                            if let Err(e) = h.board.keep_alive() {
                                hw_err = Some(e);
                                break;
                            }
                        }
                        std::thread::sleep(std::time::Duration::from_secs_f64((t - now).min(part / 4.0)));
                    }
                    if hw_err.is_some() {
                        out.stopped_at = Some(t);
                        break;
                    }
                    let late = wall0.elapsed().as_secs_f64() - t;
                    late_max = late_max.max(late);
                    if late > 0.5 * io_every as f64 * dt {
                        late_n += 1;
                    }
                    if late > 0.5 {
                        hw_err = Some(format!("the PC fell {late:.2} s behind real time: make the sample time Ts or the time step h longer, \
                                               or the model smaller"));
                        out.stopped_at = Some(t);
                        break;
                    }
                }
                if cancel.load(Ordering::Relaxed) {
                    out.stopped_at = Some(t);
                    break;
                }
                match h.board.read() {
                    Ok(v) => {
                        for ((dst, src), k) in hw_vals.iter_mut().zip(&v).zip(&hw_scale) {
                            *dst = f64::from(*src) * k;
                        }
                    }
                    Err(e) => {
                        hw_err = Some(e);
                        out.stopped_at = Some(t);
                        break;
                    }
                }
                io_n += 1;
            }
            if step % 256 == 0 {
                progress.store((step as f64 / n as f64 * 1000.0) as u32, Ordering::Relaxed);
                if cancel.load(Ordering::Relaxed) {
                    out.stopped_at = Some(t);
                    break;
                }
            }
            // implicitfast: mj_step1 (positions, velocities, sensors) now, mj_step2 after the blocks.
            // RK4 cannot be split (mj_step2 falls back to Euler): mj_forward for the sensors now, and
            // a whole mj_step with the new controls below; the same timing, as Julia's simulate.
            if rk4 { d.forward(); } else { d.step1(); }
            {
                let sd = d.sensordata();
                for &(s, a, c) in &sens {
                    val[s] = sensor_read(sd, a, c);
                }
            }
            // outputs
            for (k, b) in blocks.iter().enumerate() {
                let u: Vec<f64> = inputs[k].iter().map(|s| get(&val, *s)).collect();
                let u0 = u.first().copied().unwrap_or(0.0);
                // an Arduino input holds what the board read at the last sample
                if let Some(i) = hw_in_idx[k] {
                    if let Some(o) = outs[k] {
                        val[o] = hw_vals[i];
                    }
                    continue;
                }
                if let (true, Some(cr)) = (b.kind.btype().is_electrical(), circ.as_mut()) {
                    // a source takes its signal; a sensor or converter gives y = C x + D u
                    cr.set_input(b.id, b.kind.fixed_source().unwrap_or(u0));
                    if let (Some(o), Some(y)) = (outs[k], cr.output(b.id)) {
                        val[o] = y;
                    }
                    continue;
                }
                if let St::Mpc(m) = &mut states[k] {
                    if let Some(o) = outs[k] { val[o] = m.step(u0, u.get(1).copied().unwrap_or(0.0)); }
                    continue;
                }
                if let St::SMpc(m) = &mut states[k] {
                    if let Some(o) = outs[k] { val[o] = m.step(u0, &u[1..]); }
                    continue;
                }
                if let (BKind::Pid { kp, ki, kd, n, lo, hi }, St::PidTs { i, f, d: dt_term, started }) = (&b.kind, &mut states[k]) {
                    let e = u0;
                    if io_step {
                        // D = Kd·N/(1 + N·Ts)·(e − f), f the filtered e (backward Euler: exact for a ramp;
                        // N = 0: Kd·Δe/Ts, 0 at the first sample as there is none before it)
                        if *n <= 0.0 && !*started {
                            *f = e;
                        }
                        *started = true;
                        *dt_term = if *n > 0.0 { kd * n / (1.0 + n * ts_io) } else { kd / ts_io } * (e - *f);
                        *f = if *n > 0.0 { (*f + n * ts_io * e) / (1.0 + n * ts_io) } else { e };
                    }
                    let v = kp * e + ki * *i + *dt_term;
                    // anti-windup as below: hold the integral while limited and e pushes further
                    if !(lo < hi && ((v > *hi && e * ki > 0.0) || (v < *lo && e * ki < 0.0))) {
                        *i += e * dt;
                    }
                    if let Some(o) = outs[k] {
                        val[o] = if lo < hi { v.clamp(*lo, *hi) } else { v };
                    }
                    continue;
                }
                let y = match (&b.kind, &states[k]) {
                    (BKind::Constant { v }, _) => *v,
                    (BKind::Step { t0, y0, y1 }, _) => if t >= crate::core::snap_time(*t0) { *y1 } else { *y0 },
                    (BKind::Sine { amp, freq, phase, bias }, _) => amp * (2.0 * std::f64::consts::PI * freq * t + phase.to_radians()).sin() + bias,
                    (BKind::Ramp { t0, slope }, _) => if t >= *t0 { slope * (t - t0) } else { 0.0 },
                    (BKind::SigGen { wave, amp, freq, bias }, _) => wave.value(*amp, *freq, *bias, t),
                    (BKind::Gain { k }, _) => k * u0,
                    (BKind::Sum { signs }, _) => sum_signs(signs).iter().zip(&u).map(|(s, v)| s * v).sum(),
                    (BKind::Saturation { lo, hi }, _) => if lo < hi { u0.clamp(*lo, *hi) } else { u0 },
                    (BKind::Integrator { .. }, St::Int(x)) => *x,
                    (_, St::Tf { x, c, d, .. }) => c.iter().zip(x).map(|(c, x)| c * x).sum::<f64>() + d * u0,
                    (BKind::Relay { on, off, y_on, y_off }, St::Relay(state)) => if u0 >= *on || (u0 > *off && *state) { *y_on } else { *y_off },
                    (BKind::StateFeedback { k: gains, nbar }, _) => {
                        let mut acc = 0.0;
                        for (i, g) in gains.iter().enumerate() {
                            acc += g * u.get(i + 1).copied().unwrap_or(0.0);
                        }
                        nbar * u0 - acc
                    }
                    (BKind::Pid { kp, ki, kd, n, lo, hi }, St::Pid { i, f, e_prev }) => {
                        let dterm = if *n > 0.0 { kd * n * (u0 - f) } else { e_prev.map_or(0.0, |p| kd * (u0 - p) / dt) };
                        let v = kp * u0 + ki * i + dterm;
                        if lo < hi { v.clamp(*lo, *hi) } else { v }
                    }
                    _ => 0.0,
                };
                if let Some(o) = outs[k] {
                    val[o] = y;
                }
            }
            // F170: a block output that blew up stops the run, as a mechanism that blows up does
            if let Some(k) = (0..blocks.len()).find(|&k| outs[k].is_some_and(|o| bad_signal(val[o]))) {
                out.unstable_at = Some(t);
                warnings.push(warn(Some(blocks[k].id), unstable_text(t, Some(&blocks[k].name))));
                break;
            }
            // a Stop Simulation block ends the run before anything more is written to a board
            if let Some((name, _, limit)) = stops.iter().map(|(n, s, l)| (n, get(&val, *s), *l)).find(|(_, u, l)| u.abs() > *l) {
                out.stopped_at = Some(t);
                out.stopped_by = Some(format!("{name}: |u| went above {}", crate::core::fmt(limit)));
                break;
            }
            // the Arduino outputs: written right after the blocks, held by the board until the next sample
            if io_step && !hw_out.is_empty() {
                let v: Vec<i16> = hw_out.iter().map(|&(k, kind, gain)| {
                    crate::arduino::output_value(kind, gain * inputs[k].first().map_or(0.0, |s| get(&val, *s)))
                }).collect();
                if let Err(e) = hw.as_mut().unwrap().board.write(&v) {
                    hw_err = Some(e);
                    out.stopped_at = Some(t);
                    break;
                }
            }
            {
                let ctrl = d.ctrl();
                for &(s, a) in &acts {
                    ctrl[a] = get(&val, s);
                }
            }
            // F171: MuJoCo zeroes a non-finite or huge control (mjWARN_BADCTRL) and runs on open loop
            if d.ctrl().iter().any(|v| !v.is_finite() || v.abs() > BADCTRL_MAX) {
                out.unstable_at = Some(t);
                out.badctrl_at = Some(t);
                warnings.push(warn(None, badctrl_text(t)));
                break;
            }
            let badctrl0 = d.warning_count(crate::ffi::mjtWarning_::mjWARN_BADCTRL);
            out.t.push(t);
            out.qpos.extend_from_slice(d.qpos());
            for (sd, srcs) in scopes.iter_mut() {
                for (tr, s) in sd.traces.iter_mut().zip(srcs.iter()) {
                    tr.2.push(get(&val, *s));
                }
            }
            for (sk, s) in sinks.iter_mut() {
                sk.values.push(get(&val, *s));
            }
            // the run so far, for the Model Builder while it runs
            if io_step {
                if let Some(l) = hw.as_ref().and_then(|h| h.live.as_ref()) {
                    if let Ok(mut l) = l.lock() {
                        l.t.extend_from_slice(&out.t[flushed..]);
                        for (ls, (sd, _)) in l.scopes.iter_mut().zip(&scopes) {
                            for (lt, tr) in ls.traces.iter_mut().zip(&sd.traces) {
                                lt.2.extend_from_slice(&tr.2[flushed..]);
                            }
                        }
                        l.qpos = d.qpos().to_vec();
                        l.sinks = sinks.iter().map(|(sk, _)| SinkData { values: sk.values.last().copied().into_iter().collect(),
                                                                         ..sk.clone() }).collect();
                    }
                    flushed = out.t.len();
                }
            }
            // state updates
            for (k, b) in blocks.iter().enumerate() {
                let u0 = inputs[k].first().map_or(0.0, |s| get(&val, *s));
                match (&b.kind, &mut states[k]) {
                    (BKind::Integrator { .. }, St::Int(x)) => *x += dt * u0,
                    (BKind::Relay { on, off, .. }, St::Relay(state)) => *state = u0 >= *on || (u0 > *off && *state),
                    (_, St::Tf { x, a, .. }) => {
                        // RK4 with the input held over the step
                        let k1 = tf_deriv(x, a, u0);
                        let x2: Vec<f64> = x.iter().zip(&k1).map(|(x, k)| x + 0.5 * dt * k).collect();
                        let k2 = tf_deriv(&x2, a, u0);
                        let x3: Vec<f64> = x.iter().zip(&k2).map(|(x, k)| x + 0.5 * dt * k).collect();
                        let k3 = tf_deriv(&x3, a, u0);
                        let x4: Vec<f64> = x.iter().zip(&k3).map(|(x, k)| x + dt * k).collect();
                        let k4 = tf_deriv(&x4, a, u0);
                        for i in 0..x.len() {
                            x[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
                        }
                    }
                    (BKind::Pid { kp, ki, kd, n, lo, hi }, St::Pid { i, f, e_prev }) => {
                        let e = u0;
                        // anti-windup: hold the integral while the output is limited and e pushes further
                        let mut integrate = true;
                        if lo < hi {
                            let dterm = if *n > 0.0 { kd * n * (e - *f) } else { 0.0 };
                            let v = kp * e + ki * *i + dterm;
                            if (v > *hi && e * ki > 0.0) || (v < *lo && e * ki < 0.0) {
                                integrate = false;
                            }
                        }
                        if integrate {
                            *i += e * dt;
                        }
                        if *n > 0.0 {
                            *f = e + (*f - e) * (-n * dt).exp();
                        }
                        *e_prev = Some(e);
                    }
                    _ => {}
                }
            }
            if let Some(k) = (0..blocks.len()).find(|&k| match &states[k] {
                St::Int(x) => bad_signal(*x),
                St::Pid { i, f, .. } | St::PidTs { i, f, .. } => bad_signal(*i) || bad_signal(*f),
                St::Tf { x, .. } => x.iter().any(|v| bad_signal(*v)),
                _ => false,
            }) {
                out.unstable_at = Some(t);
                warnings.push(warn(Some(blocks[k].id), unstable_text(t, Some(&blocks[k].name))));
                break;
            }
            if let Some(cr) = circ.as_mut() {
                cr.step();
                if let Some(i) = cr.x.iter().position(|v| bad_signal(*v)) {
                    let (id, name) = (cr.c.states[i].0, cr.c.states[i].1.clone());
                    out.unstable_at = Some(t);
                    warnings.push(warn(Some(id), unstable_text(t, Some(&name))));
                    break;
                }
            }
            if !tracks.is_empty() {
                before.copy_from_slice(d.qpos());
            }
            if rk4 { d.step(); } else { d.step2(); }
            if d.warning_count(crate::ffi::mjtWarning_::mjWARN_BADCTRL) > badctrl0 {
                out.unstable_at = Some(t);
                out.badctrl_at = Some(t);
                warnings.push(warn(None, badctrl_text(t)));
                break;
            }
            // MuJoCo resets the data (time jumps back to 0) when the accelerations blow up, so a
            // finite qpos is not enough: the clock must also have advanced by one step.
            let reset = d.time() < t + 0.5 * dt;
            if reset || !d.qpos().iter().all(|v| v.is_finite()) {
                out.unstable_at = Some(t);
                warnings.push(warn(None, unstable_text(t, None)));
                break;
            }
            // a cart on a drawn track: the run ends where it would leave it
            if let Some(tr) = crate::core::Travel::passed(&tracks, &before, d.qpos()) {
                out.stopped_at = Some(t);
                out.stopped_by = Some(format!("{}: it reached the end of its track (±{} m)", tr.joint, crate::core::fmt(tr.hi)));
                break;
            }
        }
        progress.store(1000, Ordering::Relaxed);
        if hw_on {
            let h = hw.as_mut().unwrap();
            // every output off, however the run ended
            h.board.stop();
            if let Some(l) = &h.live {
                if let Ok(mut l) = l.lock() {
                    l.t.extend_from_slice(&out.t[flushed..]);
                    for (ls, (sd, _)) in l.scopes.iter_mut().zip(&scopes) {
                        for (lt, tr) in ls.traces.iter_mut().zip(&sd.traces) {
                            lt.2.extend_from_slice(&tr.2[flushed..]);
                        }
                    }
                }
            }
            let ts = io_every as f64 * dt;
            let mut note = format!("{}: {io_n} samples at Ts = {} ms", h.board.describe(), crate::core::fmt(ts * 1e3));
            if h.real_time && io_n > 0 {
                note.push_str(&format!(", late by up to {:.1} ms", late_max.max(0.0) * 1e3));
                if late_n > 0 {
                    note.push_str(&format!(" ({late_n} samples more than Ts/2 late: make Ts longer for steady timing)"));
                }
            }
            if let Some(e) = &hw_err {
                warnings.push(err(io_blocks.first().map(|b| b.id), format!("Arduino: {e}; the run was stopped at t = {} s and \
                    every output switched off", crate::core::fmt(out.stopped_at.unwrap_or(0.0)))));
            }
            out.hw_note = Some(note);
            out.hw_ts = Some(ts);
        }
        if out.unstable_at.is_none() && out.stopped_at.is_none() {
            let mut mech = d.qpos().to_vec();
            mech.extend_from_slice(d.qvel());
            mech.extend_from_slice(d.act());
            let mut bs = HashMap::new();
            for (k, b) in blocks.iter().enumerate() {
                let v = match (&b.kind, &states[k]) {
                    (_, St::Int(x)) => vec![*x],
                    (BKind::Pid { ki, kd, n, .. }, St::Pid { i, f, .. }) => {
                        let mut v = vec![];
                        let (has_i, has_f) = pid_states(*ki, *kd, *n);
                        if has_i { v.push(*i); }
                        if has_f { v.push(*f); }
                        v
                    }
                    (_, St::Tf { x, .. }) => x.clone(),
                    _ => continue,
                };
                bs.insert(b.id, v);
            }
            // a circuit's states belong to their capacitors and inductors
            if let Some(cr) = &circ {
                for (i, s) in cr.c.states.iter().enumerate() {
                    bs.insert(s.0, vec![cr.x[i]]);
                }
            }
            out.end_state = Some(EndState { t: d.time(), mech, blocks: bs });
        }
        out.scopes = scopes.into_iter().map(|(s, _)| s).collect();
        out.sinks = sinks.into_iter().map(|(s, _)| s).collect();
        // a coarse step whose run grew by orders of magnitude diverged: unstable, not just inaccurate (L1)
        if out.unstable_at.is_none() {
            if let Some(w) = warnings.iter_mut().find(|w| w.msg.contains(" is coarse for this ")) {
                let grew = out.scopes.iter().flat_map(|s| s.traces.iter()).find_map(|(name, unit, y)| {
                    let early = y.len() / 10;
                    let m0 = y[..early.max(1).min(y.len())].iter().fold(0.0f64, |m, v| m.max(v.abs()));
                    let (k, m) = y.iter().enumerate().fold((0, 0.0f64), |(k, m), (i, v)| if v.abs() > m { (i, v.abs()) } else { (k, m) });
                    (m > 1e3 && m > 1e4 * m0.max(1e-3)).then(|| format!("{name} reached {}{}", crate::core::fmt(y[k]),
                        if unit.is_empty() { String::new() } else { format!(" {unit}") }))
                });
                if let Some(g) = grew {
                    w.msg = format!("{} The run diverged ({g}): it is unstable at this h, not just inaccurate.", w.msg);
                }
            }
        }
        warnings.dedup();
        // a time step already known to be too long is the first thing to change
        if warnings.iter().any(|w| w.msg.contains(" is coarse for this ")) {
            for w in warnings.iter_mut() {
                w.msg = w.msg.replace(UNSTABLE_ADVICE, "the time step h is too long for this model: make it shorter first (the ⚠ line gives a value)");
            }
        }
        out.warnings = warnings;
        Ok(out)
    }
}

/// A circuit during a run: its state, the inputs of this step, the exact step over h.
struct CircuitRun {
    c: crate::circuit::Circuit,
    ad: crate::linalg::Mat,
    bd: crate::linalg::Mat,
    x: Vec<f64>,
    u: Vec<f64>,
}

impl CircuitRun {
    fn new(c: crate::circuit::Circuit, h: f64) -> Self {
        let (ad, bd) = c.zoh(h);
        let (x, u) = (c.x0.clone(), vec![0.0; c.inputs.len()]);
        CircuitRun { c, ad, bd, x, u }
    }
    fn set_input(&mut self, block: u32, v: f64) {
        if let Some(i) = self.c.inputs.iter().position(|i| i.0 == block) {
            self.u[i] = v;
        }
    }
    fn output(&self, block: u32) -> Option<f64> {
        let j = self.c.outputs.iter().position(|o| o.0 == block)?;
        Some((0..self.x.len()).map(|i| self.c.c[(j, i)] * self.x[i]).sum::<f64>()
            + (0..self.u.len()).map(|i| self.c.d[(j, i)] * self.u[i]).sum::<f64>())
    }
    fn step(&mut self) {
        let n = self.x.len();
        let x: Vec<f64> = (0..n).map(|i| (0..n).map(|j| self.ad[(i, j)] * self.x[j]).sum::<f64>()
            + (0..self.u.len()).map(|j| self.bd[(i, j)] * self.u[j]).sum::<f64>()).collect();
        self.x = x;
    }
}

/// How a run integrates, in one line (run status, Guide).
pub const METHODS_SHORT: &str = "Blocks see y(t_k); their outputs are held over the step h (a ZOH at h). Transfer Fcn/Lead-Lag \
integrate their state with RK4 under that held input, Integrator/PID with Euler, a circuit exactly (ZOH); the mechanics use implicitfast or RK4.";
/// The same, in full, for a diagram's integrator.
pub fn methods(integ: Integrator) -> String {
    format!("Fixed step h. Blocks see y(t_k); their outputs are held over the step h (a ZOH at h). Transfer Fcn/Lead-Lag \
             integrate their state with RK4 under that held input, Integrator/PID with Euler, a circuit exactly (its inputs \
             held); the mechanics use implicitfast or RK4 (here MuJoCo {}, Model settings). Use h ≤ 1 ms to compare forms.", integ.label())
}

/// A control MuJoCo does not take: non-finite or above mjMAXVAL (MuJoCo zeroes all controls then).
pub const BADCTRL_MAX: f64 = 1e10;

/// A [`Physics::sensors`] component at or above this is an angle computed from a framequat:
/// EULER + 0, 1, 2 = roll, pitch, yaw.
pub const EULER: usize = 100;

/// Roll, pitch, yaw [rad] (ZYX Euler angles: yaw about z, then pitch about the new y, then roll
/// about the new x, as aerospace and MATLAB's quat2eul) of a MuJoCo quaternion (w, x, y, z).
pub fn quat_euler(q: [f64; 4]) -> [f64; 3] {
    let [w, x, y, z] = q;
    [(2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y)),
     (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin(),
     (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))]
}

/// The value of a sensor component: sensordata at address + component, or an Euler angle of the
/// quaternion there ([`EULER`]).
pub fn sensor_read(sd: &[f64], adr: usize, comp: usize) -> f64 {
    if comp >= EULER {
        quat_euler([sd[adr], sd[adr + 1], sd[adr + 2], sd[adr + 3]])[comp - EULER]
    } else {
        sd[adr + comp]
    }
}

/// A signal block value that blew up (F170).
fn bad_signal(v: f64) -> bool {
    !v.is_finite() || v.abs() > 1e12
}

/// What to try after a run that blew up (a wrong sign is the commonest cause with students).
const UNSTABLE_ADVICE: &str = "check the + and − signs in the loop first, then try smaller gains or a smaller time step";

/// The sentence for a run that blew up at `t` (in block `block`).
pub fn unstable_text(t: f64, block: Option<&str>) -> String {
    let at = block.map(|b| format!(" (in block {b})")).unwrap_or_default();
    format!("the simulation became unstable at t = {t:.3} s{at} and was stopped — {UNSTABLE_ADVICE}")
}

/// The sentence for a control MuJoCo ignored from `t` (F171).
pub fn badctrl_text(t: f64) -> String {
    format!("MuJoCo ignored the control from t = {} s (non-finite or huge u): the loop is no longer closed; the run was \
             stopped there", crate::core::fmt(t))
}

/// Samples of a run to `stop` at step `dt`: t = 0, dt, … up to the last t ≤ stop + dt/2 (so a
/// stop time that is not a multiple of the step ends at the nearest step: 5 s at 0.3 s → 5.1 s).
/// At most [`MAX_STEPS`]; the run then says that it ends early.
pub fn steps_for(stop: f64, dt: f64) -> usize {
    ((stop.max(dt) / dt + 0.5 - 1e-9).floor() as usize + 1).min(MAX_STEPS)
}

/// The most samples of a run (every one is kept, for the Scopes and the 3-D replay).
pub const MAX_STEPS: usize = 2_000_000;

// =====================================================================================
// The signal blocks as a Julia controller (Julia Editor runs the same loop as ▶ Run here)
// =====================================================================================

/// Julia names a block name must not take in the generated code.
const JL_TAKEN: &[&str] = &[
    // the file's own names
    "t", "y", "s", "u", "f", "e", "v", "p", "pr", "k", "n", "m", "d", "i", "j", "Ts", "nu", "cu", "s0", "outs", "ins", "probes", "params", "defaults", "P", "mech", "mech0",
    "out_index", "in_index", "quat_euler", "jf_out", "A_c", "B_c", "C_c", "D_c", "Ad_c", "Bd_c", "qpos", "qvel", "qpos0", "qvel0",
    "jn", "qa", "va", "tf_rk4!", "make",
    // Julia's and KinetusLab.jl's that it uses
    "KinetusLab", "BlockController", "Plant", "Data", "Dict", "Symbol", "Any", "Float64", "Int", "Real", "Tuple", "RoundNearestTiesAway",
    "Inf", "NaN", "pi", "nothing", "joint_names", "input_labels", "output_labels", "include", "joinpath", "error", "clamp", "zeros",
    "isnan", "sum", "length", "abs", "max", "min", "round", "rem", "reshape", "permutedims", "deg2rad", "copy", "findfirst", "collect", "join", "atan",
    // reserved words
    "baremodule", "begin", "break", "catch", "const", "continue", "do", "else", "elseif", "end", "export", "false",
    "finally", "for", "function", "global", "if", "import", "let", "local", "macro", "module", "quote", "return",
    "struct", "true", "try", "using", "while", "abstract", "mutable", "primitive", "type", "where", "in", "isa",
];

/// `name` with every character a Julia identifier cannot have as `_`.
fn jl_ident(name: &str) -> String {
    name.chars().map(|c| if c.is_alphanumeric() || c == '_' { c } else { '_' }).collect()
}

/// A Julia number literal (always with a decimal point or exponent, so it is a Float64).
fn jf(x: f64) -> String {
    if !x.is_finite() {
        return if x.is_nan() { "NaN".into() } else if x > 0.0 { "Inf".into() } else { "-Inf".into() };
    }
    let s = format!("{x:?}");
    if s.contains(['.', 'e', 'E']) { s } else { format!("{s}.0") }
}

/// The MPC's QP in Julia: the same steps as [`box_qp`].
const QP_JL: &str = "    # min ½UᵀHU + gᵀU, lo ≤ U ≤ hi; see KinetusLab's box_qp
    function box_qp!(H, g, U, lo, hi)
        n = length(U)
        for it in 1:200                          # coordinate descent
            big = 0.0
            for i in 1:n
                acc = g[i]
                for j in 1:n
                    acc += H[i, j] * U[j]
                end
                v = clamp(U[i] - acc / H[i, i], lo, hi)
                big = max(big, abs(v - U[i]))
                U[i] = v
            end
            big < 1e-12 && return U
        end
        # not settled: an active-set solve, exact (at: -1 at the lower limit, 1 at the upper, 0 free)
        at = [v <= lo ? -1 : v >= hi ? 1 : 0 for v in U]
        tol = 1e-10 * maximum(abs, g)
        for it in 1:20n+20
            F = findall(==(0), at)
            if !isempty(F)
                p = H[F, F] \\ -(g + H * U)[F]
                part, stop = 1.0, 0
                for (a, i) in enumerate(F)
                    b = p[a] > 0 ? hi : lo
                    if p[a] != 0 && (b - U[i]) / p[a] < part
                        part, stop = max((b - U[i]) / p[a], 0.0), i
                    end
                end
                side = stop == 0 ? 0 : p[findfirst(==(stop), F)] > 0 ? 1 : -1
                for (a, i) in enumerate(F)
                    U[i] = clamp(U[i] + part * p[a], lo, hi)
                end
                if stop != 0
                    U[stop] = side > 0 ? hi : lo
                    at[stop] = side
                    continue
                end
            end
            q = (g + H * U) .* at                # let go of the limit that costs most, or done
            v, i = findmax(q)
            v > tol || return U
            at[i] = 0
        end
        U
    end
";

/// The MPC's online step in Julia: line for line the same arithmetic as [`MpcState::step`], so a
/// Julia run matches ▶ Run. `s[k …]` holds the model state, the last move, the moves and the counter.
const MPC_JL: &str = "    # MPC (model predictive control): one physics step; see KinetusLab's MpcState::step
    function mpc_step!(s, k, P, r, y)
        n, nc = P.n, P.nc
        if s[k + n + nc + 1] == 0
            ym = P.d * s[k + n]                  # the model's output now
            for j in 1:n
                ym += P.c[j] * s[k + j - 1]
            end
            dh = y - ym                          # output disturbance, held over the horizon
            g = zeros(nc)
            for i in 1:nc
                acc = -(r - dh) * P.mr[i]
                for j in 1:n
                    acc += P.mf[i, j] * s[k + j - 1]
                end
                g[i] = acc
            end
            g[1] -= P.rw * s[k + n]
            for i in 1:nc-1                      # warm start: last solution, shifted
                s[k + n + i] = s[k + n + i + 1]
            end
            if P.lo < P.hi
                for i in 1:nc
                    s[k + n + i] = clamp(s[k + n + i], P.lo, P.hi)
                end
            end
            # QP min ½UᵀHU + gᵀU, lo ≤ U ≤ hi
            box_qp!(P.h, g, view(s, k+n+1:k+n+nc), P.lo < P.hi ? P.lo : -Inf, P.lo < P.hi ? P.hi : Inf)
            u = s[k + n + 1]                     # apply the first move (receding horizon)
            xn = zeros(n)
            for i in 1:n
                acc = P.bd[i] * u
                for j in 1:n
                    acc += P.ad[i, j] * s[k + j - 1]
                end
                xn[i] = acc
            end
            for i in 1:n
                s[k + i - 1] = xn[i]
            end
            s[k + n] = u
        end
        s[k + n + nc + 1] = (s[k + n + nc + 1] + 1) % P.m
        return s[k + n]
    end
";

/// The State MPC's online step in Julia (exactly [`SMpcState::step`]); its state in `s` from `k`:
/// z1..zn, started, v, u, U1..Unc, counter.
const SMPC_JL: &str = "    # State MPC (tube MPC when P.tube): one physics step; see KinetusLab's SMpcState::step
    function smpc_step!(s, k, P, r, x)
        n, nc = P.n, P.nc
        iz, ist, iv, iu, iU, ic = k, k + n, k + n + 1, k + n + 2, k + n + 3, k + n + 3 + nc
        if s[ic] == 0
            if s[ist] == 0                       # the plan starts from the first measured state
                for j in 1:n
                    s[iz + j - 1] = x[j]
                end
                s[ist] = 1.0
            end
            base = P.tube ? [s[iz + j - 1] for j in 1:n] : x
            g = zeros(nc)
            for i in 1:nc
                acc = -r * P.gr[i]
                for j in 1:n
                    acc += P.gx[i, j] * base[j]
                end
                g[i] = acc
            end
            g[1] -= P.rd * s[iv]
            for i in 1:nc-1                      # warm start: last solution, shifted
                s[iU + i - 1] = s[iU + i]
            end
            lim = P.vlo < P.vhi
            if lim
                for i in 1:nc
                    s[iU + i - 1] = clamp(s[iU + i - 1], P.vlo, P.vhi)
                end
            end
            # QP min ½UᵀHU + gᵀU within the limits
            box_qp!(P.h, g, view(s, iU:iU+nc-1), lim ? P.vlo : -Inf, lim ? P.vhi : Inf)
            v = s[iU]
            u = v
            if P.tube                            # ancillary feedback, then the nominal state moves on
                for j in 1:n
                    u -= P.k[j] * (x[j] - s[iz + j - 1])
                end
                if P.lo < P.hi
                    u = clamp(u, P.lo, P.hi)
                end
                zn = zeros(n)
                for i in 1:n
                    acc = P.bd[i] * v
                    for j in 1:n
                        acc += P.ad[i, j] * s[iz + j - 1]
                    end
                    zn[i] = acc
                end
                for i in 1:n
                    s[iz + i - 1] = zn[i]
                end
            end
            s[iv] = v
            s[iu] = u
        end
        s[ic] = (s[ic] + 1) % P.m
        return s[iu]
    end
";

/// See [`Diagram::lin_blocks`].
struct LinBlocks<'a> {
    blocks: Vec<&'a Block>,
    off: Vec<usize>,
    tfs: Vec<Option<(Vec<f64>, Vec<f64>, f64)>>,
    owner: Vec<usize>,
    x0: Vec<f64>,
    /// the circuit, its states after the signal blocks' (from `coff` in the block states)
    circ: Option<crate::circuit::Circuit>,
    coff: usize,
}

/// WP2: the whole diagram linearised from one source block to Scope signals
/// ([`Diagram::linear_loop`]): ẋ = A x + B r, y = C x + D r.
#[derive(Clone, Debug)]
pub struct LoopLinear {
    pub a: crate::linalg::Mat,
    pub b: crate::linalg::Mat,
    pub c: crate::linalg::Mat,
    pub d: Vec<f64>,
    /// |q̈| at the operating point: not an equilibrium when it is not ~0
    pub qacc_norm: f64,
    /// the number of mechanical states (the block states follow)
    pub n_mech: usize,
    /// the blocks with output limits (linear inside them)
    pub saturations: Vec<String>,
    /// who each state belongs to: "the mechanics" for q, q̇ and actuator states, else the signal
    /// block's name (names a hidden pole, WP54)
    pub state_owner: Vec<String>,
    /// the limited blocks that sit at a limit at the operating point: the loop is open through them
    /// in the linear model (WP55, F313)
    pub active_limits: Vec<String>,
    /// what the linear model leaves out or replaces, a sentence each: Coulomb friction, end stops,
    /// force limits, a PID's pure derivative (review 2026-12-18, W2 and W4)
    pub left_out: Vec<String>,
    /// each state's name: "Hinge", "Hinge_dot" (joint position and speed), "Hinge_act" (F212), then the
    /// signal blocks' "PID[1]" … and the circuit's "C1.v", "La.i" (Dyad review L1)
    pub state_names: Vec<String>,
    /// the operating point: the state and the outputs there (Dyad retest N4)
    pub x_op: Vec<f64>,
    pub y_op: Vec<f64>,
    /// the circuit's states that are not states of their own: "C2.v = C1.v   (merged: in parallel)"
    pub merged: Vec<String>,
    /// the number of the circuit's states (the last ones)
    pub n_circ: usize,
    /// the signal-block and circuit states that still change at the operating point, with ẋ
    /// (Simscape review M3: a charging capacitor is not at rest)
    pub drift: Vec<(String, f64)>,
}

impl LoopLinear {
    /// Why the operating point is not an equilibrium ("|q̈| = 3.41", "C1.v changes at 3.333 /s"), or None.
    pub fn not_at_rest(&self) -> Option<String> {
        let mut parts = vec![];
        if self.qacc_norm > REST_QACC {
            parts.push(format!("|q̈| = {}", crate::core::fmt(self.qacc_norm)));
        }
        parts.extend(self.drift.iter().take(3).map(|(n, v)| format!("{n} changes at {} /s", crate::core::fmt(*v))));
        if self.drift.len() > 3 {
            parts.push(format!("and {} more", self.drift.len() - 3));
        }
        (!parts.is_empty()).then(|| parts.join(", "))
    }

    /// "3 states (2 of the mechanics, 1 of the circuit)": the parts that have states (Simscape review L5).
    pub fn states_text(&self) -> String {
        let n = self.a.nrows();
        let nsig = n - self.n_mech - self.n_circ;
        let mut parts = vec![format!("{} of the mechanics", self.n_mech)];
        if nsig > 0 {
            parts.push(format!("{nsig} of the signal blocks"));
        }
        if self.n_circ > 0 {
            parts.push(format!("{} of the circuit", self.n_circ));
        }
        format!("{n} state{} ({})", if n == 1 { "" } else { "s" }, parts.join(", "))
    }
    /// G(jω) for each output.
    pub fn freq(&self, w: f64) -> Vec<num_complex::Complex64> {
        use num_complex::Complex64;
        let n = self.a.nrows();
        if n == 0 {
            // gains only: no states, y = D u at every frequency
            return (0..self.d.len()).map(|i| Complex64::new(self.d[i], 0.0)).collect();
        }
        let m = nalgebra::DMatrix::<Complex64>::from_fn(n, n, |i, j| {
            Complex64::new(-self.a[(i, j)], if i == j { w } else { 0.0 })
        });
        let b = nalgebra::DVector::<Complex64>::from_fn(n, |i, _| Complex64::new(self.b[(i, 0)], 0.0));
        let Some(x) = m.lu().solve(&b) else { return vec![Complex64::new(f64::NAN, 0.0); self.d.len()] };
        (0..self.d.len()).map(|i| (0..n).map(|j| x[j] * self.c[(i, j)]).sum::<Complex64>() + self.d[i]).collect()
    }

    /// The poles (eigenvalues of A).
    pub fn poles(&self) -> Vec<num_complex::Complex64> {
        crate::linalg::eig(&self.a)
    }
}

/// The value of a source block (Constant, Step, Sine, Ramp) at t = 0; None for any other block.
pub fn source_start(k: &BKind) -> Option<f64> {
    Some(match k {
        BKind::Constant { v } => *v,
        BKind::Step { t0, y0, y1 } => if *t0 <= 0.0 { *y1 } else { *y0 },
        BKind::Sine { amp, phase, bias, .. } => bias + amp * phase.to_radians().sin(),
        BKind::Ramp { t0, slope } => if *t0 < 0.0 { -slope * t0 } else { 0.0 },
        BKind::SigGen { wave, amp, freq, bias } => wave.value(*amp, *freq, *bias, 0.0),
        _ => return None,
    })
}

/// A source's value at t = 0 for the analyses: a signal source's ([`source_start`]) or a constant
/// Voltage or Current Source's (M2: a DC supply can be the input of a linear model, as in Simscape).
pub fn source_value(k: &BKind) -> Option<f64> {
    source_start(k).or_else(|| k.fixed_source())
}

fn jvec(v: &[f64]) -> String {
    format!("[{}]", v.iter().map(|x| jf(*x)).collect::<Vec<_>>().join(", "))
}

impl Diagram {
    /// The diagram's signal blocks as a Julia file for KinetusLab.jl. The file evaluates to a function
    /// `(p::Plant, Ts) -> (controller, qpos0, qvel0)`: a `BlockController` that computes the plant
    /// inputs from its outputs exactly as [`simulate`](Self::simulate) does (evaluated every `Ts`;
    /// the Model Builder evaluates every physics step), and the initial joint positions and velocities
    /// set in the joint blocks (`nothing` when all are zero).
    pub fn julia_controller(&self, model_name: &str) -> Result<String, String> {
        if self.has_arduino() {
            return Err("the model has Arduino blocks: they read and write a real board, so only ▶ Run in the Model Builder \
                        runs it (not Julia)".into());
        }
        let pe = self.param_export(model_name);
        let s = if self.needs_flatten() {
            let (flat, names) = self.flat_names();
            flat.julia_controller_named(model_name, &names, &pe)?
        } else {
            self.julia_controller_named(model_name, &HashMap::new(), &pe)?
        };
        if self.params.is_empty() {
            return Ok(s);
        }
        // the model parameters, as a comment: they are also make's keywords
        let mut c = String::from("# Model parameters (Model settings in KinetusLab), also make's keywords: make(p, Ts; name = value):\n");
        for p in &self.params {
            let unit = if p.unit.is_empty() { String::new() } else { format!(" {}", p.unit) };
            let note = if p.prompt.is_empty() { String::new() } else { format!("   ({})", p.prompt) };
            c += &format!("#   {} = {}{unit}{note}\n", p.name, crate::core::fmt_num(p.value));
        }
        c += "#\n";
        Ok(match s.find("function (p::Plant") {
            Some(k) => format!("{}{c}{}", &s[..k], &s[k..]),
            None => c + &s,
        })
    }

    /// [`julia_controller`](Self::julia_controller) of a diagram without subsystems; `names` renames
    /// its Scope probes (see [`flat_names`](Self::flat_names)).
    fn julia_controller_named(&self, model_name: &str, names: &HashMap<String, String>, pe: &ParamExport) -> Result<String, String> {
        // a field's value: its Julia expression when it follows a model parameter, else the number
        let fv = |id: u32, key: &str, v: f64| -> String {
            pe.sig.get(&(id, key.to_string())).map(|e| format!("({e})")).unwrap_or_else(|| jf(v))
        };
        let has = |id: u32, key: &str| pe.sig.contains_key(&(id, key.to_string()));
        let mut s0_expr: Vec<(usize, String)> = vec![];
        let ph = self.physics(model_name).map_err(|e| e.iter().map(|i| i.msg.clone()).collect::<Vec<_>>().join("; "))?;
        // a Julia variable per signal output
        let mut used: Vec<String> = vec![];
        let mut var: HashMap<PortRef, String> = HashMap::new();
        // the other names the file makes from the diagram's: a signal must not be called the same
        let mut made: Vec<String> = ph.actuators.iter().map(|(_, _, an)| format!("j_{}", jl_ident(an))).collect();
        made.extend(pe.free.iter().map(|p| &p.0).chain(pe.derived.iter().map(|p| &p.0)).map(|n| format!("P_{n}")));
        for b in self.blocks.iter().filter(|b| matches!(b.kind, BKind::JuliaFcn { .. })) {
            made.extend(["jfn_", "st_jfn_"].map(|p| format!("{p}{}", julia_fcn_ident(&b.name))));
        }
        // … and those made from a signal's variable (a_<signal>, c_<signal> … of a Transfer Fcn)
        const DERIVED: [&str; 6] = ["a_", "c_", "d_", "i_", "mpc_", "smpc_"];
        for b in &self.blocks {
            for p in b.kind.ports().into_iter().filter(|p| p.kind == PortKind::Out) {
                let r = PortRef::new(b.id, &p.name);
                let mut n = self.signal_name(&r).replace('.', "_");
                while JL_TAKEN.contains(&n.as_str()) || EXPR_FUNCS.contains(&n.as_str()) || used.contains(&n) || made.contains(&n)
                    || DERIVED.iter().any(|p| n.strip_prefix(p).is_some_and(|r| used.iter().any(|u| u == r)) || used.contains(&format!("{p}{n}"))) {
                    n.push('_');
                }
                used.push(n.clone());
                var.insert(r, n);
            }
        }
        let input = |b: u32, p: &str| -> String {
            self.source_of(&PortRef::new(b, p)).and_then(|r| var.get(r).cloned()).unwrap_or_else(|| "0.0".into())
        };

        // evaluation order: as in simulate (the same graph, a circuit's direct paths included)
        let (errs, _, order) = self.signal_graph(self.timestep.max(1e-9));
        if let Some(e) = errs.first() {
            return Err(e.msg.clone());
        }
        let circ = self.circuit().map_err(|e| e.msg)?.map(|(c, _)| c);

        let mut head = String::new(); // indices and constants
        let mut outs = String::new(); // block outputs
        let mut upd = String::new(); // state updates
        let mut s0: Vec<f64> = vec![];
        let mut s0_note: Vec<String> = vec![];
        let mut mpc_fn = false; // the mpc_step! helper is written once
        let mut smpc_fn = false; // and smpc_step!
        let mut jf_fn = false; // and jf_out

        // plant outputs the blocks read (sensors)
        let mut sensed = String::new();
        let mut euler_fn = false;
        for (b, p, sn, comp) in &ph.sensors {
            let r = PortRef::new(*b, p);
            let used_somewhere = self.wires.iter().any(|w| w.a == r);
            if !used_somewhere {
                continue;
            }
            let v = &var[&r];
            if *comp >= EULER {
                // roll, pitch, yaw from the frame's quaternion (as KinetusLab computes them)
                if !euler_fn {
                    head += "    quat_euler(qw, qx, qy, qz) = (atan(2(qw*qx + qy*qz), 1 - 2(qx^2 + qy^2)),\n";
                    head += "                                  asin(clamp(2(qw*qy - qz*qx), -1, 1)),\n";
                    head += "                                  atan(2(qw*qz + qx*qy), 1 - 2(qy^2 + qz^2)))   # roll, pitch, yaw (ZYX)\n";
                    euler_fn = true;
                }
                head += &format!("    i_{v} = out_index(\"{sn}[1]\")\n");
                sensed += &format!("        {v} = quat_euler(y[i_{v}], y[i_{v}+1], y[i_{v}+2], y[i_{v}+3])[{}]\n", comp - EULER + 1);
                continue;
            }
            let dim = if self.block(*b).is_some_and(|x| matches!(x.kind, BKind::Sensor { .. })) { 3 } else { 1 };
            let label = if dim == 1 { sn.clone() } else { format!("{sn}[{}]", comp + 1) };
            head += &format!("    i_{v} = out_index(\"{label}\")\n");
            sensed += &format!("        {v} = y[i_{v}]\n");
        }
        // plant inputs the blocks drive (actuators)
        let mut drive = String::new();
        for (b, p, an) in &ph.actuators {
            let src = input(*b, p);
            let id = jl_ident(an);
            head += &format!("    j_{id} = in_index(\"{an}\")\n");
            drive += &format!("        u[j_{id}] = {src}\n");
        }

        // the circuit: x' = A x + B u, y = C x + D u, its state in s, stepped exactly over Ts
        let mut kc = 0;
        if let Some(c) = &circ {
            let (nx, nu) = (c.x0.len(), c.inputs.len());
            kc = s0.len() + 1;
            s0.extend_from_slice(&c.x0);
            if nx > 0 {
                s0_note.push(format!("circuit: {}", c.states.iter().map(|s| format!("{}.{}", s.1, s.2)).collect::<Vec<_>>().join(", ")));
            }
            let jmat = |m: &crate::linalg::Mat| -> String {
                if m.nrows() == 0 || m.ncols() == 0 {
                    return format!("zeros({}, {})", m.nrows(), m.ncols());
                }
                let rows: Vec<String> = (0..m.nrows()).map(|i| (0..m.ncols()).map(|j| jf(m[(i, j)])).collect::<Vec<_>>().join(" ")).collect();
                // `[a; b;;]`: a one-column literal is a matrix, not a vector
                format!("[{}{}]", rows.join("; "), if m.ncols() == 1 { ";;" } else { "" })
            };
            head += "    # the circuit (Electrical blocks) as KinetusLab reduces it: x' = A x + B u, y = C x + D u\n";
            head += &format!("    #   x = [{}], u = [{}], y = [{}]\n",
                c.states.iter().map(|s| format!("{}.{}", s.1, s.2)).collect::<Vec<_>>().join(", "),
                c.inputs.iter().zip(&c.input_names).map(|(i, n)| format!("{n}.{}", i.1)).collect::<Vec<_>>().join(", "),
                c.outputs.iter().zip(&c.output_names).map(|(o, n)| format!("{n}.{}", o.1)).collect::<Vec<_>>().join(", "));
            head += &format!("    A_c = {}\n    B_c = {}\n    C_c = {}\n    D_c = {}\n", jmat(&c.a), jmat(&c.b), jmat(&c.c), jmat(&c.d));
            head += "    Ad_c, Bd_c = KinetusLab.zoh(A_c, B_c, Ts)    # exact over a step with the inputs held\n";
            outs += &format!("        cu = zeros({nu})                                  # the circuit's inputs\n");
            if nx > 0 {
                upd += &format!("        s[{kc}:{}] = Ad_c * s[{kc}:{}] + Bd_c * cu     # the circuit\n", kc + nx - 1, kc + nx - 1);
            }
        }
        for id in &order {
            let b = self.block(*id).unwrap();
            if let (true, Some(c)) = (b.kind.btype().is_electrical(), circ.as_ref()) {
                let (nx, nu) = (c.x0.len(), c.inputs.len());
                if let Some(i) = c.inputs.iter().position(|x| x.0 == b.id) {
                    let src = match b.kind.fixed_source() {
                        Some(x) => fv(b.id, "value", x),
                        None => input(b.id, c.inputs[i].1),
                    };
                    let line = format!("cu[{}] = {}", i + 1, src);
                    outs += &format!("        {line:<60} # {}: {}\n", b.name, b.btype_label().split(": ").nth(1).unwrap_or(""));
                }
                if let Some(j) = c.outputs.iter().position(|x| x.0 == b.id) {
                    let v = var[&PortRef::new(b.id, c.outputs[j].1)].clone();
                    let line = format!("{v} = sum((C_c[{r}, i] * s[{kc} + i - 1] for i in 1:{nx}); init = 0.0) + sum((D_c[{r}, i] * cu[i] for i in 1:{nu}); init = 0.0)",
                                       r = j + 1);
                    outs += &format!("        {line} # {}\n", b.name);
                }
                continue;
            }
            if let BKind::JuliaFcn { n_in, n_out } = &b.kind {
                let (ni, no) = ((*n_in).max(1) as usize, (*n_out).max(1) as usize);
                // its own names: the block's output signal is often named after the block too
                let f = format!("jfn_{}", julia_fcn_ident(&b.name));
                let file = julia_fcn_file(model_name, &b.name);
                head += &format!("    {f} = include(joinpath(@__DIR__, \"{file}\"))   # {}: Julia Function (edit {file})\n", b.name);
                head += &format!("    st_{f} = Dict{{Symbol, Any}}()                     # its own state\n");
                let ins: Vec<String> = (1..=ni).map(|i| input(b.id, &format!("u{i}"))).collect();
                let outv: Vec<String> = (1..=no).map(|i| var[&PortRef::new(b.id, &format!("y{i}"))].clone()).collect();
                // `y, = (1.0,)` takes the one number out of the tuple
                let line = format!("{}{} = jf_out({f}(t, Float64[{}], st_{f}), {no}, \"{}\")", outv.join(", "),
                                   if no == 1 { "," } else { "" }, ins.join(", "), b.name);
                if !jf_fn {
                    head += JF_OUT_JL;
                    jf_fn = true;
                }
                outs += &format!("        {line:<60} # Julia Function\n");
                continue;
            }
            let v = var[&PortRef::new(b.id, "y")].clone();
            let u0 = input(b.id, "u");
            let bid = b.id;
            let f = |key: &str, x: f64| fv(bid, key, x);
            let lim = |x: String, lo: f64, hi: f64| if lo < hi { format!("clamp({x}, {}, {})", f("lo", lo), f("hi", hi)) } else { x };
            let line = match &b.kind {
                BKind::Constant { v: c } => format!("{v} = {}", f("v", *c)),
                BKind::Step { t0, y0, y1 } => {
                    let at = if has(bid, "t0") { format!("KinetusLab.snap_time({})", f("t0", *t0)) } else { jf(crate::core::snap_time(*t0)) };
                    format!("{v} = t >= {at} ? {} : {}", f("y1", *y1), f("y0", *y0))
                }
                BKind::Sine { amp, freq, phase, bias } => {
                    let ph = if has(bid, "phase") { format!("deg2rad{}", f("phase", *phase)) } else { jf(phase.to_radians()) };
                    format!("{v} = {} * sin(2pi * {} * t + {ph}) + {}", f("amp", *amp), f("freq", *freq), f("bias", *bias))
                }
                BKind::Ramp { t0, slope } => format!("{v} = t >= {t0} ? {k} * (t - {t0}) : 0.0", t0 = f("t0", *t0), k = f("slope", *slope)),
                BKind::SigGen { wave, amp, freq, bias } => format!("{v} = {}", wave.julia(&f("amp", *amp), &f("freq", *freq), &f("bias", *bias))),
                BKind::Gain { k } => format!("{v} = {} * {u0}", f("k", *k)),
                BKind::Sum { signs } => {
                    let terms: Vec<String> = sum_signs(signs).iter().enumerate().map(|(i, s)| {
                        let x = input(b.id, &format!("in{}", i + 1));
                        if i == 0 { if *s < 0.0 { format!("-{x}") } else { x } } else if *s < 0.0 { format!("- {x}") } else { format!("+ {x}") }
                    }).collect();
                    format!("{v} = {}", terms.join(" "))
                }
                BKind::Saturation { lo, hi } => format!("{v} = {}", lim(u0.clone(), *lo, *hi)),
                BKind::Integrator { x0 } => {
                    let k = s0.len() + 1;
                    s0.push(*x0);
                    if has(bid, "x0") {
                        s0_expr.push((k, f("x0", *x0)));
                    }
                    s0_note.push(format!("{}: x", b.name));
                    upd += &format!("        s[{k}] += Ts * {u0}                     # {}\n", b.name);
                    format!("{v} = s[{k}]")
                }
                BKind::TransferFcn { .. } | BKind::LeadLag { .. } => {
                    let (num, den) = block_tf(&b.kind).unwrap();
                    let (a, c, d) = tf_ss(&num, &den).unwrap();
                    let n = a.len();
                    let k = s0.len() + 1;
                    s0.extend(std::iter::repeat_n(0.0, n));
                    s0_note.push(format!("{}: x1..x{n}", b.name));
                    let follows = mask_fields(&b.kind).iter().any(|fi| has(bid, &fi.key));
                    if follows {
                        // its coefficients follow model parameters: Julia forms its state-space model
                        let (nj, dj): (Vec<String>, Vec<String>) = match &b.kind {
                            BKind::LeadLag { k: g, z, p } => {
                                let (g, z, p) = (f("k", *g), f("z", *z), f("p", *p));
                                (vec![format!("{g} / {z}"), g.clone()], vec![format!("1 / {p}"), "1.0".into()])
                            }
                            BKind::TransferFcn { num, den } => (
                                num.iter().enumerate().map(|(i, x)| f(&format!("num[{i}]"), *x)).collect(),
                                den.iter().enumerate().map(|(i, x)| f(&format!("den[{i}]"), *x)).collect()),
                            _ => unreachable!(),
                        };
                        head += &format!("    a_{v}, c_{v}, d_{v} = KinetusLab.tf_canon([{}], [{}])   # {}\n", nj.join(", "), dj.join(", "), b.name);
                        head += &format!("    length(a_{v}) == {n} || error(\"make: the model parameters changed the order of {}'s transfer function\")\n", b.name);
                        if n == 0 {
                            format!("{v} = d_{v} * {u0}")
                        } else {
                            upd += &format!("        tf_rk4!(s, {k}:{}, a_{v}, {u0}, Ts)     # {}\n", k + n - 1, b.name);
                            format!("{v} = sum(c_{v}[i] * s[{k} + i - 1] for i in 1:{n}) + d_{v} * {u0}")
                        }
                    } else if n == 0 {
                        format!("{v} = {} * {u0}", jf(d))
                    } else {
                        head += &format!("    a_{v}, c_{v} = {}, {}\n", jvec(&a), jvec(&c));
                        upd += &format!("        tf_rk4!(s, {k}:{}, a_{v}, {u0}, Ts)     # {}\n", k + n - 1, b.name);
                        let dd = if d != 0.0 { format!(" + {} * {u0}", jf(d)) } else { String::new() };
                        format!("{v} = sum(c_{v}[i] * s[{k} + i - 1] for i in 1:{n}){dd}")
                    }
                }
                BKind::Pid { kp, ki, kd, n, lo, hi } => {
                    let k = s0.len() + 1; // ∫e, filtered e, previous e
                    s0.extend([0.0, 0.0, f64::NAN]);
                    s0_note.push(format!("{}: ∫e, filtered e, previous e", b.name));
                    let (i, fe, ep) = (k, k + 1, k + 2);
                    let (fkp, fki, fkd, fnn) = (f("kp", *kp), f("ki", *ki), f("kd", *kd), f("n", *n));
                    let kdn = if has(bid, "kd") || has(bid, "n") { format!("{fkd} * {fnn}") } else { jf(kd * n) };
                    let dterm = if *n > 0.0 { format!("{kdn} * (e - s[{fe}])") }
                                else if *kd != 0.0 || has(bid, "kd") { format!("(isnan(s[{ep}]) ? 0.0 : {fkd} * (e - s[{ep}]) / Ts)") }
                                else { "0.0".into() };
                    let raw = format!("{fkp} * e + {fki} * s[{i}] + {dterm}");
                    let mut u = format!("        let e = {u0}                         # {} update (PID, D on error: Simulink form)\n", b.name);
                    if lo < hi {
                        let d2 = if *n > 0.0 { format!("{kdn} * (e - s[{fe}])") } else { "0.0".into() };
                        u += &format!("            v = {fkp} * e + {fki} * s[{i}] + {d2}\n");
                        u += &format!("            # anti-windup: hold the integral while the output is limited and e pushes further\n");
                        u += &format!("            ((v > {hi} && e * {ki} > 0) || (v < {lo} && e * {ki} < 0)) || (s[{i}] += e * Ts)\n",
                                      hi = f("hi", *hi), lo = f("lo", *lo), ki = fki);
                    } else {
                        u += &format!("            s[{i}] += e * Ts\n");
                    }
                    if *n > 0.0 {
                        u += &format!("            s[{fe}] = e + (s[{fe}] - e) * exp(-{fnn} * Ts)\n");
                    }
                    u += &format!("            s[{ep}] = e\n        end\n");
                    upd += &u;
                    if Self::feedthrough(&b.kind) {
                        format!("{v} = let e = {u0}; {}; end", lim(raw, *lo, *hi))
                    } else {
                        // Ki only: evaluated before its input may be known
                        if has(bid, "kp") || has(bid, "kd") {
                            head += &format!("    {fkp} == 0 && {fkd} == 0 || error(\"make: {}'s Kp and Kd are 0 in this file and must stay 0: use lab_design\")\n", b.name);
                        }
                        format!("{v} = {}", lim(format!("{fki} * s[{i}]"), *lo, *hi))
                    }
                }
                BKind::Relay { on, off, y_on, y_off } => {
                    let k = s0.len() + 1;
                    s0.push(0.0);
                    s0_note.push(format!("{}: on (1) / off (0)", b.name));
                    let cond = format!("({u0} >= {} || ({u0} > {} && s[{k}] == 1.0))", f("on", *on), f("off", *off));
                    upd += &format!("        s[{k}] = {cond} ? 1.0 : 0.0     # {}\n", b.name);
                    format!("{v} = {cond} ? {} : {}", f("y_on", *y_on), f("y_off", *y_off))
                }
                BKind::StateFeedback { k: gains, nbar } => {
                    let terms: Vec<String> = gains.iter().enumerate()
                        .map(|(i, g)| format!("{} * {}", f(&format!("k[{i}]"), *g), input(b.id, &format!("x{}", i + 1)))).collect();
                    format!("{v} = {} * {} - ({})", f("nbar", *nbar), input(b.id, "r"), terms.join(" + "))
                }
                BKind::Mpc(spec) => {
                    let p = mpc_design(spec, self.timestep).unwrap();
                    let k = s0.len() + 1; // model state, last move, moves (warm start), sample counter
                    s0.extend(std::iter::repeat_n(0.0, p.n + p.nc + 2));
                    s0_note.push(format!("{}: model x1..x{}, u, U1..U{}, counter", b.name, p.n, p.nc));
                    if !mpc_fn {
                        if !smpc_fn {
                            head += QP_JL;
                        }
                        head += MPC_JL;
                        mpc_fn = true;
                    }
                    let jm = |v: &[f64], r: usize, c: usize| format!("permutedims(reshape({}, {c}, {r}))", jvec(v));
                    head += &format!("    mpc_{v} = (n = {}, nc = {}, m = max(1, round(Int, {} / Ts, RoundNearestTiesAway)),  # {}: MPC\n",
                                     p.n, p.nc, jf(spec.ts), b.name);
                    head += &format!("        ad = {}, bd = {}, c = {}, d = {},\n", jm(&p.ad, p.n, p.n), jvec(&p.bd), jvec(&p.c), jf(p.d));
                    head += &format!("        h = {}, mr = {}, mf = {},\n", jm(&p.h, p.nc, p.nc), jvec(&p.mr), jm(&p.mf, p.nc, p.n));
                    head += &format!("        rw = {}, lo = {}, hi = {})\n", jf(p.rw), jf(p.lo), jf(p.hi));
                    format!("{v} = mpc_step!(s, {k}, mpc_{v}, {}, {})", input(b.id, "ref"), input(b.id, "mo"))
                }
                BKind::StateMpc(spec) => {
                    let p = smpc_design(spec, self.timestep).unwrap();
                    let k = s0.len() + 1; // nominal state, started, v, u, moves (warm start), sample counter
                    s0.extend(std::iter::repeat_n(0.0, p.n + p.nc + 4));
                    s0_note.push(format!("{}: z1..z{}, started, v, u, U1..U{}, counter", b.name, p.n, p.nc));
                    if !smpc_fn {
                        if !mpc_fn {
                            head += QP_JL;
                        }
                        head += SMPC_JL;
                        smpc_fn = true;
                    }
                    let jm = |v: &[f64], r: usize, c: usize| format!("permutedims(reshape({}, {c}, {r}))", jvec(v));
                    head += &format!("    smpc_{v} = (n = {}, nc = {}, m = max(1, round(Int, {} / Ts, RoundNearestTiesAway)),  # {}: State MPC\n",
                                     p.n, p.nc, jf(spec.ts), b.name);
                    head += &format!("        ad = {}, bd = {}, h = {}, gx = {}, gr = {},\n", jm(&p.ad, p.n, p.n), jvec(&p.bd),
                                     jm(&p.h, p.nc, p.nc), jm(&p.gx, p.nc, p.n), jvec(&p.gr));
                    head += &format!("        rd = {}, vlo = {}, vhi = {}, lo = {}, hi = {}, tube = {}, k = {})\n",
                                     jf(p.rd), jf(p.vlo), jf(p.vhi), jf(p.lo), jf(p.hi), p.tube, jvec(&p.k));
                    let xs: Vec<String> = (0..p.n).map(|i| input(b.id, &format!("x{}", i + 1))).collect();
                    format!("{v} = smpc_step!(s, {k}, smpc_{v}, {}, [{}])", input(b.id, "ref"), xs.join(", "))
                }
                _ => continue,
            };
            outs += &format!("        {line:<60} # {}\n", b.btype_label());
        }

        // initial state from the joint blocks
        let nonzero = ph.joints.iter().any(|j| j.2 != 0.0 || j.3 != 0.0) || !pe.init.is_empty();
        let mut init = String::new();
        // a joint's initial position / velocity: its expression when it follows a model parameter
        // (a Revolute joint's field is in degrees)
        let init_of = |id: u32, key: &str, si: f64| -> Option<String> {
            match pe.init.get(&(id, key.to_string())) {
                Some(e) if matches!(self.block(id).map(|b| &b.kind), Some(BKind::Revolute(_))) => Some(format!("deg2rad({e})")),
                Some(e) => Some(format!("({e})")),
                None => (si != 0.0).then(|| jf(si)),
            }
        };
        if nonzero {
            init += "    m = p.model\n    d = KinetusLab.Data(m)\n    qpos0, qvel0 = copy(qpos(d)), copy(qvel(d))\n";
            init += "    jn = joint_names(m)\n";
            init += "    qa = KinetusLab.model_array(m, :jnt_qposadr, m.njnt)\n    va = KinetusLab.model_array(m, :jnt_dofadr, m.njnt)\n";
            for (jb, jname, q0, v0) in &ph.joints {
                if let Some(x) = init_of(*jb, "q0", *q0) {
                    init += &format!("    qpos0[qa[findfirst(==(\"{jname}\"), jn)] + 1] = {x}\n");
                }
                if let Some(x) = init_of(*jb, "v0", *v0) {
                    init += &format!("    qvel0[va[findfirst(==(\"{jname}\"), jn)] + 1] = {x}\n");
                }
            }
        } else {
            init += "    qpos0, qvel0 = nothing, nothing    # every joint starts at 0\n";
        }

        let mut s = String::new();
        s += &format!("# KinetusLab's controller for \"{model_name}\", written by KinetusLab: the diagram's signal\n");
        s += "# blocks as a Julia controller, so Julia runs the same loop as ▶ Run in KinetusLab.\n";
        s += "# KinetusLab rewrites this file whenever the diagram changes: edit the blocks there, not here.\n#\n";
        s += &format!("#   make = include(\"{}_controller.jl\")\n", model_name);
        s += "#   ctrl, qpos0, qvel0 = make(p, Ts)      # p = Plant(model); Ts = the sampling time\n";
        if !pe.free.is_empty() {
            let ex: Vec<String> = pe.free.iter().take(2).map(|(n, v)| format!("{n} = {}", jf(v * 2.0))).collect();
            s += &format!("#   ctrl, qpos0, qvel0 = make(p, Ts; {})   # other model parameters\n", ex.join(", "));
        }
        s += "#   r = simulate(p, ctrl; T = 5, Ts = Ts, qpos = qpos0, qvel = qvel0)\n#\n";
        s += &format!("# KinetusLab evaluates the blocks at every physics step: Ts = {} s gives its result.\n", jf(self.timestep));
        if pe.free.is_empty() {
            s += "function (p::Plant, Ts::Real)\n";
        } else {
            s += "function (p::Plant, Ts::Real; params...)\n";
            s += &param_preamble(pe, model_name);
        }
        s += "    outs, ins = output_labels(p), input_labels(p)\n";
        s += "    out_index(n) = (k = findfirst(==(n), outs); k === nothing ? error(\"the plant has no output '$n' (outputs: $(join(outs, \", \")); names inside subsystems follow their ports (README: Subsystems))\") : k)\n";
        s += "    in_index(n) = (k = findfirst(==(n), ins); k === nothing ? error(\"the plant has no input '$n' (inputs: $(join(ins, \", \")))\") : k)\n";
        s += "    nu = length(ins)\n";
        s += &head;
        if !s0_note.is_empty() {
            s += &format!("    # block states: {}\n", s0_note.join("; "));
        }
        s += &format!("    s0 = Float64{}\n", jvec(&s0));
        for (k, e) in &s0_expr {
            s += &format!("    s0[{k}] = {e}\n");
        }
        // the signals the Scopes show, reported to KinetusLab while Julia runs (its Scopes follow)
        // (and the Displays, To File and To Workspace blocks)
        let mut probes = self.scope_signals();
        for (sk, r) in self.sink_sources() {
            if !probes.iter().any(|(n, _)| *n == sk.signal) {
                probes.push((sk.signal, r));
            }
        }
        let quoted: Vec<String> = probes.iter().map(|(n, _)| format!("\"{}\"", names.get(n).unwrap_or(n))).collect();
        s += &format!("    probes = [{}]    # what the Scopes and the other sinks show\n", quoted.join(", "));
        s += "    f = function (t, y, s, pr)\n";
        if !sensed.is_empty() {
            s += "        # measured: the plant outputs the blocks use\n";
            s += &sensed;
        }
        if !outs.is_empty() {
            s += "        # the blocks' outputs, in evaluation order\n";
            s += &outs;
        }
        if !probes.is_empty() {
            s += "        # the Scope and sink signals\n";
            for (k, (_, r)) in probes.iter().enumerate() {
                s += &format!("        pr[{}] = {}\n", k + 1, var.get(r).map_or("0.0", |v| v.as_str()));
            }
        }
        s += "        # the plant inputs\n        u = zeros(nu)\n";
        s += &drive;
        if !upd.is_empty() {
            s += "        # the blocks' states advance one sample Ts\n";
            s += &upd;
        }
        s += "        return u\n    end\n";
        s += &init;
        s += "    (BlockController(f, s0, probes; Ts = Ts), qpos0, qvel0)\nend\n";
        Ok(s)
    }
}

/// The start of a controller file's `make` when the model has parameters: the keywords and their
/// values in the file, the derived ones, the fields the file cannot recompute, and the mechanism's
/// MJCF lines that follow them (KinetusLab.jl rebuilds the plant's model from them).
fn param_preamble(pe: &ParamExport, model_name: &str) -> String {
    use crate::plotfig::jl_str;
    let mut s = String::from("    # the model parameters (Model settings in KinetusLab) are keywords: make(p, Ts; name = value)\n");
    let nt = |v: &[(String, f64)]| format!("({}{})", v.iter().map(|(n, x)| format!("{n} = {}", jf(*x))).collect::<Vec<_>>().join(", "),
                                           if v.len() == 1 { "," } else { "" });
    s += &format!("    defaults = {}\n", nt(&pe.free));
    s += "    P = KinetusLab.model_params(defaults, params)\n";
    for (n, _) in &pe.free {
        s += &format!("    P_{n} = P.{n}\n");
    }
    for (n, e) in &pe.derived {
        s += &format!("    P_{n} = {e}    # derived\n");
    }
    if !pe.fixed.is_empty() {
        let items: Vec<String> = pe.fixed.iter().map(|(w, ps)| {
            format!("{} => [{}]", jl_str(w), ps.iter().map(|p| format!(":{p}")).collect::<Vec<_>>().join(", "))
        }).collect();
        s += &format!("    KinetusLab.params_fixed(defaults, P, {}, [\n        {}])\n", jl_str(model_name), items.join(",\n        "));
    }
    let lines: Vec<String> = pe.lines.iter().map(|l| {
        let nums: Vec<String> = l.nums.iter().map(|(b, sl)| {
            format!("({}, Tuple{{Int, Float64}}[{}])", jf(*b), sl.iter().map(|(f, k)| format!("({}, {})", f + 1, jf(*k))).collect::<Vec<_>>().join(", "))
        }).collect();
        format!("(old = {}, parts = [{}], nums = [{}])", jl_str(&l.old),
                l.parts.iter().map(|p| jl_str(p)).collect::<Vec<_>>().join(", "), nums.join(", "))
    }).collect();
    if pe.mech.is_empty() {
        s += &format!("    KinetusLab.set_mechanism!(p, {}, [], Float64[], Float64[], KinetusLab.param_changes(defaults, P))\n", jl_str(model_name));
    } else {
        s += "    # the mechanism's fields that follow them, and the lines of its MJCF they change\n";
        s += &format!("    mech = [{}]    # {}\n", pe.mech.iter().map(|m| m.1.clone()).collect::<Vec<_>>().join(", "),
                      pe.mech.iter().map(|m| m.0.clone()).collect::<Vec<_>>().join(", "));
        s += &format!("    mech0 = Float64[{}]\n", pe.mech.iter().map(|m| jf(m.2)).collect::<Vec<_>>().join(", "));
        s += &format!("    KinetusLab.set_mechanism!(p, {}, [\n        {}],\n        mech, mech0, KinetusLab.param_changes(defaults, P))\n",
                      jl_str(model_name), lines.join(",\n        "));
    }
    s
}

/// A field expression as Julia code with the model parameters as `P_<name>` (for a controller file
/// that takes them as keywords); None when it names anything else (a mask parameter).
pub fn jl_param_expr(text: &str, params: &[String]) -> Option<String> {
    let c: Vec<char> = text.chars().collect();
    let mut o = String::new();
    let mut i = 0;
    while i < c.len() {
        let ch = c[i];
        if ch.is_ascii_digit() || ch == '.' {
            let s = i;
            while i < c.len() && (c[i].is_ascii_digit() || c[i] == '.') {
                i += 1;
            }
            if i < c.len() && matches!(c[i], 'e' | 'E') {
                let mut j = i + 1;
                if j < c.len() && matches!(c[j], '+' | '-') {
                    j += 1;
                }
                if j < c.len() && c[j].is_ascii_digit() {
                    while j < c.len() && c[j].is_ascii_digit() {
                        j += 1;
                    }
                    i = j;
                }
            }
            o.extend(&c[s..i]);
            // "2e" is 2 times e in the app (an error there): never a Julia literal 2e
            if i < c.len() && (c[i].is_alphabetic() || c[i] == '(') {
                o.push('*');
            }
        } else if ch.is_alphabetic() && ch != 'π' {
            let s = i;
            while i < c.len() && (c[i].is_alphanumeric() || c[i] == '_') {
                i += 1;
            }
            let w: String = c[s..i].iter().collect();
            let call = c[i..].iter().find(|x| !x.is_whitespace()) == Some(&'(');
            if call && EXPR_FUNCS.contains(&w.as_str()) {
                o += &w;
            } else if params.contains(&w) {
                o += &format!("P_{w}");
            } else if w == "pi" {
                o += "pi";
            } else if w == "e" {
                o += "ℯ";
            } else {
                return None;
            }
        } else {
            match ch {
                '×' | '·' => o.push('*'),
                '−' => o.push('-'),
                'π' => o += "pi",
                _ => o.push(ch),
            }
            i += 1;
        }
    }
    Some(o)
}

/// A line of MJCF cut into its text and its numbers (`parts` has one more entry than the numbers).
fn split_nums(line: &str) -> (Vec<String>, Vec<f64>) {
    let (p, n, _) = split_nums_text(line);
    (p, n)
}

/// [`split_nums`], also with each number as written.
fn split_nums_text(line: &str) -> (Vec<String>, Vec<f64>, Vec<String>) {
    let c: Vec<char> = line.chars().collect();
    let (mut parts, mut nums, mut cur, mut texts) = (vec![], vec![], String::new(), vec![]);
    let mut i = 0;
    while i < c.len() {
        let prev_ok = i == 0 || !(c[i - 1].is_alphanumeric() || c[i - 1] == '_' || c[i - 1] == '.');
        let digit_at = |k: usize| k < c.len() && (c[k].is_ascii_digit() || (c[k] == '.' && k + 1 < c.len() && c[k + 1].is_ascii_digit()));
        let start = prev_ok && (digit_at(i) || (c[i] == '-' && digit_at(i + 1)));
        if !start {
            cur.push(c[i]);
            i += 1;
            continue;
        }
        let s = i;
        if c[i] == '-' {
            i += 1;
        }
        while i < c.len() && (c[i].is_ascii_digit() || c[i] == '.') {
            i += 1;
        }
        if i < c.len() && matches!(c[i], 'e' | 'E') {
            let mut j = i + 1;
            if j < c.len() && matches!(c[j], '+' | '-') {
                j += 1;
            }
            if j < c.len() && c[j].is_ascii_digit() {
                while j < c.len() && c[j].is_ascii_digit() {
                    j += 1;
                }
                i = j;
            }
        }
        let t: String = c[s..i].iter().collect();
        match t.parse::<f64>() {
            Ok(v) => {
                parts.push(std::mem::take(&mut cur));
                nums.push(v);
                texts.push(t);
            }
            Err(_) => cur += &t,
        }
    }
    parts.push(cur);
    (parts, nums, texts)
}

/// A line of the model's MJCF whose numbers follow model parameters: `old` as written, its text
/// `parts`, and per number (value as written, [(mechanism field, slope)]).
#[derive(Clone, Debug)]
pub struct MechLine {
    pub old: String,
    pub parts: Vec<String>,
    pub nums: Vec<(f64, Vec<(usize, f64)>)>,
}

/// What a controller file needs to take the model parameters as keywords, `make(p, Ts; k = 20)`
/// (gap 5 of the Dyad comparison): which fields follow which parameters, as Julia expressions.
#[derive(Clone, Debug, Default)]
pub struct ParamExport {
    /// the parameters a user sets (name, value in the file)
    pub free: Vec<(String, f64)>,
    /// the derived ones in order (name, Julia expression)
    pub derived: Vec<(String, String)>,
    /// signal-block fields (flat block id, field key) → Julia expression
    pub sig: HashMap<(u32, String), String>,
    /// joint blocks' initial position / velocity (flat block id, "q0"/"v0") → Julia expression
    pub init: HashMap<(u32, String), String>,
    /// fields the file cannot recompute (what, why) and the parameters they follow
    pub fixed: Vec<(String, Vec<String>)>,
    /// mechanism fields (label, Julia expression, value in the file)
    pub mech: Vec<(String, String, f64)>,
    /// the MJCF lines they change
    pub lines: Vec<MechLine>,
}

impl Diagram {
    /// [`ParamExport`] of this (top-level) diagram for `model_name`: each parameter is nudged and the
    /// fields that move are found in the flat diagram; mechanism fields are nudged both ways and
    /// the MJCF lines they change recorded, when every number there follows the field linearly.
    pub fn param_export(&self, model_name: &str) -> ParamExport {
        let mut pe = ParamExport::default();
        if self.params.is_empty() {
            return pe;
        }
        let names: Vec<String> = self.params.iter().map(|p| p.name.clone()).collect();
        let flat_of = |d: &Diagram| if d.needs_flatten() { d.flat_names().0 } else { d.clone() };
        let base = flat_of(self);
        let vars = self.param_vars();
        for (p, (_, v)) in self.params.iter().zip(&vars) {
            if p.expr.trim().is_empty() {
                pe.free.push((p.name.clone(), p.value));
            } else {
                pe.derived.push((p.name.clone(), jl_param_expr(&p.expr, &names).unwrap_or_else(|| jf(*v))));
            }
        }
        // which fields follow which parameters
        let mut dep: Vec<((u32, String), Vec<String>)> = vec![];
        for (i, p) in self.params.iter().enumerate() {
            if !p.expr.trim().is_empty() {
                continue;
            }
            let mut d2 = self.clone();
            d2.params[i].value = p.value + 0.01 * p.value.abs().max(1.0);
            let _ = d2.apply_params();
            let f2 = flat_of(&d2);
            for (a, b) in base.blocks.iter().zip(&f2.blocks) {
                if a.id != b.id {
                    continue;
                }
                for fi in mask_fields(&a.kind) {
                    if let (Some(x), Some(y)) = (get_field(&a.kind, &fi.key), get_field(&b.kind, &fi.key)) {
                        if (x - y).abs() > 1e-12 * x.abs().max(1.0) {
                            let key = (a.id, fi.key.clone());
                            match dep.iter_mut().find(|d| d.0 == key) {
                                Some(d) => d.1.push(p.name.clone()),
                                None => dep.push((key, vec![p.name.clone()])),
                            }
                        }
                    }
                }
            }
        }
        let mut mech: Vec<(u32, String, String, String, f64, Vec<String>)> = vec![];
        let closed = base.physics(model_name).is_ok_and(|p| !p.loops.is_empty());
        for ((id, key), ps) in &dep {
            let Some(b) = base.block(*id) else { continue };
            let label = mask_fields(&b.kind).into_iter().find(|f| f.key == *key).map(|f| f.label).unwrap_or_else(|| key.clone());
            let shown = format!("{} {label}", b.name);
            let Some(expr) = b.exprs.get(&label).and_then(|t| jl_param_expr(t, &names)) else {
                pe.fixed.push((format!("{shown} (it is set inside a masked subsystem)"), ps.clone()));
                continue;
            };
            if b.kind.btype().is_physical() {
                if closed && matches!(b.kind, BKind::Revolute(_) | BKind::Prismatic(_)) && (key == "q0" || key == "v0") {
                    pe.fixed.push((format!("{shown} (the closed mechanism is assembled when KinetusLab writes the file)"), ps.clone()));
                } else if matches!(b.kind, BKind::Revolute(_) | BKind::Prismatic(_)) && (key == "q0" || key == "v0") {
                    pe.init.insert((*id, key.clone()), expr);
                } else {
                    mech.push((*id, key.clone(), shown, expr, get_field(&b.kind, key).unwrap_or(0.0), ps.clone()));
                }
            } else if matches!(b.kind, BKind::Constant { .. } | BKind::Step { .. } | BKind::Sine { .. } | BKind::Ramp { .. }
                | BKind::SigGen { .. } | BKind::Gain { .. } | BKind::Saturation { .. } | BKind::Integrator { .. } | BKind::TransferFcn { .. }
                | BKind::LeadLag { .. } | BKind::Pid { .. } | BKind::Relay { .. } | BKind::StateFeedback { .. }) {
                pe.sig.insert((*id, key.clone()), expr);
            } else if b.kind.btype().is_electrical() {
                pe.fixed.push((format!("{shown} (the circuit's equations are computed when KinetusLab writes the file)"), ps.clone()));
            } else {
                pe.fixed.push((format!("{shown} (the {} block's design is computed when KinetusLab writes the file)", b.btype_label()), ps.clone()));
            }
        }
        if mech.is_empty() {
            return pe;
        }
        let Ok(ph0) = base.physics(model_name) else {
            pe.fixed.extend(mech.into_iter().map(|m| (format!("{} (the mechanism does not build)", m.2), m.5)));
            return pe;
        };
        let lines0: Vec<&str> = ph0.xml.lines().collect();
        let mut per_line: BTreeMap<usize, (Vec<String>, Vec<(f64, Vec<(usize, f64)>)>)> = BTreeMap::new();
        'field: for (id, key, shown, expr, v0, ps) in mech {
            let delta = 0.01 * v0.abs().max(1.0);
            let xml_at = |v: f64| {
                let mut d = base.clone();
                if let Some(b) = d.block_mut(id) {
                    set_field(&mut b.kind, &key, v);
                }
                d.physics(model_name).ok().map(|p| p.xml)
            };
            let (Some(xp), Some(xm)) = (xml_at(v0 + delta), xml_at(v0 - delta)) else {
                pe.fixed.push((format!("{shown} (the mechanism does not build near its value)"), ps));
                continue;
            };
            let (lp, lm): (Vec<&str>, Vec<&str>) = (xp.lines().collect(), xm.lines().collect());
            if lp.len() != lines0.len() || lm.len() != lines0.len() {
                pe.fixed.push((format!("{shown} (it changes the mechanism's structure)"), ps));
                continue;
            }
            let mut contrib = vec![];
            for k in 0..lines0.len() {
                if lp[k] == lines0[k] && lm[k] == lines0[k] {
                    continue;
                }
                let ((s0, n0), (sp, np), (sm, nm)) = (split_nums(lines0[k]), split_nums(lp[k]), split_nums(lm[k]));
                if s0 != sp || s0 != sm || lines0.iter().filter(|l| **l == lines0[k]).count() != 1 {
                    pe.fixed.push((format!("{shown} (it changes more than numbers in the model)"), ps));
                    continue 'field;
                }
                for j in 0..n0.len() {
                    let (b, p, m) = (n0[j], np[j], nm[j]);
                    if ((p - b) - (b - m)).abs() > 1e-6 * (p - b).abs().max((b - m).abs()) + 4e-9 {
                        pe.fixed.push((format!("{shown} (the model does not follow it linearly, e.g. an angle)"), ps));
                        continue 'field;
                    }
                    // to 10 significant digits: the MJCF's numbers are rounded to 1e-9, so a slope of
                    // 1.0000000000000009 is 1 (and k = 20 gives stiffness 20, as KinetusLab writes it)
                    let slope = (p - m) / (2.0 * delta);
                    let slope = format!("{slope:.9e}").parse::<f64>().unwrap_or(slope);
                    if slope != 0.0 {
                        contrib.push((k, j, slope));
                    }
                }
            }
            let idx = pe.mech.len();
            pe.mech.push((shown, expr, v0));
            for (k, j, slope) in contrib {
                let e = per_line.entry(k).or_insert_with(|| {
                    let (s, n) = split_nums(lines0[k]);
                    (s, n.into_iter().map(|x| (x, vec![])).collect())
                });
                e.1[j].1.push((idx, slope));
            }
        }
        for (k, (parts, nums)) in per_line {
            // the numbers that do not move stay text
            let (_, _, texts) = split_nums_text(lines0[k]);
            let (mut p2, mut n2) = (vec![parts[0].clone()], vec![]);
            for (j, (b, sl)) in nums.into_iter().enumerate() {
                if sl.is_empty() {
                    let last = p2.last_mut().unwrap();
                    last.push_str(&texts[j]);
                    last.push_str(&parts[j + 1]);
                } else {
                    n2.push((b, sl));
                    p2.push(parts[j + 1].clone());
                }
            }
            pe.lines.push(MechLine { old: lines0[k].to_string(), parts: p2, nums: n2 });
        }
        pe
    }
}

/// Julia helper written once into a controller with a Julia Function block: its result as a tuple of
/// `n` numbers (a number for one output, or a vector / tuple of n), or a clear error.
const JF_OUT_JL: &str = "    jf_out(r::Real, n, name) = n == 1 ? (Float64(r),) : error(\"$name returned 1 number, the block has $n outputs\")
    jf_out(r, n, name) = length(r) == n ? Tuple(Float64.(collect(r))) : error(\"$name returned $(length(r)) numbers, the block has $n outputs\")
";

/// The Julia name of a Julia Function block's function: its block name as an identifier.
pub fn julia_fcn_ident(block: &str) -> String {
    let mut s: String = block.chars().map(|c| if c.is_alphanumeric() || c == '_' { c } else { '_' }).collect();
    if s.is_empty() || s.chars().next().is_some_and(|c| c.is_ascii_digit()) {
        s.insert(0, 'f');
    }
    s
}

/// The file of a Julia Function block's code: `<model>_<block>.jl`, next to `<model>_controller.jl`
/// (`<model>_<block>_fcn.jl` when KinetusLab writes a file of the plain name itself).
/// `block`: the name in the flattened diagram ("Ctl_Fn" for Fn in the subsystem Ctl).
pub fn julia_fcn_file(model: &str, block: &str) -> String {
    let f = julia_fcn_ident(block);
    if is_generated_suffix(&f) { format!("{model}_{f}_fcn.jl") } else { format!("{model}_{f}.jl") }
}

/// Whether KinetusLab writes `<model>_<s>.jl` itself (Windows file names ignore case).
fn is_generated_suffix(s: &str) -> bool {
    let s = s.to_lowercase();
    ["controller", "run", "workspace", "response", "bode", "linear"].contains(&s.as_str())
        || s.starts_with("response_controller_") || s.starts_with("bode_controller_")
}

/// `name`, or `name2`, `name3`, … when `files` (the Julia scripts folder) hold the code of a Julia
/// Function block of an earlier model called that: a new model must not take over its code.
pub fn free_model_name(name: &str, files: &[String]) -> String {
    let taken = |n: &str| {
        let pre = format!("{}_", n.to_lowercase());
        files.iter().any(|f| f.to_lowercase().strip_prefix(&pre).and_then(|r| r.strip_suffix(".jl"))
            // (<model>_<scope>_plot.jl is an exported Scope)
            .is_some_and(|r| !is_generated_suffix(r) && !r.ends_with("_plot")))
    };
    (1..).map(|k| if k == 1 { name.to_string() } else {
        // a model name has at most 24 characters
        let k = k.to_string();
        format!("{}{k}", name.chars().take(24 - k.len()).collect::<String>())
    }).find(|n| !taken(n)).unwrap()
}

/// The template a new Julia Function block's file starts from: its function with the block's
/// inputs and outputs.
pub fn julia_fcn_template(model: &str, block: &str, n_in: u8, n_out: u8) -> String {
    let (ni, no) = (n_in.max(1) as usize, n_out.max(1) as usize);
    let f = julia_fcn_ident(block);
    let ins: Vec<String> = (1..=ni).map(|i| format!("u{i}")).collect();
    let outs: Vec<String> = (1..=no).map(|i| format!("y{i}")).collect();
    let mut s = format!("# The Julia Function block \"{block}\" of the KinetusLab model \"{model}\".\n");
    s += &format!("# {ni} input{} ({}) and {no} output{} ({}): KinetusLab calls {f}(t, u, s) at every step.\n",
                  if ni == 1 { "" } else { "s" }, ins.join(", "), if no == 1 { "" } else { "s" }, outs.join(", "));
    s += "#   t  the time [s]\n";
    s += &format!("#   u  the inputs, a vector: u[1] is the block's port u1{}\n", if ni > 1 { format!(" … u[{ni}] is u{ni}") } else { String::new() });
    s += "#   s  a Dict for the block's own state (empty at the start of each run), e.g. s[:integral]\n";
    s += &format!("# Return the outputs: {}.\n", if no == 1 { "one number".to_string() } else { format!("{no} numbers, e.g. ({})", outs.join(", ")) });
    s += "# Save (Ctrl+S) and press ▶ Run in KinetusLab: a model with this block runs in Julia.\n";
    s += "# If you change the number of inputs or outputs, change the function to match.\n";
    s += &format!("function {f}(t, u, s)\n");
    for (i, n) in ins.iter().enumerate() {
        s += &format!("    {n} = u[{}]\n", i + 1);
    }
    if ni >= 2 {
        s += "    e = u1 - u2                         # e.g. reference minus measurement\n";
    } else {
        s += "    e = u1\n";
    }
    s += "    # an example: a PI controller (Ts is the time since the last call)\n";
    s += "    Ts = t - get(s, :t, t)\n    s[:t] = t\n";
    s += "    s[:integral] = get(s, :integral, 0.0) + e * Ts\n";
    s += "    kp, ki = 10.0, 1.0\n";
    s += "    y1 = kp * e + ki * s[:integral]\n";
    for n in outs.iter().skip(1) {
        s += &format!("    {n} = 0.0\n");
    }
    s += &format!("    return {}\nend\n", if no == 1 { "y1".to_string() } else { format!("({})", outs.join(", ")) });
    s
}

impl Diagram {
    /// The signals wired to Scopes, once each, in Scope order: (display name, source output).
    pub fn scope_signals(&self) -> Vec<(String, PortRef)> {
        if self.needs_flatten() {
            let (flat, names) = self.flat_names();
            return flat.scope_signals().into_iter().map(|(n, r)| (names.get(&n).cloned().unwrap_or(n), r)).collect();
        }
        let mut v: Vec<(String, PortRef)> = vec![];
        for b in self.blocks.iter().filter(|b| b.kind.btype() == BType::Scope) {
            for p in b.kind.ports() {
                if let Some(r) = self.source_of(&PortRef::new(b.id, &p.name)) {
                    let n = self.signal_name(r);
                    if !v.iter().any(|(m, _)| *m == n) {
                        v.push((n, r.clone()));
                    }
                }
            }
        }
        v
    }

    /// The diagram with every subsystem expanded (itself when it has none): the Response page's
    /// test-step runs work on it.
    pub fn flat(&self) -> Diagram {
        if self.needs_flatten() { self.flatten().0 } else { self.clone() }
    }

    /// The name the analyses give the source block `id` of the diagram at `path` (None: not a source).
    pub fn analysis_input(&self, path: &[u32], id: u32) -> Option<String> {
        let (flat, origin) = self.flatten();
        let mut full = path.to_vec();
        full.push(id);
        let k = *origin.iter().find(|(_, p)| **p == full)?.0;
        flat.test_inputs().into_iter().find(|i| i.0 == k).map(|i| i.1)
    }

    /// WP2 (2026-12-14): the inputs the Analysis window's Response page can step: the source blocks
    /// (Constant, Step, Sine, Ramp) of the flat diagram, as (block id, name), in diagram order.
    pub fn test_inputs(&self) -> Vec<(u32, String)> {
        self.blocks.iter().filter(|b| source_value(&b.kind).is_some()).map(|b| (b.id, b.name.clone())).collect()
    }

    /// Make source `id` follow the signal block `kind` (a test's step or sine): a signal source
    /// becomes `kind`; a constant Voltage or Current Source takes its value from a new `kind` block
    /// wired to its input. The copy is only run, never shown.
    fn drive_source(&mut self, id: u32, kind: BKind) {
        let Some(b) = self.blocks.iter_mut().find(|b| b.id == id) else { return };
        match &mut b.kind {
            BKind::VoltageSource { input, .. } | BKind::CurrentSource { input, .. } if !*input => {
                *input = true;
                let port = if matches!(b.kind, BKind::VoltageSource { .. }) { "v" } else { "i" };
                let (name, pos) = (format!("{}_test", b.name), [b.pos[0] - 120.0, b.pos[1]]);
                let s = self.add_named(&name, kind, pos);
                let _ = self.connect(PortRef::new(s, "y"), PortRef::new(id, port));
            }
            k => *k = kind,
        }
    }

    /// A test step's size and time for source `id` that suit it: a Step block's own step at its own
    /// time; else 10 % of a Constant's value or a Sine's amplitude (0.1 when that is 0), small so the
    /// response stays near the starting point. It comes at t = 0 when every joint starts at rest at
    /// 0, else after a third of the run, so the start's own transient has died away first.
    pub fn default_test_step(&self, id: u32) -> (f64, f64) {
        let at_rest = self.blocks.iter().all(|b| match &b.kind {
            BKind::Revolute(j) | BKind::Prismatic(j) => j.q0 == 0.0 && j.v0 == 0.0,
            _ => true,
        });
        let t0 = if at_rest { 0.0 } else { (self.stop_time / 3.0 * 10.0).round() / 10.0 };
        let small = |v: f64| if v != 0.0 { 0.1 * v } else { 0.1 };
        match self.block(id).map(|b| &b.kind) {
            Some(BKind::Step { t0, y0, y1 }) if y1 != y0 => (y1 - y0, t0.max(0.0)),
            Some(BKind::Constant { v } | BKind::VoltageSource { value: v, .. } | BKind::CurrentSource { value: v, .. }) => (small(*v), t0),
            Some(BKind::Sine { amp, .. } | BKind::SigGen { amp, .. }) => (small(*amp), t0),
            _ => (0.1, t0),
        }
    }

    /// WP2: the diagram for a step response from source `id` (call on a flat diagram): that source
    /// becomes a step of size `amp` at `t0` from its value at t = 0, and every other source holds
    /// its value at t = 0, so the run shows the response to this one input about the starting point.
    /// Review 2026-12-14 (F3): a copy of this flat diagram with a hidden Scope on every limited PID's
    /// output and every Saturation's input, so a run can tell whether a limit was reached (the
    /// response is then not the linear model's). Returns the copy, the probe Scope's block id and
    /// per probe (block name, signal name, lo, hi, true for a PID output).
    pub fn with_limit_probes(&self) -> (Diagram, u32, Vec<(String, String, f64, f64, bool)>) {
        let mut d = self.clone();
        let mut taps: Vec<(PortRef, String, f64, f64, bool)> = vec![];
        for b in &self.blocks {
            match b.kind {
                BKind::Pid { lo, hi, .. } if lo < hi => taps.push((PortRef::new(b.id, "y"), b.name.clone(), lo, hi, true)),
                BKind::Saturation { lo, hi } if lo < hi => {
                    if let Some(w) = self.wires.iter().find(|w| w.b.block == b.id && w.b.port == "u") {
                        taps.push((w.a.clone(), b.name.clone(), lo, hi, false));
                    }
                }
                _ => {}
            }
        }
        if taps.is_empty() {
            return (d, 0, vec![]);
        }
        // a valid name no block uses (names must start with a letter)
        let mut name = "LimitProbe".to_string();
        let mut k = 1;
        while d.blocks.iter().any(|b| b.name == name) {
            k += 1;
            name = format!("LimitProbe{k}");
        }
        let sc = d.add_named(&name, BKind::Scope { n: taps.len().min(255) as u8 }, [-1.0e5, -1.0e5]);
        let mut out = vec![];
        for (k, (src, name, lo, hi, pid)) in taps.into_iter().enumerate() {
            let sig = d.signal_name(&src);
            if d.connect(src, PortRef::new(sc, &format!("in{}", k + 1))).is_ok() {
                out.push((name, sig, lo, hi, pid));
            }
        }
        (d, sc, out)
    }

    pub fn with_test_step(&self, id: u32, amp: f64, t0: f64) -> Diagram {
        let mut d = self.clone();
        for b in d.blocks.iter_mut() {
            let Some(v0) = source_start(&b.kind) else { continue };
            b.kind = BKind::Constant { v: v0 };
        }
        if let Some(v0) = self.block(id).and_then(|b| source_value(&b.kind)) {
            d.drive_source(id, BKind::Step { t0, y0: v0, y1: v0 + amp });
        }
        d
    }

    /// WP55 (F313, F314): where the diagram comes to rest when every source holds its value at
    /// t = 0 (call on a flat diagram): it runs for up to `max_t` seconds. `AtRest` when no Scope
    /// signal moves (the start is already the operating point); `Settled` with the time all
    /// signals stay within 0.5 % of their range of their final value, the state at the end and the final values;
    /// `Moving` when a signal still drifts over the last 10 % of the run or the run blew up;
    /// `TimeOut` when `cancel` stopped it before its end.
    pub fn settle_point(&self, model_name: &str, max_t: f64, cancel: &AtomicBool) -> Settle {
        self.settle_point_with(model_name, max_t, cancel, &AtomicU32::new(0))
    }

    fn settle_point_with(&self, model_name: &str, max_t: f64, cancel: &AtomicBool, progress: &AtomicU32) -> Settle {
        let Some((id, _)) = self.test_inputs().into_iter().next() else {
            return Settle::AtRest { state: self.start_state(model_name), values: vec![] };
        };
        let mut held = self.with_test_step(id, 0.0, 0.0);
        held.endless_tracks();
        held.stop_time = max_t;
        let Ok(out) = held.simulate_with(model_name, cancel, progress) else { return Settle::Moving };
        let Some(state) = out.end_state.clone() else {
            return match out.stopped_at {
                Some(t) if cancel.load(Ordering::Relaxed) => Settle::TimeOut { t, max_t },
                _ => Settle::Moving,
            };
        };
        let mut t_settle: f64 = 0.0;
        let mut values = vec![];
        let mut moved = false;
        // the measured signals decide (not the joint positions: a car cruising at a steady speed has a
        // position that grows for ever, and it is still an operating point)
        let sig = out.scopes.iter().flat_map(|s| s.traces.iter().map(|t| (Some(t.0.clone()), t.2.clone())));
        let refs: Vec<String> = self.scope_signals().into_iter().filter(|(_, r)| self.is_reference(r)).map(|(n, _)| n).collect();
        for (name, y) in sig {
            let n = y.len().min(out.t.len());
            if n < 3 {
                continue;
            }
            let yf = y[n - 1];
            if let Some(nm) = &name {
                if !refs.contains(nm) {
                    values.push((nm.clone(), yf));
                }
            }
            let (lo, hi) = y[..n].iter().fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(*v), b.max(*v)));
            let range = hi - lo;
            if !(range > 1e-9 * yf.abs().max(1.0)) {
                continue;
            }
            moved = true;
            if crate::core::still_moving(&out.t[..n], &y[..n], 0.0) {
                return Settle::Moving;
            }
            // within 0.5 % of its range: close enough that a small test step starts from the operating point
            if let Some(k) = (0..n).rev().find(|&k| (y[k] - yf).abs() > 0.005 * range) {
                t_settle = t_settle.max(out.t[(k + 1).min(n - 1)]);
            }
        }
        if !moved { Settle::AtRest { state: self.start_state(model_name), values } } else { Settle::Settled { t: t_settle, state, values } }
    }

    /// The state a run starts in: the joints' initial positions and speeds (review 2026-12-18, W3:
    /// the linear model was taken with every joint at 0). The signal blocks start at their own
    /// initial states, which the linear model uses when none is given here. Empty when the model
    /// does not build.
    fn start_state(&self, model_name: &str) -> EndState {
        let Some((ph, model)) = self.physics(model_name).ok().and_then(|ph| Model::from_xml(&ph.xml, None).ok().map(|m| (ph, m))) else {
            return EndState::default();
        };
        let mut d = Data::new(&model);
        for (_, jn, q0, v0) in &ph.joints {
            if let Some(j) = model.name2id(mjtObj_::mjOBJ_JOINT, jn) {
                d.qpos()[model.jnt_qposadr()[j] as usize] = *q0;
                d.qvel()[model.jnt_dofadr()[j] as usize] = *v0;
            }
        }
        let mut mech = d.qpos().to_vec();
        mech.extend_from_slice(d.qvel());
        mech.extend_from_slice(d.act());
        EndState { t: 0.0, mech, blocks: HashMap::new() }
    }


    /// The operating-point line of an Analysis page (WP55): where the linear model and the step
    /// start. `units`: a signal's unit by name.
    pub fn settle_text(s: &Settle, units: &dyn Fn(&str) -> String) -> String {
        match s {
            // whether it is an equilibrium is said apart, from the derivatives there (M3)
            Settle::AtRest { .. } => "Operating point: the start (the joints' initial positions and speeds, the blocks' and the circuit's \
                                      initial states) with the sources at their values at t = 0.".into(),
            Settle::Settled { t, values, .. } => {
                let v: Vec<String> = values.iter().take(4).map(|(n, x)| {
                    let u = units(n);
                    format!("{n} = {}{}", crate::core::fmt(*x), if u.is_empty() { String::new() } else { format!(" {u}") })
                }).collect();
                format!("Operating point: where the diagram settles with the sources at their values at t = 0 (after {} s): {}.",
                        crate::core::fmt(*t), v.join(", "))
            }
            Settle::Moving => "Operating point: every joint position and speed 0 (not the joints' initial positions), because the diagram \
                               does not come to rest with the sources held (it drifts or oscillates): the linear model describes \
                               small motions about that point only.".into(),
            Settle::TimeOut { t, max_t } => format!("The operating point was not found in time: the search had reached t = {} s of at most \
                {} s when it was stopped. The computer is busy, or the model is slow to run. Close other programs, or shorten the stop \
                time (the search runs up to 3 × the stop time), then try again.", crate::core::fmt(*t), crate::core::fmt(*max_t)),
        }
    }

    /// WP2 step 2: one point of a stepped sine on the whole diagram (call on a flat diagram).
    /// Source `id` becomes `v0 + amp·sin(ωt)` (v0 its value at t = 0), the others hold their value
    /// at t = 0; the run lasts `settle` s (at least 2 periods) plus `meas_cycles` periods, and a
    /// sine is fitted to each output over the measured periods ([`crate::core::sine_fit`], as the
    /// Frequency response page). Returns (gain, phase [deg], R²) per output, or why it failed.
    #[allow(clippy::too_many_arguments)]
    pub fn sine_point(&self, name: &str, id: u32, amp: f64, w: f64, settle: f64, meas_cycles: f64, outputs: &[String],
                      cancel: &AtomicBool) -> Result<Vec<(f64, f64, f64)>, String> {
        let period = 2.0 * std::f64::consts::PI / w;
        let v0 = self.block(id).and_then(|b| source_value(&b.kind)).ok_or("the input is not a source block")?;
        let t_meas = settle.max(2.0 * period);
        let mut d = self.clone();
        for b in d.blocks.iter_mut().filter(|b| b.id != id) {
            if let Some(v) = source_start(&b.kind) {
                b.kind = BKind::Constant { v };
            }
        }
        d.drive_source(id, BKind::Sine { amp, freq: w / (2.0 * std::f64::consts::PI), phase: 0.0, bias: v0 });
        d.endless_tracks();
        d.stop_time = t_meas + meas_cycles * period;
        let out = d.simulate_with(name, cancel, &AtomicU32::new(0))
            .map_err(|e| e.into_iter().filter(|i| i.error).map(|i| i.msg).collect::<Vec<_>>().join("; "))?;
        if let Some(t) = out.stopped_at {
            return Err(format!("stopped at t = {} s", crate::core::fmt(t)));
        }
        if let Some(t) = out.unstable_at {
            return Err(format!("the run became unstable at t = {} s", crate::core::fmt(t)));
        }
        let i0 = out.t.iter().position(|&t| t >= t_meas).ok_or("the run is too short")?;
        outputs.iter().map(|o| {
            let y = out.scopes.iter().flat_map(|s| &s.traces).find(|t| t.0 == *o).map(|t| &t.2)
                .ok_or_else(|| format!("no Scope signal {o}"))?;
            let n = y.len().min(out.t.len());
            if n < i0 + 4 {
                return Err("the run is too short".to_string());
            }
            let (g, ph, r2) = crate::core::sine_fit(&out.t[i0..n], &y[i0..n], w);
            Ok((g / amp.abs(), ph.to_degrees() + if amp < 0.0 { 180.0 } else { 0.0 }, r2))
        }).collect()
    }

    /// WP2 step 2: the Julia controller of a stepped sine (call on a flat diagram): source `id`
    /// becomes `v0 + amp·sin(2π·SINE_HZ[]·t)`, where `SINE_HZ` is a `Ref` the script defines and sets
    /// for each frequency; the other sources hold their value at t = 0.
    pub fn julia_controller_sine(&self, model_name: &str, id: u32, amp: f64) -> Result<String, String> {
        const MARK: f64 = 0.012_345_678_901_234_5;
        let v0 = self.block(id).and_then(|b| source_value(&b.kind)).ok_or("the input is not a source block")?;
        let mut d = self.clone();
        for b in d.blocks.iter_mut().filter(|b| b.id != id) {
            if let Some(v) = source_start(&b.kind) {
                b.kind = BKind::Constant { v };
            }
        }
        d.drive_source(id, BKind::Sine { amp, freq: MARK, phase: 0.0, bias: v0 });
        let c = d.julia_controller(model_name)?;
        let pat = format!("2pi * {} * t", jf(MARK));
        if c.matches(&pat).count() != 1 {
            return Err("the sine's frequency was not found in the controller".into());
        }
        Ok(c.replace(&pat, "2pi * SINE_HZ[] * t"))
    }

    /// The Scopes with their traces' names and units and no samples yet (filled by a run).
    pub fn empty_scopes(&self) -> Vec<ScopeData> {
        if self.needs_flatten() {
            let (flat, names) = self.flat_names();
            let mut v = flat.empty_scopes();
            for t in v.iter_mut().flat_map(|sd| sd.traces.iter_mut()) {
                if let Some(n) = names.get(&t.0) { t.0 = n.clone(); }
            }
            return v;
        }
        self.blocks.iter().filter(|b| b.kind.btype() == BType::Scope).map(|b| {
            let srcs: Vec<&PortRef> = b.kind.ports().iter().filter_map(|p| self.source_of(&PortRef::new(b.id, &p.name))).collect();
            let traces = srcs.iter().map(|r| {
                (self.signal_name(r), self.port(r).map(|p| p.unit).unwrap_or("").to_string(), vec![])
            }).collect();
            let reference = srcs.iter().map(|r| self.is_reference(r)).collect();
            ScopeData { block: b.id, name: b.name.clone(), traces, reference }
        }).collect()
    }

    /// Every Scope of the model by its path of block ids: its name in a run and its signals' names by port.
    pub fn plot_names(&self) -> HashMap<Vec<u32>, PlotNames> {
        let (flat, origin) = self.flatten();
        let names = self.flat_names().1;
        flat.blocks.iter().filter(|b| b.kind.btype() == BType::Scope).filter_map(|b| {
            let signals = b.kind.ports().into_iter().filter_map(|p| {
                let n = flat.signal_name(flat.source_of(&PortRef::new(b.id, &p.name))?);
                Some((p.name, names.get(&n).cloned().unwrap_or(n)))
            }).collect();
            Some((origin.get(&b.id)?.clone(), PlotNames { scope: b.name.clone(), signals }))
        }).collect()
    }

    /// The Edit plot settings are kept by name: after a rename, Group or Ungroup they follow their Scope and
    /// signals. `before`: [`plot_names`](Self::plot_names) before it; `moved`: where the block at a path is
    /// now. Returns what has another name: (before, now).
    pub fn carry_styles(&mut self, before: &HashMap<Vec<u32>, PlotNames>, moved: impl Fn(&[u32]) -> Vec<u32>) -> Vec<(PlotNames, PlotNames)> {
        let now = self.plot_names();
        let pairs: Vec<(PlotNames, PlotNames)> = before.iter().filter_map(|(p, b)| Some((b.clone(), now.get(&moved(p))?.clone())))
            .filter(|(b, n)| b != n).collect();
        let taken: Vec<Option<ScopeStyle>> = pairs.iter().map(|(b, _)| self.scope_styles.remove(&b.scope)).collect();
        for ((b, n), st) in pairs.iter().zip(taken) {
            let Some(mut st) = st else { continue };
            st.traces = st.traces.into_iter().map(|(k, v)| (b.renamed(n, &k), v)).collect();
            self.scope_styles.insert(n.scope.clone(), st);
        }
        pairs
    }

    /// This level's wired Display, To File and To Workspace blocks, without values, and their sources.
    fn sink_sources(&self) -> Vec<(SinkData, PortRef)> {
        self.blocks.iter().filter_map(|b| {
            let (target, digits) = match &b.kind {
                BKind::Display { digits } => (String::new(), *digits),
                BKind::ToFile { file } => (file.clone(), 0),
                BKind::ToWorkspace { var } => (var.clone(), 0),
                _ => return None,
            };
            let r = self.source_of(&PortRef::new(b.id, "u"))?;
            let unit = self.port(r).map(|p| p.unit).unwrap_or("").to_string();
            Some((SinkData { block: b.id, path: vec![b.id], name: b.name.clone(), kind: Some(b.kind.btype()), target, digits,
                             signal: self.signal_name(r), unit, values: vec![] }, r.clone()))
        }).collect()
    }

    /// The whole model's wired sinks without values, with their paths and signal names on the canvas (a
    /// run in Julia fills them, as [`empty_scopes`](Self::empty_scopes)).
    pub fn empty_sinks(&self) -> Vec<SinkData> {
        if !self.needs_flatten() {
            return self.sink_sources().into_iter().map(|(sk, _)| sk).collect();
        }
        let (flat, origin) = self.flatten();
        let names = self.flat_names().1;
        flat.sink_sources().into_iter().map(|(mut sk, _)| {
            if let Some(p) = origin.get(&sk.block) { sk.path = p.clone(); }
            if let Some(n) = names.get(&sk.signal) { sk.signal = n.clone(); }
            sk
        }).collect()
    }

    /// Is the signal from `r` a reference: a Step or Constant source, or a block named
    /// …reference / setpoint / target… (F267)?
    pub fn is_reference(&self, r: &PortRef) -> bool {
        let Some(b) = self.block(r.block) else { return false };
        let n = b.name.to_lowercase();
        matches!(b.kind, BKind::Step { .. } | BKind::Constant { .. })
            || ["reference", "setpoint", "set_point", "target"].iter().any(|k| n.contains(k))
    }
}

/// The CSV header of a Model Builder run (the blocks run at every physics step; every step is kept).
/// The CSV header of a Builder run: the MJCF and (F194) the diagram that ran (`ran`, hashed: the
/// signal blocks' parameters are not in the MJCF) and the run's label.
pub fn scope_meta(out: &SimOut, model: &str, ran: Option<&Diagram>, label: Option<&str>) -> crate::export::RunMeta {
    crate::export::RunMeta {
        model: model.to_string(),
        xml: out.xml.clone(),
        h: out.h,
        ts: out.hw_ts,
        integrator: out.integrator.clone(),
        record: "every step".into(),
        note: Some(if out.hw_ts.is_some() {
            "KinetusLab Scopes: a run with an Arduino, read and written every Ts; the other blocks are evaluated at every step h"
        } else {
            "KinetusLab Scopes: the blocks are evaluated at every physics step h"
        }.into()),
        diagram: ran.map(|d| to_json(model, d)),
        label: label.map(str::to_string),
        columns: Some("t [s], then each Scope's signals in port order (Scope: signal [unit])".into()),
    }
}

/// A run's Scope data as CSV columns: t, then every Scope's traces in port order, named
/// "Scope: signal [unit]" (shorter traces of a stopped run are padded by the CSV writer).
pub fn scope_csv(out: &SimOut) -> Vec<(String, Vec<f64>)> {
    scope_cols(&out.t, &out.scopes)
}

/// [`scope_csv`] of a time vector and Scope data (a kept earlier run).
pub fn scope_cols(t: &[f64], scopes: &[ScopeData]) -> Vec<(String, Vec<f64>)> {
    if t.is_empty() {
        return vec![];
    }
    let mut cols = vec![("t [s]".to_string(), t.to_vec())];
    for s in scopes {
        for (name, unit, v) in &s.traces {
            let u = if unit.is_empty() { String::new() } else { format!(" [{unit}]") };
            cols.push((format!("{}: {name}{u}", s.name), v.clone()));
        }
    }
    cols
}

impl Block {
    fn btype_label(&self) -> String {
        match &self.kind {
            BKind::Sum { signs } => format!("{}: Sum ({signs})", self.name),
            k => format!("{}: {}", self.name, k.btype().label()),
        }
    }
}

// =====================================================================================
// Undo / redo
// =====================================================================================

/// Undo/redo history (one finished edit = one step; see `builder::History`).
#[derive(Clone, Debug)]
pub struct History {
    undo: Vec<(Diagram, u32)>,
    redo: Vec<(Diagram, u32)>,
    base: Diagram,
    base_doc: u32,
    /// which opened model the diagram being edited is: an undo can go back past an Open, and the
    /// window then needs that model's name and file again
    pub doc: u32,
}

impl History {
    pub const LIMIT: usize = 200;

    pub fn new(d: &Diagram) -> History {
        History { undo: vec![], redo: vec![], base: d.clone(), base_doc: 0, doc: 0 }
    }
    /// The last committed state (before this frame's edits).
    pub fn base(&self) -> &Diagram {
        &self.base
    }
    fn same(&self, d: &Diagram) -> bool {
        self.doc == self.base_doc && *d == self.base
    }
    /// Make `d` (of model `doc`) the current state; returns the one before.
    fn step(&mut self, d: Diagram, doc: u32) -> (Diagram, u32) {
        self.doc = doc;
        (std::mem::replace(&mut self.base, d), std::mem::replace(&mut self.base_doc, doc))
    }
    pub fn commit(&mut self, d: &Diagram) -> bool {
        if self.same(d) {
            return false;
        }
        let before = self.step(d.clone(), self.doc);
        self.undo.push(before);
        if self.undo.len() > Self::LIMIT {
            self.undo.remove(0);
        }
        self.redo.clear();
        true
    }
    pub fn undo(&mut self, current: &Diagram) -> Option<Diagram> {
        self.commit(current);
        let (prev, doc) = self.undo.pop()?;
        let after = self.step(prev.clone(), doc);
        self.redo.push(after);
        Some(prev)
    }
    pub fn redo(&mut self, current: &Diagram) -> Option<Diagram> {
        if !self.same(current) {
            self.commit(current);
            return None;
        }
        let (next, doc) = self.redo.pop()?;
        let before = self.step(next.clone(), doc);
        self.undo.push(before);
        Some(next)
    }
    pub fn can_undo(&self, current: &Diagram) -> bool {
        !self.undo.is_empty() || !self.same(current)
    }
    pub fn can_redo(&self, current: &Diagram) -> bool {
        !self.redo.is_empty() && self.same(current)
    }
}

// =====================================================================================
// Files
// =====================================================================================

/// Saved models are `name.kinetus` (JSON text inside).
pub const FILE_SUFFIX: &str = ".kinetus";
/// The suffix up to 0.10.20: these files still open; saving one writes `name.kinetus` beside it.
pub const OLD_SUFFIX: &str = ".scape.json";

/// Whether `path` is a saved model by its name (`.kinetus`, or `.scape.json` from before 0.10.21).
pub fn is_model_file(path: &std::path::Path) -> bool {
    let p = path.to_string_lossy().to_lowercase();
    p.ends_with(FILE_SUFFIX) || p.ends_with(OLD_SUFFIX)
}

/// The file of the saved model `name` in `dir`: `name.kinetus`, or the older `name.scape.json` when
/// only that one exists.
pub fn model_path(dir: &std::path::Path, name: &str) -> std::path::PathBuf {
    let (new, old) = (dir.join(format!("{name}{FILE_SUFFIX}")), dir.join(format!("{name}{OLD_SUFFIX}")));
    if !new.is_file() && old.is_file() { old } else { new }
}

/// Where 💾 Save writes a model opened from `path`: an older `.scape.json` (or `.design.json`) becomes `name.kinetus`
/// beside it (the old file stays as it is), any other file keeps its name.
pub fn save_path(path: &std::path::Path) -> std::path::PathBuf {
    let f = path.file_name().and_then(|s| s.to_str()).unwrap_or("");
    // (a System Builder design, converted when opened, is not written over either)
    let cut = |s: &str| f.len().checked_sub(s.len()).filter(|n| *n > 0 && f.is_char_boundary(*n) && f[*n..].eq_ignore_ascii_case(s));
    match cut(OLD_SUFFIX).or_else(|| cut(".design.json")) {
        Some(n) => path.with_file_name(format!("{}{FILE_SUFFIX}", &f[..n])),
        None => path.to_path_buf(),
    }
}
const FILE_FORMAT: &str = "mujoco_lab_model_builder";
/// The file format version written (U3, 2026-12-15): 1.x opens every 0.10.x file (version 1) and
/// 1.x file (version 2); a file from a newer KinetusLab opens with a note listing what was ignored;
/// a change of meaning bumps the version.
pub const FILE_VERSION: u32 = 2;

#[derive(Serialize, Deserialize)]
struct ModelFile {
    format: String,
    version: u32,
    name: String,
    diagram: Diagram,
}

pub fn to_json(name: &str, d: &Diagram) -> String {
    serde_json::to_string_pretty(&ModelFile { format: FILE_FORMAT.into(), version: FILE_VERSION, name: name.into(), diagram: d.clone() })
        .expect("diagram serialises")
}

/// Read a Model Builder file, or convert an old System Builder design (`.design.json`).
pub fn from_json(text: &str, fallback_name: &str) -> Result<(String, Diagram), String> {
    from_json_notes(text, fallback_name).map(|(n, d, _)| (n, d))
}

/// Settings outside what the Builder can run, corrected; returns what was changed.
pub fn sanitize(d: &mut Diagram) -> Vec<String> {
    let mut notes = vec![];
    if !(d.timestep.is_finite() && d.timestep >= 1e-5) {
        notes.push(format!("time step {} s is below the smallest allowed (1e-5 s): set to 1e-5 s", d.timestep));
        d.timestep = 1e-5;
    } else if d.timestep > 0.5 {
        notes.push(format!("time step {} s is above the largest allowed (0.5 s): set to 0.5 s", d.timestep));
        d.timestep = 0.5;
    }
    if !(d.stop_time.is_finite() && d.stop_time > 0.0) {
        notes.push(format!("stop time {} s must be positive: set to 10 s", d.stop_time));
        d.stop_time = 10.0;
    }
    notes
}

/// [`from_json`] that also returns the corrections made to the file's settings ([`sanitize`]).
/// A Model Builder file that does not parse is reported by the first block that does not.
pub fn from_json_notes(text: &str, fallback_name: &str) -> Result<(String, Diagram, Vec<String>), String> {
    // a file saved by Notepad starts with a byte-order mark (F320)
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    let value: Option<serde_json::Value> = serde_json::from_str(text).ok();
    let is_model = value.as_ref().and_then(|v| v.get("format")).and_then(|f| f.as_str()) == Some(FILE_FORMAT);
    if is_model {
        if let Err(e) = serde_json::from_str::<ModelFile>(text) {
            return Err(model_file_error(value.as_ref().unwrap(), &e));
        }
    }
    if let Ok(f) = serde_json::from_str::<ModelFile>(text) {
        if f.format != FILE_FORMAT {
            return Err(format!("not a KinetusLab model (format '{}')", f.format));
        }
        let mut d = f.diagram;
        let mut ids: Vec<u32> = d.blocks.iter().map(|b| b.id).collect();
        ids.sort_unstable();
        if ids.windows(2).any(|w| w[0] == w[1]) {
            return Err("the file has two blocks with the same id".into());
        }
        d.next_id = d.next_id.max(ids.last().map_or(1, |m| m + 1));
        // settings this version does not know: listed, not dropped in silence (F318, F319)
        let mut notes = vec![];
        if f.version > FILE_VERSION {
            notes.push(format!("made by a newer KinetusLab (file format {}; this one reads up to {FILE_VERSION}): \
                                settings it does not know were ignored", f.version));
        }
        if let Some(v) = &value {
            notes.extend(unknown_keys(v, &d));
        }
        notes.extend(d.prune_wires());
        notes.extend(sanitize(&mut d));
        let name = if builder::valid_name(&f.name) { f.name } else { builder::sanitize_name(fallback_name) };
        return Ok((name, d, notes));
    }
    let (name, design) = builder::design_from_json(text, fallback_name)?;
    Ok((name, from_design(&design), vec![]))
}

/// Every key name the model format uses: the keys of the built-in models saved, the fields saved
/// only when not at their default (read from this file's serde attributes), and the file's own.
fn known_keys() -> &'static BTreeSet<String> {
    static K: std::sync::OnceLock<BTreeSet<String>> = std::sync::OnceLock::new();
    K.get_or_init(|| {
        fn walk(v: &serde_json::Value, out: &mut BTreeSet<String>) {
            match v {
                serde_json::Value::Object(o) => {
                    for (k, x) in o {
                        out.insert(k.clone());
                        walk(x, out);
                    }
                }
                serde_json::Value::Array(a) => a.iter().for_each(|x| walk(x, out)),
                _ => {}
            }
        }
        let mut out: BTreeSet<String> = ["format", "version", "name", "diagram"].iter().map(|s| s.to_string()).collect();
        let mut all: Vec<Diagram> = gallery().into_iter().map(|g| g.2).collect();
        all.extend(labs().into_iter().map(|l| l.1));
        for d in &all {
            if let Ok(v) = serde_json::to_value(d) {
                walk(&v, &mut out);
            }
        }
        // every library block's fields, also of a block no built-in model uses (To File's file)
        for t in LIBRARY.iter().flat_map(|(_, ts)| ts.iter()) {
            if let Ok(v) = serde_json::to_value(t.default_kind()) {
                walk(&v, &mut out);
            }
        }
        // a field after a serde attribute (default / skip_serializing_if / rename): it may be left
        // out of every built-in model, yet it is known
        let src = include_str!("scape.rs");
        let mut after_attr = false;
        for line in src.lines() {
            let t = line.trim();
            if t.starts_with("#[serde(") {
                after_attr = true;
                for part in t.split("rename = \"").skip(1).chain(t.split("alias = \"").skip(1)) {
                    if let Some(n) = part.split('"').next() {
                        out.insert(n.to_string());
                    }
                }
                continue;
            }
            if after_attr && !t.starts_with("///") && !t.starts_with("#[") {
                let t = t.strip_prefix("pub ").unwrap_or(t);
                if let Some((id, _)) = t.split_once(':') {
                    if !id.is_empty() && id.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
                        out.insert(id.to_string());
                    }
                }
                after_attr = false;
            }
        }
        out
    })
}

/// The keys of a model file this version ignores, as load notes with the nearest known key:
/// "Block 'Slider': unknown field 'fricton' (did you mean 'friction'?): ignored". A key only
/// counts when removing it leaves the diagram the same.
fn unknown_keys(v: &serde_json::Value, parsed: &Diagram) -> Vec<String> {
    let known = known_keys();
    let mut notes = vec![];
    // (JSON pointer path, key, where in words)
    fn walk(v: &serde_json::Value, path: String, place: String, known: &BTreeSet<String>, out: &mut Vec<(String, String, String)>) {
        match v {
            serde_json::Value::Object(o) => {
                for (k, x) in o {
                    if !known.contains(k) {
                        out.push((path.clone(), k.clone(), place.clone()));
                    }
                    // free-form maps (the values of expressions, styles, parameters) have user keys
                    if matches!(k.as_str(), "exprs" | "scope_styles" | "traces" | "params") {
                        continue;
                    }
                    walk(x, format!("{path}/{k}"), place.clone(), known, out);
                }
            }
            serde_json::Value::Array(a) => {
                for (i, x) in a.iter().enumerate() {
                    let place = if path.ends_with("/blocks") {
                        x.get("name").and_then(|n| n.as_str()).map(|n| format!("Block '{n}'")).unwrap_or(place.clone())
                    } else {
                        place.clone()
                    };
                    walk(x, format!("{path}/{i}"), place, known, out);
                }
            }
            _ => {}
        }
    }
    let mut cands = vec![];
    walk(v, String::new(), "The model".into(), known, &mut cands);
    for (path, key, place) in cands.into_iter().take(20) {
        let mut c = v.clone();
        let Some(o) = c.pointer_mut(&path).and_then(|o| o.as_object_mut()) else { continue };
        o.remove(&key);
        let same = serde_json::from_value::<ModelFile>(c).is_ok_and(|f| {
            let mut d = f.diagram;
            d.next_id = parsed.next_id;
            d == *parsed
        });
        if !same {
            continue;
        }
        let near = known.iter().map(|k| (edit_distance(&key.to_lowercase(), &k.to_lowercase()), k))
            .filter(|(e, k)| *e <= 2.max(key.len() / 4) && *e < k.len()).min_by_key(|(e, _)| *e).map(|(_, k)| k);
        notes.push(match near {
            Some(k) => format!("{place}: unknown field '{key}' (did you mean '{k}'?): ignored"),
            None => format!("{place}: unknown field '{key}': ignored"),
        });
    }
    notes
}

/// Why a Model Builder file does not parse: the first block (or wire) that does not, by name.
fn model_file_error(v: &serde_json::Value, whole: &serde_json::Error) -> String {
    let diagram = v.get("diagram");
    if let Some(blocks) = diagram.and_then(|d| d.get("blocks")).and_then(|b| b.as_array()) {
        for (i, b) in blocks.iter().enumerate() {
            if let Err(e) = serde_json::from_value::<Block>(b.clone()) {
                let name = b.get("name").and_then(|n| n.as_str()).map(|n| format!("'{n}'")).unwrap_or_else(|| format!("number {}", i + 1));
                let kind = b.get("kind").and_then(|k| k.get("type")).and_then(|t| t.as_str()).map(String::from);
                let kind = kind.map(|k| format!("{k} ")).unwrap_or_default();
                let msg = strip_pos(&e.to_string());
                // "missing field mass" with a key "mas" in the block: name the typo (F174)
                if let Some(want) = msg.strip_prefix("missing field ") {
                    // a key of the block's kind that is close to the missing one and, renamed, makes
                    // the block parse (so it is not one of the kind's own fields)
                    let keys: Vec<String> = b.get("kind").and_then(|k| k.as_object()).map(|o| o.keys().cloned().collect()).unwrap_or_default();
                    let fixes = |k: &String| {
                        let mut c = b.clone();
                        let Some(o) = c.get_mut("kind").and_then(|k| k.as_object_mut()) else { return false };
                        let Some(v) = o.remove(k) else { return false };
                        o.insert(want.to_string(), v);
                        serde_json::from_value::<Block>(c).is_ok()
                    };
                    if let Some(k) = keys.iter().filter(|k| k.as_str() != want && edit_distance(k, want) <= 2).find(|k| fixes(k)) {
                        return format!("{kind}block {name}: unknown field '{k}' (did you mean '{want}'?)");
                    }
                }
                return format!("{kind}block {name}: {msg}");
            }
        }
    }
    if let Some(wires) = diagram.and_then(|d| d.get("wires")).and_then(|w| w.as_array()) {
        for (i, w) in wires.iter().enumerate() {
            if let Err(e) = serde_json::from_value::<Wire>(w.clone()) {
                return format!("wire number {}: {}", i + 1, strip_pos(&e.to_string()));
            }
        }
    }
    format!("not a valid KinetusLab file: {whole}")
}

/// Levenshtein distance of two short keys.
fn edit_distance(a: &str, b: &str) -> usize {
    let (a, b): (Vec<char>, Vec<char>) = (a.chars().collect(), b.chars().collect());
    let mut prev: Vec<usize> = (0..=b.len()).collect();
    for (i, ca) in a.iter().enumerate() {
        let mut cur = vec![i + 1; b.len() + 1];
        for (j, cb) in b.iter().enumerate() {
            cur[j + 1] = (prev[j] + usize::from(ca != cb)).min(prev[j + 1] + 1).min(cur[j] + 1);
        }
        prev = cur;
    }
    prev[b.len()]
}

/// serde's "… at line 1 column 2" refers to the block's own text: drop it.
fn strip_pos(e: &str) -> String {
    e.split(" at line ").next().unwrap_or(e).replace('`', "")
}

pub fn load_file(path: &std::path::Path) -> Result<(String, Diagram), String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    let stem = path.file_name().and_then(|s| s.to_str()).unwrap_or("model");
    from_json(&text, stem)
}

// =====================================================================================
// Headless export (WP53, D8): a design with other model parameter values, for Julia
// =====================================================================================

/// What [`export_design`] wrote.
#[derive(Debug)]
pub struct Exported {
    /// the design's name: its file name without `.kinetus`
    pub name: String,
    pub xml: std::path::PathBuf,
    pub controller: std::path::PathBuf,
    /// "k 8 → 20" per parameter that differs from the file's, then the derived ones that followed
    /// ("wn 2 → 3.162 (= sqrt(k/m))")
    pub changes: Vec<String>,
    /// what loading the file reported (unknown keys, a dropped wire, a corrected setting; WP58),
    /// also written to `<name>.notes.txt` and printed on stderr
    pub notes: Vec<String>,
}

/// The design's name from its file: "msd_params.kinetus" → "msd_params".
pub fn design_name(design: &std::path::Path) -> String {
    let f = design.file_name().and_then(|s| s.to_str()).unwrap_or("model");
    f.strip_suffix(FILE_SUFFIX).or_else(|| f.strip_suffix(OLD_SUFFIX)).or_else(|| f.strip_suffix(".json")).unwrap_or(f).to_string()
}

/// Build a Model Builder design with other values of its model parameters (`k = 20`), as the
/// Builder does after Model settings (derived parameters and field expressions follow, WP44), and
/// write `<name>.xml` (the MJCF, with a comment naming the file and the changes),
/// `<name>_controller.jl` (its signal blocks for Julia, as the Builder writes them) and
/// `<name>.changes.txt` (one change per line) into `out`.
pub fn export_design(design: &std::path::Path, params: &[(String, f64)], out: &std::path::Path) -> Result<Exported, String> {
    let (name, d, changes, notes) = design_with_params(design, params)?;
    let issues = |v: Vec<Issue>| v.iter().filter(|i| i.error).map(|i| i.msg.clone()).collect::<Vec<_>>().join("; ");
    let ph = d.physics(&name).map_err(issues)?;
    let ctrl = d.julia_controller(&name)?;
    std::fs::create_dir_all(out).map_err(|e| format!("could not create {}: {e}", out.display()))?;
    let file = design.file_name().and_then(|s| s.to_str()).unwrap_or("").replace("--", "- -");
    let note = if changes.is_empty() { String::new() } else { format!("; changed: {}", changes.join("; ").replace("--", "- -")) };
    let xml = out.join(format!("{name}.xml"));
    let ctl = out.join(format!("{name}_controller.jl"));
    let write = |p: &std::path::Path, s: &str| std::fs::write(p, s).map_err(|e| format!("could not write {}: {e}", p.display()));
    write(&xml, &format!("<!-- exported by KinetusLab from {file}{note} -->\n{}", ph.xml))?;
    write(&ctl, &ctrl)?;
    write(&out.join(format!("{name}.changes.txt")), &changes.iter().map(|c| format!("{c}\n")).collect::<String>())?;
    write(&out.join(format!("{name}.notes.txt")), &notes.iter().map(|c| format!("{c}\n")).collect::<String>())?;
    Ok(Exported { name, xml, controller: ctl, changes, notes })
}

/// A saved diagram with other values of its model parameters, as the app evaluates them:
/// (name, diagram, changes in the app's words, notes from reading the file).
pub fn design_with_params(design: &std::path::Path, params: &[(String, f64)]) -> Result<(String, Diagram, Vec<String>, Vec<String>), String> {
    let name = design_name(design);
    let text = std::fs::read_to_string(design).map_err(|e| format!("could not read {}: {e}", design.display()))?;
    let stem = design.file_name().and_then(|s| s.to_str()).unwrap_or("model");
    let (_, mut d, notes) = from_json_notes(&text, stem).map_err(|e| format!("could not read {}: {e}", design.display()))?;
    let before = d.param_vars();
    let mut changes = vec![];
    for (k, v) in params {
        let Some(i) = d.params.iter().position(|p| &p.name == k) else {
            let have: Vec<&str> = d.params.iter().map(|p| p.name.as_str()).collect();
            return Err(if have.is_empty() {
                format!("{name} has no model parameters (Model settings in KinetusLab), so '{k}' cannot be set")
            } else {
                format!("{name} has no model parameter '{k}'; it has: {}", have.join(", "))
            });
        };
        let p = &mut d.params[i];
        if !p.expr.trim().is_empty() {
            return Err(format!("model parameter {k} = {} is derived from the ones above it: set those instead", p.expr));
        }
        if !v.is_finite() {
            return Err(format!("model parameter {k}: {v} is not a number"));
        }
        if p.value != *v {
            changes.push(format!("{k} {} → {}", crate::core::fmt_num(p.value), crate::core::fmt_num(*v)));
        }
        p.value = *v;
    }
    let errs = d.derived_param_errors();
    if !errs.is_empty() {
        return Err(errs.join("; "));
    }
    let after = d.param_vars();
    for ((p, (_, a)), (_, b)) in d.params.iter().zip(&before).zip(&after) {
        if !p.expr.trim().is_empty() && a != b {
            changes.push(format!("{} {} → {} (= {})", p.name, crate::core::fmt_num(*a), crate::core::fmt_num(*b), p.expr));
        }
    }
    let errs = d.apply_params();
    if !errs.is_empty() {
        return Err(format!("these fields do not evaluate: {}", errs.join("; ")));
    }
    // the circuit's warnings (an unwired motor torque, an initial value not used, an unconnected
    // terminal) reach --linearize / --export and Julia's @warn as ▶ Run shows them (Dyad retest N2)
    let mut notes = notes;
    if let Ok(Some((_, w))) = d.flat().circuit() {
        notes.extend(w.into_iter().map(|i| i.msg));
    }
    Ok((name, d, changes, notes))
}

/// The whole diagram (mechanism and signal blocks, loops closed as drawn) linearised about its
/// operating point, as the Analysis window's Linearisation page does it: from the chosen source blocks
/// (`inputs`; empty: all) to the chosen Scope signals (`outputs`; empty: all but references). The
/// operating point is where the diagram settles with every source held at its value at t = 0.
/// Returns JSON for KinetusLab.jl's `lab_linearize`.
pub fn linearize_design(design: &std::path::Path, params: &[(String, f64)], inputs: &[String], outputs: &[String])
    -> Result<serde_json::Value, String> {
    linearize_design_within(design, params, inputs, outputs, SETTLE_LIMIT)
}

/// [`linearize_design`] with another time limit for the search for the operating point (an error when it
/// is not enough).
pub fn linearize_design_within(design: &std::path::Path, params: &[(String, f64)], inputs: &[String], outputs: &[String],
                               limit: std::time::Duration) -> Result<serde_json::Value, String> {
    let (name, d, changes, notes) = design_with_params(design, params)?;
    let flat = d.flat();
    let (_, shown) = d.flat_names();
    let show = |n: &str| shown.get(n).cloned().unwrap_or_else(|| n.to_string());
    let all_in = flat.test_inputs();
    let mut notes = notes;
    if all_in.is_empty() {
        if let Some(want) = inputs.first() {
            return Err(format!("{name} has no source block '{want}': it has no source block at all (Constant, Step, Sine Wave, \
                Ramp, Signal Generator, or a Voltage or Current Source)"));
        }
        notes.push(format!("{name} has no source block (Constant, Step, Sine Wave, Ramp, Signal Generator, or a Voltage or Current \
            Source): the linear model \
            has no inputs (A, and C for the Scope signals), about the joints' initial positions and speeds"));
    }
    let mut ins = vec![];
    for want in inputs {
        match all_in.iter().find(|(_, n)| n == want) {
            Some(i) => ins.push(i.clone()),
            None => return Err(format!("{name} has no source block '{want}'; its sources are: {}",
                                       all_in.iter().map(|i| i.1.as_str()).collect::<Vec<_>>().join(", "))),
        }
    }
    if ins.is_empty() {
        ins = all_in.clone();
    }
    let all_out: Vec<(String, String, String)> = flat.scope_signals().into_iter().filter(|(_, r)| !flat.is_reference(r))
        .map(|(n, r)| (show(&n), n, flat.port(&r).map(|p| p.unit).unwrap_or("").to_string())).collect();
    if all_out.is_empty() {
        return Err(format!("{name} has no Scope signal to use as an output (references are left out)"));
    }
    let mut outs = vec![];
    for want in outputs {
        match all_out.iter().find(|o| &o.0 == want || &o.1 == want) {
            Some(o) => outs.push(o.clone()),
            None => return Err(format!("{name} has no Scope signal '{want}'; its signals are: {}",
                                       all_out.iter().map(|o| o.0.as_str()).collect::<Vec<_>>().join(", "))),
        }
    }
    if outs.is_empty() {
        outs = all_out.clone();
    }
    let raw: Vec<String> = outs.iter().map(|o| o.1.clone()).collect();
    let settle = SettleRun::start(&flat, &name, limit).poll(limit).unwrap_or(Settle::Moving);
    // no linear model about a point that may be the wrong one
    if let Settle::TimeOut { .. } = &settle {
        return Err(format!("{name}: {}", Diagram::settle_text(&settle, &|_| String::new())));
    }
    let op = settle.state();
    let units = |n: &str| all_out.iter().find(|o| o.1 == n || o.0 == n).map(|o| o.2.clone()).unwrap_or_default();
    // said with the names the outputs carry
    let shown_settle = match &settle {
        Settle::Settled { t, state, values } =>
            Settle::Settled { t: *t, state: state.clone(), values: values.iter().map(|(n, v)| (show(n), *v)).collect() },
        s => s.clone(),
    };
    let settle_text = Diagram::settle_text(&shown_settle, &units);
    let mut lins = vec![];
    for (id, n) in &ins {
        lins.push(flat.linear_loop_at(&name, *id, &raw, op).map_err(|e| format!("from {n}: {e}"))?);
    }
    let free = lins.is_empty();
    if free {
        lins.push(flat.linear_free_at(&name, &raw, op)?);
    }
    let lins_in: &[LoopLinear] = if free { &[] } else { &lins };
    let settle_text = if free {
        "Operating point: the start (the joints' initial positions and speeds): the diagram has no source block.".to_string()
    } else { settle_text };
    let l0 = &lins[0];
    let n = l0.a.nrows();
    for (l, (_, nm)) in lins.iter().zip(&ins).skip(1) {
        let diff = l.a.iter().zip(l0.a.iter()).map(|(x, y)| (x - y).abs()).fold(0.0, f64::max);
        let scale = l0.a.iter().fold(1.0f64, |m, x| m.max(x.abs()));
        if l.a.nrows() != n || diff > 1e-6 * scale {
            return Err(format!("the linear model from {nm} has another A than from {}: linearise one input at a time", ins[0].1));
        }
    }
    let rows = |m: &crate::linalg::Mat| (0..m.nrows()).map(|i| (0..m.ncols()).map(|j| m[(i, j)]).collect::<Vec<f64>>()).collect::<Vec<_>>();
    let b: Vec<Vec<f64>> = (0..n).map(|i| lins_in.iter().map(|l| l.b[(i, 0)]).collect()).collect();
    let dm: Vec<Vec<f64>> = (0..outs.len()).map(|k| lins_in.iter().map(|l| l.d[k]).collect()).collect();
    // state names: the mechanics' states in MuJoCo's order (q, q̇, actuator states), then each signal
    // block's states under its name
    // (flattened subsystem names shown as the user named them; the joints' names are already theirs)
    let states: Vec<String> = l0.state_names.iter().enumerate().map(|(i, s)| match s.rsplit_once(['.', '[']) {
        Some((head, _)) if i >= l0.n_mech => format!("{}{}", show(head), &s[head.len()..]),
        _ => s.clone(),
    }).collect();
    let merged = l0.merged.clone();
    let u_op: Vec<f64> = ins.iter().map(|(id, _)| flat.blocks.iter().find(|b| b.id == *id).and_then(|b| source_value(&b.kind)).unwrap_or(0.0)).collect();
    let rest = l0.not_at_rest();
    let (op_kind, op_t, y_op) = match &settle {
        Settle::AtRest { values, .. } => ("at_rest", 0.0, values.iter().map(|(n, v)| (show(n), *v)).collect::<Vec<_>>()),
        Settle::Settled { t, values, .. } => ("settled", *t, values.iter().map(|(n, v)| (show(n), *v)).collect::<Vec<_>>()),
        Settle::Moving | Settle::TimeOut { .. } => ("moving", f64::NAN, vec![]),
    };
    // a point that is not an equilibrium is said so, whatever the settling run found (M3); the
    // note becomes a warning in Julia
    let op_kind = if rest.is_some() && op_kind != "moving" { "not_equilibrium" } else { op_kind };
    let mut notes = notes;
    if let Some(r) = &rest {
        notes.push(format!("The operating point is not an equilibrium ({r}): the linear model describes the motion near \
                            this instant only"));
    }
    // the outputs at the operating point: the settled values, else the linear model's own (no source
    // block, or a value the settling run did not record: Dyad retest N4)
    let y_op: Vec<Option<f64>> = outs.iter().enumerate().map(|(k, o)| y_op.iter().find(|(n, _)| *n == o.0 || *n == o.1).map(|(_, v)| *v)
        .or_else(|| l0.y_op.get(k).copied().filter(|v| v.is_finite()))).collect();
    let fin = |v: f64| if v.is_finite() { serde_json::json!(v) } else { serde_json::Value::Null };
    let active: Vec<String> = lins.iter().flat_map(|l| l.active_limits.iter().cloned()).collect::<std::collections::BTreeSet<_>>().into_iter().collect();
    Ok(serde_json::json!({
        "name": name,
        "a": rows(&l0.a), "b": b, "c": rows(&l0.c), "d": dm,
        "inputs": ins.iter().map(|i| show(&i.1)).collect::<Vec<_>>(),
        "outputs": outs.iter().map(|o| o.0.clone()).collect::<Vec<_>>(),
        "output_units": outs.iter().map(|o| o.2.clone()).collect::<Vec<_>>(),
        "states": states, "n_mech": l0.n_mech,
        "u_op": u_op, "y_op": y_op, "x_op": l0.x_op, "merged": merged,
        "operating_point": op_kind, "settle_time": fin(op_t), "operating_point_text": settle_text,
        "qacc_norm": l0.qacc_norm,
        "active_limits": active, "saturations": l0.saturations, "left_out": l0.left_out,
        "timestep": d.timestep,
        "changes": changes, "notes": notes,
    }))
}

/// A JSON value as a Julia literal: objects become NamedTuples, arrays `Any[…]`, null `nothing`.
pub fn json_to_julia(v: &serde_json::Value) -> String {
    use serde_json::Value as V;
    match v {
        V::Null => "nothing".into(),
        V::Bool(b) => b.to_string(),
        V::Number(n) => match (n.as_i64(), n.as_f64()) {
            (Some(i), _) if !n.is_f64() => i.to_string(),
            (_, Some(f)) if f.is_finite() => format!("{f:?}"),
            _ => "NaN".into(),
        },
        V::String(s) => {
            let mut o = String::from("\"");
            for c in s.chars() {
                match c {
                    '\\' | '"' | '$' => { o.push('\\'); o.push(c) }
                    '\n' => o.push_str("\\n"),
                    _ => o.push(c),
                }
            }
            o.push('"');
            o
        }
        V::Array(a) => format!("Any[{}]", a.iter().map(json_to_julia).collect::<Vec<_>>().join(", ")),
        V::Object(m) => format!("({}{})", m.iter().map(|(k, x)| format!("{k} = {}", json_to_julia(x))).collect::<Vec<_>>().join(",\n "),
                                if m.len() == 1 { "," } else { "" }),
    }
}

/// `kinetuslab.exe --linearize <design.kinetus> [--input <source> …] [--output <signal> …]
/// [--param k=20 …] --out <file.json>`: [`linearize_design`] with no window. Exit code 0 on
/// success; on failure 1, with the reason on stderr and in `<file>.error.txt`.
pub fn linearize_cli(args: &[String]) -> i32 {
    let mut design: Option<std::path::PathBuf> = None;
    let mut out: Option<std::path::PathBuf> = None;
    let (mut params, mut ins, mut outs, mut bad) = (vec![], vec![], vec![], vec![]);
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--out" => out = it.next().map(std::path::PathBuf::from),
            "--input" => ins.extend(it.next().cloned()),
            "--output" => outs.extend(it.next().cloned()),
            "--param" => match it.next().and_then(|kv| kv.split_once('=')) {
                Some((k, v)) => match v.trim().parse::<f64>() {
                    Ok(x) => params.push((k.trim().to_string(), x)),
                    Err(_) => bad.push(format!("--param {k}={v}: not a number")),
                },
                None => bad.push("--param needs name=value".to_string()),
            },
            s if design.is_none() && !s.starts_with("--") => design = Some(s.into()),
            s => bad.push(format!("unknown argument '{s}'")),
        }
    }
    let (Some(design), Some(out)) = (design, out) else {
        eprintln!("usage: kinetuslab --linearize <design.kinetus> [--input <source> …] [--output <signal> …] [--param name=value …] --out <file.json>");
        return 2;
    };
    let mut err_file = out.as_os_str().to_owned();
    err_file.push(".error.txt");
    let err_file = std::path::PathBuf::from(err_file);
    let _ = std::fs::remove_file(&err_file);
    let res = if bad.is_empty() { linearize_design(&design, &params, &ins, &outs) } else { Err(bad.join("; ")) };
    // `<file>.jl`: a Julia NamedTuple (KinetusLab.jl reads it with no JSON package); else JSON
    let jl = out.extension().is_some_and(|e| e == "jl");
    let res = res.and_then(|v| std::fs::write(&out, if jl { json_to_julia(&v) } else { serde_json::to_string_pretty(&v).unwrap_or_default() })
        .map_err(|e| format!("could not write {}: {e}", out.display())));
    match res {
        Ok(()) => 0,
        Err(e) => {
            eprintln!("{e}");
            let _ = std::fs::write(&err_file, &e);
            1
        }
    }
}

/// `kinetuslab.exe --export <design.kinetus> [--param k=20 …] [--out <folder>]`: [`export_design`]
/// with no window. The exit code is 0 on success; on failure it is 1 and the reason is in
/// `<out>/<name>.error.txt` (and on stderr).
pub fn export_cli(args: &[String]) -> i32 {
    let mut design: Option<std::path::PathBuf> = None;
    let mut out: Option<std::path::PathBuf> = None;
    let mut params: Vec<(String, f64)> = vec![];
    let mut bad: Vec<String> = vec![];
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--out" => out = it.next().map(std::path::PathBuf::from),
            "--param" => match it.next().and_then(|kv| kv.split_once('=')) {
                Some((k, v)) => match v.trim().parse::<f64>() {
                    Ok(x) => params.push((k.trim().to_string(), x)),
                    Err(_) => bad.push(format!("--param {k}={v}: not a number")),
                },
                None => bad.push("--param needs name=value".into()),
            },
            s if design.is_none() && !s.starts_with("--") => design = Some(s.into()),
            s => bad.push(format!("unknown argument '{s}'")),
        }
    }
    let Some(design) = design else {
        eprintln!("usage: kinetuslab --export <design.kinetus> [--param name=value …] [--out <folder>]");
        return 2;
    };
    let out = out.unwrap_or_else(|| design.parent().map(|p| p.to_path_buf()).unwrap_or_default());
    let err_file = out.join(format!("{}.error.txt", design_name(&design)));
    let _ = std::fs::remove_file(&err_file);
    let res = if bad.is_empty() { export_design(&design, &params, &out) } else { Err(bad.join("; ")) };
    match res {
        Ok(x) => {
            for n in &x.notes {
                eprintln!("note: {n}");
            }
            0
        }
        Err(e) => {
            eprintln!("{e}");
            let _ = std::fs::create_dir_all(&out);
            let _ = std::fs::write(&err_file, &e);
            1
        }
    }
}

/// Save a model: written to `<path>.tmp` first, then renamed over the file, so a crash or a full
/// disk never leaves half a file (F321).
pub fn save_file(path: &std::path::Path, name: &str, d: &Diagram) -> std::io::Result<()> {
    let mut tmp = path.as_os_str().to_owned();
    tmp.push(".tmp");
    let tmp = std::path::PathBuf::from(tmp);
    std::fs::write(&tmp, to_json(name, d))?;
    std::fs::rename(&tmp, path).inspect_err(|_| {
        let _ = std::fs::remove_file(&tmp);
    })
}

// =====================================================================================
// Layout
// =====================================================================================

impl Diagram {
    /// Arrange the blocks, in bands from the top: the mechanism left to right from the World frame
    /// (one column per frame connection; a mechanism with no World starts at a Connection Port or
    /// its first block), then the circuits the same way from their sources, then the signal blocks
    /// in layers along the signal flow (sources left, Scopes right; feedback wires run back). Each
    /// column is as wide as its widest block or name; rows keep room for the names, and the blocks
    /// of a layer are ordered by where their wires come from, so fewer wires cross.
    pub fn auto_layout(&mut self) {
        for w in self.wires.iter_mut() {
            w.reset_route();
        }
        let n = self.blocks.len();
        let idx: HashMap<u32, usize> = self.blocks.iter().enumerate().map(|(i, b)| (b.id, i)).collect();
        let kind_of = |w: &Wire| self.port(&w.a).map(|p| p.kind);
        let mut frame_adj = vec![vec![]; n];
        let mut elec_adj = vec![vec![]; n];
        let mut sig: Vec<(usize, usize)> = vec![];
        for w in &self.wires {
            let (Some(&a), Some(&b)) = (idx.get(&w.a.block), idx.get(&w.b.block)) else { continue };
            match kind_of(w) {
                Some(PortKind::Frame) => { frame_adj[a].push(b); frame_adj[b].push(a); }
                Some(PortKind::Elec) => { elec_adj[a].push(b); elec_adj[b].push(a); }
                Some(_) if a != b => sig.push((a, b)),
                _ => {}
            }
        }
        // a band: connected groups over `adj`, each laid out in columns by its distance from a root
        let mut placed = vec![false; n];
        let mut bands: Vec<Vec<Vec<usize>>> = vec![]; // band → columns → blocks
        // a subsystem hung on several parts of the mechanism and with frames only (a rig's look):
        // right of all of them, on top of its column, so its wires do not run back through the drawing
        let hung: Vec<usize> = (0..n).filter(|&i| {
            let near: std::collections::HashSet<usize> = frame_adj[i].iter().copied().collect();
            near.len() > 1 && matches!(self.blocks[i].kind, BKind::Subsystem { .. })
                && self.blocks[i].kind.ports().iter().all(|p| p.kind == PortKind::Frame)
                // the rest of the mechanism does not hang on it
                && {
                    let start = frame_adj[i][0];
                    let mut seen = std::collections::HashSet::from([i, start]);
                    let mut todo = vec![start];
                    while let Some(k) = todo.pop() {
                        for &j in &frame_adj[k] {
                            if seen.insert(j) {
                                todo.push(j);
                            }
                        }
                    }
                    near.iter().all(|j| seen.contains(j))
                }
        }).collect();
        let band_of = |adj: &Vec<Vec<usize>>, root_first: &dyn Fn(usize) -> u8, placed: &mut Vec<bool>| {
            let mut roots: Vec<usize> = (0..n).filter(|&i| !placed[i] && !adj[i].is_empty()).collect();
            roots.sort_by_key(|&i| (root_first(i), i));
            let mut out = vec![];
            for r in roots {
                if placed[r] {
                    continue;
                }
                let mut cols: Vec<Vec<usize>> = vec![vec![r]];
                placed[r] = true;
                let mut q = VecDeque::from([(r, 0usize)]);
                while let Some((i, c)) = q.pop_front() {
                    for &j in &adj[i] {
                        if !placed[j] {
                            placed[j] = true;
                            if cols.len() <= c + 1 {
                                cols.push(vec![]);
                            }
                            cols[c + 1].push(j);
                            q.push_back((j, c + 1));
                        }
                    }
                }
                out.push(cols);
            }
            out
        };
        let kinds: Vec<&BKind> = self.blocks.iter().map(|b| &b.kind).collect();
        let mech_root = |i: usize| match kinds[i] { BKind::World => 0, BKind::ConnPort { .. } => 1, _ => 2 };
        for &i in &hung {
            placed[i] = true;
        }
        for g in band_of(&frame_adj, &mech_root, &mut placed) {
            bands.push(g);
        }
        for &i in &hung {
            let at = |j: &usize| bands.iter().enumerate().find_map(|(g, cols)| cols.iter().position(|c| c.contains(j)).map(|c| (g, c)));
            let Some((g, c)) = frame_adj[i].iter().filter_map(at).max_by_key(|&(_, c)| c) else {
                placed[i] = false;
                continue;
            };
            if bands[g].len() <= c + 1 {
                bands[g].push(vec![]);
            }
            bands[g][c + 1].insert(0, i);
        }
        let elec_root = |i: usize| match kinds[i] {
            BKind::VoltageSource { .. } | BKind::CurrentSource { .. } => 0,
            BKind::ConnPort { .. } => 1,
            BKind::ElecRef => 3,
            _ => 2,
        };
        for g in band_of(&elec_adj, &elec_root, &mut placed) {
            bands.push(g);
        }
        // the signal blocks: layers by the longest path from a source, with the feedback wires
        // (those closing a loop, found depth first) left out
        let rest: Vec<usize> = (0..n).filter(|&i| !placed[i]).collect();
        let mut out_adj = vec![vec![]; n];
        for &(a, b) in &sig {
            if !placed[a] && !placed[b] {
                out_adj[a].push(b);
            }
        }
        let mut state = vec![0u8; n]; // 0 new, 1 on the path, 2 done
        let mut back: std::collections::HashSet<(usize, usize)> = Default::default();
        let mut has_in = vec![false; n];
        for &(a, b) in &sig {
            if !placed[a] && !placed[b] {
                has_in[b] = true;
            }
        }
        let starts: Vec<usize> = rest.iter().copied().filter(|&i| !has_in[i]).chain(rest.iter().copied()).collect();
        for s in starts {
            if state[s] != 0 {
                continue;
            }
            let mut stack = vec![(s, 0usize)];
            state[s] = 1;
            while let Some(&mut (i, ref mut k)) = stack.last_mut() {
                if *k < out_adj[i].len() {
                    let j = out_adj[i][*k];
                    *k += 1;
                    match state[j] {
                        0 => { state[j] = 1; stack.push((j, 0)); }
                        1 => { back.insert((i, j)); }
                        _ => {}
                    }
                } else {
                    state[i] = 2;
                    stack.pop();
                }
            }
        }
        let mut layer = vec![0usize; n];
        let mut indeg = vec![0usize; n];
        for &i in &rest {
            for &j in &out_adj[i] {
                if !back.contains(&(i, j)) {
                    indeg[j] += 1;
                }
            }
        }
        let mut q: VecDeque<usize> = rest.iter().copied().filter(|&i| indeg[i] == 0).collect();
        while let Some(i) = q.pop_front() {
            for &j in &out_adj[i] {
                if back.contains(&(i, j)) {
                    continue;
                }
                layer[j] = layer[j].max(layer[i] + 1);
                indeg[j] -= 1;
                if indeg[j] == 0 {
                    q.push_back(j);
                }
            }
        }
        if !rest.is_empty() {
            let nl = rest.iter().map(|&i| layer[i]).max().unwrap_or(0) + 1;
            let mut cols: Vec<Vec<usize>> = vec![vec![]; nl];
            for &i in &rest {
                cols[layer[i]].push(i);
            }
            // order each layer by the mean row of the blocks its wires come from (then go to)
            let preds: Vec<Vec<usize>> = (0..n).map(|j| sig.iter().filter(|&&(a, b)| b == j && a != j && !placed[a]).map(|&(a, _)| a).collect()).collect();
            let succs: Vec<Vec<usize>> = (0..n).map(|i| sig.iter().filter(|&&(a, b)| a == i && b != i && !placed[b]).map(|&(_, b)| b).collect()).collect();
            for sweep in 0..4 {
                let mut row = vec![0.0f32; n];
                for c in &cols {
                    for (r, &i) in c.iter().enumerate() {
                        row[i] = r as f32;
                    }
                }
                let down = sweep % 2 == 0;
                let order: Vec<usize> = if down { (1..nl).collect() } else { (0..nl.saturating_sub(1)).rev().collect() };
                for l in order {
                    let key = |i: usize| {
                        let nb = if down { &preds[i] } else { &succs[i] };
                        if nb.is_empty() { row[i] } else { nb.iter().map(|&j| row[j]).sum::<f32>() / nb.len() as f32 }
                    };
                    let mut c = cols[l].clone();
                    c.sort_by(|&a, &b| key(a).total_cmp(&key(b)).then(row[a].total_cmp(&row[b])));
                    cols[l] = c;
                    for (r, &i) in cols[l].iter().enumerate() {
                        row[i] = r as f32;
                    }
                }
            }
            bands.push(cols);
        }
        // place the bands one under the other
        let label_w = |b: &Block| b.name.chars().count() as f32 * 6.6 + 6.0;
        let label_h = |b: &Block| if matches!(b.kind, BKind::Gain { .. }) { 34.0 } else { 20.0 };
        let snap = |v: f32| (v / 10.0).round() * 10.0;
        // a masked subsystem draws its port names outside, beside its ports (left, right)
        let outside = |b: &Block| -> (f32, f32) {
            if !matches!(&b.kind, BKind::Subsystem { mask: Some(_), .. }) {
                return (0.0, 0.0);
            }
            let w = |right: bool| b.kind.ports().iter().filter(|p| p.right != (right == b.flip))
                .map(|p| p.name.chars().count() as f32 * 5.4 + 9.0).fold(0.0f32, f32::max);
            (w(false), w(true))
        };
        let mut top = 40.0f32;
        for cols in &bands {
            let mut x = 40.0f32;
            let mut bottom = top;
            for c in cols {
                let (ol, or) = c.iter().map(|&i| outside(&self.blocks[i])).fold((0.0f32, 0.0f32), |a, b| (a.0.max(b.0), a.1.max(b.1)));
                x += ol;
                let w = c.iter().map(|&i| self.blocks[i].width().max(label_w(&self.blocks[i]))).fold(0.0f32, f32::max);
                let mut y = top;
                for &i in c {
                    let b = &mut self.blocks[i];
                    let bw = b.width();
                    b.pos = [snap(x + (w - bw) / 2.0), snap(y)];
                    y += b.height() + label_h(b) + 30.0;
                }
                bottom = bottom.max(y);
                x += w + or + 90.0;
            }
            top = bottom + 40.0;
        }
    }
}

// =====================================================================================
// Templates
// =====================================================================================

fn solid(shape: Shape, size: [f64; 3], mass: f64, inertia: Inertia, color: [f32; 3]) -> BKind {
    BKind::Solid { shape, size, mass, inertia, color }
}

const BLUE: [f32; 3] = [0.16, 0.44, 0.84];
const ORANGE: [f32; 3] = [0.92, 0.42, 0.12];
const GREY: [f32; 3] = [0.3, 0.3, 0.33];
const GREEN: [f32; 3] = [0.12, 0.62, 0.45];

fn tr(t: [f64; 3]) -> BKind {
    BKind::Transform { t, axis: Axis::Z, angle: 0.0 }
}

const DARK: [f32; 3] = [0.17, 0.18, 0.2];
const SILVER: [f32; 3] = [0.72, 0.73, 0.76];

const BLACK: [f32; 3] = [0.07, 0.07, 0.08];
const BRASS: [f32; 3] = [0.8, 0.62, 0.28];
const COPPER: [f32; 3] = [0.72, 0.4, 0.2];
const YELLOW: [f32; 3] = [0.95, 0.78, 0.15];
const RED: [f32; 3] = [0.85, 0.15, 0.12];
const WHITE: [f32; 3] = [0.95, 0.95, 0.95];
const NAVY: [f32; 3] = [0.13, 0.22, 0.48];
const GLASS: [f32; 3] = [0.5, 0.62, 0.74];
const PANE: [f32; 3] = [0.82, 0.88, 0.93];
const FRAME: [f32; 3] = [0.2, 0.42, 0.62];
const ASPHALT: [f32; 3] = [0.3, 0.3, 0.32];

/// Rounded to 0.01 mm, so that the numbers read well and survive a file round trip.
fn r5(v: f64) -> f64 {
    (v * 1e5).round() / 1e5
}

/// Hands out canvas positions for the look-only blocks of a rig: rows of six, going up from `pos`.
struct Places {
    pos: [f32; 2],
    k: usize,
}

impl Places {
    fn next(&mut self) -> [f32; 2] {
        let p = [self.pos[0] + 150.0 * (self.k % 6) as f32, self.pos[1] - 90.0 * (self.k / 6) as f32];
        self.k += 1;
        p
    }
}

/// A part fixed in frame `on` at offset `t` (rotated by `angle` degrees about `axis`): a Transform
/// block named `<name>At` and the Solid `name`. Parts that only change the look have mass 0 (look
/// only): even a tiny mass off a joint axis would make the rest state no equilibrium.
#[allow(clippy::too_many_arguments)]
fn part(d: &mut Diagram, at: &mut Places, on: u32, name: &str, t: [f64; 3], axis: Axis, angle: f64, mut body: BKind) -> u32 {
    let t = t.map(r5);
    if let BKind::Solid { size, .. } = &mut body {
        *size = size.map(r5);
    }
    let f = d.add_named(&format!("{name}At"), BKind::Transform { t, axis, angle }, at.next());
    let b = d.add_named(name, body, at.next());
    d.wire(on, "F", f, "B");
    d.wire(f, "F", b, "R");
    b
}

/// The look of a rotary (Furuta) pendulum lab rig, with look-only parts (mass 0: the
/// dynamics stay those of the arm and the pendulum): a round base, three posts carrying a round top
/// plate, the motor hanging under the plate with its shaft up through it, a brass hub on the shaft,
/// the arm running through the hub with a counterweight behind it, and the pivot block at the arm's
/// end whose shaft carries the pendulum (it swings in the plane across the arm). `h` is the height
/// of the arm, `arm` the arm joint, `tip` the frame at the pendulum pivot on the arm's end; `pos`
/// places the new blocks on the canvas.
fn furuta_look(d: &mut Diagram, world: u32, h: f64, arm: u32, tip: u32, pos: [f32; 2]) {
    let at = &mut Places { pos, k: 0 };
    let z = Axis::Z;
    // fixed to the table
    let plate_top = h - 0.0225;
    let plate_bottom = plate_top - 0.015;
    part(d, at, world, "Base", [0.0, 0.0, 0.01], z, 0.0, solid(Shape::Cylinder, [0.17, 0.02, 0.0], 1.0, Inertia::FromShape, DARK));
    part(d, at, world, "TopPlate", [0.0, 0.0, plate_top - 0.0075], z, 0.0, solid(Shape::Cylinder, [0.15, 0.015, 0.0], 1.0, Inertia::FromShape, DARK));
    part(d, at, world, "PlateMark", [0.0, 0.0, plate_top - 0.0075], z, 0.0, solid(Shape::Cylinder, [0.06, 0.017, 0.0], 1.0, Inertia::FromShape, BRASS));
    let post = plate_bottom - 0.02;
    for (i, deg) in [60.0f64, 180.0, 300.0].into_iter().enumerate() {
        let (sn, cs) = deg.to_radians().sin_cos();
        part(d, at, world, &format!("Post{}", i + 1), [0.12 * cs, 0.12 * sn, 0.02 + post / 2.0], z, 0.0,
            solid(Shape::Cylinder, [0.009, post, 0.0], 1.0, Inertia::FromShape, GREY));
    }
    part(d, at, world, "Motor", [0.0, 0.0, plate_bottom - 0.07], z, 0.0, solid(Shape::Cylinder, [0.04, 0.14, 0.0], 1.0, Inertia::FromShape, SILVER));
    // turning with the arm and the pendulum (look only: no mass)
    part(d, at, arm, "Hub", [0.0, 0.0, 0.0], z, 0.0, solid(Shape::Cylinder, [0.03, 0.045, 0.0], 0.0, Inertia::PointMass, BRASS));
    part(d, at, arm, "ArmBack", [-0.055, 0.0, 0.0], z, 0.0, solid(Shape::Box, [0.11, 0.02, 0.02], 0.0, Inertia::PointMass, SILVER));
    part(d, at, arm, "Counterweight", [-0.12, 0.0, 0.0], Axis::Y, 90.0, solid(Shape::Cylinder, [0.026, 0.05, 0.0], 0.0, Inertia::PointMass, BLACK));
    part(d, at, tip, "PivotBlock", [-0.03, 0.0, 0.0], Axis::Y, 90.0, solid(Shape::Cylinder, [0.02, 0.05, 0.0], 0.0, Inertia::PointMass, BLACK));
}

/// The look of a cart-pole lab rig, with look-only parts (mass 0) in one subsystem *RigLook*: the
/// cart's linear bearings run on two steel shafts, driven by a belt from a motor at the end, over a
/// beam with a scale (black and white, 0.1 m each) on two trestles; the cart carries a top plate, the
/// pole's bearing, its angle sensor at the back and a pointer on the scale; the pole has a clamp and
/// an end cap. The pole swings in front of the cart ([`pole_y`]) and clears the floor when it falls.
/// `cart` and `pole` are the joints, `size` the cart's box, `rail` its height, `rod` the pole's radius
/// and length, `half` half the track's length; `pos` places the block on the canvas.
#[allow(clippy::too_many_arguments)]
fn cart_look(d: &mut Diagram, world: u32, cart: u32, pole: u32, size: [f64; 3], rail: f64, rod: [f64; 2], half: f64, pos: [f32; 2]) {
    let first = d.next_id;
    let at = &mut Places { pos: [pos[0], pos[1]], k: 0 };
    let [sx, sy, sz] = size;
    let (x, y, z) = (Axis::X, Axis::Y, Axis::Z);
    let look = |s: Shape, sz: [f64; 3], c: [f32; 3]| solid(s, sz, 0.0, Inertia::PointMass, c);
    let cyl = |r: f64, l: f64, c: [f32; 3]| look(Shape::Cylinder, [r, l, 0.0], c);
    let bx = |a: f64, b: f64, h: f64, c: [f32; 3]| look(Shape::Box, [a, b, h], c);
    // the track: shafts under the cart, the beam below them, the scale on its front
    let shaft = rail - sz / 2.0 - 0.018;
    let beam = shaft - 0.04;
    let gauge = 0.32 * sy;
    for (n, s) in [("Front", -1.0), ("Back", 1.0)] {
        part(d, at, world, &format!("Shaft{n}"), [0.0, s * gauge, shaft], y, 90.0, cyl(0.009, 2.0 * half, SILVER));
    }
    part(d, at, world, "Beam", [0.0, 0.0, beam], z, 0.0, bx(2.0 * half, 0.9 * sy, 0.03, GREY));
    part(d, at, world, "Belt", [0.0, 0.0, shaft + 0.006], z, 0.0, bx(2.0 * half, 0.012, 0.003, BLACK));
    part(d, at, world, "Scale", [0.0, -0.45 * sy - 0.0015, beam], z, 0.0, bx(2.0 * half, 0.003, 0.024, WHITE));
    let n = (10.0 * half).round() as i32 - 1;
    for (i, k) in (-n..n).filter(|k| k % 2 == 0).enumerate() {
        part(d, at, world, &format!("Mark{}", i + 1), [(k as f64 + 0.5) / 10.0, -0.45 * sy - 0.0035, beam], z, 0.0, bx(0.1, 0.001, 0.024, BLACK));
    }
    // the ends, and the trestles down to a floor the falling pole does not reach
    let (top, floor) = (beam - 0.015, rail - rod[1] - 0.1);
    let (h, spread) = (top - floor, 0.15);
    let tilt = ((spread / h).atan().to_degrees() * 100.0).round() / 100.0;
    for (n, s) in [("Left", -1.0), ("Right", 1.0)] {
        part(d, at, world, &format!("End{n}"), [s * (half + 0.015), 0.0, shaft - 0.013], z, 0.0, bx(0.03, 1.1 * sy, 0.085, BLACK));
        let xl = s * (half - 0.12);
        for (m, t) in [("Front", -1.0), ("Back", 1.0)] {
            part(d, at, world, &format!("Leg{n}{m}"), [xl, t * 0.125, (top + floor) / 2.0], x, t * tilt,
                 look(Shape::Capsule, [0.013, h.hypot(spread) - 0.02, 0.0], BLACK));
        }
        part(d, at, world, &format!("Brace{n}"), [xl, 0.0, floor + 0.3 * h], x, 90.0, cyl(0.009, 0.27, BLACK));
    }
    part(d, at, world, "BeltMotor", [-half - 0.015, 0.55 * sy + 0.05, shaft], x, 90.0, cyl(0.034, 0.1, GREY));
    part(d, at, world, "BeltPulley", [-half - 0.015, -0.55 * sy - 0.01, shaft], x, 90.0, cyl(0.014, 0.03, BRASS));
    // moving with the cart
    part(d, at, cart, "TopPlate", [0.0, 0.0, sz / 2.0 + 0.004], z, 0.0, bx(sx + 0.02, sy + 0.01, 0.008, SILVER));
    for (i, (a, b)) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)].into_iter().enumerate() {
        part(d, at, cart, &format!("Bearing{}", i + 1), [0.3 * a * sx, b * gauge, -sz / 2.0 - 0.016], z, 0.0, bx(0.28 * sx, 0.045, 0.032, BLACK));
    }
    part(d, at, cart, "PoleBearing", [0.0, -sy / 2.0 - 0.012, 0.0], x, 90.0, cyl(0.026, 0.024, BLACK));
    part(d, at, cart, "PoleShaft", [0.0, -sy / 2.0 - 0.035, 0.0], x, 90.0, cyl(0.007, 0.05, SILVER));
    part(d, at, cart, "AngleSensor", [0.0, sy / 2.0 + 0.025, 0.0], x, 90.0, cyl(0.02, 0.05, BLACK));
    part(d, at, cart, "Pointer", [0.0, -sy / 2.0 - 0.004, -sz / 2.0 - 0.012], z, 0.0, bx(0.006, 0.004, 0.045, ORANGE));
    // moving with the pole
    part(d, at, pole, "Clamp", [0.0, pole_y(size), 0.0], x, 90.0, cyl(0.02f64.max(rod[0] + 0.006), 0.034, BRASS));
    part(d, at, pole, "EndCap", [0.0, pole_y(size), rod[1]], z, 0.0, cyl(rod[0] + 0.004, 0.03, BLACK));
    look_block(d, first, pos, &[(world, "Track"), (cart, "Cart"), (pole, "Pole")],
               "What the rig looks like: track, trestles, belt motor, the cart's bearings and top plate, the pole's clamp and cap.");
}

/// Put the look-only parts added since block id `first` into one subsystem *RigLook* at `pos`, its
/// frames named after what they are fixed to.
fn look_block(d: &mut Diagram, first: u32, pos: [f32; 2], frames: &[(u32, &str)], what: &str) {
    let ids: Vec<u32> = d.blocks.iter().map(|b| b.id).filter(|id| *id >= first).collect();
    let sid = d.group(&ids).expect("group the look");
    let mut names: Vec<(String, String)> = vec![];
    for w in d.wires.iter_mut().filter(|w| w.b.block == sid) {
        let n = frames.iter().find(|f| f.0 == w.a.block).expect("a named frame").1.to_string();
        names.push((std::mem::replace(&mut w.b.port, n.clone()), n));
    }
    let b = d.block_mut(sid).unwrap();
    (b.name, b.pos) = ("RigLook".into(), pos);
    if let BKind::Subsystem { inner, mask } = &mut b.kind {
        for (old, new) in names {
            inner.blocks.iter_mut().find(|p| p.name == old).expect("connection port").name = new;
        }
        *mask = Some(Mask { icon: "Rig\n(look only)".into(), params: vec![],
                            description: format!("{what} No part has mass, so the motion does not change; delete the block and only the look goes. \
                                                  Ctrl+U looks under the mask.") });
    }
}

/// A look-only part: mass 0.
fn look(shape: Shape, size: [f64; 3], c: [f32; 3]) -> BKind {
    solid(shape, size, 0.0, Inertia::PointMass, c)
}
fn look_cyl(r: f64, l: f64, c: [f32; 3]) -> BKind {
    look(Shape::Cylinder, [r, l, 0.0], c)
}
fn look_box(x: f64, y: f64, z: f64, c: [f32; 3]) -> BKind {
    look(Shape::Box, [x, y, z], c)
}

/// A spring or damper that is only drawn (stiffness and damping 0), from `ta` in frame `a` to `tb`
/// in frame `b`: the joint already has the spring and the damper. The 3-D view draws a tendon named
/// *Spring…* as a coil and one named *Damper…* as a cylinder with a rod (`mj::draw_springs`).
fn drawn_spring(d: &mut Diagram, at: &mut Places, name: &str, a: u32, ta: [f64; 3], b: u32, tb: [f64; 3]) {
    let fa = d.add_named(&format!("{name}Start"), tr(ta), at.next());
    let fb = d.add_named(&format!("{name}End"), tr(tb), at.next());
    let s = d.add_named(name, BKind::SpringDamper { k: 0.0, c: 0.0, l0: 0.0 }, at.next());
    d.wire(a, "F", fa, "B");
    d.wire(b, "F", fb, "B");
    d.wire(fa, "F", s, "B");
    d.wire(fb, "F", s, "F");
}

/// A stand behind a pendulum or an arm (axis y through `o`): a post on a foot plate at the floor
/// height `floor`, a bearing block at the top, and the shaft; `motor`: a motor behind the bearing.
fn stand_parts(d: &mut Diagram, at: &mut Places, world: u32, o: [f64; 3], y: f64, floor: f64, motor: bool) {
    let (ax, z0) = (Axis::X, Axis::Z);
    let h = o[2] - floor;
    part(d, at, world, "Foot", [o[0], y, floor + 0.0125], z0, 0.0, look_box(0.36, 0.3, 0.025, BLACK));
    part(d, at, world, "Post", [o[0], y, floor + h / 2.0], z0, 0.0, look_cyl(0.02, h - 0.03, SILVER));
    part(d, at, world, "BearingBlock", [o[0], y, o[2]], z0, 0.0, look_box(0.08, 0.06, 0.08, BLACK));
    part(d, at, world, "Shaft", [o[0], y / 2.0, o[2]], ax, 90.0, look_cyl(0.008, y + 0.03, SILVER));
    if motor {
        part(d, at, world, "Motor", [o[0], y + 0.08, o[2]], ax, 90.0, look_cyl(0.034, 0.1, GREY));
        part(d, at, world, "MotorCap", [o[0], y + 0.138, o[2]], ax, 90.0, look_cyl(0.03, 0.016, BLACK));
    }
}

/// The look of a pendulum on a stand (axis y at the origin, `l` long): the post and its foot, a dial
/// with a tick every 30°, the rod with its clamp, and a nut below the bob.
fn pendulum_look(d: &mut Diagram, world: u32, hinge: u32, l: f64, motor: bool, pos: [f32; 2]) {
    let first = d.next_id;
    let at = &mut Places { pos, k: 0 };
    let (x, y) = (Axis::X, Axis::Y);
    stand_parts(d, at, world, [0.0; 3], 0.12, -l - 0.2, motor);
    part(d, at, world, "Dial", [0.0, 0.075, 0.0], x, 90.0, look_cyl(0.15, 0.006, WHITE));
    for i in 0..12 {
        let a = i as f64 * 30.0;
        let (s, c) = a.to_radians().sin_cos();
        part(d, at, world, &format!("Tick{}", i + 1), [0.128 * s, 0.071, 0.128 * c], y, a, look_box(0.004, 0.002, if i % 3 == 0 { 0.028 } else { 0.016 }, BLACK));
    }
    if !motor {
        part(d, at, hinge, "RodBar", [0.0, 0.0, -l / 2.0], x, 0.0, look_cyl(0.008, l, SILVER));
    }
    part(d, at, hinge, "Clamp", [0.0, -0.004, 0.0], x, 90.0, look_cyl(0.026, 0.13, BRASS));
    part(d, at, hinge, "Collar", [0.0, 0.0, 0.053 - l], x, 0.0, look_cyl(0.014, 0.022, BLACK));
    part(d, at, hinge, "Nut", [0.0, 0.0, -l - 0.056], x, 0.0, look_cyl(0.012, 0.016, BLACK));
    look_block(d, first, pos, &[(world, "Stand"), (hinge, "Pendulum")],
               "What the pendulum looks like: the stand with a dial (a tick every 30°), the rod, its clamp and the nut under the bob.");
}

/// The look of a mass-spring-damper bench (the mass is a 0.2 m cube at the origin that slides along
/// x): a wall, a base plate with two shafts and a scale (black and white, 0.1 m each), the bearings
/// under the mass, a coil spring and a damper. The mass can go [`MSD_TRAVEL`] to each side.
fn msd_look(d: &mut Diagram, world: u32, slider: u32, pos: [f32; 2]) {
    let first = d.next_id;
    let at = &mut Places { pos, k: 0 };
    let (y, z) = (Axis::Y, Axis::Z);
    let (face, end) = (-0.85, 0.8);
    let mid = (face + end) / 2.0;
    part(d, at, world, "Wall", [face - 0.04, 0.0, 0.02], z, 0.0, look_box(0.08, 0.4, 0.42, GREY));
    part(d, at, world, "WallPlate", [face + 0.003, 0.0, 0.0], z, 0.0, look_box(0.006, 0.17, 0.12, SILVER));
    part(d, at, world, "BasePlate", [mid, 0.0, -0.18], z, 0.0, look_box(end - face + 0.04, 0.4, 0.02, BLACK));
    for (n, s) in [("Front", -1.0), ("Back", 1.0)] {
        part(d, at, world, &format!("Shaft{n}"), [mid, 0.06 * s, -0.13], y, 90.0, look_cyl(0.01, end - face, SILVER));
        part(d, at, slider, &format!("Bearing{n}1"), [-0.06, 0.06 * s, -0.128], z, 0.0, look_box(0.06, 0.045, 0.056, BLACK));
        part(d, at, slider, &format!("Bearing{n}2"), [0.06, 0.06 * s, -0.128], z, 0.0, look_box(0.06, 0.045, 0.056, BLACK));
    }
    part(d, at, world, "RailEnd", [end, 0.0, -0.135], z, 0.0, look_box(0.04, 0.2, 0.07, BLACK));
    part(d, at, world, "Scale", [0.0, -0.202, -0.18], z, 0.0, look_box(1.4, 0.004, 0.02, WHITE));
    for i in 0..7 {
        part(d, at, world, &format!("Mark{}", i + 1), [-0.65 + 0.2 * i as f64, -0.2045, -0.18], z, 0.0, look_box(0.1, 0.001, 0.02, BLACK));
    }
    part(d, at, slider, "Pointer", [0.0, -0.155, -0.14], z, 0.0, look_box(0.006, 0.11, 0.006, ORANGE));
    part(d, at, slider, "EndPlate", [-0.1, 0.0, 0.0], z, 0.0, look_box(0.008, 0.17, 0.12, SILVER));
    drawn_spring(d, at, "SpringCoil", world, [face + 0.006, -0.05, 0.0], slider, [-0.104, -0.05, 0.0]);
    drawn_spring(d, at, "DamperRod", world, [face + 0.006, 0.05, 0.0], slider, [-0.104, 0.05, 0.0]);
    look_block(d, first, pos, &[(world, "Bench"), (slider, "Mass")],
               "What the bench looks like: the wall, the rail with its scale, the bearings, and the spring and the damper as drawn parts (the Slider joint \
                has their stiffness and damping).");
}

/// How far [m] the mass of [`msd_look`] can go to each side: to the end of the rail on the right,
/// and before the spring is squeezed flat on the left.
const MSD_TRAVEL: f64 = 0.6;

/// The look of a two-link arm or a double pendulum (links 0.4 m, axis y at `o`): a stand, round
/// joint housings, and for a robot (`robot`) the motors at the shoulder and the elbow and a gripper.
fn arm_look(d: &mut Diagram, world: u32, j1: u32, j2: u32, o: [f64; 3], floor: f64, robot: bool, pos: [f32; 2]) {
    let first = d.next_id;
    let at = &mut Places { pos, k: 0 };
    let (x, z) = (Axis::X, Axis::Z);
    stand_parts(d, at, world, o, 0.13, floor, robot);
    let r = if robot { 0.042 } else { 0.03 };
    part(d, at, j1, "Hub1", [0.0, 0.0, 0.0], x, 90.0, look_cyl(r, 0.076, BLACK));
    part(d, at, j1, "Hub1Cap", [0.0, -0.041, 0.0], x, 90.0, look_cyl(0.6 * r, 0.008, SILVER));
    part(d, at, j2, "Hub2", [0.0, 0.0, 0.0], x, 90.0, look_cyl(0.85 * r, 0.066, BLACK));
    part(d, at, j2, "Hub2Cap", [0.0, -0.036, 0.0], x, 90.0, look_cyl(0.5 * r, 0.008, SILVER));
    if robot {
        part(d, at, j1, "ElbowMotor", [0.0, 0.055, -0.4], x, 90.0, look_cyl(0.028, 0.05, GREY));
        part(d, at, j2, "Palm", [0.0, 0.0, -0.41], z, 0.0, look_box(0.09, 0.05, 0.02, BLACK));
        part(d, at, j2, "Finger1", [-0.036, 0.0, -0.45], z, 0.0, look_box(0.012, 0.035, 0.06, SILVER));
        part(d, at, j2, "Finger2", [0.036, 0.0, -0.45], z, 0.0, look_box(0.012, 0.035, 0.06, SILVER));
        look_block(d, first, pos, &[(world, "Base"), (j1, "Link1"), (j2, "Link2")],
                   "What the arm looks like: the column, the motors at the shoulder and the elbow, the joint housings and a gripper.");
    } else {
        part(d, at, j2, "Tip", [0.0, 0.0, -0.4], x, 90.0, look_cyl(0.026, 0.05, BRASS));
        look_block(d, first, pos, &[(world, "Stand"), (j1, "Link1"), (j2, "Link2")],
                   "What the double pendulum looks like: the stand, the joint housings and an end piece.");
    }
}

/// The look of a gantry crane: two girders at the trolley's height `h` on four legs, the trolley's
/// wheels, the cable drum, and the hook and the straps of the load (`l` below the trolley).
fn gantry_look(d: &mut Diagram, world: u32, trolley: u32, cable: u32, h: f64, l: f64, pos: [f32; 2]) {
    let first = d.next_id;
    let at = &mut Places { pos, k: 0 };
    let (x, z) = (Axis::X, Axis::Z);
    let paint = [0.93, 0.72, 0.1];
    let (half, gauge, top) = (GANTRY_HALF, 0.12, h - 0.01);
    for (n, s) in [("Front", -1.0), ("Back", 1.0)] {
        part(d, at, world, &format!("Girder{n}"), [0.0, s * gauge, top - 0.04], z, 0.0, look_box(2.0 * half + 0.1, 0.035, 0.08, paint));
        for (m, t) in [("Left", -1.0), ("Right", 1.0)] {
            // a leg from the girder down and out to the floor
            let (rise, out) = (top - 0.08, 0.2);
            let tilt = s * (out / rise).atan().to_degrees();
            part(d, at, world, &format!("Leg{m}{n}"), [t * half, s * (gauge + out / 2.0), rise / 2.0], x, tilt, look_box(0.05, 0.035, rise.hypot(out) - 0.01, paint));
        }
        for (i, wx) in [-0.085, 0.085].into_iter().enumerate() {
            part(d, at, trolley, &format!("Wheel{n}{}", i + 1), [wx, s * gauge, 0.012], x, 90.0, look_cyl(0.022, 0.03, BLACK));
        }
    }
    for (m, t) in [("Left", -1.0), ("Right", 1.0)] {
        part(d, at, world, &format!("Sill{m}"), [t * half, 0.0, 0.02], z, 0.0, look_box(0.07, 0.76, 0.04, BLACK));
        part(d, at, world, &format!("Tie{m}"), [t * half, 0.0, top - 0.04], z, 0.0, look_box(0.05, 2.0 * gauge, 0.06, paint));
    }
    part(d, at, trolley, "Drum", [0.0, 0.0, 0.06], x, 90.0, look_cyl(0.03, 0.12, GREY));
    part(d, at, cable, "Hook", [0.0, 0.0, -l + 0.066], z, 0.0, look_cyl(0.02, 0.03, BLACK));
    for (i, s) in [-0.04, 0.04].into_iter().enumerate() {
        part(d, at, cable, &format!("Strap{}", i + 1), [s, 0.0, -l], z, 0.0, look_box(0.012, 0.144, 0.104, BLACK));
    }
    look_block(d, first, pos, &[(world, "Gantry"), (trolley, "Trolley"), (cable, "Load")],
               "What the crane looks like: the girders and legs, the trolley's wheels and drum, the hook and the load's straps.");
}

/// Half the span of [`gantry_look`]'s legs [m]; the trolley (0.25 m long) can go to within 3 cm of them.
const GANTRY_HALF: f64 = 0.95;

/// The look of a quarter-car test rig: a tyre (radius `rw`) on its rim, the coil spring and the
/// damper beside the wheel, and two guide posts with the car body's bearings.
fn quarter_car_look(d: &mut Diagram, world: u32, wheel: u32, body: u32, rw: f64, pos: [f32; 2]) {
    let first = d.next_id;
    let at = &mut Places { pos, k: 0 };
    let (x, z) = (Axis::X, Axis::Z);
    part(d, at, world, "BasePlate", [0.0, 0.05, -0.012], z, 0.0, look_box(0.8, 0.6, 0.022, DARK));
    for (n, s) in [("Left", -1.0), ("Right", 1.0)] {
        part(d, at, world, &format!("Guide{n}"), [0.2 * s, 0.2, 0.42], z, 0.0, look_cyl(0.014, 0.84, SILVER));
        part(d, at, body, &format!("GuideBearing{n}"), [0.2 * s, 0.185, 0.0], z, 0.0, look_box(0.07, 0.08, 0.1, BLACK));
    }
    part(d, at, world, "GuideTop", [0.0, 0.2, 0.85], z, 0.0, look_box(0.5, 0.06, 0.03, BLACK));
    part(d, at, wheel, "TyreRing", [0.0; 3], x, 90.0, look_cyl(rw, 0.09, BLACK));
    part(d, at, wheel, "Rim", [0.0; 3], x, 90.0, look_cyl(0.62 * rw, 0.094, SILVER));
    part(d, at, wheel, "Axle", [0.0, -0.05, 0.0], x, 90.0, look_cyl(0.014, 0.17, GREY));
    part(d, at, body, "Cabin", [0.0, 0.0, 0.115], z, 0.0, look_box(0.3, 0.27, 0.08, GLASS));
    part(d, at, body, "Roof", [0.0, 0.0, 0.162], z, 0.0, look_box(0.28, 0.27, 0.014, BLUE));
    part(d, at, body, "Chassis", [0.0, 0.0, -0.082], z, 0.0, look_box(0.5, 0.26, 0.014, BLACK));
    drawn_spring(d, at, "SpringCoil", wheel, [0.0, -0.115, 0.0], body, [0.0, -0.115, -0.085]);
    drawn_spring(d, at, "DamperRod", wheel, [0.0, -0.115, 0.0], body, [0.0, -0.115, -0.085]);
    look_block(d, first, pos, &[(world, "Rig"), (wheel, "Wheel"), (body, "Body")],
               "What the test rig looks like: tyre and rim, the guide posts, the cabin, and the spring and the damper as drawn parts (the Suspension joint \
                has their stiffness and damping). The road bump is a force on the wheel, so the road is not drawn.");
}

/// The look of a small DC motor with a flywheel (axis z, the flywheel at height `h`, radius `r`,
/// `t` thick): the motor under a round plate on three posts, a dial ring, the shaft and its hub.
fn servo_look(d: &mut Diagram, world: u32, shaft: u32, h: f64, r: f64, t: f64, pos: [f32; 2]) {
    let first = d.next_id;
    let at = &mut Places { pos, k: 0 };
    let z = Axis::Z;
    let plate = h - t / 2.0 - 0.03;
    part(d, at, world, "Base", [0.0, 0.0, plate - 0.215], z, 0.0, look_cyl(1.4 * r, 0.02, BLACK));
    part(d, at, world, "Plate", [0.0, 0.0, plate], z, 0.0, look_cyl(1.3 * r, 0.012, WHITE));
    part(d, at, world, "Motor", [0.0, 0.0, plate - 0.075], z, 0.0, look_cyl(0.045, 0.138, SILVER));
    part(d, at, world, "MotorCap", [0.0, 0.0, plate - 0.154], z, 0.0, look_cyl(0.038, 0.02, BLACK));
    for i in 0..3 {
        let (s, c) = (90.0 + 120.0 * i as f64).to_radians().sin_cos();
        part(d, at, world, &format!("Post{}", i + 1), [1.1 * r * c, 1.1 * r * s, plate - 0.105], z, 0.0, look_cyl(0.008, 0.2, SILVER));
    }
    for i in 0..12 {
        let a = i as f64 * 30.0;
        let (s, c) = a.to_radians().sin_cos();
        part(d, at, world, &format!("Tick{}", i + 1), [1.18 * r * c, 1.18 * r * s, plate + 0.0065], z, a, look_box(if i % 3 == 0 { 0.02 } else { 0.012 }, 0.004, 0.002, BLACK));
    }
    part(d, at, shaft, "ShaftPin", [0.0, 0.0, -0.01], z, 0.0, look_cyl(0.008, t + 0.06, SILVER));
    part(d, at, shaft, "Hub", [0.0; 3], z, 0.0, look_cyl(0.2 * r, t + 0.012, BRASS));
    for i in 0..4 {
        let (s, c) = (45.0 + 90.0 * i as f64).to_radians().sin_cos();
        part(d, at, shaft, &format!("Bolt{}", i + 1), [0.4 * r * c, 0.4 * r * s, 0.0], z, 0.0, look_cyl(0.05 * r, t + 0.008, BLACK));
    }
    look_block(d, first, pos, &[(world, "Stand"), (shaft, "Shaft")],
               "What the motor looks like: the motor under its plate, the dial with a tick every 30°, the shaft and the hub.");
}

/// Where the pole of a [`cart_look`] rig swings: in front of the cart (y [m] from the cart's middle).
/// The motion in the x–z plane does not depend on it.
fn pole_y(size: [f64; 3]) -> f64 {
    r5(-size[1] / 2.0 - 0.045)
}

/// How far [m] a cart can go to each side on a [`cart_look`] rig: where its top plate (0.01 m wider
/// than the cart on each side) meets the ends of the track.
fn cart_travel(size: [f64; 3], half: f64) -> f64 {
    r5(half - size[0] / 2.0 - 0.01)
}

impl Diagram {
    /// No run ends at a drawn track's end: a frequency measurement lets a slowly drifting cart run on.
    fn endless_tracks(&mut self) {
        for b in &mut self.blocks {
            match &mut b.kind {
                BKind::Prismatic(j) => j.track = 0.0,
                BKind::Subsystem { inner, .. } => inner.endless_tracks(),
                _ => {}
            }
        }
    }

    fn wire(&mut self, a: u32, pa: &str, b: u32, pb: &str) {
        self.connect(PortRef::new(a, pa), PortRef::new(b, pb)).expect("template wire");
    }
}

/// A pendulum (hinge axis +y) under PID angle control: reference step → Sum → PID → torque.
/// Laid out as Simulink draws a loop (WP34): the signals run left to right into the plant, the
/// mechanism hangs off the hinge to the right, the Scope sits above, and the one feedback wire
/// (the angle back to the sum) runs below everything.
pub fn pendulum_pid() -> Diagram {
    let mut d = Diagram { stop_time: 6.0, ..Default::default() };
    let w = d.add(BKind::World, [330.0, 170.0]);
    let base = d.add_named("Base", solid(Shape::Box, [0.2, 0.12, 0.04], 1.0, Inertia::FromShape, GREY), [480.0, 130.0]);
    let j = d.add_named("Hinge", BKind::Revolute(JointSpec { actuated: true, sense_q: true, c: 0.05, ..JointSpec::new(Axis::Y) }), [480.0, 260.0]);
    let rod_t = d.add_named("RodCentre", tr([0.0, 0.0, -0.25]), [640.0, 220.0]);
    let rod = d.add_named("Rod", solid(Shape::Cylinder, [0.01, 0.5, 0.0], 0.1, Inertia::FromShape, GREY), [790.0, 220.0]);
    let bob_t = d.add_named("BobOffset", tr([0.0, 0.0, -0.5]), [640.0, 320.0]);
    let bob = d.add_named("Bob", solid(Shape::Sphere, [0.05, 0.0, 0.0], 1.0, Inertia::FromShape, ORANGE), [790.0, 320.0]);
    let r = d.add_named("Reference", BKind::Step { t0: 0.5, y0: 0.0, y1: 0.8 }, [30.0, 280.0]);
    let s = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [180.0, 280.0]);
    let c = d.add_named("PID", BKind::Pid { kp: 40.0, ki: 30.0, kd: 6.0, n: 100.0, lo: 0.0, hi: 0.0 }, [330.0, 280.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [640.0, 30.0]);
    d.wire(w, "F", base, "R");
    d.wire(w, "F", j, "B");
    d.wire(j, "F", rod_t, "B");
    d.wire(rod_t, "F", rod, "R");
    d.wire(j, "F", bob_t, "B");
    d.wire(bob_t, "F", bob, "R");
    d.wire(r, "y", s, "in1");
    d.wire(j, "q", s, "in2");
    d.wire(s, "y", c, "u");
    d.wire(c, "y", j, "t");
    d.wire(r, "y", sc, "in1");
    d.wire(j, "q", sc, "in2");
    pendulum_look(&mut d, w, j, 0.5, true, [640.0, 420.0]);
    d
}

/// A free pendulum: point mass on a massless rod, released from 30°.
pub fn pendulum() -> Diagram {
    let mut d = Diagram { stop_time: 5.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let j = d.add_named("Hinge", BKind::Revolute(JointSpec { q0: 30.0, sense_q: true, sense_v: true, ..JointSpec::new(Axis::Y) }), [180.0, 60.0]);
    let t = d.add_named("Rod", tr([0.0, 0.0, -0.5]), [340.0, 60.0]);
    let bob = d.add_named("Bob", solid(Shape::Sphere, [0.05, 0.0, 0.0], 1.0, Inertia::PointMass, ORANGE), [490.0, 60.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [490.0, 220.0]);
    d.wire(w, "F", j, "B");
    d.wire(j, "F", t, "B");
    d.wire(t, "F", bob, "R");
    d.wire(j, "q", sc, "in1");
    d.wire(j, "w", sc, "in2");
    pendulum_look(&mut d, w, j, 0.5, false, [340.0, -60.0]);
    d
}

/// Mass-spring-damper on a prismatic joint, pushed by a step force.
pub fn mass_spring_damper() -> Diagram {
    let mut d = Diagram { stop_time: 6.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let j = d.add_named("Slider", BKind::Prismatic(JointSpec { k: 20.0, c: 2.0, actuated: true, sense_q: true, track: MSD_TRAVEL, ..JointSpec::new(Axis::X) }), [180.0, 60.0]);
    let m = d.add_named("Mass", solid(Shape::Box, [0.2, 0.2, 0.2], 1.0, Inertia::FromShape, GREEN), [340.0, 60.0]);
    let f = d.add_named("Force", BKind::Step { t0: 0.5, y0: 0.0, y1: 5.0 }, [30.0, 220.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 1 }, [340.0, 220.0]);
    d.wire(w, "F", j, "B");
    d.wire(j, "F", m, "R");
    d.wire(f, "y", j, "f");
    d.wire(j, "p", sc, "in1");
    msd_look(&mut d, w, j, [340.0, -60.0]);
    d
}

/// Double pendulum released from (60°, 0°).
pub fn double_pendulum() -> Diagram {
    let mut d = Diagram { stop_time: 10.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let j1 = d.add_named("Joint1", BKind::Revolute(JointSpec { q0: 60.0, ..JointSpec::new(Axis::Y) }), [170.0, 60.0]);
    let c1 = d.add_named("Link1Centre", tr([0.0, 0.0, -0.2]), [320.0, 20.0]);
    let l1 = d.add_named("Link1", solid(Shape::Box, [0.04, 0.04, 0.4], 1.0, Inertia::FromShape, BLUE), [470.0, 20.0]);
    let e1 = d.add_named("Link1End", tr([0.0, 0.0, -0.4]), [320.0, 120.0]);
    let j2 = d.add_named("Joint2", BKind::Revolute(JointSpec::new(Axis::Y)), [470.0, 120.0]);
    let c2 = d.add_named("Link2Centre", tr([0.0, 0.0, -0.2]), [620.0, 120.0]);
    let l2 = d.add_named("Link2", solid(Shape::Box, [0.04, 0.04, 0.4], 1.0, Inertia::FromShape, ORANGE), [770.0, 120.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [620.0, 260.0]);
    d.wire(w, "F", j1, "B");
    d.wire(j1, "F", c1, "B");
    d.wire(c1, "F", l1, "R");
    d.wire(j1, "F", e1, "B");
    d.wire(e1, "F", j2, "B");
    d.wire(j2, "F", c2, "B");
    d.wire(c2, "F", l2, "R");
    d.wire(j1, "q", sc, "in1");
    d.wire(j2, "q", sc, "in2");
    arm_look(&mut d, w, j1, j2, [0.0; 3], -1.0, false, [770.0, 220.0]);
    d
}

/// Cart-pole: the pole is balanced upright by a PID on its angle pushing the cart.
pub fn cart_pole_pid() -> Diagram {
    let mut d = Diagram { stop_time: 6.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let size = [0.3, 0.2, 0.1];
    let rail = d.add_named("Rail", BKind::Transform { t: [0.0, 0.0, 0.3], axis: Axis::Z, angle: 0.0 }, [170.0, 60.0]);
    let cj = d.add_named("Cart", BKind::Prismatic(JointSpec { c: 0.1, actuated: true, sense_q: true, track: cart_travel(size, 0.75), ..JointSpec::new(Axis::X) }), [320.0, 60.0]);
    let cb = d.add_named("CartBody", solid(Shape::Box, size, 1.0, Inertia::FromShape, BLUE), [470.0, 0.0]);
    let pj = d.add_named("Pole", BKind::Revolute(JointSpec { q0: 5.0, sense_q: true, ..JointSpec::new(Axis::Y) }), [470.0, 110.0]);
    let pc = d.add_named("PoleCentre", tr([0.0, pole_y(size), 0.3]), [620.0, 60.0]);
    let pr = d.add_named("PoleRod", solid(Shape::Cylinder, [0.015, 0.6, 0.0], 0.2, Inertia::FromShape, ORANGE), [770.0, 60.0]);
    let g = d.add_named("Upright", BKind::Constant { v: 0.0 }, [30.0, 300.0]);
    let s = d.add_named("Error", BKind::Sum { signs: "-+".into() }, [170.0, 300.0]);
    let c = d.add_named("PID", BKind::Pid { kp: 60.0, ki: 20.0, kd: 8.0, n: 100.0, lo: -50.0, hi: 50.0 }, [320.0, 300.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [520.0, 300.0]);
    d.wire(w, "F", rail, "B");
    d.wire(rail, "F", cj, "B");
    d.wire(cj, "F", cb, "R");
    d.wire(cj, "F", pj, "B");
    d.wire(pj, "F", pc, "B");
    d.wire(pc, "F", pr, "R");
    d.wire(g, "y", s, "in1");
    d.wire(pj, "q", s, "in2");
    d.wire(s, "y", c, "u");
    d.wire(c, "y", cj, "f");
    d.wire(pj, "q", sc, "in1");
    d.wire(cj, "p", sc, "in2");
    cart_look(&mut d, w, cj, pj, size, 0.3, [0.015, 0.6], 0.75, [620.0, -60.0]);
    d
}

/// The moments of inertia of a solid box about its centre [kg·m²].
fn box_inertia(m: f64, [a, b, c]: [f64; 3]) -> Inertia {
    Inertia::Custom([m * (b * b + c * c) / 12.0, m * (a * a + c * c) / 12.0, m * (a * a + b * b) / 12.0])
}

/// What both drones carry, look only, on the frame `on`: two carbon plates of radius `r` on pillars
/// round the body, a strap over the battery (its box `bat` at height `zb`), the leads and plug behind
/// it, a camera at the front (+x) and a landing gear whose skids run along x, `skid` = (half the
/// width, height, length).
fn drone_look(d: &mut Diagram, at: &mut Places, on: u32, r: f64, bat: [f64; 3], zb: f64, skid: [f64; 3]) {
    let (x, y, z) = (Axis::X, Axis::Y, Axis::Z);
    let rod = |r: f64, l: f64, c: [f32; 3]| look(Shape::Capsule, [r, l, 0.0], c);
    let gap = zb - bat[2] / 2.0 - 0.003; // the battery lies on the upper plate
    for (n, h) in [("PlateTop", gap + 0.0015), ("PlateBottom", -0.0165)] {
        part(d, at, on, n, [0.0, 0.0, h], z, 0.0, look_cyl(r, 0.003, BLACK));
    }
    let k = 0.62 * r;
    for (i, (a, b)) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)].into_iter().enumerate() {
        part(d, at, on, &format!("Pillar{}", i + 1), [a * 1.2 * k, b * k * 0.95, (gap - 0.015) / 2.0], z, 0.0, look_cyl(0.003, gap + 0.015, BRASS));
    }
    part(d, at, on, "Strap", [0.0, 0.0, zb], z, 0.0, look_box(0.018, bat[1] + 0.003, bat[2] + 0.003, BLACK));
    part(d, at, on, "Label", [0.28 * bat[0], 0.0, zb], z, 0.0, look_box(0.2 * bat[0], bat[1] + 0.001, bat[2] + 0.001, YELLOW));
    for (n, s, c) in [("LeadPlus", 1.0, RED), ("LeadMinus", -1.0, BLACK)] {
        part(d, at, on, n, [-bat[0] / 2.0 - 0.008, s * 0.006, zb - 0.004], y, 60.0, rod(0.0022, 0.02, c));
    }
    part(d, at, on, "Plug", [-bat[0] / 2.0 - 0.018, 0.0, zb - 0.011], z, 0.0, look_box(0.012, 0.018, 0.008, YELLOW));
    part(d, at, on, "Camera", [r + 0.004, 0.0, -0.004], z, 0.0, look_box(0.022, 0.028, 0.024, DARK));
    part(d, at, on, "Lens", [r + 0.018, 0.0, -0.004], y, 90.0, look_cyl(0.009, 0.01, BLACK));
    part(d, at, on, "LensGlass", [r + 0.0235, 0.0, -0.004], y, 90.0, look_cyl(0.0065, 0.002, GLASS));
    // the landing gear: slanted legs, skids, foam on their ends
    let [half, down, long] = skid;
    let (top, foot) = ([0.55 * r, -0.018], [half, -down]);
    let (dy, dz) = (foot[0] - top[0], top[1] - foot[1]);
    let tilt = (dy / dz).atan().to_degrees();
    for (n, s) in [("Left", 1.0), ("Right", -1.0)] {
        for (m, a) in [("Front", 1.0), ("Back", -1.0)] {
            part(d, at, on, &format!("Leg{n}{m}"), [a * 0.27 * long, s * (top[0] + foot[0]) / 2.0, (top[1] + foot[1]) / 2.0], x, s * tilt,
                 rod(0.004, dy.hypot(dz) - 0.006, BLACK));
            part(d, at, on, &format!("Foam{n}{m}"), [a * 0.42 * long, s * half, 0.003 - down], y, 90.0, look_cyl(0.009, 0.14 * long, GREY));
        }
    }
}

/// The motor under a propeller, look only: the mount on the arm, the turning bell with its slots, and
/// the nut on the propeller. `t` is where the arm ends, `low` … `high` the motor above it, `prop` the
/// propeller's height.
fn motor_look(d: &mut Diagram, at: &mut Places, on: u32, n: &str, t: [f64; 3], r: f64, low: f64, high: f64, prop: f64) {
    let up = |h: f64| [t[0], t[1], t[2] + h];
    part(d, at, on, &format!("Mount{n}"), up(low - 0.003), Axis::Z, 0.0, look_cyl(r + 0.005, 0.006, BLACK));
    part(d, at, on, &format!("Coils{n}"), up(low + 0.22 * (high - low)), Axis::Z, 0.0, look_cyl(r + 0.0006, 0.16 * (high - low), COPPER));
    part(d, at, on, &format!("Bell{n}"), up(low + 0.7 * (high - low)), Axis::Z, 0.0, look_cyl(r + 0.0012, 0.5 * (high - low), SILVER));
    part(d, at, on, &format!("Shaft{n}"), up((high + prop) / 2.0 + 0.004), Axis::Z, 0.0, look_cyl(0.003, prop - high + 0.014, SILVER));
    part(d, at, on, &format!("Nut{n}"), up(prop + 0.009), Axis::Z, 0.0, look_cyl(0.0055, 0.008, BRASS));
}

/// A drone in a vertical plane (x, z and pitch), two rotors whose thrust turns with the body
/// (External Force, turns with the body). Cascaded PID: height → total thrust (plus the hover
/// thrust m·g); position x → the pitch angle to lean at → the pitch torque; a mixer shares thrust
/// and torque between the rotors. m = 1 kg, rotors at ±L = ±0.2 m.
pub fn planar_drone() -> Diagram {
    const L: f64 = 0.2;
    let mut d = Diagram { stop_time: 8.0, ..Default::default() };
    // --- the drone: World → start height → x slider → z slider → pitch hinge → body and rotors
    let w = d.add(BKind::World, [30.0, 60.0]);
    let st = d.add_named("Start", tr([0.0, 0.0, 0.5]), [170.0, 60.0]);
    let xj = d.add_named("X", BKind::Prismatic(JointSpec { sense_q: true, ..JointSpec::new(Axis::X) }), [320.0, 60.0]);
    let zj = d.add_named("Z", BKind::Prismatic(JointSpec { sense_q: true, ..JointSpec::new(Axis::Z) }), [470.0, 60.0]);
    let pj = d.add_named("Pitch", BKind::Revolute(JointSpec { sense_q: true, ..JointSpec::new(Axis::Y) }), [620.0, 60.0]);
    let body = d.add_named("Body", solid(Shape::Box, [0.09, 0.06, 0.024], 0.8, box_inertia(0.8, [0.3, 0.08, 0.04]), NAVY), [800.0, 0.0]);
    let rotor = |d: &mut Diagram, n: &str, way: &str, x: f64, y: f32| {
        let arm = d.add_named(&format!("Arm{n}"), tr([x, 0.0, 0.03]), [800.0, y]);
        // the "Propeller" in the name draws it with two blades that turn in a run
        let r = d.add_named(&format!("Propeller{n}_{way}"), solid(Shape::Cylinder, [0.1, 0.006, 0.0], 0.1, Inertia::Custom([9.1e-5, 9.1e-5, 1.8e-4]), ORANGE), [1250.0, y - 40.0]);
        let f = d.add_named(&format!("Thrust{n}"), BKind::Force { dir: Axis::Z, body: true, torque: false }, [1250.0, y + 40.0]);
        d.wire(pj, "F", arm, "B");
        d.wire(arm, "F", r, "R");
        d.wire(arm, "F", f, "F");
        f
    };
    let fa = rotor(&mut d, "A", "ccw", -L, 100.0);
    let fb = rotor(&mut d, "B", "cw", L, 280.0);
    d.wire(w, "F", st, "B");
    d.wire(st, "F", xj, "B");
    d.wire(xj, "F", zj, "B");
    d.wire(zj, "F", pj, "B");
    d.wire(pj, "F", body, "R");
    // --- height loop: total thrust T = m·g + PID(z_ref − z)
    let zr = d.add_named("Height_ref", BKind::Step { t0: 1.0, y0: 0.0, y1: 1.0 }, [30.0, 360.0]);
    unit(&mut d, zr, "m");
    let ez = d.add_named("Height_error", BKind::Sum { signs: "+-".into() }, [180.0, 360.0]);
    let pz = d.add_named("Height_PID", BKind::Pid { kp: 9.0, ki: 1.0, kd: 6.0, n: 50.0, lo: 0.0, hi: 0.0 }, [320.0, 360.0]);
    let hover = d.add_named("Hover_thrust", BKind::Constant { v: 9.81 }, [320.0, 460.0]);
    unit(&mut d, hover, "N");
    let tt = d.add_named("Thrust_total", BKind::Sum { signs: "++".into() }, [470.0, 400.0]);
    // --- position loop → pitch angle to lean at → pitch loop → torque
    let xr = d.add_named("X_ref", BKind::Step { t0: 3.0, y0: 0.0, y1: 1.0 }, [30.0, 580.0]);
    unit(&mut d, xr, "m");
    let ex = d.add_named("X_error", BKind::Sum { signs: "+-".into() }, [180.0, 580.0]);
    let px = d.add_named("Position_PID", BKind::Pid { kp: 0.4, ki: 0.0, kd: 0.35, n: 20.0, lo: -0.35, hi: 0.35 }, [320.0, 580.0]);
    let eth = d.add_named("Pitch_error", BKind::Sum { signs: "+-".into() }, [470.0, 580.0]);
    let pth = d.add_named("Pitch_PID", BKind::Pid { kp: 3.3, ki: 0.0, kd: 0.3, n: 100.0, lo: 0.0, hi: 0.0 }, [620.0, 580.0]);
    // --- mixer: rotor A (at −L) = T/2 + τ/(2L), rotor B (at +L) = T/2 − τ/(2L); a rotor only pushes (0 … 15 N)
    let half = d.add_named("Half", BKind::Gain { k: 0.5 }, [620.0, 400.0]);
    let tf = d.add_named("Torque_to_force", BKind::Gain { k: 1.0 / (2.0 * L) }, [770.0, 580.0]);
    let ma = d.add_named("Mix_A", BKind::Sum { signs: "++".into() }, [920.0, 400.0]);
    let mb = d.add_named("Mix_B", BKind::Sum { signs: "+-".into() }, [920.0, 520.0]);
    let sa = d.add_named("Rotor_limit_A", BKind::Saturation { lo: 0.0, hi: 15.0 }, [1070.0, 400.0]);
    let sb = d.add_named("Rotor_limit_B", BKind::Saturation { lo: 0.0, hi: 15.0 }, [1070.0, 520.0]);
    d.wire(zr, "y", ez, "in1");
    d.wire(zj, "p", ez, "in2");
    d.wire(ez, "y", pz, "u");
    d.wire(pz, "y", tt, "in1");
    d.wire(hover, "y", tt, "in2");
    d.wire(tt, "y", half, "u");
    d.wire(xr, "y", ex, "in1");
    d.wire(xj, "p", ex, "in2");
    d.wire(ex, "y", px, "u");
    d.wire(px, "y", eth, "in1");
    d.wire(pj, "q", eth, "in2");
    d.wire(eth, "y", pth, "u");
    d.wire(pth, "y", tf, "u");
    d.wire(half, "y", ma, "in1");
    d.wire(tf, "y", ma, "in2");
    d.wire(half, "y", mb, "in1");
    d.wire(tf, "y", mb, "in2");
    d.wire(ma, "y", sa, "u");
    d.wire(mb, "y", sb, "u");
    d.wire(sa, "y", fa, "f");
    d.wire(sb, "y", fb, "f");
    // --- what to watch
    let sp = d.add_named("Position", BKind::Scope { n: 4 }, [1250.0, 420.0]);
    d.wire(zr, "y", sp, "in1");
    d.wire(zj, "p", sp, "in2");
    d.wire(xr, "y", sp, "in3");
    d.wire(xj, "p", sp, "in4");
    let sq = d.add_named("Pitch_angle", BKind::Scope { n: 2 }, [1250.0, 560.0]);
    d.wire(px, "y", sq, "in1");
    d.wire(pj, "q", sq, "in2");
    // units on the Scopes (WP56, F358): the position loop asks for an angle, the rotors give a force
    unit(&mut d, px, "rad");
    unit(&mut d, sa, "N");
    unit(&mut d, sb, "N");
    let sr = d.add_named("Rotor_thrust", BKind::Scope { n: 2 }, [1250.0, 680.0]);
    d.wire(sa, "y", sr, "in1");
    d.wire(sb, "y", sr, "in2");
    d.card = card("Fly a drone: it climbs 1 m, then moves 1 m sideways. A drone can only push along its own axis, so to move \
                   sideways it must lean: the position loop asks for a pitch angle, the pitch loop tilts the body.",
                  "The Position_PID's gains and its ±0.35 rad limit (how far it may lean); the Pitch_PID's Kp and Kd; the \
                   Hover_thrust (set it to 0 and the Height_PID's integral has to find m·g itself).",
                  "Position: height and x against their references. Pitch_angle: the angle asked for and the angle reached. \
                   Rotor_thrust: the two rotors, about 4.9 N each in hover, apart while it leans.",
                  "Height: up to 1 m with about 5 % overshoot, within 3 % by t ≈ 3 s. x: to 1 m without overshoot, leaning at \
                   most about 0.37 rad (21°), a little past the 0.35 rad asked for (the pitch loop overshoots). While it \
                   leans the vertical part of the thrust, T·cos θ, is smaller, so the height moves a few cm. Hover: about \
                   4.9 N per rotor (m·g/2).");
    // --- its look: a carbon tube with a motor at each end, plates, battery, camera, landing gear
    let first = d.next_id;
    let at = &mut Places { pos: [800.0, -110.0], k: 0 };
    let bat = [0.085, 0.036, 0.026];
    part(&mut d, at, pj, "Tube", [0.0, 0.0, 0.0], Axis::Y, 90.0, look_cyl(0.009, 2.0 * L + 0.03, DARK));
    part(&mut d, at, pj, "Battery", [0.0, 0.0, 0.032], Axis::Z, 0.0, look_box(bat[0], bat[1], bat[2], BLUE));
    drone_look(&mut d, at, pj, 0.06, bat, 0.032, [0.07, 0.075, 0.18]);
    for (n, y) in [("SkidLeft", 0.07), ("SkidRight", -0.07)] {
        part(&mut d, at, pj, n, [0.0, y, -0.075], Axis::Y, 90.0, look(Shape::Capsule, [0.006, 0.18, 0.0], DARK));
    }
    for (n, s, c) in [("A", -1.0, GREEN), ("B", 1.0, RED)] {
        part(&mut d, at, pj, &format!("Clamp{n}"), [s * L, 0.0, 0.0], Axis::Z, 0.0, look_box(0.034, 0.026, 0.024, BLACK));
        part(&mut d, at, pj, &format!("Can{n}"), [s * L, 0.0, 0.0205], Axis::Z, 0.0, look_cyl(0.014, 0.017, DARK));
        motor_look(&mut d, at, pj, n, [s * L, 0.0, 0.0], 0.014, 0.012, 0.026, 0.03);
        part(&mut d, at, pj, &format!("Spinner{n}"), [s * L, 0.0, 0.03], Axis::Z, 0.0, look(Shape::Sphere, [0.0135, 0.0, 0.0], DARK));
        part(&mut d, at, pj, &format!("Light{n}"), [s * (L + 0.018), 0.0, -0.004], Axis::Z, 0.0, look(Shape::Sphere, [0.005, 0.0, 0.0], c));
    }
    look_block(&mut d, first, [800.0, -110.0], &[(pj, "Drone")],
               "What the drone looks like: carbon tube and plates, motors, battery, camera and landing gear.");
    d
}

/// A quadrotor in 3-D, close to a real 450-size drone: an X frame (arms 0.225 m to the motors at
/// 45°, 135°, 225°, 315°), a 1.03 kg body on a 6-DOF joint, four motors with 0.1 m propellers (red
/// at the front), a battery and two landing skids. Each rotor: the command is limited to 0 … 6.5 N,
/// the motor lags it (1/(0.03 s + 1)), the thrust pushes along the body's z axis and the propeller's
/// drag torque k_m·T (k_m = 0.016 m) turns the body the other way; diagonal pairs spin opposite, so
/// the yaw is steered by speeding one pair up and the other down. The rig is one masked subsystem
/// with a Transform Sensor (Orientation) as its IMU. Cascaded PID on the canvas: height → total
/// thrust (+ hover m·g); x → the pitch to lean at → pitch torque; y → the roll → roll torque; yaw →
/// yaw torque; the X mixer gives each rotor T/4 ± τx/(4a) ± τy/(4a) ± τz/(4k_m), a = 0.225/√2.
pub fn quadrotor() -> Diagram {
    const ARM: f64 = 0.225; // centre to motor [m]
    const KM: f64 = 0.016; // drag torque / thrust [m]
    let a = ARM / 2f64.sqrt();
    let mut d = Diagram { stop_time: 14.0, ..Default::default() };
    // --- the rig
    let w = d.add(BKind::World, [30.0, 60.0]);
    // on the ground: the skids (0.076 m below the centre) just touch the floor
    let st = d.add_named("Start", tr([0.0, 0.0, 0.08]), [170.0, 60.0]);
    let fj = d.add_named("Flight", BKind::Free, [320.0, 60.0]);
    let body = d.add_named("Body", solid(Shape::Box, [0.08, 0.06, 0.026], 0.55, box_inertia(0.55, [0.14, 0.14, 0.05]), NAVY), [700.0, 0.0]);
    let bat_at = d.add_named("Battery_at", tr([0.0, 0.0, 0.045]), [510.0, 80.0]);
    let bat = d.add_named("Battery", solid(Shape::Box, [0.12, 0.05, 0.035], 0.15, Inertia::FromShape, BLUE), [700.0, 80.0]);
    let imu = d.add_named("IMU", BKind::Sensor { rotation: true }, [1080.0, 100.0]);
    d.wire(w, "F", st, "B");
    d.wire(st, "F", fj, "B");
    d.wire(fj, "F", body, "R");
    d.wire(fj, "F", bat_at, "B");
    d.wire(bat_at, "F", bat, "R");
    d.wire(fj, "F", imu, "F");
    let mut mass: f64 = 0.55 + 0.15;
    for (k, y) in [(0, 0.07), (1, -0.07)] {
        let yy = 160.0 + 80.0 * k as f32;
        let at = d.add_named(&format!("Skid_at{}", k + 1), BKind::Transform { t: [0.0, y, -0.07], axis: Axis::Y, angle: 90.0 }, [510.0, yy]);
        let sk = d.add_named(&format!("Skid{}", k + 1), solid(Shape::Capsule, [0.006, 0.22, 0.0], 0.01, Inertia::FromShape, GREY), [700.0, yy]);
        d.wire(fj, "F", at, "B");
        d.wire(at, "F", sk, "R");
        mass += 0.01;
    }
    // rotors: name, heading of the arm [deg], reaction torque sign (the body turns opposite to the propeller)
    let rotors = [("front_left", 45.0, 1.0), ("back_left", 135.0, -1.0), ("back_right", 225.0, 1.0), ("front_right", 315.0, -1.0)];
    let mut cmd = vec![];
    for (k, (n, ang, s)) in rotors.iter().enumerate() {
        let y0 = 360.0 + 250.0 * k as f32;
        let dir = d.add_named(&format!("Heading_{n}"), BKind::Transform { t: [0.0; 3], axis: Axis::Z, angle: *ang }, [320.0, y0]);
        let mid = d.add_named(&format!("Arm_at_{n}"), BKind::Transform { t: [ARM / 2.0, 0.0, 0.0], axis: Axis::Y, angle: 90.0 }, [510.0, y0]);
        let tube = d.add_named(&format!("Arm_{n}"), solid(Shape::Capsule, [0.01, ARM, 0.0], 0.02, Inertia::FromShape, DARK), [700.0, y0]);
        let mount = d.add_named(&format!("Motor_at_{n}"), tr([ARM, 0.0, 0.02]), [510.0, y0 + 80.0]);
        let motor = d.add_named(&format!("Motor_{n}"), solid(Shape::Cylinder, [0.018, 0.03, 0.0], 0.05, Inertia::FromShape, DARK), [700.0, y0 + 80.0]);
        // the "Propeller_cw" in the name draws it with two blades that turn clockwise in a run (the
        // drag torque on the body is then the other way: s = +1)
        let prop_at = d.add_named(&format!("Prop_at_{n}"), tr([0.0, 0.0, 0.02]), [890.0, y0]);
        let col = if n.starts_with("front") { RED } else { SILVER };
        // (a name of more than 24 characters is replaced when the subsystem is opened up)
        let short: String = n.split('_').filter_map(|w| w.chars().next()).collect::<String>().to_uppercase();
        let prop = d.add_named(&format!("Propeller_{}_{short}", if *s > 0.0 { "cw" } else { "ccw" }), solid(Shape::Cylinder, [0.1, 0.004, 0.0], 0.008, Inertia::FromShape, col), [1080.0, y0]);
        let thrust = d.add_named(&format!("Thrust_{n}"), BKind::Force { dir: Axis::Z, body: true, torque: false }, [1080.0, y0 + 80.0]);
        let drag = d.add_named(&format!("Drag_{n}"), BKind::Force { dir: Axis::Z, body: true, torque: true }, [1080.0, y0 + 160.0]);
        let lim = d.add_named(&format!("Limit_{n}"), BKind::Saturation { lo: 0.0, hi: 6.5 }, [320.0, y0 + 160.0]);
        let lag = d.add_named(&format!("Motor_lag_{n}"), BKind::TransferFcn { num: vec![1.0], den: vec![0.03, 1.0] }, [510.0, y0 + 160.0]);
        let km = d.add_named(&format!("Drag_coef_{n}"), BKind::Gain { k: s * KM }, [890.0, y0 + 160.0]);
        d.wire(fj, "F", dir, "B");
        d.wire(dir, "F", mid, "B");
        d.wire(mid, "F", tube, "R");
        d.wire(dir, "F", mount, "B");
        d.wire(mount, "F", motor, "R");
        d.wire(mount, "F", prop_at, "B");
        d.wire(prop_at, "F", prop, "R");
        d.wire(mount, "F", thrust, "F");
        d.wire(mount, "F", drag, "F");
        d.wire(lim, "y", lag, "u");
        d.wire(lag, "y", thrust, "f");
        d.wire(lag, "y", km, "u");
        d.wire(km, "y", drag, "f");
        cmd.push(lim);
        mass += 0.02 + 0.05 + 0.008;
    }
    let hover_n = (mass * 9.81 * 100.0).round() / 100.0;
    // the look of a 450-size kit: plates, motors, speed controllers, battery strap, GPS, camera, legs
    let first = d.next_id;
    let at = &mut Places { pos: [1300.0, 0.0], k: 0 };
    drone_look(&mut d, at, fj, 0.075, [0.12, 0.05, 0.035], 0.045, [0.07, 0.07, 0.22]);
    for (n, ang, _) in &rotors {
        let (sn, cs) = ang.to_radians().sin_cos();
        let (out, c) = (|r: f64, h: f64| [r * cs, r * sn, h], if n.starts_with("front") { RED } else { WHITE });
        motor_look(&mut d, at, fj, &format!("_{n}"), out(ARM, 0.0), 0.018, 0.011, 0.034, 0.04);
        // coloured arm covers show which way is forward
        part(&mut d, at, fj, &format!("Cover_{n}"), out(0.145, 0.0), Axis::Z, *ang, look_box(0.1, 0.024, 0.016, c));
        part(&mut d, at, fj, &format!("Speed_controller_{n}"), out(0.14, -0.0125), Axis::Z, *ang, look_box(0.045, 0.022, 0.009, BLACK));
        part(&mut d, at, fj, &format!("Light_{n}"), out(ARM + 0.01, -0.01), Axis::Z, 0.0,
             look(Shape::Sphere, [0.006, 0.0, 0.0], if n.starts_with("front") { RED } else { GREEN }));
    }
    part(&mut d, at, fj, "GPS_mast", [-0.05, 0.036, 0.055], Axis::Z, 0.0, look_cyl(0.0028, 0.06, BLACK));
    part(&mut d, at, fj, "GPS", [-0.05, 0.036, 0.09], Axis::Z, 0.0, look_cyl(0.022, 0.011, WHITE));
    part(&mut d, at, fj, "GPS_top", [-0.05, 0.036, 0.0965], Axis::Z, 0.0, look_cyl(0.017, 0.002, BLACK));
    for (n, y, a) in [("Left", 0.02, 35.0), ("Right", -0.02, -35.0)] {
        part(&mut d, at, fj, &format!("Antenna{n}"), [-0.07, y * 2.0, 0.03], Axis::X, -a, look(Shape::Capsule, [0.0018, 0.08, 0.0], BLACK));
    }
    look_block(&mut d, first, [700.0, -80.0], &[(fj, "Drone")],
               "What the drone looks like: plates, motors, speed controllers, arm covers (red at the front), GPS, camera, landing gear.");
    // --- height: total thrust T = m·g + PID(z_ref − z), a quarter per rotor
    let zr = d.add_named("Height_ref", BKind::Step { t0: 1.0, y0: 0.08, y1: 1.5 }, [0.0, 0.0]);
    unit(&mut d, zr, "m");
    let ez = d.add_named("Height_error", BKind::Sum { signs: "+-".into() }, [0.0, 0.0]);
    let pz = d.add_named("Height_PID", BKind::Pid { kp: 9.0, ki: 0.3, kd: 6.0, n: 50.0, lo: -8.0, hi: 12.0 }, [0.0, 0.0]);
    let hover = d.add_named("Hover_thrust", BKind::Constant { v: hover_n }, [0.0, 0.0]);
    unit(&mut d, hover, "N");
    let tt = d.add_named("Thrust_total", BKind::Sum { signs: "++".into() }, [0.0, 0.0]);
    let quarter = d.add_named("Quarter", BKind::Gain { k: 0.25 }, [0.0, 0.0]);
    // --- x → pitch to lean at → pitch torque; y → roll → roll torque (ÿ ≈ −g·roll, hence e = y − y_ref)
    let xr = d.add_named("X_ref", BKind::Step { t0: 4.0, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
    unit(&mut d, xr, "m");
    let ex = d.add_named("X_error", BKind::Sum { signs: "+-".into() }, [0.0, 0.0]);
    let px = d.add_named("X_PID", BKind::Pid { kp: 0.4, ki: 0.0, kd: 0.35, n: 20.0, lo: -0.35, hi: 0.35 }, [0.0, 0.0]);
    let ep = d.add_named("Pitch_error", BKind::Sum { signs: "+-".into() }, [0.0, 0.0]);
    let pp = d.add_named("Pitch_PID", BKind::Pid { kp: 1.9, ki: 0.0, kd: 0.26, n: 100.0, lo: 0.0, hi: 0.0 }, [0.0, 0.0]);
    let pf = d.add_named("Pitch_to_force", BKind::Gain { k: 1.0 / (4.0 * a) }, [0.0, 0.0]);
    let yr = d.add_named("Y_ref", BKind::Step { t0: 7.0, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
    unit(&mut d, yr, "m");
    let ey = d.add_named("Y_error", BKind::Sum { signs: "-+".into() }, [0.0, 0.0]);
    let py = d.add_named("Y_PID", BKind::Pid { kp: 0.4, ki: 0.0, kd: 0.35, n: 20.0, lo: -0.35, hi: 0.35 }, [0.0, 0.0]);
    let er = d.add_named("Roll_error", BKind::Sum { signs: "+-".into() }, [0.0, 0.0]);
    let pr = d.add_named("Roll_PID", BKind::Pid { kp: 1.9, ki: 0.0, kd: 0.26, n: 100.0, lo: 0.0, hi: 0.0 }, [0.0, 0.0]);
    let rf = d.add_named("Roll_to_force", BKind::Gain { k: 1.0 / (4.0 * a) }, [0.0, 0.0]);
    // --- yaw → yaw torque (limited: the drag torque is small)
    let psr = d.add_named("Yaw_ref", BKind::Step { t0: 10.0, y0: 0.0, y1: std::f64::consts::FRAC_PI_4 }, [0.0, 0.0]);
    unit(&mut d, psr, "rad");
    let eps = d.add_named("Yaw_error", BKind::Sum { signs: "+-".into() }, [0.0, 0.0]);
    let pps = d.add_named("Yaw_PID", BKind::Pid { kp: 0.25, ki: 0.0, kd: 0.12, n: 20.0, lo: -0.04, hi: 0.04 }, [0.0, 0.0]);
    let yf = d.add_named("Yaw_to_force", BKind::Gain { k: 1.0 / (4.0 * KM) }, [0.0, 0.0]);
    // --- X mixer: inputs T/4, roll, pitch, yaw forces with the rotor's signs
    let mixers: Vec<u32> = ["+ + - +", "+ + + -", "+ - + +", "+ - - -"].iter().zip(&rotors).map(|(sg, (n, _, _))| {
        d.add_named(&format!("Mix_{n}"), BKind::Sum { signs: sg.replace(' ', "") }, [0.0, 0.0])
    }).collect();
    d.wire(zr, "y", ez, "in1");
    d.wire(imu, "z", ez, "in2");
    d.wire(ez, "y", pz, "u");
    d.wire(pz, "y", tt, "in1");
    d.wire(hover, "y", tt, "in2");
    d.wire(tt, "y", quarter, "u");
    d.wire(xr, "y", ex, "in1");
    d.wire(imu, "x", ex, "in2");
    d.wire(ex, "y", px, "u");
    d.wire(px, "y", ep, "in1");
    d.wire(imu, "pitch", ep, "in2");
    d.wire(ep, "y", pp, "u");
    d.wire(pp, "y", pf, "u");
    d.wire(yr, "y", ey, "in1");
    d.wire(imu, "y", ey, "in2");
    d.wire(ey, "y", py, "u");
    d.wire(py, "y", er, "in1");
    d.wire(imu, "roll", er, "in2");
    d.wire(er, "y", pr, "u");
    d.wire(pr, "y", rf, "u");
    d.wire(psr, "y", eps, "in1");
    d.wire(imu, "yaw", eps, "in2");
    d.wire(eps, "y", pps, "u");
    d.wire(pps, "y", yf, "u");
    for (&m, &lim) in mixers.iter().zip(&cmd) {
        d.wire(quarter, "y", m, "in1");
        d.wire(rf, "y", m, "in2");
        d.wire(pf, "y", m, "in3");
        d.wire(yf, "y", m, "in4");
        d.wire(m, "y", lim, "u");
    }
    // --- what to watch
    let sp = d.add_named("Position", BKind::Scope { n: 6 }, [0.0, 0.0]);
    for (i, (b, p)) in [(zr, "y"), (imu, "z"), (xr, "y"), (imu, "x"), (yr, "y"), (imu, "y")].into_iter().enumerate() {
        d.wire(b, p, sp, &format!("in{}", i + 1));
    }
    let sa = d.add_named("Attitude", BKind::Scope { n: 6 }, [0.0, 0.0]);
    for (i, (b, p)) in [(px, "y"), (imu, "pitch"), (py, "y"), (imu, "roll"), (psr, "y"), (imu, "yaw")].into_iter().enumerate() {
        d.wire(b, p, sa, &format!("in{}", i + 1));
    }
    // units on the Scopes (WP56, F358): the position loops ask for an angle, the mixers for a force
    for id in [px, py] {
        unit(&mut d, id, "rad");
    }
    for &m in &mixers {
        unit(&mut d, m, "N");
    }
    let sr = d.add_named("Rotor_commands", BKind::Scope { n: 4 }, [0.0, 0.0]);
    for (i, m) in mixers.iter().enumerate() {
        d.wire(*m, "y", sr, &format!("in{}", i + 1));
    }
    let mut keep: Vec<String> = ["Height_ref", "Height_error", "Height_PID", "Hover_thrust", "Thrust_total", "Quarter", "X_ref",
        "X_error", "X_PID", "Pitch_error", "Pitch_PID", "Pitch_to_force", "Y_ref", "Y_error", "Y_PID", "Roll_error", "Roll_PID",
        "Roll_to_force", "Yaw_ref", "Yaw_error", "Yaw_PID", "Yaw_to_force", "Position", "Attitude", "Rotor_commands"]
        .iter().map(|s| s.to_string()).collect();
    keep.extend(rotors.iter().map(|(n, _, _)| format!("Mix_{n}")));
    let keep: Vec<&str> = keep.iter().map(|s| s.as_str()).collect();
    let ports: Vec<(String, String)> = rotors.iter().map(|(n, _, _)| (format!("Limit_{n}.u"), format!("Thrust_{n}")))
        .chain(["x", "y", "z", "roll", "pitch", "yaw"].iter().map(|p| (format!("IMU.{p}"), p.to_string()))).collect();
    let ports: Vec<(&str, &str)> = ports.iter().map(|(a, b)| (a.as_str(), b.as_str())).collect();
    hardware(&mut d, &keep, "Quadrotor", "Quadrotor\n(MuJoCo)",
             &format!("The quadrotor: an X frame with arms of 0.225 m, {mass:.2} kg on a 6-DOF joint; four motors with 0.1 m \
              propellers (red at the front). Each rotor: command limited to 0 … 6.5 N, motor lag 1/(0.03 s + 1), thrust along \
              the body's z axis (External Force, turns with the body) and the propeller's drag torque 0.016 m × thrust \
              (External Force set to Torque); diagonal pairs spin opposite. The IMU is a Transform Sensor with Orientation."),
             &ports, [1100.0, 120.0]);
    place(&mut d, &[
        ("Height_ref", [30.0, 40.0]), ("Height_error", [180.0, 40.0]), ("Height_PID", [300.0, 40.0]),
        ("Hover_thrust", [300.0, 130.0]), ("Thrust_total", [450.0, 70.0]), ("Quarter", [570.0, 70.0]),
        ("X_ref", [30.0, 250.0]), ("X_error", [180.0, 250.0]), ("X_PID", [300.0, 250.0]), ("Pitch_error", [450.0, 250.0]),
        ("Pitch_PID", [570.0, 250.0]), ("Pitch_to_force", [720.0, 250.0]),
        ("Y_ref", [30.0, 400.0]), ("Y_error", [180.0, 400.0]), ("Y_PID", [300.0, 400.0]), ("Roll_error", [450.0, 400.0]),
        ("Roll_PID", [570.0, 400.0]), ("Roll_to_force", [720.0, 400.0]),
        ("Yaw_ref", [30.0, 550.0]), ("Yaw_error", [180.0, 550.0]), ("Yaw_PID", [300.0, 550.0]), ("Yaw_to_force", [720.0, 550.0]),
        ("Mix_front_left", [920.0, 40.0]), ("Mix_back_left", [920.0, 190.0]), ("Mix_back_right", [920.0, 340.0]),
        ("Mix_front_right", [920.0, 490.0]),
        ("Quadrotor", [1220.0, 160.0]), ("Position", [1520.0, 40.0]), ("Attitude", [1520.0, 280.0]), ("Rotor_commands", [1220.0, 560.0]),
    ]);
    d.card = card("Fly a quadrotor in 3-D: it takes off from the ground to 1.5 m, flies 1 m along x, 1 m along y, then turns 45° on the spot. \
                   It can only push along its own axis, so it leans to move (pitch to go along x, roll to go along y), and it \
                   turns by spinning one diagonal pair of propellers faster than the other.",
                   "The X_PID and Y_PID (how far it may lean: ±0.35 rad), the Pitch_PID and Roll_PID (how fast it tilts), the \
                   Yaw_PID and its torque limit. Under the mask (Ctrl+U): the motor lag 0.03 s and the drag coefficient 0.016 m.",
                   "Position: height, x and y against their references. Attitude: pitch and roll asked for and reached, and the \
                   yaw. Rotor_commands: the four thrusts; while it turns, one diagonal pair rises and the other falls. \
                   Contacts are off in KinetusLab models: the floor is only drawn, so the drone sinks about 4 cm before the motors spin up.",
                   "Height: from the ground (0.08 m) to 1.5 m with about 2 % overshoot. x reaches 1 m by about 7 s and y by about 10 s, \
                   without overshoot, leaning at most about 0.39 rad (22°). Yaw stays 0 until 10 s (the opposite propellers' \
                   drag torques cancel), then turns to 45° without overshoot; meanwhile the diagonal pairs split about 3.2 N \
                   and 1.9 N. Hovering, the four thrusts add up to m·g ≈ 10.1 N.");
    d
}

/// Furuta pendulum: a motor-driven arm about +z, a free pendulum hanging from its tip.
pub fn furuta() -> Diagram {
    let mut d = Diagram { stop_time: 6.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let up = d.add_named("Column", tr([0.0, 0.0, 0.5]), [170.0, 60.0]);
    let arm = d.add_named("ArmJoint", BKind::Revolute(JointSpec { c: 0.01, actuated: true, sense_q: true, ..JointSpec::new(Axis::Z) }), [320.0, 60.0]);
    let ac = d.add_named("ArmCentre", tr([0.15, 0.0, 0.0]), [470.0, 0.0]);
    let ab = d.add_named("Arm", solid(Shape::Box, [0.3, 0.03, 0.03], 0.2, Inertia::FromShape, SILVER), [620.0, 0.0]);
    let tip = d.add_named("ArmTip", tr([0.3, 0.0, 0.0]), [470.0, 120.0]);
    let pj = d.add_named("PendJoint", BKind::Revolute(JointSpec { c: 0.0005, sense_q: true, ..JointSpec::new(Axis::X) }), [620.0, 120.0]);
    let pt = d.add_named("PendEnd", tr([0.0, 0.0, -0.3]), [770.0, 120.0]);
    let bob = d.add_named("Bob", solid(Shape::Sphere, [0.03, 0.0, 0.0], 0.1, Inertia::PointMass, BLACK), [920.0, 120.0]);
    let rc = d.add_named("RodCentre", tr([0.0, 0.0, -0.15]), [770.0, 200.0]);
    let rod = d.add_named("Rod", solid(Shape::Cylinder, [0.007, 0.3, 0.0], 0.0, Inertia::PointMass, BLUE), [920.0, 200.0]);
    let u = d.add_named("Torque", BKind::Sine { amp: 0.05, freq: 1.0, phase: 0.0, bias: 0.0 }, [170.0, 280.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [470.0, 280.0]);
    d.wire(w, "F", up, "B");
    d.wire(up, "F", arm, "B");
    d.wire(arm, "F", ac, "B");
    d.wire(ac, "F", ab, "R");
    d.wire(arm, "F", tip, "B");
    d.wire(tip, "F", pj, "B");
    d.wire(pj, "F", pt, "B");
    d.wire(pt, "F", bob, "R");
    d.wire(pj, "F", rc, "B");
    d.wire(rc, "F", rod, "R");
    furuta_look(&mut d, w, 0.5, arm, tip, [170.0, -110.0]);
    d.wire(u, "y", arm, "t");
    d.wire(arm, "q", sc, "in1");
    d.wire(pj, "q", sc, "in2");
    d
}

/// Two-link robot arm in a vertical plane: each joint follows its own reference with a PID
/// (the integral terms take up the gravity load).
pub fn robot_arm_pid() -> Diagram {
    let mut d = Diagram { stop_time: 8.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let col = d.add_named("Shoulder", tr([0.0, 0.0, 1.0]), [170.0, 60.0]);
    let j1 = d.add_named("Joint1", BKind::Revolute(JointSpec { c: 0.1, actuated: true, ..JointSpec::new(Axis::Y) }), [320.0, 60.0]);
    let c1 = d.add_named("Link1Centre", tr([0.0, 0.0, -0.2]), [470.0, 0.0]);
    let l1 = d.add_named("Link1", solid(Shape::Box, [0.05, 0.05, 0.4], 1.0, Inertia::FromShape, BLUE), [620.0, 0.0]);
    let e1 = d.add_named("Elbow", tr([0.0, 0.0, -0.4]), [470.0, 110.0]);
    let j2 = d.add_named("Joint2", BKind::Revolute(JointSpec { c: 0.05, actuated: true, ..JointSpec::new(Axis::Y) }), [620.0, 110.0]);
    let c2 = d.add_named("Link2Centre", tr([0.0, 0.0, -0.2]), [770.0, 110.0]);
    let l2 = d.add_named("Link2", solid(Shape::Box, [0.04, 0.04, 0.4], 0.5, Inertia::FromShape, ORANGE), [920.0, 110.0]);
    let r1 = d.add_named("Ref1", BKind::Step { t0: 0.5, y0: 0.0, y1: 1.0 }, [30.0, 300.0]);
    let s1 = d.add_named("Error1", BKind::Sum { signs: "+-".into() }, [170.0, 300.0]);
    let p1 = d.add_named("PID1", BKind::Pid { kp: 40.0, ki: 40.0, kd: 6.0, n: 100.0, lo: -40.0, hi: 40.0 }, [320.0, 300.0]);
    let r2 = d.add_named("Ref2", BKind::Step { t0: 2.0, y0: 0.0, y1: -0.8 }, [30.0, 420.0]);
    let s2 = d.add_named("Error2", BKind::Sum { signs: "+-".into() }, [170.0, 420.0]);
    let p2 = d.add_named("PID2", BKind::Pid { kp: 15.0, ki: 15.0, kd: 1.5, n: 100.0, lo: -20.0, hi: 20.0 }, [320.0, 420.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 4 }, [520.0, 340.0]);
    d.wire(w, "F", col, "B");
    d.wire(col, "F", j1, "B");
    d.wire(j1, "F", c1, "B");
    d.wire(c1, "F", l1, "R");
    d.wire(j1, "F", e1, "B");
    d.wire(e1, "F", j2, "B");
    d.wire(j2, "F", c2, "B");
    d.wire(c2, "F", l2, "R");
    d.wire(r1, "y", s1, "in1");
    d.wire(j1, "q", s1, "in2");
    d.wire(s1, "y", p1, "u");
    d.wire(p1, "y", j1, "t");
    d.wire(r2, "y", s2, "in1");
    d.wire(j2, "q", s2, "in2");
    d.wire(s2, "y", p2, "u");
    d.wire(p2, "y", j2, "t");
    d.wire(r1, "y", sc, "in1");
    d.wire(j1, "q", sc, "in2");
    d.wire(r2, "y", sc, "in3");
    d.wire(j2, "q", sc, "in4");
    arm_look(&mut d, w, j1, j2, [0.0, 0.0, 1.0], 0.0, true, [920.0, 220.0]);
    d
}

/// Gantry crane: a PID moves the trolley to 0.5 m; the load on its cable swings.
pub fn gantry_crane() -> Diagram {
    let mut d = Diagram { stop_time: 10.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let rail = d.add_named("Rail", tr([0.0, 0.0, 1.2]), [170.0, 60.0]);
    let tj = d.add_named("Trolley", BKind::Prismatic(JointSpec { c: 0.5, actuated: true, track: r5(GANTRY_HALF - 0.125 - 0.055), ..JointSpec::new(Axis::X) }), [320.0, 60.0]);
    let tb = d.add_named("TrolleyBody", solid(Shape::Box, [0.25, 0.18, 0.08], 2.0, Inertia::FromShape, BLUE), [470.0, 0.0]);
    let cj = d.add_named("Cable", BKind::Revolute(JointSpec { c: 0.005, ..JointSpec::new(Axis::Y) }), [470.0, 110.0]);
    let cc = d.add_named("CableCentre", tr([0.0, 0.0, -0.3]), [620.0, 60.0]);
    let cr = d.add_named("CableRod", solid(Shape::Cylinder, [0.006, 0.6, 0.0], 0.02, Inertia::FromShape, GREY), [770.0, 60.0]);
    let le = d.add_named("CableEnd", tr([0.0, 0.0, -0.6]), [620.0, 160.0]);
    let ld = d.add_named("Load", solid(Shape::Box, [0.14, 0.14, 0.1], 1.0, Inertia::PointMass, ORANGE), [770.0, 160.0]);
    let r = d.add_named("Target", BKind::Step { t0: 0.5, y0: 0.0, y1: 0.5 }, [30.0, 320.0]);
    let s = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [170.0, 320.0]);
    let c = d.add_named("PID", BKind::Pid { kp: 20.0, ki: 0.0, kd: 12.0, n: 50.0, lo: -20.0, hi: 20.0 }, [320.0, 320.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [520.0, 320.0]);
    d.wire(w, "F", rail, "B");
    d.wire(rail, "F", tj, "B");
    d.wire(tj, "F", tb, "R");
    d.wire(tj, "F", cj, "B");
    d.wire(cj, "F", cc, "B");
    d.wire(cc, "F", cr, "R");
    d.wire(cj, "F", le, "B");
    d.wire(le, "F", ld, "R");
    d.wire(r, "y", s, "in1");
    d.wire(tj, "p", s, "in2");
    d.wire(s, "y", c, "u");
    d.wire(c, "y", tj, "f");
    d.wire(r, "y", sc, "in1");
    d.wire(tj, "p", sc, "in2");
    d.wire(cj, "q", sc, "in3");
    gantry_look(&mut d, w, tj, cj, 1.2, 0.6, [770.0, -80.0]);
    d
}

/// 6 significant decimals, as model files store numbers.
fn round6(v: f64) -> f64 {
    (v * 1e6).round() / 1e6
}

/// Quarter-car suspension: wheel on the tyre spring, car body on the suspension spring-damper. The
/// road bump z_r enters as the tyre force k_t·z_r (a Gain). Spring rest positions are set so that
/// the static sag is zero: every position is measured from the static equilibrium.
pub fn quarter_car() -> Diagram {
    let (mb, mw, ks, cs, kt) = (2.5, 0.4, 100.0, 6.0, 1000.0);
    let g = 9.81;
    let mut d = Diagram { stop_time: 5.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let axle = d.add_named("Axle", tr([0.0, 0.0, 0.15]), [170.0, 60.0]);
    let wj = d.add_named("Tyre", BKind::Prismatic(JointSpec { k: kt, c: 1.0, q_eq: round6((mb + mw) * g / kt), actuated: true, ..JointSpec::new(Axis::Z) }), [320.0, 60.0]);
    let wb = d.add_named("Wheel", solid(Shape::Sphere, [0.06, 0.0, 0.0], mw, Inertia::FromShape, GREY), [470.0, 0.0]);
    let up = d.add_named("Strut", tr([0.0, 0.0, 0.35]), [470.0, 110.0]);
    let bj = d.add_named("Suspension", BKind::Prismatic(JointSpec { k: ks, c: cs, q_eq: round6(mb * g / ks), ..JointSpec::new(Axis::Z) }), [620.0, 110.0]);
    let bb = d.add_named("CarBody", solid(Shape::Box, [0.5, 0.3, 0.15], mb, Inertia::FromShape, BLUE), [770.0, 110.0]);
    let road = d.add_named("RoadBump", BKind::Step { t0: 0.5, y0: 0.0, y1: 0.05 }, [30.0, 300.0]);
    let kg = d.add_named("TyreStiffness", BKind::Gain { k: kt }, [170.0, 300.0]);
    let zb = d.add_named("BodyHeight", BKind::Sum { signs: "++".into() }, [320.0, 420.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [520.0, 320.0]);
    d.wire(w, "F", axle, "B");
    d.wire(axle, "F", wj, "B");
    d.wire(wj, "F", wb, "R");
    d.wire(wj, "F", up, "B");
    d.wire(up, "F", bj, "B");
    d.wire(bj, "F", bb, "R");
    d.wire(road, "y", kg, "u");
    d.wire(kg, "y", wj, "f");
    d.wire(wj, "p", zb, "in1");
    d.wire(bj, "p", zb, "in2");
    d.wire(road, "y", sc, "in1");
    d.wire(wj, "p", sc, "in2");
    d.wire(zb, "y", sc, "in3");
    quarter_car_look(&mut d, w, wj, bj, 0.15, [770.0, 0.0]);
    d
}

/// Two pendulums coupled by a spring between the bobs: start one at 15° and watch the energy beat
/// back and forth.
pub fn coupled_pendulums() -> Diagram {
    let mut d = Diagram { stop_time: 20.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 120.0]);
    let mut q = vec![];
    let mut ends = vec![];
    for (i, (x, q0, col)) in [(-0.2, 15.0, BLUE), (0.2, 0.0, ORANGE)].into_iter().enumerate() {
        let y = 20.0 + i as f32 * 160.0;
        let k = i + 1;
        let piv = d.add_named(&format!("Pivot{k}"), tr([x, 0.0, 1.0]), [170.0, y]);
        let j = d.add_named(&format!("Pendulum{k}"), BKind::Revolute(JointSpec { q0, c: 0.002, ..JointSpec::new(Axis::Y) }), [320.0, y]);
        let e = d.add_named(&format!("Rod{k}"), tr([0.0, 0.0, -0.6]), [470.0, y]);
        let b = d.add_named(&format!("Bob{k}"), solid(Shape::Sphere, [0.05, 0.0, 0.0], 1.0, Inertia::PointMass, col), [620.0, y]);
        d.wire(w, "F", piv, "B");
        d.wire(piv, "F", j, "B");
        d.wire(j, "F", e, "B");
        d.wire(e, "F", b, "R");
        q.push(j);
        ends.push(e);
    }
    let sp = d.add_named("Coupling", BKind::SpringDamper { k: 2.0, c: 0.0, l0: 0.0 }, [770.0, 100.0]);
    d.wire(ends[0], "F", sp, "B");
    d.wire(ends[1], "F", sp, "F");
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [470.0, 380.0]);
    d.wire(q[0], "q", sc, "in1");
    d.wire(q[1], "q", sc, "in2");
    let (first, pos) = (d.next_id, [620.0, -80.0]);
    let at = &mut Places { pos, k: 0 };
    let (x, y, z) = (Axis::X, Axis::Y, Axis::Z);
    part(&mut d, at, w, "TopBar", [0.0, 0.05, 1.0], y, 90.0, look_cyl(0.014, 1.04, SILVER));
    for (n, s) in [("Left", -1.0), ("Right", 1.0)] {
        part(&mut d, at, w, &format!("Post{n}"), [0.5 * s, 0.05, 0.51], z, 0.0, look_cyl(0.016, 0.98, BLACK));
        part(&mut d, at, w, &format!("Foot{n}"), [0.5 * s, 0.05, 0.0125], z, 0.0, look_box(0.08, 0.4, 0.025, BLACK));
        part(&mut d, at, w, &format!("Pin{n}"), [0.2 * s, 0.015, 1.0], x, 90.0, look_cyl(0.007, 0.07, SILVER));
    }
    for (k, j) in q.iter().enumerate() {
        part(&mut d, at, *j, &format!("RodBar{}", k + 1), [0.0, 0.0, -0.3], z, 0.0, look_cyl(0.007, 0.6, SILVER));
        part(&mut d, at, *j, &format!("Clamp{}", k + 1), [0.0; 3], x, 90.0, look_cyl(0.02, 0.03, BRASS));
        part(&mut d, at, *j, &format!("Collar{}", k + 1), [0.0, 0.0, -0.547], z, 0.0, look_cyl(0.013, 0.02, BLACK));
    }
    look_block(&mut d, first, pos, &[(w, "Stand"), (q[0], "First"), (q[1], "Second")],
               "What the pendulums look like: the stand with its bar, the rods and their clamps.");
    d
}

/// Spherical pendulum (ball joint): two short pushes, along x and then along y, set the bob on an
/// elliptical, precessing path. A Sensor block gives the bob's x, y, z.
pub fn spherical_pendulum() -> Diagram {
    let mut d = Diagram { stop_time: 10.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let piv = d.add_named("Pivot", tr([0.0, 0.0, 1.0]), [170.0, 60.0]);
    let j = d.add_named("Ball", BKind::Spherical { c: 0.001 }, [320.0, 60.0]);
    let rc = d.add_named("RodCentre", tr([0.0, 0.0, -0.25]), [470.0, 0.0]);
    let rod = d.add_named("Rod", solid(Shape::Cylinder, [0.008, 0.5, 0.0], 0.02, Inertia::FromShape, GREY), [620.0, 0.0]);
    let e = d.add_named("RodEnd", tr([0.0, 0.0, -0.5]), [470.0, 110.0]);
    let bob = d.add_named("Bob", solid(Shape::Sphere, [0.05, 0.0, 0.0], 1.0, Inertia::PointMass, ORANGE), [620.0, 110.0]);
    let fx = d.add_named("PushX", BKind::Force { dir: Axis::X, body: false, torque: false }, [770.0, 160.0]);
    let fy = d.add_named("PushY", BKind::Force { dir: Axis::Y, body: false, torque: false }, [770.0, 260.0]);
    let pos = d.add_named("BobPosition", BKind::Sensor { rotation: false }, [770.0, 60.0]);
    let px = d.add_named("PulseX", BKind::Step { t0: 0.25, y0: 4.0, y1: 0.0 }, [30.0, 300.0]);
    let on = d.add_named("PulseYOn", BKind::Step { t0: 0.6, y0: 0.0, y1: 4.0 }, [30.0, 400.0]);
    let off = d.add_named("PulseYOff", BKind::Step { t0: 0.85, y0: 0.0, y1: 4.0 }, [30.0, 500.0]);
    let py = d.add_named("PulseY", BKind::Sum { signs: "+-".into() }, [200.0, 440.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [520.0, 320.0]);
    d.wire(w, "F", piv, "B");
    d.wire(piv, "F", j, "B");
    d.wire(j, "F", rc, "B");
    d.wire(rc, "F", rod, "R");
    d.wire(j, "F", e, "B");
    d.wire(e, "F", bob, "R");
    d.wire(e, "F", fx, "F");
    d.wire(e, "F", fy, "F");
    d.wire(e, "F", pos, "F");
    d.wire(px, "y", fx, "f");
    d.wire(on, "y", py, "in1");
    d.wire(off, "y", py, "in2");
    d.wire(py, "y", fy, "f");
    d.wire(pos, "x", sc, "in1");
    d.wire(pos, "y", sc, "in2");
    let (first, spot) = (d.next_id, [620.0, -100.0]);
    let at = &mut Places { pos: spot, k: 0 };
    let (ax, z) = (Axis::X, Axis::Z);
    part(&mut d, at, w, "Foot", [0.0, 0.4, 0.0125], z, 0.0, look_box(0.4, 0.36, 0.025, BLACK));
    part(&mut d, at, w, "Post", [0.0, 0.5, 0.54], z, 0.0, look_cyl(0.018, 1.04, SILVER));
    part(&mut d, at, w, "PostHead", [0.0, 0.5, 1.05], z, 0.0, look_box(0.06, 0.06, 0.06, BLACK));
    part(&mut d, at, w, "Arm", [0.0, 0.24, 1.05], ax, 90.0, look_cyl(0.012, 0.5, SILVER));
    part(&mut d, at, w, "Socket", [0.0, 0.0, 1.033], z, 0.0, look_cyl(0.024, 0.05, BLACK));
    part(&mut d, at, j, "BallJoint", [0.0; 3], z, 0.0, look(Shape::Sphere, [0.018, 0.0, 0.0], SILVER));
    part(&mut d, at, j, "Collar", [0.0, 0.0, -0.447], z, 0.0, look_cyl(0.014, 0.02, BLACK));
    part(&mut d, at, j, "Nut", [0.0, 0.0, -0.556], z, 0.0, look_cyl(0.012, 0.016, BLACK));
    look_block(&mut d, first, spot, &[(w, "Stand"), (j, "Pendulum")], "What the pendulum looks like: the stand, the ball joint's socket and the bob's fittings.");
    d
}

/// DC motor position servo: PID → voltage limit ±12 V → armature Kt/(L s + R) with back-EMF
/// feedback Ke·ω → torque on a flywheel.
pub fn dc_motor_servo() -> Diagram {
    let (r, l, kt) = (2.0, 0.01, 0.1);
    let mut d = Diagram { stop_time: 4.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let mount = d.add_named("Mount", tr([0.0, 0.0, 0.3]), [170.0, 60.0]);
    let sh = d.add_named("Shaft", BKind::Revolute(JointSpec { c: 0.001, actuated: true, sense_v: true, ..JointSpec::new(Axis::Z) }), [320.0, 60.0]);
    let fw = d.add_named("Flywheel", solid(Shape::Cylinder, [0.1, 0.03, 0.0], 0.5, Inertia::FromShape, BLUE), [470.0, 0.0]);
    let mk = d.add_named("MarkOffset", tr([0.07, 0.0, 0.02]), [470.0, 110.0]);
    let mark = d.add_named("Mark", solid(Shape::Box, [0.06, 0.015, 0.01], 0.001, Inertia::PointMass, ORANGE), [620.0, 110.0]);
    let rf = d.add_named("Angle", BKind::Step { t0: 0.2, y0: 0.0, y1: 1.0 }, [30.0, 300.0]);
    let e = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [170.0, 300.0]);
    let c = d.add_named("PID", BKind::Pid { kp: 5.0, ki: 1.0, kd: 0.5, n: 100.0, lo: 0.0, hi: 0.0 }, [320.0, 300.0]);
    let sat = d.add_named("Voltage", BKind::Saturation { lo: -12.0, hi: 12.0 }, [470.0, 300.0]);
    let v = d.add_named("Armature", BKind::Sum { signs: "+-".into() }, [620.0, 300.0]);
    let tf = d.add_named("Kt_over_LsR", BKind::TransferFcn { num: vec![kt], den: vec![l, r] }, [770.0, 300.0]);
    let ke = d.add_named("BackEMF", BKind::Gain { k: kt }, [620.0, 420.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [920.0, 400.0]);
    d.wire(w, "F", mount, "B");
    d.wire(mount, "F", sh, "B");
    d.wire(sh, "F", fw, "R");
    d.wire(sh, "F", mk, "B");
    d.wire(mk, "F", mark, "R");
    d.wire(rf, "y", e, "in1");
    d.wire(sh, "q", e, "in2");
    d.wire(e, "y", c, "u");
    d.wire(c, "y", sat, "u");
    d.wire(sat, "y", v, "in1");
    d.wire(sh, "w", ke, "u");
    d.wire(ke, "y", v, "in2");
    d.wire(v, "y", tf, "u");
    d.wire(tf, "y", sh, "t");
    d.wire(rf, "y", sc, "in1");
    d.wire(sh, "q", sc, "in2");
    d.wire(sat, "y", sc, "in3");
    servo_look(&mut d, w, sh, 0.3, 0.1, 0.03, [770.0, 60.0]);
    d
}

/// The DC motor servo with its electrical part (armature sum, Kt/(Ls+R), back-EMF gain) grouped into
/// a masked subsystem "Motor", as in Simulink: R, L and Kt are set in its parameter dialog.
pub fn dc_motor_masked() -> Diagram {
    let mut d = dc_motor_servo();
    let ids: Vec<u32> = ["Armature", "Kt_over_LsR", "BackEMF"].iter().filter_map(|n| d.by_name(n).map(|b| b.id)).collect();
    let sid = d.group(&ids).expect("group the motor");
    // its ports are named after what they carry (F243)
    name_ports(&mut d, sid, &[("Armature.in1", "V"), ("BackEMF.u", "w"), ("Kt_over_LsR.y", "t")]);
    let t = |b: &str, f: &str| MaskTarget { block: b.into(), field: f.into() };
    let p = |name: &str, prompt: &str, unit: &str, value: f64, targets: Vec<MaskTarget>| MaskParam {
        name: name.into(), prompt: prompt.into(), unit: unit.into(), value, targets, expr: String::new() };
    let b = d.block_mut(sid).unwrap();
    b.name = "Motor".into();
    if let BKind::Subsystem { mask, inner } = &mut b.kind {
        let m = Mask {
            icon: "DC motor
R = {R} Ω
Kt = {Kt}".into(),
            description: "Armature circuit of a DC motor: i = (V − Kt·ω)/(L s + R), torque = Kt·i. Inputs: voltage V and shaft speed w; output: torque t. Ctrl+U looks under the mask.".into(),
            params: vec![
                p("R", "Armature resistance", "Ω", 2.0, vec![t("Kt_over_LsR", "den[1]")]),
                p("L", "Armature inductance", "H", 0.01, vec![t("Kt_over_LsR", "den[0]")]),
                p("Kt", "Torque constant (= back-EMF constant)", "N·m/A", 0.1, vec![t("Kt_over_LsR", "num[0]"), t("BackEMF", "k")]),
            ],
        };
        m.apply(inner);
        *mask = Some(m);
    }
    d
}

/// The Examples menu: worked models (each runs as it is).
pub fn examples() -> Vec<(&'static str, Diagram)> {
    vec![
        ("Two-link robot arm (2 PIDs)", robot_arm_pid()),
        ("Gantry crane (trolley PID, swinging load)", gantry_crane()),
        ("Quarter-car suspension over a bump", quarter_car()),
        ("Coupled pendulums (spring, beats)", coupled_pendulums()),
        ("Spherical pendulum (ball joint, pushes)", spherical_pendulum()),
        ("DC motor position servo (TF + PID)", dc_motor_servo()),
        ("Pendulum with PID control", pendulum_pid()),
        ("Cart-pole balanced by PID", cart_pole_pid()),
        ("Furuta pendulum", furuta()),
        ("Masked DC motor (subsystem with a mask)", dc_motor_masked()),
        ("Planar drone (2 rotors, cascaded PID)", planar_drone()),
        ("Quadrotor in 3-D (4 rotors, orientation sensor)", quadrotor()),
    ]
}

// =====================================================================================
// Virtual controls laboratory: the rigs and labs of a first controls course (cruise control,
// vehicle model, DC motor position control and its transfer-function analysis, inverted
// pendulum, rotary pendulum, ball and beam, ball and plate), rebuilt as Model Builder models.
// =====================================================================================

/// Put everything but the loop (`keep`) into one masked subsystem `name`, so the canvas shows the
/// loop: the rig, its look-only parts and plant-side signal blocks (motor circuit, traction limit …)
/// become one block. `ports` names its ports after what they carry: (inner end "Block.port", port
/// name). The model and its results do not change (it is flattened before it is built). The
/// diagram is then moved so that it starts at the top left.
fn hardware(d: &mut Diagram, keep: &[&str], name: &str, icon: &str, what: &str, ports: &[(&str, &str)], pos: [f32; 2]) {
    let ids: Vec<u32> = d.blocks.iter().filter(|b| !keep.contains(&b.name.as_str())).map(|b| b.id).collect();
    let sid = d.group(&ids).expect("group the hardware");
    name_ports(d, sid, ports);
    let b = d.block_mut(sid).unwrap();
    b.name = name.into();
    b.pos = pos;
    if let BKind::Subsystem { mask, .. } = &mut b.kind {
        *mask = Some(Mask { icon: icon.into(), description: format!("{what} Ctrl+U looks under the mask."), params: vec![] });
    }
    let x0 = d.blocks.iter().map(|b| b.pos[0]).fold(f32::MAX, f32::min);
    let y0 = d.blocks.iter().map(|b| b.pos[1]).fold(f32::MAX, f32::min);
    for b in d.blocks.iter_mut() {
        b.pos = [b.pos[0] - x0 + 30.0, b.pos[1] - y0 + 40.0];
    }
}

/// The unit of block `id`'s output (it labels the Scopes, F267).
fn unit(d: &mut Diagram, id: u32, u: &str) {
    if let Some(b) = d.block_mut(id) {
        b.unit = u.to_string();
    }
}

/// Put the named top-level blocks at hand-made positions (WP48: Lab 3 and Lab 8 drawn like the
/// template, the forward path in one row).
fn place(d: &mut Diagram, at: &[(&str, [f32; 2])]) {
    for (n, p) in at {
        match d.blocks.iter_mut().find(|b| b.name == *n) {
            Some(b) => b.pos = *p,
            None => panic!("place: no block {n}"),
        }
    }
}

/// Route the wire from `src` ("Block.port") to `dst` in a lane at height `y` (as if the user had
/// dragged it there): a feedback wire below the forward path (WP48).
fn lane(d: &mut Diagram, src: &str, dst: &str, y: f32) {
    let id = |d: &Diagram, s: &str| -> (u32, String) {
        let (b, p) = s.split_once('.').unwrap();
        (d.by_name(b).unwrap_or_else(|| panic!("lane: no block {b}")).id, p.to_string())
    };
    let (a, b) = (id(d, src), id(d, dst));
    let w = d.wires.iter_mut().find(|w| w.a.block == a.0 && w.a.port == a.1 && w.b.block == b.0 && w.b.port == b.1)
        .unwrap_or_else(|| panic!("lane: no wire {src} → {dst}"));
    w.y = Some(y);
}

/// Name subsystem `sid`'s ports after what they carry: `ports` = (inner end "Block.port", port
/// name); the Inport / Outport blocks and the wires outside follow.
fn name_ports(d: &mut Diagram, sid: u32, ports: &[(&str, &str)]) {
    let mut renames: Vec<(String, String)> = vec![];
    if let Some(BKind::Subsystem { inner, .. }) = d.block(sid).map(|b| &b.kind) {
        let nm = |id: u32| inner.block(id).map(|b| b.name.clone()).unwrap_or_default();
        for pb in inner.blocks.iter().filter(|b| matches!(b.kind, BKind::Inport | BKind::Outport)) {
            let keys: Vec<String> = if matches!(pb.kind, BKind::Inport) {
                inner.wires.iter().filter(|w| w.a.block == pb.id).map(|w| format!("{}.{}", nm(w.b.block), w.b.port)).collect()
            } else {
                inner.wires.iter().filter(|w| w.b.block == pb.id).map(|w| format!("{}.{}", nm(w.a.block), w.a.port)).collect()
            };
            if let Some((_, new)) = ports.iter().find(|(k, _)| keys.iter().any(|x| x == k)) {
                renames.push((pb.name.clone(), new.to_string()));
            }
        }
    }
    if let Some(BKind::Subsystem { inner, .. }) = d.block_mut(sid).map(|b| &mut b.kind) {
        for (old, new) in &renames {
            if let Some(pb) = inner.blocks.iter_mut().find(|x| x.name == *old) {
                pb.name = new.clone();
            }
        }
    }
    for w in d.wires.iter_mut() {
        for e in [&mut w.a, &mut w.b] {
            if e.block == sid {
                if let Some((_, new)) = renames.iter().find(|(o, _)| *o == e.port) {
                    e.port = new.clone();
                }
            }
        }
    }
}

/// The lab motor's mask parameters (F209): R, L, Kt, J and b, promoted to the blocks under the
/// "Motor" mask (Coil 1/(L s + R), TorqueConst and BackEMF, the rotor's Izz, the shaft's damping;
/// the rotor's Ixx and Iyy use J in an expression).
/// At these defaults the model is the one the labs were pinned with.
fn motor_mask(d: &mut Diagram) {
    let t = |b: &str, f: &str| MaskTarget { block: b.into(), field: f.into() };
    let p = |name: &str, prompt: &str, unit: &str, value: f64, targets: Vec<MaskTarget>| MaskParam {
        name: name.into(), prompt: prompt.into(), unit: unit.into(), value, targets, expr: String::new() };
    let Some(b) = d.blocks.iter_mut().find(|b| b.name == "Motor") else { return };
    if let BKind::Subsystem { inner, mask: Some(m) } = &mut b.kind {
        m.params = vec![
            p("R", "Armature resistance", "Ω", 1.0, vec![t("Coil", "den[1]")]),
            p("L", "Armature inductance", "H", 0.005, vec![t("Coil", "den[0]")]),
            p("Kt", "Torque constant (= back-EMF constant)", "N·m/A", 0.02, vec![t("TorqueConst", "k"), t("BackEMF", "k")]),
            p("J", "Rotor inertia", "kg·m²", 0.00991, vec![t("Rotor", "inertia.Custom[2]")]),
            p("b", "Viscous friction", "N·m·s/rad", 0.03385, vec![t("Shaft", "c")]),
        ];
        m.description = m.description.replace(" Ctrl+U", " Its parameters R, L, Kt, J and b set the motor under the mask. Ctrl+U");
        // the rotor's other moments follow J as expressions, so any J > 0 is a valid body
        // (MuJoCo needs Ixx + Iyy ≥ Izz); about the shaft only Izz acts
        if let Some(r) = inner.blocks.iter_mut().find(|x| x.name == "Rotor") {
            r.exprs.insert("Ixx".into(), "J".into());
            r.exprs.insert("Iyy".into(), "J".into());
        }
        m.apply(inner);
    }
}

const VEH_M: f64 = 1000.0; // vehicle mass [kg]
const VEH_B: f64 = 150.0; // rolling + drag coefficient [N s/m]
const MPH: f64 = 2.237; // m/s -> mph

/// A 1000 kg car on a straight road (prismatic x, friction b). Returns the joint block (input f,
/// outputs p, v). The body only slides, so its shape does not change the motion; the cabin, glass,
/// lights and wheels are look only (mass 0).
fn vehicle(d: &mut Diagram, w: u32) -> u32 {
    let road = d.add_named("Road", tr([0.0, 0.0, 0.78]), [170.0, 60.0]);
    let car = d.add_named("Car", BKind::Prismatic(JointSpec { c: VEH_B, actuated: true, sense_q: false, sense_v: true, ..JointSpec::new(Axis::X) }), [320.0, 60.0]);
    let body = d.add_named("CarBody", solid(Shape::Box, [4.5, 1.8, 0.55], VEH_M, Inertia::FromShape, NAVY), [470.0, 60.0]);
    d.wire(w, "F", road, "B");
    d.wire(road, "F", car, "B");
    d.wire(car, "F", body, "R");
    let at = &mut Places { pos: [170.0, -60.0], k: 0 };
    let (y, z) = (Axis::Y, Axis::Z);
    let light = |c| solid(Shape::Box, [0.04, 0.32, 0.12], 0.0, Inertia::PointMass, c);
    // the road (2.5 km: the car can drive a long way)
    part(d, at, w, "RoadSurface", [1200.0, 1.6, -0.025], z, 0.0, solid(Shape::Box, [2500.0, 7.0, 0.05], 1.0, Inertia::FromShape, ASPHALT));
    part(d, at, w, "CentreLine", [1200.0, 1.75, 0.002], z, 0.0, solid(Shape::Box, [2500.0, 0.12, 0.004], 1.0, Inertia::FromShape, [0.95, 0.8, 0.2]));
    part(d, at, w, "EdgeLine", [1200.0, -1.5, 0.002], z, 0.0, solid(Shape::Box, [2500.0, 0.12, 0.004], 1.0, Inertia::FromShape, WHITE));
    // the cabin
    part(d, at, car, "SideGlass", [-0.3, 0.0, 0.5], z, 0.0, solid(Shape::Box, [1.7, 1.6, 0.46], 0.0, Inertia::PointMass, GLASS));
    part(d, at, car, "Windshield", [0.78, 0.0, 0.5], y, -50.0, solid(Shape::Box, [0.03, 1.6, 0.72], 0.0, Inertia::PointMass, GLASS));
    part(d, at, car, "RearWindow", [-1.38, 0.0, 0.5], y, 45.0, solid(Shape::Box, [0.03, 1.6, 0.66], 0.0, Inertia::PointMass, GLASS));
    part(d, at, car, "Roof", [-0.3, 0.0, 0.75], z, 0.0, solid(Shape::Box, [1.75, 1.64, 0.05], 0.0, Inertia::PointMass, NAVY));
    part(d, at, car, "FrontBumper", [2.25, 0.0, -0.2], z, 0.0, solid(Shape::Box, [0.12, 1.84, 0.18], 0.0, Inertia::PointMass, DARK));
    part(d, at, car, "RearBumper", [-2.25, 0.0, -0.2], z, 0.0, solid(Shape::Box, [0.12, 1.84, 0.18], 0.0, Inertia::PointMass, DARK));
    for (n, side) in [("Left", 0.62), ("Right", -0.62)] {
        part(d, at, car, &format!("Headlight{n}"), [2.25, side, 0.08], z, 0.0, light([0.98, 0.96, 0.8]));
        part(d, at, car, &format!("Taillight{n}"), [-2.25, side, 0.08], z, 0.0, light([0.85, 0.1, 0.1]));
    }
    // wheels: tyre and hubcap
    for (k, (x, y)) in [(1.35, 0.85), (1.35, -0.85), (-1.35, 0.85), (-1.35, -0.85)].into_iter().enumerate() {
        let t = d.add_named(&format!("WheelPos{}", k + 1), BKind::Transform { t: [x, y, -0.45], axis: Axis::X, angle: 90.0 }, at.next());
        let wh = d.add_named(&format!("Wheel{}", k + 1), solid(Shape::Cylinder, [0.33, 0.22, 0.0], 0.0, Inertia::PointMass, BLACK), at.next());
        let hub = d.add_named(&format!("Hubcap{}", k + 1), solid(Shape::Cylinder, [0.19, 0.24, 0.0], 0.0, Inertia::PointMass, SILVER), at.next());
        d.wire(car, "F", t, "B");
        d.wire(t, "F", wh, "R");
        d.wire(t, "F", hub, "R");
    }
    car
}

/// The car's friction b as a model parameter (Model settings): the Car joint's Damping (under the
/// Car mask) is the expression `b`, so changing b in one place changes the car.
fn car_param(d: &mut Diagram) {
    d.params = vec![MaskParam { name: "b".into(), prompt: "Rolling and drag friction".into(), unit: "N·s/m".into(),
                                value: VEH_B, targets: vec![], expr: String::new() }];
    if let Some(BKind::Subsystem { inner, .. }) = d.blocks.iter_mut().find(|b| b.name == "Car").map(|b| &mut b.kind) {
        if let Some(j) = inner.blocks.iter_mut().find(|b| b.name == "Car") {
            j.exprs.insert("Damping".into(), "b".into());
        }
    }
}

/// The road force: traction limited to [0, 14800] N, plus a hill (a 1500 N grade force from t = 40 s).
fn traction_and_hill(d: &mut Diagram, u: (u32, &str), car: u32, y: f32) {
    let sat = d.add_named("TractionLimit", BKind::Saturation { lo: 0.0, hi: 14800.0 }, [470.0, y]);
    let hill = d.add_named("Hill", BKind::Step { t0: 40.0, y0: 0.0, y1: -1500.0 }, [470.0, y + 110.0]);
    let f = d.add_named("RoadForce", BKind::Sum { signs: "++".into() }, [620.0, y + 40.0]);
    d.wire(u.0, u.1, sat, "u");
    d.wire(sat, "y", f, "in1");
    d.wire(hill, "y", f, "in2");
    d.wire(f, "y", car, "f");
}

/// Lab 1a — cruise control, open loop: the force is the set speed times a gain; nothing measures
/// the speed. Gain 100 overshoots 50 mph (74.6 mph); b/2.237 = 67.05 reaches it exactly — until the
/// hill at t = 40 s slows the car down.
pub fn lab_cruise_open_loop() -> Diagram {
    let mut d = Diagram { stop_time: 60.0, timestep: 0.01, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let car = vehicle(&mut d, w);
    let sp = d.add_named("SetSpeed_mph", BKind::Constant { v: 50.0 }, [30.0, 320.0]);
    unit(&mut d, sp, "mph");
    let k = d.add_named("Controller", BKind::Gain { k: 100.0 }, [250.0, 320.0]);
    traction_and_hill(&mut d, (k, "y"), car, 320.0);
    let mph = d.add_named("Speed_mph", BKind::Gain { k: MPH }, [770.0, 420.0]);
    unit(&mut d, mph, "mph");
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [920.0, 360.0]);
    d.wire(sp, "y", k, "u");
    d.wire(car, "v", mph, "u");
    d.wire(sp, "y", sc, "in1");
    d.wire(mph, "y", sc, "in2");
    hardware(&mut d, &["SetSpeed_mph", "Controller", "Speed_mph", "Scope"], "Car", "Car\n(MuJoCo)", "The car: a 1000 kg body on a straight road with rolling and drag friction b = 150 N·s/m (MuJoCo), the traction limit 0…14800 N and the hill (−1500 N from t = 40 s); its cabin, wheels and road are look only.",
             &[("TractionLimit.u", "Force_cmd"), ("Car.v", "Speed")], [470.0, 300.0]);
    car_param(&mut d);
    d.card = card("Drive at 50 mph with an open-loop controller: the force is the set speed times a gain, nothing measures the speed.",
                  "Controller gain (100). Type b/2.237 into it: 67.05, the gain that should give exactly 50 mph (b = 150 N·s/m, \
                   the car's rolling and drag friction, is a model parameter in Model settings; 1 m/s = 2.237 mph).",
                  "The Scope: set speed and speed [mph]. The hill starts at t = 40 s.",
                  "≈ 74.4 mph instead of 50: the open-loop gain is miscalibrated on purpose. With 67.05 the car reaches 50 mph, \
                   but the hill takes ≈ 21 mph off and nothing corrects it (74.4 → 53.3 mph with gain 100).");
    d
}

/// Lab 1b — cruise control with proportional feedback: force = kp (set speed − speed). Leaves a
/// steady-state error (44.1 mph for kp = 500) but holds the speed far better on the hill.
pub fn lab_cruise_feedback() -> Diagram {
    let mut d = Diagram { stop_time: 60.0, timestep: 0.01, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let car = vehicle(&mut d, w);
    let sp = d.add_named("SetSpeed_mph", BKind::Constant { v: 50.0 }, [30.0, 320.0]);
    unit(&mut d, sp, "mph");
    let e = d.add_named("SpeedError", BKind::Sum { signs: "+-".into() }, [170.0, 320.0]);
    let kp = d.add_named("Kp", BKind::Gain { k: 500.0 }, [320.0, 320.0]);
    traction_and_hill(&mut d, (kp, "y"), car, 320.0);
    let mph = d.add_named("Speed_mph", BKind::Gain { k: MPH }, [770.0, 420.0]);
    unit(&mut d, mph, "mph");
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [920.0, 360.0]);
    d.wire(sp, "y", e, "in1");
    d.wire(mph, "y", e, "in2");
    d.wire(e, "y", kp, "u");
    d.wire(car, "v", mph, "u");
    d.wire(sp, "y", sc, "in1");
    d.wire(mph, "y", sc, "in2");
    hardware(&mut d, &["SetSpeed_mph", "SpeedError", "Kp", "Speed_mph", "Scope"], "Car", "Car\n(MuJoCo)", "The car: a 1000 kg body on a straight road with rolling and drag friction b = 150 N·s/m (MuJoCo), the traction limit 0…14800 N and the hill (−1500 N from t = 40 s); its cabin, wheels and road are look only.",
             &[("TractionLimit.u", "Force_cmd"), ("Car.v", "Speed")], [470.0, 300.0]);
    car_param(&mut d);
    d.card = card("Close the loop: force = Kp·(set speed − speed), and compare with Lab 1a on the hill.",
                  "Kp (500 N per mph). Try 1000 and 250.",
                  "The Scope: set speed and speed [mph]; the drop when the hill starts at t = 40 s.",
                  "44.1 mph (a steady-state error of ≈ 6 mph, v = 50·Kp/(b/2.237 + Kp) with b = 150 N·s/m), and the hill costs only ≈ 2.6 mph \
                   instead of ≈ 21. A larger Kp shrinks both: Kp = 1000 gives ≈ 46.9 mph.");
    d
}

/// Lab 2 — the vehicle as a first-order system: a 5000 N step drives the car and the transfer
/// function G(s) = 1/(m s + b); both speeds land on the same curve (time constant m/b, final 5000/b).
pub fn lab_vehicle_model() -> Diagram {
    let mut d = Diagram { stop_time: 60.0, timestep: 0.01, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let car = vehicle(&mut d, w);
    let u = d.add_named("TractionStep", BKind::Step { t0: 0.0, y0: 0.0, y1: 5000.0 }, [30.0, 320.0]);
    let g = d.add_named("G_vehicle", BKind::TransferFcn { num: vec![1.0], den: vec![VEH_M, VEH_B] }, [320.0, 420.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [620.0, 360.0]);
    d.wire(u, "y", car, "f");
    d.wire(u, "y", g, "u");
    d.wire(car, "v", sc, "in1");
    d.wire(g, "y", sc, "in2");
    hardware(&mut d, &["TractionStep", "G_vehicle", "Scope"], "Car", "Car\n(MuJoCo)", "The car: a 1000 kg body on a straight road with rolling and drag friction b = 150 N·s/m (MuJoCo), the traction limit 0…14800 N and the hill (−1500 N from t = 40 s); its cabin, wheels and road are look only.",
             &[("Car.f", "Force"), ("Car.v", "Speed")], [320.0, 200.0]);
    car_param(&mut d);
    if let Some(g) = d.blocks.iter_mut().find(|b| b.name == "G_vehicle") {
        g.exprs.insert("Denominator coefficient 2".into(), "b".into());
    }
    d.card = card("Check that the car is the first-order system G(s) = 1/(m s + b) with m = 1000 kg, b = 150 N·s/m.",
                  "The step force (5000 N), or m and b in G_vehicle.",
                  "The Scope: MuJoCo's speed and G(s)'s speed [m/s] on top of each other.",
                  "Final speed 5000/b = 33.3 m/s, 63 % of it at t = m/b = 6.67 s; the two curves differ by < 0.01 m/s.");
    d
}

/// DC motor with an inertia and a pointer: voltage V → armature 1/(L s + R) with back-EMF K ω →
/// torque K i → rotor (viscous friction B). The parameters give, in degrees per volt,
/// G(s) = 57.3·K/(s (R J s + R B + K²)) ≈ 115.6 / (s (s + 3.456)) (the fast electrical pole at
/// ≈ 200 rad/s aside; WP49, D9: from the mask values exactly).
/// It looks like the lab motor: the motor on a stand, its shaft through a dial with a pointer.
/// Returns (shaft joint, voltage sum block whose in1 is V, angle-in-degrees gain).
fn dc_motor(d: &mut Diagram, w: u32, x0: f32, y0: f32, tag: &str) -> (u32, u32, u32) {
    let (r, l, k) = (1.0, 0.005, 0.02);
    // the shaft is horizontal, pointing to the front left (toward the viewer)
    let mount = d.add_named(&format!("Mount{tag}"), BKind::Transform { t: [0.0, if tag.is_empty() { 0.0 } else { 0.4 }, 0.3], axis: Axis::Z, angle: -30.0 }, [x0 + 140.0, y0 - 60.0]);
    let axis = d.add_named(&format!("ShaftAxis{tag}"), BKind::Transform { t: [0.0; 3], axis: Axis::X, angle: 90.0 }, [x0 + 140.0, y0 + 40.0]);
    let sh = d.add_named(&format!("Shaft{tag}"), BKind::Revolute(JointSpec { c: 0.03385, actuated: true, sense_v: true, ..JointSpec::new(Axis::Z) }), [x0 + 290.0, y0]);
    let rotor = d.add_named(&format!("Rotor{tag}"), solid(Shape::Cylinder, [0.06, 0.05, 0.0], 0.3, Inertia::Custom([0.005, 0.005, 0.00991]), BRASS), [x0 + 440.0, y0 - 50.0]);
    let pt = d.add_named(&format!("PointerPos{tag}"), tr([0.05, 0.0, 0.075]), [x0 + 440.0, y0 + 50.0]);
    let ptr = d.add_named(&format!("Pointer{tag}"), solid(Shape::Box, [0.11, 0.014, 0.006], 0.0, Inertia::PointMass, WHITE), [x0 + 590.0, y0 + 50.0]);
    d.wire(w, "F", mount, "B");
    d.wire(mount, "F", axis, "B");
    d.wire(axis, "F", sh, "B");
    d.wire(sh, "F", rotor, "R");
    d.wire(sh, "F", pt, "B");
    d.wire(pt, "F", ptr, "R");
    // the look (in the shaft frame: x across, y up, z along the shaft toward the dial)
    let at = &mut Places { pos: [x0 + 140.0, y0 - 160.0], k: 0 };
    let z = Axis::Z;
    let st = |sz: [f64; 3], c| solid(Shape::Box, sz, 1.0, Inertia::FromShape, c);
    part(d, at, axis, &format!("MotorCan{tag}"), [0.0, 0.0, -0.15], z, 0.0, solid(Shape::Cylinder, [0.06, 0.2, 0.0], 1.0, Inertia::FromShape, SILVER));
    part(d, at, axis, &format!("MotorEnd{tag}"), [0.0, 0.0, -0.265], z, 0.0, solid(Shape::Cylinder, [0.055, 0.03, 0.0], 1.0, Inertia::FromShape, BLACK));
    part(d, at, axis, &format!("Dial{tag}"), [0.0, 0.0, 0.06], z, 0.0, st([0.26, 0.26, 0.01], GREY));
    for (i, deg) in [0.0f64, 90.0, 180.0, 270.0].into_iter().enumerate() {
        let (sn, cs) = deg.to_radians().sin_cos();
        part(d, at, axis, &format!("Tick{}{tag}", i + 1), [0.1 * cs, 0.1 * sn, 0.067], z, deg, st([0.03, 0.008, 0.003], WHITE));
    }
    part(d, at, axis, &format!("DialPost{tag}"), [0.0, -0.215, 0.06], z, 0.0, st([0.04, 0.17, 0.01], GREY));
    part(d, at, axis, &format!("MotorStand{tag}"), [0.0, -0.17, -0.15], z, 0.0, st([0.1, 0.24, 0.14], GREY));
    part(d, at, axis, &format!("BasePlate{tag}"), [0.0, -0.29, -0.08], z, 0.0, st([0.36, 0.02, 0.5], DARK));
    part(d, at, sh, &format!("ShaftPin{tag}"), [0.0, 0.0, 0.04], z, 0.0, solid(Shape::Cylinder, [0.008, 0.07, 0.0], 0.0, Inertia::PointMass, SILVER));
    let v = d.add_named(&format!("Armature{tag}"), BKind::Sum { signs: "+-".into() }, [x0 + 440.0, y0 + 170.0]);
    let ia = d.add_named(&format!("Coil{tag}"), BKind::TransferFcn { num: vec![1.0], den: vec![l, r] }, [x0 + 590.0, y0 + 170.0]);
    let kt = d.add_named(&format!("TorqueConst{tag}"), BKind::Gain { k }, [x0 + 740.0, y0 + 170.0]);
    let ke = d.add_named(&format!("BackEMF{tag}"), BKind::Gain { k }, [x0 + 590.0, y0 + 260.0]);
    let deg = d.add_named(&format!("ToDegrees{tag}"), BKind::Gain { k: 57.29578 }, [x0 + 740.0, y0 + 260.0]);
    unit(d, deg, "°");
    d.wire(v, "y", ia, "u");
    d.wire(ia, "y", kt, "u");
    d.wire(kt, "y", sh, "t");
    d.wire(sh, "w", ke, "u");
    d.wire(ke, "y", v, "in2");
    d.wire(sh, "q", deg, "u");
    (sh, v, deg)
}

/// Lab 3 — DC motor position control with a PID built from basic blocks (P gain; integral
/// 1/s; derivative filtered by 100 s / (s + 100)). Starts as kp = 0.5 V/deg, ki = kd = 0: about 52 %
/// overshoot and 2.4 s to settle at 90°; tune kp, ki, kd and read rise time, overshoot, settling.
pub fn lab_motor_position_pid() -> Diagram {
    let mut d = Diagram { stop_time: 5.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let (_, v, deg) = dc_motor(&mut d, w, 0.0, 60.0, "");
    let sp = d.add_named("Setpoint_deg", BKind::Constant { v: 90.0 }, [30.0, 420.0]);
    unit(&mut d, sp, "°");
    let e = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [170.0, 420.0]);
    let kp = d.add_named("Kp", BKind::Gain { k: 0.5 }, [470.0, 380.0]);
    let int = d.add_named("Integral", BKind::Integrator { x0: 0.0 }, [320.0, 470.0]);
    let ki = d.add_named("Ki", BKind::Gain { k: 0.0 }, [470.0, 470.0]);
    let der = d.add_named("Derivative", BKind::TransferFcn { num: vec![100.0, 0.0], den: vec![1.0, 100.0] }, [320.0, 560.0]);
    let kd = d.add_named("Kd", BKind::Gain { k: 0.0 }, [470.0, 560.0]);
    let u = d.add_named("PIDsum", BKind::Sum { signs: "+++".into() }, [620.0, 470.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [920.0, 470.0]);
    d.wire(sp, "y", e, "in1");
    d.wire(deg, "y", e, "in2");
    d.wire(e, "y", kp, "u");
    d.wire(e, "y", int, "u");
    d.wire(int, "y", ki, "u");
    d.wire(e, "y", der, "u");
    d.wire(der, "y", kd, "u");
    d.wire(kp, "y", u, "in1");
    d.wire(ki, "y", u, "in2");
    d.wire(kd, "y", u, "in3");
    d.wire(u, "y", v, "in1");
    d.wire(sp, "y", sc, "in1");
    d.wire(deg, "y", sc, "in2");
    hardware(&mut d, &["Setpoint_deg", "Error", "Kp", "Integral", "Ki", "Derivative", "Kd", "PIDsum", "Scope"], "Motor", "DC motor\n(MuJoCo)",
             "The DC motor: armature 1/(L s + R) with L = 5 mH, R = 1 Ω, torque and back-EMF constant 0.02, rotor inertia 0.00991 kg·m² with friction 0.03385 N·m·s/rad (MuJoCo), the angle in degrees; the stand, dial and pointer are look only.", &[("Armature.in1", "Voltage"), ("ToDegrees.y", "Angle_deg")], [770.0, 380.0]);
    motor_mask(&mut d);
    // WP48 (F259): the forward path in one row, the setpoint reaches the Scope from above, the
    // angle comes back in a lane below the PID's rows
    place(&mut d, &[("Setpoint_deg", [30.0, 200.0]), ("Error", [165.0, 200.0]), ("Kp", [440.0, 110.0]),
                    ("Integral", [300.0, 200.0]), ("Ki", [440.0, 200.0]), ("Derivative", [300.0, 290.0]),
                    ("Kd", [440.0, 290.0]), ("PIDsum", [580.0, 200.0]), ("Motor", [720.0, 215.0]), ("Scope", [900.0, 50.0])]);
    lane(&mut d, "Motor.Angle_deg", "Error.in2", 395.0);
    d.card = card("Turn the motor shaft to 90° with a PID built from blocks (P: Kp; I: Integral then Ki; D: filtered derivative then Kd).",
                  "Kp [V/deg] (0.5), Ki and Kd (0). Try Kd = 0.05.",
                  "The Scope: setpoint and angle [deg]; read rise time, overshoot and settling time.",
                  "Kp = 0.5 alone: ≈ 52 % overshoot (peak ≈ 136°), settles at 90° in ≈ 2.3 s (2 % band). Kd = 0.05 cuts it to ≈ 15 %: \
                   ζ ≈ 0.6 alone would give ≈ 10 %, but the PD's zero at s = −Kp/Kd = −10 raises it to ≈ 14 %, and the \
                   derivative filter and the coil lag add the last ≈ 1 %. Analysis ▸ Response lists these numbers. Ki removes an error under a constant load but adds overshoot.");
    d
}

/// Lab 4a — validate the motor's transfer function: a 1 V step drives the motor and
/// G(s) = 115.6 / (s² + 3.456 s) (from the mask values, the coil lag neglected); the two angles agree.
pub fn lab_motor_transfer_function() -> Diagram {
    let mut d = Diagram { stop_time: 3.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let (_, v, deg) = dc_motor(&mut d, w, 0.0, 60.0, "");
    let st = d.add_named("Voltage", BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, [30.0, 420.0]);
    let g = d.add_named("G_motor", BKind::TransferFcn { num: vec![115.6], den: vec![1.0, 3.456, 0.0] }, [470.0, 520.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [920.0, 470.0]);
    unit(&mut d, g, "°");
    d.wire(st, "y", v, "in1");
    d.wire(st, "y", g, "u");
    d.wire(deg, "y", sc, "in1");
    d.wire(g, "y", sc, "in2");
    hardware(&mut d, &["Voltage", "G_motor", "Scope"], "Motor", "DC motor\n(MuJoCo)", "The DC motor: armature 1/(L s + R) with L = 5 mH, R = 1 Ω, torque and back-EMF constant 0.02, rotor inertia 0.00991 kg·m² with friction 0.03385 N·m·s/rad (MuJoCo), the angle in degrees; the stand, dial and pointer are look only.", &[("Armature.in1", "Voltage"), ("ToDegrees.y", "Angle_deg")], [320.0, 120.0]);
    motor_mask(&mut d);
    d.card = card("Check the motor's transfer function G(s) = 57.3·Kt/(s (R J s + R b + Kt²)) = 115.6/(s² + 3.456 s) [deg/V] \
                   (from the Motor's parameters; the coil lag L/R = 5 ms neglected) against MuJoCo.",
                  "The step voltage (1 V), or the coefficients of G_motor (or the Motor's R, Kt, J, b and G with them).",
                  "The Scope: MuJoCo's angle and G(s)'s angle [deg]. The angle ramps: G has a pole at 0 (an integrator).",
                  "The two curves lie on top of each other. After 3 s: G(s) ≈ 90.7°, MuJoCo ≈ 90.5° (the coil lag G neglects); the slope approaches \
                   115.6/3.456 = 33.5 °/s per volt.");
    d
}

/// Lab 4b — the closed loop as a transfer function: the motor under P control (kp = 0.5) next to
/// C(s) = D G / (1 + D G) = 57.8 / (s² + 3.456 s + 57.8); poles −1.73 ± 7.40 j (stable, ζ ≈ 0.23).
pub fn lab_closed_loop_transfer_function() -> Diagram {
    let mut d = Diagram { stop_time: 5.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let (_, v, deg) = dc_motor(&mut d, w, 0.0, 60.0, "");
    let sp = d.add_named("Setpoint_deg", BKind::Constant { v: 90.0 }, [30.0, 420.0]);
    unit(&mut d, sp, "°");
    let e = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [170.0, 420.0]);
    let kp = d.add_named("Kp", BKind::Gain { k: 0.5 }, [320.0, 420.0]);
    let c = d.add_named("C_closed_loop", BKind::TransferFcn { num: vec![57.8], den: vec![1.0, 3.456, 57.8] }, [320.0, 540.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [920.0, 470.0]);
    d.wire(sp, "y", e, "in1");
    d.wire(deg, "y", e, "in2");
    d.wire(e, "y", kp, "u");
    d.wire(kp, "y", v, "in1");
    d.wire(sp, "y", c, "u");
    d.wire(sp, "y", sc, "in1");
    d.wire(deg, "y", sc, "in2");
    d.wire(c, "y", sc, "in3");
    hardware(&mut d, &["Setpoint_deg", "Error", "Kp", "C_closed_loop", "Scope"], "Motor", "DC motor\n(MuJoCo)", "The DC motor: armature 1/(L s + R) with L = 5 mH, R = 1 Ω, torque and back-EMF constant 0.02, rotor inertia 0.00991 kg·m² with friction 0.03385 N·m·s/rad (MuJoCo), the angle in degrees; the stand, dial and pointer are look only.", &[("Armature.in1", "Voltage"), ("ToDegrees.y", "Angle_deg")], [470.0, 120.0]);
    motor_mask(&mut d);
    d.card = card("Predict the closed loop: with Kp = 0.5, C(s) = Kp·G/(1 + Kp·G) = 57.8/(s² + 3.456 s + 57.8) \
                   (G = 115.6/(s² + 3.456 s) from the Motor's parameters).",
                  "Kp (and the matching C(s): numerator and last denominator coefficient 115.6·Kp).",
                  "The Scope: setpoint, MuJoCo's angle and C(s)'s angle [deg].",
                  "Poles −1.73 ± 7.40j (ζ ≈ 0.23): ≈ 48 % overshoot from C(s) (peak ≈ 133°). C(s) neglects the 5 ms \
                   coil lag: expect ≈ 3° more overshoot in MuJoCo (peak ≈ 136°). Analysis ▸ Linearisation (Whole diagram) \
                   shows why: the motor loop's poles are −1.58 ± 7.43j (less damped) beside C(s)'s, and the coil adds −200.");
    d
}

/// Inverted pendulum on a cart: an inner PID keeps the pole at the lean angle the outer loop asks
/// for, and the outer loop leans the pole to drive the cart to its target (0.3 m at t = 1 s).
pub fn lab_inverted_pendulum() -> Diagram {
    let mut d = Diagram { stop_time: 10.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let size = [0.2, 0.16, 0.07];
    let rail = d.add_named("Rail", tr([0.0, 0.0, 0.3]), [170.0, 60.0]);
    let cj = d.add_named("Cart", BKind::Prismatic(JointSpec { c: 0.5, actuated: true, track: cart_travel(size, 0.6), ..JointSpec::new(Axis::X) }), [320.0, 60.0]);
    let cb = d.add_named("CartBody", solid(Shape::Box, size, 1.0, Inertia::FromShape, BLUE), [470.0, 0.0]);
    let pj = d.add_named("Pole", BKind::Revolute(JointSpec { q0: 3.0, c: 0.001, ..JointSpec::new(Axis::Y) }), [470.0, 110.0]);
    let pc = d.add_named("PoleCentre", tr([0.0, pole_y(size), 0.3]), [620.0, 60.0]);
    let pr = d.add_named("PoleRod", solid(Shape::Cylinder, [0.012, 0.6, 0.0], 0.2, Inertia::FromShape, ORANGE), [770.0, 60.0]);
    let xr = d.add_named("CartTarget", BKind::Step { t0: 1.0, y0: 0.0, y1: 0.3 }, [30.0, 300.0]);
    let ex = d.add_named("PositionError", BKind::Sum { signs: "+-".into() }, [170.0, 300.0]);
    let po = d.add_named("PositionPD", BKind::Pid { kp: 0.05, ki: 0.0, kd: 0.1, n: 5.0, lo: -0.2, hi: 0.2 }, [320.0, 300.0]);
    let ea = d.add_named("LeanError", BKind::Sum { signs: "+-".into() }, [470.0, 380.0]);
    let pi = d.add_named("AnglePID", BKind::Pid { kp: 60.0, ki: 20.0, kd: 8.0, n: 100.0, lo: -50.0, hi: 50.0 }, [620.0, 380.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [920.0, 300.0]);
    d.wire(w, "F", rail, "B");
    d.wire(rail, "F", cj, "B");
    d.wire(cj, "F", cb, "R");
    d.wire(cj, "F", pj, "B");
    d.wire(pj, "F", pc, "B");
    d.wire(pc, "F", pr, "R");
    cart_look(&mut d, w, cj, pj, size, 0.3, [0.012, 0.6], 0.6, [620.0, -60.0]);
    d.wire(xr, "y", ex, "in1");
    d.wire(cj, "p", ex, "in2");
    d.wire(ex, "y", po, "u");
    // force = PID(θ − θ_ref) with θ_ref = PD(x_ref − x): to go +x the pole first leans +x
    d.wire(pj, "q", ea, "in1");
    d.wire(po, "y", ea, "in2");
    d.wire(ea, "y", pi, "u");
    d.wire(pi, "y", cj, "f");
    d.wire(xr, "y", sc, "in1");
    d.wire(cj, "p", sc, "in2");
    d.wire(pj, "q", sc, "in3");
    hardware(&mut d, &["CartTarget", "PositionError", "PositionPD", "LeanError", "AnglePID", "Scope"], "CartPendulum", "Inverted\npendulum\n(MuJoCo)",
             "The cart (1 kg, friction 0.5 N·s/m) on its rails with a 0.6 m, 0.2 kg pole on a hinge (MuJoCo); the track, its trestles, the belt motor and the cart's fittings (the RigLook block) are look only.",
             &[("Cart.f", "Force"), ("Cart.p", "CartPos"), ("Pole.q", "PoleAngle")], [770.0, 260.0]);
    d.card = card("Balance the pole and move the cart 0.3 m: the inner AnglePID holds the pole at the lean the outer PositionPD asks for.",
                  "The PositionPD and AnglePID gains, or the target step.",
                  "The Scope: target, cart position [m] and pole angle [rad]. To move right the pole must first lean right, so the cart starts the wrong way.",
                  "The cart settles at 0.3 m (within 1 cm) and the pole returns to upright (< 0.001 rad) by t = 10 s.");
    d
}

/// Rotary (Furuta) pendulum balanced upright: the arm motor catches the pendulum (inner PD on the
/// pendulum angle) while an outer loop keeps the arm near its start.
pub fn lab_rotary_pendulum() -> Diagram {
    let mut d = Diagram { stop_time: 10.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let up = d.add_named("Column", tr([0.0, 0.0, 0.4]), [170.0, 60.0]);
    let arm = d.add_named("ArmJoint", BKind::Revolute(JointSpec { c: 0.005, actuated: true, ..JointSpec::new(Axis::Z) }), [320.0, 60.0]);
    let ac = d.add_named("ArmCentre", tr([0.1, 0.0, 0.0]), [470.0, 20.0]);
    let ab = d.add_named("Arm", solid(Shape::Box, [0.2, 0.025, 0.025], 0.1, Inertia::FromShape, SILVER), [620.0, 20.0]);
    let tip = d.add_named("ArmTip", tr([0.2, 0.0, 0.0]), [470.0, 120.0]);
    let pj = d.add_named("PendJoint", BKind::Revolute(JointSpec { q0: 4.0, c: 0.0002, ..JointSpec::new(Axis::X) }), [620.0, 120.0]);
    let pc = d.add_named("PendCentre", tr([0.0, 0.0, 0.15]), [770.0, 80.0]);
    let pr = d.add_named("PendRod", solid(Shape::Cylinder, [0.008, 0.3, 0.0], 0.05, Inertia::FromShape, BLUE), [920.0, 80.0]);
    let pe = d.add_named("PendEnd", tr([0.0, 0.0, 0.3]), [770.0, 180.0]);
    let cap = d.add_named("EndCap", solid(Shape::Cylinder, [0.012, 0.03, 0.0], 0.0, Inertia::PointMass, BLACK), [920.0, 180.0]);
    let ref_a = d.add_named("ArmTarget", BKind::Constant { v: 0.0 }, [30.0, 320.0]);
    let ea = d.add_named("ArmError", BKind::Sum { signs: "-+".into() }, [170.0, 320.0]);
    let po = d.add_named("ArmPD", BKind::Pid { kp: 0.02, ki: 0.0, kd: 0.03, n: 20.0, lo: -0.15, hi: 0.15 }, [320.0, 320.0]);
    let ep = d.add_named("LeanError", BKind::Sum { signs: "+-".into() }, [470.0, 400.0]);
    let pi = d.add_named("PendulumPD", BKind::Pid { kp: 1.5, ki: 0.0, kd: 0.12, n: 100.0, lo: -2.0, hi: 2.0 }, [620.0, 400.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [920.0, 320.0]);
    d.wire(w, "F", up, "B");
    d.wire(up, "F", arm, "B");
    furuta_look(&mut d, w, 0.4, arm, tip, [170.0, -170.0]);
    d.wire(arm, "F", ac, "B");
    d.wire(ac, "F", ab, "R");
    d.wire(arm, "F", tip, "B");
    d.wire(tip, "F", pj, "B");
    d.wire(pj, "F", pc, "B");
    d.wire(pc, "F", pr, "R");
    d.wire(pj, "F", pe, "B");
    d.wire(pe, "F", cap, "R");
    // α_ref = PD(φ − φ_ref); torque = PD(α_ref − α)
    d.wire(ref_a, "y", ea, "in1");
    d.wire(arm, "q", ea, "in2");
    d.wire(ea, "y", po, "u");
    d.wire(po, "y", ep, "in1");
    d.wire(pj, "q", ep, "in2");
    d.wire(ep, "y", pi, "u");
    d.wire(pi, "y", arm, "t");
    d.wire(arm, "q", sc, "in1");
    d.wire(pj, "q", sc, "in2");
    hardware(&mut d, &["ArmTarget", "ArmError", "ArmPD", "LeanError", "PendulumPD", "Scope"], "Furuta", "Rotary\npendulum\n(MuJoCo)",
             "The rotary (Furuta) pendulum: a 0.2 m arm turned by the motor and a 0.3 m pendulum on a pivot at its tip (MuJoCo); base, posts, plate and motor are look only.",
             &[("ArmJoint.t", "Torque"), ("ArmJoint.q", "ArmAngle"), ("PendJoint.q", "PendAngle")], [770.0, 260.0]);
    d.card = card("Keep the pendulum upright from 4° with the arm motor (inner PendulumPD) while the outer ArmPD brings the arm back to its start.",
                  "The PendulumPD and ArmPD gains, or the start angle of PendJoint (look under the mask).",
                  "The Scope: arm angle and pendulum angle [rad].",
                  "The pendulum never leans more than 0.5 rad and both angles end at ≈ 0 by t = 10 s (pendulum < 0.02 rad, arm < 0.2 rad).");
    d
}

/// One ball-and-beam axis: a tilting joint (angle loop: PID on the tilt) and a ball sliding along
/// the beam (position loop: PD giving the tilt reference). `sign` is +1 when a positive tilt
/// rolls the ball toward +position. `hold` ≠ 0 adds a constant feed-forward torque (the torque that
/// holds the level beam against gravity) to the PID's output, so the rig starts at rest.
#[allow(clippy::too_many_arguments)]
fn tilt_loops(d: &mut Diagram, tilt: u32, ball: u32, reference: (u32, &str), sign: f64, hold: f64, y: f32, tag: &str) {
    let ex = d.add_named(&format!("BallError{tag}"), BKind::Sum { signs: if sign > 0.0 { "+-".into() } else { "-+".into() } }, [170.0, y]);
    let po = d.add_named(&format!("BallPD{tag}"), BKind::Pid { kp: 0.5, ki: 0.0, kd: 0.6, n: 5.0, lo: -0.15, hi: 0.15 }, [320.0, y]);
    let et = d.add_named(&format!("TiltError{tag}"), BKind::Sum { signs: "+-".into() }, [470.0, y + 60.0]);
    let pi = d.add_named(&format!("TiltPID{tag}"), BKind::Pid { kp: 30.0, ki: 60.0, kd: 3.0, n: 100.0, lo: -10.0, hi: 10.0 }, [620.0, y + 60.0]);
    d.wire(reference.0, reference.1, ex, "in1");
    d.wire(ball, "p", ex, "in2");
    d.wire(ex, "y", po, "u");
    d.wire(po, "y", et, "in1");
    d.wire(tilt, "q", et, "in2");
    d.wire(et, "y", pi, "u");
    if hold != 0.0 {
        let h = d.add_named(&format!("GravityHold{tag}"), BKind::Constant { v: hold }, [620.0, y + 160.0]);
        let tq = d.add_named(&format!("TiltTorque{tag}"), BKind::Sum { signs: "++".into() }, [770.0, y + 60.0]);
        d.wire(pi, "y", tq, "in1");
        d.wire(h, "y", tq, "in2");
        d.wire(tq, "y", tilt, "t");
    } else {
        d.wire(pi, "y", tilt, "t");
    }
}

/// Ball and beam: a motor tilts the beam (inner loop) to roll the ball from the middle to 0.25 m
/// (outer loop). The ball slides without friction along the beam (contacts are off, so it does not
/// roll). The target step goes through a smooth reference filter 1/(0.4 s + 1)²: a raw step would
/// kick the outer PD's derivative, swing the beam hard, and the swing (r·θ̇² about the end pivot)
/// would throw the ball off the beam. With the filter the ball overshoots about 2 % and settles
/// within ±5 % in 1.6 s and ±2 % in 3.2 s after the step, while the beam tilts less than 0.1 rad;
/// the beam is ±0.5 m about its middle. A constant feed-forward torque (GravityHold) holds the
/// level beam up, so everything rests until the target moves at t = 1 s.
/// The rig looks like the lab hardware: a base plate, the beam (two rails between end brackets)
/// pivoting on a post at its left end, and at its right end a link down to the crank of a motor.
/// The beam joint is driven by the torque (the loop through crank and link cannot be simulated);
/// the crank is a light joint whose own servo turns it with the beam (BeamAngle·l/r), for the look.
pub fn lab_ball_and_beam() -> Diagram {
    const L: f64 = 1.0; // beam length, from the pivot to the link
    const ZP: f64 = 0.3; // pivot height
    const LINK: f64 = 0.15; // link length (the crank shaft is this far below the pivot)
    const CR: f64 = 0.12; // crank radius
    let mut d = Diagram { stop_time: 12.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let piv = d.add_named("Pivot", tr([-L / 2.0, 0.0, ZP]), [170.0, 60.0]);
    let bj = d.add_named("BeamAngle", BKind::Revolute(JointSpec { c: 0.02, actuated: true, ..JointSpec::new(Axis::Y) }), [320.0, 60.0]);
    let mid = d.add_named("BeamMiddle", tr([L / 2.0, 0.0, 0.0]), [470.0, 110.0]);
    let sl = d.add_named("BallSlide", BKind::Prismatic(JointSpec { q0: 0.0, c: 0.005, ..JointSpec::new(Axis::X) }), [620.0, 110.0]);
    let up = d.add_named("BallOnTop", tr([0.0, 0.0, 0.024]), [770.0, 110.0]);
    let ball = d.add_named("Ball", solid(Shape::Sphere, [0.025, 0.0, 0.0], 0.05, Inertia::PointMass, BRASS), [920.0, 110.0]);
    d.wire(w, "F", piv, "B");
    d.wire(piv, "F", bj, "B");
    d.wire(bj, "F", mid, "B");
    d.wire(mid, "F", sl, "B");
    d.wire(sl, "F", up, "B");
    d.wire(up, "F", ball, "R");
    let at = &mut Places { pos: [170.0, -60.0], k: 0 };
    let (y, z) = (Axis::Y, Axis::Z);
    // the beam: two rails (they carry its mass) between end brackets
    for (n, side) in [("RailFront", -0.02), ("RailBack", 0.02)] {
        part(&mut d, at, bj, n, [L / 2.0, side, 0.0], y, 90.0, solid(Shape::Cylinder, [0.006, L, 0.0], 0.15, Inertia::FromShape, SILVER));
    }
    part(&mut d, at, bj, "PivotBracket", [0.0, 0.0, -0.005], z, 0.0, solid(Shape::Box, [0.04, 0.08, 0.05], 0.0, Inertia::PointMass, BLACK));
    part(&mut d, at, bj, "LinkBracket", [L, 0.0, -0.005], z, 0.0, solid(Shape::Box, [0.04, 0.08, 0.05], 0.0, Inertia::PointMass, BLACK));
    part(&mut d, at, bj, "Link", [L, -0.06, -LINK / 2.0], z, 0.0, solid(Shape::Cylinder, [0.006, LINK, 0.0], 0.0, Inertia::PointMass, SILVER));
    // fixed to the table: base plate, pivot post and shaft, motor on its stand
    let xs = r5(L / 2.0 - CR); // crank shaft
    let zs = r5(ZP - LINK);
    part(&mut d, at, w, "BasePlate", [0.0, -0.06, 0.01], z, 0.0, solid(Shape::Box, [L + 0.25, 0.3, 0.02], 1.0, Inertia::FromShape, DARK));
    part(&mut d, at, w, "PivotPost", [-L / 2.0, 0.065, (ZP + 0.02) / 2.0], z, 0.0, solid(Shape::Box, [0.04, 0.03, ZP - 0.02], 1.0, Inertia::FromShape, GREY));
    part(&mut d, at, w, "PivotShaft", [-L / 2.0, 0.04, ZP], Axis::X, 90.0, solid(Shape::Cylinder, [0.012, 0.08, 0.0], 1.0, Inertia::FromShape, BLACK));
    part(&mut d, at, w, "Gearbox", [xs, -0.13, zs], z, 0.0, solid(Shape::Box, [0.09, 0.09, 0.1], 1.0, Inertia::FromShape, GREY));
    part(&mut d, at, w, "MotorStand", [xs, -0.13, (zs - 0.05 + 0.02) / 2.0], z, 0.0, solid(Shape::Box, [0.05, 0.05, zs - 0.05 - 0.02], 1.0, Inertia::FromShape, GREY));
    part(&mut d, at, w, "MotorCan", [xs, -0.13, zs], Axis::X, 90.0, solid(Shape::Cylinder, [0.03, 0.16, 0.0], 1.0, Inertia::FromShape, SILVER));
    // the crank: a gear (its inertia) and a lever out to the link
    let sh = d.add_named("CrankShaft", tr([xs, -0.06, zs]), at.next());
    let cj = d.add_named("Crank", BKind::Revolute(JointSpec { c: 0.001, actuated: true, ..JointSpec::new(Axis::Y) }), at.next());
    d.wire(w, "F", sh, "B");
    d.wire(sh, "F", cj, "B");
    part(&mut d, at, cj, "Gear", [0.0, 0.0, 0.0], Axis::X, 90.0, solid(Shape::Cylinder, [0.04, 0.012, 0.0], 0.1, Inertia::FromShape, GREY));
    part(&mut d, at, cj, "Lever", [CR / 2.0, 0.0, 0.0], z, 0.0, solid(Shape::Box, [CR + 0.02, 0.012, 0.018], 0.0, Inertia::PointMass, BLUE));
    // the loops
    let r = d.add_named("BallTarget", BKind::Step { t0: 1.0, y0: 0.0, y1: 0.25 }, [30.0, 200.0]);
    unit(&mut d, r, "m");
    let rf = d.add_named("TargetFilter", BKind::TransferFcn { num: vec![1.0], den: vec![0.16, 0.8, 1.0] }, [30.0, 300.0]);
    d.wire(r, "y", rf, "u");
    // the level beam (rails 0.3 kg and the ball 0.05 kg, both centred L/2 from the pivot) needs
    // −g·(0.3 + 0.05)·L/2 to stay up: feed it forward, so the beam rests until the target moves
    let hold = r5(-9.81 * (0.3 + 0.05) * L / 2.0);
    tilt_loops(&mut d, bj, sl, (rf, "y"), 1.0, hold, 300.0, "");
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [920.0, 300.0]);
    d.wire(r, "y", sc, "in1");
    d.wire(sl, "p", sc, "in2");
    d.wire(bj, "q", sc, "in3");
    // the crank follows the beam (look only)
    let g = d.add_named("CrankAngle", BKind::Gain { k: L / CR }, [170.0, 520.0]);
    let lim = d.add_named("CrankLimit", BKind::Saturation { lo: -1.4, hi: 1.4 }, [320.0, 520.0]);
    let ce = d.add_named("CrankError", BKind::Sum { signs: "+-".into() }, [470.0, 520.0]);
    let cs = d.add_named("CrankServo", BKind::Pid { kp: 0.13, ki: 0.0, kd: 0.0065, n: 200.0, lo: -0.5, hi: 0.5 }, [620.0, 520.0]);
    d.wire(bj, "q", g, "u");
    d.wire(g, "y", lim, "u");
    d.wire(lim, "y", ce, "in1");
    d.wire(cj, "q", ce, "in2");
    d.wire(ce, "y", cs, "u");
    d.wire(cs, "y", cj, "t");
    hardware(&mut d, &["BallTarget", "TargetFilter", "BallError", "BallPD", "TiltError", "TiltPID", "GravityHold", "TiltTorque", "Scope"],
             "BallBeam", "Ball and beam\n(MuJoCo)",
             "The ball and beam: a 1 m beam (0.3 kg) pivoting at its left end and a 0.05 kg ball sliding on it without friction (MuJoCo); the base, motor, crank and link are look only (the crank follows the beam with its own servo).",
             &[("BeamAngle.t", "Torque"), ("BallSlide.p", "BallPos"), ("BeamAngle.q", "BeamTilt")], [920.0, 440.0]);
    // WP48 (F303): BallTarget left of its filter, the cascade in one row, the Scope up right; the
    // ball position and the beam tilt come back in their own lanes below
    place(&mut d, &[("BallTarget", [30.0, 200.0]), ("TargetFilter", [165.0, 200.0]), ("BallError", [300.0, 200.0]),
                    ("BallPD", [435.0, 200.0]), ("TiltError", [570.0, 200.0]), ("TiltPID", [705.0, 200.0]),
                    ("GravityHold", [705.0, 290.0]), ("TiltTorque", [840.0, 200.0]), ("BallBeam", [975.0, 200.0]),
                    ("Scope", [1120.0, 40.0])]);
    lane(&mut d, "BallBeam.BallPos", "BallError.in2", 395.0);
    lane(&mut d, "BallBeam.BeamTilt", "TiltError.in2", 375.0);
    d.card = card("Roll the ball from the middle to 0.25 m: the outer BallPD asks for a beam tilt, the inner TiltPID makes the motor tilt the beam; GravityHold holds the level beam up.",
                  "BallPD and TiltPID gains, the target, or the TargetFilter (a raw step kicks the derivative and throws the ball off).",
                  "The Scope: target, ball position [m] and beam tilt [rad].",
                  "Settling criterion: within ±5 % (±12.5 mm) of 0.25 m in ≈ 1.6 s and ±2 % in ≈ 3.2 s after the step at t = 1 s; \
                   overshoot ≈ 2.3 %; the beam tilts less than 0.1 rad; everything rests before t = 1 s.");
    d
}

/// Ball and plate: two tilt axes (pitch about y moves the ball in x, roll about x moves it in y),
/// each with the ball-and-beam cascade, make the ball follow a circle of radius 0.12 m.
pub fn lab_ball_and_plate() -> Diagram {
    let mut d = Diagram { stop_time: 15.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let piv = d.add_named("Pivot", tr([0.0, 0.0, 0.4]), [170.0, 60.0]);
    let py = d.add_named("Pitch", BKind::Revolute(JointSpec { c: 0.02, actuated: true, ..JointSpec::new(Axis::Y) }), [320.0, 60.0]);
    let rx = d.add_named("Roll", BKind::Revolute(JointSpec { c: 0.02, actuated: true, ..JointSpec::new(Axis::X) }), [470.0, 60.0]);
    let plate = d.add_named("Plate", solid(Shape::Box, [0.6, 0.6, 0.02], 0.5, Inertia::FromShape, PANE), [620.0, 0.0]);
    let sx = d.add_named("BallX", BKind::Prismatic(JointSpec { q0: 0.12, c: 0.005, ..JointSpec::new(Axis::X) }), [620.0, 110.0]);
    let sy = d.add_named("BallY", BKind::Prismatic(JointSpec { c: 0.005, ..JointSpec::new(Axis::Y) }), [770.0, 110.0]);
    let up = d.add_named("BallOnTop", tr([0.0, 0.0, 0.035]), [920.0, 110.0]);
    let ball = d.add_named("Ball", solid(Shape::Sphere, [0.025, 0.0, 0.0], 0.05, Inertia::PointMass, SILVER), [1070.0, 110.0]);
    d.wire(w, "F", piv, "B");
    d.wire(piv, "F", py, "B");
    // the look: a framed glass plate with a cross under it, on a column with a universal joint, in a
    // tray; two servos whose levers and links tilt it (the links follow the plate)
    let at = &mut Places { pos: [170.0, -60.0], k: 0 };
    let z = Axis::Z;
    let lt = |sz: [f64; 3], c| solid(Shape::Box, sz, 0.0, Inertia::PointMass, c);
    let st = |sz: [f64; 3], c| solid(Shape::Box, sz, 1.0, Inertia::FromShape, c);
    for (n, t, sz) in [("FrameN", [0.0, 0.3, 0.0], [0.63, 0.03, 0.035]), ("FrameS", [0.0, -0.3, 0.0], [0.63, 0.03, 0.035]),
                       ("FrameE", [0.3, 0.0, 0.0], [0.03, 0.63, 0.035]), ("FrameW", [-0.3, 0.0, 0.0], [0.03, 0.63, 0.035]),
                       ("CrossX", [0.0, 0.0, -0.02], [0.6, 0.02, 0.02]), ("CrossY", [0.0, 0.0, -0.02], [0.02, 0.6, 0.02])] {
        part(&mut d, at, rx, n, t, z, 0.0, lt(sz, FRAME));
    }
    for (n, t) in [("LinkX", [0.22, 0.0, -0.155]), ("LinkY", [0.0, 0.22, -0.155])] {
        part(&mut d, at, rx, n, t, z, 0.0, solid(Shape::Cylinder, [0.006, 0.29, 0.0], 0.0, Inertia::PointMass, SILVER));
    }
    part(&mut d, at, w, "Tray", [0.0, 0.0, 0.01], z, 0.0, st([0.9, 0.9, 0.02], DARK));
    for (n, t, sz) in [("RimN", [0.0, 0.44, 0.035], [0.9, 0.02, 0.05]), ("RimS", [0.0, -0.44, 0.035], [0.9, 0.02, 0.05]),
                       ("RimE", [0.44, 0.0, 0.035], [0.02, 0.9, 0.05]), ("RimW", [-0.44, 0.0, 0.035], [0.02, 0.9, 0.05])] {
        part(&mut d, at, w, n, t, z, 0.0, st(sz, DARK));
    }
    part(&mut d, at, w, "Column", [0.0, 0.0, 0.2], z, 0.0, solid(Shape::Cylinder, [0.02, 0.36, 0.0], 1.0, Inertia::FromShape, GREY));
    part(&mut d, at, w, "UJoint", [0.0, 0.0, 0.38], z, 0.0, st([0.05, 0.05, 0.04], BLACK));
    part(&mut d, at, w, "ServoX", [0.16, -0.05, 0.07], z, 0.0, st([0.06, 0.05, 0.1], BLACK));
    part(&mut d, at, w, "LeverX", [0.19, 0.0, 0.1], z, 0.0, st([0.07, 0.012, 0.012], BRASS));
    part(&mut d, at, w, "ServoY", [-0.05, 0.16, 0.07], z, 0.0, st([0.05, 0.06, 0.1], BLACK));
    part(&mut d, at, w, "LeverY", [0.0, 0.19, 0.1], z, 0.0, st([0.012, 0.07, 0.012], BRASS));
    d.wire(py, "F", rx, "B");
    d.wire(rx, "F", plate, "R");
    d.wire(rx, "F", sx, "B");
    d.wire(sx, "F", sy, "B");
    d.wire(sy, "F", up, "B");
    d.wire(up, "F", ball, "R");
    let xr = d.add_named("TargetX", BKind::Sine { amp: 0.12, freq: 0.15, phase: 90.0, bias: 0.0 }, [30.0, 300.0]);
    let yr = d.add_named("TargetY", BKind::Sine { amp: 0.12, freq: 0.15, phase: 0.0, bias: 0.0 }, [30.0, 520.0]);
    // pitch (+) rolls the ball toward +x; roll (+) lifts the +y side, so the ball goes −y
    tilt_loops(&mut d, py, sx, (xr, "y"), 1.0, 0.0, 300.0, "X");
    tilt_loops(&mut d, rx, sy, (yr, "y"), -1.0, 0.0, 520.0, "Y");
    let sc = d.add_named("Scope", BKind::Scope { n: 4 }, [920.0, 420.0]);
    d.wire(xr, "y", sc, "in1");
    d.wire(sx, "p", sc, "in2");
    d.wire(yr, "y", sc, "in3");
    d.wire(sy, "p", sc, "in4");
    let keep: Vec<String> = ["TargetX", "TargetY", "Scope"].iter().map(|s| s.to_string())
        .chain(["BallError", "BallPD", "TiltError", "TiltPID"].iter().flat_map(|n| [format!("{n}X"), format!("{n}Y")])).collect();
    let keep: Vec<&str> = keep.iter().map(|s| s.as_str()).collect();
    hardware(&mut d, &keep, "BallPlate", "Ball and plate\n(MuJoCo)",
             "The ball and plate: a 0.6 m plate (0.5 kg) tilted about two axes (Pitch about y, Roll about x) and a 0.05 kg ball sliding on it (MuJoCo); frame, tray, column, servos and links are look only.",
             &[("Pitch.t", "PitchTorque"), ("Roll.t", "RollTorque"), ("BallX.p", "BallX_pos"), ("BallY.p", "BallY_pos"), ("Pitch.q", "PitchAngle"), ("Roll.q", "RollAngle")],
             [920.0, 520.0]);
    d.card = card("Make the ball follow a circle of radius 0.12 m (0.15 Hz): each axis is a ball-and-beam cascade (BallPD → TiltPID).",
                  "The X and Y loop gains, or the targets' amplitude and frequency.",
                  "The Scope: target and ball position in x and in y [m].",
                  "After the first lap the ball stays within ≈ 15 mm of the circle (the test allows 50 mm).");
    d
}

/// The Virtual controls lab menu: four labs and the lab rigs.
pub fn labs() -> Vec<(&'static str, Diagram)> {
    vec![
        ("Lab 1a · Cruise control, open loop", lab_cruise_open_loop()),
        ("Lab 1b · Cruise control, P feedback", lab_cruise_feedback()),
        ("Lab 2 · Vehicle model vs 1/(ms+b)", lab_vehicle_model()),
        ("Lab 3 · DC motor position PID", lab_motor_position_pid()),
        ("Lab 4a · DC motor vs its G(s)", lab_motor_transfer_function()),
        ("Lab 4b · Closed loop vs C(s)", lab_closed_loop_transfer_function()),
        ("Rig · Inverted pendulum on a cart", lab_inverted_pendulum()),
        ("Rig · Rotary pendulum balanced", lab_rotary_pendulum()),
        ("Rig · Ball and beam", lab_ball_and_beam()),
        ("Rig · Ball and plate (circle)", lab_ball_and_plate()),
    ]
}

// =====================================================================================
// Control basics: signal blocks only, no MuJoCo (the plant is a transfer function). The numbers in
// the cards are checked in tests/scape.rs (control_basics_do_what_their_cards_say).
// =====================================================================================

/// A first-order system G(s) = 1/(τ s + 1), τ = 2 s, and a unit step at t = 1 s.
pub fn basic_first_order() -> Diagram {
    let mut d = Diagram { stop_time: 12.0, ..Default::default() };
    let u = d.add_named("Input", BKind::Step { t0: 1.0, y0: 0.0, y1: 1.0 }, [40.0, 80.0]);
    let g = d.add_named("G", BKind::TransferFcn { num: vec![1.0], den: vec![2.0, 1.0] }, [220.0, 80.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [420.0, 70.0]);
    d.wire(u, "y", g, "u");
    d.wire(u, "y", sc, "in1");
    d.wire(g, "y", sc, "in2");
    d.card = card("See what the time constant τ means: G(s) = 1/(τ s + 1) with τ = 2 s, a unit step at t = 1 s.",
                  "τ: the first denominator coefficient of G (try 1 and 4). A gain K in the numerator scales the end value.",
                  "The Scope: input and output. Read the output one τ after the step (t = 3 s).",
                  "63.2 % at t = 1 + τ = 3 s, 86.5 % at 1 + 2τ, 98.2 % at 1 + 4τ = 9 s; no overshoot. The slope at the \
                   step is 1/τ = 0.5 per second.");
    d
}

/// Three second-order systems ωn²/(s² + 2ζωn s + ωn²), ωn = 2 rad/s, ζ = 0.2, 0.7 and 1.
pub fn basic_second_order() -> Diagram {
    let mut d = Diagram { stop_time: 8.0, ..Default::default() };
    let u = d.add_named("Input", BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, [40.0, 160.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 4 }, [480.0, 150.0]);
    d.wire(u, "y", sc, "in1");
    for (k, (name, z)) in [("zeta_0_2", 0.2), ("zeta_0_7", 0.7), ("zeta_1", 1.0)].into_iter().enumerate() {
        let g = d.add_named(name, BKind::TransferFcn { num: vec![4.0], den: vec![1.0, 4.0 * z, 4.0] }, [240.0, 60.0 + 110.0 * k as f32]);
        d.wire(u, "y", g, "u");
        d.wire(g, "y", sc, &format!("in{}", k + 2));
    }
    d.card = card("Compare damping ratios: ωn²/(s² + 2ζωn s + ωn²) with ωn = 2 rad/s and ζ = 0.2, 0.7, 1.",
                  "ζ in a block: the middle denominator coefficient is 2ζωn = 4ζ (0.8, 2.8, 4).",
                  "The Scope: the unit step and the three responses.",
                  "ζ = 0.2: 52.7 % overshoot (peak 1.527 at t = π/(ωn√(1−ζ²)) = 1.60 s); ζ = 0.7: 4.6 % at 2.20 s; \
                   ζ = 1: no overshoot, the fastest response that never passes 1.");
    d
}

/// One plant 1/(2s + 1) under P control and under PI control, side by side.
pub fn basic_p_vs_pi() -> Diagram {
    let mut d = Diagram { stop_time: 8.0, ..Default::default() };
    let r = d.add_named("Setpoint", BKind::Step { t0: 0.5, y0: 0.0, y1: 1.0 }, [40.0, 160.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [700.0, 150.0]);
    d.wire(r, "y", sc, "in1");
    for (k, (tag, ki)) in [("P", 0.0), ("PI", 4.0)].into_iter().enumerate() {
        let y0 = 60.0 + 200.0 * k as f32;
        let e = d.add_named(&format!("Error_{tag}"), BKind::Sum { signs: "+-".into() }, [180.0, y0]);
        let c = d.add_named(&format!("Controller_{tag}"), BKind::Pid { kp: 4.0, ki, kd: 0.0, n: 100.0, lo: 0.0, hi: 0.0 }, [320.0, y0]);
        let g = d.add_named(&format!("Plant_{tag}"), BKind::TransferFcn { num: vec![1.0], den: vec![2.0, 1.0] }, [480.0, y0]);
        d.wire(r, "y", e, "in1");
        d.wire(e, "y", c, "u");
        d.wire(c, "y", g, "u");
        d.wire(g, "y", e, "in2");
        d.wire(g, "y", sc, &format!("in{}", k + 2));
    }
    d.card = card("Why integral action: the same plant 1/(2s + 1) under P control (Kp = 4) and under PI control (Kp = 4, Ki = 4).",
                  "Kp of Controller_P (10, 20): the error shrinks but never goes; Ki of Controller_PI.",
                  "The Scope: the setpoint and both outputs.",
                  "P: the output settles at Kp/(1 + Kp) = 0.8, a 20 % steady-state error, with time constant 2/(1 + Kp) = 0.4 s. \
                   PI: the output reaches 1 (the integrator removes the error).");
    d
}

/// PID position control of a motor-like plant 1/(s(s + 2)) with a load disturbance at t = 6 s.
pub fn basic_pid_disturbance() -> Diagram {
    let mut d = Diagram { stop_time: 14.0, ..Default::default() };
    let r = d.add_named("Setpoint", BKind::Step { t0: 0.5, y0: 0.0, y1: 1.0 }, [40.0, 80.0]);
    let e = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [180.0, 80.0]);
    let c = d.add_named("PID", BKind::Pid { kp: 10.0, ki: 4.0, kd: 3.0, n: 50.0, lo: 0.0, hi: 0.0 }, [320.0, 80.0]);
    let dist = d.add_named("Load", BKind::Step { t0: 6.0, y0: 0.0, y1: -2.0 }, [320.0, 220.0]);
    let s = d.add_named("PlusLoad", BKind::Sum { signs: "++".into() }, [470.0, 80.0]);
    let g = d.add_named("Plant", BKind::TransferFcn { num: vec![1.0], den: vec![1.0, 2.0, 0.0] }, [610.0, 80.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [800.0, 70.0]);
    d.wire(r, "y", e, "in1");
    d.wire(e, "y", c, "u");
    d.wire(c, "y", s, "in1");
    d.wire(dist, "y", s, "in2");
    d.wire(s, "y", g, "u");
    d.wire(g, "y", e, "in2");
    d.wire(r, "y", sc, "in1");
    d.wire(g, "y", sc, "in2");
    // the controller's output with its unit: the Scope plots it below the angle, on its own axis
    let u = d.add_named("Torque", BKind::Gain { k: 1.0 }, [610.0, 220.0]);
    unit(&mut d, u, "N·m");
    unit(&mut d, r, "rad");
    d.wire(c, "y", u, "u");
    d.wire(u, "y", sc, "in3");
    d.card = card("PID control of a motor-like plant 1/(s(s + 2)) (an integrator: angle from torque), with a load torque \
                   of −2 from t = 6 s.",
                  "Ki (set it to 0 and the load leaves an error of Load/Kp = 0.2), Kd (less damping, more overshoot), Kp.",
                  "The Scope: setpoint and output [rad] above, the controller's torque u [N·m] below.",
                  "12 % overshoot (peak 1.12 at t = 1.56 s), settled by t = 6 s. The load pulls the output down to 0.83 \
                   (t ≈ 7.1 s); the integral action brings it back (0.99 at t = 14 s), with u ending at +2 to hold the load. \
                   At the step, u jumps to 160 (= Kp + Kd·N) for a moment: the derivative kick (Kd acts on the step in the error).");
    d
}

/// A PI controller and an actuator limit: with the limit outside the PI the integrator winds up;
/// the PID block's own limit holds the integral (anti-windup).
pub fn basic_windup() -> Diagram {
    let mut d = Diagram { stop_time: 30.0, ..Default::default() };
    let r = d.add_named("Setpoint", BKind::Step { t0: 1.0, y0: 0.0, y1: 1.0 }, [40.0, 160.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [840.0, 150.0]);
    d.wire(r, "y", sc, "in1");
    for (k, tag) in ["windup", "anti_windup"].into_iter().enumerate() {
        let y0 = 60.0 + 200.0 * k as f32;
        let e = d.add_named(&format!("Error_{tag}"), BKind::Sum { signs: "+-".into() }, [180.0, y0]);
        let (lo, hi) = if k == 0 { (0.0, 0.0) } else { (-1.2, 1.2) };
        let c = d.add_named(&format!("PI_{tag}"), BKind::Pid { kp: 3.0, ki: 1.5, kd: 0.0, n: 100.0, lo, hi }, [320.0, y0]);
        let g = d.add_named(&format!("Plant_{tag}"), BKind::TransferFcn { num: vec![1.0], den: vec![4.0, 1.0] }, [640.0, y0]);
        if k == 0 {
            let sat = d.add_named("Actuator_limit", BKind::Saturation { lo: -1.2, hi: 1.2 }, [480.0, y0]);
            d.wire(c, "y", sat, "u");
            d.wire(sat, "y", g, "u");
        } else {
            d.wire(c, "y", g, "u");
        }
        d.wire(r, "y", e, "in1");
        d.wire(e, "y", c, "u");
        d.wire(g, "y", e, "in2");
        d.wire(g, "y", sc, &format!("in{}", k + 2));
    }
    d.card = card("Integrator windup: the plant 1/(4s + 1) can only be driven with |u| ≤ 1.2. Top: a PI then a Saturation block \
                   (the integrator keeps growing while u is limited). Bottom: the same PI with its own output limits ±1.2 \
                   (it stops integrating while limited: anti-windup).",
                  "The limits (±1.2) and Ki; a smaller setpoint step (0.3) never saturates and both outputs are the same.",
                  "The Scope: setpoint and the two outputs.",
                  "With windup: 19 % overshoot (1.19 at t ≈ 19 s), inside ±2 % only after t ≈ 24 s: the integral, grown while u \
                   was stuck at 1.2, must unwind first. With anti-windup: 0.5 % overshoot, inside ±2 % from t ≈ 8.5 s.");
    d
}

/// On-off (relay) control of a room heater: the room 1/(60s + 1) around 15 °C, a 10 °C heater.
pub fn basic_relay_heater() -> Diagram {
    let mut d = Diagram { stop_time: 600.0, timestep: 0.01, ..Default::default() };
    let r = d.add_named("Setpoint_C", BKind::Constant { v: 22.0 }, [40.0, 80.0]);
    unit(&mut d, r, "°C");
    let e = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [180.0, 80.0]);
    let relay = d.add_named("Thermostat", BKind::Relay { on: 0.5, off: -0.5, y_on: 1.0, y_off: 0.0 }, [320.0, 80.0]);
    let g = d.add_named("Room", BKind::TransferFcn { num: vec![10.0], den: vec![60.0, 1.0] }, [470.0, 80.0]);
    let amb = d.add_named("Outside_C", BKind::Constant { v: 15.0 }, [470.0, 220.0]);
    let t = d.add_named("Temperature_C", BKind::Sum { signs: "++".into() }, [620.0, 80.0]);
    unit(&mut d, t, "°C");
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [800.0, 70.0]);
    d.wire(r, "y", e, "in1");
    d.wire(e, "y", relay, "u");
    d.wire(relay, "y", g, "u");
    d.wire(g, "y", t, "in1");
    d.wire(amb, "y", t, "in2");
    d.wire(t, "y", e, "in2");
    d.wire(r, "y", sc, "in1");
    d.wire(t, "y", sc, "in2");
    d.wire(relay, "y", sc, "in3");
    d.card = card("On-off control, as a home thermostat: the heater is fully on or off. The room warms as 10/(60s + 1) [°C] \
                   above 15 °C outside; the thermostat switches on 0.5 °C below 22 °C and off 0.5 °C above.",
                  "The thermostat's switch-on/off points (±0.5: the hysteresis), the room's time constant (60 s).",
                  "The Scope: setpoint, room temperature [°C] and the heater (0 or 1).",
                  "The room reaches 21.5 °C after ≈ 63 s; then it swings between 21.5 and 22.5 °C as the heater switches \
                   (36 switches in 10 min). The swing is the hysteresis: this room has no delay, so it never overshoots the band.");
    d
}

// =====================================================================================
// Process control: the two-tank level system. MuJoCo does not simulate liquid, so each water level
// is a body on a vertical slider that MuJoCo integrates: the slider's damping c and a tiny mass make
// it follow  c·ḣ = F, and F = c·(net inflow)/A, so MuJoCo solves A·ḣ = q_in − q_out. The flows are
// those of a linear outlet resistance (laminar flow, as in Ogata): q = Δh/R.
// =====================================================================================

/// Tank cross-section [L/m] (0.16 m²: 40 × 40 cm), outlet resistances [m per L/s], slider damping.
const TANK_A: f64 = 160.0;
const TANK_R1: f64 = 0.125;
const TANK_R2: f64 = 0.125;
const TANK_C: f64 = 160.0;
const WATER: [f32; 3] = [0.2, 0.5, 0.9];
const TANK_WALL: [f32; 3] = [0.78, 0.8, 0.83];

/// The two interacting tanks (MuJoCo) and their flows, as one masked block "Two tanks" with the input
/// Pump [L/s] (and Leak [L/s], an extra drain from tank 2) and the outputs h1, h2 [m] once
/// [`two_tank_hardware`] groups them. Returns the blocks (pump, leak, h1, h2) to wire to.
fn two_tanks(d: &mut Diagram) -> (u32, u32, u32, u32) {
    let w = d.add(BKind::World, [30.0, 60.0]);
    let at = &mut Places { pos: [170.0, -60.0], k: 0 };
    let z = Axis::Z;
    let mut levels = vec![];
    for (k, x) in [(1, 0.0), (2, 0.9)] {
        let base = d.add_named(&format!("Tank{k}At"), tr([x, 0.0, 1.0]), [170.0, 60.0 + 120.0 * k as f32]);
        d.wire(w, "F", base, "B");
        let lv = d.add_named(&format!("Level{k}"), BKind::Prismatic(JointSpec { c: TANK_C, actuated: true, sense_q: true,
                                                                             ..JointSpec::new(Axis::Z) }),
                             [320.0, 60.0 + 120.0 * k as f32]);
        d.wire(base, "F", lv, "B");
        // the water: a 1 m column whose top is the level; the part below the tank's floor is inside the stand
        let wat = d.add_named(&format!("Water{k}At"), tr([0.0, 0.0, -0.5]), [470.0, 60.0 + 120.0 * k as f32]);
        let body = d.add_named(&format!("Water{k}"), solid(Shape::Box, [0.38, 0.38, 1.0], 1e-6, Inertia::PointMass, WATER),
                               [620.0, 60.0 + 120.0 * k as f32]);
        d.wire(lv, "F", wat, "B");
        d.wire(wat, "F", body, "R");
        // the tank (no front wall, so the water shows), its floor and its stand
        let wall = |s: [f64; 3]| solid(Shape::Box, s, 0.0, Inertia::PointMass, TANK_WALL);
        part(d, at, base, &format!("Tank{k}Back"), [0.0, 0.21, 0.5], z, 0.0, wall([0.44, 0.02, 1.0]));
        part(d, at, base, &format!("Tank{k}Left"), [-0.21, 0.0, 0.5], z, 0.0, wall([0.02, 0.44, 1.0]));
        part(d, at, base, &format!("Tank{k}Right"), [0.21, 0.0, 0.5], z, 0.0, wall([0.02, 0.44, 1.0]));
        part(d, at, base, &format!("Stand{k}"), [0.0, 0.0, -0.505], z, 0.0,
             solid(Shape::Box, [0.46, 0.46, 0.99], 0.0, Inertia::PointMass, DARK));
        levels.push(lv);
    }
    // pipes: tank 1 → tank 2 at the floor, tank 2 → the drain, the pump's riser into tank 1
    let pipe = |len: f64| solid(Shape::Cylinder, [0.03, len, 0.0], 0.0, Inertia::PointMass, SILVER);
    part(d, at, w, "PipeBetween", [0.45, 0.0, 1.04], Axis::Y, 90.0, pipe(0.46));
    part(d, at, w, "Valve", [0.45, 0.0, 1.04], z, 0.0, solid(Shape::Box, [0.08, 0.08, 0.1], 0.0, Inertia::PointMass, ORANGE));
    part(d, at, w, "PipeOut", [1.25, 0.0, 1.04], Axis::Y, 90.0, pipe(0.3));
    part(d, at, w, "Drain", [1.45, 0.0, 0.25], z, 0.0, solid(Shape::Box, [0.5, 0.5, 0.5], 0.0, Inertia::PointMass, GREY));
    part(d, at, w, "PipeDown", [1.4, 0.0, 0.75], z, 0.0, pipe(0.6));
    part(d, at, w, "Pump", [-0.5, 0.0, 0.15], z, 0.0, solid(Shape::Cylinder, [0.12, 0.3, 0.0], 0.0, Inertia::PointMass, GREEN));
    part(d, at, w, "PipeUp", [-0.5, 0.0, 1.15], z, 0.0, pipe(1.7));
    part(d, at, w, "PipeIn", [-0.3, 0.0, 2.0], Axis::Y, 90.0, pipe(0.4));
    // the flows (L/s) and the levels' rates: F = c/A · net inflow
    let (l1, l2) = (levels[0], levels[1]);
    let pump = d.add_named("Pump_Lps", BKind::Gain { k: 1.0 }, [40.0, 400.0]);
    unit(d, pump, "L/s");
    let leak = d.add_named("Leak_Lps", BKind::Gain { k: 1.0 }, [40.0, 540.0]);
    unit(d, leak, "L/s");
    let dh = d.add_named("h1_minus_h2", BKind::Sum { signs: "+-".into() }, [200.0, 470.0]);
    let q12 = d.add_named("Flow_1_to_2", BKind::Gain { k: 1.0 / TANK_R1 }, [340.0, 470.0]);
    unit(d, q12, "L/s");
    let qout = d.add_named("Outflow", BKind::Gain { k: 1.0 / TANK_R2 }, [340.0, 590.0]);
    unit(d, qout, "L/s");
    let net1 = d.add_named("Net_into_1", BKind::Sum { signs: "+-".into() }, [480.0, 400.0]);
    let net2 = d.add_named("Net_into_2", BKind::Sum { signs: "+--".into() }, [480.0, 540.0]);
    let f1 = d.add_named("Rate1", BKind::Gain { k: TANK_C / TANK_A }, [620.0, 400.0]);
    let f2 = d.add_named("Rate2", BKind::Gain { k: TANK_C / TANK_A }, [620.0, 540.0]);
    d.wire(l1, "p", dh, "in1");
    d.wire(l2, "p", dh, "in2");
    d.wire(dh, "y", q12, "u");
    d.wire(l2, "p", qout, "u");
    d.wire(pump, "y", net1, "in1");
    d.wire(q12, "y", net1, "in2");
    d.wire(q12, "y", net2, "in1");
    d.wire(qout, "y", net2, "in2");
    d.wire(leak, "y", net2, "in3");
    d.wire(net1, "y", f1, "u");
    d.wire(net2, "y", f2, "u");
    d.wire(f1, "y", l1, "f");
    d.wire(f2, "y", l2, "f");
    // outputs in metres, named for the Scope
    let h1 = d.add_named("h1", BKind::Gain { k: 1.0 }, [770.0, 400.0]);
    let h2 = d.add_named("h2", BKind::Gain { k: 1.0 }, [770.0, 540.0]);
    unit(d, h1, "m");
    unit(d, h2, "m");
    d.wire(l1, "p", h1, "u");
    d.wire(l2, "p", h2, "u");
    (pump, leak, h1, h2)
}

fn two_tank_hardware(d: &mut Diagram, keep: &[&str], pos: [f32; 2]) {
    hardware(d, keep, "Two_tanks", "Two tanks\n(MuJoCo)",
             &format!("Two interacting tanks, A = {TANK_A} L/m each (0.16 m²), joined at the floor by a pipe with resistance \
                       R1 = {TANK_R1} m per L/s; tank 2 drains through R2 = {TANK_R2} m per L/s (laminar: q = Δh/R). MuJoCo \
                       integrates each level as a body on a vertical slider (damping c = {TANK_C} N·s/m, force c/A × net \
                       inflow), so A·dh/dt = q_in − q_out. Inputs Pump and Leak [L/s], outputs h1, h2 [m]."),
             &[("Pump_Lps.u", "Pump"), ("Leak_Lps.u", "Leak"), ("h1.y", "h1"), ("h2.y", "h2")], pos);
}

/// The two tanks under a pump step, next to the theory H2(s)/Qin(s) = R2/(A1R1A2R2 s² + (A1R1 + A2R2 + A1R2) s + 1).
pub fn tanks_open_loop() -> Diagram {
    let mut d = Diagram { stop_time: 300.0, timestep: 0.01, ..Default::default() };
    let (pump, leak, h1, h2) = two_tanks(&mut d);
    let q = d.add_named("Pump_flow", BKind::Step { t0: 5.0, y0: 0.0, y1: 2.4 }, [40.0, 780.0]);
    unit(&mut d, q, "L/s");
    let none = d.add_named("No_leak", BKind::Constant { v: 0.0 }, [40.0, 860.0]);
    let (a, r1, r2) = (TANK_A, TANK_R1, TANK_R2);
    let g = d.add_named("H2_theory", BKind::TransferFcn { num: vec![r2], den: vec![a * r1 * a * r2, a * r1 + a * r2 + a * r2, 1.0] },
                        [260.0, 960.0]);
    unit(&mut d, g, "m");
    let sc = d.add_named("Scope", BKind::Scope { n: 4 }, [520.0, 790.0]);
    d.wire(q, "y", pump, "u");
    d.wire(none, "y", leak, "u");
    d.wire(q, "y", g, "u");
    d.wire(h1, "y", sc, "in1");
    d.wire(h2, "y", sc, "in2");
    d.wire(g, "y", sc, "in3");
    d.wire(q, "y", sc, "in4");
    two_tank_hardware(&mut d, &["Pump_flow", "No_leak", "H2_theory", "Scope"], [280.0, 780.0]);
    d.card = card("Check the two-tank model against its transfer function: the pump steps to 2.4 L/s at t = 5 s; \
                   H2(s)/Qin(s) = R2/(A1R1A2R2 s² + (A1R1 + A2R2 + A1R2) s + 1) = 0.125/(400 s² + 60 s + 1) [m per L/s].",
                  "The pump flow (2.4 L/s); the tanks' A, R1, R2 under the mask (then H2_theory's coefficients with them).",
                  "The Scope: h1, h2 (MuJoCo) and H2_theory [m], and the pump flow [L/s].",
                  "MuJoCo's h2 and H2(s) agree within 0.01 mm. The levels head for h2 = R2·q = 0.3 m and h1 = (R1 + R2)·q = 0.6 m; \
                   the slow pole s = −0.019 (τ ≈ 52 s) sets the pace: h2 ≈ 0.19 m one minute after the step, 0.299 m at 300 s.");
    d
}

/// PI control of the level in tank 2 with the pump, and a leak from tank 2 at t = 150 s.
pub fn tanks_level_control() -> Diagram {
    let mut d = Diagram { stop_time: 300.0, timestep: 0.01, ..Default::default() };
    let (pump, leak, h1, h2) = two_tanks(&mut d);
    let r = d.add_named("Setpoint_h2", BKind::Step { t0: 5.0, y0: 0.0, y1: 0.3 }, [40.0, 780.0]);
    unit(&mut d, r, "m");
    let e = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [180.0, 790.0]);
    let c = d.add_named("PI", BKind::Pid { kp: 20.0, ki: 0.5, kd: 0.0, n: 100.0, lo: 0.0, hi: 5.0 }, [280.0, 780.0]);
    unit(&mut d, c, "L/s");
    let lk = d.add_named("Leak_flow", BKind::Step { t0: 150.0, y0: 0.0, y1: 0.5 }, [280.0, 900.0]);
    unit(&mut d, lk, "L/s");
    let sc = d.add_named("Scope", BKind::Scope { n: 4 }, [720.0, 790.0]);
    d.wire(r, "y", e, "in1");
    d.wire(h2, "y", e, "in2");
    d.wire(e, "y", c, "u");
    d.wire(c, "y", pump, "u");
    d.wire(lk, "y", leak, "u");
    d.wire(r, "y", sc, "in1");
    d.wire(h1, "y", sc, "in2");
    d.wire(h2, "y", sc, "in3");
    // the pump flow with its unit, so the Scope plots it on its own axis
    let pf = d.add_named("Pump_flow", BKind::Gain { k: 1.0 }, [520.0, 900.0]);
    unit(&mut d, pf, "L/s");
    d.wire(c, "y", pf, "u");
    d.wire(pf, "y", sc, "in4");
    two_tank_hardware(&mut d, &["Setpoint_h2", "Error", "PI", "Leak_flow", "Pump_flow", "Scope"], [480.0, 780.0]);
    d.card = card("Hold the level in tank 2 at 0.3 m with the pump (0…5 L/s; a pump cannot suck) and a PI controller; \
                   at t = 150 s a leak drains 0.5 L/s more from tank 2.",
                  "Kp and Ki of PI (Ki = 0: the leak leaves an error), the setpoint, the leak.",
                  "The Scope: setpoint, h1, h2 [m] and the pump flow [L/s]; the 3-D view shows the water.",
                  "The pump runs flat out (5 L/s) at first, then h2 rises to 0.3 m without overshoot (h1 ≈ 0.6 m, pump 2.4 L/s). \
                   The leak pulls h2 down to 0.278 m; the integral action brings it back to 0.3 m with the pump at 2.9 L/s.");
    d
}

// =====================================================================================
// Vehicle control: a car keeps its path through a double lane change with model predictive control,
// plain MPC beside tube MPC. MuJoCo moves the car in the road plane (a slider along the road at a
// constant speed, a lateral slider and a yaw hinge); the tyres are linear (the side force of each
// axle is its cornering stiffness times its slip angle), computed by signal blocks and applied as
// the lateral force and the yaw moment. With small yaw angles this is the linear "bicycle" model
// (Rajamani, Vehicle Dynamics and Control, ch. 2):
//   m·ÿ = F_f + F_r + F_wind,   I_z·r' = a·F_f − b·F_r + d_w·F_wind,
//   F_f = grip·C_f·(δ − (ẏ − v·ψ + a·r)/v),   F_r = −grip·C_r·(ẏ − v·ψ − b·r)/v.
// =====================================================================================

/// The car: speed [m/s], mass [kg], yaw inertia [kg m²], CG to front and rear axle [m], cornering
/// stiffness of the front and rear axle [N/rad], where the side wind acts ahead of the CG [m].
const CAR_V: f64 = 15.0;
const CAR_M: f64 = 1500.0;
const CAR_IZ: f64 = 2500.0;
const CAR_A: f64 = 1.2;
const CAR_B: f64 = 1.6;
const CAR_CF: f64 = 80000.0;
const CAR_CR: f64 = 90000.0;
const CAR_DW: f64 = 0.3;
/// the steering limit [rad] (10°) and the tube MPC's tightening of it (3°)
const CAR_STEER: f64 = 0.17453;
const CAR_TIGHT: f64 = 0.05236;
/// the lane change: 3.5 m to the left from t = 1.5 s, back from t = 6 s; the MPCs see the path
/// 0.4 s ahead (the preview a driver has)
const LANE: f64 = 3.5;
const LANE_T: [f64; 2] = [1.5, 6.0];
const PREVIEW: f64 = 0.4;
const PATH_TAU: f64 = 0.6;

/// 5 significant digits (the model matrices read well in the dialog).
fn sig5(v: f64) -> f64 {
    if v == 0.0 { return 0.0; }
    let e = 10f64.powi(4 - v.abs().log10().floor() as i32);
    (v * e).round() / e
}

/// The bicycle model x' = A x + B δ of the car on a dry road, x = (y, ẏ, ψ, r): the controllers' model.
pub fn car_model() -> (Vec<f64>, Vec<f64>) {
    let (m, iz, a, b, cf, cr, v) = (CAR_M, CAR_IZ, CAR_A, CAR_B, CAR_CF, CAR_CR, CAR_V);
    // the axle forces' coefficients on (ẏ, ψ, r)
    let ff = [-cf / v, cf, -cf * a / v];
    let fr = [-cr / v, cr, cr * b / v];
    let mut am = vec![0.0; 16];
    am[1] = 1.0;
    am[2 * 4 + 3] = 1.0;
    for k in 0..3 {
        am[4 + 1 + k] = (ff[k] + fr[k]) / m;
        am[3 * 4 + 1 + k] = (a * ff[k] - b * fr[k]) / iz;
    }
    let bm = vec![0.0, cf / m, 0.0, a * cf / iz];
    (am.into_iter().map(sig5).collect(), bm.into_iter().map(sig5).collect())
}

/// The look of a car on frame `on` (its centre, 0.78 m above the road): body, cabin, glass, lights,
/// wheels. Look only (mass 0), apart from the body when `mass` > 0 (with its yaw inertia).
fn car_look(d: &mut Diagram, at: &mut Places, on: u32, tag: &str, paint: [f32; 3]) {
    let (y, z) = (Axis::Y, Axis::Z);
    let light = |c| solid(Shape::Box, [0.04, 0.32, 0.12], 0.0, Inertia::PointMass, c);
    part(d, at, on, &format!("{tag}SideGlass"), [-0.3, 0.0, 0.5], z, 0.0, solid(Shape::Box, [1.7, 1.6, 0.46], 0.0, Inertia::PointMass, GLASS));
    part(d, at, on, &format!("{tag}Windshield"), [0.78, 0.0, 0.5], y, -50.0, solid(Shape::Box, [0.03, 1.6, 0.72], 0.0, Inertia::PointMass, GLASS));
    part(d, at, on, &format!("{tag}RearWindow"), [-1.38, 0.0, 0.5], y, 45.0, solid(Shape::Box, [0.03, 1.6, 0.66], 0.0, Inertia::PointMass, GLASS));
    part(d, at, on, &format!("{tag}Roof"), [-0.3, 0.0, 0.75], z, 0.0, solid(Shape::Box, [1.75, 1.64, 0.05], 0.0, Inertia::PointMass, paint));
    part(d, at, on, &format!("{tag}FrontBumper"), [2.25, 0.0, -0.2], z, 0.0, solid(Shape::Box, [0.12, 1.84, 0.18], 0.0, Inertia::PointMass, DARK));
    part(d, at, on, &format!("{tag}RearBumper"), [-2.25, 0.0, -0.2], z, 0.0, solid(Shape::Box, [0.12, 1.84, 0.18], 0.0, Inertia::PointMass, DARK));
    for (n, side) in [("Left", 0.62), ("Right", -0.62)] {
        part(d, at, on, &format!("{tag}Headlight{n}"), [2.25, side, 0.08], z, 0.0, light([0.98, 0.96, 0.8]));
        part(d, at, on, &format!("{tag}Taillight{n}"), [-2.25, side, 0.08], z, 0.0, light([0.85, 0.1, 0.1]));
    }
    for (k, (x, y)) in [(1.35, 0.85), (1.35, -0.85), (-1.35, 0.85), (-1.35, -0.85)].into_iter().enumerate() {
        let t = d.add_named(&format!("{tag}WheelPos{}", k + 1), BKind::Transform { t: [x, y, -0.45], axis: Axis::X, angle: 90.0 }, at.next());
        let wh = d.add_named(&format!("{tag}Wheel{}", k + 1), solid(Shape::Cylinder, [0.33, 0.22, 0.0], 0.0, Inertia::PointMass, BLACK), at.next());
        let hub = d.add_named(&format!("{tag}Hubcap{}", k + 1), solid(Shape::Cylinder, [0.19, 0.24, 0.0], 0.0, Inertia::PointMass, SILVER), at.next());
        d.wire(on, "F", t, "B");
        d.wire(t, "F", wh, "R");
        d.wire(t, "F", hub, "R");
    }
}

/// A road along x with the double-lane-change cones, its lane centre at `y0` (look only).
fn lane_change_road(d: &mut Diagram, at: &mut Places, w: u32, tag: &str, y0: f64) {
    let z = Axis::Z;
    part(d, at, w, &format!("{tag}Road"), [140.0, y0 + 1.75, -0.025], z, 0.0, solid(Shape::Box, [320.0, 9.0, 0.05], 0.0, Inertia::PointMass, ASPHALT));
    for (k, yl) in [(1, -1.75), (2, 1.75), (3, 5.25)] {
        let col = if k == 2 { [0.95, 0.8, 0.2] } else { WHITE };
        part(d, at, w, &format!("{tag}Line{k}"), [140.0, y0 + yl, 0.002], z, 0.0, solid(Shape::Box, [320.0, 0.12, 0.004], 0.0, Inertia::PointMass, col));
    }
    // the gates: in the right lane, in the left lane, back in the right lane
    let cone = || solid(Shape::Cylinder, [0.15, 0.6, 0.0], 0.0, Inertia::PointMass, ORANGE);
    let mut k = 0;
    for (x, yc) in [(5.0, 0.0), (15.0, 0.0), (62.0, LANE), (75.0, LANE), (135.0, 0.0), (150.0, 0.0)] {
        for side in [-1.3, 1.3] {
            k += 1;
            part(d, at, w, &format!("{tag}Cone{k}"), [x, y0 + yc + side, 0.3], z, 0.0, cone());
        }
    }
}

/// One car on its road: the planar joints, the body, the tyres and the wind (to be grouped by
/// [`group_car`] once wired). Returns its blocks' ids and (Steer, Wind, [y, vy, psi, r]): the inputs
/// Steer [rad] and Wind [N], the outputs y [m], vy [m/s], psi [rad], r [rad/s]. The tyre gains use the
/// model parameter `grip`.
fn tyre_car(d: &mut Diagram, w: u32, name: &str, y0: f64, paint: [f32; 3]) -> (Vec<u32>, u32, u32, Vec<u32>) {
    let first = d.next_id;
    let at = &mut Places { pos: [170.0, -60.0], k: 0 };
    lane_change_road(d, at, w, name, y0);
    let road = d.add_named(&format!("{name}_Start"), tr([0.0, y0, 0.78]), [170.0, 60.0]);
    let drive = d.add_named("Drive", BKind::Prismatic(JointSpec { v0: CAR_V, sense_q: false, ..JointSpec::new(Axis::X) }), [320.0, 60.0]);
    let lat = d.add_named("Lateral", BKind::Prismatic(JointSpec { actuated: true, sense_q: true, sense_v: true, ..JointSpec::new(Axis::Y) }), [470.0, 60.0]);
    let yaw = d.add_named("Yaw", BKind::Revolute(JointSpec { actuated: true, sense_q: true, sense_v: true, ..JointSpec::new(Axis::Z) }), [620.0, 60.0]);
    let body = d.add_named("Body", solid(Shape::Box, [4.5, 1.8, 0.55], CAR_M, Inertia::Custom([500.0, CAR_IZ, CAR_IZ]), paint), [770.0, 60.0]);
    d.wire(w, "F", road, "B");
    d.wire(road, "F", drive, "B");
    d.wire(drive, "F", lat, "B");
    d.wire(lat, "F", yaw, "B");
    d.wire(yaw, "F", body, "R");
    car_look(d, at, yaw, "", paint);
    // the tyres: slip angles, axle forces; the lateral force and the yaw moment
    let steer = d.add_named("Steer", BKind::Gain { k: 1.0 }, [40.0, 300.0]);
    unit(d, steer, "rad");
    let wind = d.add_named("Wind", BKind::Gain { k: 1.0 }, [40.0, 560.0]);
    unit(d, wind, "N");
    let yv = d.add_named("vy_over_v", BKind::Gain { k: 1.0 / CAR_V }, [200.0, 380.0]);
    let ra = d.add_named("a_r_over_v", BKind::Gain { k: CAR_A / CAR_V }, [200.0, 460.0]);
    let rb = d.add_named("b_r_over_v", BKind::Gain { k: CAR_B / CAR_V }, [200.0, 540.0]);
    let sf = d.add_named("Slip_front", BKind::Sum { signs: "+-+-".into() }, [360.0, 320.0]);
    let sr = d.add_named("Slip_rear", BKind::Sum { signs: "-++".into() }, [360.0, 480.0]);
    unit(d, sf, "rad");
    unit(d, sr, "rad");
    let ff = d.add_named("Tyre_front", BKind::Gain { k: CAR_CF }, [500.0, 320.0]);
    let fr = d.add_named("Tyre_rear", BKind::Gain { k: CAR_CR }, [500.0, 480.0]);
    unit(d, ff, "N");
    unit(d, fr, "N");
    for (id, c) in [(ff, "Cf"), (fr, "Cr")] {
        let v = if c == "Cf" { CAR_CF } else { CAR_CR };
        d.block_mut(id).unwrap().exprs.insert("Gain k".into(), format!("{v}*grip"));
    }
    let fa = d.add_named("a_Ff", BKind::Gain { k: CAR_A }, [640.0, 380.0]);
    let fb = d.add_named("b_Fr", BKind::Gain { k: CAR_B }, [640.0, 460.0]);
    let wd = d.add_named("dw_Fw", BKind::Gain { k: CAR_DW }, [640.0, 560.0]);
    let side = d.add_named("Side_force", BKind::Sum { signs: "+++".into() }, [780.0, 320.0]);
    let moment = d.add_named("Yaw_moment", BKind::Sum { signs: "+-+".into() }, [780.0, 460.0]);
    d.wire(lat, "v", yv, "u");
    d.wire(yaw, "w", ra, "u");
    d.wire(yaw, "w", rb, "u");
    d.wire(steer, "y", sf, "in1");
    d.wire(yv, "y", sf, "in2");
    d.wire(yaw, "q", sf, "in3");
    d.wire(ra, "y", sf, "in4");
    d.wire(yv, "y", sr, "in1");
    d.wire(yaw, "q", sr, "in2");
    d.wire(rb, "y", sr, "in3");
    d.wire(sf, "y", ff, "u");
    d.wire(sr, "y", fr, "u");
    d.wire(ff, "y", side, "in1");
    d.wire(fr, "y", side, "in2");
    d.wire(wind, "y", side, "in3");
    d.wire(ff, "y", fa, "u");
    d.wire(fr, "y", fb, "u");
    d.wire(wind, "y", wd, "u");
    d.wire(fa, "y", moment, "in1");
    d.wire(fb, "y", moment, "in2");
    d.wire(wd, "y", moment, "in3");
    d.wire(side, "y", lat, "f");
    d.wire(moment, "y", yaw, "t");
    // the outputs, named for the Scopes
    let mut outs = vec![];
    for (k, (n, src, port, u)) in [("y", lat, "p", "m"), ("vy", lat, "v", "m/s"), ("psi", yaw, "q", "rad"), ("r", yaw, "w", "rad/s")].into_iter().enumerate() {
        let o = d.add_named(n, BKind::Gain { k: 1.0 }, [920.0, 300.0 + 80.0 * k as f32]);
        unit(d, o, u);
        d.wire(src, port, o, "u");
        outs.push(o);
    }
    let ids: Vec<u32> = d.blocks.iter().filter(|b| b.id >= first).map(|b| b.id).collect();
    (ids, steer, wind, outs)
}

/// Group a wired car ([`tyre_car`]) into the masked subsystem `name`.
fn group_car(d: &mut Diagram, ids: &[u32], name: &str, pos: [f32; 2]) -> u32 {
    let sid = d.group(ids).expect("group the car");
    name_ports(d, sid, &[("Steer.u", "Steer"), ("Wind.u", "Wind"), ("y.y", "y"), ("vy.y", "vy"), ("psi.y", "psi"), ("r.y", "r")]);
    let b = d.block_mut(sid).unwrap();
    b.name = name.into();
    b.pos = pos;
    if let BKind::Subsystem { mask, .. } = &mut b.kind {
        *mask = Some(Mask {
            icon: "Car\n(MuJoCo)".into(),
            description: format!("A {CAR_M} kg car at {CAR_V} m/s (54 km/h) on its road with the lane-change cones. MuJoCo moves it in the \
                                  road plane (lateral slider, yaw hinge; I_z = {CAR_IZ} kg·m²); the tyres are linear: axle side force = grip × \
                                  cornering stiffness × slip angle (C_f = {CAR_CF} N/rad, C_r = {CAR_CR} N/rad, a = {CAR_A} m, b = {CAR_B} m). \
                                  The wind pushes sideways {CAR_DW} m ahead of the centre of mass. Inputs Steer [rad] and Wind [N]; outputs the \
                                  lateral position y [m] and speed vy [m/s], the heading psi [rad] and the yaw rate r [rad/s]. Ctrl+U looks under \
                                  the mask."),
            params: vec![],
        });
    }
    sid
}

/// A path signal: the lane change smoothed by 1/(τs + 1)², with the steps `ahead` seconds early.
fn lane_path(d: &mut Diagram, name: &str, ahead: f64, pos: [f32; 2]) -> u32 {
    let s1 = d.add_named(&format!("{name}_left"), BKind::Step { t0: LANE_T[0] - ahead, y0: 0.0, y1: LANE }, pos);
    let s2 = d.add_named(&format!("{name}_back"), BKind::Step { t0: LANE_T[1] - ahead, y0: 0.0, y1: -LANE }, [pos[0], pos[1] + 80.0]);
    let sum = d.add_named(&format!("{name}_steps"), BKind::Sum { signs: "++".into() }, [pos[0] + 130.0, pos[1] + 40.0]);
    let tau = PATH_TAU;
    let shape = d.add_named(&format!("{name}_shape"), BKind::TransferFcn { num: vec![1.0], den: vec![tau * tau, 2.0 * tau, 1.0] }, [pos[0] + 240.0, pos[1] + 30.0]);
    // a Gain carries the unit to the Scopes (a Transfer Fcn's output has none)
    let out = d.add_named(name, BKind::Gain { k: 1.0 }, [pos[0] + 370.0, pos[1] + 30.0]);
    unit(d, out, "m");
    d.wire(s1, "y", sum, "in1");
    d.wire(s2, "y", sum, "in2");
    d.wire(sum, "y", shape, "u");
    d.wire(shape, "y", out, "u");
    out
}

/// The two cars through a double lane change on a wet road in a side gust: plain MPC and tube MPC.
pub fn car_lane_change_mpc() -> Diagram {
    let mut d = Diagram { stop_time: 16.0, timestep: 0.005, ..Default::default() };
    d.params = vec![
        MaskParam { name: "grip".into(), prompt: "Road grip (1 dry, 0.5 wet)".into(), unit: String::new(), value: 0.5, targets: vec![], expr: String::new() },
        MaskParam { name: "wind".into(), prompt: "Side gust from t = 9 s".into(), unit: "N".into(), value: 3000.0, targets: vec![], expr: String::new() },
    ];
    let w = d.add(BKind::World, [30.0, 60.0]);
    let (ids1, st1, wi1, o1) = tyre_car(&mut d, w, "Car_MPC", 0.0, NAVY);
    let (ids2, st2, wi2, o2) = tyre_car(&mut d, w, "Car_tube", -10.0, [0.1, 0.5, 0.35]);
    let path = lane_path(&mut d, "Path", 0.0, [520.0, 640.0]);
    let ahead = lane_path(&mut d, "Path_ahead", PREVIEW, [40.0, 160.0]);
    let gust = d.add_named("Side_gust", BKind::Step { t0: 9.0, y0: 0.0, y1: 3000.0 }, [40.0, 560.0]);
    unit(&mut d, gust, "N");
    d.block_mut(gust).unwrap().exprs.insert("Final value".into(), "wind".into());
    let (a, b) = car_model();
    let spec = |tube: bool| StateMpcSpec { a: a.clone(), b: b.clone(), ts: 0.05, np: 30, nc: 10, q: vec![10.0, 0.5, 5.0, 0.5], r: 5.0, rd: 20.0,
                                          lo: -CAR_STEER, hi: CAR_STEER, tube, margin: CAR_TIGHT, rho: 0.1 };
    let m1 = d.add_named("MPC", BKind::StateMpc(spec(false)), [420.0, 150.0]);
    let m2 = d.add_named("Tube_MPC", BKind::StateMpc(spec(true)), [420.0, 450.0]);
    for (m, st, wi, o) in [(m1, st1, wi1, &o1), (m2, st2, wi2, &o2)] {
        d.wire(ahead, "y", m, "ref");
        for (k, x) in o.iter().enumerate() {
            d.wire(*x, "y", m, &format!("x{}", k + 1));
        }
        d.wire(m, "y", st, "u");
        d.wire(gust, "y", wi, "u");
    }
    // what to watch: the lateral positions and the path; the tracking errors and the steering
    let s1 = d.add_named("Off_path_MPC", BKind::Sum { signs: "+-".into() }, [880.0, 200.0]);
    let s2 = d.add_named("Off_path_tube", BKind::Sum { signs: "+-".into() }, [880.0, 500.0]);
    let e1 = d.add_named("Error_MPC", BKind::Gain { k: 1.0 }, [980.0, 200.0]);
    let e2 = d.add_named("Error_tube", BKind::Gain { k: 1.0 }, [980.0, 500.0]);
    d.wire(s1, "y", e1, "u");
    d.wire(s2, "y", e2, "u");
    let d1 = d.add_named("Steer_MPC", BKind::Gain { k: 180.0 / std::f64::consts::PI }, [880.0, 120.0]);
    let d2 = d.add_named("Steer_tube", BKind::Gain { k: 180.0 / std::f64::consts::PI }, [880.0, 420.0]);
    for id in [e1, e2] {
        unit(&mut d, id, "m");
    }
    for id in [d1, d2] {
        unit(&mut d, id, "°");
    }
    let y1 = d.add_named("y_MPC", BKind::Gain { k: 1.0 }, [880.0, 280.0]);
    let y2 = d.add_named("y_tube", BKind::Gain { k: 1.0 }, [880.0, 580.0]);
    unit(&mut d, y1, "m");
    unit(&mut d, y2, "m");
    d.wire(o1[0], "y", y1, "u");
    d.wire(o2[0], "y", y2, "u");
    d.wire(o1[0], "y", s1, "in1");
    d.wire(path, "y", s1, "in2");
    d.wire(o2[0], "y", s2, "in1");
    d.wire(path, "y", s2, "in2");
    d.wire(m1, "y", d1, "u");
    d.wire(m2, "y", d2, "u");
    let sc1 = d.add_named("Lane_position", BKind::Scope { n: 3 }, [1060.0, 200.0]);
    d.wire(path, "y", sc1, "in1");
    d.wire(y1, "y", sc1, "in2");
    d.wire(y2, "y", sc1, "in3");
    let sc2 = d.add_named("Error_and_steering", BKind::Scope { n: 4 }, [1060.0, 440.0]);
    d.wire(e1, "y", sc2, "in1");
    d.wire(e2, "y", sc2, "in2");
    d.wire(d1, "y", sc2, "in3");
    d.wire(d2, "y", sc2, "in4");
    group_car(&mut d, &ids1, "Car_MPC", [780.0, 170.0]);
    group_car(&mut d, &ids2, "Car_tube", [780.0, 450.0]);
    // the loop in two rows (MPC → car), the path above and below, what to watch on the right
    d.block_mut(w).unwrap().pos = [600.0, 330.0];
    place(&mut d, &[("MPC", [560.0, 170.0]), ("Tube_MPC", [560.0, 450.0]), ("Side_gust", [400.0, 330.0]),
                    ("Steer_MPC", [1000.0, 90.0]), ("Off_path_MPC", [1000.0, 190.0]), ("Error_MPC", [1120.0, 190.0]), ("y_MPC", [1120.0, 270.0]),
                    ("Steer_tube", [1000.0, 370.0]), ("Off_path_tube", [1000.0, 470.0]), ("Error_tube", [1120.0, 470.0]), ("y_tube", [1120.0, 550.0]),
                    ("Lane_position", [1290.0, 250.0]), ("Error_and_steering", [1290.0, 420.0])]);
    d.card = card("Two identical cars drive a double lane change at 54 km/h (3.5 m to the left at t = 1.5 s, back at 6 s) on a wet road \
                   (grip 0.5: half the tyres' cornering stiffness), and a 3 kN side gust hits both at t = 9 s. The left car steers with \
                   plain MPC, the right one with tube MPC; both plan with the same dry-road bicycle model, see the path 0.4 s ahead, and \
                   may steer at most ±10°.",
                  "The model parameters grip and wind (Model settings: click the background); the MPC blocks' weights, horizons and \
                   limits; Tube MPC's tightening and feedback factor ρ.",
                  "Lane_position: the path and both cars [m]; Error_and_steering: each car's distance from the path [m] and its \
                   steering [deg]. The 3-D view follows the cars and their cones.",
                  "On a dry road with no wind (grip 1, wind 0) the two cars drive alike (RMS distance from the path 0.035 m). On the \
                   wet road both stay within 0.11 m of the path through the lane change. Then the gust: the MPC car drifts 0.12 m off the \
                   path and stays 0.117 m off (its model knows no wind, and MPC has no integral action); tube MPC's feedback −K(x − z) \
                   halves that (at most 0.064 m, 0.063 m at the end). Over the whole run: RMS 0.077 m (MPC) against 0.047 m (tube MPC). \
                   Both steer at most 6.9°.");
    d.apply_params();
    d
}

/// The Scope's traces in one group per unit, in port order (one stacked plot each, audit 2026-12-11 #2).
/// A trace with no unit (a setpoint typed as a number) joins the first group that has a unit.
pub fn scope_unit_groups(units: &[&str]) -> Vec<Vec<usize>> {
    let mut keys: Vec<&str> = vec![];
    let mut groups: Vec<Vec<usize>> = vec![];
    let first = units.iter().copied().find(|u| !u.is_empty()).unwrap_or("");
    for (i, u) in units.iter().copied().enumerate() {
        let k = if u.is_empty() { first } else { u };
        match keys.iter().position(|x| *x == k) {
            Some(j) => groups[j].push(i),
            None => {
                keys.push(k);
                groups.push(vec![i]);
            }
        }
    }
    groups
}

/// A diagram as Julia code that runs without the app (File ▸ Export as Julia code…).
pub struct JuliaProgram {
    /// `<name>.xml`: the mechanism (MuJoCo MJCF) from the MuJoCo blocks
    pub xml: String,
    /// `<name>_controller.jl`: the signal blocks as a KinetusLab.jl controller ([`Diagram::julia_controller`])
    pub controller: String,
    /// `<name>.jl`: load both, simulate over the stop time, and plot every Scope as the Scopes window does
    pub script: String,
    /// the Julia Function blocks (flattened name, inputs, outputs) and the file the controller includes
    /// for each: the caller copies their code there
    pub code: Vec<(String, u8, u8, String)>,
}

/// The diagram as a Julia program named `name` (files `<name>.xml`, `<name>_controller.jl`,
/// `<name>.jl`); `project`: the Julia project to run it with, named in the script's header.
pub fn julia_program(d: &Diagram, name: &str, project: Option<&str>) -> Result<JuliaProgram, String> {
    use crate::plotfig::{jl_label, jl_str};
    let mut d = d.clone();
    d.apply_params();
    let ph = d.physics(name).map_err(|e| e.iter().map(|i| i.msg.clone()).collect::<Vec<_>>().join("; "))?;
    let controller = d.julia_controller(name)?;
    // the Scopes and their signals (names, units, references): a run of two steps tells them
    let mut probe = d.clone();
    probe.stop_time = 2.0 * d.timestep;
    // (a model with a Julia Function block does not simulate here: its Scopes as the diagram has them)
    let scopes = probe.simulate(name).map(|o| o.scopes).unwrap_or_else(|_| probe.empty_scopes());
    let (flat, _) = d.flatten();
    let code: Vec<(String, u8, u8, String)> = flat.blocks.iter().filter_map(|b| match b.kind {
        BKind::JuliaFcn { n_in, n_out } => Some((b.name.clone(), n_in, n_out, julia_fcn_file(name, &b.name))),
        _ => None,
    }).collect();
    let mut s = String::new();
    s += &format!("# {name}: a KinetusLab model as Julia code (KinetusLab {}).\n", env!("CARGO_PKG_VERSION"));
    s += "# It runs without the KinetusLab program: only the Julia package KinetusLab.jl, and GLMakie for the plots.\n";
    s += &format!("#   {name}.xml             the mechanism (MuJoCo MJCF), from the diagram's MuJoCo blocks\n");
    s += &format!("#   {name}_controller.jl   the signal blocks (sources, controllers, the Scopes' signals) in Julia\n");
    for c in &code {
        s += &format!("#   {}   the code of the Julia Function block {}\n", c.3, c.0);
    }
    s += &format!("#   {name}.jl              this script: simulate, then plot each Scope as KinetusLab does\n");
    s += "# The run is the same as ▶ Run in KinetusLab: the same physics step, the controller evaluated every step.\n";
    if d.params.iter().any(|p| p.expr.trim().is_empty()) {
        s += "# The model parameters are make's keywords: change them in `params` below (the mechanism and the\n";
        s += "# controller follow, as in KinetusLab).\n";
    }
    s += "# Run it: open it in Julia Editor and press F5";
    match project {
        Some(_) => s += &format!(", or from a terminal in this folder:\n#   julia --project=. {name}.jl\n# Project.toml and Manifest.toml here pin the package versions it was made with (GLMakie, …), and\n# KinetusLab.jl/ is a copy of the package (with the MuJoCo library in KinetusLab.jl/lib), so the folder\n# runs the same later and on another PC. There, once: julia --project=. -e \"using Pkg; Pkg.instantiate()\"\n# (it downloads GLMakie and what it needs; nothing else). The Manifest was written by the Julia version in its\n# julia_version line: with another version use Pkg.resolve() instead of Pkg.instantiate(). The first run in a\n# new folder precompiles KinetusLab.jl (about a minute).\n\n"),
        None => s += ".\n\n",
    }
    s += "using KinetusLab\n\n";
    s += "## The model and its controller\n";
    s += &format!("m = load_model(joinpath(@__DIR__, {}))\n", jl_str(&format!("{name}.xml")));
    s += "p = Plant(m)\n";
    s += &format!("T = {:?}              # stop time [s]\n", d.stop_time);
    s += "Ts = m.timestep        # the physics time step h [s]: the controller runs every step\n";
    s += &format!("make = include(joinpath(@__DIR__, {}))\n", jl_str(&format!("{name}_controller.jl")));
    let free: Vec<&MaskParam> = d.params.iter().filter(|p| p.expr.trim().is_empty()).collect();
    if free.is_empty() {
        s += "ctrl, qpos0, qvel0 = make(p, Ts)\n\n";
    } else {
        s += "# the model parameters (Model settings in KinetusLab): change them here\n";
        let w = free.iter().map(|p| p.name.chars().count()).max().unwrap_or(1);
        s += "params = (\n";
        for p in &free {
            let unit = if p.unit.is_empty() { String::new() } else { format!(" [{}]", p.unit) };
            let what = if p.prompt.is_empty() || p.prompt == p.name { String::new() } else { format!(" {}", p.prompt) };
            s += &format!("    {:<w$} = {},{}\n", p.name, jf(p.value), if what.is_empty() && unit.is_empty() { String::new() } else { format!("    #{what}{unit}") });
        }
        s += ")\n";
        s += "ctrl, qpos0, qvel0 = make(p, Ts; params...)   # also sets the plant's mechanism to these values\n\n";
    }
    s += "## Simulate, recording the Scopes' signals at every step\n";
    s += "rec = Vector{Float64}[]\n";
    s += "r = simulate(p, ctrl; T = T, Ts = Ts, qpos = qpos0, qvel = qvel0,\n             record = (t, y, u) -> push!(rec, copy(ctrl.probes)))\n";
    s += "t = r.t[1:length(rec)]\n";
    s += "S = isempty(rec) ? zeros(length(t), 0) : permutedims(reduce(hcat, rec))   # a column per signal (ctrl.probe_names)\n";
    s += "sig(name) = S[:, findfirst(==(name), ctrl.probe_names)]\n";
    s += "println(\"Simulated \", T, \" s in \", length(t), \" steps. Scope signals: \", join(ctrl.probe_names, \", \"))\n\n";
    s += "## Plots: each Scope in its own window, one axis per unit (as KinetusLab's Scopes window)\n";
    if scopes.is_empty() {
        s += "# (the model has no Scope: plot r.qpos, the joint positions, for example lines(t, r.qpos[1:length(t), 1]))\n";
        return Ok(JuliaProgram { xml: ph.xml, controller, script: s, code });
    }
    s += "using GLMakie\nset_theme!(theme_latexfonts())\nfigs = Dict{String, Figure}()\n";
    for (k, sc) in scopes.iter().enumerate() {
        let groups = scope_unit_groups(&sc.traces.iter().map(|t| t.1.as_str()).collect::<Vec<_>>());
        s += &format!("\n# Scope {}\nfig = Figure(size = (840, {}))\n", jl_str(&sc.name), 120 + 200 * groups.len());
        for (gi, g) in groups.iter().enumerate() {
            let unit = g.iter().map(|i| sc.traces[*i].1.as_str()).find(|u| !u.is_empty()).unwrap_or("");
            let last = gi + 1 == groups.len();
            // titles, axis labels and legends in LaTeX (plotfig::tex_label): Error_MPC → Error with MPC as a subscript
            let title = if gi == 0 { format!(", title = {}", jl_label(&sc.name)) } else { String::new() };
            let ylabel = if unit.is_empty() { String::new() } else { format!(", ylabel = {}", jl_str(&format!("[{unit}]"))) };
            let xlabel = if last { format!(", xlabel = {}", jl_label("t [s]")) } else { String::new() };
            s += &format!("ax{} = Axis(fig[{}, 1]{title}{ylabel}{xlabel})\n", gi + 1, gi + 1);
            // the Scopes' style rule (trace_style): one colour per signal, the first reference
            // black, dashed lines for references only; then what Edit plot set for the signal (its
            // name in the legend, line style, width and colour)
            let st = d.scope_styles.get(&sc.name).cloned().unwrap_or_default();
            for &i in g {
                let (n, u, _) = &sc.traces[i];
                let ts = st.traces.get(n).cloned().unwrap_or_default();
                let shown = if ts.label.is_empty() { n.clone() } else { ts.label.clone() };
                let label = if u.is_empty() { shown } else { format!("{shown} [{u}]") };
                let (c, dd) = trace_style(&sc.reference, i, 7);
                let colour = match ts.colour {
                    Some(rgb) => format!("RGBf({:.3}, {:.3}, {:.3})", rgb[0] as f64 / 255.0, rgb[1] as f64 / 255.0, rgb[2] as f64 / 255.0),
                    None => c.map_or(":black".to_string(), |k| format!("Makie.wong_colors()[{}]", k + 1)),
                };
                let dash = match if ts.dash == 0 { dd } else { ts.dash } {
                    2 => ", linestyle = :dash", 3 => ", linestyle = :dot", 4 => ", linestyle = :dashdot", _ => "" };
                let w = st.width_of(n, 0.0);
                let width = if w > 0.0 { format!(", linewidth = {}", (w * 10.0).round() / 10.0) } else { String::new() };
                s += &format!("lines!(ax{}, t, sig({}), label = {}, color = {colour}{dash}{width})\n", gi + 1, jl_str(n), jl_label(&label));
            }
            s += &format!("xlims!(ax{0}, 0, T)\nLegend(fig[{0}, 2], ax{0}, framevisible = false)   # beside the plot: never over the data\n", gi + 1);
            if !last {
                s += &format!("hidexdecorations!(ax{}, grid = false, ticks = false)\n", gi + 1);
            }
        }
        if groups.len() > 1 {
            let axes: Vec<String> = (1..=groups.len()).map(|i| format!("ax{i}")).collect();
            s += &format!("linkxaxes!({})\n", axes.join(", "));
        }
        s += &format!("figs[{}] = fig\n", jl_str(&sc.name));
        s += &format!("display(GLMakie.Screen(), fig){}\n", if k == 0 { "   # a window per Scope" } else { "" });
    }
    s += "\n## Save the figures as vector PDF next to this script: uncomment\n";
    s += "# (CairoMakie is not in this folder's environment: add it once with  using Pkg; Pkg.add(\"CairoMakie\"))\n";
    s += "# using CairoMakie\n# for (n, f) in figs\n#     save(joinpath(@__DIR__, n * \".pdf\"), f; backend = CairoMakie)\n# end\n";
    Ok(JuliaProgram { xml: ph.xml, controller, script: s, code })
}

/// The Julia environment of an exported folder: the Project.toml and Manifest.toml of the KinetusLab.jl
/// environment `project` (the examples), with every local package path pointing into a copy of
/// KinetusLab.jl inside the folder ("KinetusLab.jl", "KinetusLab.jl/compat/MuJoCoLab"), so the folder
/// runs on any PC (Dyad review M2). `package` is the KinetusLab.jl folder to copy there.
#[derive(Clone, Debug)]
pub struct JuliaEnv {
    pub project: String,
    pub manifest: String,
    pub package: Option<std::path::PathBuf>,
}

/// The folder an exported program carries its own copy of KinetusLab.jl in.
pub const VENDORED_PKG: &str = "KinetusLab.jl";

pub fn julia_env(project: &std::path::Path) -> Option<JuliaEnv> {
    let proj = std::fs::read_to_string(project.join("Project.toml")).ok()?;
    let man = std::fs::read_to_string(project.join("Manifest.toml")).ok()?;
    let abs_of = |p: &str| -> std::path::PathBuf {
        let a = if std::path::Path::new(p).is_absolute() { std::path::PathBuf::from(p) } else { project.join(p) };
        let a = std::fs::canonicalize(&a).unwrap_or(a).display().to_string().replace('\\', "/");
        std::path::PathBuf::from(a.strip_prefix("//?/").unwrap_or(&a).to_string())
    };
    let paths_in = |text: &str| -> Vec<String> {
        text.lines().filter_map(|l| {
            let s = l.find("path = \"")? + "path = \"".len();
            Some(l[s..s + l[s..].find('"')?].to_string())
        }).collect()
    };
    // the package root: the shortest local path (the others, like compat/MuJoCoLab, are inside it)
    let all: Vec<std::path::PathBuf> = paths_in(&proj).iter().chain(&paths_in(&man)).map(|p| abs_of(p)).collect();
    let root = all.iter().min_by_key(|p| p.as_os_str().len()).cloned();
    let fix = |text: String| -> String {
        let mut out = String::with_capacity(text.len());
        for line in text.split_inclusive('\n') {
            let Some(i) = line.find("path = \"") else { out.push_str(line); continue };
            let start = i + "path = \"".len();
            let Some(len) = line[start..].find('"') else { out.push_str(line); continue };
            let abs = abs_of(&line[start..start + len]);
            let rel = root.as_ref().and_then(|r| abs.strip_prefix(r).ok()).map(|rest| {
                let rest = rest.display().to_string().replace('\\', "/");
                if rest.is_empty() { VENDORED_PKG.to_string() } else { format!("{VENDORED_PKG}/{rest}") }
            });
            out.push_str(&line[..start]);
            out.push_str(&rel.unwrap_or_else(|| abs.display().to_string()));
            out.push_str(&line[start + len..]);
        }
        out
    };
    // the hash of the original Project.toml no longer matches (the paths changed): without it Pkg
    // does not call the Manifest stale
    let man: String = man.split_inclusive('\n').filter(|l| !l.starts_with("project_hash = ")).collect();
    let (proj, man) = trim_env(&proj, &man, EXPORT_DEPS);
    Some(JuliaEnv { project: fix(proj), manifest: fix(man), package: root })
}

/// The packages an exported script uses: the simulation and its plots (Dyad retest N7: the editor's
/// environment also has CairoMakie, ControlSystemsBase, JuliaInterpreter and the MuJoCoLab shim, which
/// cost a download and a precompile on another PC for nothing).
pub const EXPORT_DEPS: &[&str] = &["KinetusLab", "GLMakie"];

/// `project` and `manifest` (Pkg's TOML, manifest format 2) cut down to the packages `keep` and what
/// they need: the [deps] and [sources] lines of the others go, and the manifest keeps the dependency
/// closure. Without a manifest entry for a kept name, both come back unchanged.
pub fn trim_env(project: &str, manifest: &str, keep: &[&str]) -> (String, String) {
    // the manifest's entries: name → (its text, the names it depends on)
    let mut head = String::new();
    let mut entries: Vec<(String, String, Vec<String>)> = vec![];
    for line in manifest.split_inclusive('\n') {
        if let Some(name) = line.trim_end().strip_prefix("[[deps.").and_then(|r| r.strip_suffix("]]")) {
            entries.push((name.to_string(), String::new(), vec![]));
        }
        match entries.last_mut() {
            None => head.push_str(line),
            Some(e) => {
                if let Some(list) = line.trim().strip_prefix("deps = [").and_then(|r| r.strip_suffix(']')) {
                    e.2.extend(list.split(',').map(|s| s.trim().trim_matches('"').to_string()).filter(|s| !s.is_empty()));
                }
                e.1.push_str(line);
            }
        }
    }
    if keep.iter().any(|k| !entries.iter().any(|e| e.0 == *k)) {
        return (project.to_string(), manifest.to_string());
    }
    let mut need: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    let mut todo: Vec<String> = keep.iter().map(|s| s.to_string()).collect();
    while let Some(n) = todo.pop() {
        if need.insert(n.clone()) {
            for e in entries.iter().filter(|e| e.0 == n) {
                todo.extend(e.2.iter().filter(|d| !need.contains(*d)).cloned());
            }
        }
    }
    // a weak dependency that is not kept: Pkg still needs its uuid, so the entry's weakdeps list
    // becomes Pkg's table form (name = uuid), as Pkg writes it for a weak dependency it did not install
    let uuid_of = |n: &str| entries.iter().find(|e| e.0 == n).and_then(|e| e.1.lines()
        .find_map(|l| l.trim().strip_prefix("uuid = \"").and_then(|r| r.strip_suffix('"')).map(str::to_string)));
    let mut man = head;
    for e in entries.iter().filter(|e| need.contains(&e.0)) {
        let weak: Vec<String> = e.1.lines().find_map(|l| l.trim().strip_prefix("weakdeps = [").and_then(|r| r.strip_suffix(']')))
            .map(|list| list.split(',').map(|s| s.trim().trim_matches('"').to_string()).filter(|s| !s.is_empty()).collect())
            .unwrap_or_default();
        let ids: Option<Vec<(String, String)>> = weak.iter().map(|w| uuid_of(w).map(|u| (w.clone(), u))).collect();
        match ids {
            Some(ids) if weak.iter().any(|w| !need.contains(w)) => {
                let body: String = e.1.split_inclusive('\n').filter(|l| !l.trim().starts_with("weakdeps = [")).collect();
                let end = body.trim_end().len();
                man.push_str(&body[..end]);
                man.push_str(&format!("\n\n    [deps.{}.weakdeps]\n", e.0));
                for (w, u) in ids {
                    man.push_str(&format!("    {w} = \"{u}\"\n"));
                }
                man.push('\n');
            }
            _ => man.push_str(&e.1),
        }
    }
    // the project: in [deps] and [sources], only the kept names
    let mut proj = String::new();
    let mut section = String::new();
    for line in project.split_inclusive('\n') {
        let t = line.trim();
        if t.starts_with('[') {
            section = t.to_string();
        } else if section == "[deps]" || section == "[sources]" {
            let name = t.split('=').next().unwrap_or("").trim();
            if !name.is_empty() && !keep.contains(&name) {
                continue;
            }
        }
        proj.push_str(line);
    }
    (proj, man)
}

/// Write the environment into the exported folder `dir`: Project.toml, Manifest.toml and the copy of
/// KinetusLab.jl (its Project.toml, src, ext, compat and licences; not its tests, docs or examples),
/// with the MuJoCo library `mujoco` and its licence in `KinetusLab.jl/lib`, where the package looks
/// first after MUJOCO_LIB/MUJOCO_DIR. An older copy in the folder is replaced.
pub fn write_julia_env(env: &JuliaEnv, dir: &std::path::Path, mujoco: Option<&std::path::Path>) -> std::io::Result<()> {
    fn copy_tree(from: &std::path::Path, to: &std::path::Path) -> std::io::Result<()> {
        std::fs::create_dir_all(to)?;
        for e in std::fs::read_dir(from)? {
            let e = e?;
            let t = to.join(e.file_name());
            if e.file_type()?.is_dir() { copy_tree(&e.path(), &t)?; } else { std::fs::copy(e.path(), t)?; }
        }
        Ok(())
    }
    std::fs::write(dir.join("Project.toml"), &env.project)?;
    std::fs::write(dir.join("Manifest.toml"), &env.manifest)?;
    let Some(root) = &env.package else { return Ok(()) };
    let pkg = dir.join(VENDORED_PKG);
    for sub in ["src", "ext", "compat", "lib"] {
        if pkg.join(sub).is_dir() {
            std::fs::remove_dir_all(pkg.join(sub))?;
        }
    }
    std::fs::create_dir_all(&pkg)?;
    for f in ["Project.toml", "LICENSE", "LICENSE-docs.md", "README.md"] {
        if root.join(f).is_file() {
            std::fs::copy(root.join(f), pkg.join(f))?;
        }
    }
    for sub in ["src", "ext", "compat"] {
        if root.join(sub).is_dir() {
            copy_tree(&root.join(sub), &pkg.join(sub))?;
        }
    }
    if let Some(lib) = mujoco.filter(|l| l.is_file()) {
        let ld = pkg.join("lib");
        std::fs::create_dir_all(&ld)?;
        std::fs::copy(lib, ld.join(lib.file_name().unwrap_or_default()))?;
        // MuJoCo's licence: in the app's licenses folder, beside the library (the release's bin/..),
        // or in the release this program was built with
        let dirl = lib.parent().unwrap_or(std::path::Path::new("."));
        let cands = [dirl.join("licenses").join("MuJoCo-LICENSE.txt"), dirl.join("..").join("LICENSE"), dirl.join("LICENSE"),
                     std::path::Path::new(env!("MUJOCO_DIR")).join("LICENSE")];
        if let Some(l) = cands.iter().find(|p| p.is_file()) {
            std::fs::copy(l, ld.join("MuJoCo-LICENSE.txt"))?;
        }
    }
    Ok(())
}

/// Every model the start page (New / Examples) offers, by section: (section, name, model).
/// The other lists (examples, labs, templates) keep their order for the test hooks.
/// Whether two diagrams have the same blocks, names, places, sizes and wires, here and inside every
/// subsystem; their values may differ. A read-only example or lab may change only its values.
pub fn same_structure(a: &Diagram, b: &Diagram) -> bool {
    a.wires == b.wires
        && a.blocks.len() == b.blocks.len()
        && a.blocks.iter().zip(&b.blocks).all(|(x, y)| {
            x.id == y.id && x.name == y.name && x.pos == y.pos && x.flip == y.flip && x.size == y.size
                && std::mem::discriminant(&x.kind) == std::mem::discriminant(&y.kind)
                && match (&x.kind, &y.kind) {
                    (BKind::Subsystem { inner: i, .. }, BKind::Subsystem { inner: j, .. }) => same_structure(i, j),
                    _ => true,
                }
        })
}

// =====================================================================================
// Arduino (Connected IO): the model runs on the PC and reads and writes a real board's pins (▶ Run only;
// tests/arduino.rs runs them on the pretend board)
// =====================================================================================

/// The board's own LED blinks at 1 Hz (Digital Output D13) while A0 is read and shown in volts.
pub fn arduino_blink_knob() -> Diagram {
    let mut d = Diagram { stop_time: 20.0, timestep: 0.001, ..Default::default() };
    d.arduino.ts = 0.01;
    let blink = d.add_named("Blink", BKind::SigGen { wave: Wave::Square, amp: 0.5, freq: 1.0, bias: 0.5 }, [40.0, 60.0]);
    let led = d.add_named("LED_D13", BKind::ArduinoDigitalOut { pin: 13 }, [240.0, 60.0]);
    let knob = d.add_named("Knob_A0", BKind::ArduinoAnalogIn { pin: 0 }, [40.0, 200.0]);
    let volts = d.add_named("ToVolts", BKind::Gain { k: 5.0 / 1023.0 }, [240.0, 200.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [440.0, 120.0]);
    let disp = d.add_named("Volts", BKind::Display { digits: 3 }, [440.0, 260.0]);
    d.wire(blink, "y", led, "u");
    d.wire(blink, "y", sc, "in1");
    d.wire(knob, "y", volts, "u");
    d.wire(volts, "y", sc, "in2");
    d.wire(volts, "y", disp, "u");
    d.card = card("Talk to a real Arduino: blink the board's LED and read a voltage on A0, every Ts = 10 ms, in real time.",
                  "The Blink frequency (try 5 Hz); Ts in Model settings ▸ Arduino (try 100 ms and watch the steps). \
                   Turn the knob: a potentiometer with its ends on 5V and GND and its middle pin on A0.",
                  "The LED marked L on the board; the Display Volts shows the A0 voltage as it changes; the Scope: the \
                   LED signal (0 or 1) and the A0 voltage [V].",
                  "Needs a board with the KinetusLab IO sketch (Model settings ▸ ⬆ Upload the sketch to the board). \
                   The LED is on for 0.5 s and off for 0.5 s. A0 reads 0 … 1023 for 0 … 5 V, so ToVolts = 5/1023; \
                   with nothing on A0 the reading drifts (a floating pin). ■ Stop ends the run; the LED goes off.");
    d
}

/// A potentiometer on A0 sets the brightness of an LED on ~9 (PWM): the shortest path from an input to an
/// output.
pub fn arduino_dim_led() -> Diagram {
    let mut d = Diagram { stop_time: 30.0, timestep: 0.001, ..Default::default() };
    d.arduino.ts = 0.01;
    let knob = d.add_named("Knob_A0", BKind::ArduinoAnalogIn { pin: 0 }, [40.0, 60.0]);
    let duty = d.add_named("ToDuty", BKind::Gain { k: 255.0 / 1023.0 }, [220.0, 60.0]);
    let led = d.add_named("LED_D9", BKind::ArduinoPwm { pin: 9 }, [440.0, 60.0]);
    let disp = d.add_named("Duty", BKind::Display { digits: 3 }, [440.0, 170.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [440.0, 280.0]);
    d.wire(knob, "y", duty, "u");
    d.wire(duty, "y", led, "u");
    d.wire(duty, "y", disp, "u");
    d.wire(knob, "y", sc, "in1");
    d.wire(duty, "y", sc, "in2");
    d.card = card("From an input to an output: a knob on A0 sets the brightness of an LED on pin ~9, every Ts = 10 ms.",
                  "Turn the knob. Then change ToDuty: −255/1023 needs an offset (add a Constant 255 and a Sum) to make the \
                   knob work the other way round; Ts in Model settings ▸ Arduino (try 200 ms and feel the delay).",
                  "The LED; the Display Duty (0 … 255); the Scope: the reading of A0 (0 … 1023) and the duty.",
                  "Wiring: a potentiometer with its ends on 5V and GND and its middle pin on A0; an LED from ~9 through \
                   a 220 Ω resistor to GND (the LED's long leg towards ~9). ToDuty = 255/1023 maps the full turn of the \
                   knob to the full duty: half a turn gives about 128, so the pin is at 5 V half of the time. PWM \
                   switches the pin fast between 0 and 5 V and the eye sees the average.");
    d
}

/// A capacitor charged through a resistor from a digital pin: the measured voltage beside the
/// first-order model 5/(RC s + 1).
pub fn arduino_rc_circuit() -> Diagram {
    let mut d = Diagram { stop_time: 8.0, timestep: 0.001, ..Default::default() };
    d.arduino.ts = 0.01;
    let step = d.add_named("Step", BKind::Step { t0: 1.0, y0: 0.0, y1: 1.0 }, [40.0, 120.0]);
    let pin = d.add_named("Charge_D8", BKind::ArduinoDigitalOut { pin: 8 }, [240.0, 50.0]);
    let model = d.add_named("Model", BKind::TransferFcn { num: vec![5.0], den: vec![1.0, 1.0] }, [240.0, 160.0]);
    let a0 = d.add_named("Capacitor_A0", BKind::ArduinoAnalogIn { pin: 0 }, [40.0, 290.0]);
    let volts = d.add_named("Measured", BKind::Gain { k: 5.0 / 1023.0 }, [240.0, 290.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [470.0, 210.0]);
    d.wire(step, "y", pin, "u");
    d.wire(step, "y", model, "u");
    d.wire(a0, "y", volts, "u");
    d.wire(model, "y", sc, "in1");
    d.wire(volts, "y", sc, "in2");
    d.card = card("Compare a model with the real thing: a capacitor charges through a resistor, and its measured voltage \
                   is plotted beside the first-order model 5/(RC s + 1).",
                  "The Model's denominator [RC, 1]: change RC until the model lies on the measurement, and you have \
                   identified the time constant. Then swap R or C and predict the new curve before you run.",
                  "The Scope: the model and the measured voltage [V]. Read the time constant where the voltage reaches \
                   63 % of 5 V, 3.16 V: with RC = 1 s that is 1 s after the step.",
                  "Wiring: pin 8 → R = 10 kΩ → A0, and C = 100 µF from A0 to GND (an electrolytic capacitor's \
                   − stripe to GND). τ = RC = 10 kΩ · 100 µF = 1 s, so v = 5(1 − e^(−(t − 1)/τ)) after the step at 1 s: 3.16 V \
                   at 2 s, 4.75 V at 4 s. Real capacitors are often 20 % off, so expect the curves to differ until you \
                   correct RC. Pin 8 goes LOW when the run ends and empties the capacitor: wait about 5 s before the next run.");
    d
}

/// The speed of a DC motor with an encoder held by a PI controller that drives its PWM duty.
pub fn arduino_motor_speed() -> Diagram {
    let mut d = Diagram { stop_time: 4.0, timestep: 0.001, ..Default::default() };
    d.arduino.ts = 0.01;
    let r = d.add_named("Setpoint", BKind::Step { t0: 0.5, y0: 0.0, y1: 15.0 }, [40.0, 60.0]);
    let e = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [180.0, 60.0]);
    let c = d.add_named("PI", BKind::Pid { kp: 8.5, ki: 85.0, kd: 0.0, n: 100.0, lo: 0.0, hi: 255.0 }, [300.0, 60.0]);
    let pwm = d.add_named("Motor_PWM", BKind::ArduinoPwm { pin: 9 }, [480.0, 60.0]);
    let sd = d.add_named("Duty", BKind::Scope { n: 1 }, [660.0, 50.0]);
    // the feedback path, drawn right to left as in a textbook loop: encoder, angle, filtered speed
    let enc = d.add_named("Encoder", BKind::ArduinoEncoder { pin_a: 2, pin_b: 3 }, [480.0, 200.0]);
    let rad = d.add_named("ToRad", BKind::Gain { k: 2.0 * std::f64::consts::PI / 400.0 }, [330.0, 200.0]);
    // s/(0.02 s + 1)²: a derivative with a filter
    let w = d.add_named("Speed", BKind::TransferFcn { num: vec![2500.0, 0.0], den: vec![1.0, 100.0, 2500.0] }, [180.0, 200.0]);
    for id in [enc, rad, w] {
        d.block_mut(id).unwrap().flip = true;
    }
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [660.0, 300.0]);
    d.wire(r, "y", e, "in1");
    d.wire(e, "y", c, "u");
    d.wire(c, "y", pwm, "u");
    d.wire(c, "y", sd, "in1");
    d.wire(enc, "y", rad, "u");
    d.wire(rad, "y", w, "u");
    d.wire(w, "y", e, "in2");
    d.wire(r, "y", sc, "in1");
    d.wire(w, "y", sc, "in2");
    d.card = card("Close a loop through real hardware: a PI controller holds a DC motor's speed at 15 rad/s, reading \
                   its encoder and writing its PWM duty every Ts = 10 ms.",
                  "ToRad = 2π/(counts per turn): 400 is a 100-line encoder counted ×4; set yours. Kp and Ki of PI \
                   (Ki/Kp = 1/τ of the motor cancels its pole), and the Setpoint.",
                  "The Scope: the setpoint and the speed [rad/s] (the encoder angle through a filtered derivative, \
                   2500 s/(s² + 100 s + 2500) = s/(0.02 s + 1)²). Duty: the PWM duty, 0 … 255.",
                  "Wiring: a motor driver (L298N, TB6612 or similar, its direction inputs fixed) with its PWM input on \
                   ~9 and its own motor supply, never the motor on a pin; encoder A on D2, B on D3. For a motor with \
                   τ = 0.1 s and 30 rad/s at full duty the speed reaches 15 rad/s in about 0.5 s, overshoots about 5 %, and the \
                   duty settles near 128. The speed jitters by about ±0.6 rad/s: one encoder count in Ts = 10 ms is \
                   1.6 rad/s. If yours oscillates, halve Kp and Ki; if it is slow, double them.");
    d
}

/// The MinSeg kits with an Arduino Mega 2560 (pins from the maker's pinout sheets).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MinSeg {
    /// MinSegMega: motor 1 on D44 and D45, its encoder on D19 and D18
    Mega,
    /// MinSegShield M2V5 on a Mega: motor 1 on D7 and D6, its encoder on D2 and D3
    M2V5,
}

impl MinSeg {
    pub fn motor(self) -> BKind {
        let (pin_a, pin_b) = match self { MinSeg::Mega => (44, 45), MinSeg::M2V5 => (7, 6) };
        BKind::ArduinoMotor { pin_a, pin_b, supply: 4.9 }
    }
    pub fn encoder(self) -> BKind {
        let (pin_a, pin_b) = match self { MinSeg::Mega => (19, 18), MinSeg::M2V5 => (2, 3) };
        BKind::ArduinoEncoder { pin_a, pin_b }
    }
}

/// First test of a MinSeg: ±2 V on motor 1, its encoder's counts, and every axis of the motion sensor.
pub fn minseg_test(kit: MinSeg) -> Diagram {
    use crate::arduino::ImuSignal;
    let mut d = Diagram { stop_time: 20.0, timestep: 0.001, ..Default::default() };
    d.arduino.ts = 0.01;
    d.arduino.board = crate::arduino::MEGA_FQBN.into();
    let v = d.add_named("Volts", BKind::SigGen { wave: Wave::Square, amp: 2.0, freq: 0.25, bias: 0.0 }, [40.0, 60.0]);
    let m = d.add_named("Motor1", kit.motor(), [240.0, 60.0]);
    let e = d.add_named("Encoder1", kit.encoder(), [40.0, 180.0]);
    let n = d.add_named("Counts", BKind::Display { digits: 6 }, [240.0, 180.0]);
    let sm = d.add_named("Motor", BKind::Scope { n: 2 }, [440.0, 110.0]);
    d.wire(v, "y", m, "u");
    d.wire(v, "y", sm, "in1");
    d.wire(e, "y", n, "u");
    d.wire(e, "y", sm, "in2");
    let sa = d.add_named("Accelerations", BKind::Scope { n: 3 }, [240.0, 370.0]);
    let sg = d.add_named("Rates", BKind::Scope { n: 3 }, [640.0, 370.0]);
    for (i, sig) in ImuSignal::ALL.into_iter().enumerate() {
        let (col, row) = (i / 3, i % 3);
        let name = format!("{}{}", if sig.is_gyro() { "Gyro_" } else { "Acc_" }, ["x", "y", "z"][row]);
        let b = d.add_named(&name, BKind::ArduinoImu { signal: sig }, [40.0 + 400.0 * col as f32, 300.0 + 80.0 * row as f32]);
        d.wire(b, "y", if col == 0 { sa } else { sg }, &format!("in{}", row + 1));
    }
    let speed = match kit {
        MinSeg::Mega => "Then open the MinSegMega speed control example.",
        MinSeg::M2V5 => "Only motor 1 is used here: motor 2 is on D10 and D9, and its encoder (D11, D12) cannot be counted, since \
                         those pins have no interrupt.",
    };
    d.card = card("Check a MinSeg before you control it: ±2 V on motor 1, the encoder's counts, and the motion sensor's six signals.",
                  "The amplitude and frequency of Volts. For the counts of one turn, set the amplitude to 0, press ▶ Run and turn \
                   the wheel once by hand: the Display Counts shows them.",
                  "Motor: the voltage [V] and the counts. Accelerations [m/s²]: about 9.8 on the axis that points up. Rates [rad/s]: \
                   tilt the MinSeg by hand, and the axis that moves is the tilt axis.",
                  &format!("Lay the MinSeg down with its wheels free: they turn as soon as you press ▶ Run. Switch its motor driver on. \
                   The counts must rise while the voltage is positive; if they fall, swap A and B in Encoder1, or a speed loop \
                   will run away. The pins are from the maker's sheet; Motor1's supply is 4.9 V on USB (set yours on a battery). {speed}"));
    d
}

/// The wheel speed of a MinSegMega held by a PI controller in volts.
pub fn minseg_speed() -> Diagram {
    let mut d = Diagram { stop_time: 6.0, timestep: 0.001, ..Default::default() };
    d.arduino.ts = 0.01;
    d.arduino.board = crate::arduino::MEGA_FQBN.into();
    let r = d.add_named("Setpoint", BKind::Step { t0: 0.5, y0: 0.0, y1: 5.0 }, [40.0, 60.0]);
    let e = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [180.0, 60.0]);
    let c = d.add_named("PI", BKind::Pid { kp: 0.3, ki: 3.0, kd: 0.0, n: 100.0, lo: -4.9, hi: 4.9 }, [300.0, 60.0]);
    let m = d.add_named("Motor1", MinSeg::Mega.motor(), [480.0, 60.0]);
    let sv = d.add_named("Voltage", BKind::Scope { n: 1 }, [660.0, 50.0]);
    let enc = d.add_named("Encoder1", MinSeg::Mega.encoder(), [480.0, 200.0]);
    let rad = d.add_named("ToRad", BKind::Gain { k: 2.0 * std::f64::consts::PI / 720.0 }, [330.0, 200.0]);
    let w = d.add_named("Speed", BKind::TransferFcn { num: vec![2500.0, 0.0], den: vec![1.0, 100.0, 2500.0] }, [180.0, 200.0]);
    for id in [enc, rad, w] {
        d.block_mut(id).unwrap().flip = true;
    }
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [660.0, 300.0]);
    d.wire(r, "y", e, "in1");
    d.wire(e, "y", c, "u");
    d.wire(c, "y", m, "u");
    d.wire(c, "y", sv, "in1");
    d.wire(enc, "y", rad, "u");
    d.wire(rad, "y", w, "u");
    d.wire(w, "y", e, "in2");
    d.wire(r, "y", sc, "in1");
    d.wire(w, "y", sc, "in2");
    d.card = card("Hold a MinSegMega's wheel at 5 rad/s with a PI controller whose output is the motor voltage.",
                  "ToRad = 2π/(counts per turn): 720 is a starting value; measure yours with the MinSeg test example. Kp and Ki \
                   of PI, and the Setpoint (a negative one turns the wheel the other way).",
                  "Scope: the setpoint and the speed [rad/s]. Voltage: the PI's output [V], at most ±4.9 V.",
                  "Run the MinSeg test example first: the counts must rise with a positive voltage, or this loop runs away (press \
                   ■ Stop). Keep the wheels off the table. The gains are starting values for a motor with 2 rad/s per volt and \
                   τ = 0.1 s: Ki/Kp = 1/τ cancels its pole. Read your motor's gain and τ from a voltage step, then choose Kp and Ki. \
                   If the speed oscillates, halve both.");
    d
}

/// The state feedback of both MinSeg balancing examples, u = −K·x in volts with x = (wheel angle [rad],
/// wheel speed [rad/s], both relative to the body, tilt [rad], tilt rate [rad/s]). Found by a search on a
/// model of the whole loop (Ts = 10 ms, 5 to 9 ms delay, the sensor's and the speed's filters, friction,
/// ±4.9 V, taps, a wrong lean) for robots that differ from the nominal one, for little motor voltage and not
/// only for standing. A real MinSegMega V4 (NXT motor) stood with them, but it shook
/// (2026-12-22, reported by the user; why is not known).
/// They need the rotor's inertia [`MINSEG_ROTOR`]: gains found without it ([-0.34, -1, -105, -1.6]) make the
/// loop with it unstable, and the real robot fell with them.
pub const MINSEG_K: [f64; 4] = [-0.36, -1.4, -138.0, -7.7];
/// The wheel's speed from its angle in both examples: s·50²/(s + 50)². The gains need it: a wheel speed
/// without this filter makes the motor's loop unstable (its gain is above Kb).
const MINSEG_SPEED: ([f64; 2], [f64; 3]) = ([2500.0, 0.0], [1.0, 100.0, 2500.0]);
/// The nominal MinSegMega of the balancing examples (estimates, not measured, but for the wheel's radius,
/// which is from the maker's balancing lab): wheel radius [m], mass of the
/// wheels, mass of the body without the batteries [kg], its centre of mass above the axle [m], its inertia
/// about it [kg·m²].
pub const MINSEG_BODY: [f64; 5] = [0.0216, 0.036, 0.2, 0.08, 0.0007];
/// Its 6 AA batteries in their holder (estimates): mass [kg], height above the axle [m], and the size of the
/// pack [m] (thickness, width, height).
pub const MINSEG_BATTERY: (f64, f64, [f64; 3]) = (0.16, 0.09, [0.03, 0.047, 0.058]);
/// Its LEGO NXT motor, from the maker's course (RASPLib, Lab 7a, "Motor_Parameters.m"), all at the wheel, after
/// the gears: torque constant [N·m/A], back-EMF constant [V·s/rad], resistance [Ω]. One motor turns both wheels.
pub const MINSEG_MOTOR: [f64; 3] = [0.3234, 0.4953, 5.2628];
/// The inertia of that motor's rotor and gears at the wheel [kg·m²] (same source: "combined J"). It gives the
/// motor's time constant J·R/(Kt·Kb) = 0.043 s; the maker's Lab 7 says 0.042 s.
pub const MINSEG_ROTOR: f64 = 0.001321;
/// The Coulomb friction of motor and gears at the wheel [N·m] (same source); not in the simulated example.
pub const MINSEG_FRICTION: f64 = 0.0073;

fn model_param(name: &str, prompt: &str, unit: &str, value: f64) -> MaskParam {
    MaskParam { name: name.into(), prompt: prompt.into(), unit: unit.into(), value, targets: vec![], expr: String::new() }
}

/// A MinSegMega balanced in simulation. A wheel that rolls without slipping is the same as a cart at the
/// axle pushed by T/r, with the wheel's inertia J/r² added to its mass, while the body gets −T. T is the gears'
/// torque: the motor turns its rotor (speed relative to the body), and the gears, a stiff spring with damping,
/// pull the wheel along. So the rotor's inertia acts on the wheel's speed relative to the body, as it should.
pub fn minseg_balance_sim() -> Diagram {
    let [r, mw, m, l, i] = MINSEG_BODY;
    let (bat_m, bat_h, bat_size) = MINSEG_BATTERY;
    let [kt, kb, res] = MINSEG_MOTOR;
    // the stiff gears swing at about 700 rad/s: 0.5 ms would be too coarse
    let mut d = Diagram { stop_time: 10.0, timestep: 0.0002, ..Default::default() };
    d.params = vec![model_param("radius", "Wheel radius", "m", r), model_param("mass", "Mass of the body, without wheels and batteries", "kg", m),
                    model_param("height", "Its balance point above the axle, without batteries", "m", l),
                    model_param("battery", "Mass of the 6 AA batteries and their holder", "kg", bat_m),
                    model_param("batheight", "Middle of the batteries above the axle", "m", bat_h),
                    model_param("rotor", "Inertia of the motor's rotor and gears, at the wheel", "kg·m²", MINSEG_ROTOR)];
    fn ex(d: &mut Diagram, id: u32, field: &str, e: &str) {
        d.block_mut(id).unwrap().exprs.insert(field.into(), e.into());
    }
    // the robot
    let w = d.add(BKind::World, [30.0, 60.0]);
    let ax = d.add_named("Axle", tr([0.0, 0.0, r]), [170.0, 60.0]);
    let roll = d.add_named("Rolling", BKind::Prismatic(JointSpec { actuated: true, sense_v: true, ..JointSpec::new(Axis::X) }), [320.0, 60.0]);
    let body = d.add_named("Tilt", BKind::Revolute(JointSpec { q0: 3.0, actuated: true, sense_v: true, ..JointSpec::new(Axis::Y) }), [470.0, 110.0]);
    let bc = d.add_named("BalancePoint", tr([0.0, 0.0, l]), [620.0, 60.0]);
    let board = d.add_named("Board", solid(Shape::Box, [0.012, 0.08, 0.13], m, Inertia::Custom([i, i, i]), [0.75, 0.1, 0.2]), [770.0, 60.0]);
    let push = d.add_named("PushForce", BKind::Force { dir: Axis::X, body: false, torque: false }, [770.0, 180.0]);
    d.wire(w, "F", ax, "B");
    d.wire(ax, "F", roll, "B");
    d.wire(roll, "F", body, "B");
    d.wire(body, "F", bc, "B");
    d.wire(bc, "F", board, "R");
    d.wire(bc, "F", push, "F");
    ex(&mut d, ax, "Translation z", "radius");
    ex(&mut d, bc, "Translation z", "height");
    ex(&mut d, board, "Mass", "mass");
    let at = &mut Places { pos: [170.0, -60.0], k: 0 };
    // both wheels as one point mass with their turning inertia (a disc's: half its mass more)
    for (n, y, mass) in [("WheelLeft", 0.035, 1.5 * mw), ("WheelRight", -0.035, 0.0)] {
        part(&mut d, at, roll, n, [0.0, y, 0.0], Axis::X, 90.0, solid(Shape::Cylinder, [r, 0.016, 0.0], mass, Inertia::PointMass, BLACK));
    }
    part(&mut d, at, body, "MotorBody", [0.0, 0.0, 0.03], Axis::Z, 0.0, solid(Shape::Box, [0.03, 0.045, 0.05], 0.0, Inertia::PointMass, SILVER));
    // the batteries, centred over the axle, so that the robot balances upright
    let bat = part(&mut d, at, body, "Batteries", [0.0, 0.0, bat_h], Axis::Z, 0.0, solid(Shape::Box, bat_size, bat_m, Inertia::FromShape, GREY));
    let bat_at = d.by_name("BatteriesAt").expect("the batteries' frame").id;
    ex(&mut d, bat, "Mass", "battery");
    ex(&mut d, bat_at, "Translation z", "batheight");
    // the encoder's angle and speed: the wheel's relative to the body
    let g = |d: &mut Diagram, n: &str, k: f64, p: [f32; 2]| d.add_named(n, BKind::Gain { k }, p);
    let s2 = |d: &mut Diagram, n: &str, p: [f32; 2]| d.add_named(n, BKind::Sum { signs: "+-".into() }, p);
    let (gp, gv) = (g(&mut d, "TurnsP", 1.0 / r, [620.0, 260.0]), g(&mut d, "TurnsV", 1.0 / r, [620.0, 340.0]));
    let (ep, ev) = (s2(&mut d, "WheelAngle", [760.0, 260.0]), s2(&mut d, "WheelSpeed", [760.0, 340.0]));
    ex(&mut d, gp, "Gain k", "1/radius");
    ex(&mut d, gv, "Gain k", "1/radius");
    d.wire(roll, "p", gp, "u");
    d.wire(roll, "v", gv, "u");
    d.wire(gp, "y", ep, "in1");
    d.wire(body, "q", ep, "in2");
    d.wire(gv, "y", ev, "in1");
    d.wire(body, "w", ev, "in2");
    // the motor: T = Kt/R·(V − Kb·ω) on its rotor, at most the USB's 4.9 V
    let lim = d.add_named("Supply", BKind::Saturation { lo: -4.9, hi: 4.9 }, [30.0, 260.0]);
    let emf = g(&mut d, "BackEMF", kb, [170.0, 340.0]);
    let net = s2(&mut d, "NetVoltage", [170.0, 260.0]);
    let tq = g(&mut d, "Torque", kt / res, [300.0, 260.0]);
    let (fw, re) = (g(&mut d, "RollForce", 1.0 / r, [430.0, 220.0]), g(&mut d, "Reaction", -1.0, [430.0, 300.0]));
    ex(&mut d, fw, "Gain k", "1/radius");
    d.wire(lim, "y", net, "in1");
    d.wire(emf, "y", net, "in2");
    d.wire(net, "y", tq, "u");
    // the rotor, and the gears between it and the wheel: a spring of 20 N·m/rad with 0.03 N·m·s/rad
    let left = s2(&mut d, "RotorTorque", [430.0, 420.0]);
    let acc = g(&mut d, "PerInertia", 1.0 / MINSEG_ROTOR, [560.0, 420.0]);
    ex(&mut d, acc, "Gain k", "1/rotor");
    let rotor = d.add_named("RotorSpeed", BKind::Integrator { x0: 0.0 }, [690.0, 420.0]);
    let slip = s2(&mut d, "Twist", [820.0, 420.0]);
    let gears = d.add_named("Gears", BKind::TransferFcn { num: vec![0.03, 20.0], den: vec![1.0, 0.0] }, [950.0, 420.0]);
    d.wire(tq, "y", left, "in1");
    d.wire(gears, "y", left, "in2");
    d.wire(left, "y", acc, "u");
    d.wire(acc, "y", rotor, "u");
    d.wire(rotor, "y", emf, "u");
    d.wire(rotor, "y", slip, "in1");
    d.wire(ev, "y", slip, "in2");
    d.wire(slip, "y", gears, "u");
    d.wire(gears, "y", fw, "u");
    d.wire(gears, "y", re, "u");
    d.wire(fw, "y", roll, "f");
    d.wire(re, "y", body, "t");
    // the controller, the target and a tap
    let goal = d.add_named("Target", BKind::Step { t0: 2.0, y0: 0.0, y1: 5.0 }, [30.0, 480.0]);
    let lqr = d.add_named("Balance", BKind::StateFeedback { k: MINSEG_K.to_vec(), nbar: MINSEG_K[0] }, [200.0, 480.0]);
    let spd = d.add_named("SpeedFilter", BKind::TransferFcn { num: MINSEG_SPEED.0.to_vec(), den: MINSEG_SPEED.1.to_vec() }, [400.0, 640.0]);
    d.block_mut(spd).unwrap().flip = true;
    let on = d.add_named("PushOn", BKind::Step { t0: 6.0, y0: 0.0, y1: 0.3 }, [30.0, 600.0]);
    let off = d.add_named("PushOff", BKind::Step { t0: 6.05, y0: 0.0, y1: 0.3 }, [30.0, 680.0]);
    let tap = s2(&mut d, "Tap", [200.0, 620.0]);
    let fallen = d.add_named("Fallen", BKind::StopSim { limit: 0.6 }, [620.0, 480.0]);
    let st = d.add_named("TiltAngle", BKind::Scope { n: 1 }, [620.0, 560.0]);
    let sw = d.add_named("Wheel", BKind::Scope { n: 2 }, [620.0, 640.0]);
    let sv = d.add_named("Voltage", BKind::Scope { n: 1 }, [620.0, 720.0]);
    d.wire(goal, "y", lqr, "r");
    d.wire(ep, "y", lqr, "x1");
    d.wire(ep, "y", spd, "u");
    d.wire(spd, "y", lqr, "x2");
    d.wire(body, "q", lqr, "x3");
    d.wire(body, "w", lqr, "x4");
    d.wire(lqr, "y", lim, "u");
    d.wire(lqr, "y", sv, "in1");
    d.wire(on, "y", tap, "in1");
    d.wire(off, "y", tap, "in2");
    d.wire(tap, "y", push, "f");
    d.wire(body, "q", fallen, "u");
    d.wire(body, "q", st, "in1");
    d.wire(goal, "y", sw, "in1");
    d.wire(ep, "y", sw, "in2");
    unit(&mut d, ep, "rad");
    unit(&mut d, ev, "rad/s");
    unit(&mut d, spd, "rad/s");
    unit(&mut d, lqr, "V");
    hardware(&mut d, &["Target", "Balance", "SpeedFilter", "PushOn", "PushOff", "Tap", "Fallen", "TiltAngle", "Wheel", "Voltage"], "MinSeg", "MinSeg\n(MuJoCo)",
             "A MinSegMega: its motor with rotor and gears, its wheels rolling without slip, and its body tilting about the axle.",
             &[("Supply.u", "Volts"), ("PushForce.f", "Push"), ("WheelAngle.y", "WheelAngle"),
               ("Tilt.q", "TiltAngle"), ("Tilt.w", "TiltRate")], [400.0, 500.0]);
    d.card = card("Balance a simulated MinSegMega with state feedback on four signals. With the same gains one real MinSegMega V4 stood, but it shook.",
                  "The robot's sizes and masses in Model settings (measure yours; battery = 0 takes the batteries out), the gains of Balance, or the target. \
                   Then try the gains a real robot fell with, K = -0.34, -1, -105, -1.6 and N = -0.34: \
                   with rotor = 0.0001 they look good, with rotor = 0.001321 the motor shakes. So the model needs the rotor's inertia.",
                  "Voltage [V], TiltAngle [rad] and Wheel: the target and the wheel's angle [rad]. To roll forward the robot first \
                   rolls back a little, so that it leans forward.",
                  "From 3° the robot stands up, rolls slowly to 5 rad (about 11 cm) from t = 2 s, and recovers from a 0.3 N tap at t = 6 s. The masses \
                   and heights are estimates; the motor's numbers and the wheel's radius are the maker's (LEGO NXT motor). Friction, delay and \
                   sensor noise are left out: a real robot moves more.");
    d
}

/// The real MinSegMega balanced on its wheels: the encoder and the motion sensor in, motor 1 out.
pub fn minseg_balance() -> Diagram {
    use crate::arduino::ImuSignal;
    let mut d = Diagram { stop_time: 20.0, timestep: 0.001, ..Default::default() };
    d.arduino.ts = 0.01;
    d.arduino.board = crate::arduino::MEGA_FQBN.into();
    d.params = vec![model_param("dir", "Direction: 1 or -1, so that the wheels turn towards the lean", "", -1.0),
                    model_param("counts", "Encoder counts per wheel turn", "", 720.0),
                    model_param("bias", "Gyro x reading at rest", "rad/s", -0.053),
                    model_param("lean", "TiltAngle where the robot balances (batteries behind the board: not 0)", "rad", 0.0)];
    let acc = d.add_named("Acc_z", BKind::ArduinoImu { signal: ImuSignal::AccZ }, [40.0, 60.0]);
    let gyro = d.add_named("Gyro_x", BKind::ArduinoImu { signal: ImuSignal::GyroX }, [40.0, 180.0]);
    let off = d.add_named("GyroBias", BKind::Constant { v: -0.053 }, [40.0, 260.0]);
    let enc = d.add_named("Encoder1", MinSeg::Mega.encoder(), [40.0, 380.0]);
    // the gains with dir = -1, as the blocks show them; the run uses their expressions
    let lean = d.add_named("Lean", BKind::Gain { k: -1.0 / 9.81 }, [190.0, 60.0]);
    let point = d.add_named("BalanceLean", BKind::Constant { v: 0.0 }, [40.0, -40.0]);
    let from = d.add_named("FromBalance", BKind::Sum { signs: "+-".into() }, [320.0, 65.0]);
    let zero = d.add_named("NoBias", BKind::Sum { signs: "+-".into() }, [190.0, 190.0]);
    let rate = d.add_named("TiltRate", BKind::Gain { k: -1.0 }, [310.0, 180.0]);
    let both = d.add_named("Combine", BKind::Sum { signs: "++".into() }, [450.0, 90.0]);
    let tilt = d.add_named("Tilt", BKind::TransferFcn { num: vec![1.0], den: vec![1.0, 1.0] }, [540.0, 80.0]);
    let quick = d.add_named("QuickLean", BKind::TransferFcn { num: vec![1.0], den: vec![0.1, 1.0] }, [410.0, -40.0]);
    let fallen = d.add_named("Fallen", BKind::StopSim { limit: 0.6 }, [540.0, -40.0]);
    let ang = d.add_named("WheelAngle", BKind::Gain { k: 2.0 * std::f64::consts::PI / 720.0 }, [190.0, 380.0]);
    let spd = d.add_named("WheelSpeed", BKind::TransferFcn { num: MINSEG_SPEED.0.to_vec(), den: MINSEG_SPEED.1.to_vec() }, [430.0, 300.0]);
    let far = d.add_named("TooFar", BKind::StopSim { limit: 25.0 }, [430.0, 460.0]);
    let goal = d.add_named("Target", BKind::Constant { v: 0.0 }, [540.0, 180.0]);
    let fb = d.add_named("Balance", BKind::StateFeedback { k: MINSEG_K.to_vec(), nbar: MINSEG_K[0] }, [720.0, 200.0]);
    let mot = d.add_named("Motor1", MinSeg::Mega.motor(), [900.0, 200.0]);
    let st = d.add_named("TiltAngle", BKind::Scope { n: 2 }, [900.0, 60.0]);
    let sw = d.add_named("Wheel", BKind::Scope { n: 2 }, [900.0, 420.0]);
    let sv = d.add_named("Voltage", BKind::Scope { n: 1 }, [900.0, 310.0]);
    for (id, field, e) in [(off, "Value", "bias"), (point, "Value", "lean"), (lean, "Gain k", "dir/9.81"), (rate, "Gain k", "dir"), (ang, "Gain k", "2*pi/counts")] {
        d.block_mut(id).unwrap().exprs.insert(field.into(), e.into());
    }
    for (a, p, b, q) in [(acc, "y", lean, "u"), (gyro, "y", zero, "in1"), (off, "y", zero, "in2"), (zero, "y", rate, "u"),
                         (lean, "y", from, "in1"), (point, "y", from, "in2"), (from, "y", both, "in1"), (rate, "y", both, "in2"), (both, "y", tilt, "u"),
                         (from, "y", quick, "u"), (quick, "y", fallen, "u"), (enc, "y", ang, "u"), (ang, "y", spd, "u"), (ang, "y", far, "u"),
                         (goal, "y", fb, "r"), (ang, "y", fb, "x1"), (spd, "y", fb, "x2"), (tilt, "y", fb, "x3"), (rate, "y", fb, "x4"),
                         (fb, "y", mot, "u"), (fb, "y", sv, "in1"), (tilt, "y", st, "in1"), (quick, "y", st, "in2"),
                         (goal, "y", sw, "in1"), (ang, "y", sw, "in2")] {
        d.wire(a, p, b, q);
    }
    for (id, u) in [(ang, "rad"), (spd, "rad/s"), (tilt, "rad"), (quick, "rad"), (rate, "rad/s"), (fb, "V")] {
        unit(&mut d, id, u);
    }
    d.card = card("Balance a real MinSegMega with state feedback. ⚠ Tried on one MinSegMega V4 with a LEGO NXT motor only: it stood, but it shook. Be ready to catch yours. Tilt combines the gyro (quick, but it drifts) with the accelerometer (noisy, but \
                   it does not drift): (a/g + ω)/(s + 1).",
                  "Model settings: counts and bias from the MinSeg test example (bias: Gyro_x at rest), then dir and, after it, lean from the steps below. \
                   dir, counts and bias are set for the robot that was tried; check them on yours. Later the gains of Balance.",
                  "TiltAngle [rad]: the lean from the balance point, near 0 while it stands. Wheel: its angle [rad]. Voltage [V], at most ±4.9 V on the motor.",
                  "0. In the MinSeg test example the counts must rise while the voltage is positive; if not, swap A and B in Encoder1 here too. 1. Motor driver switched off, press ▶ Run and tip the robot quickly a little: both curves of TiltAngle must move the same \
                   way; if not, set the gain of TiltRate to -dir. 2. Driver on, find dir: hold the robot in the air, leaning about 20° to one \
                   side, and press ▶ Run. The wheels spin up and stop after about 4 turns (TooFar). They must turn as if to drive towards the \
                   side it leans to; if not, change the sign of dir. 3. Only now, driver off, find lean (dir turns its sign): press ▶ Run, hold the robot where it balances by itself, \
                   and add what TiltAngle shows to lean (a lean 0.1 rad wrong makes it fall). 4. Driver on: put it on the floor at its \
                   balance point (within 3°), press ▶ Run and let go gently after 2 to 3 seconds. Use fresh batteries with the USB cable. The run stops with the motor off when it falls \
                   (Fallen) or rolls 25 rad (TooFar). If it shakes quickly, the motor probably gets more than 4.9 V from the batteries: raise the supply of Motor1 to 6, 7.5 or 9 V \
                   until it is calm (too high, and it falls); if it always rolls the same \
                   way, correct lean or bias. Keep your hands around it.");
    d
}

pub fn gallery() -> Vec<(&'static str, &'static str, Diagram)> {
    let mut v: Vec<(&'static str, &'static str, Diagram)> = vec![
        ("Control basics", "First-order system: the time constant", basic_first_order()),
        ("Control basics", "Second-order systems: damping ratio", basic_second_order()),
        ("Control basics", "P versus PI control", basic_p_vs_pi()),
        ("Control basics", "PID with a load disturbance", basic_pid_disturbance()),
        ("Control basics", "Integrator windup and anti-windup", basic_windup()),
        ("Control basics", "On-off (relay) temperature control", basic_relay_heater()),
        ("Process control", "Two tanks: MuJoCo vs H2(s)", tanks_open_loop()),
        ("Process control", "Two-tank level control (PI)", tanks_level_control()),
        ("Vehicle control (MPC)", "Lane change: MPC versus tube MPC", car_lane_change_mpc()),
        ("Electrical circuits", "RC circuit: charging a capacitor", elec_rc()),
        ("Electrical circuits", "Series RLC circuit: a second-order response", elec_rlc()),
        ("Electrical circuits", "DC motor: armature circuit and rotor", elec_dc_motor(false)),
        ("Electrical circuits", "DC motor speed control (PI on the voltage)", elec_dc_motor(true)),
    ];
    v.extend([("Arduino (Connected IO)", "Arduino: blink an LED and read a knob", arduino_blink_knob()),
              ("Arduino (Connected IO)", "Arduino: dim an LED with a knob (PWM)", arduino_dim_led()),
              ("Arduino (Connected IO)", "Arduino: RC circuit, model against measurement", arduino_rc_circuit()),
              ("Arduino (Connected IO)", "Arduino: DC motor speed control (PI, encoder)", arduino_motor_speed()),
              ("Arduino (Connected IO)", "MinSegMega: test the motor, encoder and IMU", minseg_test(MinSeg::Mega)),
              ("Arduino (Connected IO)", "MinSeg M2V5: test the motor, encoder and IMU", minseg_test(MinSeg::M2V5)),
              ("Arduino (Connected IO)", "MinSegMega: wheel speed control (PI)", minseg_speed()),
              ("Arduino (Connected IO)", "MinSegMega: balance, simulated", minseg_balance_sim()),
              ("Arduino (Connected IO)", "MinSegMega: balance the real robot", minseg_balance())]);
    v.extend([("Closed mechanisms (linkages)", "Four-bar linkage: crank and rocker", four_bar()),
              ("Closed mechanisms (linkages)", "Slider-crank: rotation to stroke", slider_crank())]);
    v.extend(examples().into_iter().map(|(n, d)| ("Mechanisms (MuJoCo)", n, d)));
    v.extend(labs().into_iter().map(|(n, d)| ("Virtual controls lab", n, d)));
    v.extend(templates().into_iter().filter(|(n, _)| !n.starts_with("Empty")).map(|(n, d)| ("Templates", n, d)));
    v
}

// =====================================================================================
// Closed mechanisms (linkages): loops of joints
// =====================================================================================

/// A bar along x from its joint's follower frame: its Solid (centre `len`/2, `y` beside the plane of
/// motion so the bars pass each other) and the frame at its far end. Returns the far frame's block.
fn bar(d: &mut Diagram, joint: u32, name: &str, dir: [f64; 3], len: f64, y: f64, mass: f64, color: [f32; 3], pos: [f32; 2]) -> u32 {
    let at = |s: f64, y: f64| tr([dir[0] * s, y, dir[2] * s]);
    let size = if dir[0] != 0.0 { [len, 0.012, 0.02] } else { [0.02, 0.012, len] };
    let c = d.add_named(&format!("{name}Centre"), at(len / 2.0, y), [pos[0], pos[1]]);
    let s = d.add_named(name, solid(Shape::Box, size, mass, Inertia::FromShape, color), [pos[0] + 150.0, pos[1]]);
    let e = d.add_named(&format!("{name}End"), at(len, 0.0), [pos[0], pos[1] + 90.0]);
    d.wire(joint, "F", c, "B");
    d.wire(c, "F", s, "R");
    d.wire(joint, "F", e, "B");
    e
}

/// The crank's speed loop of the linkages: 1 turn per second from t = 0.2 s.
fn crank_speed_loop(d: &mut Diagram, crank: u32, kp: f64, ki: f64, y: f32) -> (u32, u32) {
    let r = d.add_named("Speed_ref", BKind::Step { t0: 0.2, y0: 0.0, y1: 6.283 }, [30.0, y]);
    let e = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [190.0, y]);
    let c = d.add_named("PI", BKind::Pid { kp, ki, kd: 0.0, n: 100.0, lo: 0.0, hi: 0.0 }, [320.0, y]);
    d.wire(r, "y", e, "in1");
    d.wire(crank, "w", e, "in2");
    d.wire(e, "y", c, "u");
    d.wire(c, "y", crank, "t");
    (r, c)
}

/// A four-bar linkage in the x-z plane: crank 0.10 m, coupler 0.25 m, rocker 0.20 m, ground 0.30 m
/// (Grashof: 0.10 + 0.30 < 0.25 + 0.20, so the crank turns fully and the rocker swings).
pub fn four_bar() -> Diagram {
    let mut d = Diagram { stop_time: 4.0, ..Default::default() };
    let w = d.add_named("World", BKind::World, [30.0, 60.0]);
    let a = d.add_named("Crank", BKind::Revolute(JointSpec { c: 0.002, actuated: true, sense_v: true, ..JointSpec::new(Axis::Y) }), [190.0, 60.0]);
    let ae = bar(&mut d, a, "CrankBar", [1.0, 0.0, 0.0], 0.10, -0.015, 0.2, BLUE, [340.0, 0.0]);
    let b = d.add_named("PinB", BKind::Revolute(JointSpec { sense_q: false, ..JointSpec::new(Axis::Y) }), [490.0, 90.0]);
    let be = bar(&mut d, b, "Coupler", [1.0, 0.0, 0.0], 0.25, 0.0, 0.3, ORANGE, [640.0, 30.0]);
    let g = d.add_named("Ground", tr([0.30, 0.0, 0.0]), [190.0, 260.0]);
    let r = d.add_named("Rocker", BKind::Revolute(JointSpec { c: 0.002, ..JointSpec::new(Axis::Y) }), [340.0, 260.0]);
    let re = bar(&mut d, r, "RockerBar", [0.0, 0.0, 1.0], 0.20, 0.015, 0.25, GREEN, [490.0, 220.0]);
    let c = d.add_named("PinC", BKind::Revolute(JointSpec { sense_q: false, ..JointSpec::new(Axis::Y) }), [800.0, 220.0]);
    d.wire(w, "F", a, "B");
    d.wire(ae, "F", b, "B");
    d.wire(w, "F", g, "B");
    d.wire(g, "F", r, "B");
    d.wire(re, "F", c, "B");
    d.wire(be, "F", c, "F");
    let (rf, _) = crank_speed_loop(&mut d, a, 0.6, 4.0, 430.0);
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [640.0, 420.0]);
    d.wire(rf, "y", sc, "in1");
    d.wire(a, "w", sc, "in2");
    d.wire(r, "q", sc, "in3");
    d.card = card("A closed mechanism: crank, coupler and rocker form a loop with the ground. A PI controller turns the crank at 1 turn per \
                   second; the rocker swings to and fro.",
                  "The bars' lengths (CrankBarEnd, CouplerEnd, RockerBarEnd, Ground and their Solids). With crank + ground > coupler + rocker \
                   the crank can no longer turn fully.",
                  "The Scope: the crank speed and its reference [rad/s], and the rocker's angle Rocker.q [rad] (0 = upright).",
                  "The rocker swings 60° for each turn of the crank, between −3.6° and −63.6° (it leans towards the crank). The bars' weight and \
                   inertia load the crank unevenly, so its speed ripples between about 5.8 and 6.8 rad/s around 6.28. The mechanism has 4 joints but \
                   1 degree of freedom: the Linearisation page shows 2 states, Crank and its speed.");
    d
}

/// A slider-crank in the x-z plane: crank r = 0.10 m, rod l = 0.30 m, piston on a slider along x.
pub fn slider_crank() -> Diagram {
    let mut d = Diagram { stop_time: 4.0, ..Default::default() };
    let w = d.add_named("World", BKind::World, [30.0, 60.0]);
    let a = d.add_named("Crank", BKind::Revolute(JointSpec { c: 0.002, actuated: true, sense_v: true, ..JointSpec::new(Axis::Y) }), [190.0, 60.0]);
    let ae = bar(&mut d, a, "CrankBar", [1.0, 0.0, 0.0], 0.10, -0.015, 0.5, BLUE, [340.0, 0.0]);
    let b = d.add_named("CrankPin", BKind::Revolute(JointSpec { sense_q: false, ..JointSpec::new(Axis::Y) }), [490.0, 90.0]);
    let be = bar(&mut d, b, "Rod", [1.0, 0.0, 0.0], 0.30, 0.0, 0.2, ORANGE, [640.0, 30.0]);
    let p = d.add_named("Slide", BKind::Prismatic(JointSpec { c: 0.5, ..JointSpec::new(Axis::X) }), [190.0, 260.0]);
    let ps = d.add_named("Piston", solid(Shape::Box, [0.05, 0.06, 0.05], 0.3, Inertia::FromShape, GREEN), [490.0, 300.0]);
    let c = d.add_named("PistonPin", BKind::Revolute(JointSpec { sense_q: false, ..JointSpec::new(Axis::Y) }), [800.0, 220.0]);
    d.wire(w, "F", a, "B");
    d.wire(ae, "F", b, "B");
    d.wire(w, "F", p, "B");
    d.wire(p, "F", ps, "R");
    d.wire(p, "F", c, "B");
    d.wire(be, "F", c, "F");
    let (rf, _) = crank_speed_loop(&mut d, a, 0.6, 4.0, 430.0);
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [640.0, 420.0]);
    d.wire(rf, "y", sc, "in1");
    d.wire(a, "w", sc, "in2");
    d.wire(p, "p", sc, "in3");
    d.card = card("A closed mechanism: crank, connecting rod and piston, as in an engine or a pump. A PI controller turns the crank at 1 turn \
                   per second; the piston moves to and fro.",
                  "The crank radius r (CrankBarEnd and the CrankBar Solid) and the rod length l (RodEnd and the Rod Solid).",
                  "The Scope: the crank speed and its reference [rad/s], and the piston's position Slide.p [m] from the crank's axis.",
                  "The piston moves between l − r = 0.20 m and l + r = 0.40 m: p = r cos θ + √(l² − r² sin² θ), not a pure sine because the rod is \
                   short (l/r = 3). The crank's speed ripples between about 5.9 and 6.9 rad/s around 6.28. 4 joints, 1 degree of freedom: the \
                   Linearisation page shows 2 states, Crank and its speed.");
    d
}

// =====================================================================================
// Electrical circuits (Electrical library, Dyad gaps 1–2)
// =====================================================================================

/// A source driven by a step: V1 with its − terminal grounded. Returns (step, source).
fn elec_source(d: &mut Diagram, t0: f64, volts: f64, pos: [f32; 2]) -> (u32, u32) {
    let u = d.add_named("Input", BKind::Step { t0, y0: 0.0, y1: volts }, pos);
    let v = d.add_named("V1", BKind::VoltageSource { input: true, value: 0.0 }, [pos[0] + 160.0, pos[1]]);
    let g = d.add_named("Gnd1", BKind::ElecRef, [pos[0] + 300.0, pos[1] + 120.0]);
    d.wire(u, "y", v, "v");
    d.wire(v, "n", g, "g");
    (u, v)
}

/// RC: a 10 V step charges C1 = 1 mF through R1 = 1 kΩ (τ = RC = 1 s).
pub fn elec_rc() -> Diagram {
    let mut d = Diagram { stop_time: 6.0, ..Default::default() };
    let (u, v) = elec_source(&mut d, 0.5, 10.0, [40.0, 80.0]);
    let am = d.add_named("I_R", BKind::CurrentSensor, [380.0, 40.0]);
    let r = d.add_named("R1", BKind::Resistor { r: 1000.0 }, [540.0, 40.0]);
    let c = d.add_named("C1", BKind::Capacitor { c: 1e-3, v0: 0.0 }, [700.0, 120.0]);
    let g = d.add_named("Gnd2", BKind::ElecRef, [860.0, 220.0]);
    let vm = d.add_named("V_C", BKind::VoltageSensor, [700.0, 260.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [960.0, 60.0]);
    d.wire(v, "p", am, "p");
    d.wire(am, "n", r, "p");
    d.wire(r, "n", c, "p");
    d.wire(c, "n", g, "g");
    d.wire(vm, "p", c, "p");
    d.wire(vm, "n", g, "g");
    d.wire(u, "y", sc, "in1");
    d.wire(vm, "v", sc, "in2");
    d.wire(am, "i", sc, "in3");
    d.card = card("Charge a capacitor through a resistor: τ = RC = 1 kΩ × 1 mF = 1 s, a 10 V step at t = 0.5 s.",
                  "R1 or C1 (τ follows RC), the step's size, C1's initial voltage.",
                  "The Scope: the source voltage, the capacitor voltage V_C [V] and the current I_R [A] (one axis per unit). \
                   Click a circuit block for the circuit's equations.",
                  "V_C = 10(1 − e^(−(t − 0.5)/τ)): 6.32 V one τ after the step (t = 1.5 s), 9.82 V after 4τ. The current \
                   starts at 10 V / 1 kΩ = 10 mA and falls with the same τ.");
    d
}

/// Series RLC driven by a 1 V step: R = 2 Ω, L = 0.5 H, C = 0.1 F (ωn = 4.47 rad/s, ζ = 0.447).
pub fn elec_rlc() -> Diagram {
    let mut d = Diagram { stop_time: 4.0, ..Default::default() };
    let (u, v) = elec_source(&mut d, 0.5, 1.0, [40.0, 80.0]);
    let r = d.add_named("R1", BKind::Resistor { r: 2.0 }, [380.0, 40.0]);
    let l = d.add_named("L1", BKind::Inductor { l: 0.5, i0: 0.0 }, [540.0, 40.0]);
    let am = d.add_named("I_L", BKind::CurrentSensor, [700.0, 40.0]);
    let c = d.add_named("C1", BKind::Capacitor { c: 0.1, v0: 0.0 }, [860.0, 120.0]);
    let g = d.add_named("Gnd2", BKind::ElecRef, [1000.0, 220.0]);
    let vm = d.add_named("V_C", BKind::VoltageSensor, [860.0, 260.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [1100.0, 60.0]);
    d.wire(v, "p", r, "p");
    d.wire(r, "n", l, "p");
    d.wire(l, "n", am, "p");
    d.wire(am, "n", c, "p");
    d.wire(c, "n", g, "g");
    d.wire(vm, "p", c, "p");
    d.wire(vm, "n", g, "g");
    d.wire(u, "y", sc, "in1");
    d.wire(vm, "v", sc, "in2");
    d.wire(am, "i", sc, "in3");
    d.card = card("A series RLC circuit is a second-order system: V_C/V = 1/(LC s² + RC s + 1), ωn = 1/√(LC), ζ = (R/2)√(C/L).",
                  "R1 (the damping: ζ = 1 at R = 2√(L/C) = 4.47 Ω), L1 and C1 (ωn).",
                  "The Scope: the 1 V step, V_C [V] and the loop current I_L [A].",
                  "ωn = 4.47 rad/s, ζ = 0.447: V_C overshoots by 20.8 % (1.208 V) at 0.785 s after the step and settles at 1 V; \
                   the current returns to 0 (the capacitor blocks DC).");
    d
}

/// The textbook DC motor (J = 0.01 kg·m², b = 0.1 N·m·s/rad, K = 0.01, R = 1 Ω, L = 0.5 H): the armature
/// circuit drives a MuJoCo rotor through the Electromechanical Converter. `pi`: a PI speed loop sets
/// the voltage.
pub fn elec_dc_motor(pi: bool) -> Diagram {
    let mut d = Diagram { stop_time: if pi { 3.0 } else { 4.0 }, ..Default::default() };
    let (ry, vy) = (80.0, 300.0);
    let v = d.add_named("V1", BKind::VoltageSource { input: true, value: 0.0 }, [360.0, vy]);
    let g1 = d.add_named("Gnd1", BKind::ElecRef, [520.0, vy + 140.0]);
    let r = d.add_named("Ra", BKind::Resistor { r: 1.0 }, [520.0, vy - 40.0]);
    let l = d.add_named("La", BKind::Inductor { l: 0.5, i0: 0.0 }, [680.0, vy - 40.0]);
    let am = d.add_named("I_a", BKind::CurrentSensor, [840.0, vy - 40.0]);
    let m = d.add_named("Motor", BKind::EmConverter { k: 0.01 }, [1000.0, vy]);
    let g2 = d.add_named("Gnd2", BKind::ElecRef, [1000.0, vy + 140.0]);
    d.wire(v, "n", g1, "g");
    d.wire(v, "p", r, "p");
    d.wire(r, "n", l, "p");
    d.wire(l, "n", am, "p");
    d.wire(am, "n", m, "p");
    d.wire(m, "n", g2, "g");
    // the rotor: J on a hinge with viscous friction b
    let w = d.add_named("World", BKind::World, [1000.0, ry - 40.0]);
    let j = d.add_named("Shaft", BKind::Revolute(JointSpec { c: 0.1, actuated: true, sense_q: false, sense_v: true, ..JointSpec::new(Axis::Z) }),
                        [1160.0, ry - 40.0]);
    let rotor = d.add_named("Rotor", solid(Shape::Cylinder, [0.06, 0.03, 0.0], 1.0, Inertia::Custom([0.01, 0.01, 0.01]), [0.8, 0.45, 0.1]),
                            [1320.0, ry - 40.0]);
    d.wire(w, "F", j, "B");
    d.wire(j, "F", rotor, "R");
    d.wire(m, "t", j, "t");
    d.wire(j, "w", m, "w");
    servo_look(&mut d, w, j, 0.0, 0.06, 0.03, [1320.0, ry + 50.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: if pi { 3 } else { 2 } }, [1340.0, vy - 40.0]);
    if pi {
        let rf = d.add_named("Speed_ref", BKind::Step { t0: 0.5, y0: 0.0, y1: 1.0 }, [40.0, vy - 140.0]);
        let e = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [200.0, vy - 140.0]);
        let c = d.add_named("PI", BKind::Pid { kp: 100.0, ki: 200.0, kd: 0.0, n: 100.0, lo: 0.0, hi: 0.0 }, [200.0, vy]);
        d.wire(rf, "y", e, "in1");
        d.wire(j, "w", e, "in2");
        d.wire(e, "y", c, "u");
        d.wire(c, "y", v, "v");
        d.wire(rf, "y", sc, "in1");
        d.wire(j, "w", sc, "in2");
        d.wire(am, "i", sc, "in3");
        d.card = card("Control the motor's speed with a PI controller that sets the armature voltage: e = ω_ref − ω, \
                       V = Kp·e + Ki∫e (Kp = 100, Ki = 200).",
                      "Kp and Ki; La (the electrical lag); a voltage limit (the PID's output limits, e.g. ±12 V).",
                      "The Scope: the 1 rad/s reference, the speed Shaft.w [rad/s] and the armature current I_a [A].",
                      "No steady-state error (the integral). 31 % overshoot (1.31 rad/s, 0.24 s after the step), within 2 % from \
                       0.77 s after it; the voltage starts at Kp·1 = 100 V. With output limits ±12 V (anti-windup holds the \
                       integral) there is no overshoot, and the speed is within 2 % after 1.6 s.");
    } else {
        let u = d.add_named("Input", BKind::Step { t0: 0.5, y0: 0.0, y1: 1.0 }, [200.0, vy]);
        d.wire(u, "y", v, "v");
        d.wire(j, "w", sc, "in1");
        d.wire(am, "i", sc, "in2");
        d.card = card("A DC motor as a circuit and a rotor: Ra, La and the converter's back-EMF K·ω in the armature, torque K·i \
                       on a rotor J with friction b (the classic textbook motor). A 1 V step at t = 0.5 s.",
                      "Ra, La, K (the Motor block), the rotor's inertia (Rotor) and friction (Shaft's damping).",
                      "The Scope: the speed Shaft.w [rad/s] and the armature current I_a [A]. Click a circuit block for the \
                       circuit's equations; the Linearisation page shows the whole model's poles.",
                      "ω/V = K/((Js + b)(Ls + R) + K²): poles −2.00 and −10.00 /s, final speed K/(bR + K²) = 0.0999 rad/s. The \
                       current rises to bω/K = 0.999 A: with K = 0.01 the back-EMF K·ω is only 1 mV. Try K = 0.1 and La = 0.01 H: \
                       the current jumps (L/R = 10 ms), peaks at 0.97 A near t = 0.55 s and falls to 0.91 A as the back-EMF builds.");
    }
    d
}

/// A blank model: no blocks (KinetusLab starts with it, and File ▸ New ▸ Blank model).
pub fn blank() -> Diagram {
    let mut d = Diagram::new();
    d.blocks.clear();
    d
}

pub fn templates() -> Vec<(&'static str, Diagram)> {
    vec![
        ("Pendulum with PID control", pendulum_pid()),
        ("Pendulum (free swing)", pendulum()),
        ("Mass-spring-damper", mass_spring_damper()),
        ("Double pendulum", double_pendulum()),
        ("Cart-pole balanced by PID", cart_pole_pid()),
        ("Furuta pendulum", furuta()),
        ("Empty (World frame only)", Diagram::new()),
        ("MPC: mass-spring-damper position control", mpc_mass_spring()),
        ("LQR state feedback: cart-pole", lqr_cart_pole()),
        ("Relay (on-off) control: mass-spring-damper", relay_mass_spring()),
    ]
}

/// The mass-spring-damper of [`mass_spring_damper`] (m = 1 kg, c = 2 N·s/m, k = 20 N/m) driven by
/// an MPC controller whose internal model is G(s) = 1/(s² + 2s + 20), with the force limited to ±10 N.
pub fn mpc_mass_spring() -> Diagram {
    let mut d = Diagram { stop_time: 4.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let j = d.add_named("Slider", BKind::Prismatic(JointSpec { k: 20.0, c: 2.0, actuated: true, sense_q: true, track: MSD_TRAVEL, ..JointSpec::new(Axis::X) }), [180.0, 60.0]);
    let m = d.add_named("Mass", solid(Shape::Box, [0.2, 0.2, 0.2], 1.0, Inertia::FromShape, GREEN), [340.0, 60.0]);
    let r = d.add_named("Reference", BKind::Step { t0: 0.5, y0: 0.0, y1: 0.2 }, [30.0, 240.0]);
    let c = d.add_named("MPC", BKind::Mpc(MpcSpec { num: vec![1.0], den: vec![1.0, 2.0, 20.0], ts: 0.05, np: 30, nc: 5,
                                                   q: 1000.0, r: 0.01, lo: -10.0, hi: 10.0 }), [200.0, 240.0]);
    let sc = d.add_named("Position", BKind::Scope { n: 2 }, [420.0, 200.0]);
    let sf = d.add_named("Force", BKind::Scope { n: 1 }, [420.0, 330.0]);
    d.wire(w, "F", j, "B");
    d.wire(j, "F", m, "R");
    d.wire(r, "y", c, "ref");
    d.wire(j, "p", c, "mo");
    d.wire(c, "y", j, "f");
    d.wire(r, "y", sc, "in1");
    d.wire(j, "p", sc, "in2");
    d.wire(c, "y", sf, "in1");
    msd_look(&mut d, w, j, [340.0, -60.0]);
    d.card = card("Move the mass 0.2 m with model predictive control while the force stays within ±10 N.",
                  "Weights Q and R, the horizons, the limits; or ⚙ Model from linearisation (MPC block) to fill the model from the plant.",
                  "Position: reference and position [m]; Force: the MPC's output [N] (flat at a limit while it saturates).",
                  "The mass reaches 0.2 m without steady-state offset; the force starts at the +10 N limit.");
    d
}

/// The same mass-spring-damper under on-off (relay) control: full force while the position is
/// below the reference, none above it, with a ±5 mm hysteresis band. It settles into a limit cycle.
pub fn relay_mass_spring() -> Diagram {
    let mut d = Diagram { stop_time: 6.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let j = d.add_named("Slider", BKind::Prismatic(JointSpec { k: 20.0, c: 2.0, actuated: true, sense_q: true, track: MSD_TRAVEL, ..JointSpec::new(Axis::X) }), [180.0, 60.0]);
    let m = d.add_named("Mass", solid(Shape::Box, [0.2, 0.2, 0.2], 1.0, Inertia::FromShape, GREEN), [340.0, 60.0]);
    let r = d.add_named("Reference", BKind::Step { t0: 0.5, y0: 0.0, y1: 0.2 }, [30.0, 240.0]);
    let e = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [170.0, 240.0]);
    let c = d.add_named("Relay", BKind::Relay { on: 0.005, off: -0.005, y_on: 8.0, y_off: 0.0 }, [310.0, 240.0]);
    let sc = d.add_named("Position", BKind::Scope { n: 2 }, [480.0, 200.0]);
    let sf = d.add_named("Force", BKind::Scope { n: 1 }, [480.0, 330.0]);
    d.wire(w, "F", j, "B");
    d.wire(j, "F", m, "R");
    d.wire(r, "y", e, "in1");
    d.wire(j, "p", e, "in2");
    d.wire(e, "y", c, "u");
    d.wire(c, "y", j, "f");
    d.wire(r, "y", sc, "in1");
    d.wire(j, "p", sc, "in2");
    d.wire(c, "y", sf, "in1");
    msd_look(&mut d, w, j, [340.0, -60.0]);
    d.card = card("On-off control: full force (8 N) while the mass is below the reference, none above it, with a ±5 mm dead band.",
                  "The switch points (hysteresis band) and the on/off values of the Relay.",
                  "Position: reference and position [m]; Force: 0 or 8 N.",
                  "A limit cycle around 0.2 m: the position oscillates about the reference (mean within 3 cm) and never settles.");
    d
}

/// The cart-pole of [`cart_pole_pid`] with all four states measured, used by [`lqr_cart_pole`].
fn cart_pole_plant(k: Vec<f64>, nbar: f64) -> Diagram {
    let mut d = Diagram { stop_time: 6.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let size = [0.3, 0.2, 0.1];
    let rail = d.add_named("Rail", BKind::Transform { t: [0.0, 0.0, 0.3], axis: Axis::Z, angle: 0.0 }, [170.0, 60.0]);
    let cj = d.add_named("Cart", BKind::Prismatic(JointSpec { c: 0.1, actuated: true, sense_q: true, sense_v: true, track: cart_travel(size, 0.75), ..JointSpec::new(Axis::X) }), [320.0, 60.0]);
    let cb = d.add_named("CartBody", solid(Shape::Box, size, 1.0, Inertia::FromShape, BLUE), [470.0, 0.0]);
    let pj = d.add_named("Pole", BKind::Revolute(JointSpec { q0: 5.0, sense_q: true, sense_v: true, ..JointSpec::new(Axis::Y) }), [470.0, 110.0]);
    let pc = d.add_named("PoleCentre", tr([0.0, pole_y(size), 0.3]), [620.0, 60.0]);
    let pr = d.add_named("PoleRod", solid(Shape::Cylinder, [0.015, 0.6, 0.0], 0.2, Inertia::FromShape, ORANGE), [770.0, 60.0]);
    let r = d.add_named("CartTarget", BKind::Step { t0: 1.0, y0: 0.0, y1: 0.5 }, [30.0, 300.0]);
    let c = d.add_named("LQR", BKind::StateFeedback { k, nbar }, [250.0, 320.0]);
    let sat = d.add_named("ForceLimit", BKind::Saturation { lo: -30.0, hi: 30.0 }, [420.0, 320.0]);
    let sc = d.add_named("CartPosition", BKind::Scope { n: 2 }, [620.0, 260.0]);
    let sa = d.add_named("PoleAngle", BKind::Scope { n: 1 }, [620.0, 380.0]);
    d.wire(w, "F", rail, "B");
    d.wire(rail, "F", cj, "B");
    d.wire(cj, "F", cb, "R");
    d.wire(cj, "F", pj, "B");
    d.wire(pj, "F", pc, "B");
    d.wire(pc, "F", pr, "R");
    d.wire(r, "y", c, "r");
    d.wire(cj, "p", c, "x1");
    d.wire(pj, "q", c, "x2");
    d.wire(cj, "v", c, "x3");
    d.wire(pj, "w", c, "x4");
    d.wire(c, "y", sat, "u");
    d.wire(sat, "y", cj, "f");
    d.wire(r, "y", sc, "in1");
    d.wire(cj, "p", sc, "in2");
    d.wire(pj, "q", sa, "in1");
    cart_look(&mut d, w, cj, pj, size, 0.3, [0.015, 0.6], 0.75, [620.0, -60.0]);
    d
}

/// Weights of the cart-pole LQR template: state x = (cart position, pole angle, cart speed, pole rate).
pub const CART_POLE_LQR_Q: [f64; 4] = [10.0, 50.0, 1.0, 1.0];
pub const CART_POLE_LQR_R: f64 = 0.1;

/// LQR design for the cart-pole template ([`Diagram::lqr_design`]: exact continuous-time
/// linearisation about upright, continuous Riccati equation with [`CART_POLE_LQR_Q`],
/// [`CART_POLE_LQR_R`], N for the cart position). Gains rounded to 3 decimals (readable in the
/// block and exact through a saved file). Computed once.
pub fn cart_pole_lqr_design() -> (Vec<f64>, f64) {
    static K: std::sync::OnceLock<(Vec<f64>, f64)> = std::sync::OnceLock::new();
    K.get_or_init(|| {
        let fallback = (vec![-10.0, -64.469, -10.888, -12.192], -10.0);
        let d = cart_pole_plant(vec![0.0; 4], 0.0);
        let Some(id) = d.by_name("LQR").map(|b| b.id) else { return fallback };
        match d.lqr_design(id, &CART_POLE_LQR_Q, CART_POLE_LQR_R, Some(0)) {
            Ok(l) if l.k.iter().all(|v| v.is_finite()) => {
                let r3 = |v: f64| (v * 1000.0).round() / 1000.0;
                (l.k.iter().map(|v| r3(*v)).collect(), r3(l.nbar.unwrap_or(l.k[0])))
            }
            _ => fallback,
        }
    }).clone()
}

/// The cart-pole template's gains K ([`cart_pole_lqr_design`]).
pub fn cart_pole_lqr_gain() -> Vec<f64> {
    cart_pole_lqr_design().0
}

/// Cart-pole balanced by LQR state feedback u = N·r − K·x with x = (cart position, pole angle,
/// cart speed, pole rate); K and N (= −1/(C(A−BK)⁻¹B) for the cart position, so the cart settles
/// at r) from [`cart_pole_lqr_design`], the same design as the block's "Design K (LQR)…" button.
/// The pole starts 5° off upright and the cart is asked to move 0.5 m at t = 1 s.
pub fn lqr_cart_pole() -> Diagram {
    let (k, nbar) = cart_pole_lqr_design();
    let mut d = cart_pole_plant(k, nbar);
    d.card = card("Balance the cart-pole with LQR state feedback u = N·r − K·x and move the cart 0.5 m.",
                  "The gains, or open ⚙ Design K (LQR)… on the LQR block and change the weights Q, R; Design, then Apply.",
                  "CartPosition: target and cart position [m]; PoleAngle [rad]. The canvas names the state at each x input.",
                  "With Q = diag(10, 50, 1, 1), R = 0.1: K = [−10, −63.9, −10.9, −12.2], N = −10; the pole recovers from 5° and the cart ends at 0.5 m.");
    d
}

// =====================================================================================
// Design helpers: LQR gains for State Feedback, the MPC model from linearisation
// =====================================================================================

/// A State Feedback design by [`Diagram::lqr_design`].
#[derive(Clone, Debug)]
pub struct LqrDesign {
    /// gains in the order of the block's x inputs
    pub k: Vec<f64>,
    /// N = −1/(C (A − B K)⁻¹ B) for the tracked input (None: none chosen, or that output has no DC gain)
    pub nbar: Option<f64>,
    /// closed-loop poles (eigenvalues of A − B K)
    pub poles: Vec<num_complex::Complex64>,
    /// open-loop poles of the plant
    pub open_poles: Vec<num_complex::Complex64>,
    /// the signals wired to x1 … xn
    pub states: Vec<String>,
    /// the plant input the block drives ("Cart.f", with any Gain on the way)
    pub input: String,
    /// a remark (not at rest where linearised …)
    pub note: Option<String>,
}

/// The MPC model found by [`Diagram::mpc_model`].
#[derive(Clone, Debug)]
pub struct MpcModel {
    pub num: Vec<f64>,
    pub den: Vec<f64>,
    pub input: String,
    pub output: String,
    pub note: Option<String>,
}

/// The plant seen from one controller block, linearised (exact continuous-time, as the
/// Linearisation page) about the initial-position-zero state with zero input.
struct DesignPlant {
    lin: crate::core::LinearModel,
    /// B column of the actuator the block drives, times the gains on the way
    b: nalgebra::DVector<f64>,
    input: String,
    /// state index → Builder signal name ("Cart.p", "Pole.w")
    names: Vec<String>,
    /// (joint block, position port, speed port, dof)
    joints: Vec<(u32, &'static str, &'static str, usize)>,
    nv: usize,
    note: Option<String>,
}

/// Round to 6 significant digits (drops finite-difference noise from model coefficients).
fn sig6(v: f64) -> f64 {
    if v == 0.0 || !v.is_finite() { return v; }
    let e = 10f64.powi(5 - v.abs().log10().floor() as i32);
    (v * e).round() / e
}

impl Diagram {
    /// The signal names wired to a State Feedback block's x inputs (None where not connected).
    pub fn state_inputs(&self, ctrl: u32) -> Vec<Option<String>> {
        let Some(BKind::StateFeedback { k, .. }) = self.block(ctrl).map(|b| &b.kind) else { return vec![] };
        (0..k.len().max(1)).map(|i| self.source_of(&PortRef::new(ctrl, &format!("x{}", i + 1))).map(|r| self.signal_name(r))).collect()
    }

    fn design_plant(&self, ctrl: u32) -> Result<DesignPlant, String> {
        let cb = self.block(ctrl).ok_or("no such block")?;
        let ph = self.physics("design").map_err(|e| {
            let msgs: Vec<String> = e.iter().filter(|i| i.error).map(|i| i.msg.clone()).collect();
            format!("the model does not build: {}", msgs.join("; "))
        })?;
        let plant = crate::core::Plant::new(&ph.xml, "design", None, None, None)?;
        let model = &plant.model;
        let nv = model.nv();
        // the actuator the block drives: through Gain and Saturation blocks (linear: a saturation is 1)
        let mut hits: Vec<(String, f64, String)> = vec![];
        let mut todo = vec![(PortRef::new(ctrl, "y"), 1.0, String::new())];
        let mut seen = 0;
        while let Some((from, g, via)) = todo.pop() {
            seen += 1;
            if seen > 200 { break; }
            for w in self.wires.iter().filter(|w| w.a == from) {
                let Some(tb) = self.block(w.b.block) else { continue };
                if let Some((_, _, an)) = ph.actuators.iter().find(|(b, p, _)| *b == w.b.block && *p == w.b.port) {
                    hits.push((an.clone(), g, format!("{}.{}{via}", tb.name, w.b.port)));
                    continue;
                }
                match &tb.kind {
                    BKind::Saturation { .. } => todo.push((PortRef::new(tb.id, "y"), g, format!("{via} via {}", tb.name))),
                    BKind::Gain { k } => todo.push((PortRef::new(tb.id, "y"), g * k, format!("{via} via {}", tb.name))),
                    _ => {}
                }
            }
        }
        let (an, gain, input) = match hits.len() {
            0 => return Err(format!("{}'s output y does not reach a joint's force or torque input (directly, or through Gain and Saturation blocks)", cb.name)),
            1 => hits.pop().unwrap(),
            _ => return Err(format!("{}'s output drives more than one actuator ({})", cb.name,
                                    hits.iter().map(|h| h.2.clone()).collect::<Vec<_>>().join(", "))),
        };
        let ai = model.name2id(mjtObj_::mjOBJ_ACTUATOR, &an).ok_or("actuator missing")?;
        let lin = crate::core::linearize(&plant, &plant.zero_state(), &vec![0.0; plant.nu()], 1e-6, true);
        let b = lin.b.column(ai).into_owned() * gain;
        let nx = lin.a.nrows();
        // the states are all the joints', or a closed mechanism's independent ones
        let nv = lin.kept.iter().filter(|k| **k < nv).count();
        let mut names: Vec<String> = (0..nx).map(|i| if i < 2 * nv { lin.state_names[i].clone() } else { format!("actuator state {}", i - 2 * nv + 1) }).collect();
        let mut joints = vec![];
        for (jb, jn, _, _) in &ph.joints {
            let Some(blk) = self.block(*jb) else { continue };
            let (pp, vp) = match blk.kind { BKind::Revolute(_) => ("q", "w"), BKind::Prismatic(_) => ("p", "v"), _ => continue };
            let Some(jid) = model.name2id(mjtObj_::mjOBJ_JOINT, jn) else { continue };
            let dof = model.jnt_dofadr()[jid] as usize;
            let Some(dof) = lin.kept[..nv].iter().position(|k| *k == dof) else { continue };
            names[dof] = format!("{}.{pp}", blk.name);
            names[nv + dof] = format!("{}.{vp}", blk.name);
            joints.push((*jb, pp, vp, dof));
        }
        let mut notes = vec![];
        if lin.qacc_norm > 1e-6 {
            notes.push(format!("the plant is not at rest at its initial-position-zero state (‖q̈‖ = {:.3e}); the design uses the                                 linearisation there", lin.qacc_norm));
        }
        // Coulomb friction and limits are left out of the linear model (F144)
        notes.extend(model.nonsmooth_note());
        let note = (!notes.is_empty()).then(|| notes.join(". "));
        Ok(DesignPlant { lin, b, input, names, joints, nv, note })
    }

    /// The names of the signal blocks (not mechanics, Scopes or ports), inside subsystems too: what
    /// the main window's analysis pages leave out of a Builder model (F180).
    pub fn signal_block_names(&self) -> Vec<String> {
        let flat = if self.needs_flatten() { self.flatten().0 } else { self.clone() };
        flat.blocks.iter().filter(|b| !b.kind.btype().is_physical() && !b.kind.btype().is_sink() && !b.kind.is_port()
                                       && !matches!(b.kind, BKind::Subsystem { .. }))
            .map(|b| b.name.clone()).collect()
    }

    /// (actuator, "controller + disturbance") for each actuated input whose signal is a Sum with a
    /// source block (Step, Constant, Sine, Ramp) on one input and a computed signal on another:
    /// the actuator's command is not the controller's alone (F277: Lab 1a's Car_f carries the hill).
    pub fn input_notes(&self) -> Vec<(String, String)> {
        let flat = if self.needs_flatten() { self.flatten().0 } else { self.clone() };
        let src_of = |b: u32, port: &str| flat.wires.iter().find(|w| w.b.block == b && w.b.port == port)
            .and_then(|w| flat.blocks.iter().find(|x| x.id == w.a.block));
        let is_source = |k: &BKind| source_start(k).is_some();
        let Ok(ph) = flat.physics("m") else { return vec![] };
        let mut out = vec![];
        for (bid, port, name) in &ph.actuators {
            let Some(s) = src_of(*bid, port) else { continue };
            if !matches!(s.kind, BKind::Sum { .. }) {
                continue;
            }
            let ins: Vec<&Block> = flat.wires.iter().filter(|w| w.b.block == s.id)
                .filter_map(|w| flat.blocks.iter().find(|x| x.id == w.a.block)).collect();
            if ins.iter().any(|x| is_source(&x.kind)) && ins.iter().any(|x| !is_source(&x.kind)) {
                out.push((name.clone(), "controller + disturbance".to_string()));
            }
        }
        out
    }

    /// The step-size guard (F172): the fastest mode of the model (the mechanics linearised about
    /// the zero state, as the LQR helper does, and the Transfer Fcn and Lead-Lag poles), and a
    /// line when h·|λ|max > 0.2 for the model's time step.
    pub fn coarse_step(&self, plant: &crate::core::Plant) -> Option<String> {
        let (lam, who) = self.fastest_mode_named(plant);
        let h = plant.model.timestep();
        // the control loop around the mechanics can be faster than either alone
        if let Some((hmax, l, conv)) = self.loop_step_limit(plant).filter(|(hmax, ..)| !(lam > 0.0 && 0.2 / lam <= *hmax)) {
            if let Some(t) = crate::core::coarse_loop_text(h, l, hmax) {
                // M4: the circuit and the mechanics trade current and speed once a step
                return Some(match conv {
                    Some(c) => t.replacen("for this control loop", &format!("for the coupling through {c} (the circuit and the \
                        mechanics exchange current and speed once per step)"), 1),
                    None => t,
                });
            }
        }
        let t = crate::core::coarse_step_text(h, lam)?;
        // WP45: name the signal blocks' loop the fastest mode is in
        Some(match who {
            Some(w) => t.replacen(" rad/s, h·ω", &format!(" rad/s in the loop through {w}, h·ω"), 1),
            None => t,
        })
    }

    /// The longest time step for the closed loop, and the pole |λ| that sets it: h·|λ| ≤ 0.2 for an
    /// oscillatory or unstable pole, ≤ 0.5 for a real decaying one. Poles the run steps without this
    /// error are left out: the mechanics' own real ones (implicit damping) and the circuit's (exact).
    /// None without a source block or a linear model (Relay, MPC, Julia Function, ball joints).
    /// With an Electromechanical Converter (its name is returned) the circuit and the mechanics
    /// trade current and speed once per step, an explicit (Euler) step of the modes they make
    /// together: h·|λ| ≤ 0.1 for those (Simscape review M4: a DC motor with K = 0.5, La = 1 mH at
    /// h = 5 ms peaked 7.4 % high with no warning; the coupled mode λ = −35.9, h·|λ| = 0.18).
    fn loop_step_limit(&self, plant: &crate::core::Plant) -> Option<(f64, f64, Option<String>)> {
        let flat = if self.needs_flatten() { self.flatten().0 } else { self.clone() };
        let (id, _) = flat.test_inputs().into_iter().next()?;
        let l = flat.linear_loop("m", id, &[]).ok()?;
        let mut own: Vec<num_complex::Complex64> = vec![];
        if plant.model.nv() > 0 {
            let lin = crate::core::linearize(plant, &plant.zero_state(), &vec![0.0; plant.nu()], 1e-6, true);
            own.extend(crate::linalg::eig(&lin.a).into_iter().filter(|z| z.im == 0.0 && z.re < 0.0));
        }
        if let Some((c, _)) = flat.circuit().ok().flatten() {
            own.extend(crate::linalg::eig(&c.a));
        }
        // a PID with N = 0: the filter that stands for its difference is as fast as the step itself
        let pure = flat.blocks.iter().any(|b| matches!(b.kind, BKind::Pid { kd, n, .. } if kd != 0.0 && !(n > 0.0)));
        let fast = 1.0 / flat.step_h();
        let conv = flat.blocks.iter().find(|b| matches!(b.kind, BKind::EmConverter { .. })).map(|b| b.name.clone());
        let real = if conv.is_some() { 0.1 } else { 0.5 };
        crate::linalg::eig(&l.a).into_iter()
            .filter(|z| z.norm().is_finite() && z.norm() > 1e-9 && !(pure && z.norm() > fast))
            .filter(|z| !own.iter().any(|o| (o - *z).norm() <= 0.2 * z.norm()))
            .map(|z| (if z.im.abs() > 1e-6 * z.norm() || z.re > 0.0 { 0.2 } else { real } / z.norm(), z.norm()))
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(h, l)| (h, l, conv.clone()))
    }

    /// max |λ| [rad/s] of the mechanics about the zero state (oscillatory or unstable modes) and of
    /// the linear signal blocks (every pole: their RK4 step is explicit).
    pub fn fastest_mode(&self, plant: &crate::core::Plant) -> f64 {
        self.fastest_mode_named(plant).0
    }

    /// [`fastest_mode`](Self::fastest_mode) and, when the fastest mode is one of the signal blocks'
    /// loops (an Integrator fed back through a Gain, a PID's filter), the block it is mostly in.
    pub fn fastest_mode_named(&self, plant: &crate::core::Plant) -> (f64, Option<String>) {
        let mut lam: f64 = 0.0;
        if plant.model.nv() > 0 {
            let lin = crate::core::linearize(plant, &plant.zero_state(), &vec![0.0; plant.nu()], 1e-6, true);
            // oscillatory and unstable modes; a fast decaying real mode of the mechanics (a damper
            // on a small inertia) is integrated implicitly and does not make the run inaccurate
            lam = crate::core::fastest_mode(&crate::linalg::eig(&lin.a));
        }
        let flat = if self.needs_flatten() { self.flatten().0 } else { self.clone() };
        for b in &flat.blocks {
            if let Some((_, den)) = block_tf(&b.kind) {
                for r in crate::linalg::roots(&den) {
                    if r.norm().is_finite() {
                        lam = lam.max(r.norm());
                    }
                }
            }
        }
        // WP45 (F253): the loops the signal blocks make among themselves (mechanics held)
        let mut who = None;
        for (l, name) in flat.signal_modes() {
            // (a Transfer Fcn's own pole comes out of the differences to ~1e-12: not a new mode)
            if l.norm().is_finite() && l.norm() > lam * (1.0 + 1e-6) {
                lam = l.norm();
                who = Some(name);
            }
        }
        (lam, who)
    }

    /// WP45 (F253): the modes of the signal blocks' own dynamics, with the mechanics' outputs held:
    /// the Jacobian of the block states' derivatives (Integrator x' = u, PID integral i' = e and
    /// filter f' = N(e − f), Transfer Fcn / Lead-Lag x' = A x + B u) by central differences about
    /// the initial state (a Saturation at its operating point), its eigenvalues, and for each the
    /// block whose states carry most of its eigenvector. Call on a flat diagram.
    pub fn signal_modes(&self) -> Vec<(num_complex::Complex64, String)> {
        use crate::linalg::Mat;
        use num_complex::Complex64;
        let lb = self.lin_blocks();
        let LinBlocks { blocks, owner, x0, .. } = &lb;
        // the signal blocks' states only: a circuit's are stepped exactly (no step-size error)
        let n = lb.coff;
        if n == 0 {
            return vec![];
        }
        // the states' derivatives with the mechanics' outputs held at 0
        let deriv = |x: &[f64]| -> Vec<f64> { self.lin_eval(&lb, x, &mut HashMap::new(), None) };
        let mut a = Mat::zeros(n, n);
        for j in 0..n {
            let e = 1e-6 * x0[j].abs().max(1.0);
            let (mut xp, mut xm) = (x0.clone(), x0.clone());
            xp[j] += e;
            xm[j] -= e;
            let (fp, fm) = (deriv(&xp), deriv(&xm));
            for i in 0..n {
                a[(i, j)] = (fp[i] - fm[i]) / (2.0 * e);
            }
        }
        if !a.iter().all(|v| v.is_finite()) {
            return vec![];
        }
        // the eigenvector by inverse iteration: the block that holds most of it
        let ac = a.map(|v| Complex64::new(v, 0.0));
        crate::linalg::eig(&a).into_iter().map(|l| {
            let shift = l + Complex64::new(1e-7 * l.norm().max(1e-3), 1e-9);
            let m = &ac - nalgebra::DMatrix::<Complex64>::identity(n, n) * shift;
            let lu = m.lu();
            let mut v = nalgebra::DVector::<Complex64>::from_element(n, Complex64::new(1.0, 0.0));
            for _ in 0..3 {
                if let Some(w) = lu.solve(&v) {
                    let s = w.norm();
                    if s.is_finite() && s > 0.0 {
                        v = w / Complex64::new(s, 0.0);
                    }
                }
            }
            let i = (0..n).max_by(|p, q| v[*p].norm().total_cmp(&v[*q].norm())).unwrap_or(0);
            (l, owner[i])
        }).filter(|(l, k)| match &blocks[*k].kind {
            // a PID's derivative filter on its own (λ = −N) is updated exactly, exp(−N·h): not a
            // mode the step size makes inaccurate
            BKind::Pid { n: nf, .. } => !(*nf > 0.0 && (l + nf).norm() <= 1e-6 * nf),
            _ => true,
        }).map(|(l, k)| (l, blocks[k].name.clone())).collect()
    }

    /// The signal blocks' state layout for a linearisation (call on a flat diagram): the blocks in
    /// evaluation order, the offset of each one's states, Transfer Fcn realisations, the block each
    /// state belongs to, and the initial block states.
    fn lin_blocks(&self) -> LinBlocks<'_> {
        let (_, _, order) = self.signal_graph(self.step_h());
        let blocks: Vec<&Block> = order.iter().filter_map(|i| self.block(*i)).collect();
        let mut off = vec![0usize; blocks.len()];
        let mut tfs: Vec<Option<(Vec<f64>, Vec<f64>, f64)>> = vec![None; blocks.len()];
        let mut owner: Vec<usize> = vec![];
        let mut x0: Vec<f64> = vec![];
        for (k, b) in blocks.iter().enumerate() {
            off[k] = x0.len();
            let m = match &b.kind {
                BKind::Integrator { x0: v } => {
                    x0.push(*v);
                    1
                }
                BKind::Pid { ki, kd, n, .. } => {
                    // WP54 (F312): no integrator state when Ki = 0 (as MATLAB's pid(Kp, 0, Kd, Tf)),
                    // so a PD loop has no hidden pole at s = 0; one filter state when there is a D term
                    let (has_i, has_f) = pid_states(*ki, *kd, *n);
                    let m = usize::from(has_i) + usize::from(has_f);
                    x0.extend(std::iter::repeat_n(0.0, m));
                    m
                }
                BKind::TransferFcn { .. } | BKind::LeadLag { .. } => {
                    let Some((a, c, d)) = block_tf(&b.kind).and_then(|(n, d)| tf_ss(&n, &d).ok()) else { continue };
                    let m = a.len();
                    x0.extend(std::iter::repeat_n(0.0, m));
                    tfs[k] = Some((a, c, d));
                    m
                }
                _ => 0,
            };
            owner.extend(std::iter::repeat_n(k, m));
        }
        let circ = self.circuit().ok().flatten().map(|(c, _)| c);
        let coff = x0.len();
        if let Some(c) = &circ {
            x0.extend_from_slice(&c.x0);
        }
        LinBlocks { blocks, off, tfs, owner, x0, circ, coff }
    }

    /// The signal blocks' outputs (into `val`, which may already hold the plant's sensor values)
    /// and their states' derivatives, for block states `x`. Sources give their value at t = 0, and
    /// `source = Some((id, v))` sets source `id` to `v` instead. Saturations are linear inside
    /// their limits (at the operating point).
    fn lin_eval(&self, lb: &LinBlocks, x: &[f64], val: &mut HashMap<PortRef, f64>, source: Option<(u32, f64)>) -> Vec<f64> {
        let LinBlocks { blocks, off, tfs, circ, coff, .. } = lb;
        let mut ins: Vec<Vec<f64>> = vec![];
        // the circuit's inputs this evaluation, and its state
        let mut cu = vec![0.0; circ.as_ref().map_or(0, |c| c.inputs.len())];
        let nxc = circ.as_ref().map_or(0, |c| c.x0.len());
        let xc = &x[*coff..*coff + nxc];
        // two passes: a block listed before an Integrator it reads (the loop is broken at the
        // state) gets its value on the second, as the run's step gets the last one
        for _pass in 0..2 {
            ins.clear();
            for (k, b) in blocks.iter().enumerate() {
                let u: Vec<f64> = b.kind.ports().iter().filter(|p| p.kind == PortKind::In)
                    .map(|p| self.source_of(&PortRef::new(b.id, &p.name)).and_then(|r| val.get(r).copied()).unwrap_or(0.0)).collect();
                let u0 = u.first().copied().unwrap_or(0.0);
                let xs = &x[off[k]..];
                if let (true, Some(c)) = (b.kind.btype().is_electrical(), circ.as_ref()) {
                    if let Some(i) = c.inputs.iter().position(|i| i.0 == b.id) {
                        cu[i] = match source {
                            Some((id, v)) if id == b.id => v,
                            _ => b.kind.fixed_source().unwrap_or(u0),
                        };
                    }
                    if let (Some(j), Some(p)) = (c.outputs.iter().position(|o| o.0 == b.id), b.kind.ports().iter().find(|p| p.kind == PortKind::Out)) {
                        let y = (0..nxc).map(|i| c.c[(j, i)] * xc[i]).sum::<f64>() + (0..cu.len()).map(|i| c.d[(j, i)] * cu[i]).sum::<f64>();
                        val.insert(PortRef::new(b.id, &p.name), y);
                    }
                    ins.push(u);
                    continue;
                }
                let y = match &b.kind {
                    _ if source.is_some_and(|(id, _)| id == b.id) => source.unwrap().1,
                    k if source_start(k).is_some() => source_start(k).unwrap(),
                    BKind::Gain { k } => k * u0,
                    BKind::Sum { signs } => sum_signs(signs).iter().zip(&u).map(|(s, v)| s * v).sum(),
                    BKind::Saturation { lo, hi } => if lo < hi { u0.clamp(*lo, *hi) } else { u0 },
                    BKind::Integrator { .. } => xs[0],
                    BKind::TransferFcn { .. } | BKind::LeadLag { .. } => match &tfs[k] {
                        Some((_, c, d)) => c.iter().zip(xs).map(|(c, x)| c * x).sum::<f64>() + d * u0,
                        None => 0.0,
                    },
                    BKind::StateFeedback { k: gains, nbar } => {
                        nbar * u0 - gains.iter().enumerate().map(|(i, g)| g * u.get(i + 1).copied().unwrap_or(0.0)).sum::<f64>()
                    }
                    BKind::Pid { kp, ki, kd, n, lo, hi } => {
                        let fi = usize::from(*ki != 0.0);
                        let dterm = if pid_states(*ki, *kd, *n).1 { kd * n * (u0 - xs[fi]) } else { 0.0 };
                        let v = kp * u0 + if fi == 1 { ki * xs[0] } else { 0.0 } + dterm;
                        if lo < hi { v.clamp(*lo, *hi) } else { v }
                    }
                    _ => 0.0,
                };
                if let Some(p) = b.kind.ports().iter().find(|p| p.kind == PortKind::Out) {
                    val.insert(PortRef::new(b.id, &p.name), y);
                }
                ins.push(u);
            }
        }
        let mut dx = vec![0.0; x.len()];
        for (k, b) in blocks.iter().enumerate() {
            let u0 = ins[k].first().copied().unwrap_or(0.0);
            let o = off[k];
            match &b.kind {
                BKind::Integrator { .. } => dx[o] = u0,
                BKind::Pid { ki, kd, n: nf, .. } => {
                    let fi = usize::from(*ki != 0.0);
                    if fi == 1 {
                        dx[o] = u0;
                    }
                    if pid_states(*ki, *kd, *nf).1 {
                        dx[o + fi] = nf * (u0 - x[o + fi]);
                    }
                }
                BKind::TransferFcn { .. } | BKind::LeadLag { .. } => {
                    if let Some((a, _, _)) = &tfs[k] {
                        let m = a.len();
                        let d = tf_deriv(&x[o..o + m], a, u0);
                        dx[o..o + m].copy_from_slice(&d);
                    }
                }
                _ => {}
            }
        }
        if let Some(c) = circ {
            for i in 0..nxc {
                dx[coff + i] = (0..nxc).map(|j| c.a[(i, j)] * xc[j]).sum::<f64>() + (0..cu.len()).map(|j| c.b[(i, j)] * cu[j]).sum::<f64>();
            }
        }
        dx
    }

    /// WP2 step 2 (2026-12-14): the whole diagram linearised from source block `input` to the
    /// signals `outputs` (names as in [`scope_signals`](Self::scope_signals)); call on a flat
    /// diagram. The state is the mechanics' (q, q̇, actuator activations, as MuJoCo orders them)
    /// followed by the signal blocks' states; the derivatives come by central differences of
    /// MuJoCo's forward dynamics (without Coulomb friction and end stops, as *Plant only*) and the
    /// blocks' state equations, about the zero mechanical state with the sources at their values at
    /// t = 0. Refused for blocks
    /// without a linear model (Relay, MPC, Julia Function) and for ball and free joints.
    pub fn linear_loop(&self, model_name: &str, input: u32, outputs: &[String]) -> Result<LoopLinear, String> {
        self.linear_loop_at(model_name, input, outputs, None)
    }

    /// [`linear_loop`](Self::linear_loop) about an operating point `op` (the state a held run
    /// settled at, [`settle_point`](Self::settle_point)) instead of the zero state (WP55).
    pub fn linear_loop_at(&self, model_name: &str, input: u32, outputs: &[String], op: Option<&EndState>) -> Result<LoopLinear, String> {
        self.linear_loop_opt(model_name, Some(input), outputs, op)
    }

    /// [`linear_loop_at`](Self::linear_loop_at) with no input (a diagram with no source block): A and C,
    /// with B and D of zero columns (as ModelingToolkit's `linearize` with no inputs).
    pub fn linear_free_at(&self, model_name: &str, outputs: &[String], op: Option<&EndState>) -> Result<LoopLinear, String> {
        self.linear_loop_opt(model_name, None, outputs, op)
    }

    fn linear_loop_opt(&self, model_name: &str, input: Option<u32>, outputs: &[String], op: Option<&EndState>) -> Result<LoopLinear, String> {
        // a PID with N = 0 takes the derivative as the run's difference (e − e_prev)/h, which lags by
        // h/2: here a filter with N = 2/h (the same lag), as a pure derivative has no state equation
        let pure = |b: &Block| matches!(b.kind, BKind::Pid { kd, n, .. } if kd != 0.0 && !(n > 0.0));
        let nh = 2.0 / self.step_h();
        let pure_d: Vec<(u32, String)> = self.blocks.iter().filter(|b| pure(b)).map(|b| (b.id, b.name.clone())).collect();
        if !pure_d.is_empty() {
            let mut d = self.clone();
            for b in d.blocks.iter_mut().filter(|b| pure(b)) {
                if let BKind::Pid { n, .. } = &mut b.kind {
                    *n = nh;
                }
            }
            let ids: Vec<u32> = pure_d.iter().map(|p| p.0).collect();
            let mut l = d.linear_loop_in(model_name, input, outputs, op, &ids)?;
            for (_, name) in &pure_d {
                l.left_out.push(format!("{name} has N = 0 (a pure derivative): the linear model uses a filter with N = 2/h = {} rad/s, \
                                         the lag of the run's difference, so it has a fast pole near there.", crate::core::fmt(nh)));
            }
            return Ok(l);
        }
        self.linear_loop_in(model_name, input, outputs, op, &[])
    }

    /// [`linear_loop_at`](Self::linear_loop_at) with every PID's N > 0; `pure_d`: the PIDs whose filter
    /// state a run does not have (it starts at their input, where a filter rests).
    fn linear_loop_in(&self, model_name: &str, input: Option<u32>, outputs: &[String], op: Option<&EndState>, pure_d: &[u32])
        -> Result<LoopLinear, String> {
        use crate::linalg::Mat;
        if let Some(b) = self.blocks.iter().find(|b| matches!(b.kind, BKind::Relay { .. } | BKind::Mpc(_) | BKind::StateMpc(_) | BKind::JuliaFcn { .. })
                                                     || b.kind.btype().is_arduino()) {
            return Err(format!("{} ({}) has no linear model: only the measured points", b.name, b.btype_label()));
        }
        let (errs, _, _) = self.signal_graph(self.step_h());
        if let Some(e) = errs.first() {
            return Err(e.msg.clone());
        }
        let ph = self.physics(model_name).map_err(|e| e.first().map(|i| i.msg.clone()).unwrap_or_default())?;
        let model = Model::from_xml(&ph.xml, None)?;
        // without Coulomb friction, end stops and integrator effects (W2: friction's stiff constraint gave
        // poles at −100 and 0 for a mass-spring-damper)
        let full = model;
        let model = if crate::closed::is_closed(&full) { full.constraint_copy() } else { full.linearization_copy() };
        let mut left_out: Vec<String> = full.nonsmooth_note().into_iter().collect();
        let (nq, nv, na) = (model.nq(), model.nv(), model.na());
        if nq != nv {
            return Err("a Spherical or Free joint (its orientation is a quaternion): only the measured points".into());
        }
        let sens: Vec<(PortRef, usize, usize)> = ph.sensors.iter().filter_map(|(b, p, sn, comp)| {
            let id = model.name2id(mjtObj_::mjOBJ_SENSOR, sn)?;
            Some((PortRef::new(*b, p), model.sensor_adr()[id] as usize, *comp))
        }).collect();
        let acts: Vec<(Option<PortRef>, usize)> = ph.actuators.iter().filter_map(|(b, p, an)| {
            let id = model.name2id(mjtObj_::mjOBJ_ACTUATOR, an)?;
            Some((self.source_of(&PortRef::new(*b, p)).cloned(), id))
        }).collect();
        let sigs = self.scope_signals();
        let outs: Vec<PortRef> = outputs.iter().map(|o| sigs.iter().find(|(n, _)| n == o).map(|(_, r)| r.clone())
            .ok_or_else(|| format!("no Scope signal {o}"))).collect::<Result<_, _>>()?;
        let v0 = match input {
            Some(i) => self.block(i).and_then(|b| source_value(&b.kind)).ok_or("the input is not a source block")?,
            None => 0.0,
        };
        let lb = self.lin_blocks();
        let mut d = Data::new(&model);
        // the mechanics' operating point: the model's start, or where a held run settled
        let nfull = nq + nv + na;
        let mut mech = d.qpos().to_vec();
        mech.resize(nfull, 0.0);
        if let Some(op) = op.filter(|op| op.mech.len() == nfull) {
            mech.copy_from_slice(&op.mech);
        }
        // a closed mechanism: only its independent joints are states
        let cl = {
            d.qpos().copy_from_slice(&mech[..nq]);
            d.qvel().copy_from_slice(&mech[nq..nq + nv]);
            if crate::closed::is_closed(&model) {
                crate::closed::assemble(&mut d, &[], &[]);
            }
            crate::closed::Closed::new(&mut d)
        };
        if let Some(c) = &cl {
            let v = d.qvel().to_vec();
            let act = mech[nq + nv..].to_vec();
            mech = vec![0.0; c.ind.len()];
            mech.extend(c.ind.iter().map(|i| v[*i]));
            mech.extend(act);
        }
        let ni = cl.as_ref().map_or(nv, |c| c.ind.len());
        let nm = 2 * ni + na;
        let n = nm + lb.x0.len();
        // f(x, r) → (ẋ, y, the signal values)
        let mut f = |lb: &LinBlocks, x: &[f64], r: f64| -> (Vec<f64>, Vec<f64>, HashMap<PortRef, f64>) {
            let t = match &cl {
                Some(c) => Some(c.set(&mut d, &x[..ni], &x[ni..2 * ni])),
                None => {
                    d.qpos().copy_from_slice(&x[..nq]);
                    d.qvel().copy_from_slice(&x[nq..nq + nv]);
                    None
                }
            };
            d.act().copy_from_slice(&x[2 * ni..nm]);
            d.ctrl().fill(0.0);
            d.forward();
            let mut val: HashMap<PortRef, f64> = HashMap::new();
            {
                let sd = d.sensordata();
                for (p, a, c) in &sens {
                    val.insert(p.clone(), sensor_read(sd, *a, *c));
                }
            }
            let dxb = self.lin_eval(lb, &x[nm..], &mut val, input.map(|i| (i, v0 + r)));
            for (src, id) in &acts {
                d.ctrl()[*id] = src.as_ref().and_then(|s| val.get(s).copied()).unwrap_or(0.0);
            }
            d.forward();
            // the outputs after the controls are applied (a force or acceleration sensor sees them)
            {
                let sd = d.sensordata();
                for (p, a, c) in &sens {
                    val.insert(p.clone(), sensor_read(sd, *a, *c));
                }
            }
            let mut dx = Vec::with_capacity(n);
            match (&cl, &t) {
                (Some(c), Some(t)) => {
                    let a = c.qdd(&mut d, t, &x[ni..2 * ni]);
                    dx.extend_from_slice(&x[ni..2 * ni]);
                    dx.extend(c.ind.iter().map(|i| a[*i]));
                }
                _ => {
                    dx.extend_from_slice(d.qvel());
                    dx.extend_from_slice(d.qacc());
                }
            }
            dx.extend_from_slice(d.act_dot());
            dx.extend(dxb);
            let y = outs.iter().map(|o| val.get(o).copied().unwrap_or(0.0)).collect();
            (dx, y, val)
        };
        let mut x0 = mech;
        x0.extend_from_slice(&lb.x0);
        if let Some(op) = op {
            for (k, b) in lb.blocks.iter().enumerate() {
                let m = lb.owner.iter().filter(|o| **o == k).count();
                let m = m - usize::from(m > 0 && pure_d.contains(&b.id));
                if let Some(v) = op.blocks.get(&b.id).filter(|v| v.len() == m) {
                    x0[nm + lb.off[k]..nm + lb.off[k] + m].copy_from_slice(v);
                }
            }
            if let Some(c) = &lb.circ {
                for (i, s) in c.states.iter().enumerate() {
                    if let Some(v) = op.blocks.get(&s.0).filter(|v| v.len() == 1) {
                        x0[nm + lb.coff + i] = v[0];
                    }
                }
            }
        }
        let ny = outs.len();
        // a pure derivative's filter rests at its input (twice: one PID's input may read another's output)
        for _ in 0..if pure_d.is_empty() { 0 } else { 2 } {
            let (_, _, v) = f(&lb, &x0, 0.0);
            for (k, b) in lb.blocks.iter().enumerate().filter(|(_, b)| pure_d.contains(&b.id)) {
                if let BKind::Pid { ki, .. } = &b.kind {
                    x0[nm + lb.off[k] + usize::from(*ki != 0.0)] =
                        self.source_of(&PortRef::new(b.id, "u")).and_then(|r| v.get(r).copied()).unwrap_or(0.0);
                }
            }
        }
        let (dx0, y_op, val0) = f(&lb, &x0, 0.0);
        // WP55: a Saturation's input or a PID's unlimited output beyond its limits at the operating
        // point: that block passes no change, so the loop is open there in the linear model
        let mut active_limits = vec![];
        let mut opened: Vec<(usize, Block)> = vec![];
        for (k, b) in lb.blocks.iter().enumerate() {
            let inp = |p: &str| self.source_of(&PortRef::new(b.id, p)).and_then(|r| val0.get(r).copied()).unwrap_or(0.0);
            let xs = &x0[nm + lb.off[k]..];
            let (v, lo, hi) = match &b.kind {
                BKind::Saturation { lo, hi } if lo < hi => (inp("u"), *lo, *hi),
                BKind::Pid { kp, ki, kd, n, lo, hi } if lo < hi => {
                    let e = inp("u");
                    let fi = usize::from(*ki != 0.0);
                    let dterm = if pid_states(*ki, *kd, *n).1 { kd * n * (e - xs[fi]) } else { 0.0 };
                    (kp * e + if fi == 1 { ki * xs[0] } else { 0.0 } + dterm, *lo, *hi)
                }
                _ => continue,
            };
            let tol = 1e-6 * lo.abs().max(hi.abs()).max(1e-9);
            let mut b2 = (*b).clone();
            if let BKind::Saturation { lo: l, hi: h } | BKind::Pid { lo: l, hi: h, .. } = &mut b2.kind {
                if v > hi + tol {
                    active_limits.push(b.name.clone());
                    *l = hi.next_down(); // stays at the limit, however small the difference step
                } else if v < lo - tol {
                    active_limits.push(b.name.clone());
                    *h = lo.next_up();
                } else {
                    // B2: linear inside its limits. Exactly on one (a heater's 0 … 100 % at rest) the central
                    // difference saw the limit on one side only: half the loop gain
                    (*l, *h) = (0.0, 0.0);
                    if v > hi - tol || v < lo + tol {
                        left_out.push(format!("{} rests exactly on its limit ({}): the linear model is for the side inside the limits; \
                                               towards the other side the block passes nothing.", b.name,
                                              crate::core::fmt(if v > hi - tol { hi } else { lo })));
                    }
                }
            }
            opened.push((k, b2));
        }
        // the blocks as the linear model takes them (a limited block without its limits, or held at one)
        let lin = LinBlocks {
            blocks: lb.blocks.iter().enumerate().map(|(k, b)| opened.iter().find(|o| o.0 == k).map_or(*b, |o| &o.1)).collect(),
            off: lb.off.clone(), tfs: lb.tfs.clone(), owner: lb.owner.clone(), x0: lb.x0.clone(), circ: lb.circ.clone(), coff: lb.coff,
        };
        let qacc_norm = dx0[ni..2 * ni].iter().map(|v| v * v).sum::<f64>().sqrt();
        // at rest in the run only because friction or an end stop holds it: say so
        if qacc_norm > REST_QACC && cl.is_none() && !full.nonsmooth().is_empty() {
            let mut df = Data::new(&full);
            df.qpos().copy_from_slice(&x0[..nq]);
            df.qvel().copy_from_slice(&x0[nq..nq + nv]);
            df.act().copy_from_slice(&x0[2 * nv..nm]);
            for (src, id) in &acts {
                df.ctrl()[*id] = src.as_ref().and_then(|s| val0.get(s).copied()).unwrap_or(0.0);
            }
            df.forward();
            let held = df.qacc().iter().map(|v| v * v).sum::<f64>().sqrt();
            if held < 0.05 * qacc_norm {
                left_out.push("At this operating point only friction or an end stop holds the mechanism still: the linear model, \
                               without them, moves away from it. Choose an operating point where it rests freely.".into());
            }
        }
        let (mut a, mut bm, mut c) = (Mat::zeros(n, n), Mat::zeros(n, 1), Mat::zeros(ny, n));
        let mut dd = vec![0.0; ny];
        for j in 0..=n {
            let e = 1e-6 * if j < n { x0[j].abs().max(1.0) } else { 1.0 };
            let (mut xp, mut xm) = (x0.clone(), x0.clone());
            let (rp, rm) = if j < n {
                xp[j] += e;
                xm[j] -= e;
                (0.0, 0.0)
            } else {
                (e, -e)
            };
            let ((fp, yp, _), (fm, ym, _)) = (f(&lin, &xp, rp), f(&lin, &xm, rm));
            for i in 0..n {
                let v = (fp[i] - fm[i]) / (2.0 * e);
                if j < n { a[(i, j)] = v } else { bm[(i, 0)] = v }
            }
            for i in 0..ny {
                let v = (yp[i] - ym[i]) / (2.0 * e);
                if j < n { c[(i, j)] = v } else { dd[i] = v }
            }
        }
        if !(a.iter().chain(bm.iter()).chain(c.iter()).chain(dd.iter()).all(|v| v.is_finite())) {
            return Err("the linearisation is not finite".into());
        }
        let saturations = lb.blocks.iter().filter(|b| matches!(b.kind, BKind::Saturation { .. } | BKind::Pid { .. }))
            .filter(|b| match &b.kind { BKind::Saturation { lo, hi } | BKind::Pid { lo, hi, .. } => lo < hi, _ => false })
            .filter(|b| !active_limits.contains(&b.name))
            .map(|b| b.name.clone()).collect();
        let mut state_owner = vec!["the mechanics".to_string(); nm];
        state_owner.extend(lb.owner.iter().map(|k| lb.blocks[*k].name.clone()));
        if let Some(c) = &lb.circ {
            state_owner.extend(c.states.iter().map(|s| s.1.clone()));
        }
        // the names, by the app's one rule (F212, KinetusLab.jl state_labels): a joint's name ("Hinge"), its
        // speed "Hinge_dot", an activation "Hinge_act" (the joint's MJCF name is its block's name)
        let all = crate::core::state_labels(&model);
        let dofs: Vec<usize> = match &cl { Some(c) => c.ind.clone(), None => (0..nv).collect() };
        let mut state_names: Vec<String> = dofs.iter().map(|&k| all.get(k).cloned().unwrap_or_default()).collect();
        state_names.extend(dofs.iter().map(|&k| all.get(nv + k).cloned().unwrap_or_default()));
        state_names.extend((0..na).map(|k| all.get(2 * nv + k).cloned().unwrap_or_else(|| format!("act{}", k + 1))));
        let mut seen: HashMap<String, usize> = HashMap::new();
        for k in &lb.owner {
            let nmk = lb.blocks[*k].name.clone();
            let c = seen.entry(nmk.clone()).or_insert(0);
            *c += 1;
            state_names.push(format!("{nmk}[{c}]"));
        }
        if let Some(c) = &lb.circ {
            state_names.extend(c.states.iter().map(|s| format!("{}.{}", s.1, s.2)));
        }
        // the other states that still change there (a charging capacitor, a winding-up integrator)
        let drift: Vec<(String, f64)> = (nm..n).filter(|&i| dx0[i].abs() > 1e-4 * x0[i].abs().max(1.0))
            .map(|i| (state_names.get(i).cloned().unwrap_or_default(), dx0[i])).collect();
        let n_circ = lb.circ.as_ref().map_or(0, |c| c.states.len());
        Ok(LoopLinear { a, b: bm, c, d: dd, qacc_norm, n_mech: nm, saturations, state_owner, active_limits, left_out,
                        state_names, x_op: x0.clone(), y_op, merged: lb.circ.as_ref().map(|c| c.merged.clone()).unwrap_or_default(),
                        n_circ, drift })
    }

    /// The state index of a signal wired straight from a joint's position or speed output.
    fn state_index(&self, dp: &DesignPlant, r: &PortRef) -> Option<usize> {
        dp.joints.iter().find(|j| j.0 == r.block).and_then(|&(_, pp, vp, dof)| {
            if r.port == pp { Some(dof) } else if r.port == vp { Some(dp.nv + dof) } else { None }
        })
    }

    /// LQR design for a State Feedback block: linearise the Model Builder plant (exact, as the
    /// Linearisation page) in the order of the signals wired to x1 … xn, solve the continuous
    /// Riccati equation with Q = diag(`q`) and R = `r`, and give K, N for x`track`+1 and the
    /// closed-loop poles. The plant may be inside subsystems (toolbox blocks) and may reach its
    /// joints through motor blocks.
    pub fn lqr_design(&self, ctrl: u32, q: &[f64], r: f64, track: Option<usize>) -> Result<LqrDesign, String> {
        self.lqr_design_at(&[], ctrl, q, r, track)
    }

    /// [`lqr_design`](Self::lqr_design) for block `ctrl` of the level `path` (inside subsystems).
    pub fn lqr_design_at(&self, path: &[u32], ctrl: u32, q: &[f64], r: f64, track: Option<usize>) -> Result<LqrDesign, String> {
        let level = self.at_path(path).ok_or("no such block")?;
        let Some(BKind::StateFeedback { k, .. }) = level.block(ctrl).map(|b| &b.kind) else { return Err("not a State Feedback block".into()) };
        let n_in = k.len();
        if q.len() != n_in {
            return Err(format!("give one weight per state ({n_in})"));
        }
        if q.iter().any(|v| !(*v >= 0.0)) || !(r > 0.0) {
            return Err("the weights need Q ≥ 0 and R > 0".into());
        }
        let (flat, origin, fid) = self.design_flat(path, ctrl)?;
        // the signals as the user's own level shows them
        let shown: Vec<String> = (1..=n_in).map(|i| level.source_of(&PortRef::new(ctrl, &format!("x{i}"))).map(|r| level.signal_name(r))
            .unwrap_or_default()).collect();
        // straight from the joints to the actuator: the exact linearisation of the mechanics
        if !(self.has_subsystems() && flat.other_computed_actuator(fid)) {
            if let Ok(mut d) = flat.lqr_direct(fid, q, r, track) {
                if self.has_subsystems() {
                    d.states = shown;
                    d.input = level.driven_name(ctrl).unwrap_or(d.input);
                    d.note = d.note.map(|n| self.paths_for_copies(&flat, &origin, n));
                }
                return Ok(d);
            }
        }
        self.lqr_general(level, &flat, &origin, ctrl, fid, q, r, track, &shown)
    }

    /// The direct route of [`lqr_design`](Self::lqr_design) (on a flat diagram): every plant state
    /// wired straight from a joint, y straight (or through Gain and Saturation) to one actuator.
    fn lqr_direct(&self, ctrl: u32, q: &[f64], r: f64, track: Option<usize>) -> Result<LqrDesign, String> {
        use crate::linalg::{self, Mat};
        let n_in = q.len();
        let dp = self.design_plant(ctrl)?;
        let nx = dp.lin.a.nrows();
        let mut idx = vec![];
        let mut states = vec![];
        for i in 0..n_in {
            let port = PortRef::new(ctrl, &format!("x{}", i + 1));
            let src = self.source_of(&port).ok_or_else(|| format!("x{} is not connected", i + 1))?;
            let si = self.state_index(&dp, src).ok_or_else(|| format!(
                "x{} must be wired straight from a joint's position or speed output (in a closed mechanism: of an independent joint, such as the driven one); it gets {}", i + 1, self.signal_name(src)))?;
            if let Some(j) = idx.iter().position(|&v| v == si) {
                return Err(format!("x{} and x{} both get {}", j + 1, i + 1, dp.names[si]));
            }
            idx.push(si);
            states.push(dp.names[si].clone());
        }
        let missing: Vec<String> = (0..nx).filter(|i| !idx.contains(i)).map(|i| dp.names[i].clone()).collect();
        if !missing.is_empty() {
            return Err(format!("the plant has {nx} states and the block gets {n_in}: also wire {} (add x inputs with the States slider)",
                               missing.join(", ")));
        }
        let a = Mat::from_fn(nx, nx, |i, j| dp.lin.a[(idx[i], idx[j])]);
        let b = Mat::from_fn(nx, 1, |i, _| dp.b[idx[i]]);
        if b.abs().max() == 0.0 {
            return Err(format!("the input {} does not move these states", dp.input));
        }
        let qm = Mat::from_diagonal(&nalgebra::DVector::from_column_slice(q));
        let rm = Mat::from_element(1, 1, r);
        let p = linalg::care(&a, &b, &qm, &rm).ok_or(
            "no stabilising LQR solution: the plant cannot be stabilised from this input, or a weight of 0 hides an unstable state")?;
        let kk = (b.transpose() * &p) / r;
        let acl = &a - &b * &kk;
        let nbar = track.and_then(|t| {
            let m = acl.clone().try_inverse()?;
            let g = (&m * &b)[(t, 0)];
            (g.abs() > 1e-12).then(|| -1.0 / g)
        });
        Ok(LqrDesign {
            k: kk.iter().copied().collect(),
            nbar,
            poles: linalg::eig(&acl),
            open_poles: linalg::eig(&a),
            states,
            input: dp.input,
            note: dp.note,
        })
    }

    /// The MPC block's model from linearisation: the transfer function from the plant input the
    /// block drives to the signal wired to its `mo` input (minimal form, den monic).
    pub fn mpc_model(&self, ctrl: u32) -> Result<MpcModel, String> {
        self.mpc_model_at(&[], ctrl)
    }

    /// [`mpc_model`](Self::mpc_model) for block `ctrl` of the level `path` (inside subsystems).
    pub fn mpc_model_at(&self, path: &[u32], ctrl: u32) -> Result<MpcModel, String> {
        let level = self.at_path(path).ok_or("no such block")?;
        if !matches!(level.block(ctrl).map(|b| &b.kind), Some(BKind::Mpc(_))) {
            return Err("not an MPC block".into());
        }
        let (flat, origin, fid) = self.design_flat(path, ctrl)?;
        if !(self.has_subsystems() && flat.other_computed_actuator(fid)) {
            if let Ok(mut m) = flat.mpc_direct(fid) {
                if self.has_subsystems() {
                    m.note = m.note.map(|n| self.paths_for_copies(&flat, &origin, n));
                    m.input = level.driven_name(ctrl).unwrap_or(m.input);
                    m.output = level.source_of(&PortRef::new(ctrl, "mo")).map(|r| level.signal_name(r)).unwrap_or(m.output);
                }
                return Ok(m);
            }
        }
        let cname = level.block(ctrl).map(|b| b.name.clone()).unwrap_or_default();
        if level.source_of(&PortRef::new(ctrl, "mo")).is_none() {
            return Err("mo (the measured output) is not connected: wire the plant's output to it".into());
        }
        let src = flat.source_of(&PortRef::new(fid, "mo")).cloned()
            .ok_or("mo gets no signal from outside the subsystem: wire the plant's output to the subsystem's port")?;
        let shown = level.source_of(&PortRef::new(ctrl, "mo")).map(|r| level.signal_name(r)).unwrap_or_default();
        let op = self.open_loop(&flat, &origin, fid, &cname, std::slice::from_ref(&src))?;
        let b = nalgebra::DVector::from_column_slice(op.lin.b.column(0).as_slice());
        let c = nalgebra::DVector::from_fn(op.lin.a.nrows(), |i, _| op.lin.c[(0, i)]);
        if c.amax() == 0.0 && op.lin.d[0] == 0.0 {
            return Err(format!("mo must be wired straight from a joint's position or speed output, or from another signal of the plant: \
                                {shown} does not change with {cname}'s output"));
        }
        if op.lin.d[0].abs() > 1e-9 {
            return Err(format!("{shown} follows {cname}'s output at once (direct feedthrough), and the MPC model needs a delay or \
                                dynamics between them: wire a plant state to mo"));
        }
        let (num, den) = crate::linalg::ss2tf_min(&op.lin.a, &b, &c, 0.0);
        let input = level.driven_name(ctrl).unwrap_or_else(|| format!("{cname}'s output"));
        mpc_tf(&num, &den, input, shown, op.note())
    }

    /// The direct route of [`mpc_model`](Self::mpc_model) (on a flat diagram).
    fn mpc_direct(&self, ctrl: u32) -> Result<MpcModel, String> {
        let dp = self.design_plant(ctrl)?;
        let src = self.source_of(&PortRef::new(ctrl, "mo")).ok_or("mo (the measured output) is not connected")?;
        let si = self.state_index(&dp, src).ok_or_else(|| format!(
            "mo must be wired straight from a joint's position or speed output (it gets {})", self.signal_name(src)))?;
        let nx = dp.lin.a.nrows();
        let c = nalgebra::DVector::from_fn(nx, |i, _| if i == si { 1.0 } else { 0.0 });
        let (num, den) = crate::linalg::ss2tf_min(&dp.lin.a, &dp.b, &c, 0.0);
        mpc_tf(&num, &den, dp.input, dp.names[si].clone(), dp.note)
    }

    // ---- the general design route: the whole open loop, for plants behind subsystems and blocks ----

    /// The flat diagram a design works on, where each of its blocks came from, and the controller's
    /// block in it.
    fn design_flat(&self, path: &[u32], ctrl: u32) -> Result<(Diagram, HashMap<u32, Vec<u32>>, u32), String> {
        if !self.needs_flatten() {
            return Ok((self.clone(), self.blocks.iter().map(|b| (b.id, vec![b.id])).collect(), ctrl));
        }
        if let Some(i) = self.mask_issues().into_iter().find(|i| i.error) {
            return Err(format!("the model does not build: {}", i.msg));
        }
        let (flat, origin) = self.flatten();
        let mut want = path.to_vec();
        want.push(ctrl);
        let fid = origin.iter().find(|(id, p)| **p == want && flat.block(**id).is_some()).map(|(id, _)| *id).ok_or("no such block")?;
        Ok((flat, origin, fid))
    }

    /// Whether an actuator the controller does not drive directly gets a computed signal (a plant's
    /// own motor blocks): the direct route would leave that out.
    fn other_computed_actuator(&self, ctrl: u32) -> bool {
        let Ok(ph) = self.physics("design") else { return false };
        ph.actuators.iter().any(|(b, p, _)| {
            let mut at = self.source_of(&PortRef::new(*b, p)).cloned();
            for _ in 0..200 {
                let Some(r) = at else { return false };
                if r.block == ctrl {
                    return false;
                }
                match self.block(r.block).map(|x| &x.kind) {
                    Some(BKind::Gain { .. } | BKind::Saturation { .. }) => at = self.source_of(&PortRef::new(r.block, "u")).cloned(),
                    Some(k) if source_value(k).is_some() => return false,
                    _ => return true,
                }
            }
            true
        })
    }

    /// Whether block `id`'s inputs follow block `src`'s output within the same step: through signal blocks
    /// with no state (nor any mechanics or circuit) between them.
    fn follows_at_once(&self, id: u32, src: u32) -> bool {
        let mut todo = vec![id];
        let mut seen = std::collections::HashSet::new();
        while let Some(b) = todo.pop() {
            for w in self.wires.iter().filter(|w| w.b.block == b) {
                if w.a.block == src {
                    return true;
                }
                let at_once = |k: &BKind| Self::feedthrough(k) && !k.btype().is_physical() && !k.btype().is_electrical();
                if self.block(w.a.block).is_some_and(|x| at_once(&x.kind)) && seen.insert(w.a.block) {
                    todo.push(w.a.block);
                }
            }
        }
        false
    }

    /// The signal a controller's y drives, when that is a subsystem's input ("RotaryPendulum.Torque").
    fn driven_name(&self, ctrl: u32) -> Option<String> {
        let w = self.wires.iter().find(|w| w.a == PortRef::new(ctrl, "y"))?;
        let b = self.block(w.b.block)?;
        matches!(b.kind, BKind::Subsystem { .. }).then(|| format!("{}.{}", b.name, w.b.port))
    }

    /// Which x input follows r for N: the first that is a position or an angle.
    pub fn position_input_at(&self, path: &[u32], ctrl: u32) -> Option<usize> {
        let level = self.at_path(path)?;
        let (flat, _, fid) = self.design_flat(path, ctrl).ok()?;
        let Some(BKind::StateFeedback { k, .. }) = level.block(ctrl).map(|b| &b.kind) else { return None };
        (0..k.len()).find(|i| {
            let x = format!("x{}", i + 1);
            let joint = flat.source_of(&PortRef::new(fid, &x)).is_some_and(|r| (r.port == "p" || r.port == "q")
                && flat.block(r.block).is_some_and(|b| matches!(b.kind, BKind::Revolute(_) | BKind::Prismatic(_))));
            joint || level.source_of(&PortRef::new(ctrl, &x)).map(|r| level.signal_name(r))
                .is_some_and(|n| n.ends_with("Angle") || n.ends_with("Position"))
        })
    }

    /// The plant as the controller `fid` sees it: the controller taken out, a source in its place, and
    /// the whole diagram linearised from it to the signals `outputs`, as the Linearisation page does.
    fn open_loop(&self, flat: &Diagram, origin: &HashMap<u32, Vec<u32>>, fid: u32, cname: &str, outputs: &[PortRef]) -> Result<OpenLoop, String> {
        let y = PortRef::new(fid, "y");
        let dests: Vec<PortRef> = flat.wires.iter().filter(|w| w.a == y).map(|w| w.b.clone()).collect();
        if dests.is_empty() {
            return Err(format!("{cname}'s output y is not connected: wire it to the plant's input"));
        }
        let mut d = flat.clone();
        d.remove(fid);
        let u = d.add(BKind::Constant { v: 0.0 }, [0.0, 0.0]);
        for p in dests {
            d.wires.push(Wire::new(PortRef::new(u, "y"), p));
        }
        // a block's place as the user knows it: "RotorSpeed (inside MinSeg)"
        let inside = |id: u32| -> String {
            let path = origin.get(&id).cloned().unwrap_or_default();
            let mut at = self;
            let mut subs = vec![];
            for (i, b) in path.iter().enumerate() {
                let Some(b) = at.block(*b) else { break };
                if let BKind::Subsystem { inner, .. } = &b.kind {
                    if i + 1 < path.len() {
                        subs.push(b.name.clone());
                        at = inner;
                        continue;
                    }
                }
                return if subs.is_empty() { b.name.clone() } else { format!("{} (inside {})", b.name, subs.join("/")) };
            }
            flat.block(id).map(|b| b.name.clone()).unwrap_or_default()
        };
        // Coulomb friction built from blocks (a steep Gain into a Saturation ±1, a smooth sign()) is
        // left out as a joint's friction is (F144): its slope at rest is no damping the robot has
        let smooth_sign: Vec<u32> = d.blocks.iter().filter(|b| matches!(b.kind, BKind::Saturation { lo, hi } if lo == -1.0 && hi == 1.0))
            .filter(|b| d.source_of(&PortRef::new(b.id, "u")).and_then(|r| d.block(r.block))
                .is_some_and(|g| matches!(g.kind, BKind::Gain { k } if k.abs() >= 10.0)))
            // (not a limit on the controller's own signal, on its way to the plant: friction follows a speed)
            .filter(|b| !d.follows_at_once(b.id, u))
            .map(|b| b.id).collect();
        let mut notes = vec![];
        for id in smooth_sign {
            d.block_mut(id).unwrap().kind = BKind::Gain { k: 0.0 };
            notes.push(format!("{} is a smooth sign() after a steep Gain: taken as Coulomb friction and left out of the design model", inside(id)));
        }
        if let Some(b) = d.blocks.iter().find(|b| matches!(b.kind, BKind::Relay { .. } | BKind::Mpc(_) | BKind::StateMpc(_) | BKind::JuliaFcn { .. })
                                                   || b.kind.btype().is_arduino()) {
            return Err(format!("{} ({}) has no linear model, so there is no plant to design on: take it out, or put linear blocks \
                                in its place, while you design", inside(b.id), b.btype_label()));
        }
        // the outputs as Scope signals
        let mut names = vec![];
        for chunk in outputs.chunks(8) {
            let sc = d.add(BKind::Scope { n: chunk.len() as u8 }, [0.0, 0.0]);
            for (i, p) in chunk.iter().enumerate() {
                d.wires.push(Wire::new(p.clone(), PortRef::new(sc, &format!("in{}", i + 1))));
                names.push(d.signal_name(p));
            }
        }
        let lin = d.linear_loop("design", u, &names)
            .map_err(|e| format!("the model cannot be linearised: {}", self.paths_for_copies(flat, origin, e.replace(": only the measured points", ""))))?;
        if let Some(n) = lin.not_at_rest() {
            notes.push(format!("the plant is not at rest at its initial-position-zero state ({n}); the design uses the linearisation there"));
        }
        notes.extend(lin.left_out.iter().map(|n| self.paths_for_copies(flat, origin, n.clone())));
        // each state by the name the user knows
        let leaves = self.port_leaves();
        let states = lin.state_names.iter().enumerate().map(|(i, n)| {
            let joint = n.strip_suffix("_dot").unwrap_or(n);
            let block = d.blocks.iter().find(|b| b.name == joint.split('[').next().unwrap_or(joint));
            let Some(b) = block else { return n.clone() };
            if i >= lin.n_mech {
                return inside(b.id);
            }
            let port = match (&b.kind, n.ends_with("_dot")) {
                (BKind::Revolute(_), false) => "q",
                (BKind::Revolute(_), true) => "w",
                (BKind::Prismatic(_), false) => "p",
                (BKind::Prismatic(_), true) => "v",
                _ => return n.clone(),
            };
            let path = origin.get(&b.id);
            if let Some((_, _, name)) = leaves.iter().find(|(p, q, _)| Some(p) == path && q == port) {
                return name.clone();
            }
            match path {
                Some(p) if p.len() > 1 => {
                    let full = inside(b.id);
                    let (own, rest) = full.split_once(' ').unwrap_or((full.as_str(), ""));
                    format!("{own}.{port} {rest}")
                }
                _ => format!("{}.{port}", b.name),
            }
        }).collect();
        Ok(OpenLoop { lin, states, notes })
    }

    /// LQR on [`open_loop`](Self::open_loop): the wired signals are the state (A' = C A C⁻¹, B' = C B).
    #[allow(clippy::too_many_arguments)]
    fn lqr_general(&self, level: &Diagram, flat: &Diagram, origin: &HashMap<u32, Vec<u32>>, ctrl: u32, fid: u32, q: &[f64], r: f64,
                   track: Option<usize>, shown: &[String]) -> Result<LqrDesign, String> {
        use crate::linalg::{self, Mat};
        let cname = level.block(ctrl).map(|b| b.name.clone()).unwrap_or_default();
        let m = q.len();
        let mut srcs: Vec<PortRef> = vec![];
        for i in 0..m {
            let port = PortRef::new(ctrl, &format!("x{}", i + 1));
            if level.source_of(&port).is_none() {
                return Err(format!("x{} is not connected: wire a plant state (a position or a speed) to it", i + 1));
            }
            let src = flat.source_of(&PortRef::new(fid, &port.port)).cloned().ok_or_else(|| format!(
                "x{} gets no signal from outside the subsystem: wire the subsystem's port {} there", i + 1, shown[i]))?;
            if let Some(j) = srcs.iter().position(|s| *s == src) {
                return Err(format!("x{} and x{} both get {}", j + 1, i + 1, shown[i]));
            }
            srcs.push(src);
        }
        let op = self.open_loop(flat, origin, fid, &cname, &srcs)?;
        let (a, b, c) = (&op.lin.a, &op.lin.b, &op.lin.c);
        let n = a.nrows();
        if let Some(i) = (0..m).find(|&i| op.lin.d[i].abs() > 1e-9) {
            return Err(format!("x{} ({}) follows {cname}'s output at once, with no dynamics between: it is not a state of the plant. \
                                Wire a position or a speed of the plant to it", i + 1, shown[i]));
        }
        if let Some(i) = (0..m).find(|&i| (0..n).all(|j| c[(i, j)] == 0.0)) {
            return Err(format!("x{} gets {}, which {cname}'s output does not change: wire a plant state (a position or a speed) to it",
                               i + 1, shown[i]));
        }
        // the states no x input sees, by name
        let unseen: Vec<String> = (0..n).filter(|&j| (0..m).all(|i| c[(i, j)].abs() < 1e-9)).map(|j| op.states[j].clone()).collect();
        let missing = || if unseen.is_empty() {
            format!("the plant has {n} states and the x inputs do not give them one by one: wire each position and speed of the plant \
                     to an x input of its own (the States slider adds inputs)")
        } else {
            format!("the plant has {n} states and the block gets {m}: also wire {} (add x inputs with the States slider)", unseen.join(", "))
        };
        if m > n {
            return Err(format!("the plant has only {n} states and the block has {m} x inputs: set the States slider to {n}"));
        }
        let mut notes = op.notes.clone();
        // fewer inputs than states: only when the rest are much faster modes, which settle at once
        let (ar, br, cr) = if m == n {
            (a.clone(), b.clone(), c.clone())
        } else {
            let (ar, br, cr, w) = slow_part(a, b, c, m).ok_or_else(&missing)?;
            notes.push(format!("{} of the plant's {n} states are not wired{}: they belong to a fast mode (|λ| ≥ {} rad/s, stable), which the \
                                design takes as settled at once", n - m,
                               if unseen.is_empty() { String::new() } else { format!(" ({})", unseen.join(", ")) }, crate::core::fmt(w)));
            (ar, br, cr)
        };
        let sv = cr.clone().svd(false, false).singular_values;
        if !(sv.min() > 1e-9 * sv.max()) {
            return Err(if m < n { missing() } else {
                format!("x1 … x{m} are not {m} independent states (one of them follows from the others): wire each position and speed once")
            });
        }
        let ci = cr.clone().try_inverse().ok_or_else(&missing)?;
        let ax = &cr * &ar * &ci;
        let bx: Mat = &cr * &br;
        if bx.amax() == 0.0 {
            return Err(format!("{cname}'s output does not move the wired states: check that y reaches the plant's input"));
        }
        let qm = Mat::from_diagonal(&nalgebra::DVector::from_column_slice(q));
        let rm = Mat::from_element(1, 1, r);
        let p = linalg::care(&ax, &bx, &qm, &rm).ok_or(
            "no stabilising LQR solution: the plant cannot be stabilised from this input, or a weight of 0 hides an unstable state")?;
        let kk = (bx.transpose() * &p) / r;
        // the loop on the whole linear model, the fast modes included
        let acl = a - b * (&kk * c);
        let poles = linalg::eig(&acl);
        let tol = crate::core::marginal_tol(&poles);
        if m < n && poles.iter().any(|p| p.re > tol) {
            return Err(format!("this K does not hold the whole plant: the states left out matter. {}", missing()));
        }
        let nbar = track.and_then(|t| {
            let inv = acl.clone().try_inverse()?;
            let g: f64 = (c.row(t) * &inv * b)[(0, 0)];
            (g.abs() > 1e-12).then(|| -1.0 / g)
        });
        Ok(LqrDesign {
            k: kk.iter().copied().collect(),
            nbar,
            poles,
            open_poles: linalg::eig(a),
            states: shown.to_vec(),
            input: level.driven_name(ctrl).unwrap_or_else(|| format!("{cname}'s output")),
            note: (!notes.is_empty()).then(|| notes.join(". ")),
        })
    }
}

/// What [`Diagram::open_loop`] gives: the linear model, its states' names and the remarks.
struct OpenLoop {
    lin: LoopLinear,
    states: Vec<String>,
    notes: Vec<String>,
}

impl OpenLoop {
    fn note(&self) -> Option<String> {
        (!self.notes.is_empty()).then(|| self.notes.join(". "))
    }
}

/// The model of A, B, C without its n − m fastest modes, each at rest (singular perturbation), with
/// the smallest |λ| left out. None unless those modes are stable and at least 10 times faster than
/// the rest (a motor's gear resonance), and the kept m states are a whole set of modes.
fn slow_part(a: &crate::linalg::Mat, b: &crate::linalg::Mat, c: &crate::linalg::Mat, m: usize)
             -> Option<(crate::linalg::Mat, crate::linalg::Mat, crate::linalg::Mat, f64)> {
    use crate::linalg::Mat;
    let n = a.nrows();
    let mut ev = crate::linalg::eig(a);
    ev.sort_by(|x, y| x.norm().total_cmp(&y.norm()));
    let (slow, fast) = ev.split_at(m);
    let wf = fast.first()?.norm();
    let ws = slow.last()?.norm();
    if !(wf >= 10.0 * ws) || fast.iter().any(|l| !(l.re < 0.0)) {
        return None;
    }
    let k = n - m;
    // the fast modes' subspace of a matrix, by orthogonal iteration (each step gains a factor ≥ 10)
    let dominant = |x: &Mat| -> Mat {
        let mut v = Mat::from_fn(n, k, |i, j| 1.0 / (1.0 + (i * 7 + j * 3) as f64 % 11.0) + if i == j { 1.0 } else { 0.0 });
        for _ in 0..60 {
            v = (x * v).qr().q();
        }
        v
    };
    // the orthogonal complement: the other modes' subspace on the other side
    let complement = |v: &Mat| -> Mat {
        let p = Mat::identity(n, n) - v * v.transpose();
        let svd = p.svd(true, false);
        let u = svd.u.unwrap();
        let mut idx: Vec<usize> = (0..n).collect();
        idx.sort_by(|&i, &j| svd.singular_values[j].total_cmp(&svd.singular_values[i]));
        Mat::from_fn(n, m, |i, j| u[(i, idx[j])])
    };
    let (vf, wfast) = (dominant(a), dominant(&a.transpose()));
    let vs = complement(&wfast);
    let t = Mat::from_fn(n, n, |i, j| if j < m { vs[(i, j)] } else { vf[(i, j - m)] });
    let ti = t.clone().try_inverse()?;
    let asys = &ti * a * &t;
    let ar = asys.view((0, 0), (m, m)).into_owned();
    let br = (&ti * b).rows(0, m).into_owned();
    Some((ar, br, c * vs, wf))
}

/// The MPC model's coefficients from a transfer function: den monic, finite-difference noise dropped.
fn mpc_tf(num: &[f64], den: &[f64], input: String, output: String, note: Option<String>) -> Result<MpcModel, String> {
    if den.is_empty() || den[0] == 0.0 {
        return Err("the linearised model has no dynamics".into());
    }
    let d0 = den[0];
    let scale = num.iter().chain(den.iter()).map(|v| (v / d0).abs()).fold(0.0, f64::max);
    let clean = |v: &[f64]| -> Vec<f64> {
        let w: Vec<f64> = v.iter().map(|x| { let y = x / d0; if y.abs() < 1e-9 * scale { 0.0 } else { sig6(y) } }).collect();
        let first = w.iter().position(|x| *x != 0.0).unwrap_or(w.len().saturating_sub(1));
        w[first..].to_vec()
    };
    let (num, den) = (clean(num), clean(den));
    if num.iter().all(|v| *v == 0.0) {
        return Err(format!("{output} does not respond to {input} in the linearised model"));
    }
    Ok(MpcModel { num, den, input, output, note })
}

// =====================================================================================
// Old System Builder designs
// =====================================================================================

/// Convert a System Builder design into a Model Builder diagram (same MuJoCo dynamics).
pub fn from_design(des: &builder::Design) -> Diagram {
    use builder::Kind;
    let mut d = Diagram::default();
    let w = d.add(BKind::World, [0.0, 0.0]);
    let hang = des.parts.iter().filter_map(|p| match p.kind { Kind::Pendulum { l, upright: false, .. } => Some(l), _ => None })
        .fold(0.0f64, f64::max);
    let zt = (hang + 0.25).max(0.25);
    // frame (block, port) where each part's motion lives; masses and walls also give a frame on the track
    let mut frame: HashMap<u32, (u32, String)> = HashMap::new();
    let forces: HashMap<u32, String> = des.parts.iter()
        .filter_map(|p| if let Kind::Force { on } = p.kind { Some((on, p.name.clone())) } else { None }).collect();
    let name_of = |n: &str, suffix: &str| builder::sanitize_name(&format!("{n}{suffix}"));
    for p in &des.parts {
        match p.kind {
            Kind::Wall { x } => {
                let t = d.add_named(&name_of(&p.name, "_at"), tr([x, 0.0, zt]), [0.0, 0.0]);
                d.wire(w, "F", t, "B");
                let s = d.add_named(&p.name, solid(Shape::Box, [2.0 * builder::WALL_HALF, 0.5, zt + 0.2], 1.0, Inertia::FromShape, GREY), [0.0, 0.0]);
                d.wire(t, "F", s, "R");
                frame.insert(p.id, (t, "F".into()));
            }
            Kind::Mass { x, m } => {
                let t = d.add_named(&name_of(&p.name, "_track"), tr([x, 0.0, zt]), [0.0, 0.0]);
                d.wire(w, "F", t, "B");
                let j = d.add_named(&p.name, BKind::Prismatic(JointSpec { actuated: forces.contains_key(&p.id), sense_q: true, ..JointSpec::new(Axis::X) }), [0.0, 0.0]);
                d.wire(t, "F", j, "B");
                let h = builder::MASS_HALF * 2.0;
                let s = d.add_named(&name_of(&p.name, "_body"), solid(Shape::Box, [h, h, h], m, Inertia::Custom([1e-3; 3]), BLUE), [0.0, 0.0]);
                d.wire(j, "F", s, "R");
                frame.insert(p.id, (j, "F".into()));
            }
            Kind::Rotor { x, j: jj, r, b, k } => {
                let t = d.add_named(&name_of(&p.name, "_axis"), tr([x, 0.0, zt]), [0.0, 0.0]);
                d.wire(w, "F", t, "B");
                let j = d.add_named(&p.name, BKind::Revolute(JointSpec { k, c: b, actuated: forces.contains_key(&p.id), sense_q: true, ..JointSpec::new(Axis::Z) }), [0.0, 0.0]);
                d.wire(t, "F", j, "B");
                let hub = d.add_named(&name_of(&p.name, "_hub"), solid(Shape::Cylinder, [0.045, 0.05, 0.0], 0.1, Inertia::Custom([jj; 3]), BLUE), [0.0, 0.0]);
                d.wire(j, "F", hub, "R");
                let tip = d.add_named(&name_of(&p.name, "_tip"), tr([r, 0.0, 0.0]), [0.0, 0.0]);
                d.wire(j, "F", tip, "B");
                frame.insert(p.id, (tip, "F".into()));
            }
            _ => {}
        }
    }
    for p in &des.parts {
        if let Kind::Pendulum { on, x, m, l, c, k, upright } = p.kind {
            let on_rotor = on.is_some_and(|o| des.part(o).is_some_and(|q| matches!(q.kind, Kind::Rotor { .. })));
            let (piv, port) = match on.and_then(|o| frame.get(&o).cloned()) {
                Some(f) => f,
                None => {
                    let t = d.add_named(&name_of(&p.name, "_pivot"), tr([x, 0.0, zt]), [0.0, 0.0]);
                    d.wire(w, "F", t, "B");
                    (t, "F".to_string())
                }
            };
            let axis = match (on_rotor, upright) {
                (true, true) => Axis::NX,
                (true, false) => Axis::X,
                (false, true) => Axis::Y,
                (false, false) => Axis::NY,
            };
            let j = d.add_named(&p.name, BKind::Revolute(JointSpec { k, c, actuated: forces.contains_key(&p.id), sense_q: true, ..JointSpec::new(axis) }), [0.0, 0.0]);
            d.wire(piv, &port, j, "B");
            let z = if upright { l } else { -l };
            let t = d.add_named(&name_of(&p.name, "_rod"), tr([0.0, 0.0, z]), [0.0, 0.0]);
            d.wire(j, "F", t, "B");
            let s = d.add_named(&name_of(&p.name, "_bob"), solid(Shape::Sphere, [(0.035 + 0.02 * m.sqrt()).min(0.08), 0.0, 0.0], m, Inertia::PointMass, ORANGE), [0.0, 0.0]);
            d.wire(t, "F", s, "R");
            frame.insert(p.id, (j, "F".into()));
        }
    }
    for p in &des.parts {
        let (a, b, k, c) = match p.kind {
            Kind::Spring { a, b, k } => (a, b, k, 0.0),
            Kind::Damper { a, b, c } => (a, b, 0.0, c),
            _ => continue,
        };
        if let (Some((ba, pa)), Some((bb, pb))) = (frame.get(&a).cloned(), frame.get(&b).cloned()) {
            let s = d.add_named(&p.name, BKind::SpringDamper { k, c, l0: 0.0 }, [0.0, 0.0]);
            d.wire(ba, &pa, s, "B");
            d.wire(bb, &pb, s, "F");
        }
    }
    // the inputs: one Step source per force, and a scope of every coordinate
    let joints: Vec<(u32, String)> = d.blocks.iter().filter_map(|b| match &b.kind {
        BKind::Revolute(_) => Some((b.id, "q".to_string())),
        BKind::Prismatic(_) => Some((b.id, "p".to_string())),
        _ => None,
    }).collect();
    for p in &des.parts {
        if let Kind::Force { on } = p.kind {
            let Some(target) = des.part(on).map(|q| q.name.clone()) else { continue };
            let Some(jb) = d.by_name(&target).map(|b| (b.id, matches!(b.kind, BKind::Revolute(_)))) else { continue };
            let s = d.add_named(&p.name, BKind::Step { t0: 0.5, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
            d.wire(s, "y", jb.0, if jb.1 { "t" } else { "f" });
        }
    }
    if !joints.is_empty() {
        let sc = d.add(BKind::Scope { n: joints.len().min(8) as u8 }, [0.0, 0.0]);
        for (i, (b, p)) in joints.iter().take(8).enumerate() {
            d.wire(*b, p, sc, &format!("in{}", i + 1));
        }
    }
    d.auto_layout();
    d
}
