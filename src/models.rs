//! Built-in teaching systems.
//!
//! Each system is a parameterised MJCF model plus its analytical linear model,
//! written in the SAME state ordering MuJoCo uses for linearisation:
//! `x = [q (one per DoF), q_dot, actuator activations]`, so the hand-derived
//! A, B matrices can be compared entry by entry with `mjd_transitionFD`.

use std::collections::HashMap;

use nalgebra::DMatrix;

pub const G: f64 = 9.81;

pub type Params = HashMap<&'static str, f64>;

#[derive(Clone, Debug)]
pub struct Param {
    pub key: &'static str,
    pub label: &'static str,
    pub default: f64,
    pub lo: f64,
    pub hi: f64,
    pub unit: &'static str,
    /// a count (number of masses, inputs, …): whole numbers only
    pub integer: bool,
}

const fn p(key: &'static str, label: &'static str, default: f64, lo: f64, hi: f64, unit: &'static str) -> Param {
    Param { key, label, default, lo, hi, unit, integer: false }
}

const fn count(key: &'static str, label: &'static str, default: f64, lo: f64, hi: f64) -> Param {
    Param { key, label, default, lo, hi, unit: "", integer: true }
}

/// Analytical continuous-time model  x' = A x + B u,  y = C x.
#[derive(Clone, Debug)]
pub struct Theory {
    pub a: DMatrix<f64>,
    pub b: DMatrix<f64>,
    pub state_names: Vec<String>,
    /// output (sensor) name -> C row
    pub outputs: Vec<(String, Vec<f64>)>,
    /// governing equations, one line each
    pub equations: Vec<String>,
    /// named characteristic values: "wn", "zeta", "tau", "tau_e", "K"
    pub info: Vec<(&'static str, f64)>,
}

impl Theory {
    pub fn output(&self, name: &str) -> Option<&[f64]> {
        self.outputs.iter().find(|(n, _)| n == name).map(|(_, c)| c.as_slice())
    }
    pub fn info(&self, key: &str) -> Option<f64> {
        self.info.iter().find(|(k, _)| *k == key).map(|(_, v)| *v)
    }
}

pub struct SystemDef {
    pub key: &'static str,
    pub name: &'static str,
    pub description: &'static str,
    pub params: Vec<Param>,
    pub build_xml: fn(&Params) -> String,
    pub theory: fn(&Params) -> Theory,
    pub default_output: &'static str,
    pub step_amplitude: f64,
    pub sim_time: f64,
}

impl SystemDef {
    pub fn defaults(&self) -> Params {
        self.params.iter().map(|p| (p.key, p.default)).collect()
    }
}

pub(crate) fn header(name: &str, gravity: bool) -> String {
    let grav = if gravity { "" } else { r#" gravity="0 0 0""# };
    format!(
        r#"<mujoco model="{name}">
  <option timestep="0.001" integrator="implicitfast"{grav}>
    <flag contact="disable"/>
  </option>
  <visual>
    <global offwidth="2048" offheight="2048"/>
    <quality shadowsize="4096"/>
    <headlight ambient=".35 .35 .35" diffuse=".5 .5 .5"/>
  </visual>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1=".96 .97 1" rgb2=".78 .82 .9" width="256" height="256"/>
    <texture name="grid" type="2d" builtin="checker" rgb1=".93 .93 .93" rgb2=".84 .85 .88" width="512" height="512"/>
    <material name="grid" texture="grid" texrepeat="10 10" reflectance="0.08"/>
    <material name="mass" rgba="0.16 0.44 0.84 1"/>
    <material name="mass2" rgba="0.12 0.62 0.45 1"/>
    <material name="wall" rgba="0.45 0.46 0.5 1"/>
    <material name="accent" rgba="0.92 0.42 0.12 1"/>
    <material name="rod" rgba="0.25 0.25 0.28 1"/>
  </asset>
"#
    )
}

pub(crate) const LIGHT: &str = r#"<light pos="0 -2 4" dir="0 0.4 -1" diffuse=".7 .7 .7" castshadow="true"/>"#;

fn mat(r: usize, c: usize, v: &[f64]) -> DMatrix<f64> {
    DMatrix::from_row_slice(r, c, v)
}
fn unit(n: usize, i: usize) -> Vec<f64> {
    let mut v = vec![0.0; n];
    v[i] = 1.0;
    v
}
fn s(v: &[&str]) -> Vec<String> {
    v.iter().map(|x| x.to_string()).collect()
}

// --- 1st order: mass-damper --------------------------------------------------------
fn mass_damper_xml(p: &Params) -> String {
    let (m, c) = (p["m"], p["c"]);
    header("mass_damper", false) + &format!(r#"
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="3 1 .1" pos="0 0 -0.12" material="grid"/>
    <geom name="wall" type="box" size=".03 .25 .2" pos="-0.8 0 0.08" material="wall"/>
    <site name="anchor" pos="-0.77 0 0"/>
    <body name="cart">
      <joint name="x" type="slide" axis="1 0 0" damping="{c}"/>
      <geom type="box" size=".1 .1 .1" mass="{m}" material="mass"/>
      <site name="attach" pos="-0.1 0 0"/>
    </body>
  </worldbody>
  <tendon>
    <spatial name="damper" width=".02" rgba=".5 .5 .55 1">
      <site site="anchor"/><site site="attach"/>
    </spatial>
  </tendon>
  <actuator><motor name="force" joint="x" gear="1"/></actuator>
  <sensor>
    <jointpos name="position" joint="x"/>
    <jointvel name="velocity" joint="x"/>
  </sensor>
</mujoco>"#)
}

fn mass_damper_theory(p: &Params) -> Theory {
    let (m, c) = (p["m"], p["c"]);
    Theory {
        a: mat(2, 2, &[0.0, 1.0, 0.0, -c / m]),
        b: mat(2, 1, &[0.0, 1.0 / m]),
        state_names: s(&["x", "v"]),
        outputs: vec![("position".into(), vec![1.0, 0.0]), ("velocity".into(), vec![0.0, 1.0])],
        equations: vec![
            r"m\,\dot{v} + c\,v = F".into(),
            r"G(s) = \frac{V(s)}{F(s)} = \frac{1}{m s + c} = \frac{K}{\tau s + 1}".into(),
            format!(r"\tau = \frac{{m}}{{c}} = {:.4}\ \mathrm{{s}},\qquad K = \frac{{1}}{{c}} = {:.4}\ \mathrm{{(m/s)/N}}", m / c, 1.0 / c),
        ],
        info: vec![("tau", m / c), ("K", 1.0 / c)],
    }
}

// --- 2nd order: mass-spring-damper --------------------------------------------------
fn msd_xml(p: &Params) -> String {
    let (m, k, c) = (p["m"], p["k"], p["c"]);
    header("mass_spring_damper", false) + &format!(r#"
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="3 1 .1" pos="0 0 -0.12" material="grid"/>
    <geom name="wall" type="box" size=".03 .25 .2" pos="-0.8 0 0.08" material="wall"/>
    <site name="anchor_k" pos="-0.77 0 0.05"/>
    <site name="anchor_c" pos="-0.77 0 -0.05"/>
    <body name="cart">
      <joint name="x" type="slide" axis="1 0 0" stiffness="{k}" damping="{c}"/>
      <geom type="box" size=".1 .1 .1" mass="{m}" material="mass"/>
      <site name="attach_k" pos="-0.1 0 0.05"/>
      <site name="attach_c" pos="-0.1 0 -0.05"/>
    </body>
  </worldbody>
  <tendon>
    <spatial name="spring" width=".012" rgba=".92 .62 .1 1">
      <site site="anchor_k"/><site site="attach_k"/>
    </spatial>
    <spatial name="damper" width=".02" rgba=".5 .5 .55 1">
      <site site="anchor_c"/><site site="attach_c"/>
    </spatial>
  </tendon>
  <actuator><motor name="force" joint="x" gear="1"/></actuator>
  <sensor>
    <jointpos name="position" joint="x"/>
    <jointvel name="velocity" joint="x"/>
  </sensor>
</mujoco>"#)
}

fn msd_theory(p: &Params) -> Theory {
    let (m, k, c) = (p["m"], p["k"], p["c"]);
    let wn = (k / m).sqrt();
    let zeta = c / (2.0 * (k * m).sqrt());
    Theory {
        a: mat(2, 2, &[0.0, 1.0, -k / m, -c / m]),
        b: mat(2, 1, &[0.0, 1.0 / m]),
        state_names: s(&["x", "v"]),
        outputs: vec![("position".into(), vec![1.0, 0.0]), ("velocity".into(), vec![0.0, 1.0])],
        equations: vec![
            r"m\,\ddot{x} + c\,\dot{x} + k\,x = F".into(),
            r"G(s) = \frac{X(s)}{F(s)} = \frac{1}{m s^{2} + c s + k}".into(),
            format!(r"\omega_n = \sqrt{{\frac{{k}}{{m}}}} = {wn:.4}\ \mathrm{{rad/s}},\qquad \zeta = \frac{{c}}{{2\sqrt{{km}}}} = {zeta:.4},\qquad G(0) = \frac{{1}}{{k}} = {:.4}\ \mathrm{{m/N}}", 1.0 / k),
        ],
        info: vec![("wn", wn), ("zeta", zeta), ("K", 1.0 / k)],
    }
}

// --- Pendulum ------------------------------------------------------------------------
fn pendulum_xml(p: &Params) -> String {
    let (m, l, b) = (p["m"], p["L"], p["b"]);
    let h = l + 0.35;
    header("pendulum", true) + &format!(r#"
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="3 2 .1" material="grid"/>
    <geom name="post" type="capsule" fromto="0 0.12 0 0 0.12 {h}" size=".03" material="wall"/>
    <body name="pendulum" pos="0 0 {h}">
      <joint name="theta" type="hinge" axis="0 1 0" damping="{b}"/>
      <inertial pos="0 0 {nl}" mass="{m}" diaginertia="1e-6 1e-6 1e-6"/>
      <geom type="cylinder" fromto="0 -0.03 0 0 0.12 0" size=".03" material="accent"/>
      <geom type="capsule" fromto="0 0 0 0 0 {nl}" size=".012" material="rod"/>
      <geom type="sphere" pos="0 0 {nl}" size=".06" material="mass"/>
    </body>
  </worldbody>
  <actuator><motor name="torque" joint="theta" gear="1"/></actuator>
  <sensor>
    <jointpos name="angle" joint="theta"/>
    <jointvel name="angular_velocity" joint="theta"/>
  </sensor>
</mujoco>"#, nl = -l)
}

fn pendulum_theory(p: &Params) -> Theory {
    let (m, l, b) = (p["m"], p["L"], p["b"]);
    let inertia = m * l * l + 1e-6;
    let wn = (m * G * l / inertia).sqrt();
    let zeta = b / (2.0 * inertia * wn);
    Theory {
        a: mat(2, 2, &[0.0, 1.0, -m * G * l / inertia, -b / inertia]),
        b: mat(2, 1, &[0.0, 1.0 / inertia]),
        state_names: s(&["theta", "omega"]),
        outputs: vec![("angle".into(), vec![1.0, 0.0]), ("angular_velocity".into(), vec![0.0, 1.0])],
        equations: vec![
            r"m L^{2}\,\ddot{\theta} + b\,\dot{\theta} + m g L\sin\theta = \tau \qquad \text{(nonlinear)}".into(),
            r"$\sin\theta \approx \theta$ about $\theta = 0$, so:".into(),
            r"G(s) = \frac{\Theta(s)}{T(s)} = \frac{1}{m L^{2} s^{2} + b s + m g L}".into(),
            format!(r"\omega_n = \sqrt{{\frac{{g}}{{L}}}} = {wn:.4}\ \mathrm{{rad/s}},\qquad \zeta = \frac{{b}}{{2 m L^{{2}}\omega_n}} = {zeta:.4}"),
        ],
        info: vec![("wn", wn), ("zeta", zeta), ("K", 1.0 / (m * G * l))],
    }
}

// --- Two-mass system -----------------------------------------------------------------
fn two_mass_xml(p: &Params) -> String {
    let (m1, m2, k1, k2, c1, c2) = (p["m1"], p["m2"], p["k1"], p["k2"], p["c1"], p["c2"]);
    header("two_mass", false) + &format!(r#"
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="3 1 .1" pos="0 0 -0.12" material="grid"/>
    <geom name="wall" type="box" size=".03 .25 .2" pos="-0.8 0 0.08" material="wall"/>
    <site name="anchor" pos="-0.77 0 0"/>
    <body name="mass1">
      <joint name="x1" type="slide" axis="1 0 0" stiffness="{k1}" damping="{c1}"/>
      <geom type="box" size=".09 .09 .09" mass="{m1}" material="mass"/>
      <site name="m1_left" pos="-0.09 0 0"/>
      <site name="m1_right" pos="0.09 0 0"/>
    </body>
    <body name="mass2" pos="0.7 0 0">
      <joint name="x2" type="slide" axis="1 0 0"/>
      <geom type="box" size=".08 .08 .08" mass="{m2}" material="mass2"/>
      <site name="m2_left" pos="-0.08 0 0"/>
    </body>
  </worldbody>
  <tendon>
    <fixed name="coupling" stiffness="{k2}" damping="{c2}">
      <joint joint="x2" coef="1"/><joint joint="x1" coef="-1"/>
    </fixed>
    <spatial name="spring1" width=".012" rgba=".92 .62 .1 1">
      <site site="anchor"/><site site="m1_left"/>
    </spatial>
    <spatial name="spring2" width=".012" rgba=".92 .62 .1 1">
      <site site="m1_right"/><site site="m2_left"/>
    </spatial>
  </tendon>
  <actuator><motor name="force_on_m2" joint="x2" gear="1"/></actuator>
  <sensor>
    <jointpos name="x1" joint="x1"/>
    <jointpos name="x2" joint="x2"/>
    <jointvel name="v1" joint="x1"/>
    <jointvel name="v2" joint="x2"/>
  </sensor>
</mujoco>"#)
}

fn two_mass_theory(p: &Params) -> Theory {
    let (m1, m2, k1, k2, c1, c2) = (p["m1"], p["m2"], p["k1"], p["k2"], p["c1"], p["c2"]);
    let a = mat(4, 4, &[
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
        -(k1 + k2) / m1, k2 / m1, -(c1 + c2) / m1, c2 / m1,
        k2 / m2, -k2 / m2, c2 / m2, -c2 / m2,
    ]);
    Theory {
        a,
        b: mat(4, 1, &[0.0, 0.0, 0.0, 1.0 / m2]),
        state_names: s(&["x1", "x2", "v1", "v2"]),
        outputs: vec![("x1".into(), unit(4, 0)), ("x2".into(), unit(4, 1)), ("v1".into(), unit(4, 2)), ("v2".into(), unit(4, 3))],
        equations: vec![
            r"\begin{aligned} m_1\ddot{x}_1 &= -k_1 x_1 - c_1\dot{x}_1 + k_2(x_2 - x_1) + c_2(\dot{x}_2 - \dot{x}_1) \\ m_2\ddot{x}_2 &= -k_2(x_2 - x_1) - c_2(\dot{x}_2 - \dot{x}_1) + F \end{aligned}".into(),
            r"Fourth-order system with two resonances. The force acts on $m_2$: $X_2(s)/F(s)$ has an anti-resonance (a pair of lightly damped zeros, where $m_1$ on $k_1$ absorbs the motion), while $X_1(s)/F(s)$ has only one real zero.".into(),
        ],
        info: vec![],
    }
}

// --- Cart-pole -----------------------------------------------------------------------
/// Drawn like a lab rig: the cart runs on linear bearings along two steel shafts, over a beam with a
/// scale (a mark every 0.1 m) on trestles, and the pole hangs on a shaft in front of the cart, so it
/// can swing all the way round. The dynamics are the point masses M and m of the equations only (the
/// `<inertial>` elements): motion in a plane does not depend on where the parts sit across it.
fn cartpole_xml(p: &Params) -> String {
    let (mc, m, l, b) = (p["M"], p["m"], p["l"], p["b"]);
    // the floor lies below the hanging pole; the track is longer than the default run travels
    let (floor, half) = (-(l + 0.2), 6.0);
    // the size of the weight at the pole's end follows its mass (drawn larger than solid brass)
    let r = (0.045 * (m / 0.2).cbrt()).clamp(0.02, 0.09);
    // group 1: scenery that does not set the 3-D view's framing (View3D::reset_camera)
    let mut track = String::new();
    let mut add = |g: String| track += &format!("    <geom {g} group=\"1\"/>\n");
    for y in [-0.06, 0.06] {
        add(format!("type=\"cylinder\" fromto=\"{} {y} -.055 {half} {y} -.055\" size=\".009\" material=\"steel\"", -half));
    }
    add(format!("name=\"rail\" type=\"box\" size=\"{half} .075 .016\" pos=\"0 0 -.092\" material=\"beam\""));
    add(format!("type=\"box\" size=\"{half} .0015 .012\" pos=\"0 -.0765 -.092\" material=\"scale\""));
    let marks = (half * 10.0) as i32 - 1;
    for i in -marks..=marks {
        let h = if i % 5 == 0 { 0.012 } else { 0.006 };
        add(format!("type=\"box\" size=\".0012 .0006 {h}\" pos=\"{} -.0785 {}\" material=\"black\"", i as f64 / 10.0, -0.104 + h));
    }
    for x in [-half - 0.02, half + 0.02] {
        add(format!("type=\"box\" size=\".02 .11 .05\" pos=\"{x} 0 -.075\" material=\"black\""));
    }
    for k in -4..4 {
        let x = 0.75 + 1.5 * k as f64;
        add(format!("type=\"box\" size=\".03 .07 .008\" pos=\"{x} 0 -.116\" material=\"black\""));
        for y in [-1.0, 1.0] {
            add(format!("type=\"capsule\" fromto=\"{x} {} -.124 {x} {} {}\" size=\".014\" material=\"black\"", 0.05 * y, 0.2 * y, floor + 0.02));
            add(format!("type=\"cylinder\" fromto=\"{x} {y} {floor} {x} {y} {}\" size=\".025\" material=\"black\"", floor + 0.02, y = 0.2 * y));
        }
        let z = floor + 0.35 * (-0.124 - floor);
        add(format!("type=\"capsule\" fromto=\"{x} -.1475 {z} {x} .1475 {z}\" size=\".009\" material=\"black\""));
    }
    let mut cart = String::new();
    for x in [-0.09, 0.09] {
        for y in [-0.06, 0.06] {
            cart += &format!("      <geom type=\"box\" size=\".03 .02 .016\" pos=\"{x} {y} -.05\" material=\"black\"/>\n");
            cart += &format!("      <geom type=\"cylinder\" size=\".006 .003\" pos=\"{} {} .02\" material=\"steel\"/>\n", 1.25 * x, 1.1 * y);
        }
    }
    header("cart_pole", true) + &format!(r#"
  <asset>
    <material name="floor" texture="grid" texrepeat="1.6667 1.6667" texuniform="true"/>
    <material name="steel" rgba="0.72 0.74 0.78 1" specular="0.9" shininess="0.8"/>
    <material name="beam" rgba="0.62 0.64 0.67 1" specular="0.5" shininess="0.4"/>
    <material name="black" rgba="0.09 0.09 0.1 1" specular="0.4" shininess="0.5"/>
    <material name="brass" rgba="0.6 0.44 0.16 1" specular="0.3" shininess="0.6"/>
    <material name="scale" rgba="0.96 0.96 0.93 1" specular="0.1"/>
  </asset>
  <statistic extent="3"/>
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="9 5 .1" pos="0 0 {floor}" material="floor"/>
{track}    <body name="cart">
      <joint name="x" type="slide" axis="1 0 0" damping="{b}"/>
      <inertial pos="0 0 0" mass="{mc}" diaginertia="{i} {i} {i}"/>
      <geom type="box" size=".13 .085 .022" pos="0 0 -.012" material="mass"/>
      <geom type="box" size=".14 .09 .004" pos="0 0 .014" material="beam"/>
{cart}      <geom type="box" size=".028 .055 .03" pos="0 -.015 0" material="black"/>
      <geom type="box" size=".045 .03 .018" pos="0 .045 .036" material="black"/>
      <geom type="cylinder" fromto="0 -.07 0 0 -.1 0" size=".026" material="steel"/>
      <geom type="cylinder" fromto="0 -.1 0 0 -.13 0" size=".007" material="steel"/>
      <geom type="box" size=".003 .0015 .016" pos="0 -.0875 -.045" material="accent"/>
      <body name="pole">
        <joint name="theta" type="hinge" axis="0 1 0"/>
        <inertial pos="0 0 {l}" mass="{m}" diaginertia="1e-6 1e-6 1e-6"/>
        <geom type="cylinder" fromto="0 -.112 0 0 -.142 0" size=".02" material="black"/>
        <geom type="cylinder" fromto="0 -.127 0 0 -.127 {l}" size=".008" material="rod"/>
        <geom type="cylinder" fromto="0 {y0} {l} 0 {y1} {l}" size="{r}" material="brass"/>
        <geom type="cylinder" fromto="0 {y2} {l} 0 -.127 {l}" size="{rb}" material="black"/>
      </body>
    </body>
  </worldbody>
  <actuator><motor name="force" joint="x" gear="1"/></actuator>
  <sensor>
    <jointpos name="cart_position" joint="x"/>
    <jointpos name="pole_angle" joint="theta"/>
    <jointvel name="cart_velocity" joint="x"/>
    <jointvel name="pole_rate" joint="theta"/>
  </sensor>
</mujoco>"#, i = 0.01 * mc, y0 = -0.127 - 0.75 * r, y1 = -0.127 + 0.4 * r, y2 = -0.13 - 0.75 * r, rb = 0.3 * r)
}

fn cartpole_theory(p: &Params) -> Theory {
    let (mc, m, l, b) = (p["M"], p["m"], p["l"], p["b"]);
    let a = mat(4, 4, &[
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
        0.0, -m * G / mc, -b / mc, 0.0,
        0.0, (mc + m) * G / (mc * l), b / (mc * l), 0.0,
    ]);
    Theory {
        a,
        b: mat(4, 1, &[0.0, 0.0, 1.0 / mc, -1.0 / (mc * l)]),
        state_names: s(&["x", "theta", "x_dot", "theta_dot"]),
        outputs: vec![
            ("cart_position".into(), unit(4, 0)), ("pole_angle".into(), unit(4, 1)),
            ("cart_velocity".into(), unit(4, 2)), ("pole_rate".into(), unit(4, 3)),
        ],
        equations: vec![
            r"Point mass $m$ on a massless pole of length $l$, cart mass $M$, cart friction $b$; $\theta = 0$ is UPRIGHT (unstable).".into(),
            r"\begin{aligned} (M+m)\,\ddot{x} + m l\cos\theta\,\ddot{\theta} - m l\sin\theta\,\dot{\theta}^{2} &= F - b\,\dot{x} \\ m l\cos\theta\,\ddot{x} + m l^{2}\,\ddot{\theta} - m g l\sin\theta &= 0 \end{aligned}".into(),
            r"Linearised about $\theta = 0$:".into(),
            r"\ddot{x} = \frac{F - b\,\dot{x} - m g\,\theta}{M},\qquad \ddot{\theta} = \frac{(M+m)\,g\,\theta - F + b\,\dot{x}}{M l}".into(),
        ],
        info: vec![],
    }
}

// --- Furuta (rotary inverted) pendulum ----------------------------------------------
// A motor turns a horizontal arm (angle φ about the vertical); at the arm's tip a pendulum swings
// about the arm's own axis (angle θ, 0 = upright). Point mass m at distance l, arm inertia J.
fn furuta_xml(p: &Params) -> String {
    let (j, r, m, l, b, c) = (p["J"], p["r"], p["m"], p["l"], p["b"], p["c"]);
    let h = 0.45;
    header("furuta_pendulum", true) + &format!(r#"
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="2 2 .1" material="grid"/>
    <geom name="base" type="cylinder" fromto="0 0 0 0 0 0.04" size=".16" material="wall"/>
    <geom name="post" type="cylinder" fromto="0 0 0.04 0 0 {hp}" size=".045" material="wall"/>
    <body name="arm" pos="0 0 {h}">
      <joint name="phi" type="hinge" axis="0 0 1" damping="{b}"/>
      <inertial pos="0 0 0" mass="0.1" diaginertia="{j} {j} {j}"/>
      <geom type="cylinder" fromto="0 0 -0.035 0 0 0.02" size=".05" material="mass"/>
      <geom type="capsule" fromto="0 0 0 {r} 0 0" size=".014" material="rod"/>
      <body name="pendulum" pos="{r} 0 0">
        <joint name="theta" type="hinge" axis="-1 0 0" damping="{c}"/>
        <inertial pos="0 0 {l}" mass="{m}" diaginertia="1e-6 1e-6 1e-6"/>
        <geom type="cylinder" fromto="-0.012 0 0 0.03 0 0" size=".024" material="accent"/>
        <geom type="capsule" fromto="0.03 0 0 0.03 0 {l}" size=".009" material="rod"/>
        <geom type="sphere" pos="0.03 0 {l}" size=".032" material="accent"/>
      </body>
    </body>
  </worldbody>
  <actuator><motor name="torque" joint="phi" gear="1"/></actuator>
  <sensor>
    <jointpos name="arm_angle" joint="phi"/>
    <jointpos name="pendulum_angle" joint="theta"/>
    <jointvel name="arm_rate" joint="phi"/>
    <jointvel name="pendulum_rate" joint="theta"/>
  </sensor>
</mujoco>"#, hp = h - 0.035)
}

fn furuta_theory(p: &Params) -> Theory {
    let (j, r, m, l, b, c) = (p["J"], p["r"], p["m"], p["l"], p["b"], p["c"]);
    // linearised about θ = 0:  M q̈ + C q̇ + K q = [τ, 0],  q = [φ, θ]
    // (1e-6: the tiny rotational inertia given to the point mass in the MJCF)
    let m11 = j + m * r * r + 1e-6;
    let m12 = m * r * l;
    let m22 = m * l * l + 1e-6;
    let det = m11 * m22 - m12 * m12;
    let (i11, i12, i22) = (m22 / det, -m12 / det, m11 / det);
    let mgl = m * G * l;
    let a = mat(4, 4, &[
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
        0.0, i12 * mgl, -i11 * b, -i12 * c,
        0.0, i22 * mgl, -i12 * b, -i22 * c,
    ]);
    // the unstable pole with the friction b, c (the largest real eigenvalue of A)
    let unstable = crate::linalg::eig(&a).iter().map(|z| z.re).fold(f64::NEG_INFINITY, f64::max);
    Theory {
        a,
        b: mat(4, 1, &[0.0, 0.0, i11, i12]),
        state_names: s(&["phi", "theta", "phi_dot", "theta_dot"]),
        outputs: vec![
            ("arm_angle".into(), unit(4, 0)), ("pendulum_angle".into(), unit(4, 1)),
            ("arm_rate".into(), unit(4, 2)), ("pendulum_rate".into(), unit(4, 3)),
        ],
        equations: vec![
            r"Arm angle $\varphi$ (inertia $J$, length $r$, friction $b$), pendulum angle $\theta$ (point mass $m$ at $l$, hinge damping $c$); $\theta = 0$ is UPRIGHT (unstable).".into(),
            r"\begin{aligned} \left(J + m r^{2} + m l^{2}\sin^{2}\theta\right)\ddot{\varphi} + m r l\cos\theta\,\ddot{\theta} - m r l\sin\theta\,\dot{\theta}^{2} + 2 m l^{2}\sin\theta\cos\theta\,\dot{\varphi}\dot{\theta} + b\,\dot{\varphi} &= \tau \\ m r l\cos\theta\,\ddot{\varphi} + m l^{2}\,\ddot{\theta} - m l^{2}\sin\theta\cos\theta\,\dot{\varphi}^{2} - m g l\sin\theta + c\,\dot{\theta} &= 0 \end{aligned}".into(),
            r"Linearised about $\theta = 0$ ($\sin\theta \approx \theta$, $\cos\theta \approx 1$, products of rates $\approx 0$):".into(),
            r"\begin{bmatrix} J + m r^{2} & m r l \\ m r l & m l^{2} \end{bmatrix} \begin{bmatrix} \ddot{\varphi} \\ \ddot{\theta} \end{bmatrix} + \begin{bmatrix} b & 0 \\ 0 & c \end{bmatrix} \begin{bmatrix} \dot{\varphi} \\ \dot{\theta} \end{bmatrix} + \begin{bmatrix} 0 & 0 \\ 0 & -m g l \end{bmatrix} \begin{bmatrix} \varphi \\ \theta \end{bmatrix} = \begin{bmatrix} \tau \\ 0 \end{bmatrix}".into(),
            format!(r"Upright pole alone: $\sqrt{{g/l}}$ = {:.3} rad/s. Coupled to the arm and without friction, the unstable pole moves to $\sqrt{{m g l\,(J + m r^{{2}})/\det M}}$ = {:.3} rad/s; with the friction $b$ and $c$ it is {:.3} rad/s (the positive eigenvalue of $A$).", (G / l).sqrt(), (mgl * m11 / det).sqrt(), unstable),
        ],
        info: vec![],
    }
}

// --- DC motor ------------------------------------------------------------------------
// Armature resistance R and motor constant K (torque per ampere = back-EMF per rad/s). The coil
// inductance is lumped into τe, a first-order lag of the applied voltage (amplifier and coil; exact as
// L → 0): the lagged voltage v is the actuator's activation, the current is i = (v − Kω)/R and the
// torque K·i = (K/R)·v − (K²/R)·ω, i.e. gain K/R and an affine velocity bias −K²/R (the back-EMF).
fn dc_motor_xml(p: &Params) -> String {
    let (j, b, k, r, te) = (p["J"], p["b"], p["K"], p["R"], p["tau_e"]);
    let (g, bemf) = (k / r, -k * k / r);
    header("dc_motor", true) + &format!(r#"
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="2 1 .1" material="grid"/>
    <geom name="stator" type="cylinder" fromto="0 0.06 0.45 0 0.3 0.45" size=".12" material="wall"/>
    <body name="rotor" pos="0 0 0.45">
      <joint name="theta" type="hinge" axis="0 1 0" damping="{b}"/>
      <inertial pos="0 0 0" mass="1" diaginertia="{j} {j} {j}"/>
      <geom type="cylinder" fromto="0 -0.04 0 0 0.06 0" size=".25" material="mass"/>
      <geom type="box" pos="0.17 -0.05 0" size=".07 .012 .025" material="accent"/>
    </body>
  </worldbody>
  <actuator>
    <general name="voltage" joint="theta" dyntype="filterexact" dynprm="{te}" actearly="true"
             gaintype="fixed" gainprm="{g}" biastype="affine" biasprm="0 0 {bemf}"/>
  </actuator>
  <sensor>
    <jointpos name="angle" joint="theta"/>
    <jointvel name="speed" joint="theta"/>
    <actuatorfrc name="torque" actuator="voltage"/>
  </sensor>
</mujoco>"#)
}

fn dc_motor_theory(p: &Params) -> Theory {
    let (j, b, k, r, te) = (p["J"], p["b"], p["K"], p["R"], p["tau_e"]);
    let beff = b + k * k / r; // friction plus the back-EMF's electrical damping
    let tm = j / beff;
    Theory {
        a: mat(3, 3, &[0.0, 1.0, 0.0, 0.0, -beff / j, k / (r * j), 0.0, 0.0, -1.0 / te]),
        b: mat(3, 1, &[0.0, 0.0, 1.0 / te]),
        state_names: s(&["theta", "omega", "v_lag"]),
        outputs: vec![("angle".into(), unit(3, 0)), ("speed".into(), unit(3, 1)),
                      ("torque".into(), vec![0.0, -k * k / r, k / r])],
        equations: vec![
            r"Armature resistance $R$, motor constant $K$ (torque $K i$, back-EMF $K\omega$). The coil inductance is lumped into $\tau_e$, a first-order lag of the applied voltage $V$ (exact as $L \to 0$); the lagged voltage $v$ is the electrical lag state [V]:".into(),
            r"\tau_e\,\frac{dv}{dt} + v = V,\qquad i = \frac{v - K\omega}{R},\qquad J\,\frac{d\omega}{dt} + b\,\omega = K\,i".into(),
            r"G(s) = \frac{\Omega(s)}{V(s)} = \frac{K/R}{(\tau_e s + 1)\left(J s + b + K^{2}/R\right)}".into(),
            format!(r"\tau_m = \frac{{J}}{{b + K^{{2}}/R}} = {tm:.4}\ \mathrm{{s}},\qquad \tau_e = {te:.4}\ \mathrm{{s}},\qquad G(0) = \frac{{K}}{{R b + K^{{2}}}} = {:.4}\ \mathrm{{(rad/s)/V}}", k / (r * b + k * k)),
            r"The current is not a MuJoCo sensor: read it as $i = \tau/K$ from the torque output.".into(),
        ],
        info: vec![("tau", tm), ("tau_e", te), ("K", k / (r * b + k * k))],
    }
}

// --- Coupled masses (MIMO) -------------------------------------------------------------
// N equal masses in a row between two walls, every neighbour pair (and each end to its wall) joined
// by a spring k; each mass has damping c to ground. Forces act on `n_in` of the masses, positions of
// `n_out` of them are measured: a MIMO plant whose size the user sets.

/// (masses, inputs, outputs), clamped to valid sizes.
pub fn masses_dims(p: &Params) -> (usize, usize, usize) {
    let n = (p["N"].round() as usize).clamp(1, 6);
    let ni = (p["n_in"].round() as usize).clamp(1, n);
    let no = (p["n_out"].round() as usize).clamp(1, n);
    (n, ni, no)
}

/// `k` of `n` masses spread evenly along the chain (0-based): 2 of 3 → the 1st and 3rd.
pub fn spread(k: usize, n: usize) -> Vec<usize> {
    if k <= 1 || n <= 1 {
        return vec![0];
    }
    (0..k).map(|j| ((j * (n - 1)) as f64 / (k - 1) as f64).round() as usize).collect()
}

fn masses_xml(p: &Params) -> String {
    let (n, ni, no) = masses_dims(p);
    let (m, k, c) = (p["m"], p["k"], p["c"]);
    let gap = 0.5;
    let x0 = -(n as f64 - 1.0) * gap / 2.0;
    let (wl, wr) = (x0 - 0.5, x0 + (n as f64 - 1.0) * gap + 0.5);
    let mut bodies = String::new();
    for i in 0..n {
        // the end masses are tied to their wall by the joint's own spring
        let ks = if n == 1 { 2.0 * k } else if i == 0 || i == n - 1 { k } else { 0.0 };
        let matl = if i % 2 == 0 { "mass" } else { "mass2" };
        bodies += &format!(r#"
    <body name="mass{j}" pos="{x} 0 0">
      <joint name="x{j}" type="slide" axis="1 0 0" stiffness="{ks}" damping="{c}"/>
      <geom type="box" size=".08 .08 .08" mass="{m}" material="{matl}"/>
      <site name="m{j}_left" pos="-0.08 0 0"/>
      <site name="m{j}_right" pos="0.08 0 0"/>
    </body>"#, j = i + 1, x = x0 + i as f64 * gap);
    }
    let mut tendons = String::new();
    for i in 1..n {
        tendons += &format!(r#"
    <fixed name="k{i}{j}" stiffness="{k}">
      <joint joint="x{j}" coef="1"/><joint joint="x{i}" coef="-1"/>
    </fixed>"#, j = i + 1);
    }
    let spring = |a: &str, b: &str| format!(r#"
    <spatial width=".012" rgba=".92 .62 .1 1"><site site="{a}"/><site site="{b}"/></spatial>"#);
    tendons += &spring("left_anchor", "m1_left");
    for i in 1..n {
        tendons += &spring(&format!("m{i}_right"), &format!("m{}_left", i + 1));
    }
    tendons += &spring(&format!("m{n}_right"), "right_anchor");
    let acts: String = spread(ni, n).iter().map(|&i| format!(r#"<motor name="F{j}" joint="x{j}" gear="1"/>"#, j = i + 1)).collect();
    let sens: String = spread(no, n).iter().map(|&i| format!(r#"<jointpos name="x{j}" joint="x{j}"/>"#, j = i + 1)).collect();
    header("coupled_masses", false) + &format!(r#"
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="4 1 .1" pos="0 0 -0.12" material="grid"/>
    <geom name="wall_left" type="box" size=".03 .25 .2" pos="{wl} 0 0.08" material="wall"/>
    <geom name="wall_right" type="box" size=".03 .25 .2" pos="{wr} 0 0.08" material="wall"/>
    <site name="left_anchor" pos="{al} 0 0"/>
    <site name="right_anchor" pos="{ar} 0 0"/>{bodies}
  </worldbody>
  <tendon>{tendons}
  </tendon>
  <actuator>{acts}</actuator>
  <sensor>{sens}</sensor>
</mujoco>"#, al = wl + 0.03, ar = wr - 0.03)
}

fn masses_theory(p: &Params) -> Theory {
    let (n, ni, no) = masses_dims(p);
    let (m, k, c) = (p["m"], p["k"], p["c"]);
    let mut a = DMatrix::zeros(2 * n, 2 * n);
    for i in 0..n {
        a[(i, n + i)] = 1.0;
        // every mass has two springs (neighbours or walls)
        a[(n + i, i)] = -2.0 * k / m;
        if i > 0 {
            a[(n + i, i - 1)] = k / m;
        }
        if i + 1 < n {
            a[(n + i, i + 1)] = k / m;
        }
        a[(n + i, n + i)] = -c / m;
    }
    let ins = spread(ni, n);
    let mut b = DMatrix::zeros(2 * n, ins.len());
    for (j, &i) in ins.iter().enumerate() {
        b[(n + i, j)] = 1.0 / m;
    }
    let state_names = (1..=n).map(|i| format!("x{i}")).chain((1..=n).map(|i| format!("v{i}"))).collect();
    let outputs = spread(no, n).iter().map(|&i| (format!("x{}", i + 1), unit(2 * n, i))).collect();
    Theory {
        a,
        b,
        state_names,
        outputs,
        equations: vec![
            r"m\,\ddot{x}_i = k\,(x_{i-1} - 2x_i + x_{i+1}) - c\,\dot{x}_i + F_i, \qquad x_0 = x_{N+1} = 0 \ (\text{walls})".into(),
            r"\dot{\mathbf{x}} = A\,\mathbf{x} + B\,\mathbf{u}, \quad \mathbf{y} = C\,\mathbf{x} \quad \text{(a MIMO plant)}".into(),
            r"G(s) = C\,(sI - A)^{-1}B \quad \text{(one transfer function per input–output pair)}".into(),
        ],
        info: vec![],
    }
}

pub fn systems() -> &'static [SystemDef] {
    use std::sync::OnceLock;
    static S: OnceLock<Vec<SystemDef>> = OnceLock::new();
    S.get_or_init(|| vec![
        SystemDef {
            key: "mass_damper", name: "Mass-damper (1st order)",
            description: "A mass sliding against viscous friction. Force in, velocity out: the textbook first-order lag with time constant τ = m/c.",
            params: vec![p("m", "Mass m", 1.0, 0.1, 10.0, "kg"), p("c", "Damping c", 2.0, 0.1, 20.0, "N·s/m")],
            build_xml: mass_damper_xml, theory: mass_damper_theory, default_output: "velocity",
            step_amplitude: 1.0, sim_time: 4.0,
        },
        SystemDef {
            key: "msd", name: "Mass-spring-damper",
            description: "The classic second-order system. Vary k and c to move between under-, critically- and over-damped responses.",
            params: vec![p("m", "Mass m", 1.0, 0.1, 10.0, "kg"), p("k", "Stiffness k", 20.0, 1.0, 500.0, "N/m"),
                         p("c", "Damping c", 2.0, 0.0, 50.0, "N·s/m")],
            build_xml: msd_xml, theory: msd_theory, default_output: "position", step_amplitude: 5.0, sim_time: 5.0,
        },
        SystemDef {
            key: "pendulum", name: "Damped pendulum",
            description: "A point-mass pendulum. Linear about θ = 0 only for small angles: try large initial angles, or start it upright (θ = π) to see an unstable equilibrium.",
            params: vec![p("m", "Mass m", 1.0, 0.1, 5.0, "kg"), p("L", "Length L", 1.0, 0.2, 2.0, "m"),
                         p("b", "Pivot damping b", 0.5, 0.0, 10.0, "N·m·s/rad")],
            build_xml: pendulum_xml, theory: pendulum_theory, default_output: "angle", step_amplitude: 2.0, sim_time: 8.0,
        },
        SystemDef {
            key: "two_mass", name: "Two-mass spring system",
            description: "Two masses coupled by springs and dampers (4th order). Force acts on mass 2. Shows two resonance peaks in the Bode plot.",
            params: vec![p("m1", "Mass m1", 1.0, 0.1, 10.0, "kg"), p("m2", "Mass m2", 0.5, 0.1, 10.0, "kg"),
                         p("k1", "Stiffness k1", 40.0, 1.0, 500.0, "N/m"), p("k2", "Stiffness k2", 20.0, 1.0, 500.0, "N/m"),
                         p("c1", "Damping c1", 0.5, 0.0, 20.0, "N·s/m"), p("c2", "Damping c2", 0.2, 0.0, 20.0, "N·s/m")],
            build_xml: two_mass_xml, theory: two_mass_theory, default_output: "x2", step_amplitude: 5.0, sim_time: 8.0,
        },
        SystemDef {
            key: "cartpole", name: "Cart-pole (inverted pendulum)",
            description: "Pole is upright at θ = 0, an unstable equilibrium. Good for linearisation (compare with θ = π) and for feedback-control experiments.",
            params: vec![p("M", "Cart mass M", 1.0, 0.1, 10.0, "kg"), p("m", "Pole mass m", 0.2, 0.01, 5.0, "kg"),
                         p("l", "Pole length l", 0.6, 0.1, 2.0, "m"), p("b", "Cart friction b", 0.1, 0.0, 10.0, "N·s/m")],
            build_xml: cartpole_xml, theory: cartpole_theory, default_output: "pole_angle", step_amplitude: 1.0, sim_time: 3.0,
        },
        SystemDef {
            key: "furuta", name: "Furuta pendulum (rotary inverted)",
            description: "A motor turns a horizontal arm; a pendulum swings at its tip, across the arm. θ = 0 is upright (unstable). An underactuated benchmark: one torque, two angles. Compare θ = 0 with θ = π on the Linearisation tab.",
            params: vec![p("J", "Arm inertia J", 0.01, 0.001, 0.5, "kg·m²"), p("r", "Arm length r", 0.3, 0.05, 1.0, "m"),
                         p("m", "Pendulum mass m", 0.1, 0.01, 2.0, "kg"), p("l", "Pendulum length l", 0.3, 0.05, 1.0, "m"),
                         p("b", "Arm friction b", 0.01, 0.0, 1.0, "N·m·s"), p("c", "Pendulum damping c", 0.0005, 0.0, 0.05, "N·m·s")],
            build_xml: furuta_xml, theory: furuta_theory, default_output: "pendulum_angle", step_amplitude: 0.01, sim_time: 0.8,
        },
        SystemDef {
            key: "dc_motor", name: "DC motor",
            description: "Rotor inertia J with viscous friction b, armature resistance R and motor constant K (torque K·i, back-EMF K·ω), driven through a first-order lag τe of the applied voltage (amplifier and coil; MuJoCo actuator 'filter' dynamics). Voltage in, speed out.",
            params: vec![p("J", "Rotor inertia J", 0.01, 0.001, 1.0, "kg·m²"), p("b", "Friction b", 0.02, 0.001, 1.0, "N·m·s"),
                         p("R", "Resistance R", 1.0, 0.05, 20.0, "Ω"), p("K", "Motor constant K", 0.05, 0.001, 1.0, "N·m/A"),
                         p("tau_e", "Voltage lag τe", 0.05, 0.002, 1.0, "s")],
            build_xml: dc_motor_xml, theory: dc_motor_theory, default_output: "speed", step_amplitude: 10.0, sim_time: 3.0,
        },
        SystemDef {
            key: "masses", name: "Coupled masses (MIMO)",
            description: "A row of equal masses joined by springs between two walls. Set how many masses there are, how many of them get a force (inputs) and how many positions are measured (outputs): a MIMO plant. On the Control tab, tick several inputs and outputs in the plant block.",
            params: vec![count("N", "Masses N", 3.0, 1.0, 6.0), count("n_in", "Inputs (forces)", 2.0, 1.0, 6.0),
                         count("n_out", "Outputs (positions)", 2.0, 1.0, 6.0), p("m", "Mass m", 1.0, 0.1, 10.0, "kg"),
                         p("k", "Stiffness k", 20.0, 1.0, 500.0, "N/m"), p("c", "Damping c", 2.0, 0.0, 50.0, "N·s/m")],
            build_xml: masses_xml, theory: masses_theory, default_output: "x1", step_amplitude: 1.0, sim_time: 5.0,
        },
    ])
}

pub fn system(key: &str) -> Option<&'static SystemDef> {
    systems().iter().find(|s| s.key == key)
}
