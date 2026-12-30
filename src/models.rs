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

/// The materials of the machine parts: steel, black, brass, and a floor of tiles without a mirror image.
const PARTS: &str = r#"<material name="floor" texture="grid" texrepeat="1.6667 1.6667" texuniform="true"/>
    <material name="steel" rgba="0.72 0.74 0.78 1" specular="0.9" shininess="0.8"/>
    <material name="beam" rgba="0.62 0.64 0.67 1" specular="0.5" shininess="0.4"/>
    <material name="black" rgba="0.09 0.09 0.1 1" specular="0.4" shininess="0.5"/>
    <material name="brass" rgba="0.6 0.44 0.16 1" specular="0.3" shininess="0.6"/>"#;

/// The ruler's black and white fields (0.1 m each), for [`ruler`].
const RULER: &str = r#"<texture name="scale" type="2d" builtin="checker" rgb1=".96 .96 .93" rgb2=".09 .09 .1" width="256" height="256"/>
    <material name="scale" texture="scale" texrepeat="5 5" texuniform="true" specular=".1"/>"#;

/// The floor under the carts' wheels [m].
const CART_FLOOR: f64 = -0.12;

/// A concrete wall with its face at `x` (`side` −1: the wall is on the left), and a bolted steel
/// plate for the spring or the damper. Look only, as all parts here: the masses are on the carts' boxes.
fn wall(name: &str, x: f64, side: f64) -> String {
    let mut g = format!("<geom name=\"{name}\" type=\"box\" size=\".05 .3 .24\" pos=\"{} 0 {}\" material=\"wall\"/>\n", r4(x + side * 0.056), CART_FLOOR + 0.24);
    g += &format!("    <geom type=\"box\" size=\".003 .12 .09\" pos=\"{} 0 0\" material=\"steel\"/>\n", r4(x + side * 0.003));
    for (y, z) in [(-0.1, -0.07), (0.1, -0.07), (-0.1, 0.07), (0.1, 0.07)] {
        g += &format!("    <geom type=\"cylinder\" fromto=\"{x} {y} {z} {} {y} {z}\" size=\".008\" material=\"black\"/>\n", r4(x - side * 0.006));
    }
    g
}

/// A ruler on the floor in front of the carts, from `x0` to `x1`.
fn ruler(x0: f64, x1: f64) -> String {
    format!("<geom type=\"box\" size=\"{} .012 .002\" pos=\"{} -.2 {}\" material=\"scale\" group=\"1\"/>\n",
            r4((x1 - x0) / 2.0), r4((x0 + x1) / 2.0), CART_FLOOR + 0.002)
}

/// What makes a box of half-size `h` a cart: four wheels on the floor, a steel plate at the ends
/// that carry a spring or damper (`ends`: −1 left, 1 right), and a pointer to the ruler.
fn cart_parts(h: f64, ends: &[f64]) -> String {
    let mut g = String::new();
    let (rw, z) = (0.032, CART_FLOOR + 0.032);
    for x in [-0.6 * h, 0.6 * h] {
        for s in [-1.0, 1.0] {
            g += &format!("      <geom type=\"cylinder\" fromto=\"{x} {} {z} {x} {} {z}\" size=\"{rw}\" material=\"black\" mass=\"0\"/>\n",
                          r4(s * (h + 0.002)), r4(s * (h + 0.022)), x = r4(x), z = r4(z));
            g += &format!("      <geom type=\"cylinder\" fromto=\"{x} {} {z} {x} {} {z}\" size=\".014\" material=\"steel\" mass=\"0\"/>\n",
                          r4(s * (h + 0.022)), r4(s * (h + 0.025)), x = r4(x), z = r4(z));
        }
    }
    for e in ends {
        g += &format!("      <geom type=\"box\" size=\".003 {} {}\" pos=\"{} 0 0\" material=\"steel\" mass=\"0\"/>\n",
                      r4(0.75 * h), r4(0.75 * h), r4(e * (h - 0.002)));
    }
    g += &format!("      <geom type=\"box\" size=\".003 {} .003\" pos=\"0 {} {}\" material=\"accent\" mass=\"0\"/>\n",
                  r4((0.21 - h) / 2.0), r4(-(h + 0.21) / 2.0), r4(CART_FLOOR + 0.05));
    g
}

/// A round dial behind a pendulum: a disc of radius `r` at height `z`, its face at `y`, with a tick every 30°.
fn dial(r: f64, y: f64, z: f64) -> String {
    let mut g = format!("<geom type=\"cylinder\" fromto=\"0 {y} {z} 0 {} {z}\" size=\"{r}\" rgba=\".93 .93 .9 1\"/>\n", r4(y + 0.006));
    for i in 0..12 {
        let a = i as f64 * 30.0;
        let (s, c) = a.to_radians().sin_cos();
        g += &format!("    <geom type=\"box\" size=\".002 .001 {}\" pos=\"{} {} {}\" euler=\"0 {a} 0\" material=\"black\"/>\n",
                      if i % 3 == 0 { 0.014 } else { 0.008 }, r4(0.86 * r * s), r4(y - 0.001), r4(z + 0.86 * r * c));
    }
    g
}

/// 0.1 mm, for the numbers of the drawn parts.
fn r4(v: f64) -> f64 {
    (v * 1e4).round() / 1e4 + 0.0
}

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
  <asset>
    {PARTS}
    {RULER}
  </asset>
  <!-- the wall: a run ends before the cart is squeezed against it -->
  <custom><numeric name="travel_x" data="-0.55 1e6"/></custom>
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="0 0 .1" pos="0 0 {CART_FLOOR}" material="floor"/>
    {wall}    {ruler}    <site name="anchor" pos="-0.77 0 0"/>
    <body name="cart">
      <joint name="x" type="slide" axis="1 0 0" damping="{c}"/>
      <geom type="box" size=".1 .1 .1" mass="{m}" material="mass"/>
{cart}      <site name="attach" pos="-0.1 0 0"/>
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
</mujoco>"#, wall = wall("wall", -0.77, -1.0), ruler = ruler(-0.77, 5.23), cart = cart_parts(0.1, &[-1.0]))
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
  <asset>
    {PARTS}
    {RULER}
  </asset>
  <!-- the wall: a run ends before the cart is squeezed against it -->
  <custom><numeric name="travel_x" data="-0.55 1e6"/></custom>
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="0 0 .1" pos="0 0 {CART_FLOOR}" material="floor"/>
    {wall}    {ruler}    <site name="anchor_k" pos="-0.77 0 0.05"/>
    <site name="anchor_c" pos="-0.77 0 -0.05"/>
    <body name="cart">
      <joint name="x" type="slide" axis="1 0 0" stiffness="{k}" damping="{c}"/>
      <geom type="box" size=".1 .1 .1" mass="{m}" material="mass"/>
{cart}      <site name="attach_k" pos="-0.1 0 0.05"/>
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
</mujoco>"#, wall = wall("wall", -0.77, -1.0), ruler = ruler(-0.77, 1.23), cart = cart_parts(0.1, &[-1.0]))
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
  <asset>
    {PARTS}
  </asset>
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="0 0 .1" material="floor"/>
    <geom type="box" size=".2 .16 .012" pos="0 .1 .012" material="black"/>
    <geom type="cylinder" fromto="0 .12 .024 0 .12 .05" size=".05" material="steel"/>
    <geom name="post" type="cylinder" fromto="0 .12 .05 0 .12 {ht}" size=".022" material="beam"/>
    <geom type="box" size=".045 .035 .045" pos="0 .12 {h}" material="black"/>
    <geom type="cylinder" fromto="0 .155 {h} 0 .23 {h}" size=".035" material="wall"/>
    {dial}    <body name="pendulum" pos="0 0 {h}">
      <joint name="theta" type="hinge" axis="0 1 0" damping="{b}"/>
      <inertial pos="0 0 {nl}" mass="{m}" diaginertia="1e-6 1e-6 1e-6"/>
      <geom type="cylinder" fromto="0 -.02 0 0 .085 0" size=".008" material="steel"/>
      <geom type="cylinder" fromto="0 -.016 0 0 .016 0" size=".024" material="brass"/>
      <geom type="cylinder" fromto="0 0 0 0 0 {nl}" size=".008" material="steel"/>
      <geom type="sphere" pos="0 0 {nl}" size=".06" material="mass"/>
      <geom type="cylinder" fromto="0 0 {b0} 0 0 {b1}" size=".014" material="black"/>
      <geom type="cylinder" fromto="0 0 {n0} 0 0 {n1}" size=".013" material="black"/>
    </body>
  </worldbody>
  <actuator><motor name="torque" joint="theta" gear="1"/></actuator>
  <sensor>
    <jointpos name="angle" joint="theta"/>
    <jointvel name="angular_velocity" joint="theta"/>
  </sensor>
</mujoco>"#, nl = -l, ht = r4(h - 0.04), dial = dial((0.45 * l).min(0.16), 0.07, h),
        b0 = r4(0.055 - l), b1 = r4(0.08 - l), n0 = r4(-l - 0.055), n1 = r4(-l - 0.072))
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
  <asset>
    {PARTS}
    {RULER}
  </asset>
  <!-- the wall: a run ends before the cart is squeezed against it -->
  <custom><numeric name="travel_x1" data="-0.56 1e6"/></custom>
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="0 0 .1" pos="0 0 {CART_FLOOR}" material="floor"/>
    {wall}    {ruler}    <site name="anchor" pos="-0.77 0 0"/>
    <body name="mass1">
      <joint name="x1" type="slide" axis="1 0 0" stiffness="{k1}" damping="{c1}"/>
      <geom type="box" size=".09 .09 .09" mass="{m1}" material="mass"/>
{cart1}      <site name="m1_left" pos="-0.09 0 0"/>
      <site name="m1_right" pos="0.09 0 0"/>
    </body>
    <body name="mass2" pos="0.7 0 0">
      <joint name="x2" type="slide" axis="1 0 0"/>
      <geom type="box" size=".08 .08 .08" mass="{m2}" material="mass2"/>
{cart2}      <site name="m2_left" pos="-0.08 0 0"/>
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
</mujoco>"#, wall = wall("wall", -0.77, -1.0), ruler = ruler(-0.77, 2.23), cart1 = cart_parts(0.09, &[-1.0, 1.0]), cart2 = cart_parts(0.08, &[-1.0]))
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
            r"Fourth-order system with two resonances. The force acts on $m_2$: $X_2(s)/F(s)$ has an anti-resonance (a pair of lightly damped zeros, where $m_1$ on $k_1$ and $k_2$ absorbs the motion, near $\sqrt{(k_1+k_2)/m_1}$), while $X_1(s)/F(s)$ has only one real zero.".into(),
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
    {PARTS}
    <material name="scale" rgba="0.96 0.96 0.93 1" specular="0.1"/>
  </asset>
  <statistic extent="3"/>
  <!-- where the cart (0.14 m to each side) meets the ends of the track: the app ends a run there -->
  <custom><numeric name="travel_x" data="-{end} {end}"/></custom>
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
</mujoco>"#, end = half - 0.14, i = 0.01 * mc, y0 = -0.127 - 0.75 * r, y1 = -0.127 + 0.4 * r, y2 = -0.13 - 0.75 * r, rb = 0.3 * r)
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
  <asset>
    {PARTS}
  </asset>
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="0 0 .1" material="floor"/>
    <geom name="base" type="cylinder" fromto="0 0 0 0 0 .025" size=".16" material="black"/>
{posts}    <geom name="plate" type="cylinder" fromto="0 0 {p0} 0 0 {hp}" size=".13" material="black"/>
    <geom name="motor" type="cylinder" fromto="0 0 {m0} 0 0 {p0}" size=".045" material="steel"/>
    <geom type="cylinder" fromto="0 0 {m1} 0 0 {m0}" size=".038" material="black"/>
    <body name="arm" pos="0 0 {h}">
      <joint name="phi" type="hinge" axis="0 0 1" damping="{b}"/>
      <inertial pos="0 0 0" mass="0.1" diaginertia="{j} {j} {j}"/>
      <geom type="cylinder" fromto="0 0 -.035 0 0 .024" size=".034" material="brass"/>
      <geom type="cylinder" fromto="0 0 .024 0 0 .032" size=".012" material="steel"/>
      <geom type="box" size="{ra} .012 .009" pos="{rc} 0 0" material="steel"/>
      <geom type="cylinder" fromto="-.13 0 0 -.08 0 0" size=".024" material="black"/>
      <body name="pendulum" pos="{r} 0 0">
        <joint name="theta" type="hinge" axis="-1 0 0" damping="{c}"/>
        <inertial pos="0 0 {l}" mass="{m}" diaginertia="1e-6 1e-6 1e-6"/>
        <geom type="cylinder" fromto="-.03 0 0 .012 0 0" size=".02" material="black"/>
        <geom type="cylinder" fromto=".012 0 0 .04 0 0" size=".006" material="steel"/>
        <geom type="cylinder" fromto=".02 0 0 .04 0 0" size=".014" material="brass"/>
        <geom type="cylinder" fromto=".03 0 0 .03 0 {l}" size=".006" material="mass"/>
        <geom type="cylinder" fromto=".018 0 {l} .042 0 {l}" size=".032" material="accent"/>
        <geom type="cylinder" fromto=".016 0 {l} .044 0 {l}" size=".01" material="steel"/>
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
</mujoco>"#, hp = r4(h - 0.035), p0 = r4(h - 0.047), m0 = r4(h - 0.17), m1 = r4(h - 0.195), ra = r4((r + 0.08) / 2.0), rc = r4((r - 0.08) / 2.0),
        posts = [90.0f64, 210.0, 330.0].map(|a| {
            let (s, c) = a.to_radians().sin_cos();
            let (x, y) = (r4(0.105 * c), r4(0.105 * s));
            format!("    <geom type=\"cylinder\" fromto=\"{x} {y} .025 {x} {y} {}\" size=\".01\" material=\"steel\"/>\n", r4(h - 0.047))
        }).concat())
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
  <asset>
    {PARTS}
  </asset>
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="0 0 .1" material="floor"/>
    <geom type="box" size=".24 .22 .015" pos="0 .16 .015" material="black"/>
    <geom type="box" size=".09 .1 .15" pos="0 .22 .18" material="beam"/>
    <geom name="stator" type="cylinder" fromto="0 .1 .45 0 .34 .45" size=".12" material="wall"/>
{fins}    <geom type="cylinder" fromto="0 .34 .45 0 .37 .45" size=".105" material="black"/>
    <geom type="cylinder" fromto="0 .085 .45 0 .1 .45" size=".105" material="black"/>
    <geom type="box" size=".05 .06 .03" pos="0 .22 .595" material="black"/>
    <body name="rotor" pos="0 0 0.45">
      <joint name="theta" type="hinge" axis="0 1 0" damping="{b}"/>
      <inertial pos="0 0 0" mass="1" diaginertia="{j} {j} {j}"/>
      <geom type="cylinder" fromto="0 -.02 0 0 .04 0" size=".25" material="beam"/>
      <geom type="cylinder" fromto="0 -.025 0 0 .045 0" size=".215" material="mass"/>
      <geom type="cylinder" fromto="0 -.05 0 0 .06 0" size=".05" material="brass"/>
      <geom type="cylinder" fromto="0 -.065 0 0 .1 0" size=".02" material="steel"/>
{bolts}      <geom type="box" pos=".155 -.028 0" size=".055 .005 .012" material="accent"/>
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
</mujoco>"#,
        fins = (0..7).map(|i| {
            let y = r4(0.13 + 0.03 * i as f64);
            format!("    <geom type=\"cylinder\" fromto=\"0 {y} .45 0 {} .45\" size=\".128\" material=\"wall\"/>\n", r4(y + 0.01))
        }).collect::<String>(),
        bolts = (0..6).map(|i| {
            let (s, c) = (30.0 + 60.0 * i as f64).to_radians().sin_cos();
            let (x, z) = (r4(0.09 * c), r4(0.09 * s));
            format!("      <geom type=\"cylinder\" fromto=\"{x} -.034 {z} {x} -.02 {z}\" size=\".009\" material=\"steel\"/>\n")
        }).collect::<String>())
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
{cart}      <site name="m{j}_left" pos="-0.08 0 0"/>
      <site name="m{j}_right" pos="0.08 0 0"/>
    </body>"#, j = i + 1, x = x0 + i as f64 * gap, cart = cart_parts(0.08, &[-1.0, 1.0]));
    }
    let mut tendons = String::new();
    for i in 1..n {
        tendons += &format!(r#"
    <fixed name="k{i}{j}" stiffness="{k}">
      <joint joint="x{j}" coef="1"/><joint joint="x{i}" coef="-1"/>
    </fixed>"#, j = i + 1);
    }
    let spring = |a: &str, b: &str| format!(r#"
    <spatial name="spring_{a}" width=".012" rgba=".92 .62 .1 1"><site site="{a}"/><site site="{b}"/></spatial>"#);
    tendons += &spring("left_anchor", "m1_left");
    for i in 1..n {
        tendons += &spring(&format!("m{i}_right"), &format!("m{}_left", i + 1));
    }
    tendons += &spring(&format!("m{n}_right"), "right_anchor");
    let acts: String = spread(ni, n).iter().map(|&i| format!(r#"<motor name="F{j}" joint="x{j}" gear="1"/>"#, j = i + 1)).collect();
    let sens: String = spread(no, n).iter().map(|&i| format!(r#"<jointpos name="x{j}" joint="x{j}"/>"#, j = i + 1)).collect();
    // 0.47 m from an end mass to its wall, less half its width and the squeezed spring
    let near = |j: usize, lo: f64, hi: f64| format!("<numeric name=\"travel_x{j}\" data=\"{lo} {hi}\"/>");
    let ends = if n == 1 { near(1, -0.3, 0.3) } else { near(1, -0.3, 1e6) + &near(n, -1e6, 0.3) };
    header("coupled_masses", false) + &format!(r#"
  <asset>
    {PARTS}
    {RULER}
  </asset>
  <!-- the wall: a run ends before the end masses are squeezed against it -->
  <custom>{ends}</custom>
  <worldbody>
    {LIGHT}
    <geom name="floor" type="plane" size="0 0 .1" pos="0 0 {CART_FLOOR}" material="floor"/>
    {left}    {right}    {ruler}    <site name="left_anchor" pos="{al} 0 0"/>
    <site name="right_anchor" pos="{ar} 0 0"/>{bodies}
  </worldbody>
  <tendon>{tendons}
  </tendon>
  <actuator>{acts}</actuator>
  <sensor>{sens}</sensor>
</mujoco>"#, al = r4(wl + 0.03), ar = r4(wr - 0.03), left = wall("wall_left", r4(wl + 0.03), -1.0), right = wall("wall_right", r4(wr - 0.03), 1.0),
        ruler = ruler(wl + 0.03, wr - 0.03), ends = ends)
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
