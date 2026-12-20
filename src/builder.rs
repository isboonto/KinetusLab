//! System builder: lumped-parameter mechanical systems assembled from parts.
//!
//! A [`Design`] is a list of parts placed along a horizontal track:
//!
//! * **Wall** – fixed anchor for springs and dampers;
//! * **Mass** – a block sliding along x (one coordinate `x`);
//! * **Spring** / **Damper** – linear spring `k` / viscous damper `c` between two walls or masses;
//! * **Pendulum** – a point mass `m` on a massless rod `l`, hinged on a mass or on a fixed pivot,
//!   hanging or upright, with optional hinge damping and torsional stiffness (one coordinate `θ`);
//! * **Rotary arm** – a motor-driven arm turning about a vertical axis (one coordinate `φ`); a
//!   pendulum on it hangs from the arm's tip and swings across the arm (a Furuta pendulum);
//! * **Force** – an input: a force on a mass, or a torque on a pendulum or a rotary arm.
//!
//! From a design we generate (1) the MuJoCo MJCF model, (2) the symbolic equations of motion in
//! LaTeX, and (3) the analytical linear model `M q̈ + C q̇ + K q = B_u u`, i.e. `ẋ = A x + B u` in
//! MuJoCo's state order, so every tab can compare MuJoCo against the hand derivation.

use nalgebra::DMatrix;
use serde::{Deserialize, Serialize};

use crate::gui::tex::{column, num};
use crate::models::{self, G, Theory};

pub const MASS_HALF: f64 = 0.1;
pub const WALL_HALF: f64 = 0.03;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type")]
pub enum Kind {
    Wall { x: f64 },
    Mass { x: f64, m: f64 },
    Spring { a: u32, b: u32, k: f64 },
    Damper { a: u32, b: u32, c: f64 },
    /// `on`: the mass it hangs from, or `None` for a fixed pivot at `x`.
    Pendulum { on: Option<u32>, x: f64, m: f64, l: f64, c: f64, k: f64, upright: bool },
    /// Force on a mass, or torque on a pendulum or a rotary arm.
    Force { on: u32 },
    /// Arm of length `r` turning about a vertical axis at `x` (inertia `j`, friction `b`, torsional
    /// spring `k`). A pendulum on it hangs from the tip and swings in the plane across the arm.
    Rotor { x: f64, j: f64, r: f64, b: f64, k: f64 },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Part {
    pub id: u32,
    pub name: String,
    pub kind: Kind,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Design {
    pub parts: Vec<Part>,
    pub next_id: u32,
}

/// A generalised coordinate (one MuJoCo joint).
#[derive(Clone, Debug)]
pub struct Coord {
    pub part: u32,
    pub hinge: bool,
    /// joint name in the MJCF (also MuJoCo's state name)
    pub joint: String,
    /// TeX symbol, e.g. `x_{1}` or `\theta_{1}`
    pub sym: String,
}

/// The palette entries (what can be dropped on the canvas).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PartType { Wall, Mass, Spring, Damper, Pendulum, Force, Rotor }

impl PartType {
    pub const ALL: [PartType; 7] = [PartType::Wall, PartType::Mass, PartType::Spring, PartType::Damper, PartType::Pendulum,
                                    PartType::Force, PartType::Rotor];
    pub fn label(self) -> &'static str {
        match self {
            PartType::Wall => "Wall",
            PartType::Mass => "Mass",
            PartType::Spring => "Spring",
            PartType::Damper => "Damper",
            PartType::Pendulum => "Pendulum",
            PartType::Force => "Force / torque",
            PartType::Rotor => "Rotary arm",
        }
    }
    pub fn prefix(self) -> &'static str {
        match self {
            PartType::Wall => "wall", PartType::Mass => "m", PartType::Spring => "k", PartType::Damper => "c",
            PartType::Pendulum => "p", PartType::Force => "F", PartType::Rotor => "a",
        }
    }
}

impl Kind {
    pub fn part_type(&self) -> PartType {
        match self {
            Kind::Wall { .. } => PartType::Wall,
            Kind::Mass { .. } => PartType::Mass,
            Kind::Spring { .. } => PartType::Spring,
            Kind::Damper { .. } => PartType::Damper,
            Kind::Pendulum { .. } => PartType::Pendulum,
            Kind::Force { .. } => PartType::Force,
            Kind::Rotor { .. } => PartType::Rotor,
        }
    }
}

/// Subscript of a part name: `m1` → `1`, `cart` → `\mathrm{cart}`.
fn sub_of(name: &str, prefix: &str) -> String {
    if let Some(d) = name.strip_prefix(prefix) {
        if !d.is_empty() && d.chars().all(|c| c.is_ascii_digit()) {
            return d.to_string();
        }
    }
    format!("\\mathrm{{{}}}", name.replace('_', "\\_"))
}

/// Suffix used in joint/sensor names: `m1` → `1`, `cart` → `_cart`.
fn suffix(name: &str, prefix: &str) -> String {
    if let Some(d) = name.strip_prefix(prefix) {
        if !d.is_empty() && d.chars().all(|c| c.is_ascii_digit()) {
            return d.to_string();
        }
    }
    format!("_{name}")
}

pub fn valid_name(s: &str) -> bool {
    !s.is_empty() && s.len() <= 24 && s.chars().next().is_some_and(|c| c.is_ascii_alphabetic())
        && s.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
}

impl Default for Design {
    fn default() -> Self {
        Design { parts: vec![], next_id: 1 }
    }
}

impl Design {
    pub fn part(&self, id: u32) -> Option<&Part> {
        self.parts.iter().find(|p| p.id == id)
    }
    pub fn part_mut(&mut self, id: u32) -> Option<&mut Part> {
        self.parts.iter_mut().find(|p| p.id == id)
    }

    /// First unused name `prefix1`, `prefix2`, …
    pub fn fresh_name(&self, t: PartType, on_pendulum: bool) -> String {
        let prefix = if t == PartType::Force && on_pendulum { "tau" } else { t.prefix() };
        (1..).map(|i| format!("{prefix}{i}")).find(|n| self.parts.iter().all(|p| &p.name != n)).unwrap()
    }

    pub fn add(&mut self, name: String, kind: Kind) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        self.parts.push(Part { id, name, kind });
        id
    }

    /// Remove a part and everything attached to it.
    pub fn remove(&mut self, id: u32) {
        let mut gone = vec![id];
        while let Some(g) = gone.pop() {
            self.parts.retain(|p| p.id != g);
            for p in &self.parts {
                let dep = match p.kind {
                    Kind::Spring { a, b, .. } | Kind::Damper { a, b, .. } => a == g || b == g,
                    Kind::Pendulum { on: Some(o), .. } => o == g,
                    Kind::Force { on } => on == g,
                    _ => false,
                };
                if dep && !gone.contains(&p.id) {
                    gone.push(p.id);
                }
            }
        }
    }

    /// x position of a node (wall, mass or fixed pendulum pivot).
    pub fn x_of(&self, id: u32) -> Option<f64> {
        match self.part(id)?.kind {
            Kind::Wall { x } | Kind::Mass { x, .. } | Kind::Rotor { x, .. } => Some(x),
            Kind::Pendulum { on: None, x, .. } => Some(x),
            Kind::Pendulum { on: Some(o), .. } => match self.part(o)?.kind {
                Kind::Rotor { x, r, .. } => Some(x + r),
                _ => self.x_of(o),
            },
            _ => None,
        }
    }

    fn is_rotor(&self, id: u32) -> bool {
        matches!(self.part(id).map(|p| p.kind), Some(Kind::Rotor { .. }))
    }

    /// The rotary arm a pendulum hangs from, if any.
    pub fn rotor_of(&self, pend: u32) -> Option<u32> {
        match self.part(pend)?.kind {
            Kind::Pendulum { on: Some(o), .. } if self.is_rotor(o) => Some(o),
            _ => None,
        }
    }

    fn is_mass(&self, id: u32) -> bool {
        matches!(self.part(id).map(|p| p.kind), Some(Kind::Mass { .. }))
    }

    /// Half-width of a node along x (where connectors attach).
    pub fn half_width(&self, id: u32) -> f64 {
        if self.is_mass(id) { MASS_HALF } else { WALL_HALF }
    }

    /// Generalised coordinates in MuJoCo's joint order (depth first through the bodies).
    pub fn coords(&self) -> Vec<Coord> {
        let mut masses: Vec<&Part> = self.parts.iter().filter(|p| matches!(p.kind, Kind::Mass { .. })).collect();
        masses.sort_by(|a, b| self.x_of(a.id).partial_cmp(&self.x_of(b.id)).unwrap().then(a.id.cmp(&b.id)));
        let mut out = vec![];
        let pend = |p: &Part| {
            let s = suffix(&p.name, "p");
            Coord { part: p.id, hinge: true, joint: format!("theta{s}"), sym: format!("\\theta_{{{}}}", sub_of(&p.name, "p")) }
        };
        for m in masses {
            let s = suffix(&m.name, "m");
            out.push(Coord { part: m.id, hinge: false, joint: format!("x{s}"), sym: format!("x_{{{}}}", sub_of(&m.name, "m")) });
            for p in &self.parts {
                if matches!(p.kind, Kind::Pendulum { on: Some(o), .. } if o == m.id) {
                    out.push(pend(p));
                }
            }
        }
        let mut rotors: Vec<&Part> = self.parts.iter().filter(|p| matches!(p.kind, Kind::Rotor { .. })).collect();
        rotors.sort_by(|a, b| self.x_of(a.id).partial_cmp(&self.x_of(b.id)).unwrap().then(a.id.cmp(&b.id)));
        for a in rotors {
            let s = suffix(&a.name, "a");
            out.push(Coord { part: a.id, hinge: true, joint: format!("phi{s}"), sym: format!("\\varphi_{{{}}}", sub_of(&a.name, "a")) });
            for p in &self.parts {
                if matches!(p.kind, Kind::Pendulum { on: Some(o), .. } if o == a.id) {
                    out.push(pend(p));
                }
            }
        }
        let mut fixed: Vec<&Part> = self.parts.iter().filter(|p| matches!(p.kind, Kind::Pendulum { on: None, .. })).collect();
        fixed.sort_by(|a, b| self.x_of(a.id).partial_cmp(&self.x_of(b.id)).unwrap().then(a.id.cmp(&b.id)));
        out.extend(fixed.into_iter().map(pend));
        out
    }

    /// Input parts (forces/torques), in actuator order.
    pub fn inputs(&self) -> Vec<&Part> {
        self.parts.iter().filter(|p| matches!(p.kind, Kind::Force { .. })).collect()
    }

    /// Check that the design can be built; returns a list of problems.
    pub fn validate(&self) -> Vec<String> {
        let mut e = vec![];
        if self.coords().is_empty() {
            e.push("Add at least one mass, pendulum or rotary arm.".into());
        }
        for (i, p) in self.parts.iter().enumerate() {
            if !valid_name(&p.name) {
                e.push(format!("'{}' is not a valid name (letters, digits, _; start with a letter).", p.name));
            }
            if self.parts[..i].iter().any(|q| q.name == p.name) {
                e.push(format!("Two parts are called '{}'.", p.name));
            }
            match p.kind {
                Kind::Mass { m, .. } if m <= 0.0 => e.push(format!("{}: mass must be positive.", p.name)),
                Kind::Spring { a, b, k } | Kind::Damper { a, b, c: k } => {
                    let what = if matches!(p.kind, Kind::Spring { .. }) { "spring" } else { "damper" };
                    if k < 0.0 { e.push(format!("{}: {what} constant must not be negative.", p.name)); }
                    let ok = |id: u32| matches!(self.part(id).map(|q| q.kind), Some(Kind::Wall { .. } | Kind::Mass { .. }));
                    if !ok(a) || !ok(b) || a == b {
                        e.push(format!("{}: a {what} must connect two different walls or masses.", p.name));
                    } else if !self.is_mass(a) && !self.is_mass(b) {
                        e.push(format!("{}: a {what} between two walls does nothing.", p.name));
                    } else {
                        let (xa, xb) = (self.x_of(a).unwrap(), self.x_of(b).unwrap());
                        let gap = (xb - xa).abs() - self.half_width(a) - self.half_width(b);
                        if gap < 0.03 {
                            e.push(format!("{}: its ends are too close together; move the parts apart.", p.name));
                        }
                    }
                }
                Kind::Pendulum { on, m, l, c, k, .. } => {
                    if m <= 0.0 || l <= 0.0 { e.push(format!("{}: mass and length must be positive.", p.name)); }
                    if c < 0.0 || k < 0.0 { e.push(format!("{}: hinge damping/stiffness must not be negative.", p.name)); }
                    if let Some(o) = on {
                        if !self.is_mass(o) && !self.is_rotor(o) {
                            e.push(format!("{}: must hang from a mass or a rotary arm.", p.name));
                        }
                        if self.is_rotor(o) && self.parts[..i].iter().any(|q| matches!(q.kind, Kind::Pendulum { on: Some(qo), .. } if qo == o)) {
                            e.push(format!("{}: a rotary arm carries one pendulum.", p.name));
                        }
                    }
                }
                Kind::Force { on } => {
                    if !matches!(self.part(on).map(|q| q.kind), Some(Kind::Mass { .. } | Kind::Pendulum { .. } | Kind::Rotor { .. })) {
                        e.push(format!("{}: a force must act on a mass, a pendulum or a rotary arm.", p.name));
                    }
                }
                Kind::Rotor { j, r, b, k, .. } => {
                    if j <= 0.0 || r <= 0.0 { e.push(format!("{}: arm inertia and length must be positive.", p.name)); }
                    if b < 0.0 || k < 0.0 { e.push(format!("{}: friction/stiffness must not be negative.", p.name)); }
                }
                _ => {}
            }
        }
        // overlapping blocks
        let nodes: Vec<&Part> = self.parts.iter().filter(|p| matches!(p.kind, Kind::Wall { .. } | Kind::Mass { .. })).collect();
        for (i, a) in nodes.iter().enumerate() {
            for b in &nodes[i + 1..] {
                let d = (self.x_of(a.id).unwrap() - self.x_of(b.id).unwrap()).abs();
                if d < self.half_width(a.id) + self.half_width(b.id) + 0.005 {
                    e.push(format!("{} and {} overlap.", a.name, b.name));
                }
            }
        }
        e
    }

    // ---------------------------------------------------------------------------------
    // Linear model
    // ---------------------------------------------------------------------------------

    /// Linearised `M q̈ + C q̇ + K q = B_u u` about q = 0, q̇ = 0.
    pub fn mck(&self) -> (DMatrix<f64>, DMatrix<f64>, DMatrix<f64>, DMatrix<f64>) {
        let co = self.coords();
        let n = co.len();
        let idx = |id: u32| co.iter().position(|c| c.part == id);
        let inputs = self.inputs();
        let (mut m, mut c, mut k) = (DMatrix::zeros(n, n), DMatrix::zeros(n, n), DMatrix::zeros(n, n));
        let mut bu = DMatrix::zeros(n, inputs.len());
        for p in &self.parts {
            match p.kind {
                Kind::Mass { m: mm, .. } => {
                    let i = idx(p.id).unwrap();
                    m[(i, i)] += mm;
                }
                Kind::Spring { a, b, k: kk } | Kind::Damper { a, b, c: kk } => {
                    let target = if matches!(p.kind, Kind::Spring { .. }) { &mut k } else { &mut c };
                    let (ia, ib) = (idx(a), idx(b));
                    if let Some(i) = ia { target[(i, i)] += kk; }
                    if let Some(j) = ib { target[(j, j)] += kk; }
                    if let (Some(i), Some(j)) = (ia, ib) {
                        target[(i, j)] -= kk;
                        target[(j, i)] -= kk;
                    }
                }
                Kind::Pendulum { on, m: mp, l, c: ct, k: kt, upright, .. } => {
                    let t = idx(p.id).unwrap();
                    m[(t, t)] += mp * l * l;
                    c[(t, t)] += ct;
                    k[(t, t)] += kt + if upright { -mp * G * l } else { mp * G * l };
                    if let Some(i) = on.and_then(idx) {
                        // on a rotary arm the tip moves r·φ̇ across the arm; on a mass it moves ẋ
                        let r = match on.and_then(|o| self.part(o)).map(|q| q.kind) {
                            Some(Kind::Rotor { r, .. }) => r,
                            _ => 1.0,
                        };
                        m[(i, i)] += mp * r * r;
                        m[(i, t)] += mp * r * l;
                        m[(t, i)] += mp * r * l;
                    }
                }
                Kind::Rotor { j, b, k: kr, .. } => {
                    let i = idx(p.id).unwrap();
                    m[(i, i)] += j;
                    c[(i, i)] += b;
                    k[(i, i)] += kr;
                }
                _ => {}
            }
        }
        for (j, f) in inputs.iter().enumerate() {
            if let Kind::Force { on } = f.kind {
                if let Some(i) = idx(on) { bu[(i, j)] += 1.0; }
            }
        }
        (m, c, k, bu)
    }

    /// Analytical model in MuJoCo's state order `[q, q̇]`.
    pub fn theory(&self) -> Theory {
        let co = self.coords();
        let n = co.len();
        let (m, c, k, bu) = self.mck();
        let minv = m.clone().try_inverse().unwrap_or_else(|| DMatrix::zeros(n, n));
        let mut a = DMatrix::zeros(2 * n, 2 * n);
        let mut b = DMatrix::zeros(2 * n, bu.ncols());
        a.view_mut((0, n), (n, n)).copy_from(&DMatrix::identity(n, n));
        a.view_mut((n, 0), (n, n)).copy_from(&(-&minv * &k));
        a.view_mut((n, n), (n, n)).copy_from(&(-&minv * &c));
        b.view_mut((n, 0), (n, bu.ncols())).copy_from(&(&minv * &bu));
        let mut state_names: Vec<String> = co.iter().map(|c| c.joint.clone()).collect();
        state_names.extend(co.iter().map(|c| format!("{}_dot", c.joint)));
        let mut outputs = vec![];
        for (i, cd) in co.iter().enumerate() {
            let (pos, vel) = self.sensor_names(cd);
            let mut r = vec![0.0; 2 * n];
            r[i] = 1.0;
            outputs.push((pos, r.clone()));
            r[i] = 0.0;
            r[n + i] = 1.0;
            outputs.push((vel, r));
        }
        let mut info = vec![];
        if n == 1 {
            let (mm, cc, kk) = (m[(0, 0)], c[(0, 0)], k[(0, 0)]);
            if kk > 0.0 {
                let wn = (kk / mm).sqrt();
                info = vec![("wn", wn), ("zeta", cc / (2.0 * (kk * mm).sqrt())), ("K", 1.0 / kk)];
            } else if kk == 0.0 && cc > 0.0 {
                info = vec![("tau", mm / cc), ("K", 1.0 / cc)];
            }
        }
        Theory { a, b, state_names, outputs, equations: self.equations(), info }
    }

    fn sensor_names(&self, c: &Coord) -> (String, String) {
        let part = self.part(c.part).unwrap();
        let name = &part.name;
        if matches!(part.kind, Kind::Rotor { .. }) {
            let s = suffix(name, "a");
            (format!("phi{s}"), format!("phidot{s}"))
        } else if c.hinge {
            let s = suffix(name, "p");
            (format!("theta{s}"), format!("omega{s}"))
        } else {
            let s = suffix(name, "m");
            (format!("x{s}"), format!("v{s}"))
        }
    }

    /// Name of the first position sensor (the default output).
    /// The pendulum angle for a Furuta pendulum (pendulum on a rotary arm), else the first coordinate.
    pub fn default_output(&self) -> Option<String> {
        let co = self.coords();
        co.iter().find(|c| self.rotor_of(c.part).is_some()).or(co.first()).map(|c| self.sensor_names(c).0)
    }

    /// Joint name of the pendulum of an UPRIGHT Furuta pendulum (pendulum on a rotary arm), if any.
    pub fn furuta_joint(&self) -> Option<String> {
        self.coords().into_iter().find(|c| self.rotor_of(c.part).is_some()
            && matches!(self.part(c.part).map(|p| p.kind), Some(Kind::Pendulum { upright: true, .. })))
            .map(|c| c.joint)
    }

    // ---------------------------------------------------------------------------------
    // Symbolic equations of motion (LaTeX)
    // ---------------------------------------------------------------------------------

    fn psym(&self, id: u32, letter: &str) -> String {
        let p = self.part(id).unwrap();
        match p.kind {
            Kind::Mass { .. } => format!("{letter}_{{{}}}", sub_of(&p.name, "m")),
            Kind::Spring { .. } => format!("k_{{{}}}", sub_of(&p.name, "k")),
            Kind::Damper { .. } => format!("c_{{{}}}", sub_of(&p.name, "c")),
            Kind::Pendulum { .. } => {
                let s = sub_of(&p.name, "p");
                match letter {
                    "m" => format!("m_{{\\mathrm{{p}}{s}}}"),
                    "c" => format!("c_{{\\theta {s}}}"),
                    "k" => format!("k_{{\\theta {s}}}"),
                    _ => format!("{letter}_{{{s}}}"),
                }
            }
            Kind::Rotor { .. } => {
                let s = sub_of(&p.name, "a");
                match letter {
                    "J" => format!("J_{{{s}}}"),
                    "r" => format!("r_{{{s}}}"),
                    "c" => format!("b_{{{s}}}"),
                    "k" => format!("k_{{\\varphi {s}}}"),
                    _ => format!("{letter}_{{{s}}}"),
                }
            }
            Kind::Force { on } => {
                let on_pend = matches!(self.part(on).map(|q| q.kind), Some(Kind::Pendulum { .. } | Kind::Rotor { .. }));
                let digits = |pre: &str| p.name.strip_prefix(pre).filter(|d| !d.is_empty() && d.chars().all(|c| c.is_ascii_digit()));
                if let Some(d) = digits("tau") {
                    format!(r"\tau_{{{d}}}")
                } else if let Some(d) = digits("F") {
                    format!("F_{{{d}}}")
                } else {
                    format!(r"{}_{{\mathrm{{{}}}}}", if on_pend { r"\tau" } else { "F" }, p.name.replace('_', r"\_"))
                }
            }
            Kind::Wall { .. } => String::new(),
        }
    }

    /// One LaTeX row `lhs &= rhs` per coordinate (nonlinear when there are pendulums).
    pub fn eom_rows(&self, linear: bool) -> Vec<String> {
        let co = self.coords();
        let coord_of = |id: u32| co.iter().find(|c| c.part == id);
        let dot = |s: &str| format!("\\dot{{{}}}", s.split('_').next().unwrap()) + &s[s.find('_').unwrap_or(s.len())..];
        let ddot = |s: &str| format!("\\ddot{{{}}}", s.split('_').next().unwrap()) + &s[s.find('_').unwrap_or(s.len())..];
        let forces_on = |id: u32| -> String {
            let f: Vec<String> = self.inputs().iter().filter(|p| matches!(p.kind, Kind::Force { on } if on == id)).map(|p| self.psym(p.id, "")).collect();
            if f.is_empty() { "0".into() } else { f.join(" + ") }
        };
        let wrap = !linear && self.parts.iter().any(|p| self.rotor_of(p.id).is_some());
        let mut rows = vec![];
        for cd in &co {
            let mut terms: Vec<String> = vec![];
            let q = &cd.sym;
            if !cd.hinge {
                // mass row
                let pends: Vec<&Part> = self.parts.iter().filter(|p| matches!(p.kind, Kind::Pendulum { on: Some(o), .. } if o == cd.part)).collect();
                let mut ms = vec![self.psym(cd.part, "m")];
                ms.extend(pends.iter().map(|p| self.psym(p.id, "m")));
                terms.push(if ms.len() > 1 { format!("({})\\,{}", ms.join(" + "), ddot(q)) } else { format!("{}\\,{}", ms[0], ddot(q)) });
                for p in &pends {
                    let th = &coord_of(p.id).unwrap().sym;
                    let (mp, l) = (self.psym(p.id, "m"), self.psym(p.id, "l"));
                    terms.push(if linear {
                        format!("{mp} {l}\\,{}", ddot(th))
                    } else {
                        format!("{mp} {l}\\left(\\cos{th}\\,{} - \\sin{th}\\,{}^{{2}}\\right)", ddot(th), dot(th))
                    });
                }
                for p in &self.parts {
                    let (a, b, is_spring) = match p.kind {
                        Kind::Spring { a, b, .. } => (a, b, true),
                        Kind::Damper { a, b, .. } => (a, b, false),
                        _ => continue,
                    };
                    let other = if a == cd.part { b } else if b == cd.part { a } else { continue };
                    let sym = self.psym(p.id, "");
                    let (me, oth) = if is_spring { (q.clone(), coord_of(other).map(|c| c.sym.clone())) }
                                    else { (dot(q), coord_of(other).map(|c| dot(&c.sym))) };
                    terms.push(match oth {
                        Some(o) => format!("{sym}\\left({me} - {o}\\right)"),
                        None => format!("{sym}\\,{me}"),
                    });
                }
            } else if let Some(Kind::Rotor { b, k, .. }) = self.part(cd.part).map(|p| p.kind) {
                // rotary arm: Lagrange with the pendulum (if any) at its tip
                let (jj, r) = (self.psym(cd.part, "J"), self.psym(cd.part, "r"));
                let pend = self.parts.iter().find(|p| matches!(p.kind, Kind::Pendulum { on: Some(o), .. } if o == cd.part));
                match pend {
                    Some(p) => {
                        let th = &coord_of(p.id).unwrap().sym;
                        let (mp, l) = (self.psym(p.id, "m"), self.psym(p.id, "l"));
                        if linear {
                            terms.push(format!("\\left({jj} + {mp} {r}^{{2}}\\right){}", ddot(q)));
                            terms.push(format!("{mp} {r} {l}\\,{}", ddot(th)));
                        } else {
                            terms.push(format!("\\left({jj} + {mp} {r}^{{2}} + {mp} {l}^{{2}}\\sin^{{2}}{th}\\right){}", ddot(q)));
                            terms.push(format!("{mp} {r} {l}\\cos{th}\\,{}", ddot(th)));
                            terms.push(format!("-{mp} {r} {l}\\sin{th}\\,{}^{{2}}", dot(th)));
                            terms.push(format!("2 {mp} {l}^{{2}}\\sin{th}\\cos{th}\\,{}{}", dot(q), dot(th)));
                        }
                    }
                    None => terms.push(format!("{jj}\\,{}", ddot(q))),
                }
                if b > 0.0 { terms.push(format!("{}\\,{}", self.psym(cd.part, "c"), dot(q))); }
                if k > 0.0 { terms.push(format!("{}\\,{q}", self.psym(cd.part, "k"))); }
            } else if let Some(Kind::Pendulum { on, c, k, upright, .. }) = self.part(cd.part).map(|p| p.kind) {
                let (mp, l) = (self.psym(cd.part, "m"), self.psym(cd.part, "l"));
                terms.push(format!("{mp} {l}^{{2}}\\,{}", ddot(q)));
                let rotor = self.rotor_of(cd.part);
                if let (Some(a), Some(phi)) = (rotor, rotor.and_then(|a| coord_of(a))) {
                    let r = self.psym(a, "r");
                    let phi = &phi.sym;
                    if linear {
                        terms.push(format!("{mp} {r} {l}\\,{}", ddot(phi)));
                    } else {
                        terms.push(format!("{mp} {r} {l}\\cos{q}\\,{}", ddot(phi)));
                        terms.push(format!("-{mp} {l}^{{2}}\\sin{q}\\cos{q}\\,{}^{{2}}", dot(phi)));
                    }
                } else if let Some(x) = on.and_then(|o| coord_of(o)) {
                    terms.push(if linear { format!("{mp} {l}\\,{}", ddot(&x.sym)) } else { format!("{mp} {l}\\cos{q}\\,{}", ddot(&x.sym)) });
                }
                if c > 0.0 { terms.push(format!("{}\\,{}", self.psym(cd.part, "c"), dot(q))); }
                if k > 0.0 { terms.push(format!("{}\\,{q}", self.psym(cd.part, "k"))); }
                let grav = if linear { format!("{mp} g {l}\\,{q}") } else { format!("{mp} g {l}\\sin{q}") };
                terms.push(if upright { format!("-{grav}") } else { grav });
            }
            // the nonlinear Furuta rows are long: left-align every row and wrap after every two terms
            let mut lhs = String::new();
            for (i, t) in terms.iter().enumerate() {
                if wrap && i >= 2 && i % 2 == 0 { lhs += " \\\\ &\\qquad"; }
                if i == 0 { lhs += t; } else if let Some(t) = t.strip_prefix('-') { lhs += &format!(" - {t}"); } else { lhs += &format!(" + {t}"); }
            }
            rows.push(if wrap {
                format!("&{lhs} = {}", forces_on(cd.part))
            } else {
                format!("{lhs} &= {}", forces_on(cd.part))
            });
        }
        rows
    }

    /// Equations shown in the info panels (LaTeX; lines containing `$` are prose).
    pub fn equations(&self) -> Vec<String> {
        let co = self.coords();
        if co.is_empty() { return vec![]; }
        let has_pend = self.parts.iter().any(|p| matches!(p.kind, Kind::Pendulum { .. }));
        let has_rotor = self.parts.iter().any(|p| matches!(p.kind, Kind::Rotor { .. }));
        let mut eq = vec![];
        eq.push(if has_pend { "Nonlinear, from Lagrange's equations:".to_string() }
                else if has_rotor { "Newton's second law (for rotation, torque = J φ̈):".to_string() }
                else { "Newton's second law for each mass:".to_string() });
        eq.push(format!("\\begin{{aligned}} {} \\end{{aligned}}", self.eom_rows(false).join(" \\\\ ")));
        if has_pend {
            eq.push(if has_rotor {
                "Linearised about $\\theta = 0$ ($\\sin\\theta \\approx \\theta$, $\\cos\\theta \\approx 1$, products of rates $\\approx 0$):".into()
            } else {
                "Linearised about $\\theta = 0$ ($\\sin\\theta \\approx \\theta$, $\\cos\\theta \\approx 1$, $\\dot\\theta^2 \\approx 0$):".into()
            });
            eq.push(format!("\\begin{{aligned}} {} \\end{{aligned}}", self.eom_rows(true).join(" \\\\ ")));
        }
        let (m, c, k, bu) = self.mck();
        let qs: Vec<String> = co.iter().map(|c| c.sym.clone()).collect();
        eq.push("Matrix form, with numbers:".into());
        let mut s = format!("\\mathbf{{M}}\\ddot{{\\mathbf{{q}}}} + \\mathbf{{C}}\\dot{{\\mathbf{{q}}}} + \\mathbf{{K}}\\mathbf{{q}} = \\mathbf{{B}}_u\\mathbf{{u}},\\qquad \\mathbf{{q}} = {}", column(&qs));
        let us: Vec<String> = self.inputs().iter().map(|p| self.psym(p.id, "")).collect();
        if !us.is_empty() { s += &format!(",\\quad \\mathbf{{u}} = {}", column(&us)); }
        eq.push(s);
        let mtx = |name: &str, x: &DMatrix<f64>| format!("{name} = {}", crate::gui::tex::matrix(x));
        eq.push(format!("{},\\quad {}", mtx("\\mathbf{M}", &m), mtx("\\mathbf{C}", &c)));
        if bu.ncols() > 0 {
            eq.push(format!("{},\\quad {}", mtx("\\mathbf{K}", &k), mtx("\\mathbf{B}_u", &bu)));
        } else {
            eq.push(mtx("\\mathbf{K}", &k));
        }
        eq.push("State space with $\\mathbf{x} = [\\mathbf{q};\\ \\dot{\\mathbf{q}}]$:".into());
        eq.push("\\mathbf{A} = \\begin{bmatrix} \\mathbf{0} & \\mathbf{I} \\\\ -\\mathbf{M}^{-1}\\mathbf{K} & -\\mathbf{M}^{-1}\\mathbf{C} \\end{bmatrix},\\qquad \\mathbf{B} = \\begin{bmatrix} \\mathbf{0} \\\\ \\mathbf{M}^{-1}\\mathbf{B}_u \\end{bmatrix}".into());
        eq
    }

    /// Parameter values as `symbol = value unit` (LaTeX).
    pub fn parameter_line(&self) -> String {
        let mut v = vec![];
        for p in &self.parts {
            match p.kind {
                Kind::Mass { m, .. } => v.push(format!("{} = {}\\,\\mathrm{{kg}}", self.psym(p.id, "m"), num(m))),
                Kind::Spring { k, .. } => v.push(format!("{} = {}\\,\\mathrm{{N/m}}", self.psym(p.id, ""), num(k))),
                Kind::Damper { c, .. } => v.push(format!("{} = {}\\,\\mathrm{{N\\,s/m}}", self.psym(p.id, ""), num(c))),
                Kind::Pendulum { m, l, c, k, .. } => {
                    v.push(format!("{} = {}\\,\\mathrm{{kg}}", self.psym(p.id, "m"), num(m)));
                    v.push(format!("{} = {}\\,\\mathrm{{m}}", self.psym(p.id, "l"), num(l)));
                    if c > 0.0 { v.push(format!("{} = {}\\,\\mathrm{{N\\,m\\,s}}", self.psym(p.id, "c"), num(c))); }
                    if k > 0.0 { v.push(format!("{} = {}\\,\\mathrm{{N\\,m/rad}}", self.psym(p.id, "k"), num(k))); }
                }
                Kind::Rotor { j, r, b, k, .. } => {
                    v.push(format!("{} = {}\\,\\mathrm{{kg\\,m^{{2}}}}", self.psym(p.id, "J"), num(j)));
                    v.push(format!("{} = {}\\,\\mathrm{{m}}", self.psym(p.id, "r"), num(r)));
                    if b > 0.0 { v.push(format!("{} = {}\\,\\mathrm{{N\\,m\\,s}}", self.psym(p.id, "c"), num(b))); }
                    if k > 0.0 { v.push(format!("{} = {}\\,\\mathrm{{N\\,m/rad}}", self.psym(p.id, "k"), num(k))); }
                }
                _ => {}
            }
        }
        v.join(",\\quad ")
    }

    // ---------------------------------------------------------------------------------
    // MJCF
    // ---------------------------------------------------------------------------------

    pub fn to_mjcf(&self, model_name: &str) -> String {
        let co = self.coords();
        let hang = self.parts.iter().filter_map(|p| match p.kind {
            Kind::Pendulum { l, upright: false, .. } => Some(l),
            _ => None,
        }).fold(0.0f64, f64::max);
        let zt = (hang + 0.25).max(0.25); // track height: hanging pendulums clear the floor
        let xs: Vec<f64> = self.parts.iter().filter_map(|p| self.x_of(p.id)).collect();
        let (x0, x1) = xs.iter().fold((0.0f64, 0.0f64), |(a, b), &x| (a.min(x), b.max(x)));
        let mut w = String::new();
        w += &format!("    {}\n", models::LIGHT);
        w += &format!("    <geom name=\"floor\" type=\"plane\" size=\"{} 2 .1\" pos=\"{} 0 0\" material=\"grid\"/>\n",
                      ((x1 - x0) / 2.0 + 1.5).max(2.0), (x0 + x1) / 2.0);
        if self.parts.iter().any(|p| matches!(p.kind, Kind::Mass { .. })) {
            w += &format!("    <geom name=\"rail\" type=\"capsule\" fromto=\"{} 0 {z} {} 0 {z}\" size=\".012\" rgba=\".6 .62 .66 1\"/>\n",
                          x0 - 0.35, x1 + 0.35, z = zt - MASS_HALF - 0.015);
        }
        for p in &self.parts {
            if let Kind::Wall { x } = p.kind {
                w += &format!("    <geom name=\"{}\" type=\"box\" size=\"{WALL_HALF} .25 {}\" pos=\"{x} 0 {}\" material=\"wall\"/>\n",
                              p.name, (zt + 0.2) / 2.0, (zt + 0.2) / 2.0);
            }
        }
        // connector sites: (part, other, slot) -> site names
        let mut tendons = String::new();
        let mut world_sites = String::new();
        let mut body_sites: std::collections::HashMap<u32, String> = Default::default();
        let conns: Vec<&Part> = self.parts.iter().filter(|p| matches!(p.kind, Kind::Spring { .. } | Kind::Damper { .. })).collect();
        for p in &conns {
            let (a, b, is_spring, val) = match p.kind {
                Kind::Spring { a, b, k } => (a, b, true, k),
                Kind::Damper { a, b, c } => (a, b, false, c),
                _ => unreachable!(),
            };
            let (xa, xb) = (self.x_of(a).unwrap_or(0.0), self.x_of(b).unwrap_or(0.0));
            let slot = self.slot_offset(p.id);
            let mut site = |id: u32, toward: f64, tag: &str| -> String {
                let sx = self.half_width(id) * if toward >= 0.0 { 1.0 } else { -1.0 };
                let name = format!("s_{}_{tag}", p.name);
                if self.is_mass(id) {
                    *body_sites.entry(id).or_default() += &format!("      <site name=\"{name}\" pos=\"{sx} 0 {slot}\" size=\".008\"/>\n");
                } else {
                    let x = self.x_of(id).unwrap_or(0.0) + sx;
                    world_sites += &format!("    <site name=\"{name}\" pos=\"{x} 0 {}\" size=\".008\"/>\n", zt + slot);
                }
                name
            };
            let sa = site(a, xb - xa, "a");
            let sb = site(b, xa - xb, "b");
            let (attr, style) = if is_spring {
                (format!("stiffness=\"{val}\""), "width=\".012\" rgba=\".92 .62 .1 1\"")
            } else {
                (format!("damping=\"{val}\""), "width=\".022\" rgba=\".45 .47 .52 1\"")
            };
            tendons += &format!("    <spatial name=\"{}\" {attr} {style}>\n      <site site=\"{sa}\"/><site site=\"{sb}\"/>\n    </spatial>\n", p.name);
        }
        w += &world_sites;
        let pend_body = |p: &Part, indent: &str| -> String {
            let Kind::Pendulum { m, l, c, k, upright, .. } = p.kind else { return String::new() };
            let (axis, z) = if upright { ("0 1 0", l) } else { ("0 -1 0", -l) };
            let jn = co.iter().find(|c| c.part == p.id).unwrap().joint.clone();
            format!("{indent}<body name=\"{name}\">\n\
                     {indent}  <joint name=\"{jn}\" type=\"hinge\" axis=\"{axis}\" damping=\"{c}\" stiffness=\"{k}\"/>\n\
                     {indent}  <inertial pos=\"0 0 {z}\" mass=\"{m}\" diaginertia=\"1e-6 1e-6 1e-6\"/>\n\
                     {indent}  <geom type=\"capsule\" fromto=\"0 -.06 0 0 -.06 {z}\" size=\".012\" material=\"rod\"/>\n\
                     {indent}  <geom type=\"sphere\" pos=\"0 -.06 {z}\" size=\"{r}\" material=\"accent\"/>\n\
                     {indent}</body>\n", name = p.name, r = (0.035 + 0.02 * m.sqrt()).min(0.08))
        };
        for cd in co.iter().filter(|c| !c.hinge) {
            let p = self.part(cd.part).unwrap();
            let Kind::Mass { x, m } = p.kind else { continue };
            w += &format!("    <body name=\"{}\" pos=\"{x} 0 {zt}\">\n", p.name);
            w += &format!("      <joint name=\"{}\" type=\"slide\" axis=\"1 0 0\"/>\n", cd.joint);
            w += &format!("      <inertial pos=\"0 0 0\" mass=\"{m}\" diaginertia=\"1e-3 1e-3 1e-3\"/>\n");
            w += &format!("      <geom type=\"box\" size=\"{h} {h} {h}\" material=\"mass\"/>\n", h = MASS_HALF);
            if let Some(s) = body_sites.get(&p.id) { w += s; }
            for q in &self.parts {
                if matches!(q.kind, Kind::Pendulum { on: Some(o), .. } if o == p.id) {
                    w += &pend_body(q, "      ");
                }
            }
            w += "    </body>\n";
        }
        for cd in &co {
            let p = self.part(cd.part).unwrap();
            let Kind::Rotor { x, j, r, b, k } = p.kind else { continue };
            w += &format!("    <geom type=\"cylinder\" fromto=\"{x} 0 0 {x} 0 {}\" size=\".035\" material=\"wall\"/>\n", zt - 0.035);
            w += &format!("    <body name=\"{}\" pos=\"{x} 0 {zt}\">\n", p.name);
            w += &format!("      <joint name=\"{}\" type=\"hinge\" axis=\"0 0 1\" damping=\"{b}\" stiffness=\"{k}\"/>\n", cd.joint);
            w += &format!("      <inertial pos=\"0 0 0\" mass=\"0.1\" diaginertia=\"{j} {j} {j}\"/>\n");
            w += "      <geom type=\"cylinder\" fromto=\"0 0 -0.035 0 0 0.02\" size=\".045\" material=\"mass\"/>\n";
            w += &format!("      <geom type=\"capsule\" fromto=\"0 0 0 {r} 0 0\" size=\".013\" material=\"rod\"/>\n");
            for q in &self.parts {
                let Kind::Pendulum { on: Some(o), m, l, c, k, upright, .. } = q.kind else { continue };
                if o != p.id { continue; }
                // the pendulum swings across the arm: hinge axis along the arm
                let (axis, z) = if upright { ("-1 0 0", l) } else { ("1 0 0", -l) };
                let jn = co.iter().find(|c| c.part == q.id).unwrap().joint.clone();
                w += &format!("      <body name=\"{}\" pos=\"{r} 0 0\">\n", q.name);
                w += &format!("        <joint name=\"{jn}\" type=\"hinge\" axis=\"{axis}\" damping=\"{c}\" stiffness=\"{k}\"/>\n");
                w += &format!("        <inertial pos=\"0 0 {z}\" mass=\"{m}\" diaginertia=\"1e-6 1e-6 1e-6\"/>\n");
                w += "        <geom type=\"cylinder\" fromto=\"-0.012 0 0 0.03 0 0\" size=\".022\" material=\"accent\"/>\n";
                w += &format!("        <geom type=\"capsule\" fromto=\"0.03 0 0 0.03 0 {z}\" size=\".009\" material=\"rod\"/>\n");
                w += &format!("        <geom type=\"sphere\" pos=\"0.03 0 {z}\" size=\"{}\" material=\"accent\"/>\n", (0.03 + 0.02 * m.sqrt()).min(0.07));
                w += "      </body>\n";
            }
            w += "    </body>\n";
        }
        for cd in co.iter().filter(|c| c.hinge) {
            let p = self.part(cd.part).unwrap();
            if let Kind::Pendulum { on: None, x, upright, .. } = p.kind {
                let support = if upright {
                    format!("    <geom type=\"cylinder\" fromto=\"{x} -.06 {} {x} -.06 {zt}\" size=\".02\" material=\"wall\"/>\n", 0.0)
                } else {
                    format!("    <geom type=\"box\" size=\".08 .1 .015\" pos=\"{x} -.06 {}\" material=\"wall\"/>\n", zt + 0.015)
                };
                w += &support;
                w += &format!("    <body pos=\"{x} 0 {zt}\">\n");
                w += &pend_body(p, "      ");
                w += "    </body>\n";
            }
        }
        let mut act = String::new();
        for f in self.inputs() {
            if let Kind::Force { on } = f.kind {
                if let Some(c) = co.iter().find(|c| c.part == on) {
                    act += &format!("    <motor name=\"{}\" joint=\"{}\" gear=\"1\"/>\n", f.name, c.joint);
                }
            }
        }
        let mut sens = String::new();
        for c in &co {
            let (pn, vn) = self.sensor_names(c);
            sens += &format!("    <jointpos name=\"{pn}\" joint=\"{}\"/>\n    <jointvel name=\"{vn}\" joint=\"{}\"/>\n", c.joint, c.joint);
        }
        let mut xml = models::header(model_name, true);
        xml += "  <worldbody>\n";
        xml += &w;
        xml += "  </worldbody>\n";
        if !tendons.is_empty() { xml += &format!("  <tendon>\n{tendons}  </tendon>\n"); }
        if !act.is_empty() { xml += &format!("  <actuator>\n{act}  </actuator>\n"); }
        xml += &format!("  <sensor>\n{sens}  </sensor>\n</mujoco>\n");
        xml
    }

    /// Vertical offset of a connector so parallel springs/dampers between the same pair don't overlap.
    pub fn slot_offset(&self, id: u32) -> f64 {
        let Some(p) = self.part(id) else { return 0.0 };
        let (a, b) = match p.kind {
            Kind::Spring { a, b, .. } | Kind::Damper { a, b, .. } => (a.min(b), a.max(b)),
            _ => return 0.0,
        };
        let same: Vec<u32> = self.parts.iter().filter(|q| match q.kind {
            Kind::Spring { a: qa, b: qb, .. } | Kind::Damper { a: qa, b: qb, .. } => (qa.min(qb), qa.max(qb)) == (a, b),
            _ => false,
        }).map(|q| q.id).collect();
        let n = same.len();
        if n <= 1 { return 0.0; }
        let i = same.iter().position(|&q| q == id).unwrap_or(0);
        let span = 0.12;
        span / 2.0 - span * i as f64 / (n - 1) as f64
    }
}

// =====================================================================================
// Templates
// =====================================================================================

pub fn templates() -> Vec<(&'static str, Design)> {
    vec![
        ("Spring-mass-damper", smd()),
        ("Two masses", two_mass()),
        ("Pendulum", pendulum()),
        ("Cart-pole (inverted pendulum)", cart_pole()),
        ("Pendulum on a spring-mounted cart", spring_cart_pendulum()),
        ("Furuta pendulum (rotary arm)", furuta()),
        ("Empty", Design::default()),
    ]
}

/// Rotary (Furuta) pendulum: a motor turns an arm, an upright pendulum at its tip.
/// Same values as the built-in "Furuta pendulum" system.
pub fn furuta() -> Design {
    let mut d = Design::default();
    let a = d.add("a1".into(), Kind::Rotor { x: -0.15, j: 0.01, r: 0.3, b: 0.01, k: 0.0 });
    d.add("p1".into(), Kind::Pendulum { on: Some(a), x: 0.0, m: 0.1, l: 0.3, c: 0.0005, k: 0.0, upright: true });
    d.add("tau1".into(), Kind::Force { on: a });
    d
}

pub fn smd() -> Design {
    let mut d = Design::default();
    let w = d.add("wall".into(), Kind::Wall { x: -0.8 });
    let m = d.add("m1".into(), Kind::Mass { x: 0.0, m: 1.0 });
    d.add("k1".into(), Kind::Spring { a: w, b: m, k: 20.0 });
    d.add("c1".into(), Kind::Damper { a: w, b: m, c: 2.0 });
    d.add("F1".into(), Kind::Force { on: m });
    d
}

pub fn two_mass() -> Design {
    let mut d = Design::default();
    let w = d.add("wall".into(), Kind::Wall { x: -1.0 });
    let m1 = d.add("m1".into(), Kind::Mass { x: -0.3, m: 1.0 });
    let m2 = d.add("m2".into(), Kind::Mass { x: 0.5, m: 0.5 });
    d.add("k1".into(), Kind::Spring { a: w, b: m1, k: 40.0 });
    d.add("c1".into(), Kind::Damper { a: w, b: m1, c: 0.5 });
    d.add("k2".into(), Kind::Spring { a: m1, b: m2, k: 20.0 });
    d.add("c2".into(), Kind::Damper { a: m1, b: m2, c: 0.2 });
    d.add("F1".into(), Kind::Force { on: m2 });
    d
}

pub fn pendulum() -> Design {
    let mut d = Design::default();
    let p = d.add("p1".into(), Kind::Pendulum { on: None, x: 0.0, m: 1.0, l: 0.5, c: 0.1, k: 0.0, upright: false });
    d.add("tau1".into(), Kind::Force { on: p });
    d
}

pub fn cart_pole() -> Design {
    let mut d = Design::default();
    let m = d.add("m1".into(), Kind::Mass { x: 0.0, m: 1.0 });
    d.add("p1".into(), Kind::Pendulum { on: Some(m), x: 0.0, m: 0.2, l: 0.6, c: 0.0, k: 0.0, upright: true });
    let w = d.add("wall".into(), Kind::Wall { x: -0.9 });
    d.add("c1".into(), Kind::Damper { a: w, b: m, c: 0.1 });
    d.add("F1".into(), Kind::Force { on: m });
    d
}

pub fn spring_cart_pendulum() -> Design {
    let mut d = Design::default();
    let w = d.add("wall".into(), Kind::Wall { x: -0.8 });
    let m = d.add("m1".into(), Kind::Mass { x: 0.0, m: 2.0 });
    d.add("k1".into(), Kind::Spring { a: w, b: m, k: 30.0 });
    d.add("c1".into(), Kind::Damper { a: w, b: m, c: 0.5 });
    d.add("p1".into(), Kind::Pendulum { on: Some(m), x: 0.0, m: 0.5, l: 0.5, c: 0.02, k: 0.0, upright: false });
    d.add("F1".into(), Kind::Force { on: m });
    d
}

// ---------------------------------------------------------------------------
// Undo / redo
// ---------------------------------------------------------------------------

/// Undo/redo history of a design. The GUI calls [`History::commit`] whenever an edit is finished
/// (mouse released, no text field focused), so one drag or one typed value is one step.
#[derive(Clone, Debug)]
pub struct History {
    undo: Vec<Design>,
    redo: Vec<Design>,
    /// the last committed state
    base: Design,
}

impl History {
    /// At most this many undo steps are kept.
    pub const LIMIT: usize = 200;

    pub fn new(d: &Design) -> History {
        History { undo: vec![], redo: vec![], base: d.clone() }
    }

    /// Record `d` as a new step if it differs from the last committed state. Returns true if recorded.
    pub fn commit(&mut self, d: &Design) -> bool {
        if *d == self.base {
            return false;
        }
        self.undo.push(std::mem::replace(&mut self.base, d.clone()));
        if self.undo.len() > Self::LIMIT {
            self.undo.remove(0);
        }
        self.redo.clear();
        true
    }

    /// Step back from `current` (committing it first). Returns the design to show.
    pub fn undo(&mut self, current: &Design) -> Option<Design> {
        self.commit(current);
        let prev = self.undo.pop()?;
        self.redo.push(std::mem::replace(&mut self.base, prev.clone()));
        Some(prev)
    }

    /// Step forward again after [`History::undo`]. Returns the design to show.
    pub fn redo(&mut self, current: &Design) -> Option<Design> {
        if *current != self.base {
            // a new edit after undoing discards the redo steps
            self.commit(current);
            return None;
        }
        let next = self.redo.pop()?;
        self.undo.push(std::mem::replace(&mut self.base, next.clone()));
        Some(next)
    }

    pub fn can_undo(&self, current: &Design) -> bool {
        !self.undo.is_empty() || *current != self.base
    }

    pub fn can_redo(&self, current: &Design) -> bool {
        !self.redo.is_empty() && *current == self.base
    }
}

// ---------------------------------------------------------------------------------------------
// Design files

/// File extension of saved designs (`name.design.json`).
pub const FILE_EXT: &str = "json";

#[derive(Serialize, Deserialize)]
struct DesignFile {
    format: String,
    version: u32,
    name: String,
    design: Design,
}

const FILE_FORMAT: &str = "mujoco_lab_design";

/// Text of a design file: JSON with the design's name and parts.
pub fn design_to_json(name: &str, d: &Design) -> String {
    let f = DesignFile { format: FILE_FORMAT.into(), version: 1, name: name.into(), design: d.clone() };
    serde_json::to_string_pretty(&f).expect("design serialises")
}

/// Read a design file. Also accepts the bare `*.design.json` files kept in user_models.
/// `fallback_name` (usually the file stem) is used when the file carries no valid name.
pub fn design_from_json(text: &str, fallback_name: &str) -> Result<(String, Design), String> {
    let (name, mut d) = match serde_json::from_str::<DesignFile>(text) {
        Ok(f) if f.format == FILE_FORMAT => (f.name, f.design),
        Ok(f) => return Err(format!("not a KinetusLab design (format '{}')", f.format)),
        Err(_) => match serde_json::from_str::<Design>(text) {
            Ok(d) => (String::new(), d),
            Err(e) => return Err(format!("not a KinetusLab design file: {e}")),
        },
    };
    // ids must be unique and below next_id, otherwise later additions would collide
    let mut ids: Vec<u32> = d.parts.iter().map(|p| p.id).collect();
    ids.sort_unstable();
    if ids.windows(2).any(|w| w[0] == w[1]) {
        return Err("the file has two parts with the same id".into());
    }
    d.next_id = d.next_id.max(ids.last().map_or(0, |m| m + 1));
    let name = if valid_name(&name) { name } else { sanitize_name(fallback_name) };
    Ok((name, d))
}

/// Make `s` a valid design name (letters, digits, _; starts with a letter; ≤ 24 chars).
pub fn sanitize_name(s: &str) -> String {
    let s = s.split('.').next().unwrap_or("");
    let mut n: String = s.chars().map(|c| if c.is_ascii_alphanumeric() { c } else { '_' }).take(24).collect();
    if !n.chars().next().is_some_and(|c| c.is_ascii_alphabetic()) {
        n = format!("d_{n}");
        n.truncate(24);
    }
    if valid_name(&n) { n } else { "design".into() }
}

pub fn save_design_file(path: &std::path::Path, name: &str, d: &Design) -> std::io::Result<()> {
    std::fs::write(path, design_to_json(name, d))
}

pub fn load_design_file(path: &std::path::Path) -> Result<(String, Design), String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    let stem = path.file_name().and_then(|s| s.to_str()).unwrap_or("design");
    design_from_json(&text, stem)
}
