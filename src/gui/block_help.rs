//! Block help: a reference page for every KinetusLab block, as Simulink's block reference
//! (description, equation, ports, parameters, notes, the MuJoCo element it becomes, the matching
//! Simulink / Simscape block, the models that use it). Opened from the block's ? Help button, F1,
//! the block's right-click menu, or Help ▸ Block reference.
//!
//! The port and parameter tables list what the block really has: the ports come from
//! [`BKind::ports`] of the block (or of a fully equipped one), the parameter rows are checked
//! against [`scape::mask_fields`] in the tests, so a new field or port without help fails a test.

use std::sync::OnceLock;

use eframe::egui::{self, RichText, Ui, vec2};

use super::common::pal;
use super::tex;
use crate::scape::{self, BKind, BType, PortKind};

/// One block's help page. Text may hold inline math between `$…$` (the app's TeX renderer).
pub struct Page {
    pub t: BType,
    /// what it does, in plain English (one or more paragraphs)
    pub what: &'static [&'static str],
    /// display equations (TeX math), shown under the description
    pub eq: &'static [&'static str],
    /// port name → meaning; a `#` stands for the number of a numbered port (in1, x2, …)
    pub ports: &'static [(&'static str, &'static str)],
    /// parameter (as the properties panel names it) → meaning, unit and default where useful
    pub params: &'static [(&'static str, &'static str)],
    /// details, limits and common slips
    pub notes: &'static [&'static str],
    /// the MuJoCo (MJCF) element the block becomes ("" for signal blocks)
    pub mujoco: &'static str,
    /// the matching Simulink / Simscape Multibody block and the MATLAB command
    pub matlab: &'static str,
    /// the KinetusLab.jl or ControlSystemsBase equivalent ("" when none)
    pub julia: &'static str,
    pub see: &'static [BType],
}

use BType as B;

/// Every block's page, in the library's order.
pub static PAGES: &[Page] = &[
    // ----------------------------------------------------------------- Frames & Transforms
    Page {
        t: B::World,
        what: &["The fixed ground of the model. It never moves; every mechanism is joined to it through joints \
                 (Revolute, Prismatic, Spherical, 6-DOF) or a Rigid Transform. A model can have several World Frame blocks: they are all the same frame.",
                "Its frame is MuJoCo's world frame: z points up, x and y are horizontal. Gravity acts along −z \
                 (9.81 m/s² unless changed in Model settings: click the canvas background)."],
        eq: &[],
        ports: &[("F", "the world frame: connect the base frame B of the first joint or Rigid Transform")],
        params: &[],
        notes: &["A mechanism that is not connected to the World is not part of the model (the build says so).",
                 "Positions that a Transform Sensor measures are in this frame."],
        mujoco: "the <worldbody> of the MJCF file: the other bodies are nested inside it",
        matlab: "Simscape Multibody: World Frame (with the Mechanism Configuration block's gravity)",
        julia: "",
        see: &[B::Transform, B::Revolute, B::Free],
    },
    Page {
        t: B::Transform,
        what: &["A rigid offset between two frames: the follower frame F is the base frame B moved by the translation \
                 (x, y, z, along B's axes) and then turned by the rotation angle about the chosen axis. Nothing moves \
                 across it: use it to place a joint, a body or a sensor where it belongs on a link."],
        eq: &[r"F = B \cdot \mathrm{Trans}(x, y, z) \cdot \mathrm{Rot}(\text{axis}, \text{angle})"],
        ports: &[("B", "base frame (the side nearer the World)"),
                 ("F", "follower frame: B translated, then rotated")],
        params: &[("Translation x", "offset along B's x axis [m]"),
                  ("Translation y", "offset along B's y axis [m]"),
                  ("Translation z", "offset along B's z axis [m] (default −0.5: half a metre down)"),
                  ("Rotation axis", "the axis of B the rotation turns about (x, y or z)"),
                  ("Rotation angle", "the rotation [°], right-hand rule about the axis")],
        notes: &["The translation comes first, then the rotation about the new origin: the rotation does not move F's origin.",
                 "A typical link: Revolute Joint F → Rigid Transform (half the link length) → Solid R, so the Solid's centre sits half way along.",
                 "Chains of Rigid Transforms add up; one with zero offset and angle changes nothing."],
        mujoco: "no element of its own: it sets the pos and quat of the next <body>, <site> or <geom>",
        matlab: "Simscape Multibody: Rigid Transform",
        julia: "",
        see: &[B::Solid, B::Revolute, B::World],
    },
    // ----------------------------------------------------------------- Body Elements
    Page {
        t: B::Solid,
        what: &["A rigid body with a shape, a mass and an inertia, drawn in the 3-D view. Its reference frame R is at the \
                 body's centre, with the shape's axes along R's axes.",
                "Several Solids on the same frame (with nothing moving between them) form one MuJoCo body: their masses and \
                 inertias add up."],
        eq: &[r"\text{Box: } I_{xx} = \tfrac{m}{12}(b^2 + c^2),\quad I_{yy} = \tfrac{m}{12}(a^2 + c^2),\quad I_{zz} = \tfrac{m}{12}(a^2 + b^2)",
              r"\text{Cylinder: } I_{zz} = \tfrac{1}{2} m r^2,\quad I_{xx} = I_{yy} = \tfrac{m}{12}(3r^2 + L^2)\qquad \text{Sphere: } I = \tfrac{2}{5} m r^2"],
        ports: &[("R", "the body's reference frame, at its centre")],
        params: &[("Shape", "Box, Cylinder, Sphere or Capsule (a cylinder with round ends); cylinders and capsules lie along R's z axis"),
                  ("length x", "Box: full length along x [m] (a, in the equation)"),
                  ("width y", "Box: full width along y [m] (b)"),
                  ("height z", "Box: full height along z [m] (c)"),
                  ("radius", "Cylinder, Capsule, Sphere: radius r [m]"),
                  ("length (z)", "Cylinder, Capsule: length L along z [m] (a capsule's round ends are added to it)"),
                  ("Mass", "m [kg]. 0 kg: the Solid is only drawn, it adds no mass or inertia (for decoration)"),
                  ("Inertia", "From shape (uniform density, the equations above), Point mass (all the mass at R, as in the \
                               textbook pendulum), or Custom"),
                  ("Ixx", "Custom inertia: principal moment about R's x axis [kg·m²]"),
                  ("Iyy", "Custom inertia: about R's y axis [kg·m²]"),
                  ("Izz", "Custom inertia: about R's z axis [kg·m²]"),
                  ("Colour", "its colour in the 3-D view (no effect on the physics)")],
        notes: &["Sizes are full lengths. (MuJoCo's own size attribute is half lengths: KinetusLab converts.)",
                 "Point mass makes a pendulum match $\\omega_n = \\sqrt{g/L}$ exactly; From shape adds the rod's own inertia.",
                 "A Solid alone does not move: join it to the World through a joint.",
                 "Capsule: MuJoCo computes its inertia as a cylinder plus two half-spheres of the same density."],
        mujoco: "<geom type=\"box|cylinder|sphere|capsule\" size=… mass=…> in its <body>; Point mass and Custom add an \
                 <inertial> with that mass and diaginertia",
        matlab: "Simscape Multibody: Solid (Brick, Cylindrical, Spherical Solid)",
        julia: "",
        see: &[B::Transform, B::Revolute, B::Prismatic],
    },
    // ----------------------------------------------------------------- Joints
    Page {
        t: B::Revolute,
        what: &["A hinge: one rotation q about an axis of the base frame B. The follower F (and what hangs off it) turns \
                 relative to B. The joint can have a spring, a damper, Coulomb friction and end stops, a motor torque \
                 τ (input port t), and outputs for the angle q and the rate w."],
        eq: &[r"\tau_{\text{joint}} = -k\,(q - q_{eq}) - c\,\dot q + \tau_{\text{motor}} \;(-\text{friction})"],
        ports: &[("B", "base frame (the side nearer the World)"),
                 ("F", "follower frame: turns by q about the axis"),
                 ("t", "motor torque τ [N·m] (when Actuation is ticked); t here is the port's name, not the time"),
                 ("q", "angle output [rad] (when Sensing ▸ angle is ticked)"),
                 ("w", "angular rate output [rad/s] (when Sensing ▸ rate is ticked)"),
                 ("t_applied", "the torque actually applied [N·m], after the torque limit (when a limit is set)")],
        params: &[("Rotation axis (in B)", "x, y, z or −x, −y, −z of the base frame; positive q turns by the right-hand rule"),
                  ("Spring stiffness", "k [N·m/rad]; 0 = no spring"),
                  ("Damping", "c [N·m·s/rad], viscous"),
                  ("Spring equilibrium", "q_eq [°]: the angle where the spring gives no torque"),
                  ("Initial position", "the angle q the run starts at [°] (q = 0 is the pose drawn)"),
                  ("Initial velocity", "the rate q̇ the run starts at [°/s]"),
                  ("Coulomb friction", "a constant friction torque [N·m] against the motion (MuJoCo frictionloss)"),
                  ("End stops", "limited: the joint stops at the range"),
                  ("Range from", "lower stop [°]"),
                  ("Range to", "upper stop [°]"),
                  ("Actuation", "torque input t [N·m]: adds the input port t"),
                  ("Torque limit", "± the largest torque the motor gives [N·m] (when ± is ticked)"),
                  ("Sensing", "angle q [rad] and rate w [rad/s]: add the output ports")],
        notes: &["Angles in the panel are in degrees; the equation and the signals q and w use rad and rad/s (KinetusLab converts).",
                 "q = 0 is the pose drawn; the joint starts at q = Initial position.",
                 "The axis is in B's frame, not the World's: after a rotated Rigid Transform it turns with it.",
                 "Joints may form a closed loop (a four-bar linkage, a slider-crank). One joint of the loop then becomes a constraint \
                  (MuJoCo <connect>), and the start position is moved until the loop closes. At least one Revolute or plain Spherical \
                  joint must be in the loop.",
                 "Sensors are read at the start of each step, before the step's input is applied (as a real sampled sensor)."],
        mujoco: "<joint type=\"hinge\" axis stiffness springref damping frictionloss range>, a <motor joint=… gear=\"1\"> for t \
                 (forcerange with a limit), <jointpos> for q, <jointvel> for w, <actuatorfrc> for t_applied",
        matlab: "Simscape Multibody: Revolute Joint (with Internal Mechanics, Actuation ▸ Torque, Sensing ▸ Position/Velocity)",
        julia: "KinetusLab.jl: the joint appears in Plant(…) as a state q and q̇, its motor as an input",
        see: &[B::Prismatic, B::Transform, B::Solid, B::Pid],
    },
    Page {
        t: B::Prismatic,
        what: &["A slider: one translation p along an axis of the base frame B. The follower F slides relative to B. The \
                 joint can have a spring, a damper, Coulomb friction and end stops, a force input f, and outputs for the \
                 position p and the velocity v."],
        eq: &[r"F_{\text{joint}} = -k\,(p - p_{eq}) - c\,\dot p + f \;(-\text{friction})"],
        ports: &[("B", "base frame (the side nearer the World)"),
                 ("F", "follower frame: moves by p along the axis"),
                 ("f", "force input [N] (when Actuation is ticked)"),
                 ("p", "position output [m] (when Sensing ▸ position is ticked)"),
                 ("v", "velocity output [m/s] (when Sensing ▸ velocity is ticked)"),
                 ("f_applied", "the force actually applied [N], after the force limit (when a limit is set)")],
        params: &[("Motion axis (in B)", "x, y, z or −x, −y, −z of the base frame"),
                  ("Spring stiffness", "k [N/m]; 0 = no spring"),
                  ("Damping", "c [N·s/m], viscous"),
                  ("Spring equilibrium", "p_eq [m]: the position where the spring gives no force"),
                  ("Initial position", "the position p the run starts at [m] (p = 0 is the pose drawn)"),
                  ("Initial velocity", "the velocity ṗ the run starts at [m/s]"),
                  ("Coulomb friction", "a constant friction force [N] against the motion (MuJoCo frictionloss)"),
                  ("End stops", "limited: the joint stops at the range"),
                  ("Range from", "lower stop [m]"),
                  ("Range to", "upper stop [m]"),
                  ("Track ends at ±", "a run ends when the joint gets this far [m]; 0 = no track. Unlike End stops it adds no force"),
                  ("Actuation", "force input f [N]: adds the input port f"),
                  ("Force limit", "± the largest force the actuator gives [N] (when ± is ticked)"),
                  ("Sensing", "position p [m] and velocity v [m/s]: add the output ports")],
        notes: &["A mass-spring-damper is World Frame → Prismatic Joint (spring k, damper c, force input) → Solid: $m\\ddot p + c\\dot p + kp = f$.",
                 "p = 0 is the pose drawn; the joint starts at p = Initial position.",
                 "The axis is in B's frame: a vertical slider (z) carries the body's weight, so it settles at p = −mg/k."],
        mujoco: "<joint type=\"slide\" axis stiffness springref damping frictionloss range>, a <motor> for f, <jointpos> for p, \
                 <jointvel> for v, <actuatorfrc> for f_applied",
        matlab: "Simscape Multibody: Prismatic Joint",
        julia: "KinetusLab.jl: the joint appears in Plant(…) as a state p and ṗ, its actuator as an input",
        see: &[B::Revolute, B::SpringDamper, B::Force],
    },
    Page {
        t: B::Spherical,
        what: &["A ball joint: three rotations of the follower F about the origin of the base frame B, with viscous \
                 damping. It has no spring, no input and no outputs: measure where the body is with a Transform Sensor, \
                 push it with an External Force."],
        eq: &[r"\boldsymbol\tau_{\text{joint}} = -c\,\boldsymbol\omega"],
        ports: &[("B", "base frame (the pivot)"), ("F", "follower frame: turns freely about the pivot")],
        params: &[("Damping", "c [N·m·s/rad], against the angular velocity ω in every direction")],
        notes: &["A spherical pendulum is World Frame → Spherical Joint → Rigid Transform → Solid.",
                 "Its orientation is a quaternion inside MuJoCo, so it is not linearised as three angles on the Analysis pages."],
        mujoco: "<joint type=\"ball\" damping=…>",
        matlab: "Simscape Multibody: Spherical Joint",
        julia: "",
        see: &[B::Revolute, B::Sensor, B::Force],
    },
    Page {
        t: B::Free,
        what: &["Six degrees of freedom: the follower F flies freely (three translations, three rotations) under gravity \
                 and forces. Connect its base B to the World frame."],
        eq: &[],
        ports: &[("B", "base frame: must be the World's"), ("F", "follower frame: the free body")],
        params: &[],
        notes: &["MuJoCo only allows a free joint at the top of a chain: B must connect straight to the World.",
                 "Without contacts the body just falls: give it an External Force, or use it to see projectile motion."],
        mujoco: "<freejoint>",
        matlab: "Simscape Multibody: 6-DOF Joint",
        julia: "",
        see: &[B::World, B::Force, B::Sensor],
    },
    // ----------------------------------------------------------------- Forces & Sensors
    Page {
        t: B::SpringDamper,
        what: &["A linear spring and damper between the origins of frames B and F, acting along the straight line \
                 between them (a 3-D point-to-point element, whatever joints lie in between). It pulls the frames \
                 together when it is longer than its rest length and pushes them apart when shorter."],
        eq: &[r"F = k\,(L - L_0) + c\,\dot L \qquad \text{(tension along the line from B to F)}"],
        ports: &[("B", "one end"), ("F", "the other end")],
        params: &[("Stiffness", "k [N/m]"),
                  ("Damping", "c [N·s/m], on the rate of change of the length"),
                  ("Rest length", "L₀ [m]. 0 does not mean a spring of zero length: it means 'use the distance between B and F \
                                   with every joint at 0' (or at its Spring equilibrium, if you set one)")],
        notes: &["Rest length 0 (the default): the spring gives no force with every joint at 0. A joint with an Initial position starts with the spring \
                  already stretched or compressed; type the starting distance as Rest length for no force at t = 0.",
                 "It is not along a joint axis: for a spring on a joint, use the joint's own Spring stiffness.",
                 "Coupled pendulums: a Spring-Damper between the two bobs."],
        mujoco: "a <spatial> tendon between two sites, with stiffness, damping and springlength",
        matlab: "Simscape Multibody: Spring and Damper Force",
        julia: "",
        see: &[B::Prismatic, B::Revolute, B::Force],
    },
    Page {
        t: B::Force,
        what: &["Applies the input signal f [N] as a force at the origin of the connected frame, along a fixed World \
                 direction, or (turns with the body ticked) along an axis of the frame itself, so it tilts with the body \
                 as a rotor's thrust does. Set to Torque, f [N·m] turns the body about that axis instead (right-hand rule), \
                 as a propeller's drag torque. It links the Control library to the MuJoCo blocks: a \
                 controller's output becomes a push on the mechanism."],
        eq: &[r"\text{force vector} = f\,\hat{\mathbf d} \qquad \hat{\mathbf d} \in \{\pm x, \pm y, \pm z\}\ \text{of the World, or of the frame}",
              r"\text{Torque:}\quad \text{torque vector} = f\,\hat{\mathbf d}"],
        ports: &[("F", "the frame the force acts at (a frame port, as F on every MuJoCo block)"),
                 ("f", "the size of the force [N] (signal input); of the torque [N·m] when set to Torque")],
        params: &[("Applies", "Force [N] or Torque [N·m] about the direction"),
                  ("Direction (World)", "the axis the force acts along: x, y, z or −x, −y, −z of the World (shown as \
                                         Direction (frame) when it turns with the body: the frame's own axis)"),
                  ("turns with the body", "off: a fixed World direction; on: along the frame's axis, turning with it (a rotor)")],
        notes: &["Applied at a frame off the joint axis, the force also gives a torque about the joint.",
                 "For a torque on a hinge, tick the Revolute Joint's Actuation instead.",
                 "A drone's rotors: tick turns with the body and choose z, so the thrust tilts with the drone (see the \
                  Planar drone example). Their drag torque: a second External Force set to Torque about z, with \
                  f = ±k_m × thrust (see the Quadrotor in 3-D example)."],
        mujoco: "a <motor site=… refsite=\"world\" gear=\"direction\">: a site force in World axes; turning with the body: \
                 the same <motor> without refsite, so the gear is in the site's own frame; Torque: gear=\"0 0 0 direction\"",
        matlab: "Simscape Multibody: External Force and Torque",
        julia: "",
        see: &[B::Sensor, B::Prismatic, B::Pid],
    },
    Page {
        t: B::Sensor,
        what: &["Measures where the connected frame is: its x, y, z position in World coordinates [m], as three signals, \
                 and (Orientation ticked) how it is turned: roll, pitch and yaw [rad]. It links the MuJoCo blocks to the Control library: the measurement can go to a Scope or a controller."],
        eq: &[r"(x, y, z) = \text{position of the frame's origin in the World frame}",
              r"R = R_z(\psi)\,R_y(\theta)\,R_x(\varphi) \qquad \varphi = \text{roll},\ \theta = \text{pitch},\ \psi = \text{yaw}"],
        ports: &[("F", "the frame measured"), ("x", "x position [m]"), ("y", "y position [m]"), ("z", "z position [m]"),
                 ("roll", "roll φ [rad]: the turn about the frame's own x axis (when Orientation is ticked)"),
                 ("pitch", "pitch θ [rad]: the turn about the y axis (when Orientation is ticked)"),
                 ("yaw", "yaw ψ [rad]: the turn about the World's z axis, the heading (when Orientation is ticked)")],
        params: &[("Orientation", "roll, pitch, yaw [rad]: adds the three angle outputs")],
        notes: &["For a joint's own angle or position, use the joint's Sensing outputs instead.",
                 "The angles are ZYX Euler angles (as aircraft and MATLAB's quat2eul): turn by yaw about z, then by pitch \
                  about the new y, then by roll about the new x. Pitch must stay within ±90° (there the angles jump).",
                 "MATLAB's quat2eul(q, 'ZYX') returns [yaw pitch roll]; the ports here are roll, pitch, yaw. Yaw is in \
                  (−180°, 180°]: keep references away from ±180°, or unwrap the angle.",
                 "Use it on a body with a 6-DOF or Spherical joint, whose orientation has no joint angle (a drone's tilt).",
                 "It is read at the start of each step, before the step's input is applied."],
        mujoco: "<framepos objtype=\"site\" objname=…>; Orientation adds a <framequat> (the quaternion), from which \
                 KinetusLab computes roll, pitch, yaw",
        matlab: "Simscape Multibody: Transform Sensor (Translation; Rotation); MATLAB: quat2eul(q, 'ZYX')",
        julia: "",
        see: &[B::Force, B::Scope, B::Revolute],
    },
    // ----------------------------------------------------------------- Sources
    Page {
        t: B::Constant,
        what: &["Outputs a constant value: a fixed reference, a bias, an operating point."],
        eq: &[r"y(t) = v"],
        ports: &[("y", "the value")],
        params: &[("Value", "v"), ("Output unit", "labels the Scopes' y axis (no effect on the numbers)")],
        notes: &["A value can be an expression such as 2*pi."],
        mujoco: "",
        matlab: "Simulink: Constant",
        julia: "",
        see: &[B::Step, B::Sum],
    },
    Page {
        t: B::Step,
        what: &["Jumps from an initial value to a final value at the step time: the test signal of a step response."],
        eq: &[r"y(t) = \begin{cases} y_0 & t < t_0 \\ y_1 & t \ge t_0 \end{cases}"],
        ports: &[("y", "the step")],
        params: &[("Step time", "t₀ [s] (default 1 s, so the plot shows the value before the step)"),
                  ("Initial value", "y₀"),
                  ("Final value", "y₁"),
                  ("Output unit", "labels the Scopes' y axis")],
        notes: &["The Analysis window's step pages step the sources of the diagram one at a time."],
        mujoco: "",
        matlab: "Simulink: Step (same three parameters); MATLAB: step(G)",
        julia: "KinetusLab.jl: step signals in the signal helpers",
        see: &[B::Constant, B::Ramp, B::Scope],
    },
    Page {
        t: B::Sine,
        what: &["A sine wave: the test signal of a frequency response."],
        eq: &[r"y(t) = A \sin(2\pi f t + \varphi) + \text{bias}"],
        ports: &[("y", "the sine")],
        params: &[("Amplitude", "A"),
                  ("Frequency", "f [Hz]; the panel also shows ω = 2πf [rad/s]"),
                  ("Phase", "φ [°]"),
                  ("Bias", "a constant added"),
                  ("Output unit", "labels the Scopes' y axis")],
        notes: &["Simulink's Sine Wave takes ω in rad/s; this block takes f in Hz (ω = 2πf).",
                 "The phase is entered in degrees and converted to rad in the equation."],
        mujoco: "",
        matlab: "Simulink: Sine Wave",
        julia: "",
        see: &[B::Step, B::Scope],
    },
    Page {
        t: B::Ramp,
        what: &["Zero until the start time, then rises with a constant slope: the test signal for tracking a moving target."],
        eq: &[r"y(t) = \begin{cases} 0 & t < t_0 \\ \text{slope}\cdot(t - t_0) & t \ge t_0 \end{cases}"],
        ports: &[("y", "the ramp")],
        params: &[("Start time", "t₀ [s]"), ("Slope", "rise per second")],
        notes: &["A loop with one integrator (in the controller or the plant) follows a ramp with a constant error; \
                  with two integrators the error goes to zero."],
        mujoco: "",
        matlab: "Simulink: Ramp (without its initial-output parameter)",
        julia: "",
        see: &[B::Step, B::Integrator],
    },
    Page {
        t: B::SigGen,
        what: &["A periodic test signal: a sine, square, sawtooth or triangle wave of amplitude A and frequency f about \
                 a bias. A square wave drives a loop back and forth between two set points; a triangle is a ramp up \
                 and down."],
        eq: &[r"y(t) = A\,w(f\,t) + \text{bias}, \qquad \varphi = f\,t \;\text{mod}\; 1",
              r"w_{\text{square}} = \begin{cases} 1 & \varphi < 0.5 \\ -1 & \varphi \ge 0.5 \end{cases} \quad w_{\text{sawtooth}} = 2\varphi - 1 \quad w_{\text{triangle}} = 1 - 4\,\lvert \varphi - 0.5 \rvert"],
        ports: &[("y", "the wave")],
        params: &[("Wave", "Sine, Square, Sawtooth or Triangle"), ("Amplitude", "A: the wave runs from bias − A to bias + A"),
                  ("Frequency", "f [Hz]; the period is 1/f"), ("Bias", "the offset added to the wave")],
        notes: &["Each wave starts as MATLAB's: the sine at 0, the square at +A (square(2πft)), the sawtooth and the                   triangle at −A (sawtooth(2πft) and sawtooth(2πft, 0.5)).",
                 "Simulink's Signal Generator takes the frequency in rad/s or Hz; this block takes Hz (ω = 2πf).",
                 "The value is computed at each step from t: use h well below the period (h ≤ period/100) to see sharp                   edges."],
        mujoco: "",
        matlab: "Simulink: Signal Generator; MATLAB: square, sawtooth",
        julia: "",
        see: &[B::Sine, B::Step, B::Scope],
    },
    // ----------------------------------------------------------------- Math
    Page {
        t: B::Sum,
        what: &["Adds and subtracts its inputs: one input per sign. With signs +− it forms the error e = r − y of a \
                 feedback loop (r into the first input, y into the second)."],
        eq: &[r"y = s_1 u_1 + s_2 u_2 + \dots,\qquad s_i = \pm 1"],
        ports: &[("in#", "input number # (its sign is drawn beside it)"), ("y", "the sum")],
        params: &[("Signs", "one + or − per input, e.g. +− or ++−")],
        notes: &["It is drawn as a small circle, as in Simulink."],
        mujoco: "",
        matlab: "Simulink: Sum (list of signs)",
        julia: "",
        see: &[B::Gain, B::Pid],
    },
    Page {
        t: B::Gain,
        what: &["Multiplies the input by a constant k: an amplifier, a unit conversion, a P controller."],
        eq: &[r"y = k\,u"],
        ports: &[("u", "input"), ("y", "k times the input")],
        params: &[("Gain k", "k (shown inside the triangle)")],
        notes: &["A negative k flips the sign: often simpler to use a − on the Sum."],
        mujoco: "",
        matlab: "Simulink: Gain",
        julia: "",
        see: &[B::Sum, B::Pid],
    },
    Page {
        t: B::Integrator,
        what: &["Integrates its input over time: velocity from acceleration, position from velocity, the I of a controller."],
        eq: &[r"y(t) = x_0 + \int_0^t u\,d\tau \qquad Y(s) = \tfrac{1}{s}\,U(s)"],
        ports: &[("u", "input"), ("y", "its integral")],
        params: &[("Initial condition", "x₀, the output at t = 0")],
        notes: &["It integrates with Euler's method at the model's time step h (Model settings)."],
        mujoco: "",
        matlab: "Simulink: Integrator (1/s)",
        julia: "",
        see: &[B::TransferFcn, B::Pid],
    },
    Page {
        t: B::TransferFcn,
        what: &["A linear system given by its transfer function: the output's Laplace transform is num(s)/den(s) times \
                 the input's. Use it for a plant model (a motor, a first-order lag) or a filter."],
        eq: &[r"G(s) = \frac{b_1 s^m + \dots + b_{m+1}}{a_1 s^n + \dots + a_{n+1}},\qquad m \le n"],
        ports: &[("u", "input"), ("y", "output")],
        params: &[("Numerator", "b₁ … in descending powers of s, e.g. 1 for G = 1/(2s + 1)"),
                  ("Denominator", "a₁ … in descending powers of s, e.g. 2 1"),
                  ("Numerator coefficient", "one coefficient of the numerator"),
                  ("Denominator coefficient", "one coefficient of the denominator")],
        notes: &["It must be proper: the numerator's degree at most the denominator's.",
                 "Its state is integrated with RK4, the input held over each step h.",
                 "The initial state is zero."],
        mujoco: "",
        matlab: "Simulink: Transfer Fcn; MATLAB: tf(num, den)",
        julia: "ControlSystemsBase: tf(num, den)",
        see: &[B::LeadLag, B::Integrator, B::Mpc],
    },
    Page {
        t: B::Saturation,
        what: &["Limits the signal to a range: a motor's largest torque, a valve fully open."],
        eq: &[r"y = \min(\max(u,\ \text{lower}),\ \text{upper})"],
        ports: &[("u", "input"), ("y", "the clipped input")],
        params: &[("Lower limit", "the smallest output"), ("Upper limit", "the largest output")],
        notes: &["Off (y = u) when lower ≥ upper.",
                 "After a controller with an integral, saturation causes windup: the PID block's own output limits \
                  include anti-windup.",
                 "The linear model (Analysis ▸ Linearisation) is the one inside the limits. If the operating point is at a \
                  limit, it passes no change there (the loop is open) and the page says so."],
        mujoco: "",
        matlab: "Simulink: Saturation",
        julia: "",
        see: &[B::Pid, B::Relay],
    },
    // ----------------------------------------------------------------- Controllers
    Page {
        t: B::Pid,
        what: &["The parallel PID controller: a proportional, an integral and a filtered derivative action on its input, \
                 the error e = r − y (make it with a Sum +−). The output can be limited, with anti-windup."],
        eq: &[r"u = K_p\,e + K_i \int e\,dt + K_d\,\frac{N s}{s + N}\,e \qquad C(s) = K_p + \frac{K_i}{s} + K_d\,\frac{N s}{s + N}"],
        ports: &[("u", "input: the error e = r − y (the port is named u, as every block's input)"),
                 ("y", "output: the control signal, u in the equation (the port is named y, as every block's output)")],
        params: &[("Proportional Kp", "proportional gain: u per unit of error"),
                  ("Integral Ki", "integral gain: u per unit of error per second"),
                  ("Derivative Kd", "derivative gain: u per unit of error rate"),
                  ("Filter coefficient N", "N [rad/s], the derivative filter's pole; 0 = a pure derivative (the linear model then uses N = 2/h)"),
                  ("Output lower limit", "smallest output (no limits when lower ≥ upper, e.g. both 0, the default)"),
                  ("Output upper limit", "largest output")],
        notes: &["The D acts on the error (as Simulink's PID Controller), so a step in the reference gives a spike in u. \
                  KinetusLab.jl's PID puts the D on the measurement y instead (no spike).",
                 "N here is the derivative filter; it is not the reference gain N of State Feedback nor the MPC horizons Np, Nc.",
                 "Anti-windup: while the output is at a limit and the error pushes further, the integral is held.",
                 "It integrates with Euler's method at the model's time step h.",
                 "Larger N: closer to an ideal derivative, but more noise. A typical N is about 10 times the loop's \
                  bandwidth (the frequency up to which the loop follows the reference)."],
        mujoco: "",
        matlab: "Simulink: PID Controller (parallel form, filter coefficient N, clamping anti-windup); MATLAB: pid(Kp, Ki, Kd, 1/N)",
        julia: "KinetusLab.jl: PID(kp = …, ki = …, kd = …, N = …, Ts = …)",
        see: &[B::Sum, B::Saturation, B::LeadLag, B::StateFeedback],
    },
    Page {
        t: B::LeadLag,
        what: &["A lead or lag compensator. Lead (z < p) adds phase where the loop gain crosses 1 (the crossover), \
                 for more phase margin: less overshoot. Lag (z > p) has more gain at low frequency than at high \
                 frequency (C(0)/C(∞) = z/p), so k can be raised for a smaller steady-state error without moving the \
                 crossover."],
        eq: &[r"C(s) = k\,\frac{s/z + 1}{s/p + 1} \qquad \varphi_{\max} = \arcsin\frac{p - z}{p + z}\ \text{at}\ \omega = \sqrt{z p}"],
        ports: &[("u", "input: the error e = r − y (the port is named u, as every block's input)"),
                 ("y", "output: the control signal (the port is named y, as every block's output)")],
        params: &[("Gain k", "k, the gain at low frequency: C(0) = k"),
                  ("Zero z", "z [rad/s]"),
                  ("Pole p", "p [rad/s]")],
        notes: &["Its state is integrated with RK4, the input held over each step h (as the Transfer Fcn)."],
        mujoco: "",
        matlab: "Simulink: a Transfer Fcn with these coefficients; MATLAB: k*tf([1/z 1], [1/p 1])",
        julia: "ControlSystemsBase: k*tf([1/z, 1], [1/p, 1])",
        see: &[B::Pid, B::TransferFcn],
    },
    Page {
        t: B::StateFeedback,
        what: &["Full state feedback: the input is computed from every state of the plant (positions and velocities), \
                 as in pole placement and LQR. Wire each measured state to an x input."],
        eq: &[r"u = N\,r - (k_1 x_1 + k_2 x_2 + \dots + k_n x_n) = N\,r - K\mathbf x"],
        ports: &[("r", "reference"), ("x#", "state number # (its gain is k#)"), ("y", "output: u")],
        params: &[("States", "n, the number of x inputs"),
                  ("Reference gain N", "scales r so the output reaches it at steady state"),
                  ("Gain k1 … kn", "the gains, in the order of the x inputs")],
        notes: &["⚙ Design K (LQR)… under the parameters computes K = lqr(A, B, Q, R) and N from the model of the plant.",
                 "The plant can be inside a subsystem or a toolbox block: wire its outputs (positions and speeds) to x1 … xn.",
                 "The states must be in the order of the gains: the canvas shows each input's name."],
        mujoco: "",
        matlab: "Simulink: Gain blocks (or a matrix Gain); MATLAB: K = lqr(A, B, Q, R) or place(A, B, p)",
        julia: "KinetusLab.jl: StateFeedback(K); ControlSystemsBase: lqr, place",
        see: &[B::Pid, B::StateMpc],
    },
    Page {
        t: B::Mpc,
        what: &["Model predictive control of a single-input single-output plant. Every sample time it predicts the plant \
                 output over the prediction horizon with its model G(s), and chooses the next moves that track the \
                 reference best within the input limits (a small quadratic program). The first move is applied and \
                 held until the next sample."],
        eq: &[r"\min_{\Delta u}\ Q \sum_{k=1}^{N_p} (r - \hat y_k)^2 + R \sum_{k=1}^{N_c} \Delta u_k^2 \quad \text{s.t. lower} \le u \le \text{upper}"],
        ports: &[("ref", "reference r"), ("mo", "measured output of the plant"),
                 ("y", "output: the control signal u sent to the plant (the port is named y, as every block's output)")],
        params: &[("Sample time", "Ts [s]"),
                  ("Prediction horizon", "Np samples predicted"),
                  ("Control horizon", "Nc moves chosen (then held)"),
                  ("Tracking weight Q", "weight on the tracking error"),
                  ("Move weight R", "weight on the input changes Δu (larger: gentler moves)"),
                  ("Input lower limit", "smallest u (none when lower ≥ upper)"),
                  ("Input upper limit", "largest u"),
                  ("Model numerator", "the controller's model G(s): numerator, descending powers of s"),
                  ("Model denominator", "denominator, descending powers of s"),
                  ("Model numerator coefficient", "one coefficient of the model's numerator"),
                  ("Model denominator coefficient", "one coefficient of the model's denominator")],
        notes: &["The model is discretised with a zero-order hold at Ts.",
                 "The model's error at the current sample is taken as a constant output disturbance over the horizon. For a \
                  stable model without a pole at 0 this leaves no steady-state offset, even when the model is not exact.",
                 "A model with a pole at 0 (integrating): a constant disturbance at the plant's input leaves a steady error.",
                 "An unstable model: a small disturbance makes the output run away, because the model runs on its own, without \
                  a measured state. Use State MPC or State Feedback.",
                 "⚙ Model from linearisation fills G(s) from the plant."],
        mujoco: "",
        matlab: "Simulink: MPC Controller (Model Predictive Control Toolbox); MATLAB: mpc(G, Ts, Np, Nc)",
        julia: "",
        see: &[B::StateMpc, B::Pid, B::TransferFcn],
    },
    Page {
        t: B::StateMpc,
        what: &["Model predictive control from the measured state x₁ … xₙ with a state-space model ẋ = A x + B u. Every \
                 sample time it plans the input over the horizon so that the first state goes to the reference, within the \
                 input limits, and applies the first move. The other states and the input go to the values that hold it there \
                 (0 when nothing is needed).",
                "Tube MPC (optional): it plans for the model's own nominal state z and adds the feedback −K(x − z), which \
                 keeps the real state in a tube around the plan despite disturbances and model errors."],
        eq: &[r"\min\ \sum_{k=0}^{N_p-1} \left[(\mathbf x_k - \mathbf x_{ref})^T Q (\mathbf x_k - \mathbf x_{ref}) + r (u_k - u_{ref})^2 + r_d \Delta u_k^2\right] + (\mathbf x_{N_p} - \mathbf x_{ref})^T P (\mathbf x_{N_p} - \mathbf x_{ref})",
              r"\mathbf x_{ref} = A_d \mathbf x_{ref} + B_d u_{ref},\quad x_{ref,1} = \text{ref} \quad (\text{the steady state})",
              r"\text{Tube: } u = v - K(\mathbf x - \mathbf z),\quad K = \mathrm{dlqr}(A_d, B_d, Q, \rho\, r)"],
        ports: &[("ref", "reference for the first state"), ("x#", "measured state number #"),
                 ("y", "output: the control signal u sent to the plant (the port is named y, as every block's output)")],
        params: &[("Sample time", "Ts [s]"),
                  ("Prediction horizon", "Np samples"),
                  ("Control horizon", "Nc moves (the last one held)"),
                  ("Model A", "A, row by row (rows separated by ;); its size sets n"),
                  ("Model B", "B, one number per state"),
                  ("State weight q1 … qn", "the diagonal of Q, one weight per state"),
                  ("Input weight r", "weight on u"),
                  ("Move weight rd", "weight on Δu"),
                  ("Input lower limit", "smallest u (none when lower ≥ upper)"),
                  ("Input upper limit", "largest u"),
                  ("Tube MPC", "plan for the nominal model and add −K(x − z)"),
                  ("Tube: limit tightening", "how much the plan's input limits are tightened, to leave room for −K(x − z)"),
                  ("Tube: feedback weight factor ρ", "the ancillary feedback K is dlqr with input weight ρ·r (smaller: stiffer)")],
        notes: &["Words: the nominal state z is the state the model alone predicts; the ancillary feedback −K(x − z) \
                  pulls the real state back to it; the tube is the band around z the real state stays in.",
                 "The terminal weight P (on the last predicted state) comes from the discrete Riccati equation, as \
                  MATLAB's dlqr; A_d, B_d are the model discretised at Ts (zero-order hold: u held constant over each sample).",
                 "Tube: limit tightening is in the units of u: the plan keeps that much away from each limit."],
        mujoco: "",
        matlab: "MATLAB: Model Predictive Control Toolbox mpc on an ss model; dlqr",
        julia: "",
        see: &[B::Mpc, B::StateFeedback],
    },
    Page {
        t: B::Relay,
        what: &["On-off control with hysteresis, as a thermostat: the output switches to the on value when the input \
                 reaches the switch-on point, and back to the off value when it falls to the switch-off point. In \
                 between it keeps its last value. It starts off."],
        eq: &[r"y = \begin{cases} y_{on} & u \ge \text{on} \\ y_{off} & u \le \text{off} \\ \text{unchanged} & \text{between} \end{cases}"],
        ports: &[("u", "input (often the error e = r − y)"), ("y", "the on or off value")],
        params: &[("Switch-on point", "on"),
                  ("Switch-off point", "off (below on: the gap is the hysteresis)"),
                  ("Output when on", "y_on"),
                  ("Output when off", "y_off")],
        notes: &["A wider hysteresis band switches less often but lets the output swing more."],
        mujoco: "",
        matlab: "Simulink: Relay",
        julia: "",
        see: &[B::Saturation, B::Pid],
    },
    Page {
        t: B::JuliaFcn,
        what: &["A block whose behaviour you write in Julia, as Simulink's MATLAB Function block: a function \
                 f(t, u, s) of the time, the input vector and a Dict for the block's own state, returning the outputs. \
                 A model with this block runs in Julia Editor."],
        eq: &[r"(y_1, \dots, y_m) = f(t,\ [u_1, \dots, u_n],\ s)"],
        ports: &[("u#", "input number # (u[#] in the code)"), ("y#", "output number #")],
        params: &[("Inputs", "n, the number of inputs (1 – 8)"),
                  ("Outputs", "m, the number of outputs (1 – 8)"),
                  ("Code", "⨍ Edit in Julia Editor opens the block's file, written from a template the first time")],
        notes: &["The template is a PI controller: change it, save (Ctrl+S) and press ▶ Run.",
                 "s starts empty at each run; keep integrals and previous values in it (s[:integral]).",
                 "Changing the number of ports: change the function to match (the panel offers a new template)."],
        mujoco: "",
        matlab: "Simulink: MATLAB Function",
        julia: "the file is plain Julia: KinetusLab calls the function at every step",
        see: &[B::Pid, B::StateFeedback],
    },
    // ----------------------------------------------------------------- Sinks
    Page {
        t: B::Scope,
        what: &["Plots its input signals against time after ▶ Run, in the Scopes window."],
        eq: &[],
        ports: &[("in#", "signal number # (its name in the legend is the signal's)")],
        params: &[("Inputs", "the number of signals plotted together")],
        notes: &["Double-click a Scope (or 📈 Show the Scopes) to bring the Scopes window to the front.",
                 "The Analysis window's step and Bode pages use the Scopes' signals as the outputs.",
                 "A reference (a Step or Constant source) is drawn dashed."],
        mujoco: "",
        matlab: "Simulink: Scope",
        julia: "the model's Julia script plots each Scope with Makie",
        see: &[B::Step, B::Sensor, B::Display, B::ToWorkspace],
    },
    Page {
        t: B::Display,
        what: &["Shows the value of its input on the block: the last value of a run. While the Scopes replay a run it \
                 follows them, and while a model runs on an Arduino it shows the value as it changes."],
        eq: &[],
        ports: &[("u", "the signal shown")],
        params: &[("Significant digits", "how many digits are shown, 1 … 10 (4: 0.1235, 14.99, 1.235e+06)")],
        notes: &["A Display is a sink, as a Scope: it does not change the run, and the analyses leave it out.",
                 "The number fills the block: drag the block's corner for a larger one.",
                 "To read a value at another time, use the Scopes window's Cursors."],
        mujoco: "",
        matlab: "Simulink: Display",
        julia: "not in the model's Julia script: there the signals are arrays already (print the last value)",
        see: &[B::Scope, B::ToWorkspace, B::AnalogIn],
    },
    Page {
        t: B::ToFile,
        what: &["After each ▶ Run, writes its input to a CSV file: a header line t,<signal> and then one row per time \
                 step (t [s] and the value)."],
        eq: &[],
        ports: &[("u", "the signal written")],
        params: &[("File name", "a name (out.csv) or a full path; .csv is added to a name without an extension. A name \
                    without a folder goes in the model's folder (the models folder until the model is saved)")],
        notes: &["The file is written again after every run: copy it to keep a run.",
                 "Two To File blocks cannot write the same file.",
                 "Simulink's To File writes a MAT-file; this one writes CSV, which Excel, MATLAB (readmatrix) and Julia read.",
                 "The Scopes window's ⋯ More ▸ Export CSV… saves every Scope signal of a run at once."],
        mujoco: "",
        matlab: "Simulink: To File",
        julia: "read it with readdlm (DelimitedFiles) or CSV.jl",
        see: &[B::ToWorkspace, B::Scope],
    },
    Page {
        t: B::ToWorkspace,
        what: &["After each ▶ Run, puts its input into Julia Editor's workspace as a variable with .time [s] and .data, \
                 as Simulink's To Workspace (Timeseries format) does in MATLAB."],
        eq: &[],
        ports: &[("u", "the signal saved")],
        params: &[("Variable name", "a Julia variable name, e.g. simout (letters, digits and _)")],
        notes: &["KinetusLab writes <model>_workspace.jl (and a CSV file per variable) in the Julia scripts folder and \
                  Julia Editor runs it: it is started if it is not open. When it is busy, run that script yourself.",
                 "In Julia Editor: plot(simout.time, simout.data), or simout.data[end] for the last value.",
                 "Two To Workspace blocks cannot use the same variable."],
        mujoco: "",
        matlab: "Simulink: To Workspace (simout.Time, simout.Data)",
        julia: "a NamedTuple: simout.time, simout.data and simout.signal (its name)",
        see: &[B::ToFile, B::Display, B::Scope],
    },
    Page {
        t: B::StopSim,
        what: &["Ends the run when the size of its input is above the limit, as Simulink's Stop Simulation. On an Arduino run \
                 every output is switched off at once: use it to protect a machine (a robot that fell, a cart near its end stop)."],
        eq: &["stop when |u| > limit"],
        ports: &[("u", "the signal watched")],
        params: &[("Limit", "0 or more, in the unit of u. 0 stops at any input that is not zero, as Simulink's block does")],
        notes: &["The results up to the stop are shown, and the status bar names the block that stopped the run.",
                 "It acts on the PC: it is an extra protection, not an emergency stop. Keep a hand on the switch.",
                 "A model with a Julia Function block runs in Julia, which leaves this block out."],
        mujoco: "",
        matlab: "Simulink: Stop Simulation (there with a Compare To Constant block in front for a limit)",
        julia: "not in the model's Julia script",
        see: &[B::Scope, B::Saturation, B::MotorDriver],
    },
    // ----------------------------------------------------------------- Electrical
    Page {
        t: B::Resistor,
        what: &["An ideal resistor between its terminals + (p) and − (n). Electrical terminals join into nodes: a wire \
                 has no direction, and every element connected at a node shares its voltage."],
        eq: &[r"v = R\,i \qquad v = v_p - v_n"],
        ports: &[("p", "terminal + (the current i is counted from p through the element to n)"), ("n", "terminal −")],
        params: &[("Resistance", "R [Ω], > 0")],
        notes: &["Every electrical block uses the same signs, as Simscape Electrical: v = v(p) − v(n), and i flows from p \
                  through the block to n.",
                 "A capacitor that would need the rate of change of a source (two capacitors in series on a source, a \
                  capacitor across a motor) needs a resistor in series: a real capacitor's ESR, e.g. 0.01 Ω."],
        mujoco: "",
        matlab: "Simscape Electrical: Resistor",
        julia: "ModelingToolkitStandardLibrary: Electrical.Resistor",
        see: &[B::Capacitor, B::Inductor, B::ElecRef],
    },
    Page {
        t: B::Capacitor,
        what: &["An ideal capacitor. Its voltage is a state of the circuit: it starts at the initial voltage."],
        eq: &[r"i = C\,\frac{dv}{dt}"],
        ports: &[("p", "terminal +"), ("n", "terminal −")],
        params: &[("Capacitance", "C [F], > 0"), ("Initial voltage", "v(0) [V]")],
        notes: &["Capacitors in parallel share one voltage: KinetusLab merges them into one state (C1 + C2), and the \
                  circuit equations list the merged one (C2.v = C1.v). Give them the same initial voltage.",
                 "A capacitor straight across an ideal voltage source just follows the source: it changes nothing else, and \
                  its initial voltage is not used (a warning says so).",
                 "A capacitor whose current would need the rate of change of a source (two capacitors in series on a \
                  source, a capacitor across a motor or with an ammeter on a source) is refused: add a resistor in series.",
                 "A capacitor blocks DC: in steady state its current is 0."],
        mujoco: "",
        matlab: "Simscape Electrical: Capacitor",
        julia: "ModelingToolkitStandardLibrary: Electrical.Capacitor",
        see: &[B::Resistor, B::Inductor, B::VoltageSensor],
    },
    Page {
        t: B::Inductor,
        what: &["An ideal inductor. Its current is a state of the circuit: it starts at the initial current."],
        eq: &[r"v = L\,\frac{di}{dt}"],
        ports: &[("p", "terminal +"), ("n", "terminal −")],
        params: &[("Inductance", "L [H], > 0"), ("Initial current", "i(0) [A]")],
        notes: &["Inductors in series carry one current: KinetusLab merges them into one state (L1 + L2), and the \
                  circuit equations list the merged one (L2.i = L1.i). Give them the same initial current.",
                 "An inductor in series with a current source just follows the source's current (its initial current is not \
                  used: a warning says so). One whose voltage would \
                  need the rate of change of a source current (a voltmeter across it, or another inductor beside it on \
                  the source) is refused: add a resistor in parallel.",
                 "In a DC motor's armature, La is the electrical lag L/R before the torque follows the voltage."],
        mujoco: "",
        matlab: "Simscape Electrical: Inductor",
        julia: "ModelingToolkitStandardLibrary: Electrical.Inductor",
        see: &[B::Resistor, B::Capacitor, B::EmConverter],
    },
    Page {
        t: B::VoltageSource,
        what: &["An ideal voltage source: it gives its voltage whatever current the circuit draws. Value from: input v \
                 (a signal sets it: wire a Step, a Signal Generator or a controller's output) or constant (a battery, \
                 a DC supply: no input port, the value beside its symbol)."],
        eq: &[r"v_p - v_n = v"],
        ports: &[("v", "input: the voltage [V] (only when its value comes from the input)"), ("p", "terminal +"), ("n", "terminal −")],
        params: &[("Value from", "input v or constant"), ("Voltage", "the constant voltage [V]")],
        notes: &["The input signal is held over each step h, as every block's input.",
                 "Connect − to an Electrical Reference (or to the circuit) as on a schematic."],
        mujoco: "",
        matlab: "Simscape Electrical: Controlled Voltage Source (input), DC Voltage Source (constant)",
        julia: "ModelingToolkitStandardLibrary: Electrical.Voltage",
        see: &[B::CurrentSource, B::ElecRef, B::Step],
    },
    Page {
        t: B::CurrentSource,
        what: &["An ideal current source: the current from + (p) through the source to − (n) is i, as in Simscape (the \
                 arrow in its icon), so in the outside circuit a positive i leaves at −. Value from: input i (a signal) or \
                 constant."],
        eq: &[r"i_{p \to n} = i"],
        ports: &[("i", "input: the current [A] (only when its value comes from the input)"), ("p", "terminal +"), ("n", "terminal −")],
        params: &[("Value from", "input i or constant"), ("Current", "the constant current [A]")],
        notes: &["A current source in series with an inductor sets the inductor's current. A current source with no \
                  other path for its current (a node reached only through it) is an error: the voltage across it is \
                  not fixed."],
        mujoco: "",
        matlab: "Simscape Electrical: Controlled Current Source (input), DC Current Source (constant)",
        julia: "ModelingToolkitStandardLibrary: Electrical.Current",
        see: &[B::VoltageSource, B::CurrentSensor],
    },
    Page {
        t: B::ElecRef,
        what: &["Ground: the node at 0 V that every voltage is measured from. Every circuit needs at least one; several \
                 Electrical Reference blocks are all the same node (fewer wires on the canvas)."],
        eq: &[r"v = 0"],
        ports: &[("g", "the terminal at 0 V")],
        params: &[],
        notes: &["A circuit (or a part of one) with no reference cannot be solved: KinetusLab names its blocks."],
        mujoco: "",
        matlab: "Simscape Electrical: Electrical Reference",
        julia: "ModelingToolkitStandardLibrary: Electrical.Ground",
        see: &[B::VoltageSource, B::Resistor],
    },
    Page {
        t: B::VoltageSensor,
        what: &["Measures the voltage between its terminals as a signal, for a Scope or a controller. It is ideal: no \
                 current flows into it."],
        eq: &[r"v = v_p - v_n"],
        ports: &[("p", "terminal +"), ("n", "terminal −"), ("v", "output: the voltage [V]")],
        params: &[],
        notes: &["Connect it across the element (in parallel), e.g. p to a capacitor's + and n to ground.",
                 "A sensor that would read an impulse is refused: the voltage across an inductor fed by a current source \
                  is L·di/dt, which jumps without bound when the source steps. Put a resistor in parallel with the \
                  inductor (Simscape returns the impulse instead)."],
        mujoco: "",
        matlab: "Simscape Electrical: Voltage Sensor (with a PS-Simulink Converter)",
        julia: "ModelingToolkitStandardLibrary: Electrical.VoltageSensor",
        see: &[B::CurrentSensor, B::Scope],
    },
    Page {
        t: B::CurrentSensor,
        what: &["Measures the current through it as a signal: the current from + (p) through the sensor to − (n). It \
                 is ideal: no voltage across it."],
        eq: &[r"i = i_{p \to n} \qquad v_p = v_n"],
        ports: &[("p", "terminal +"), ("n", "terminal −"), ("i", "output: the current [A]")],
        params: &[],
        notes: &["Put it in series, in the branch whose current you want (an ammeter).",
                 "A sensor that would read an impulse is refused: the current of a capacitor straight across a voltage \
                  source is C·dv/dt, which jumps without bound when the source steps. Put a resistor in series with the \
                  capacitor (its ESR; Simscape returns the impulse instead). Without the sensor the circuit runs, with \
                  the capacitor's voltage fixed by the source."],
        mujoco: "",
        matlab: "Simscape Electrical: Current Sensor (with a PS-Simulink Converter)",
        julia: "ModelingToolkitStandardLibrary: Electrical.CurrentSensor",
        see: &[B::VoltageSensor, B::Scope],
    },
    Page {
        t: B::EmConverter,
        what: &["Couples a circuit to a MuJoCo joint, as a DC motor's armature: the shaft speed makes a back-EMF in \
                 the circuit, and the armature current makes a torque on the shaft. With Ra, La and a voltage source in \
                 series it is a DC motor; the rotor's inertia and friction are the joint's and its Solid's.",
                "Wire the joint's speed output w (Revolute: tick rate w) to w, and t to the joint's torque input (tick \
                 Actuation)."],
        eq: &[r"v_p - v_n = K\,\omega \qquad \tau = K\,i \qquad \frac{\omega(s)}{V(s)} = \frac{K}{(Js + b)(Ls + R) + K^2}"],
        ports: &[("p", "terminal +"), ("n", "terminal −"), ("w", "input: the shaft speed ω [rad/s]"),
                 ("t", "output: the torque τ on the shaft [N·m]")],
        params: &[("Constant K", "K [V·s/rad] = [N·m/A]: the back-EMF and the torque constant (equal in SI units)")],
        notes: &["Energy is kept: the electrical power v·i into it equals the mechanical power τ·ω out.",
                 "The circuit and the mechanics exchange ω and τ once per step h (held over the step): use h ≤ 1 ms when \
                  the electrical lag L/R is short.",
                 "The Linearisation page linearises the circuit and the mechanism together: the motor's poles."],
        mujoco: "",
        matlab: "Simscape Electrical: Rotational Electromechanical Converter (or DC Motor)",
        julia: "ModelingToolkitStandardLibrary: Electrical.EMF",
        see: &[B::Revolute, B::Inductor, B::VoltageSource],
    },
    // ----------------------------------------------------------------- Arduino (Connected IO)
    Page {
        t: B::AnalogIn,
        what: &["Reads an analog pin of a real Arduino board every sample time Ts, while ▶ Run runs the model on the PC \
                 (Connected IO, as Simulink's Arduino support package). The output is the 10-bit reading 0 … 1023.",
                "Upload the KinetusLab IO sketch to the board once (Help ▸ Arduino sketch), then choose the port and Ts \
                 in Model settings."],
        eq: &[r"y = \text{round}\left(1023\,\frac{V_{pin}}{5\ \text{V}}\right), \qquad V_{pin} = \frac{5}{1023}\,y"],
        ports: &[("y", "output: the reading 0 … 1023, held between samples")],
        params: &[("Pin", "A0 … A5 on an Uno, A0 … A15 on a Mega 2560")],
        notes: &["A Gain of 5/1023 turns the reading into volts; a potentiometer on a shaft gives its angle the same way.",
                 "Never put more than 5 V on a pin (3.3 V on 3.3 V boards)."],
        mujoco: "",
        matlab: "Simulink Support Package for Arduino: Analog Input",
        julia: "",
        see: &[B::DigitalIn, B::Encoder, B::Gain],
    },
    Page {
        t: B::DigitalIn,
        what: &["Reads a digital pin of a real Arduino board every sample time Ts: 1 when the pin is HIGH, 0 when LOW. \
                 It runs while ▶ Run runs the model on the PC (Connected IO)."],
        eq: &[r"y = \begin{cases} 1 & \text{pin HIGH} \\ 0 & \text{pin LOW} \end{cases}"],
        ports: &[("y", "output: 0 or 1, held between samples")],
        params: &[("Pin", "digital pins 2 … 13 (0 and 1 carry the USB serial)")],
        notes: &["A push button or limit switch needs a pull-down resistor (10 kΩ from the pin to GND), so the pin reads \
                  0 when the button is open."],
        mujoco: "",
        matlab: "Simulink Support Package for Arduino: Digital Input",
        julia: "",
        see: &[B::AnalogIn, B::DigitalOut, B::Relay],
    },
    Page {
        t: B::Encoder,
        what: &["Counts the pulses of a quadrature encoder (the two channels A and B of a motor's encoder) on a real \
                 Arduino board, and gives the count every sample time Ts. The count starts at 0 when the run starts and \
                 goes down when the shaft turns the other way.",
                "The board counts every edge itself (interrupts), so no pulse is missed between samples."],
        eq: &[r"\theta = \frac{2\pi}{4N}\,y \ \text{[rad]}, \qquad \omega \approx \frac{\theta_k - \theta_{k-1}}{T_s}"],
        ports: &[("y", "output: the count (4 per encoder line with A and B on interrupt pins; 2 per line otherwise)")],
        params: &[("Channel A", "an interrupt pin: 2 or 3 on an Uno; also 18 … 21 on a Mega 2560"), ("Channel B", "another digital pin; an interrupt pin counts 4 per line")],
        notes: &["N is the encoder's lines (pulses) per revolution of the shaft it is on; check the motor's datasheet, and the \
                  gear ratio if the encoder is on the motor before the gearbox.",
                 "If the count goes the wrong way, swap A and B (or put a Gain of −1 after the block).",
                 "At most two encoders per board."],
        mujoco: "",
        matlab: "Simulink Support Package for Arduino: Encoder",
        julia: "",
        see: &[B::Pwm, B::AnalogIn, B::Gain],
    },
    Page {
        t: B::DigitalOut,
        what: &["Sets a digital pin of a real Arduino board every sample time Ts: HIGH (5 V) when the input is 0.5 or \
                 more, LOW (0 V) otherwise. It runs while ▶ Run runs the model on the PC (Connected IO); the pin goes LOW \
                 when the run ends."],
        eq: &[r"\text{pin} = \begin{cases} \text{HIGH} & u \ge 0.5 \\ \text{LOW} & u < 0.5 \end{cases}"],
        ports: &[("u", "input: 1 for HIGH, 0 for LOW (a Relay's output, a comparison)")],
        params: &[("Pin", "digital pins 2 … 13; pin 13 is the board's own LED")],
        notes: &["A pin gives at most 20 mA: an LED needs a series resistor (about 220 Ω), and a motor, relay or solenoid \
                  needs a driver (transistor, relay module).",
                 "The board switches every output off when the PC stops talking to it for 250 ms."],
        mujoco: "",
        matlab: "Simulink Support Package for Arduino: Digital Output",
        julia: "",
        see: &[B::Pwm, B::Relay, B::DigitalIn],
    },
    Page {
        t: B::Pwm,
        what: &["Drives a PWM pin of a real Arduino board (marked ~) every sample time Ts: the input, rounded and limited \
                 to 0 … 255, is the duty (255: always on). The average voltage is duty/255 × 5 V. It runs while ▶ Run \
                 runs the model on the PC (Connected IO); the duty goes to 0 when the run ends."],
        eq: &[r"d = \min\left(255,\ \max\left(0,\ \text{round}(u)\right)\right), \qquad \bar V = \frac{d}{255}\,5\ \text{V}"],
        ports: &[("u", "input: the duty 0 … 255 (a controller's output through a Gain and a Saturation)")],
        params: &[("Pin", "a pin with PWM: 3, 5, 6, 9, 10 or 11 on an Uno")],
        notes: &["Drive a motor through a driver board (an H-bridge such as L298N or TB6612), never straight from the pin; \
                  a second Digital Output sets its direction.",
                 "The PWM frequency is about 490 Hz (980 Hz on pins 5 and 6).",
                 "A PID's output in volts becomes a duty with a Gain of 255/V_supply."],
        mujoco: "",
        matlab: "Simulink Support Package for Arduino: PWM",
        julia: "",
        see: &[B::DigitalOut, B::Encoder, B::Saturation],
    },
    Page {
        t: B::MotorDriver,
        what: &["Drives a DC motor both ways from a real Arduino board, through an H-bridge with two inputs per motor (DRV8833, \
                 as on the MinSeg kits). The input is the motor voltage in volts, so a controller designed on a motor model \
                 connects to it directly. It is written every sample time Ts while ▶ Run runs the model on the PC.",
                "One input of the driver is held high and the other is switched (PWM), so the motor is driven for part of each \
                 period and shorted (braked) for the rest: its mean voltage is u."],
        eq: &[r"d = \frac{u}{V_s}, \quad -1 \le d \le 1, \qquad \bar V_{motor} = d\,V_s"],
        ports: &[("u", "input: the motor voltage [V], limited to ± the supply voltage")],
        params: &[("Input A", "a pin with PWM; it is high when u is positive"), ("Input B", "another pin with PWM"),
                  ("Supply voltage", "the driver's supply [V]: about 4.9 V for a MinSeg on USB; measure it on a battery")],
        notes: &["MinSegMega motor 1: A = 44, B = 45. MinSeg M2V5 motor 1: A = 7, B = 6. Choose the Arduino Mega 2560 as the Board in \
                  Model settings.",
                 "Before closing a loop, check that a positive voltage makes the encoder count up; if not, swap the encoder's A and \
                  B, or the loop runs away.",
                 "u = 0 brakes the motor; it turns freely when the run ends or the PC stops talking to the board for 250 ms."],
        mujoco: "",
        matlab: "Simulink Support Package for Arduino: two PWM blocks",
        julia: "",
        see: &[B::Encoder, B::Pwm, B::EmConverter],
    },
    Page {
        t: B::Imu,
        what: &["Reads one axis of a motion sensor (IMU, an MPU6050) on a real Arduino board every sample time Ts: an acceleration \
                 or an angular rate. Use one block per signal; all of them are read at the same instant.",
                "At rest the accelerometer measures gravity, so it gives the tilt but is disturbed by motion; the gyro gives a \
                 clean rate, but its integral drifts. A complementary filter joins the two."],
        eq: &[r"\theta_{acc} \approx \frac{a}{g}, \qquad \hat\theta = \frac{\tau\,\omega_{gyro} + \theta_{acc}}{\tau s + 1}"],
        ports: &[("y", "output: acceleration [m/s²] or angular rate [rad/s], held between samples")],
        params: &[("Signal", "the acceleration or the angular rate along x, y or z (printed on the sensor's board)")],
        notes: &["The sensor goes on SDA and SCL: pins 20 and 21 on a Mega 2560, A4 and A5 on an Uno; those pins carry nothing else.",
                 "The ranges are ±2 g and ±500 °/s, with a low-pass filter of about 42 Hz in the sensor (about 5 ms of delay).",
                 "A gyro at rest reads a small constant (its bias): note it and subtract it with a Constant and a Sum.",
                 "If the sensor stops answering during a run, the board switches its outputs off and the run ends."],
        mujoco: "",
        matlab: "Simulink Support Package for Arduino: MPU6050 IMU Sensor",
        julia: "",
        see: &[B::Encoder, B::MotorDriver, B::TransferFcn],
    },
    // ----------------------------------------------------------------- Subsystems
    Page {
        t: B::Subsystem,
        what: &["A group of blocks shown as one block, to keep a large model readable. Its ports are the Inport, \
                 Outport and Connection Port blocks inside it, from top to bottom. It can mix signal and MuJoCo blocks.",
                "A mask gives it its own icon, description and parameter dialog, as in Simulink."],
        eq: &[],
        ports: &[("*", "named after the Inport, Outport and Connection Port blocks inside")],
        params: &[("Contains", "how many blocks are inside"),
                  ("Mask parameters", "with a mask: the parameters its dialog shows, each linked to fields of the blocks inside")],
        notes: &["Select blocks and press Ctrl+G (Diagram ▸ Create subsystem) to make one; Ctrl+Shift+G ungroups it.",
                 "Double-click it (or ↘ Open) to edit the inside in a tab; Ctrl+M edits its mask, Ctrl+U looks under it.",
                 "The simulation expands it in place: the results are the same as without it."],
        mujoco: "none: its blocks are written as if they were not grouped",
        matlab: "Simulink: Subsystem (and Mask Editor)",
        julia: "",
        see: &[B::Inport, B::Outport, B::ConnPort],
    },
    Page {
        t: B::Inport,
        what: &["Inside a subsystem: a signal coming in. It becomes an input port on the subsystem block, named after it."],
        eq: &[],
        ports: &[("y", "the signal arriving from outside")],
        params: &[],
        notes: &["The ports on the subsystem block follow the port blocks' order from top to bottom."],
        mujoco: "",
        matlab: "Simulink: In1 (Inport)",
        julia: "",
        see: &[B::Outport, B::Subsystem],
    },
    Page {
        t: B::Outport,
        what: &["Inside a subsystem: a signal going out. It becomes an output port on the subsystem block, named after it."],
        eq: &[],
        ports: &[("u", "the signal sent outside")],
        params: &[],
        notes: &["The ports on the subsystem block follow the port blocks' order from top to bottom."],
        mujoco: "",
        matlab: "Simulink: Out1 (Outport)",
        julia: "",
        see: &[B::Inport, B::Subsystem],
    },
    Page {
        t: B::ConnPort,
        what: &["Inside a subsystem: a physical (frame) connection through its boundary. It becomes a frame port on the \
                 subsystem block, so a mechanism can continue outside it."],
        eq: &[],
        ports: &[("F", "the frame inside, joined to the frame port outside")],
        params: &[("Side", "whether the port is on the subsystem block's left or right")],
        notes: &["Use it to make a reusable part (a link, a motor rig) with frames to attach it by."],
        mujoco: "",
        matlab: "Simscape: Connection Port",
        julia: "",
        see: &[B::Subsystem, B::Transform],
    },
];

/// "Getting started" for the controllers: how to wire the block into a loop (a sketch drawn in a
/// monospace font) and how to choose its values, with the values of a model that uses it.
pub struct Start {
    pub t: BType,
    pub wiring: &'static str,
    pub steps: &'static [&'static str],
}

const LOOP_SISO: &str = "\
 Step (r) ──► Sum +− ──e──► [ BLOCK ] ──u──► plant input
                ▲                           (joint torque t, force f,
                │ −                          Transfer Fcn u)
                └──────── y ◄── plant output (joint q, sensor x)";

pub static STARTS: &[Start] = &[
    Start {
        t: B::Pid,
        wiring: LOOP_SISO,
        steps: &["Wire it as above: the Sum's first input is the reference r, the second the measured output y, so the PID \
                  gets e = r − y. The PID's output goes to the plant's input.",
                 "Tune step by step: start with Ki = 0 and Kd = 0; raise Kp until the output reaches the reference quickly; \
                  add Kd to damp the overshoot; then add a little Ki to remove the steady-state error. Press ▶ Run after each change.",
                 "N: 100 rad/s works in most models; lower it (5 – 20) if u is noisy.",
                 "Output limits: what the actuator can give (e.g. −40 and 40 N·m); leave both 0 for no limits.",
                 "The gains depend on the plant (its mass, units, gear), so there is no single typical value. In the examples: \
                  Two-link robot arm, PID1: Kp 40, Ki 40, Kd 6, N 100, limits ±40 N·m. Cart-pole balanced by PID: Kp 60, \
                  Ki 20, Kd 8, N 100, limits ±50 N. Two-tank level control (PI): Kp 20, Ki 0.5, Kd 0, limits 0 … 5.",
                 "A new block starts as a P controller: Kp 1, Ki 0, Kd 0."],
    },
    Start {
        t: B::LeadLag,
        wiring: LOOP_SISO,
        steps: &["Wire it as the PID: e = r − y in, the plant's input out.",
                 "Lead, for more phase margin at the crossover frequency ωc you want: choose a ratio α = p/z (10 gives about \
                  55° of lead), then z = ωc/√α and p = ωc·√α. Then set k so that the loop gain at ωc is 1 (read it on the \
                  Analysis window's Frequency response page).",
                 "Lag, for a smaller steady-state error: z about ωc/10 and p = z/α; the low-frequency gain is then α times the \
                  high-frequency gain.",
                 "A new block is a lead with k 1, z 1, p 10 rad/s: α = 10, about 55° of lead at √10 ≈ 3.2 rad/s."],
    },
    Start {
        t: B::StateFeedback,
        wiring: "\
 Step (r) ───────────────► r  ┐
 joint position (q or p) ─► x1 │
 joint rate (w or v)     ─► x2 ├─[ State Feedback ]──u──► plant input
 …                       ─► xn ┘",
        steps: &["Measure every state: tick Sensing (position and rate) on each joint and wire each output to an x input. \
                  Set States to their number.",
                 "Any order works, but the gains k1 … kn follow it: ⚙ Design K (LQR)… lists the x inputs in that order and \
                  computes K and N from the model's linearisation.",
                 "In the LQR panel, start with Q = 1 for every state and R = 1; raise a state's Q to make it settle faster, \
                  raise R for gentler inputs. Choose which x input should follow r (N is then set for zero steady-state error).",
                 "A new block has 2 states, k1 = k2 = 1, N = 1."],
    },
    Start {
        t: B::Mpc,
        wiring: "\
 Step (r) ───────► ref ┐
                       ├─[ MPC Controller ]──u──► plant input
 plant output y ─► mo  ┘",
        steps: &["Wire the reference to ref and the measured plant output to mo (no Sum: the MPC compares them itself).",
                 "Model: ⚙ Model from linearisation fills G(s) from the plant; or type the plant's transfer function.",
                 "Sample time Ts: about a tenth of the plant's rise time (0.05 s in the examples). Prediction horizon: Np·Ts \
                  should cover most of the settling time (Np 20 – 30). Control horizon: 3 – 10 moves.",
                 "Weights: Q on tracking, R on input changes; only their ratio matters. Raise R for gentler, slower moves.",
                 "In the template MPC: mass-spring-damper position control: G = 1/(s² + 2s + 20), Ts 0.05 s, Np 30, Nc 5, Q 1000, R 0.01, input \
                  limits ±10 N.",
                 "A new block: G = 1/(s + 1), Ts 0.05 s, Np 20, Nc 3, Q 1, R 0.01, limits ±1."],
    },
    Start {
        t: B::StateMpc,
        wiring: "\
 reference ─────► ref ┐
 state x1  ─────► x1  │
 …                    ├─[ State MPC ]──u──► plant input
 state xn  ─────► xn  ┘",
        steps: &["Wire the reference to ref and every measured state to x1 … xn, in the order of the model's A and B (the \
                  first state is the one taken to ref).",
                 "Model A, B: the plant's linear model (Analysis ▸ Linearisation shows A and B).",
                 "Start with the state weights Q = 1, r small (0.1), rd 0; raise Q of the first state for faster tracking, \
                  rd for smoother inputs. Tube MPC: limit tightening a small part of the input range, ρ 0.1.",
                 "In the example Lane change: MPC versus tube MPC: Ts 0.05 s, Np 30, Nc 10, Q = 10, 0.5, 5, 0.5, r 5, rd 20, ρ 0.1.",
                 "A new block models a mass (x = position, speed): A = 0 1; 0 0, B = 0 1, Ts 0.05 s, Np 30, Nc 5."],
    },
    Start {
        t: B::Relay,
        wiring: LOOP_SISO,
        steps: &["Wire it as the PID: e = r − y in, the plant's input out (a heater's power, a motor's on/off voltage).",
                 "Switch-on point above the switch-off point: on 0.5 and off −0.5 switch on when the output is 0.5 below the \
                  reference and off when it is 0.5 above (a ±0.5 band).",
                 "Output when on / off: the actuator's two levels, e.g. 1 and 0 for a heater, ±1 for a motor.",
                 "In the On-off (relay) temperature control example: on 0.5, off −0.5, on 1, off 0 (a ±0.5 °C band)."],
    },
    Start {
        t: B::JuliaFcn,
        wiring: "\
 Step (r) ──► u1 ┐
                 ├─[ Julia Function ]── y1 ──► plant input
 plant y  ──► u2 ┘",
        steps: &["Set Inputs to 2 and wire r to u1 and the measured output to u2: the template then computes e = u1 − u2 \
                  and a PI controller. Wire y1 to the plant's input.",
                 "⨍ Edit in Julia Editor opens the code; change it, save with Ctrl+S, press ▶ Run in KinetusLab.",
                 "Keep anything that must last between steps (an integral, the last time) in s, e.g. s[:integral]."],
    },
];

pub fn start_of(t: BType) -> Option<&'static Start> {
    STARTS.iter().find(|s| s.t == t)
}

pub fn page(t: BType) -> &'static Page {
    PAGES.iter().find(|p| p.t == t).expect("every block has a help page (test)")
}

/// The library group of a block ("Joints", "Math" …) and its library ("MuJoCo", "Control", "Subsystems").
pub fn library_of(t: BType) -> (&'static str, &'static str) {
    let group = scape::LIBRARY.iter().find(|(_, ts)| ts.contains(&t)).map(|g| g.0).unwrap_or("");
    let lib = scape::LIBRARIES.iter().find(|l| l.2.contains(&group)).map(|l| l.0).unwrap_or("");
    (group, lib)
}

/// A block of this type with every optional port and field on (the help lists them all).
pub fn full_kind(t: BType) -> BKind {
    let mut k = t.default_kind();
    match &mut k {
        BKind::Revolute(j) | BKind::Prismatic(j) => {
            j.actuated = true;
            j.sense_q = true;
            j.sense_v = true;
            j.limited = true;
            j.force_limit = Some(1.0);
        }
        BKind::Solid { inertia, .. } => *inertia = scape::Inertia::Custom([1.0, 1.0, 1.0]),
        BKind::Sensor { rotation } => *rotation = true,
        _ => {}
    }
    k
}

/// The meaning of port `name` on page `p` (`#` in the page matches the port's number).
pub fn port_meaning(p: &Page, name: &str) -> Option<String> {
    for (k, m) in p.ports {
        if *k == "*" {
            return Some(m.to_string());
        }
        if let Some(stem) = k.strip_suffix('#') {
            if let Some(num) = name.strip_prefix(stem).filter(|n| !n.is_empty() && n.chars().all(|c| c.is_ascii_digit())) {
                return Some(m.replace('#', num));
            }
        } else if *k == name {
            return Some(m.to_string());
        }
    }
    None
}

/// The gallery models (New / Examples) that use each block type: (model index, section, name).
fn used_in(t: BType) -> Vec<(usize, &'static str, &'static str)> {
    static USE: OnceLock<Vec<(usize, &'static str, &'static str, Vec<BType>)>> = OnceLock::new();
    let all = USE.get_or_init(|| {
        fn collect(d: &scape::Diagram, out: &mut Vec<BType>) {
            for b in &d.blocks {
                out.push(b.kind.btype());
                if let BKind::Subsystem { inner, .. } = &b.kind {
                    collect(inner, out);
                }
            }
        }
        scape::gallery().into_iter().enumerate().map(|(k, (s, n, d))| {
            let mut v = vec![];
            collect(&d, &mut v);
            (k, s, n, v)
        }).collect()
    });
    all.iter().filter(|m| m.3.contains(&t) && m.1 != "Templates").map(|m| (m.0, m.1, m.2)).collect()
}

/// The Block help window's state (KinetusLab).
pub struct BlockHelp {
    pub open: bool,
    pub page: BType,
    /// follow the selected block
    pub follow: bool,
    back: Vec<BType>,
    search: String,
    /// the list of all blocks on the left (Help ▸ Block reference)
    pub list: bool,
}

/// What a click in the help window asks KinetusLab to do.
pub enum HelpAct {
    OpenModel(usize),
}

impl Default for BlockHelp {
    fn default() -> Self {
        BlockHelp { open: false, page: BType::Pid, follow: true, back: vec![], search: String::new(), list: false }
    }
}

impl BlockHelp {
    /// Open the page of `t` (from a block's ? Help, F1 or its menu).
    pub fn show(&mut self, t: BType) {
        self.go(t);
        self.open = true;
    }

    /// Help ▸ Block reference: the window with the list of all blocks.
    pub fn show_reference(&mut self) {
        self.open = true;
        self.list = true;
    }

    fn go(&mut self, t: BType) {
        if self.open && t != self.page {
            self.back.push(self.page);
            if self.back.len() > 30 {
                self.back.remove(0);
            }
        }
        self.page = t;
    }

    /// The selected block changed (with Follow on, the page follows it).
    pub fn selected(&mut self, t: Option<BType>) {
        if let Some(t) = t.filter(|_| self.open && self.follow) {
            if t != self.page {
                self.go(t);
            }
        }
    }

    /// Draw the window; `kind` is the selected block when it is of the page's type (its ports then
    /// show as set up), else the page shows every optional port.
    pub fn window(&mut self, ctx: &egui::Context, kind: Option<&BKind>) -> Option<HelpAct> {
        if !self.open {
            return None;
        }
        let mut open = true;
        let mut act = None;
        egui::Window::new("Block help").id(egui::Id::new("block_help")).title_bar(true).open(&mut open)
            // over the canvas, not the Library or the properties panel
            .default_pos(ctx.content_rect().center() - vec2(280.0, 280.0))
            .default_size({
                // at most 60 % of the window's width and 80 % of its height (1100 × 700 screens)
                let s = ctx.content_rect().size();
                [(if self.list { 760.0f32 } else { 560.0 }).min(s.x * 0.6), 600.0f32.min(s.y * 0.8)]
            }).min_width(360.0).resizable(true).collapsible(true)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if ui.add_enabled(!self.back.is_empty(), egui::Button::new("◀ Back")).clicked() {
                        if let Some(t) = self.back.pop() {
                            self.page = t;
                        }
                    }
                    ui.toggle_value(&mut self.list, "☰ All blocks").on_hover_text("The list of every block, by library");
                    ui.checkbox(&mut self.follow, "Follow the selection")
                        .on_hover_text("Show the help of the block you click on the canvas");
                });
                ui.separator();
                let h = ui.available_height();
                ui.horizontal_top(|ui| {
                    if self.list {
                        ui.vertical(|ui| {
                            ui.set_width(190.0);
                            ui.add(egui::TextEdit::singleline(&mut self.search).hint_text("🔍 Search blocks").desired_width(180.0));
                            egui::ScrollArea::vertical().id_salt("bh_list").max_height(h - 34.0).show(ui, |ui| {
                                let q = self.search.to_lowercase();
                                for (lib, _, groups) in scape::LIBRARIES {
                                    let ts: Vec<BType> = scape::LIBRARY.iter().filter(|g| groups.contains(&g.0))
                                        .flat_map(|g| g.1.iter().copied())
                                        .filter(|t| q.is_empty() || t.label().to_lowercase().contains(&q) || t.tip().to_lowercase().contains(&q))
                                        .collect();
                                    if ts.is_empty() {
                                        continue;
                                    }
                                    ui.label(RichText::new(*lib).strong().color(pal().heading));
                                    for t in ts {
                                        if ui.selectable_label(self.page == t, format!("  {}", t.label())).clicked() {
                                            self.go(t);
                                        }
                                    }
                                }
                            });
                        });
                        ui.separator();
                    }
                    ui.vertical(|ui| {
                        egui::ScrollArea::vertical().id_salt(("bh_page", self.page.label())).auto_shrink(false).max_height(h).show(ui, |ui| {
                            let w = ui.available_width() - 14.0;
                            ui.set_max_width(w);
                            if let Some(a) = page_ui(ui, self.page, kind, &mut |t| self.go(t)) {
                                act = Some(a);
                            }
                        });
                    });
                });
            });
        if !open {
            self.open = false;
        }
        act
    }
}

/// A heading of the help page.
fn head(ui: &mut Ui, s: &str) {
    ui.add_space(6.0);
    ui.label(RichText::new(s).strong().size(15.0).color(pal().heading));
}

/// A row of a ports or parameters table: the name, then its meaning wrapped beside it.
fn row(ui: &mut Ui, name: &str, unit: &str, meaning: &str) {
    let w = ui.available_width();
    ui.horizontal_top(|ui| {
        let nw = 150.0f32.min(w * 0.38);
        ui.allocate_ui_with_layout(vec2(nw, 0.0), egui::Layout::top_down(egui::Align::Min), |ui| {
            ui.set_width(nw);
            ui.add(egui::Label::new(RichText::new(name).monospace().strong()).wrap());
            let _ = unit; // the meaning says the unit
        });
        ui.allocate_ui_with_layout(vec2(w - nw - 8.0, 0.0), egui::Layout::top_down(egui::Align::Min), |ui| {
            ui.set_max_width(w - nw - 8.0);
            tex::rich(ui, meaning, 14.0, ui.visuals().text_color(), false);
        });
    });
}

/// The page of `t`; `kind` is the selected block's kind when it is of this type.
fn page_ui(ui: &mut Ui, t: BType, kind: Option<&BKind>, go: &mut dyn FnMut(BType)) -> Option<HelpAct> {
    let p = page(t);
    let mut act = None;
    let (group, lib) = library_of(t);
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(t.label()).strong().size(20.0));
        ui.label(RichText::new(format!("{lib} ▸ {group}")).weak());
    });
    for s in p.what {
        ui.add_space(2.0);
        tex::rich(ui, s, 14.0, ui.visuals().text_color(), false);
    }
    if !p.eq.is_empty() {
        ui.add_space(4.0);
        for e in p.eq {
            egui::ScrollArea::horizontal().id_salt(("bh_eq", *e)).show(ui, |ui| tex::display(ui, e, 15.0));
        }
    }
    // ports: the selected block's (as set up) or those of a fully equipped block
    let k = kind.filter(|k| k.btype() == t).cloned().unwrap_or_else(|| full_kind(t));
    let ports = k.ports();
    if !ports.is_empty() {
        head(ui, "Ports");
        if kind.is_some_and(|k| k.btype() == t) {
            ui.label(RichText::new("as this block is set up").small().weak());
        } else if matches!(t, BType::Revolute | BType::Prismatic) {
            ui.label(RichText::new("every optional port shown; the panel's ticks add or remove them").small().weak());
        }
        for pt in &ports {
            let what = match pt.kind { PortKind::Frame => "frame", PortKind::In => "in", PortKind::Out => "out", PortKind::Elec => "terminal" };
            let meaning = port_meaning(p, &pt.name).unwrap_or_default();
            row(ui, &format!("{}  ({what})", pt.name), pt.unit, &meaning);
        }
    }
    if !p.params.is_empty() {
        head(ui, "Parameters");
        for (n, m) in p.params {
            row(ui, n, "", m);
        }
    }
    if let Some(s) = start_of(t) {
        head(ui, "Getting started");
        egui::ScrollArea::horizontal().id_salt(("bh_wire", t.label())).show(ui, |ui| {
            ui.label(RichText::new(s.wiring.replace("BLOCK", t.label())).monospace().size(12.5));
        });
        for (i, st) in s.steps.iter().enumerate() {
            ui.horizontal_top(|ui| {
                ui.label(format!("{}.", i + 1));
                ui.vertical(|ui| tex::rich(ui, st, 14.0, ui.visuals().text_color(), false));
            });
        }
    }
    if !p.notes.is_empty() {
        head(ui, "Notes");
        for n in p.notes {
            ui.horizontal_top(|ui| {
                ui.label("•");
                ui.vertical(|ui| tex::rich(ui, n, 14.0, ui.visuals().text_color(), false));
            });
        }
    }
    if !p.mujoco.is_empty() {
        head(ui, "In MuJoCo");
        tex::rich(ui, p.mujoco, 13.0, ui.visuals().text_color(), false);
    }
    head(ui, "In MATLAB / Simulink");
    tex::rich(ui, p.matlab, 14.0, ui.visuals().text_color(), false);
    if !p.julia.is_empty() {
        head(ui, "In Julia");
        tex::rich(ui, p.julia, 14.0, ui.visuals().text_color(), false);
    }
    let models = used_in(t);
    if !models.is_empty() {
        head(ui, "Try it");
        ui.label(RichText::new("Models that use this block (opening one replaces the current model; Ctrl+Z brings it back):").small().weak());
        for (k, sec, name) in models.iter().take(6) {
            ui.horizontal_wrapped(|ui| {
                if ui.link(*name).clicked() {
                    act = Some(HelpAct::OpenModel(*k));
                }
                ui.label(RichText::new(*sec).small().weak());
            });
        }
    }
    if !p.see.is_empty() {
        head(ui, "See also");
        ui.horizontal_wrapped(|ui| {
            for s in p.see {
                if ui.link(s.label()).clicked() {
                    go(*s);
                }
            }
        });
    }
    act
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALL: [BType; 52] = [
        B::World, B::Transform, B::Solid, B::Revolute, B::Prismatic, B::Spherical, B::Free, B::SpringDamper, B::Force, B::Sensor,
        B::Constant, B::Step, B::Sine, B::Ramp, B::SigGen, B::Gain, B::Sum, B::Pid, B::Integrator, B::TransferFcn, B::Saturation, B::Scope,
        B::Display, B::ToFile, B::ToWorkspace, B::StopSim,
        B::Relay, B::LeadLag, B::StateFeedback, B::Mpc, B::StateMpc, B::JuliaFcn,
        B::Resistor, B::Capacitor, B::Inductor, B::VoltageSource, B::CurrentSource, B::ElecRef, B::VoltageSensor,
        B::CurrentSensor, B::EmConverter,
        B::AnalogIn, B::DigitalIn, B::DigitalOut, B::Pwm, B::Encoder, B::MotorDriver, B::Imu,
        B::Subsystem, B::Inport, B::Outport, B::ConnPort,
    ];

    fn norm(s: &str) -> String {
        s.to_lowercase().trim_end_matches(|c: char| c.is_ascii_digit() || c == ' ').to_string()
    }

    /// Every block has exactly one page, every library block is in ALL.
    #[test]
    fn every_block_has_a_page() {
        for t in ALL {
            assert_eq!(PAGES.iter().filter(|p| p.t == t).count(), 1, "{t:?}");
            assert!(!page(t).what.is_empty() && !page(t).matlab.is_empty(), "{t:?}");
        }
        assert_eq!(PAGES.len(), ALL.len());
        for (_, ts) in scape::LIBRARY {
            for t in *ts {
                assert!(ALL.contains(t), "{t:?} missing from the test list");
            }
        }
    }

    /// Every port of a fully equipped block (and a Sum, Scope, State Feedback with several inputs)
    /// has a meaning.
    #[test]
    fn every_port_is_explained() {
        let mut kinds: Vec<BKind> = ALL.iter().map(|t| full_kind(*t)).collect();
        kinds.push(BKind::Sum { signs: "++-".into() });
        kinds.push(BKind::Scope { n: 3 });
        kinds.push(BKind::JuliaFcn { n_in: 3, n_out: 2 });
        for k in kinds {
            let p = page(k.btype());
            for pt in k.ports() {
                let m = port_meaning(p, &pt.name);
                assert!(m.as_deref().is_some_and(|m| !m.is_empty() && !m.contains('#')), "{:?} port {}", k.btype(), pt.name);
            }
        }
    }

    /// Every numeric field the panel shows (the mask fields) has a parameter row.
    #[test]
    fn every_parameter_is_explained() {
        let mut kinds: Vec<BKind> = ALL.iter().map(|t| full_kind(*t)).collect();
        for s in scape::Shape::ALL {
            kinds.push(BKind::Solid { shape: s, size: [0.1; 3], mass: 1.0, inertia: scape::Inertia::FromShape, color: [0.0; 3] });
        }
        if let BKind::Prismatic(mut j) = B::Prismatic.default_kind() {
            j.actuated = true;
            j.force_limit = Some(1.0);
            j.limited = true;
            kinds.push(BKind::Prismatic(j));
        }
        kinds.push(BKind::VoltageSource { input: false, value: 1.0 });
        kinds.push(BKind::CurrentSource { input: false, value: 1.0 });
        for k in kinds {
            let p = page(k.btype());
            for f in scape::mask_fields(&k) {
                let l = norm(&f.label);
                assert!(p.params.iter().any(|(n, _)| norm(n).contains(&l) || n.to_lowercase().contains(&l)),
                        "{:?}: no help for the field '{}'", k.btype(), f.label);
            }
        }
    }

    /// See-also links do not point back to the page itself, and the library of every block is known.
    #[test]
    fn links_and_libraries() {
        for p in PAGES {
            assert!(!p.see.contains(&p.t), "{:?}", p.t);
            let (g, l) = library_of(p.t);
            assert!(!g.is_empty() && !l.is_empty(), "{:?}", p.t);
        }
    }

    /// The MuJoCo blocks say which MJCF element they become (or that none); signal blocks do not.
    #[test]
    fn mujoco_section_only_for_physical_blocks() {
        for p in PAGES {
            let phys = p.t.is_physical() || p.t == B::Subsystem;
            assert_eq!(!p.mujoco.is_empty(), phys && p.t != B::ConnPort, "{:?}", p.t);
        }
    }

    /// The inline math of every text parses.
    #[test]
    fn inline_math_parses() {
        for p in PAGES {
            let texts = p.what.iter().chain(p.notes).chain(p.ports.iter().map(|x| &x.1)).chain(p.params.iter().map(|x| &x.1));
            for s in texts {
                if s.contains('$') {
                    assert!(tex::check_mixed(s).is_ok(), "{:?}: {s}", p.t);
                }
            }
        }
    }

    /// Every controller has a Getting started section, and its texts' math parses.
    #[test]
    fn controllers_have_getting_started() {
        for t in [B::Pid, B::LeadLag, B::StateFeedback, B::Mpc, B::StateMpc, B::Relay, B::JuliaFcn] {
            let s = start_of(t).expect("getting started");
            assert!(!s.wiring.is_empty() && s.steps.len() >= 3, "{t:?}");
        }
        assert_eq!(STARTS.len(), 7);
    }

    /// The equations parse in the app's TeX renderer.
    #[test]
    fn equations_parse() {
        for p in PAGES {
            for e in p.eq {
                assert!(tex::check(e).is_ok(), "{:?}: {e} {:?}", p.t, tex::check(e));
            }
        }
    }
}
