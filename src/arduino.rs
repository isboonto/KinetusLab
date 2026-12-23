//! Arduino Connected IO (as Simulink's Arduino support package in Connected IO mode): the model runs
//! on the PC, and the Arduino blocks read and write the board's pins over USB serial while it runs.
//!
//! The board runs the KinetusLab IO sketch (`arduino/KinetusLabIO/KinetusLabIO.ino`). Every message,
//! both ways, is one frame:
//!
//! ```text
//! 0xA5, command, payload length n, payload (n bytes), checksum (XOR of command, n and the payload)
//! ```
//!
//! | PC → board | payload | board → PC |
//! |---|---|---|
//! | `H` hello | — | `h`: protocol version, board kind |
//! | `C` configure | per channel: kind, pin, pin 2 | `c`: 0 = OK, else error code and channel |
//! | `R` read | — | `r`: per input channel, an i32 (little-endian); `e` when the motion sensor fails (outputs off) |
//! | `W` write | per output channel, an i16 (little-endian) | — |
//! | `X` stop | — | `x` (every output off) |
//!
//! The PC keeps the time: each sample it reads the inputs (`R`), runs the blocks and writes the outputs
//! (`W`). The sketch turns every output off when no frame has come for [`WATCHDOG_MS`] ms, so a crashed
//! or unplugged PC never leaves a motor running.

use std::io::{Read, Write};
use std::time::{Duration, Instant};

/// The protocol version this program speaks (the sketch reports its own in `h`).
/// 2: motors with two inputs and the motion sensor (2026-12-22).
pub const PROTOCOL: u8 = 2;
/// The serial speed of the sketch [baud].
pub const BAUD: u32 = 115_200;
/// The sketch turns every output off after this long without a frame [ms].
pub const WATCHDOG_MS: u32 = 250;
const START: u8 = 0xA5;
/// The longest payload either side sends (16 inputs × 4 bytes; the sketch's buffer).
const MAX_PAYLOAD: usize = 64;

/// The most channels (one per Arduino block) and encoders the sketch takes.
pub const MAX_CHANNELS: usize = 16;
pub const MAX_ENCODERS: usize = 2;

/// What an Arduino block does with its pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IoKind {
    /// analogRead: 0 … 1023 (10 bits of 0 … 5 V on an Uno)
    AnalogIn = 1,
    /// digitalRead: 0 or 1
    DigitalIn = 2,
    /// digitalWrite: LOW or HIGH
    DigitalOut = 3,
    /// analogWrite: duty 0 … 255
    Pwm = 4,
    /// a quadrature encoder on two pins: counts
    Encoder = 5,
    /// a motor on an H-bridge with two PWM inputs (DRV8833): −255 … 255 of the supply voltage
    Motor = 6,
    /// one value of a motion sensor (MPU6050) on SDA and SCL; the pin is the value's number ([`ImuSignal`])
    Imu = 7,
}

impl IoKind {
    pub fn is_input(self) -> bool {
        matches!(self, IoKind::AnalogIn | IoKind::DigitalIn | IoKind::Encoder | IoKind::Imu)
    }
}

/// One pin (or pin pair) the model uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IoChan {
    pub kind: IoKind,
    /// the pin: an analog channel (0 = A0) for Analog Input, else the digital pin; channel A of an encoder
    pub pin: u8,
    /// channel B of an encoder (0 otherwise)
    pub pin2: u8,
}

/// What an IMU block gives: one axis of the accelerometer or of the gyro.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ImuSignal {
    AccX = 0,
    AccY = 1,
    AccZ = 2,
    #[default]
    GyroX = 3,
    GyroY = 4,
    GyroZ = 5,
}

impl ImuSignal {
    pub const ALL: [ImuSignal; 6] = [ImuSignal::AccX, ImuSignal::AccY, ImuSignal::AccZ, ImuSignal::GyroX, ImuSignal::GyroY, ImuSignal::GyroZ];
    pub fn is_gyro(self) -> bool {
        self as u8 >= 3
    }
    pub fn label(self) -> &'static str {
        ["Acceleration x", "Acceleration y", "Acceleration z", "Angular rate x", "Angular rate y", "Angular rate z"][self as usize]
    }
    pub fn unit(self) -> &'static str {
        if self.is_gyro() { "rad/s" } else { "m/s²" }
    }
    /// The sensor's reading → SI units: ±2 g at 16384 per g, ±500 °/s at 65.5 per °/s (the sketch sets
    /// these ranges).
    pub fn scale(self) -> f64 {
        if self.is_gyro() { (1.0f64 / 65.5).to_radians() } else { 9.80665 / 16384.0 }
    }
}

/// A board's pins, as the Arduino blocks offer them.
#[derive(Debug, PartialEq, Eq)]
pub struct Pins {
    pub name: &'static str,
    /// analog inputs (0 = A0)
    pub analog: &'static [u8],
    /// digital pins (0 and 1 carry the USB serial)
    pub digital: &'static [u8],
    /// the pins with PWM (marked ~ on the board)
    pub pwm: &'static [u8],
    /// the pins with an external interrupt (an encoder's channel A must be one)
    pub interrupt: &'static [u8],
    /// SDA and SCL (the motion sensor's) as digital pins; none where they are analog pins (`i2c_analog`)
    pub i2c: &'static [u8],
    pub i2c_analog: &'static [u8],
}

/// The Arduino Uno's pins (also the Nano's and UNO R4's that the blocks use).
pub const UNO: Pins = Pins {
    name: "an Uno",
    analog: &[0, 1, 2, 3, 4, 5],
    digital: &[2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13],
    pwm: &[3, 5, 6, 9, 10, 11],
    interrupt: &[2, 3],
    i2c: &[],
    i2c_analog: &[4, 5],
};

/// The Arduino Mega 2560's pins (the MinSegMega and the MinSeg M2V5 kit).
pub const MEGA: Pins = Pins {
    name: "a Mega 2560",
    analog: &[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15],
    digital: &[2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32,
               33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53],
    pwm: &[2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 44, 45, 46],
    interrupt: &[2, 3, 18, 19, 20, 21],
    i2c: &[20, 21],
    i2c_analog: &[],
};

/// The FQBN of the Mega 2560.
pub const MEGA_FQBN: &str = "arduino:avr:mega";

/// The pins of the board chosen in Model settings (an FQBN; Automatic: the Uno's, which every board has).
pub fn pins(fqbn: &str) -> &'static Pins {
    if fqbn.starts_with(MEGA_FQBN) { &MEGA } else { &UNO }
}

/// "3, 5, 6, 9": pins in words.
pub fn pin_list(p: &[u8]) -> String {
    p.iter().map(u8::to_string).collect::<Vec<_>>().join(", ")
}

/// The KinetusLab IO sketch (upload it to the board once).
pub const SKETCH: &str = include_str!("../arduino/KinetusLabIO/KinetusLabIO.ino");

/// Save the sketch as `dir/KinetusLabIO/KinetusLabIO.ino` (the Arduino IDE wants a sketch in a folder of
/// its own name). Returns the file.
pub fn save_sketch(dir: &std::path::Path) -> std::io::Result<std::path::PathBuf> {
    let folder = dir.join("KinetusLabIO");
    std::fs::create_dir_all(&folder)?;
    let f = folder.join("KinetusLabIO.ino");
    std::fs::write(&f, SKETCH)?;
    Ok(f)
}

/// A frame: command and payload.
pub fn frame(cmd: u8, payload: &[u8]) -> Vec<u8> {
    let mut v = Vec::with_capacity(payload.len() + 4);
    v.push(START);
    v.push(cmd);
    v.push(payload.len() as u8);
    v.extend_from_slice(payload);
    let mut x = cmd ^ payload.len() as u8;
    for b in payload {
        x ^= b;
    }
    v.push(x);
    v
}

/// Reads frames out of a byte stream (bytes before a start byte, and frames with a bad checksum, are
/// skipped).
#[derive(Default)]
pub struct Deframer {
    buf: Vec<u8>,
}

impl Deframer {
    pub fn push(&mut self, bytes: &[u8]) {
        self.buf.extend_from_slice(bytes);
    }
    /// The next whole frame: (command, payload).
    pub fn next(&mut self) -> Option<(u8, Vec<u8>)> {
        loop {
            let s = self.buf.iter().position(|b| *b == START)?;
            self.buf.drain(..s);
            if self.buf.len() < 3 {
                return None;
            }
            let (cmd, n) = (self.buf[1], self.buf[2] as usize);
            // no frame is longer than MAX_PAYLOAD: this start byte was data
            if n > MAX_PAYLOAD {
                self.buf.drain(..1);
                continue;
            }
            if self.buf.len() < n + 4 {
                return None;
            }
            let payload = self.buf[3..3 + n].to_vec();
            let mut x = cmd ^ n as u8;
            for b in &payload {
                x ^= b;
            }
            if x == self.buf[3 + n] {
                self.buf.drain(..n + 4);
                return Some((cmd, payload));
            }
            // not a frame after all: look for the next start byte
            self.buf.drain(..1);
        }
    }
}

/// A board the run talks to: the real one ([`SerialBoard`]) or a stand-in ([`FakeBoard`], tests).
pub trait Board: Send {
    /// Set the pins up for these channels (inputs and outputs, in the order the run uses).
    fn configure(&mut self, chans: &[IoChan]) -> Result<(), String>;
    /// Read every input channel, in the configured order.
    fn read(&mut self) -> Result<Vec<i32>, String>;
    /// Write every output channel, in the configured order.
    fn write(&mut self, values: &[i16]) -> Result<(), String>;
    /// Between two samples far apart: tell the board that the PC is still there, so that its watchdog
    /// ([`WATCHDOG_MS`]) leaves the outputs as they are.
    fn keep_alive(&mut self) -> Result<(), String> {
        Ok(())
    }
    /// Turn every output off (also on drop).
    fn stop(&mut self);
    /// A short description for the status line ("Arduino on COM3").
    fn describe(&self) -> String;
}

/// The value an output block sends: PWM duty 0 … 255 (rounded), Digital Output HIGH when u ≥ 0.5, a
/// motor −255 … 255 (the part of the supply voltage, with its sign).
pub fn output_value(kind: IoKind, u: f64) -> i16 {
    match kind {
        IoKind::Pwm => if u.is_finite() { u.round().clamp(0.0, 255.0) as i16 } else { 0 },
        IoKind::DigitalOut => i16::from(u >= 0.5),
        IoKind::Motor => if u.is_finite() { u.round().clamp(-255.0, 255.0) as i16 } else { 0 },
        _ => 0,
    }
}

// =====================================================================================
// the real board over a serial port
// =====================================================================================

/// The serial ports of this computer: (name to open, device), e.g. ("COM3", "USBSER000").
pub fn list_ports() -> Vec<(String, String)> {
    sys::list_ports()
}

/// What a port's device is, in words ("" when not known): Arduinos show as USB serial.
pub fn port_kind(dev: &str) -> &'static str {
    let d = dev.to_ascii_lowercase();
    if d.starts_with("bthmodem") { "Bluetooth" }
    else if d.starts_with("usbser") { "USB serial: an Arduino Uno, Mega or Leonardo" }
    else if d.starts_with("ch341") { "CH340 USB serial: an Arduino clone" }
    else if d.starts_with("silabser") { "CP210x USB serial" }
    else if d.starts_with("vcp") || d.contains("ftdi") { "FTDI USB serial" }
    else { "" }
}

/// An Arduino running the KinetusLab IO sketch, on a serial port.
pub struct SerialBoard {
    port: Box<dyn Link>,
    name: String,
    de: Deframer,
    n_in: usize,
    configured: bool,
    /// what the sketch says it runs on (its `boardKind`)
    kind: u8,
    /// the last outputs written, sent again by `keep_alive`
    held: Vec<u8>,
    /// the last sample was asked for twice: a second reply may still come
    asked_twice: bool,
}

/// The serial port, or the tests' stand-in for one.
trait Link: Read + Write + Send {}
impl<T: Read + Write + Send> Link for T {}

/// When to say hello for the n-th time [ms after the port opened]. Once at once, for a board that does not
/// restart when its port opens (UNO R4). Then not before 1.5 s: a Mega 2560's bootloader runs for the first
/// second, and a hello that reaches it there keeps it from ever starting the sketch (measured on a
/// MinSegMega V4: a hello at 0.5 s blocks it, at 0 or from 1 s on it does not).
fn hello_at(n: u64) -> u64 {
    if n == 0 { 0 } else { 1500 + 500 * (n - 1) }
}

/// Why a port could not be used, for [`check_board`].
enum OpenError {
    /// the port cannot be opened
    Port(std::io::Error),
    /// it opened, then reading or writing failed
    Io(String),
    /// nothing answered: another sketch, or none
    Silent,
    /// the sketch speaks this other protocol version
    Version(u8),
}

impl SerialBoard {
    /// Open `port` ("COM3"; empty: the first port where a board answers) and say hello. Opening the
    /// port resets an Uno or a Mega, whose bootloader runs first: see [`hello_at`].
    pub fn open(port: &str) -> Result<SerialBoard, String> {
        if port.trim().is_empty() {
            // a Bluetooth port tries to reach its device when opened (seconds each): not an Arduino on a cable
            let all = list_ports();
            let ports: Vec<_> = all.iter().filter(|(_, d)| port_kind(d) != "Bluetooth").collect();
            if ports.is_empty() {
                let bt = if all.is_empty() { String::new() } else {
                    format!(" (only Bluetooth ports: {})", all.iter().map(|p| p.0.as_str()).collect::<Vec<_>>().join(", "))
                };
                return Err(format!("no USB serial port found{bt}: plug the Arduino in with its USB cable (and install its \
                                    driver if Windows asks)"));
            }
            let mut tried = vec![];
            for (p, _) in &ports {
                match SerialBoard::open(p) {
                    Ok(b) => return Ok(b),
                    Err(e) => tried.push(format!("{p}: {e}")),
                }
            }
            return Err(format!("no board answered on {}. Put the KinetusLab IO sketch on the Arduino (Model settings ▸ ⬆ Upload the \
                                sketch to the board) and close the Arduino IDE's Serial Monitor, then try again", tried.join("; ")));
        }
        SerialBoard::open_port(port).map_err(|e| match e {
            OpenError::Port(e) => format!("cannot open {port}: {e}"),
            OpenError::Io(e) => e,
            OpenError::Version(v) => format!("the sketch on {port} speaks protocol {v}, this program {PROTOCOL}: put this version's \
                sketch on the board (Model settings ▸ ⬆ Upload the sketch to the board)"),
            OpenError::Silent => format!("{port} opened but no KinetusLab IO sketch answered within 4 s: put it on the board \
                (Model settings ▸ ⬆ Upload the sketch to the board), and close the Arduino IDE's Serial Monitor"),
        })
    }

    /// Open one port and wait for the sketch's hello.
    fn open_port(port: &str) -> Result<SerialBoard, OpenError> {
        let p = sys::Port::open(port, BAUD).map_err(OpenError::Port)?;
        let mut b = SerialBoard::on(Box::new(p), port);
        let t0 = Instant::now();
        let mut said = 0;
        loop {
            if t0.elapsed() >= Duration::from_millis(hello_at(said)) {
                b.send(b'H', &[]).map_err(OpenError::Io)?;
                said += 1;
            }
            if let Some((cmd, pl)) = b.recv(Duration::from_millis(60)).map_err(OpenError::Io)? {
                if cmd == b'h' && pl.len() >= 2 {
                    if pl[0] != PROTOCOL {
                        return Err(OpenError::Version(pl[0]));
                    }
                    b.kind = pl[1];
                    return Ok(b);
                }
            }
            if t0.elapsed() > Duration::from_millis(4000) {
                return Err(OpenError::Silent);
            }
        }
    }

    fn on(port: Box<dyn Link>, name: &str) -> SerialBoard {
        SerialBoard { port, name: name.to_string(), de: Deframer::default(), n_in: 0, configured: false, kind: 0, held: vec![], asked_twice: false }
    }

    fn send(&mut self, cmd: u8, payload: &[u8]) -> Result<(), String> {
        self.port.write_all(&frame(cmd, payload)).map_err(|e| format!("writing to {}: {e}", self.name))
    }

    /// The next frame, waiting at most `wait`.
    fn recv(&mut self, wait: Duration) -> Result<Option<(u8, Vec<u8>)>, String> {
        let t0 = Instant::now();
        let mut buf = [0u8; 256];
        loop {
            if let Some(f) = self.de.next() {
                return Ok(Some(f));
            }
            if t0.elapsed() >= wait {
                return Ok(None);
            }
            match self.port.read(&mut buf) {
                Ok(n) => self.de.push(&buf[..n]),
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut || e.kind() == std::io::ErrorKind::WouldBlock => {}
                Err(e) => return Err(format!("reading from {}: {e} (was the cable unplugged?)", self.name)),
            }
        }
    }

    /// The reply `want` to the last command (other frames are skipped); None: not within `wait`.
    fn reply(&mut self, want: u8, wait: Duration) -> Result<Option<Vec<u8>>, String> {
        let t0 = Instant::now();
        while t0.elapsed() < wait {
            if let Some((cmd, pl)) = self.recv(wait.saturating_sub(t0.elapsed()))? {
                if cmd == want {
                    return Ok(Some(pl));
                }
                if cmd == b'e' {
                    return Err("the motion sensor (IMU) stopped answering, so the board switched its outputs off: check that it is \
                                firmly plugged in".into());
                }
            }
        }
        Ok(None)
    }

    fn expect(&mut self, want: u8, wait: Duration) -> Result<Vec<u8>, String> {
        self.reply(want, wait)?.ok_or_else(|| format!("the Arduino on {} did not answer within {} ms (was the cable unplugged?)", self.name, wait.as_millis()))
    }
}

impl Board for SerialBoard {
    fn configure(&mut self, chans: &[IoChan]) -> Result<(), String> {
        let mut pl = vec![];
        for c in chans {
            pl.extend_from_slice(&[c.kind as u8, c.pin, c.pin2]);
        }
        self.send(b'C', &pl)?;
        let r = self.expect(b'c', Duration::from_millis(500))?;
        match r.as_slice() {
            [0, ..] => {}
            [code, k, ..] => {
                let what = match code { 1 => "this pin cannot do that", 2 => "too many encoders (at most 2)", 3 => "too many channels",
                    4 => "no MPU6050 motion sensor answers on SDA and SCL: check that it is plugged in, the right way round", _ => "rejected" };
                return Err(format!("the Arduino refused channel {} ({what})", *k as usize + 1));
            }
            _ => return Err("the Arduino refused the pin set-up".into()),
        }
        self.n_in = chans.iter().filter(|c| c.kind.is_input()).count();
        self.configured = true;
        Ok(())
    }
    fn read(&mut self) -> Result<Vec<i32>, String> {
        // (asked also without inputs, for an empty reply: a board that restarted, and so forgot its pins,
        // does not give it)
        if std::mem::take(&mut self.asked_twice) {
            while self.recv(Duration::from_millis(2))?.is_some() {}
        }
        self.send(b'R', &[])?;
        let mut got = self.reply(b'r', Duration::from_millis(100))?;
        if got.is_none() {
            // a byte got lost on the way: ask once more, within the watchdog's time. Zeros first: they end a
            // frame the sketch still waits for the rest of
            self.asked_twice = true;
            self.port.write_all(&[0; MAX_PAYLOAD + 4]).map_err(|e| format!("writing to {}: {e}", self.name))?;
            self.send(b'R', &[])?;
            got = self.reply(b'r', Duration::from_millis(200))?;
        }
        let Some(pl) = got else {
            // is the sketch there, but without its pins?
            self.send(b'H', &[])?;
            return Err(if self.reply(b'h', Duration::from_millis(300))?.is_some() {
                format!("the Arduino on {} restarted during the run (its reset button, or its supply voltage dropped when a motor \
                         started: give the motor a supply of its own)", self.name)
            } else {
                format!("the Arduino on {} stopped answering: was the cable unplugged, or did the board restart (its reset button, or \
                         a supply voltage that drops when a motor starts)?", self.name)
            });
        };
        if pl.len() != 4 * self.n_in {
            return Err(format!("the Arduino sent {} bytes of inputs, expected {}", pl.len(), 4 * self.n_in));
        }
        Ok(pl.chunks(4).map(|c| i32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect())
    }
    fn write(&mut self, values: &[i16]) -> Result<(), String> {
        if values.is_empty() {
            return Ok(());
        }
        let pl: Vec<u8> = values.iter().flat_map(|v| v.to_le_bytes()).collect();
        self.send(b'W', &pl)?;
        self.held = pl;
        Ok(())
    }
    fn keep_alive(&mut self) -> Result<(), String> {
        // the same outputs again: it has no reply, so it cannot be mistaken for the next sample's
        if self.held.is_empty() { Ok(()) } else { self.port.write_all(&frame(b'W', &self.held)).map_err(|e| format!("writing to {}: {e}", self.name)) }
    }
    fn stop(&mut self) {
        if self.configured {
            let _ = self.send(b'X', &[]);
            let _ = self.expect(b'x', Duration::from_millis(200));
            self.configured = false;
            self.held.clear();
        }
    }
    fn describe(&self) -> String {
        format!("Arduino on {}", self.name)
    }
}

impl Drop for SerialBoard {
    fn drop(&mut self) {
        self.stop();
    }
}

// =====================================================================================
// is the board there, and ready?
// =====================================================================================

/// What [`check_board`] found.
#[derive(Clone, Debug, PartialEq)]
pub enum BoardState {
    /// no USB serial port at all
    NoBoard,
    /// the port chosen in the model is not there
    PortMissing { port: String },
    /// another program (or a run) has the port open
    InUse { port: String },
    /// the port is there, but it cannot be used
    Trouble { port: String, error: String },
    /// a board that does not run the KinetusLab IO sketch; `can_upload`: the Arduino IDE's tools are here
    NoSketch { port: String, can_upload: bool },
    /// the sketch of another KinetusLab version
    OtherSketch { port: String, can_upload: bool },
    /// the sketch answers
    Ready { port: String, board: String },
}

/// A board's state in words: connected? ready to run? what to do next?
#[derive(Clone, Debug, PartialEq)]
pub struct BoardReport {
    pub connected: (bool, String),
    pub ready: (bool, String),
    pub next: String,
}

impl BoardState {
    pub fn report(&self) -> BoardReport {
        let r = |c: bool, ct: String, rd: bool, rt: &str, next: String| BoardReport { connected: (c, ct), ready: (rd, rt.to_string()), next };
        let upload = |can: bool| if can {
            "Press ⚡ Build & run: it uploads the sketch (about 20 s, once per board), then runs the model.".to_string()
        } else {
            "Install Arduino IDE 2 from arduino.cc (its tools upload the sketch), then press ⚡ Build & run.".to_string()
        };
        match self {
            BoardState::NoBoard => r(false, "No board found".into(), false, "No",
                "Plug the board in with a USB data cable. If it is plugged in, try another cable (some only charge) or install \
                 the board's driver.".into()),
            BoardState::PortMissing { port } => r(false, format!("No, {port} is not there"), false, "No",
                format!("Plug the board in, or set Port to Automatic (this model is set to {port}).")),
            BoardState::InUse { port } => r(true, format!("Something is on {port}"), false, "No, another program is using the port",
                "Close the Arduino IDE's Serial Monitor and any other program using the board, then press ⟳.".into()),
            BoardState::Trouble { port, error } => r(false, format!("{port} does not work: {error}"), false, "No",
                "Unplug the board, plug it in again and press ⟳.".into()),
            BoardState::NoSketch { port, can_upload } => r(true, format!("Yes, on {port}"), false,
                "Not yet, the KinetusLab IO sketch does not answer", upload(*can_upload)),
            BoardState::OtherSketch { port, can_upload } => r(true, format!("Yes, on {port}"), false,
                "Not yet, its sketch is from another KinetusLab version", upload(*can_upload)),
            BoardState::Ready { port, board } => r(true, format!("Yes, {board} on {port}"), true, "Yes, the sketch answers",
                "Press ▶ Run.".into()),
        }
    }

    /// What the toolbar's ⚡ Build & run does next with the board in this state.
    pub fn go(&self) -> Go {
        match self {
            BoardState::Ready { .. } => Go::Run,
            BoardState::NoSketch { can_upload: true, .. } | BoardState::OtherSketch { can_upload: true, .. } => Go::Upload,
            _ => Go::Tell,
        }
    }

    /// How much it tells when several ports were tried: the highest is shown.
    fn rank(&self) -> u8 {
        match self {
            BoardState::NoBoard => 0,
            BoardState::PortMissing { .. } => 1,
            BoardState::Trouble { .. } => 2,
            BoardState::InUse { .. } => 3,
            BoardState::NoSketch { .. } => 4,
            BoardState::OtherSketch { .. } => 5,
            BoardState::Ready { .. } => 6,
        }
    }
}

/// The next step of ⚡ Build & run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Go {
    /// the board is ready: run the model
    Run,
    /// build and upload the sketch first
    Upload,
    /// it cannot go on: say what the user has to do
    Tell,
}

/// The board the sketch reports (its `boardKind`).
fn kind_name(kind: u8) -> &'static str {
    match kind { 1 => "Arduino Uno", 2 => "Arduino Mega 2560", 3 => "Arduino UNO R4", _ => "Arduino" }
}

/// Is there a board on `port` (empty: any USB serial port), and does the KinetusLab IO sketch answer?
/// Takes up to 4 s for each port that stays silent, and may restart the board's sketch, as every
/// opening of the port does: call it on a thread that holds [`lock_board`], never during a run.
/// The hook MUJOCO_LAB_BOARD_STATE (none, missing, busy, trouble, nosketch, noide, old, ready) and
/// MUJOCO_LAB_FAKE_ARDUINO answer without touching a port.
pub fn check_board(port: &str) -> BoardState {
    let hook = std::env::var("MUJOCO_LAB_BOARD_STATE").ok()
        .or_else(|| std::env::var_os("MUJOCO_LAB_FAKE_ARDUINO").map(|_| "ready".into()));
    if let Some(h) = hook {
        let port = "COM5".to_string();
        return match h.as_str() {
            "missing" => BoardState::PortMissing { port },
            "busy" => BoardState::InUse { port },
            "trouble" => BoardState::Trouble { port, error: "a device attached to the system is not functioning".into() },
            "nosketch" => BoardState::NoSketch { port, can_upload: true },
            "noide" => BoardState::NoSketch { port, can_upload: false },
            "old" => BoardState::OtherSketch { port, can_upload: true },
            "ready" => BoardState::Ready { port, board: kind_name(3).into() },
            _ => BoardState::NoBoard,
        };
    }
    let port = port.trim();
    if !port.is_empty() {
        return check_port(port);
    }
    let mut best = BoardState::NoBoard;
    for (p, _) in list_ports().iter().filter(|(_, d)| port_kind(d) != "Bluetooth") {
        let s = check_port(p);
        if s.rank() > best.rank() {
            best = s;
        }
        if matches!(best, BoardState::Ready { .. }) {
            break;
        }
    }
    best
}

fn check_port(port: &str) -> BoardState {
    let name = port.to_string();
    match SerialBoard::open_port(port) {
        Ok(b) => BoardState::Ready { port: name, board: kind_name(b.kind).into() },
        Err(e) => open_error_state(name, e, || find_cli().is_some()),
    }
}

fn open_error_state(port: String, e: OpenError, cli: impl Fn() -> bool) -> BoardState {
    use std::io::ErrorKind;
    match e {
        OpenError::Port(e) if e.kind() == ErrorKind::NotFound => BoardState::PortMissing { port },
        OpenError::Port(e) if e.kind() == ErrorKind::PermissionDenied => BoardState::InUse { port },
        OpenError::Port(e) => BoardState::Trouble { port, error: e.to_string() },
        OpenError::Io(error) => BoardState::Trouble { port, error },
        OpenError::Silent => BoardState::NoSketch { port, can_upload: cli() },
        OpenError::Version(_) => BoardState::OtherSketch { port, can_upload: cli() },
    }
}

// =====================================================================================
// a stand-in board (tests, and the MUJOCO_LAB_FAKE_ARDUINO hook)
// =====================================================================================

/// A pretend board with a small DC motor on it: PWM drives the motor (first order, time constant
/// 0.1 s, 30 rad/s at full duty), the encoder counts 100 per revolution (×4), an analog input reads
/// a potentiometer on the shaft (0 … 1023 over one turn), a digital input follows the first digital
/// output. A motor block drives the same motor both ways. The motion sensor lies flat (1 g on z) and its
/// gyro turns with the motor's shaft. Its time advances by `dt` per read, so tests do not depend on the PC's clock.
pub struct FakeBoard {
    chans: Vec<IoChan>,
    pub dt: f64,
    w: f64,
    angle: f64,
    duty: f64,
    dout: i16,
    /// the speed at full duty [rad/s] and the encoder's counts per turn
    pub wmax: f64,
    pub counts: f64,
    /// every write, in order (tests)
    pub writes: Vec<Vec<i16>>,
    pub stopped: bool,
}

impl FakeBoard {
    pub fn new(dt: f64) -> FakeBoard {
        FakeBoard { chans: vec![], dt, w: 0.0, angle: 0.0, duty: 0.0, dout: 0, wmax: 30.0, counts: 400.0, writes: vec![], stopped: false }
    }
    /// The motor's speed [rad/s] and angle [rad].
    pub fn motor(&self) -> (f64, f64) {
        (self.w, self.angle)
    }
}

impl Board for FakeBoard {
    fn configure(&mut self, chans: &[IoChan]) -> Result<(), String> {
        for (k, c) in chans.iter().enumerate() {
            let ok = match c.kind {
                // a Mega: it has every pin of an Uno
                IoKind::AnalogIn => MEGA.analog.contains(&c.pin),
                IoKind::DigitalIn | IoKind::DigitalOut => MEGA.digital.contains(&c.pin),
                IoKind::Pwm => MEGA.pwm.contains(&c.pin),
                IoKind::Encoder => MEGA.interrupt.contains(&c.pin) && MEGA.digital.contains(&c.pin2) && c.pin != c.pin2,
                IoKind::Motor => MEGA.pwm.contains(&c.pin) && MEGA.pwm.contains(&c.pin2) && c.pin != c.pin2,
                IoKind::Imu => c.pin < 6,
            };
            if !ok {
                return Err(format!("the Arduino refused channel {} (this pin cannot do that)", k + 1));
            }
        }
        self.chans = chans.to_vec();
        Ok(())
    }
    fn read(&mut self) -> Result<Vec<i32>, String> {
        // the motor over one sample, with the duty held
        let (tau, wmax) = (0.1, self.wmax);
        let target = wmax * self.duty / 255.0;
        let a = (-self.dt / tau).exp();
        let w1 = target + (self.w - target) * a;
        self.angle += target * self.dt + (self.w - target) * tau * (1.0 - a);
        self.w = w1;
        let rev = self.angle / (2.0 * std::f64::consts::PI);
        Ok(self.chans.iter().filter(|c| c.kind.is_input()).map(|c| match c.kind {
            IoKind::AnalogIn => ((rev.rem_euclid(1.0)) * 1023.0).round() as i32,
            IoKind::DigitalIn => i32::from(self.dout != 0),
            IoKind::Encoder => (rev * self.counts).round() as i32,
            IoKind::Imu => match c.pin {
                2 => 16384,
                p if p == ImuSignal::GyroY as u8 => (self.w / ImuSignal::GyroY.scale()).round().clamp(-32768.0, 32767.0) as i32,
                _ => 0,
            },
            _ => 0,
        }).collect())
    }
    fn write(&mut self, values: &[i16]) -> Result<(), String> {
        let outs: Vec<&IoChan> = self.chans.iter().filter(|c| !c.kind.is_input()).collect();
        for (c, v) in outs.iter().zip(values) {
            match c.kind {
                IoKind::Pwm | IoKind::Motor => self.duty = f64::from(*v),
                IoKind::DigitalOut => self.dout = *v,
                _ => {}
            }
        }
        self.writes.push(values.to_vec());
        Ok(())
    }
    fn stop(&mut self) {
        self.duty = 0.0;
        self.dout = 0;
        self.stopped = true;
    }
    fn describe(&self) -> String {
        "a pretend Arduino (no board)".into()
    }
}

// =====================================================================================
// uploading the sketch with the Arduino IDE's arduino-cli
// =====================================================================================

/// Held by whoever has the board's port open (a run, an upload): a run started while the last one is
/// still letting go of the port (▶ Run pressed again) waits for it instead of finding the port busy.
pub static BOARD_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// Take [`BOARD_LOCK`] (a run that panicked leaves it usable).
pub fn lock_board() -> std::sync::MutexGuard<'static, ()> {
    BOARD_LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

/// The boards the upload offers: (name, FQBN). An empty FQBN (Automatic) takes the board arduino-cli
/// recognises on the port.
pub const BOARDS: &[(&str, &str)] = &[
    ("Automatic", ""),
    ("Arduino Uno", "arduino:avr:uno"),
    ("Arduino UNO R4 WiFi", "arduino:renesas_uno:unor4wifi"),
    ("Arduino UNO R4 Minima", "arduino:renesas_uno:minima"),
    ("Arduino Mega 2560", "arduino:avr:mega"),
    ("Arduino Nano", "arduino:avr:nano"),
    ("Arduino Nano (old bootloader)", "arduino:avr:nano:cpu=atmega328old"),
];

/// The board's name for an FQBN ("Automatic" for "").
pub fn board_name(fqbn: &str) -> String {
    BOARDS.iter().find(|b| b.1 == fqbn).map(|b| b.0.to_string()).unwrap_or_else(|| fqbn.to_string())
}

/// arduino-cli: MUJOCO_LAB_ARDUINO_CLI, the one inside the Arduino IDE 2 (installed for all users or for
/// this user), or one on PATH.
pub fn find_cli() -> Option<std::path::PathBuf> {
    use std::path::PathBuf;
    if let Some(p) = std::env::var_os("MUJOCO_LAB_ARDUINO_CLI") {
        return Some(PathBuf::from(p)).filter(|p| p.is_file());
    }
    let inside = ["Arduino IDE", "resources", "app", "lib", "backend", "resources",
                  if cfg!(windows) { "arduino-cli.exe" } else { "arduino-cli" }];
    let mut bases: Vec<PathBuf> = vec![];
    for v in ["ProgramFiles", "ProgramW6432", "ProgramFiles(x86)"] {
        if let Some(b) = std::env::var_os(v) {
            bases.push(b.into());
        }
    }
    if let Some(b) = std::env::var_os("LOCALAPPDATA") {
        bases.push(PathBuf::from(b).join("Programs"));
    }
    for b in bases {
        let p = inside.iter().fold(b, |p, s| p.join(s));
        if p.is_file() {
            return Some(p);
        }
    }
    let exe = if cfg!(windows) { "arduino-cli.exe" } else { "arduino-cli" };
    std::env::var_os("PATH").and_then(|path| std::env::split_paths(&path).map(|d| d.join(exe)).find(|p| p.is_file()))
}

/// A board arduino-cli sees: port, name and FQBN (empty when it does not know the board, e.g. a clone).
#[derive(Clone, Debug, PartialEq)]
pub struct Detected {
    pub port: String,
    pub name: String,
    pub fqbn: String,
}

/// The boards in `arduino-cli board list --format json` (serial ports with a board on them; ports it
/// cannot name are kept with an empty name, Bluetooth ports are left out).
pub fn parse_board_list(json: &str) -> Vec<Detected> {
    let Ok(v) = serde_json::from_str::<serde_json::Value>(json) else { return vec![] };
    let ports = v.get("detected_ports").and_then(|p| p.as_array()).cloned().unwrap_or_default();
    ports.iter().filter_map(|d| {
        let port = d.pointer("/port/address")?.as_str()?.to_string();
        if d.pointer("/port/protocol").and_then(|p| p.as_str()) != Some("serial") {
            return None;
        }
        let m = d.get("matching_boards").and_then(|m| m.as_array()).and_then(|m| m.first());
        let name = m.and_then(|m| m.get("name")).and_then(|n| n.as_str()).unwrap_or("").to_string();
        let fqbn = m.and_then(|m| m.get("fqbn")).and_then(|n| n.as_str()).unwrap_or("").to_string();
        Some(Detected { port, name, fqbn })
    }).collect()
}

fn cli_command(cli: &std::path::Path) -> std::process::Command {
    #[allow(unused_mut)]
    let mut c = std::process::Command::new(cli);
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        c.creation_flags(0x0800_0000); // no console window
    }
    c
}

/// Compile the KinetusLab IO sketch and upload it to the board on `port` with arduino-cli (both may be
/// empty: Automatic). Then check that the sketch answers. Returns the message for the status line.
pub fn upload_sketch(port: &str, fqbn: &str, work: &std::path::Path) -> Result<String, String> {
    // a pretend board (tests, screenshots): nothing is built and no port is touched
    if std::env::var_os("MUJOCO_LAB_BOARD_STATE").is_some() || std::env::var_os("MUJOCO_LAB_FAKE_ARDUINO").is_some() {
        std::thread::sleep(Duration::from_millis(500));
        return Ok("Uploaded the KinetusLab IO sketch to a pretend board".into());
    }
    let cli = find_cli().ok_or("the Arduino IDE was not found: install Arduino IDE 2 from arduino.cc (it brings the tool that \
        uploads), or ⬇ Save the Arduino sketch and upload it with your own tools")?;
    // the port and the board: as chosen, else the board arduino-cli recognises
    let (mut port, mut fqbn) = (port.trim().to_string(), fqbn.trim().to_string());
    if port.is_empty() || fqbn.is_empty() {
        let out = cli_command(&cli).args(["board", "list", "--format", "json"]).output()
            .map_err(|e| format!("could not run arduino-cli: {e}"))?;
        let found = parse_board_list(&String::from_utf8_lossy(&out.stdout));
        let named: Vec<&Detected> = found.iter().filter(|d| !d.fqbn.is_empty() && (port.is_empty() || d.port == port)).collect();
        if port.is_empty() {
            match named.as_slice() {
                [d] => port = d.port.clone(),
                [] => return Err("no Arduino board was recognised on a USB port: plug it in, or choose its port (and, for a \
                                  clone, its board) in Model settings".into()),
                more => return Err(format!("several boards are plugged in ({}): choose the port in Model settings",
                                           more.iter().map(|d| format!("{} on {}", d.name, d.port)).collect::<Vec<_>>().join(", "))),
            }
        }
        if fqbn.is_empty() {
            fqbn = named.iter().find(|d| d.port == port).map(|d| d.fqbn.clone()).ok_or_else(|| format!(
                "the board on {port} was not recognised (a clone with a CH340 chip?): choose the board in Model settings"))?;
        }
    }
    let file = save_sketch(work).map_err(|e| format!("could not write the sketch in {}: {e}", work.display()))?;
    let dir = file.parent().unwrap().to_path_buf();
    let out = cli_command(&cli).args(["compile", "--upload", "--fqbn", &fqbn, "--port", &port])
        .arg(&dir).output().map_err(|e| format!("could not run arduino-cli: {e}"))?;
    if !out.status.success() {
        let text = format!("{}\n{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
        return Err(upload_error(&text, &port, &fqbn));
    }
    // the sketch answers?
    match SerialBoard::open(&port) {
        Ok(_) => Ok(format!("Uploaded the KinetusLab IO sketch to the {} on {port}: it answers. ▶ Run talks to it now",
                            board_name(&fqbn))),
        Err(e) => Err(format!("the sketch was uploaded to {port} but did not answer: {e}")),
    }
}

/// arduino-cli's failure, in a sentence that says what to do.
pub fn upload_error(text: &str, port: &str, fqbn: &str) -> String {
    let t = text.to_lowercase();
    let any = |w: &[&str]| w.iter().any(|w| t.contains(w));
    // the line that says the most: the tools end with "exit status 1", which says nothing
    let lines: Vec<&str> = text.lines().map(str::trim).filter(|l| !l.is_empty()).collect();
    let telling = |l: &&&str| !l.to_lowercase().contains("exit status");
    let why = lines.iter().filter(telling).find(|l| { let l = l.to_lowercase(); l.contains("error") || l.contains("fail") || l.contains("can't") || l.contains("cannot") })
        .or_else(|| lines.iter().rev().find(telling)).or(lines.last()).copied().unwrap_or("the upload tool gave no reason");
    if any(&["fatal error:", "compilation error", "error: expected", "was not declared in this scope"]) {
        let first = lines.iter().find(|l| l.contains("error:")).copied().unwrap_or(why);
        format!("the sketch did not compile for the {}: {first}. Update the board's package in the Arduino IDE (Boards Manager)", board_name(fqbn))
    } else if any(&["platform not installed", "unknown fqbn", "board not found", "invalid fqbn"]) || t.contains("not found") && t.contains("platform") {
        format!("the Arduino IDE has no support for the {} yet: open the Arduino IDE once, Tools ▸ Board ▸ Boards Manager, and \
                 install the boards' package (\"Arduino AVR Boards\", or \"Arduino UNO R4 Boards\" for an R4)", board_name(fqbn))
    } else if any(&["access is denied", "port busy", "resource busy", "permission denied", "port is busy"]) {
        format!("{port} is in use: close the Arduino IDE's Serial Monitor (and any other program using the board), then try again")
    } else if any(&["device signature", "wrong microcontroller"]) && any(&["expected", "wrong", "double check", "does not match"]) {
        format!("the board on {port} is not a {}: choose its type in Model settings, then upload again", board_name(fqbn))
    } else if any(&["not in sync", "programmer is not responding", "timeout", "unable to sync", "no device found"]) {
        format!("the board on {port} did not answer the upload: check the board type ({}; a Nano may need \"old bootloader\") \
                 and the cable; on an UNO R4, press reset twice quickly and try again", board_name(fqbn))
    } else if any(&["cannot find the file specified", "cannot find the device", "serial port not found", "port not found", "no such port",
                    "could not find the port", "no upload port", "no such file or directory"]) {
        format!("{port} was not found: plug the board in and choose its port again (⟳)")
    } else {
        format!("the upload to {port} failed: {why}")
    }
}

// =====================================================================================
// the serial port itself
// =====================================================================================

#[cfg(windows)]
mod sys {
    use std::ffi::c_void;
    use std::fs::File;
    use std::io::{Read, Write};
    use std::os::windows::io::AsRawHandle;

    #[repr(C)]
    #[derive(Default)]
    struct Dcb {
        len: u32,
        baud: u32,
        flags: u32,
        reserved: u16,
        xon_lim: u16,
        xoff_lim: u16,
        byte_size: u8,
        parity: u8,
        stop_bits: u8,
        xon: i8,
        xoff: i8,
        error: i8,
        eof: i8,
        evt: i8,
        reserved1: u16,
    }

    #[repr(C)]
    struct Timeouts {
        interval: u32,
        total_mult: u32,
        total_const: u32,
        write_mult: u32,
        write_const: u32,
    }

    #[link(name = "kernel32")]
    unsafe extern "system" {
        fn GetCommState(h: *mut c_void, dcb: *mut Dcb) -> i32;
        fn SetCommState(h: *mut c_void, dcb: *const Dcb) -> i32;
        fn SetCommTimeouts(h: *mut c_void, t: *const Timeouts) -> i32;
        fn PurgeComm(h: *mut c_void, flags: u32) -> i32;
        fn QueryDosDeviceW(name: *const u16, target: *mut u16, max: u32) -> u32;
    }

    pub struct Port {
        f: File,
    }

    impl Port {
        pub fn open(name: &str, baud: u32) -> std::io::Result<Port> {
            let f = std::fs::OpenOptions::new().read(true).write(true).open(format!(r"\\.\{name}"))?;
            let h = f.as_raw_handle() as *mut c_void;
            let mut dcb = Dcb { len: std::mem::size_of::<Dcb>() as u32, ..Default::default() };
            // SAFETY: h is the open port's handle, dcb and the timeouts are valid for the calls
            unsafe {
                if GetCommState(h, &mut dcb) == 0 {
                    return Err(std::io::Error::last_os_error());
                }
                dcb.baud = baud;
                // binary, DTR on (an Uno resets once when the port opens), RTS on, no flow control
                dcb.flags = 1 | (1 << 4) | (1 << 12);
                dcb.byte_size = 8;
                dcb.parity = 0;
                dcb.stop_bits = 0;
                if SetCommState(h, &dcb) == 0 {
                    return Err(std::io::Error::last_os_error());
                }
                // a read returns at once with what has come, or after 20 ms with nothing
                let t = Timeouts { interval: u32::MAX, total_mult: u32::MAX, total_const: 20, write_mult: 0, write_const: 200 };
                if SetCommTimeouts(h, &t) == 0 {
                    return Err(std::io::Error::last_os_error());
                }
                PurgeComm(h, 0x0004 | 0x0008); // the receive and transmit buffers
            }
            Ok(Port { f })
        }
    }

    impl Read for Port {
        fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
            self.f.read(buf)
        }
    }

    impl Write for Port {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.f.write(buf)
        }
        fn flush(&mut self) -> std::io::Result<()> {
            self.f.flush()
        }
    }

    pub fn list_ports() -> Vec<(String, String)> {
        let mut v = vec![];
        let mut buf = vec![0u16; 512];
        for n in 1..=64 {
            let name = format!("COM{n}");
            let w: Vec<u16> = name.encode_utf16().chain(Some(0)).collect();
            // SAFETY: w is NUL-terminated, buf holds 512 u16
            let len = unsafe { QueryDosDeviceW(w.as_ptr(), buf.as_mut_ptr(), buf.len() as u32) };
            if len > 0 {
                let end = buf.iter().position(|c| *c == 0).unwrap_or(len as usize);
                let dev = String::from_utf16_lossy(&buf[..end]);
                v.push((name, dev.trim_start_matches(r"\Device\").to_string()));
            }
        }
        v
    }
}

#[cfg(not(windows))]
mod sys {
    use std::fs::File;
    use std::io::{Read, Write};

    pub struct Port {
        f: File,
    }

    impl Port {
        pub fn open(name: &str, baud: u32) -> std::io::Result<Port> {
            let path = if name.starts_with('/') { name.to_string() } else { format!("/dev/{name}") };
            let flag = if cfg!(target_os = "macos") { "-f" } else { "-F" };
            let ok = std::process::Command::new("stty")
                .args([flag, &path, &baud.to_string(), "raw", "-echo", "min", "0", "time", "1"]).status()?;
            if !ok.success() {
                return Err(std::io::Error::other("stty could not set the port up"));
            }
            Ok(Port { f: std::fs::OpenOptions::new().read(true).write(true).open(path)? })
        }
    }

    impl Read for Port {
        fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
            self.f.read(buf)
        }
    }

    impl Write for Port {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.f.write(buf)
        }
        fn flush(&mut self) -> std::io::Result<()> {
            self.f.flush()
        }
    }

    pub fn list_ports() -> Vec<(String, String)> {
        let mut v: Vec<(String, String)> = std::fs::read_dir("/dev").into_iter().flatten().flatten()
            .filter_map(|e| e.file_name().into_string().ok())
            .filter(|n| n.starts_with("ttyACM") || n.starts_with("ttyUSB") || n.starts_with("cu.usbmodem") || n.starts_with("cu.usbserial"))
            .map(|n| (n.clone(), String::new())).collect();
        v.sort();
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_round_trip_through_noise() {
        let mut d = Deframer::default();
        let mut bytes = vec![0x00, 0xA5, 0x13]; // junk, and a false start
        bytes.extend(frame(b'r', &[1, 2, 3, 4]));
        bytes.extend(frame(b'h', &[PROTOCOL, 1]));
        // a frame with a bad checksum is skipped
        let mut bad = frame(b'r', &[9]);
        *bad.last_mut().unwrap() ^= 0xFF;
        bytes.extend(bad);
        bytes.extend(frame(b'x', &[]));
        // fed a few bytes at a time
        let mut got = vec![];
        for c in bytes.chunks(3) {
            d.push(c);
            while let Some(f) = d.next() {
                got.push(f);
            }
        }
        assert_eq!(got, vec![(b'r', vec![1, 2, 3, 4]), (b'h', vec![PROTOCOL, 1]), (b'x', vec![])]);
    }

    /// The sketch behind a serial line that loses bytes: its frame reader and its answers, as in the .ino.
    #[derive(Default)]
    struct Line {
        active: bool,
        inputs: u8,
        /// frame reader: bytes of the frame so far
        rx: Vec<u8>,
        tx: Vec<u8>,
        reads: u8,
        /// lose the byte of this number to (from) the board
        lose_in: Option<usize>,
        lose_out: Option<usize>,
        dead: bool,
        asked: usize,
    }
    impl Line {
        fn answer(&mut self, cmd: u8, pl: &[u8]) {
            let mut f = frame(cmd, pl);
            if let Some(k) = self.lose_out.take() { f.remove(k.min(f.len() - 1)); }
            self.tx.extend(f);
        }
    }
    struct Wire(std::sync::Arc<std::sync::Mutex<Line>>);
    impl Read for Wire {
        fn read(&mut self, b: &mut [u8]) -> std::io::Result<usize> {
            let mut l = self.0.lock().unwrap();
            let n = b.len().min(l.tx.len());
            b[..n].copy_from_slice(&l.tx[..n]);
            l.tx.drain(..n);
            drop(l);
            if n == 0 { std::thread::sleep(Duration::from_millis(2)); }
            Ok(n)
        }
    }
    impl Write for Wire {
        fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
            let l = &mut *self.0.lock().unwrap();
            for (i, x) in b.iter().enumerate() {
                if l.lose_in == Some(i) { l.lose_in = None; continue; }
                if l.rx.is_empty() && *x != START { continue; }
                l.rx.push(*x);
                if l.rx.len() < 3 { continue; }
                let n = l.rx[2] as usize;
                if n > 64 { l.rx.clear(); continue; }
                if l.rx.len() < n + 4 { continue; }
                let f = std::mem::take(&mut l.rx);
                if l.dead || f != frame(f[1], &f[3..3 + n]) { continue; }
                match f[1] {
                    b'H' => l.answer(b'h', &[PROTOCOL, 1]),
                    b'C' => { l.active = true; l.answer(b'c', &[0]); }
                    b'R' if l.active => {
                        l.asked += 1;
                        l.reads += 1;
                        let v: Vec<u8> = (0..l.inputs).flat_map(|_| [l.reads, 0, 0, 0]).collect();
                        l.answer(b'r', &v);
                    }
                    b'X' => { l.active = false; l.answer(b'x', &[]); }
                    _ => {}
                }
            }
            Ok(b.len())
        }
        fn flush(&mut self) -> std::io::Result<()> { Ok(()) }
    }

    /// D4 and C7: one lost byte, either way, costs nothing but a second question, and the samples stay in
    /// step; a board that restarted is noticed, also in a model that only writes; a dead one too.
    #[test]
    fn a_lost_byte_is_asked_for_again() {
        let board = |inputs: u8| {
            let l = std::sync::Arc::new(std::sync::Mutex::new(Line { inputs, ..Default::default() }));
            let mut b = SerialBoard::on(Box::new(Wire(l.clone())), "COM9");
            let mut ch = vec![IoChan { kind: IoKind::AnalogIn, pin: 0, pin2: 0 }; inputs as usize];
            ch.push(IoChan { kind: IoKind::Pwm, pin: 9, pin2: 0 });
            b.configure(&ch).unwrap();
            (l, b)
        };
        for inputs in [0, 1, 3] {
            for out in [false, true] {
                for k in 0..5 {
                    let (l, mut b) = board(inputs);
                    b.read().unwrap();
                    if out { l.lock().unwrap().lose_out = Some(k) } else { l.lock().unwrap().lose_in = Some(k) }
                    // the reply is the newest one, then and at the next sample
                    for _ in 0..3 {
                        let v = b.read().unwrap_or_else(|e| panic!("{inputs} {out} {k}: {e}"));
                        assert_eq!(v, vec![i32::from(l.lock().unwrap().reads); inputs as usize], "{inputs} {out} {k}");
                        b.write(&[100]).unwrap();
                    }
                }
            }
        }
        // a byte of the outputs' frame lost: the next question still gets through
        let (l, mut b) = board(1);
        l.lock().unwrap().lose_in = Some(4);
        b.write(&[100]).unwrap();
        assert!(b.read().is_ok());
        for inputs in [0, 2] {
            let (l, mut b) = board(inputs);
            b.read().unwrap();
            l.lock().unwrap().active = false; // the sketch started again
            assert!(b.read().unwrap_err().contains("restarted during the run"));
            let (l, mut b) = board(inputs);
            l.lock().unwrap().dead = true;
            assert!(b.read().unwrap_err().contains("stopped answering"));
        }
        // a reply that is late, not lost: the second one is not taken for the next sample's
        let (l, mut b) = board(1);
        l.lock().unwrap().tx.extend(frame(b'r', &[77, 0, 0, 0]));
        b.asked_twice = true;
        assert_eq!(b.read().unwrap(), [1]);
    }

    /// D5: what the upload tools print, in words that help. (Texts as avrdude, bossac and arduino-cli word
    /// them, not from failed uploads on this PC.)
    #[test]
    fn upload_errors_say_what_to_do() {
        let e = |t: &str| upload_error(t, "COM7", "arduino:avr:uno");
        assert!(e("avrdude: ser_open(): can't open device \"\\\\.\\COM7\": The system cannot find the file specified.\nFailed uploading: uploading error: exit status 1").contains("COM7 was not found"));
        assert!(e("avrdude: ser_open(): can't open device \"\\\\.\\COM7\": Access is denied.\nFailed uploading: uploading error: exit status 1").contains("in use"));
        let c = e("C:\\x\\KinetusLabIO.ino:18:10: fatal error: Wire.h: No such file or directory\ncompilation terminated.\nError during build: exit status 1");
        assert!(c.contains("did not compile") && c.contains("Wire.h"), "{c}");
        assert!(e("avrdude: Device signature = 0x1e9801 (probably m2560)\navrdude: Expected signature for ATmega328P is 1E 95 0F").contains("not a"));
        assert!(e("No device found on COM7\nFailed uploading: uploading error: exit status 1").contains("reset twice"));
        // not about the port at all: the line that says something, not the exit status
        let o = e("Sketch uses 9000 bytes\nError: this port of the tool does not support verify\nFailed uploading: uploading error: exit status 1");
        assert!(o.contains("does not support verify") && !o.contains("not found"), "{o}");
        assert!(e("").contains("gave no reason"));
    }

    #[test]
    fn board_list_is_read() {
        let json = r#"{"detected_ports":[
            {"port":{"address":"COM3","protocol":"serial"}},
            {"matching_boards":[{"name":"Arduino Uno","fqbn":"arduino:avr:uno"}],"port":{"address":"COM11","protocol":"serial"}},
            {"port":{"address":"192.168.1.5","protocol":"network"}}]}"#;
        assert_eq!(parse_board_list(json), vec![
            Detected { port: "COM3".into(), name: "".into(), fqbn: "".into() },
            Detected { port: "COM11".into(), name: "Arduino Uno".into(), fqbn: "arduino:avr:uno".into() },
        ]);
        assert!(parse_board_list("not json").is_empty());
        assert!(upload_error("Error: platform not installed", "COM3", "arduino:avr:uno").contains("Boards Manager"));
        assert!(upload_error("avrdude: stk500_recv(): programmer is not responding", "COM3", "arduino:avr:nano").contains("old bootloader"));
        assert_eq!(board_name("arduino:avr:mega"), "Arduino Mega 2560");
    }

    /// Each way a port can fail gives its own state, and each state says what to do next.
    #[test]
    fn board_states_say_what_to_do() {
        use std::io::{Error, ErrorKind};
        let st = |e| open_error_state("COM5".into(), e, || true);
        let port = || "COM5".to_string();
        assert_eq!(st(OpenError::Port(Error::from(ErrorKind::NotFound))), BoardState::PortMissing { port: port() });
        assert_eq!(st(OpenError::Port(Error::from(ErrorKind::PermissionDenied))), BoardState::InUse { port: port() });
        assert_eq!(st(OpenError::Silent), BoardState::NoSketch { port: port(), can_upload: true });
        assert_eq!(st(OpenError::Version(9)), BoardState::OtherSketch { port: port(), can_upload: true });
        assert!(matches!(st(OpenError::Io("cut".into())), BoardState::Trouble { .. }));
        for (s, connected, ready, next) in [
            (BoardState::NoBoard, false, false, "Plug the board in"),
            (BoardState::PortMissing { port: port() }, false, false, "Automatic"),
            (BoardState::InUse { port: port() }, true, false, "Serial Monitor"),
            (BoardState::Trouble { port: port(), error: "x".into() }, false, false, "Unplug"),
            (BoardState::NoSketch { port: port(), can_upload: true }, true, false, "uploads the sketch"),
            (BoardState::NoSketch { port: port(), can_upload: false }, true, false, "Install Arduino IDE 2"),
            (BoardState::OtherSketch { port: port(), can_upload: true }, true, false, "uploads the sketch"),
            (BoardState::Ready { port: port(), board: "Arduino Uno".into() }, true, true, "▶ Run"),
        ] {
            let r = s.report();
            assert_eq!((r.connected.0, r.ready.0), (connected, ready), "{s:?}");
            assert!(r.next.contains(next), "{s:?}: {}", r.next);
            // ⚡ Build & run: runs a ready board, uploads only where the text says to upload now
            let go = if ready { Go::Run } else if next == "uploads the sketch" { Go::Upload } else { Go::Tell };
            assert_eq!(s.go(), go, "{s:?}");
        }
        // a port that does not exist (on Windows: no COM250) is missing, not an error
        #[cfg(windows)]
        assert_eq!(check_port("COM250"), BoardState::PortMissing { port: "COM250".into() });
    }

    /// A Mega's bootloader (the first second after the port opens) hears nothing from us.
    #[test]
    fn hello_leaves_the_bootloader_alone() {
        let at: Vec<u64> = (0..6).map(hello_at).collect();
        assert_eq!(at, [0, 1500, 2000, 2500, 3000, 3500]);
    }

    #[test]
    fn output_values_are_clamped() {
        assert_eq!(output_value(IoKind::Pwm, 300.0), 255);
        assert_eq!(output_value(IoKind::Pwm, -5.0), 0);
        assert_eq!(output_value(IoKind::Pwm, 127.6), 128);
        assert_eq!(output_value(IoKind::Pwm, f64::NAN), 0);
        assert_eq!(output_value(IoKind::DigitalOut, 0.49), 0);
        assert_eq!(output_value(IoKind::DigitalOut, 1.0), 1);
    }
}
