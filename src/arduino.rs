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
//! | `R` read | — | `r`: per input channel, an i32 (little-endian) |
//! | `W` write | per output channel, an i16 (little-endian) | — |
//! | `X` stop | — | `x` (every output off) |
//!
//! The PC keeps the time: each sample it reads the inputs (`R`), runs the blocks and writes the outputs
//! (`W`). The sketch turns every output off when no frame has come for [`WATCHDOG_MS`] ms, so a crashed
//! or unplugged PC never leaves a motor running.

use std::io::{Read, Write};
use std::time::{Duration, Instant};

/// The protocol version this program speaks (the sketch reports its own in `h`).
pub const PROTOCOL: u8 = 1;
/// The serial speed of the sketch [baud].
pub const BAUD: u32 = 115_200;
/// The sketch turns every output off after this long without a frame [ms].
pub const WATCHDOG_MS: u32 = 250;
const START: u8 = 0xA5;
/// The longest payload either side sends (16 inputs × 4 bytes; the sketch's buffer).
const MAX_PAYLOAD: usize = 64;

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
}

impl IoKind {
    pub fn is_input(self) -> bool {
        matches!(self, IoKind::AnalogIn | IoKind::DigitalIn | IoKind::Encoder)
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

/// The Arduino Uno's pins, as the Arduino blocks offer them.
pub mod uno {
    /// analog inputs A0 … A5
    pub const ANALOG: &[u8] = &[0, 1, 2, 3, 4, 5];
    /// digital pins 2 … 13 (0 and 1 carry the USB serial)
    pub const DIGITAL: &[u8] = &[2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13];
    /// the pins with PWM (marked ~ on the board)
    pub const PWM: &[u8] = &[3, 5, 6, 9, 10, 11];
    /// the pins with an external interrupt (an encoder's channel A must be one)
    pub const INTERRUPT: &[u8] = &[2, 3];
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
    /// Turn every output off (also on drop).
    fn stop(&mut self);
    /// A short description for the status line ("Arduino on COM3").
    fn describe(&self) -> String;
}

/// The value an output block sends: PWM duty 0 … 255 (rounded), Digital Output HIGH when u ≥ 0.5.
pub fn output_value(kind: IoKind, u: f64) -> i16 {
    match kind {
        IoKind::Pwm => if u.is_finite() { u.round().clamp(0.0, 255.0) as i16 } else { 0 },
        IoKind::DigitalOut => i16::from(u >= 0.5),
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
    port: sys::Port,
    name: String,
    de: Deframer,
    n_in: usize,
    configured: bool,
}

impl SerialBoard {
    /// Open `port` ("COM3"; empty: the first port where a board answers) and say hello. Opening the
    /// port resets an Uno, whose bootloader takes up to about 2 s: hello is repeated until then.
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
        let p = sys::Port::open(port, BAUD).map_err(|e| format!("cannot open {port}: {e}"))?;
        let mut b = SerialBoard { port: p, name: port.to_string(), de: Deframer::default(), n_in: 0, configured: false };
        let t0 = Instant::now();
        let mut last = None::<Instant>;
        loop {
            if last.is_none_or(|l| l.elapsed() > Duration::from_millis(250)) {
                b.send(b'H', &[])?;
                last = Some(Instant::now());
            }
            if let Some((cmd, pl)) = b.recv(Duration::from_millis(60))? {
                if cmd == b'h' && pl.len() >= 2 {
                    if pl[0] != PROTOCOL {
                        return Err(format!("the sketch on {port} speaks protocol {}, this program {PROTOCOL}: upload the \
                                            sketch that comes with this version (Help ▸ Arduino sketch)", pl[0]));
                    }
                    return Ok(b);
                }
            }
            if t0.elapsed() > Duration::from_millis(4000) {
                return Err(format!("{port} opened but no KinetusLab IO sketch answered within 4 s: upload the sketch \
                                    (Help ▸ Arduino sketch), and close the Arduino IDE's Serial Monitor"));
            }
        }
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

    /// The reply `want` to the last command (other frames are skipped).
    fn expect(&mut self, want: u8, wait: Duration) -> Result<Vec<u8>, String> {
        let t0 = Instant::now();
        while t0.elapsed() < wait {
            if let Some((cmd, pl)) = self.recv(wait.saturating_sub(t0.elapsed()))? {
                if cmd == want {
                    return Ok(pl);
                }
            }
        }
        Err(format!("the Arduino on {} did not answer within {} ms (was the cable unplugged?)", self.name, wait.as_millis()))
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
                let what = match code { 1 => "this pin cannot do that", 2 => "too many encoders (at most 2)", 3 => "too many channels", _ => "rejected" };
                return Err(format!("the Arduino refused channel {} ({what})", *k as usize + 1));
            }
            _ => return Err("the Arduino refused the pin set-up".into()),
        }
        self.n_in = chans.iter().filter(|c| c.kind.is_input()).count();
        self.configured = true;
        Ok(())
    }
    fn read(&mut self) -> Result<Vec<i32>, String> {
        if self.n_in == 0 {
            return Ok(vec![]);
        }
        self.send(b'R', &[])?;
        let pl = self.expect(b'r', Duration::from_millis(200))?;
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
        self.send(b'W', &pl)
    }
    fn stop(&mut self) {
        if self.configured {
            let _ = self.send(b'X', &[]);
            let _ = self.expect(b'x', Duration::from_millis(200));
            self.configured = false;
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
// a stand-in board (tests, and the MUJOCO_LAB_FAKE_ARDUINO hook)
// =====================================================================================

/// A pretend board with a small DC motor on it: PWM drives the motor (first order, time constant
/// 0.1 s, 30 rad/s at full duty), the encoder counts 100 per revolution (×4), an analog input reads
/// a potentiometer on the shaft (0 … 1023 over one turn), a digital input follows the first digital
/// output. Its time advances by `dt` per read, so tests do not depend on the PC's clock.
pub struct FakeBoard {
    chans: Vec<IoChan>,
    pub dt: f64,
    w: f64,
    angle: f64,
    duty: f64,
    dout: i16,
    /// every write, in order (tests)
    pub writes: Vec<Vec<i16>>,
    pub stopped: bool,
}

impl FakeBoard {
    pub fn new(dt: f64) -> FakeBoard {
        FakeBoard { chans: vec![], dt, w: 0.0, angle: 0.0, duty: 0.0, dout: 0, writes: vec![], stopped: false }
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
                IoKind::AnalogIn => uno::ANALOG.contains(&c.pin),
                IoKind::DigitalIn | IoKind::DigitalOut => uno::DIGITAL.contains(&c.pin),
                IoKind::Pwm => uno::PWM.contains(&c.pin),
                IoKind::Encoder => uno::INTERRUPT.contains(&c.pin) && uno::DIGITAL.contains(&c.pin2) && c.pin != c.pin2,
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
        let (tau, wmax) = (0.1, 30.0);
        let target = wmax * self.duty / 255.0;
        let a = (-self.dt / tau).exp();
        let w1 = target + (self.w - target) * a;
        self.angle += target * self.dt + (self.w - target) * tau * (1.0 - a);
        self.w = w1;
        let rev = self.angle / (2.0 * std::f64::consts::PI);
        Ok(self.chans.iter().filter(|c| c.kind.is_input()).map(|c| match c.kind {
            IoKind::AnalogIn => ((rev.rem_euclid(1.0)) * 1023.0).round() as i32,
            IoKind::DigitalIn => i32::from(self.dout != 0),
            IoKind::Encoder => (rev * 400.0).round() as i32,
            _ => 0,
        }).collect())
    }
    fn write(&mut self, values: &[i16]) -> Result<(), String> {
        let outs: Vec<&IoChan> = self.chans.iter().filter(|c| !c.kind.is_input()).collect();
        for (c, v) in outs.iter().zip(values) {
            match c.kind {
                IoKind::Pwm => self.duty = f64::from(*v),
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
    let last = text.lines().map(str::trim).filter(|l| !l.is_empty()).last().unwrap_or("").to_string();
    if t.contains("platform not installed") || t.contains("not found") && t.contains("platform") {
        format!("the Arduino IDE has no support for the {} yet: open the Arduino IDE once, Tools ▸ Board ▸ Boards Manager, and \
                 install the boards' package (\"Arduino AVR Boards\", or \"Arduino UNO R4 Boards\" for an R4)", board_name(fqbn))
    } else if t.contains("access is denied") || t.contains("busy") || t.contains("permission denied") {
        format!("{port} is in use: close the Arduino IDE's Serial Monitor (and any other program using the board), then try again")
    } else if t.contains("not in sync") || t.contains("programmer is not responding") || t.contains("timeout communicating") {
        format!("the board on {port} did not answer the upload: check the board type ({}; a Nano may need \"old bootloader\") \
                 and the cable", board_name(fqbn))
    } else if t.contains("no such file") || t.contains("cannot find") || t.contains("could not find") || t.contains("port") && t.contains("not") {
        format!("{port} was not found: plug the board in and choose its port again (⟳)")
    } else {
        format!("the upload to {port} failed: {last}")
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
