//! Arduino Connected IO: the Arduino blocks read and write a board while the model runs. These tests
//! use the pretend board (`arduino::FakeBoard`: a small DC motor with an encoder and a potentiometer),
//! whose motor has an exact solution to check the run against.

use std::sync::atomic::{AtomicBool, AtomicU32};
use std::sync::{Arc, Mutex};

use kinetuslab::arduino::{Board, FakeBoard};
use kinetuslab::scape::{self, BKind, Diagram, HwRun, PortRef, Wire};

/// Step (duty 0 → 200 at t0) → PWM pin 9; Encoder (2, 3) → Gain 2π/400 → Scope; Analog Input A0 → Scope.
fn motor_model(t0: f64) -> Diagram {
    let mut d = Diagram { stop_time: 1.0, timestep: 0.001, ..Default::default() };
    d.arduino.ts = 0.01;
    let step = d.add_named("Duty", BKind::Step { t0, y0: 0.0, y1: 200.0 }, [40.0, 40.0]);
    let pwm = d.add_named("Motor_PWM", BKind::ArduinoPwm { pin: 9 }, [200.0, 40.0]);
    let enc = d.add_named("Enc", BKind::ArduinoEncoder { pin_a: 2, pin_b: 3 }, [40.0, 160.0]);
    let g = d.add_named("ToRad", BKind::Gain { k: 2.0 * std::f64::consts::PI / 400.0 }, [200.0, 160.0]);
    let pot = d.add_named("Pot", BKind::ArduinoAnalogIn { pin: 0 }, [40.0, 260.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [360.0, 160.0]);
    d.wires.push(Wire::new(PortRef::new(step, "y"), PortRef::new(pwm, "u")));
    d.wires.push(Wire::new(PortRef::new(enc, "y"), PortRef::new(g, "u")));
    d.wires.push(Wire::new(PortRef::new(g, "y"), PortRef::new(sc, "in1")));
    d.wires.push(Wire::new(PortRef::new(pot, "y"), PortRef::new(sc, "in2")));
    d
}

fn run_fake(d: &Diagram, board: &mut FakeBoard) -> scape::SimOut {
    let mut hw = HwRun { board, real_time: false, live: None };
    d.simulate_hw("hw", &AtomicBool::new(false), &AtomicU32::new(0), &mut hw).unwrap_or_else(|e| panic!("{e:?}"))
}

/// The pretend motor's angle [rad] at time t after a duty step at t0 (first order, τ = 0.1 s, 30 rad/s at 255).
fn motor_angle(t: f64, t0: f64, duty: f64) -> f64 {
    let (tau, w) = (0.1, 30.0 * duty / 255.0);
    if t <= t0 { 0.0 } else { w * ((t - t0) - tau * (1.0 - (-(t - t0) / tau).exp())) }
}

/// The run reads the encoder every Ts and writes the PWM every Ts, and the angle on the Scope follows the
/// motor's exact response, sampled and held (the duty is written at the sample after the step).
#[test]
fn a_motor_on_the_board_follows_its_exact_response() {
    let d = motor_model(0.1);
    let mut b = FakeBoard::new(0.01);
    let out = run_fake(&d, &mut b);
    assert!(out.warnings.iter().all(|w| !w.error), "{:?}", out.warnings);
    // one read and one write per sample: t = 0, 0.01, … 1.0
    assert_eq!(b.writes.len(), 101, "writes");
    assert_eq!(b.writes[0], vec![0]);
    assert_eq!(b.writes[10], vec![200], "the duty is written at the sample of the step");
    assert!(b.stopped, "the outputs are switched off at the end");
    let note = out.hw_note.clone().unwrap();
    assert!(note.contains("101 samples") && note.contains("Ts = 10 ms"), "{note}");
    // the angle: the board's reading at sample k is the motor after k samples of the duty held since
    // sample 10 (the step at t = 0.1 s is written then)
    let angle = &out.scopes[0].traces[0].2;
    let mut worst = 0.0f64;
    for (i, &t) in out.t.iter().enumerate() {
        let k = (t / 0.01 + 1e-9).floor();
        // the read at sample k sees the motor at time (k + 1)·Ts (the pretend board's clock advances per read)
        let expect = motor_angle((k + 1.0) * 0.01, 0.11, 200.0);
        // the encoder counts in steps of 2π/400
        worst = worst.max((angle[i] - expect).abs());
    }
    assert!(worst <= std::f64::consts::PI / 400.0 + 1e-9, "angle off by {worst}");
    // at 1 s the motor turns at about 23.5 rad/s: the angle is about 18.9 rad
    let last = *angle.last().unwrap();
    assert!((last - motor_angle(1.01, 0.11, 200.0)).abs() < 0.02, "{last}");
    // the potentiometer reads one turn as 0 … 1023
    let pot = out.scopes[0].traces[1].2.last().copied().unwrap();
    let turn = (motor_angle(1.01, 0.11, 200.0) / (2.0 * std::f64::consts::PI)).rem_euclid(1.0);
    assert!((pot - (turn * 1023.0).round()).abs() <= 1.0, "{pot}");
}

/// Only ▶ Run gives the Arduino blocks a board: an analysis that simulates the model says why it cannot.
#[test]
fn without_a_board_the_model_does_not_run() {
    let d = motor_model(0.1);
    let e = d.simulate("hw").unwrap_err();
    assert!(e[0].msg.contains("Arduino block") && e[0].msg.contains("▶ Run"), "{e:?}");
    let j = d.julia_controller("hw").unwrap_err();
    assert!(j.contains("Arduino"), "{j}");
}

/// Wrong pins and pins used twice are errors before anything is sent to the board.
#[test]
fn pins_are_checked() {
    let mut d = motor_model(0.1);
    let id = d.by_name("Motor_PWM").unwrap().id;
    d.block_mut(id).unwrap().kind = BKind::ArduinoPwm { pin: 4 };
    let e = d.signal_issues();
    assert!(e.iter().any(|i| i.error && i.msg.contains("no PWM")), "{e:?}");
    // pin 3 for the PWM clashes with the encoder's channel B
    d.block_mut(id).unwrap().kind = BKind::ArduinoPwm { pin: 3 };
    let e = d.signal_issues();
    assert!(e.iter().any(|i| i.error && i.msg.contains("D3") && i.msg.contains("Enc")), "{e:?}");
    // two Digital Inputs may read the same pin
    let mut d = Diagram::default();
    d.add_named("A", BKind::ArduinoDigitalIn { pin: 7 }, [0.0, 0.0]);
    d.add_named("B", BKind::ArduinoDigitalIn { pin: 7 }, [0.0, 100.0]);
    assert!(d.signal_issues().iter().all(|i| !i.error), "{:?}", d.signal_issues());
}

/// A board that fails mid-run stops the run, keeps what was measured and switches the outputs off.
#[test]
fn a_board_that_stops_answering_ends_the_run() {
    struct Flaky(FakeBoard, usize);
    impl Board for Flaky {
        fn configure(&mut self, c: &[kinetuslab::arduino::IoChan]) -> Result<(), String> { self.0.configure(c) }
        fn read(&mut self) -> Result<Vec<i32>, String> {
            self.1 += 1;
            if self.1 > 30 { Err("the Arduino on COM9 did not answer within 200 ms (was the cable unplugged?)".into()) } else { self.0.read() }
        }
        fn write(&mut self, v: &[i16]) -> Result<(), String> { self.0.write(v) }
        fn stop(&mut self) { self.0.stop() }
        fn describe(&self) -> String { "Arduino on COM9".into() }
    }
    let d = motor_model(0.05);
    let mut b = Flaky(FakeBoard::new(0.01), 0);
    let mut hw = HwRun { board: &mut b, real_time: false, live: None };
    let out = d.simulate_hw("hw", &AtomicBool::new(false), &AtomicU32::new(0), &mut hw).unwrap();
    assert!(b.0.stopped);
    let t = out.stopped_at.unwrap();
    assert!((t - 0.30).abs() < 1e-9, "{t}");
    assert!(out.warnings.iter().any(|w| w.error && w.msg.contains("cable") && w.msg.contains("switched off")), "{:?}", out.warnings);
}

/// Arduino blocks inside a subsystem work, the live buffer follows the run, and the settings round-trip
/// through the model file (left out when as default).
#[test]
fn subsystems_live_runs_and_files() {
    let mut d = motor_model(0.1);
    let ids: Vec<u32> = ["Enc", "ToRad"].iter().map(|n| d.by_name(n).unwrap().id).collect();
    d.group(&ids).unwrap();
    assert!(d.has_arduino());
    let live = Arc::new(Mutex::new(scape::Live::default()));
    let mut b = FakeBoard::new(0.01);
    let mut hw = HwRun { board: &mut b, real_time: false, live: Some(live.clone()) };
    let out = d.simulate_hw("hw", &AtomicBool::new(false), &AtomicU32::new(0), &mut hw).unwrap();
    let l = live.lock().unwrap();
    assert_eq!(l.t.len(), out.t.len());
    assert_eq!(l.scopes[0].traces[0].2.len(), out.t.len());
    assert!((l.scopes[0].traces[0].2.last().unwrap() - out.scopes[0].traces[0].2.last().unwrap()).abs() < 1e-12);
    // files
    let plain = scape::to_json("m", &motor_model(0.1));
    assert!(!plain.contains("\"arduino\""), "default settings are left out");
    let mut d2 = motor_model(0.1);
    d2.arduino.port = "COM7".into();
    d2.arduino.ts = 0.02;
    let (_, back) = scape::from_json(&scape::to_json("m", &d2), "m").unwrap();
    assert_eq!(back.arduino, d2.arduino);
}

/// A sample time that is not a multiple of h is rounded to one, with a warning; with real-time pacing the
/// run takes its stop time on the wall clock.
#[test]
fn sample_time_and_real_time() {
    let mut d = motor_model(0.05);
    d.stop_time = 0.3;
    d.arduino.ts = 0.0125;
    let mut b = FakeBoard::new(0.0125);
    let t0 = std::time::Instant::now();
    let mut hw = HwRun { board: &mut b, real_time: true, live: None };
    let out = d.simulate_hw("hw", &AtomicBool::new(false), &AtomicU32::new(0), &mut hw).unwrap();
    let wall = t0.elapsed().as_secs_f64();
    assert!(wall >= 0.29, "real time: {wall}");
    assert!(out.warnings.iter().any(|w| w.msg.contains("not a multiple")), "{:?}", out.warnings);
    // every 13 steps of 1 ms
    assert_eq!(b.writes.len(), 301usize.div_ceil(13));
    assert!(out.hw_note.unwrap().contains("late by up to"));
}

/// The New model window's Arduino examples run on the pretend board and do what their cards say: the LED
/// blinks at 1 Hz; the PI holds the motor (τ = 0.1 s, 30 rad/s at full duty) at 15 rad/s within about
/// 0.5 s, about 5 % overshoot, the duty near 128.
#[test]
fn the_arduino_examples_do_what_their_cards_say() {
    let mut b = FakeBoard::new(0.01);
    let out = run_fake(&scape::arduino_blink_knob(), &mut b);
    assert!(out.warnings.iter().all(|w| !w.error), "{:?}", out.warnings);
    let on: Vec<i16> = b.writes.iter().map(|w| w[0]).collect();
    assert_eq!(on.len(), 2001);
    let edges = on.windows(2).filter(|w| w[0] != w[1]).count();
    assert!((39..=41).contains(&edges), "{edges} LED changes in 20 s");
    assert!(b.stopped);

    let mut b = FakeBoard::new(0.01);
    let out = run_fake(&scape::arduino_motor_speed(), &mut b);
    assert!(out.warnings.iter().all(|w| !w.error), "{:?}", out.warnings);
    let sc = out.scopes.iter().find(|s| s.name == "Scope").unwrap();
    let w = &sc.traces[1].2;
    let at = |t: f64| w[out.t.iter().position(|&x| x >= t - 1e-9).unwrap()];
    let peak = w.iter().cloned().fold(f64::MIN, f64::max);
    let duty = out.scopes.iter().find(|s| s.name == "Duty").unwrap().traces[0].2.last().copied().unwrap();
    let (fin, _) = b.motor();
    let late: Vec<f64> = out.t.iter().zip(w).filter(|(t, _)| **t >= 2.0).map(|(_, v)| *v).collect();
    let mean = late.iter().sum::<f64>() / late.len() as f64;
    let (lo, hi) = late.iter().fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(*v), b.max(*v)));
    eprintln!("speed at 0.75 s {:.2}, 1.0 s {:.2}; peak {peak:.2}; after 2 s mean {mean:.3} in {lo:.2} … {hi:.2}; duty {duty:.1}; motor {fin:.2}",
              at(0.75), at(1.0));
    assert!(at(1.0) > 14.0, "slow");
    assert!((mean - 15.0).abs() < 0.1 && (fin - 15.0).abs() < 0.2, "off: {mean}, motor {fin}");
    // the card: overshoot about 5 %, the reading jitters by about ±0.6 rad/s (one count in 10 ms is 1.6 rad/s)
    assert!(peak < 15.0 * 1.08, "overshoot: peak {peak}");
    assert!(hi - lo < 1.6, "jitter {lo} … {hi}");
    assert!((duty - 127.5).abs() < 8.0, "duty {duty}");
}

/// The knob example: the duty is the reading times 255/1023, rounded, over the whole turn.
#[test]
fn the_knob_sets_the_duty() {
    /// A0 sweeps 0 … 1023 once
    struct Knob { k: i32, last: i32, pairs: Vec<(i32, i16)> }
    impl Board for Knob {
        fn configure(&mut self, _: &[kinetuslab::arduino::IoChan]) -> Result<(), String> { Ok(()) }
        fn read(&mut self) -> Result<Vec<i32>, String> { self.last = self.k.min(1023); self.k += 1; Ok(vec![self.last]) }
        fn write(&mut self, v: &[i16]) -> Result<(), String> { self.pairs.push((self.last, v[0])); Ok(()) }
        fn stop(&mut self) {}
        fn describe(&self) -> String { "knob".into() }
    }
    let mut b = Knob { k: 0, last: 0, pairs: vec![] };
    let mut hw = HwRun { board: &mut b, real_time: false, live: None };
    let out = scape::arduino_dim_led().simulate_hw("dim", &AtomicBool::new(false), &AtomicU32::new(0), &mut hw).unwrap();
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    for (a, duty) in &b.pairs {
        assert_eq!(*duty, (f64::from(*a) * 255.0 / 1023.0).round() as i16, "A0 = {a}");
    }
    assert_eq!((b.pairs[0], *b.pairs.last().unwrap()), ((0, 0), (1023, 255)));
    assert_eq!(b.pairs.iter().find(|p| p.0 == 512).unwrap().1, 128);
}

/// The RC example on a simulated 10 kΩ, 100 µF circuit: the card's voltages, and the model lies on the
/// measurement (to one sample's delay and the 10-bit reading).
#[test]
fn the_rc_model_matches_the_measurement() {
    struct Rc { v: f64, pin: f64, tau: f64 }
    impl Board for Rc {
        fn configure(&mut self, c: &[kinetuslab::arduino::IoChan]) -> Result<(), String> { assert_eq!(c.len(), 2); Ok(()) }
        fn read(&mut self) -> Result<Vec<i32>, String> {
            // exact over one Ts = 10 ms with the pin held
            self.v = self.pin + (self.v - self.pin) * (-0.01 / self.tau).exp();
            Ok(vec![(self.v / 5.0 * 1023.0).round() as i32])
        }
        fn write(&mut self, v: &[i16]) -> Result<(), String> { self.pin = 5.0 * f64::from(v[0]); Ok(()) }
        fn stop(&mut self) { self.pin = 0.0; }
        fn describe(&self) -> String { "RC".into() }
    }
    let run = |tau: f64| {
        let mut b = Rc { v: 0.0, pin: 0.0, tau };
        let mut hw = HwRun { board: &mut b, real_time: false, live: None };
        let out = scape::arduino_rc_circuit().simulate_hw("rc", &AtomicBool::new(false), &AtomicU32::new(0), &mut hw).unwrap();
        assert!(out.warnings.is_empty(), "{:?}", out.warnings);
        out
    };
    let out = run(1.0);
    let (m, y) = (&out.scopes[0].traces[0].2, &out.scopes[0].traces[1].2);
    let at = |v: &[f64], t: f64| v[out.t.iter().position(|x| *x >= t - 1e-9).unwrap()];
    for (t, want) in [(0.9, 0.0), (2.0, 3.16), (4.0, 4.75)] {
        assert!((at(m, t) - want).abs() < 0.01, "model at {t}: {}", at(m, t));
        assert!((at(y, t) - want).abs() < 0.06, "measured at {t}: {}", at(y, t));
    }
    let worst = m.iter().zip(y).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    assert!(worst < 0.06, "model and measurement differ by up to {worst} V");
    // a capacitor 20 % off shows clearly
    let off = run(1.2);
    let w = off.scopes[0].traces[0].2.iter().zip(&off.scopes[0].traces[1].2).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    assert!(w > 0.3, "only {w} V");
}

/// The board plugged in now, as Model settings shows it (it only says hello; nothing is uploaded or
/// driven): `cargo test --release --test arduino the_board_plugged_in -- --ignored --nocapture`.
#[test]
#[ignore = "needs a real board"]
fn the_board_plugged_in() {
    let t0 = std::time::Instant::now();
    let s = kinetuslab::arduino::check_board("");
    println!("{s:?} after {:.1} s\n{:#?}", t0.elapsed().as_secs_f64(), s.report());
}

/// With a sample time longer than the sketch's watchdog the board hears from the PC in between, so its
/// outputs stay on; the live buffer says the run has begun although nothing is plotted; Stop acts at once.
#[test]
fn a_long_sample_time_keeps_the_outputs_on() {
    use std::time::{Duration, Instant};
    struct Watch { b: FakeBoard, heard: Vec<Instant>, kept: usize }
    impl Board for Watch {
        fn configure(&mut self, c: &[kinetuslab::arduino::IoChan]) -> Result<(), String> { self.b.configure(c) }
        fn read(&mut self) -> Result<Vec<i32>, String> { self.b.read() }
        fn write(&mut self, v: &[i16]) -> Result<(), String> { self.heard.push(Instant::now()); self.b.write(v) }
        fn keep_alive(&mut self) -> Result<(), String> { self.heard.push(Instant::now()); self.kept += 1; Ok(()) }
        fn stop(&mut self) { self.b.stop() }
        fn describe(&self) -> String { "watched".into() }
    }
    let mut d = Diagram { stop_time: 2.0, timestep: 0.01, ..Default::default() };
    d.arduino.ts = 1.0;
    let c = d.add_named("On", BKind::Constant { v: 200.0 }, [0.0, 0.0]);
    let p = d.add_named("LED", BKind::ArduinoPwm { pin: 9 }, [150.0, 0.0]);
    // and a motor, at -2.5 V of 5 V
    let v = d.add_named("Volts", BKind::Constant { v: -2.5 }, [0.0, 100.0]);
    let m = d.add_named("Motor", BKind::ArduinoMotor { pin_a: 5, pin_b: 6, supply: 5.0 }, [150.0, 100.0]);
    d.wires.push(Wire::new(PortRef::new(c, "y"), PortRef::new(p, "u")));
    d.wires.push(Wire::new(PortRef::new(v, "y"), PortRef::new(m, "u")));
    let live = Arc::new(Mutex::new(scape::Live::default()));
    let mut w = Watch { b: FakeBoard::new(1.0), heard: vec![], kept: 0 };
    let mut hw = HwRun { board: &mut w, real_time: true, live: Some(live.clone()) };
    d.simulate_hw("hw", &AtomicBool::new(false), &AtomicU32::new(0), &mut hw).unwrap();
    assert!(live.lock().unwrap().started);
    assert_eq!(w.b.writes, vec![vec![200, -128]; 3], "one write per sample: t = 0, 1, 2");
    assert!(w.kept >= 10, "{}", w.kept);
    let gap = w.heard.windows(2).map(|p| p[1] - p[0]).max().unwrap();
    assert!(gap < Duration::from_millis(u64::from(kinetuslab::arduino::WATCHDOG_MS)), "{gap:?}");

    // Stop, pressed 0.2 s into the first 1 s wait
    let cancel = Arc::new(AtomicBool::new(false));
    let (c2, t0) = (cancel.clone(), Instant::now());
    let h = std::thread::spawn(move || { std::thread::sleep(Duration::from_millis(200)); c2.store(true, std::sync::atomic::Ordering::Relaxed); });
    let mut b = FakeBoard::new(1.0);
    let mut hw = HwRun { board: &mut b, real_time: true, live: None };
    d.simulate_hw("hw", &cancel, &AtomicU32::new(0), &mut hw).unwrap();
    h.join().unwrap();
    assert!(b.stopped && t0.elapsed() < Duration::from_millis(700), "{:?}", t0.elapsed());
}

/// The motor block sends volts as a signed part of the supply, both ways, limited to it; the IMU block
/// gives SI units: 1 g on z, and the pretend gyro follows the motor's speed.
#[test]
fn motor_volts_and_imu_units() {
    use kinetuslab::arduino::{ImuSignal, IoKind, output_value};
    let mut d = Diagram { stop_time: 1.0, timestep: 0.001, ..Default::default() };
    let v = d.add_named("V", BKind::Step { t0: 0.5, y0: -2.5, y1: 9.0 }, [0.0, 0.0]);
    let m = d.add_named("M", BKind::ArduinoMotor { pin_a: 5, pin_b: 6, supply: 5.0 }, [150.0, 0.0]);
    let az = d.add_named("Az", BKind::ArduinoImu { signal: ImuSignal::AccZ }, [0.0, 100.0]);
    let gy = d.add_named("Gy", BKind::ArduinoImu { signal: ImuSignal::GyroY }, [0.0, 200.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [300.0, 100.0]);
    d.wires.push(Wire::new(PortRef::new(v, "y"), PortRef::new(m, "u")));
    d.wires.push(Wire::new(PortRef::new(az, "y"), PortRef::new(sc, "in1")));
    d.wires.push(Wire::new(PortRef::new(gy, "y"), PortRef::new(sc, "in2")));
    let mut b = FakeBoard::new(0.01);
    let out = run_fake(&d, &mut b);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    assert_eq!(b.writes[0], vec![-128], "-2.5 V of 5 V (−127.5 rounded away from 0)");
    assert_eq!(*b.writes.last().unwrap(), vec![255], "9 V is limited to the supply");
    let tr = &out.scopes[0].traces;
    assert!(tr[0].2.iter().all(|a| (a - 9.80665).abs() < 1e-9), "1 g");
    let (w, _) = b.motor();
    // ±500 °/s is 8.73 rad/s at 32750 counts: the 16-bit reading stops at 32767
    let full = 32767.0 / 65.5f64 * std::f64::consts::PI / 180.0;
    assert!(w > full && (tr[1].2.last().unwrap() - full).abs() < 1e-9, "{w} {:?}", tr[1].2.last());
    assert_eq!((output_value(IoKind::Motor, -300.0), output_value(IoKind::Motor, f64::NAN)), (-255, 0));
}

/// The Mega's pins need the Mega chosen as the board, and the message says so; the motion sensor's pins
/// carry nothing else.
#[test]
fn mega_pins_and_the_i2c_pins() {
    let msgs = |d: &Diagram| d.signal_issues().into_iter().filter(|i| i.error).map(|i| i.msg).collect::<Vec<_>>();
    for kit in [scape::MinSeg::Mega, scape::MinSeg::M2V5] {
        assert!(msgs(&scape::minseg_test(kit)).is_empty(), "{kit:?}: {:?}", msgs(&scape::minseg_test(kit)));
    }
    let mut d = scape::minseg_test(scape::MinSeg::Mega);
    d.arduino.board.clear();
    let e = msgs(&d);
    assert!(e.len() == 2 && e.iter().all(|m| m.contains("Mega 2560") && m.contains("Model settings")), "{e:?}");
    // pin 1 is no better on a Mega
    let mut d = Diagram::default();
    d.add_named("A", BKind::ArduinoDigitalIn { pin: 1 }, [0.0, 0.0]);
    assert!(!msgs(&d)[0].contains("Mega"), "{:?}", msgs(&d));
    // SDA and SCL: A4, A5 on an Uno; D20, D21 on a Mega
    let mut d = Diagram::default();
    d.add_named("Imu", BKind::ArduinoImu { signal: Default::default() }, [0.0, 0.0]);
    let a = d.add_named("Knob", BKind::ArduinoAnalogIn { pin: 4 }, [0.0, 100.0]);
    assert!(msgs(&d).iter().any(|m| m.contains("A4") && m.contains("Imu")), "{:?}", msgs(&d));
    d.arduino.board = kinetuslab::arduino::MEGA_FQBN.into();
    assert!(msgs(&d).is_empty(), "{:?}", msgs(&d));
    d.block_mut(a).unwrap().kind = BKind::ArduinoDigitalIn { pin: 20 };
    assert!(msgs(&d).iter().any(|m| m.contains("D20") && m.contains("SDA")), "{:?}", msgs(&d));
    // the blocks and the board survive a model file
    let d = scape::minseg_test(scape::MinSeg::M2V5);
    let (_, back) = scape::from_json(&scape::to_json("m", &d), "m").unwrap();
    assert_eq!(back.arduino, d.arduino);
    assert_eq!(scape::to_json("m", &back), scape::to_json("m", &d));
}

/// The MinSeg examples on the pretend board: the test drives ±2 V and counts both ways; the PI holds
/// 5 rad/s on the motor its card assumes (about 2 rad/s per volt, τ = 0.1 s, 720 counts per turn).
#[test]
fn the_minseg_examples_run() {
    let mut b = FakeBoard::new(0.01);
    let out = run_fake(&scape::minseg_test(scape::MinSeg::Mega), &mut b);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let v = (2.0f64 / 4.9 * 255.0).round() as i16;
    assert!(b.writes.iter().any(|w| w[0] == v) && b.writes.iter().any(|w| w[0] == -v));

    let mut b = FakeBoard::new(0.01);
    b.wmax = 2.0 * 4.9;
    b.counts = 720.0;
    let out = run_fake(&scape::minseg_speed(), &mut b);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let w = &out.scopes.iter().find(|s| s.name == "Scope").unwrap().traces[1].2;
    let late: Vec<f64> = out.t.iter().zip(w).filter(|(t, _)| **t >= 3.0).map(|(_, v)| *v).collect();
    let mean = late.iter().sum::<f64>() / late.len() as f64;
    let peak = w.iter().cloned().fold(f64::MIN, f64::max);
    eprintln!("MinSeg speed: mean {mean:.3}, peak {peak:.2}, motor {:.3}", b.motor().0);
    assert!((mean - 5.0).abs() < 0.05 && (b.motor().0 - 5.0).abs() < 0.2 && peak < 6.0, "mean {mean}, peak {peak}");
}

/// A real MinSegMega's encoder and motion sensor for 5 s, with the motor off: only inputs are set up, so
/// the motor's pins are never driven. The port is in MINSEG_PORT (e.g. COM16):
/// `cargo test --release --test arduino minseg_sensors -- --ignored --nocapture`.
#[test]
#[ignore = "needs a real MinSegMega"]
fn minseg_sensors() {
    use kinetuslab::arduino::{ImuSignal, IoChan, IoKind, SerialBoard};
    use std::time::{Duration, Instant};
    let port = std::env::var("MINSEG_PORT").expect("set MINSEG_PORT to the MinSeg's port, e.g. COM16");
    let mut b = SerialBoard::open(&port).unwrap();
    let enc = IoChan { kind: IoKind::Encoder, pin: 19, pin2: 18 };
    let mut ch = vec![enc];
    ch.extend(ImuSignal::ALL.map(|s| IoChan { kind: IoKind::Imu, pin: s as u8, pin2: 0 }));
    let imu = b.configure(&ch);
    println!("{}: encoder and motion sensor: {imu:?}", b.describe());
    if imu.is_err() {
        println!("the encoder alone: {:?}", b.configure(&[enc]));
    }
    let (mut rows, mut ms, t0) = (vec![], vec![], Instant::now());
    for k in 0..500 {
        std::thread::sleep((t0 + Duration::from_millis(10 * k)).saturating_duration_since(Instant::now()));
        let a = Instant::now();
        rows.push(b.read().unwrap());
        ms.push(a.elapsed().as_secs_f64() * 1e3);
    }
    b.stop();
    ms.sort_by(f64::total_cmp);
    println!("{} reads in {:.2} s, one takes {:.2} ms (median), {:.2} ms at most", rows.len(), t0.elapsed().as_secs_f64(), ms[250], ms[499]);
    let col = |i: usize, k: f64| rows.iter().map(|r| f64::from(r[i]) * k).collect::<Vec<_>>();
    let c = col(0, 1.0);
    println!("counts: {} at the start, {} at the end", c[0], c[499]);
    let mut g2 = 0.0;
    for (i, s) in ImuSignal::ALL.into_iter().enumerate().take(rows[0].len() - 1) {
        let v = col(i + 1, s.scale());
        let mean = v.iter().sum::<f64>() / 500.0;
        let sd = (v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / 500.0).sqrt();
        let (lo, hi) = v.iter().fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(*x), b.max(*x)));
        g2 += if s.is_gyro() { 0.0 } else { mean * mean };
        println!("{:15} mean {mean:8.4}  sd {sd:.4}  {lo:.3} … {hi:.3} {}", s.label(), s.unit());
    }
    println!("size of the mean acceleration: {:.3} m/s² (at rest: 9.81)", g2.sqrt());
}

/// A MinSegMega on its wheels, from its equations of motion (written apart from the example's MuJoCo model):
/// φ the wheel's and θ the body's angle, T the motor's torque between them, the wheel rolling without slip.
#[derive(Clone, Copy)]
struct Robot {
    r: f64, mw: f64, m: f64, l: f64, i: f64,
    /// inertia of the motor's rotor at the wheel, Coulomb friction, motor constants
    jm: f64, fc: f64, kt: f64, kb: f64, res: f64,
    /// the angle θ at which it balances (batteries behind the board)
    lean: f64,
    phi: f64, w: f64, th: f64, q: f64, wd: f64, qd: f64,
}

impl Robot {
    fn new(tilt_deg: f64) -> Robot {
        let [r, mw, ..] = scape::MINSEG_BODY;
        let [kt, kb, res] = scape::MINSEG_MOTOR;
        let mut o = Robot { r, mw, m: 0.0, l: 0.0, i: 0.0, jm: scape::MINSEG_ROTOR, fc: scape::MINSEG_FRICTION, kt, kb, res, lean: 0.0, phi: 0.0, w: 0.0,
                            th: tilt_deg.to_radians(), q: 0.0, wd: 0.0, qd: 0.0 };
        o.batteries(scape::MINSEG_BATTERY.0, scape::MINSEG_BATTERY.1);
        o
    }
    /// Fit batteries of mass mb at the height hb: the mass, centre of mass and inertia of body and batteries.
    fn batteries(&mut self, mb: f64, hb: f64) {
        let [_, _, m, l, i] = scape::MINSEG_BODY;
        let [x, _, z] = scape::MINSEG_BATTERY.2;
        self.m = m + mb;
        self.l = (m * l + mb * hb) / self.m;
        self.i = i + m * (l - self.l).powi(2) + mb * (hb - self.l).powi(2) + mb * (x * x + z * z) / 12.0;
    }
    /// One step h with the voltage v and a push f [N] at the height hf above the axle.
    fn step(&mut self, v: f64, f: f64, hf: f64, h: f64) {
        let a = (self.m + 1.5 * self.mw) * self.r * self.r + self.jm;
        let c = self.i + self.m * self.l * self.l + self.jm;
        let ml = self.m * self.l;
        // the centre of mass stands above the axle at θ = lean
        let (sin, cos) = (self.th - self.lean).sin_cos();
        let b = ml * self.r * cos - self.jm;
        let rel = self.w - self.q;
        let t = self.kt / self.res * (v - self.kb * rel) - self.fc * (rel / 0.05).tanh();
        let f1 = t + ml * self.r * sin * self.q * self.q + f * self.r;
        let f2 = -t + ml * 9.81 * sin + f * hf * cos;
        let det = a * c - b * b;
        self.wd = (c * f1 - b * f2) / det;
        self.qd = (a * f2 - b * f1) / det;
        self.w += h * self.wd;
        self.q += h * self.qd;
        self.phi += h * self.w;
        self.th += h * self.q;
        // lying on the floor
        if self.th.abs() > 1.5 {
            self.th = 1.5 * self.th.signum();
            (self.q, self.qd) = (0.0, 0.0);
        }
    }
}

/// The robot behind the pins: volts act 8 ms after the sample; the sensor has its 42 Hz filter, noise and a
/// gyro offset; `sign` −1: the motor and its encoder turn the other way round, as on the robot the example is
/// set for (dir = −1).
struct RobotBoard {
    robot: Robot,
    sign: f64, bias: f64, counts: f64, push: f64,
    /// held in the air at its first tilt, the wheels free
    held: bool,
    /// what the motor really gets at full duty [V]
    supply: f64,
    chans: Vec<kinetuslab::arduino::IoChan>,
    t: f64, volts: f64, next: f64, gyro: f64, acc: f64, seed: u32,
    stopped: bool, max_tilt: f64, late_tilt: f64, writes: usize,
    /// after 15 s: the sum of the squared duties, the samples at full duty, the samples
    late: (f64, usize, usize),
}

impl RobotBoard {
    fn new(robot: Robot) -> RobotBoard {
        RobotBoard { acc: 9.81 * robot.th.sin(), robot, sign: -1.0, held: false, supply: 4.9, bias: -0.053, counts: 720.0, push: 0.0, chans: vec![], t: 0.0, volts: 0.0,
                     next: 0.0, gyro: 0.0, seed: 7, stopped: false, max_tilt: 0.0, late_tilt: 0.0, writes: 0, late: (0.0, 0, 0) }
    }
    /// After 15 s: the rms of the voltage asked for [V] (Motor1 at `told` V), and the share of samples at the limit.
    fn effort(&self, told: f64) -> (f64, f64) {
        let n = self.late.2.max(1) as f64;
        ((self.late.0 / n).sqrt() * told, self.late.1 as f64 / n)
    }
    /// noise between −1 and 1
    fn noise(&mut self) -> f64 {
        self.seed = self.seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        f64::from(self.seed >> 8) / f64::from(1u32 << 23) - 1.0
    }
}

impl Board for RobotBoard {
    fn configure(&mut self, chans: &[kinetuslab::arduino::IoChan]) -> Result<(), String> {
        self.chans = chans.to_vec();
        Ok(())
    }
    fn read(&mut self) -> Result<Vec<i32>, String> {
        use kinetuslab::arduino::{ImuSignal, IoKind};
        let h = 2.5e-4;
        for k in 0..40 {
            let v = if k < 32 { self.volts } else { self.next };
            let f = if (10.0..10.05).contains(&self.t) { self.push } else { 0.0 };
            if self.held {
                let r = &mut self.robot;
                let t = r.kt / r.res * (v - r.kb * r.w) - r.fc * (r.w / 0.05).tanh();
                r.w += h * t / (0.5 * r.mw * r.r * r.r + r.jm);
                r.phi += h * r.w;
            } else {
                self.robot.step(v, f, 0.15, h);
            }
            let r = self.robot;
            let lp = h * 2.0 * std::f64::consts::PI * 42.0;
            self.gyro += lp * (r.q - self.gyro);
            // the sensor 5 cm above the axle, on the axis that is level when the robot stands
            self.acc += lp * (9.81 * r.th.sin() - r.r * r.wd * r.th.cos() - 0.05 * r.qd - self.acc);
            self.t += h;
            self.max_tilt = self.max_tilt.max((r.th - r.lean).abs());
            if self.t > 15.0 { self.late_tilt = self.late_tilt.max((r.th - r.lean).abs()); }
        }
        self.volts = self.next;
        let (ng, na) = (0.01 * self.noise(), 0.08 * self.noise());
        let rel = self.sign * (self.robot.phi - self.robot.th);
        let (gyro, acc) = (self.gyro + self.bias + ng, self.acc + na);
        Ok(self.chans.iter().filter(|c| c.kind.is_input()).map(|c| match c.kind {
            IoKind::Encoder => (rel * self.counts / (2.0 * std::f64::consts::PI)).floor() as i32,
            IoKind::Imu if c.pin == ImuSignal::GyroX as u8 => (gyro / ImuSignal::GyroX.scale()).round() as i32,
            IoKind::Imu if c.pin == ImuSignal::AccZ as u8 => (acc / ImuSignal::AccZ.scale()).round() as i32,
            _ => 0,
        }).collect())
    }
    fn write(&mut self, values: &[i16]) -> Result<(), String> {
        self.next = self.sign * f64::from(values[0]) / 255.0 * self.supply;
        self.writes += 1;
        if self.t > 15.0 {
            self.late.0 += (f64::from(values[0]) / 255.0).powi(2);
            self.late.1 += usize::from(values[0].abs() >= 250);
            self.late.2 += 1;
        }
        Ok(())
    }
    fn stop(&mut self) {
        self.stopped = true;
    }
    fn describe(&self) -> String {
        "a pretend MinSegMega".into()
    }
}

fn balance(d: &Diagram, b: &mut RobotBoard) -> scape::SimOut {
    let mut hw = HwRun { board: b, real_time: false, live: None };
    d.simulate_hw("minseg", &AtomicBool::new(false), &AtomicU32::new(0), &mut hw).unwrap_or_else(|e| panic!("{e:?}"))
}

fn set_param(d: &mut Diagram, name: &str, v: f64) {
    d.params.iter_mut().find(|p| p.name == name).unwrap().value = v;
}

/// The balancing example keeps the robot up for its 20 s, also when the robot differs from the design's by
/// 25 to 30 %, the gyro's offset is 0.01 rad/s off and it is tapped (0.3 N for 50 ms) at t = 10 s. It must
/// stand calmly: little voltage and never at the limit once the tap is over, not shaking from limit to limit.
/// The motor is the maker's, with its rotor's inertia: without that these tests passed gains that fell on the real robot.
#[test]
fn the_minseg_balances() {
    type Change = (&'static str, fn(&mut Robot));
    let robots: [Change; 18] = [
        ("light rotor", |r| r.jm *= 0.7), ("heavy rotor", |r| r.jm *= 1.4),
        ("nominal", |_| {}), ("lighter", |r| r.m *= 0.75), ("heavier", |r| r.m *= 1.3), ("lower", |r| r.l *= 0.75), ("higher", |r| r.l *= 1.3),
        ("small wheels", |r| r.r *= 0.8), ("large wheels", |r| r.r *= 1.6), ("weak motor", |r| r.kt *= 0.75), ("strong motor", |r| r.kt *= 1.3),
        ("fast motor", |r| r.kb *= 0.75), ("no friction", |r| r.fc = 0.0), ("more friction", |r| r.fc = 0.02),
        ("no batteries", |r| r.batteries(0.0, 0.0)), ("heavy batteries", |r| r.batteries(0.25, 0.12)), ("low batteries", |r| r.batteries(0.16, 0.04)),
        ("light batteries", |r| r.batteries(0.09, 0.09))];
    let d = scape::minseg_balance();
    let mut bad = vec![];
    for (name, change) in robots {
        for (deg, bias, push) in [(2.0, -0.053, 0.3), (-2.0, -0.043, 0.3), (3.0, -0.063, -0.3)] {
            let mut r = Robot::new(deg);
            change(&mut r);
            let mut b = RobotBoard::new(r);
            (b.bias, b.push) = (bias, push);
            let out = balance(&d, &mut b);
            let roll = b.robot.r * b.robot.phi;
            eprintln!("{name:14} from {deg:4}°: largest tilt {:.3}, after 15 s {:.3} rad, {:.2} V rms, {:.0} % at the limit, at the end {roll:.3} m {:?}",
                      b.max_tilt, b.late_tilt, b.effort(4.9).0, 100.0 * b.effort(4.9).1, out.stopped_by);
            if out.stopped_at.is_some() || b.late_tilt > 0.05 || b.effort(4.9).0 > 1.2 || b.effort(4.9).1 > 0.0 { bad.push(format!("{name} {deg}°")); }
        }
    }
    assert!(bad.is_empty(), "{bad:?}");
}

/// The gains of 1.0.0-beta.8, found without the rotor's inertia: with it the robot does not stand calmly, and
/// on the real robot they fell. A model or test robot that lets them pass is too kind.
#[test]
fn gains_found_without_the_rotor_fail() {
    let mut d = scape::minseg_balance();
    for b in d.blocks.iter_mut() {
        if let BKind::StateFeedback { k, nbar } = &mut b.kind { (*k, *nbar) = (vec![-0.34, -1.0, -105.0, -1.6], -0.34); }
    }
    for (jm, calm) in [(1e-5, true), (scape::MINSEG_ROTOR, false)] {
        for deg in [2.0, -2.0, 3.0] {
            let mut b = RobotBoard::new(Robot { jm, ..Robot::new(deg) });
            b.push = 0.3;
            let out = balance(&d, &mut b);
            eprintln!("rotor {jm}, from {deg}°: after 15 s {:.3} rad, {:.2} V rms, {:?}", b.late_tilt, b.effort(4.9).0, out.stopped_by);
            assert_eq!(out.stopped_at.is_none() && b.effort(4.9).0 < 1.2, calm);
        }
    }
}

/// Batteries behind the board: the robot balances leaning 0.1 rad. With `lean` set (here 0.02 rad wrong) it
/// stands, without it it falls. A motor that gets more than Motor1 says shakes, but the robot stays up;
/// with the right supply it stands still.
#[test]
fn the_minseg_balances_with_its_batteries_behind_the_board() {
    let run = |lean: f64, set: f64, supply: f64, told: f64, dir: f64| {
        let mut d = scape::minseg_balance();
        for b in d.blocks.iter_mut() {
            if let BKind::ArduinoMotor { supply, .. } = &mut b.kind { *supply = told; }
        }
        set_param(&mut d, "dir", dir);
        set_param(&mut d, "lean", set * dir);
        let mut r = Robot::new((lean + 0.02).to_degrees());
        r.lean = lean;
        let mut b = RobotBoard::new(r);
        (b.supply, b.push, b.sign) = (supply, 0.3, dir);
        let out = balance(&d, &mut b);
        eprintln!("balances at {lean}, lean set to {set}, {supply} V (Motor1: {told} V), dir {dir}: largest tilt {:.3}, after 15 s {:.3}, {:.2} V rms, {:?}", b.max_tilt,
                  b.late_tilt, b.effort(told).0, out.stopped_by);
        // a calm robot, or only one that stands
        if supply == told && (b.effort(told).0 > 1.2 || b.effort(told).1 > 0.0) { return f64::MAX; }
        if out.stopped_at.is_none() { b.late_tilt } else { f64::MAX }
    };
    for (supply, told, most) in [(4.9, 4.9, 0.05), (9.0, 9.0, 0.05), (7.5, 4.9, 0.3), (9.0, 4.9, 0.3)] {
        for dir in [1.0, -1.0] {
            for (lean, set) in [(0.1, 0.08), (-0.1, -0.12)] {
                let t = run(lean, set, supply, told, dir);
                assert!(t < most, "{t}");
            }
        }
    }
    assert_eq!(run(0.1, 0.0, 4.9, 4.9, 1.0), f64::MAX);
}

/// A motor wired the other way round balances with the other dir; with the wrong dir, and lying on the floor, the
/// run ends by itself with the outputs off.
#[test]
fn the_minseg_stops_when_it_falls() {
    let mut d = scape::minseg_balance();
    let mut b = RobotBoard::new(Robot::new(2.0));
    b.sign = 1.0;
    let out = balance(&d, &mut b);
    eprintln!("wrong dir: {:?} at {:?} s", out.stopped_by, out.stopped_at);
    assert!(out.stopped_by.as_deref().is_some_and(|s| s.starts_with("Fallen")) && b.stopped && out.stopped_at.unwrap() < 2.0);
    // no write after the sample that stopped the run
    assert!(b.writes as f64 <= (out.stopped_at.unwrap() / 0.01).ceil() + 1.0);

    set_param(&mut d, "dir", 1.0);
    let mut b = RobotBoard::new(Robot::new(2.0));
    b.sign = 1.0;
    let out = balance(&d, &mut b);
    assert!(out.stopped_at.is_none() && b.late_tilt < 0.12, "{:?}, {}", out.stopped_by, b.late_tilt);

    let mut b = RobotBoard::new(Robot::new(85.0));
    let out = balance(&scape::minseg_balance(), &mut b);
    eprintln!("lying down: {:?} at {:?} s", out.stopped_by, out.stopped_at);
    assert!(out.stopped_by.is_some() && out.stopped_at.unwrap() < 0.5);
}

/// The card's way to find dir: held in the air leaning 20°, the wheels turn towards the lean with the right
/// dir and away from it with the wrong one, and TooFar ends the run.
#[test]
fn the_minseg_direction_check_works() {
    for deg in [20.0, -20.0] {
        for sign in [1.0, -1.0] {
            let mut b = RobotBoard::new(Robot::new(deg));
            (b.held, b.sign, b.bias) = (true, sign, -0.043);
            let out = balance(&scape::minseg_balance(), &mut b);
            eprintln!("leaning {deg}°, motor sign {sign}: wheel {:.1} rad, {:?} at {:?} s", b.robot.phi, out.stopped_by, out.stopped_at);
            assert!(out.stopped_by.as_deref().is_some_and(|s| s.starts_with("TooFar")));
            // the example's dir is −1
            assert!(b.robot.phi * deg * sign < 0.0);
        }
    }
}

/// What the card of the simulated example says about the rotor's inertia.
#[test]
fn the_rotor_changes_the_simulated_minseg() {
    let run = |rotor: f64, k: [f64; 4]| {
        let mut d = scape::minseg_balance_sim();
        set_param(&mut d, "rotor", rotor);
        fn gains(d: &mut Diagram, g: [f64; 4]) {
            for b in d.blocks.iter_mut() {
                if let BKind::StateFeedback { k, nbar } = &mut b.kind { (*k, *nbar) = (g.to_vec(), g[0]); }
            }
        }
        gains(&mut d, k);
        let out = d.simulate("minseg").unwrap_or_else(|e| panic!("{e:?}"));
        let v = &out.scopes.iter().find(|x| x.name == "Voltage").unwrap().traces[0].2;
        let late = &v[v.len() * 9 / 10..];
        let rms = (late.iter().map(|x| x * x).sum::<f64>() / late.len() as f64).sqrt();
        eprintln!("SIM rotor {rotor}, K {k:?}: {rms:.3} V rms at the end, {:?} at {:?} s, {:?}", out.stopped_by, out.stopped_at, out.warnings.iter().map(|w| w.msg.clone()).collect::<Vec<_>>());
        (rms, out.stopped_at.is_some())
    };
    let old = [-0.34, -1.0, -105.0, -1.6];
    for rotor in [0.0003, scape::MINSEG_ROTOR, 0.002] {
        let (rms, fell) = run(rotor, scape::MINSEG_K);
        assert!(rms < 0.1 && !fell);
    }
    let (rms, fell) = run(0.0001, old);
    assert!(rms < 0.1 && !fell);
    let (rms, _) = run(scape::MINSEG_ROTOR, old);
    assert!(rms > 3.0);
}

/// The simulated example against the equations of motion above, with the same feedback on the true states.
#[test]
fn the_simulated_minseg_follows_its_equations() {
    let d = scape::minseg_balance_sim();
    let out = d.simulate("minseg").unwrap_or_else(|e| panic!("{e:?}"));
    assert!(out.warnings.is_empty() && out.stopped_at.is_none(), "{:?} {:?}", out.warnings, out.stopped_by);
    let get = |s: &str, i: usize| out.scopes.iter().find(|x| x.name == s).unwrap().traces[i].2.clone();
    let (tilt, wheel, volts) = (get("TiltAngle", 0), get("Wheel", 1), get("Voltage", 0));
    let mut r = Robot { fc: 0.0, ..Robot::new(3.0) };
    let (mut e_t, mut e_w) = (0.0f64, 0.0f64);
    let k = scape::MINSEG_K;
    // the speed filter s·50²/(s + 50)² as two lags, exact for the angle held over a step
    let (mut f1, mut f2, e) = (0.0f64, 0.0f64, (-50.0 * d.timestep).exp());
    for (i, &t) in out.t.iter().enumerate() {
        e_t = e_t.max((tilt[i] - r.th).abs());
        e_w = e_w.max((wheel[i] - (r.phi - r.th)).abs());
        let goal = if t >= 2.0 { 5.0 } else { 0.0 };
        let p = r.phi - r.th;
        let v = -(k[0] * (p - goal) + k[1] * 50.0 * (f1 - f2) + k[2] * r.th + k[3] * r.q);
        (f1, f2) = (p + (f1 - p) * e, p + (f2 - p + 50.0 * d.timestep * (f1 - p)) * e);
        r.step(v.clamp(-4.9, 4.9), if (6.0..6.05).contains(&(t + 1e-9)) { 0.3 } else { 0.0 }, r.l, d.timestep);
    }
    let at = |t: f64| out.t.iter().position(|x| *x >= t).unwrap();
    let peak = |a: f64, b: f64, y: &[f64]| y[at(a)..at(b)].iter().fold(0.0f64, |m, v| m.max(v.abs()));
    eprintln!("largest difference: tilt {e_t:.5} rad, wheel {e_w:.4} rad; wheel {:.3} at 5.9 s, {:.3} at the end; tilt {:.4} at the end, \
               after the tap {:.3}; volts up to {:.2}; lowest wheel angle after the step {:.3}", wheel[at(5.9)], wheel.last().unwrap(), tilt.last().unwrap(),
              peak(6.0, 8.0, &tilt), peak(0.0, 9.9, &volts), wheel[at(2.0)..at(4.0)].iter().cloned().fold(f64::MAX, f64::min) - wheel[at(2.0)]);
    // calm before the step, before the tap and at the end: no shaking from limit to limit
    for (a, b) in [(1.5, 1.99), (5.5, 5.99), (9.0, 9.99)] {
        let v = &volts[at(a)..at(b)];
        let rms = (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt();
        let jumps = v.windows(2).filter(|w| w[0] * w[1] < 0.0).count();
        eprintln!("{a} … {b} s: {rms:.3} V rms, {jumps} sign changes");
        assert!(rms < 0.6 && jumps < 5, "{a} s: {rms} V rms, {jumps} sign changes");
    }
    assert!(e_t < 0.004 && e_w < 0.1, "tilt {e_t}, wheel {e_w}");
    // most of the way before the tap, and there at the end
    assert!((wheel[at(5.9)] - 5.0).abs() < 1.0 && (wheel.last().unwrap() - 5.0).abs() < 0.1 && tilt.last().unwrap().abs() < 0.01);
}
