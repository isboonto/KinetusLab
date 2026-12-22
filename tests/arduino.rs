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
