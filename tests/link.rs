//! The Julia link's server: parsing, answers, and a FRAME that is not answered.

use std::io::{BufRead, BufReader, Write};
use std::net::TcpStream;
use std::time::{Duration, Instant};

use kinetuslab::link::{Dash, LinkCmd, LinkServer, SeriesStyle, parse};

#[test]
fn parses_commands() {
    assert_eq!(parse("HELLO"), Ok(LinkCmd::Hello));
    assert_eq!(parse("LOAD furuta\tC:/m/furuta.xml"),
               Ok(LinkCmd::Load { name: "furuta".into(), path: "C:/m/furuta.xml".into(), keep: false }));
    // WP25 (F134): keep the Julia page's series
    assert_eq!(parse("LOAD furuta\tC:/m/furuta.xml\tkeep"),
               Ok(LinkCmd::Load { name: "furuta".into(), path: "C:/m/furuta.xml".into(), keep: true }));
    assert_eq!(parse("FRAME 0.5\t1.0 2.0"), Ok(LinkCmd::Frame { t: 0.5, qpos: vec![1.0, 2.0] }));
    assert_eq!(parse("SERIES clear"), Ok(LinkCmd::SeriesClear));
    assert!(matches!(parse("SERIES u\tF1\t0.0 0.1\t3.0 4.0"), Ok(LinkCmd::Series { input: true, .. })));
    assert!(parse("SERIES y\tx\t0.0 0.1\t3.0").is_err(), "lengths differ");
    // WP25 (F135): the optional fifth field styles the series
    match parse("SERIES y\tx (run 2)\t0 1\t3 4\tcolor=#1f77b4;dash=dot;width=2.5;unit=rad;future=1") {
        Ok(LinkCmd::Series { style, name, .. }) => {
            assert_eq!(name, "x (run 2)");
            assert_eq!(style, SeriesStyle { color: Some([0x1f, 0x77, 0xb4]), dash: Dash::Dot, width: Some(2.5), unit: Some("rad".into()) });
        }
        other => panic!("{other:?}"),
    }
    match parse("SERIES u\tF\t0\t1") {
        Ok(LinkCmd::Series { style, .. }) => assert_eq!(style, SeriesStyle::default()),
        other => panic!("{other:?}"),
    }
    assert!(parse("SERIES y\tx\t0\t1\tcolor=blue").is_err(), "colours are #rrggbb");
    assert!(parse("SERIES y\tx\t0\t1\tdash=wavy").is_err());
    assert!(parse("TRAJ 0.0 0.1\t1.0 2.0 3.0").is_err(), "3 values do not fit 2 times");
    assert_eq!(parse("TRAJ 0 1\t1 2 3 4").unwrap(), LinkCmd::Traj { t: vec![0.0, 1.0], qpos: vec![1.0, 2.0, 3.0, 4.0], play: true });
    assert_eq!(parse("TRAJ 0 1\t1 2\tpaused").unwrap(), LinkCmd::Traj { t: vec![0.0, 1.0], qpos: vec![1.0, 2.0], play: false });
    assert_eq!(parse("TIMING"), Ok(LinkCmd::Timing));
    assert_eq!(parse("POLL"), Ok(LinkCmd::Poll));
    assert_eq!(parse("LIVE begin\tq;w\tt"), Ok(LinkCmd::LiveBegin { y: vec!["q".into(), "w".into()], u: vec!["t".into()], p: vec![], yu: vec![], uu: vec![] }));
    assert_eq!(parse("LIVE begin\tq\t\tRef;PID"), Ok(LinkCmd::LiveBegin { y: vec!["q".into()], u: vec![], p: vec!["Ref".into(), "PID".into()], yu: vec![], uu: vec![] }));
    // WP51: units, one per name, empty ones kept in place
    assert_eq!(parse("LIVE begin\tx;th;r\tF\t\tm;;rad\tN"), Ok(LinkCmd::LiveBegin { y: vec!["x".into(), "th".into(), "r".into()],
        u: vec!["F".into()], p: vec![], yu: vec!["m".into(), "".into(), "rad".into()], uu: vec!["N".into()] }));
    let live = parse("LIVE 0 0.1\t1 2 3 4\t5 6").unwrap();
    assert_eq!(live, LinkCmd::Live { t: vec![0.0, 0.1], y: vec![1.0, 2.0, 3.0, 4.0], u: vec![5.0, 6.0], p: vec![] });
    assert_eq!(parse("LIVE 0\t1\t2\t7 8").unwrap(), LinkCmd::Live { t: vec![0.0], y: vec![1.0], u: vec![2.0], p: vec![7.0, 8.0] });
    assert_eq!(parse("LIVE 0\t1\t2\t").unwrap(), LinkCmd::Live { t: vec![0.0], y: vec![1.0], u: vec![2.0], p: vec![] });
    assert!(!live.wants_reply());
    assert!(parse("NOPE").is_err());
}

#[test]
fn show_command() {
    // Julia Editor's program buttons: SHOW <window> (the app checks the name)
    assert!(matches!(parse("SHOW Builder"), Ok(LinkCmd::Show(w)) if w == "builder"));
    assert!(matches!(parse("SHOW main\n"), Ok(LinkCmd::Show(w)) if w == "main"));
    assert!(LinkCmd::Show("editor".into()).wants_reply());
}

#[test]
fn ide_commands() {
    use kinetuslab::gui::ide_link::{IdeCmd, parse};
    assert_eq!(parse("PING"), Ok(None));
    assert_eq!(parse("OPEN C:/x/a b.jl"), Ok(Some(IdeCmd::Open("C:/x/a b.jl".into()))));
    assert_eq!(parse("RUN"), Ok(Some(IdeCmd::Run(None))));
    assert_eq!(parse("RUN C:/x/a.jl"), Ok(Some(IdeCmd::Run(Some("C:/x/a.jl".into())))));
    assert_eq!(parse("STOP"), Ok(Some(IdeCmd::Stop)));
    assert!(parse("OPEN").is_err() && parse("JUMP").is_err());
}

#[test]
fn answers_over_tcp() {
    let server = LinkServer::start(0, || {});
    assert!(server.error.is_none(), "{:?}", server.error);
    let port = server.port;
    let client = std::thread::spawn(move || {
        let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
        let mut r = BufReader::new(s.try_clone().unwrap());
        let mut ask = |line: &str| -> String {
            s.write_all(line.as_bytes()).unwrap();
            if line.starts_with("FRAME") {
                return String::new();
            }
            let mut a = String::new();
            r.read_line(&mut a).unwrap();
            a.trim_end().to_string()
        };
        vec![ask("HELLO\n"), ask("FRAME 0.1\t0.5\n"), ask("BAD\n"), ask("STATUS hi there\n")]
    });
    let t0 = Instant::now();
    let mut seen = vec![];
    while seen.len() < 3 && t0.elapsed() < Duration::from_secs(10) {
        for req in server.poll() {
            seen.push(req.cmd.clone());
            let a = match &req.cmd {
                LinkCmd::Hello => Ok("KinetusLab test".to_string()),
                LinkCmd::Status(s) => Ok(format!("got {s}")),
                _ => Ok(String::new()),
            };
            req.answer(a);
        }
        std::thread::sleep(Duration::from_millis(5));
    }
    let answers = client.join().unwrap();
    assert_eq!(answers[0], "OK KinetusLab test");
    assert!(answers[2].starts_with("ERR unknown command"), "{}", answers[2]);
    assert_eq!(answers[3], "OK got hi there");
    assert_eq!(seen, vec![LinkCmd::Hello, LinkCmd::Frame { t: 0.1, qpos: vec![0.5] }, LinkCmd::Status("hi there".into())]);
}

#[test]
fn control_scripts_for_siso_mimo_and_free_models() {
    use kinetuslab::core::Plant;
    use kinetuslab::gui::tab_julia::control_script;
    use kinetuslab::models::{self, Params};
    let dir = std::env::temp_dir().join("mujoco_lab_scripts_test");
    let _ = std::fs::create_dir_all(&dir);
    for (key, want) in [("msd", "PID(kp"), ("masses", "Decentralized(")] {
        let p = Plant::from_system(models::system(key).unwrap(), &Params::new()).unwrap();
        let s = control_script(&p);
        assert!(s.contains("T, Ts = lab_timing(lab)") && s.contains("animate!(lab, p, ctrl)") && s.contains(want), "{key}:\n{s}");
        std::fs::write(dir.join(format!("control_{key}.jl")), s).unwrap();
    }
    let free = Plant::new(&kinetuslab::scape::pendulum().physics("free").unwrap().xml, "free", None, None, None).unwrap();
    let s = control_script(&free);
    assert!(s.contains("r = animate!(lab, p)\n"), "{s}");
    std::fs::write(dir.join("control_free.jl"), s).unwrap();
}

/// ▶ Run in Julia on the cart-pole controls the pole's angle with the tuned (negative) gains, from a
/// small tilt, not the cart's position.
#[test]
fn cartpole_script_balances_the_pole() {
    use kinetuslab::{core::Plant, gui::tab_julia::control_script, models::{self, Params}};
    let p = Plant::from_system(models::system("cartpole").unwrap(), &Params::new()).unwrap();
    let s = control_script(&p);
    assert!(s.contains("PID(kp = -60.0, ki = -20.0, kd = -8.0, r = r, output = 2, Ts = Ts)") && s.contains("qpos = [0.0, 0.1]"), "{s}");
}
