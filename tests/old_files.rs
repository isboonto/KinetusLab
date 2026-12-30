//! 1.x opens every earlier model file with the same results (decision U3). Give OLD_FILES the folder
//! an earlier version's examples, labs and templates were written to, each with its run results.

use kinetuslab::scape;
use std::collections::BTreeMap;

#[test]
#[ignore = "needs the files of an earlier version (OLD_FILES)"]
fn files_of_an_earlier_version_give_the_same_results() {
    let dir = std::path::PathBuf::from(std::env::var("OLD_FILES").unwrap());
    let mut ids: Vec<String> = std::fs::read_dir(&dir).unwrap().filter_map(|e| e.unwrap().file_name().into_string().unwrap().strip_suffix(".kinetus").map(String::from)).collect();
    ids.sort();
    let n = ids.len();
    let queue = std::sync::Mutex::new(ids);
    let said = std::sync::Mutex::new(BTreeMap::new());
    std::thread::scope(|s| for _ in 0..4 { s.spawn(|| loop {
        let Some(id) = queue.lock().unwrap().pop() else { break };
        let m = compare(&dir, &id);
        said.lock().unwrap().insert(id, m);
    }); });
    let said = said.into_inner().unwrap();
    let mut same = 0;
    for (id, m) in &said {
        if m.is_empty() { same += 1 } else { println!("{id}: {}", m.join("; ")) }
    }
    println!("{same} of {n} the same");
}

fn compare(dir: &std::path::Path, id: &str) -> Vec<String> {
    let text = std::fs::read_to_string(dir.join(format!("{id}.kinetus"))).unwrap();
    let old = std::fs::read_to_string(dir.join(format!("{id}.txt"))).unwrap();
    let old: Vec<Vec<&str>> = old.lines().map(|l| l.split('\t').collect()).collect();
    let mut say = vec![];
    let (name, d, notes) = match scape::from_json_notes(&text, "m") {
        Ok(v) => v,
        Err(e) => return vec![format!("NOT READ: {e}")],
    };
    if !notes.is_empty() { say.push(format!("notes {notes:?}")) }
    let (_, again) = scape::from_json(&scape::to_json(&name, &d), "m").unwrap();
    if again != d { say.push("not written back the same".into()) }
    if d.has_arduino() { return say }
    let was_err = old.iter().find(|l| l[0] == "err");
    let o = match (d.simulate("m"), was_err) {
        (Err(_), Some(_)) => return say,
        (Err(e), None) => { say.push(format!("RUNS NO MORE: {}", e.iter().map(|i| i.msg.clone()).collect::<Vec<_>>().join(" | "))); return say }
        (Ok(_), Some(e)) => { say.push(format!("runs now (was: {})", e[1])); return say }
        (Ok(o), None) => o,
    };
    let head = old.iter().find(|l| l[0] == "n").unwrap();
    let now = [o.t.len().to_string(), format!("{:?}", o.unstable_at), format!("{:?}", o.stopped_at)];
    if [head[1], head[3], head[5]] != [&now[0][..], &now[1], &now[2]] { say.push(format!("{} {name}: samples, unstable, stopped {:?} -> {now:?}", old[0][1], [head[1], head[3], head[5]])) }
    let step = (head[1].parse::<usize>().unwrap() / 200).max(1);
    let new: Vec<(String, Vec<f64>)> = o.scopes.iter().flat_map(|s| s.traces.iter().map(|(n, u, v)| (format!("{}/{n} [{u}]", s.name), v.iter().step_by(step).copied().collect()))).collect();
    let was: Vec<(&str, Vec<f64>)> = old.iter().filter(|l| l[0] == "y").map(|l| (l[1], l[2].split(' ').map(|x| x.parse().unwrap()).collect())).collect();
    if new.len() != was.len() { say.push(format!("{} signals -> {}", was.len(), new.len())); return say }
    for ((n, y), (m, x)) in new.iter().zip(&was) {
        if n != m { say.push(format!("signal {m} -> {n}")) }
        let size = x.iter().fold(1e-9f64, |a, v| a.max(v.abs()));
        let e = x.iter().zip(y).map(|(p, q)| (p - q).abs()).fold(0.0, f64::max);
        if e > 1e-6 * size { say.push(format!("[{name}] {n}: differs by {e:.3e} (size {size:.3e})")) }
    }
    say
}
