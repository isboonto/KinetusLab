//! CSV export with a `#` header that says how the data was made (F142): app and MuJoCo version, model
//! and the SHA-1 of its MJCF, physics step h, controller sample time Ts, integrator, how often samples
//! were recorded, and the date in UTC; for a Model Builder run also the SHA-1 of the diagram and the
//! run's label; then a `columns:` line. The format is KinetusLab.jl's `write_csv` header (F194): the
//! same date, number and integrator spellings. MATLAB (`readtable(f, 'CommentStyle', '#')`), pandas
//! (`read_csv(f, comment='#')`) and Julia (`readdlm(f, ','; header = true, comments = true)`) skip it.

use std::time::{SystemTime, UNIX_EPOCH};

/// What the header says about a run.
#[derive(Clone, Debug, Default)]
pub struct RunMeta {
    /// the model's name
    pub model: String,
    /// its MJCF text (hashed)
    pub xml: String,
    /// physics time step [s]
    pub h: f64,
    /// the controller's sample time [s], when there is a controller
    pub ts: Option<f64>,
    pub integrator: String,
    /// "every step", "every 5 steps", …
    pub record: String,
    /// anything else worth one more `#` line (e.g. the page)
    pub note: Option<String>,
    /// the Model Builder diagram's `.kinetus` text (hashed: the signal blocks are not in the MJCF)
    pub diagram: Option<String>,
    /// the run's label ("run 2 · Kd: k 0 → 0.05")
    pub label: Option<String>,
    /// what the columns are (the `# columns:` line)
    pub columns: Option<String>,
}

/// The integrator as the app shows it and both CSV headers write it ("RK4", "implicitfast").
pub fn integrator_text(s: &str) -> String {
    match s {
        "rk4" | "RK4" => "RK4".into(),
        "euler" | "Euler" => "Euler".into(),
        o => o.to_string(),
    }
}

/// A number with the shortest digits that read back exactly (Julia's `repr`): 0.001, 1.0e-7 → "1e-7",
/// "Inf", "-Inf", "NaN".
pub fn fmt_num(v: f64) -> String {
    if v.is_nan() {
        "NaN".into()
    } else if v.is_infinite() {
        if v > 0.0 { "Inf".into() } else { "-Inf".into() }
    } else {
        format!("{v:?}")
    }
}

impl RunMeta {
    /// The `#` lines (with "# " and a trailing newline each).
    pub fn header(&self) -> String {
        let ts = self.ts.map(|t| format!(" · Ts = {} s", fmt_num(t))).unwrap_or_default();
        let mut s = format!("# KinetusLab {} (MuJoCo {}) · model {} (sha1 {}) · h = {} s{ts} · integrator {} · record {} · {}\n",
                            env!("CARGO_PKG_VERSION"), crate::mj::version(), self.model, sha1_hex(self.xml.as_bytes()),
                            fmt_num(self.h), integrator_text(&self.integrator), self.record, now_utc());
        if let Some(d) = &self.diagram {
            s += &format!("# diagram {}.kinetus (sha1 {})\n", self.model, sha1_hex(d.as_bytes()));
        }
        if let Some(l) = &self.label {
            s += &format!("# run: {}\n", l.replace('\n', " "));
        }
        if let Some(n) = &self.note {
            s += &format!("# {}\n", n.replace('\n', " "));
        }
        if let Some(c) = &self.columns {
            s += &format!("# columns: {}\n", c.replace('\n', " "));
        }
        s
    }
}

fn quote(n: &str) -> String {
    if n.contains([',', '"', '\n']) { format!("\"{}\"", n.replace('"', "\"\"")) } else { n.to_string() }
}

/// A CSV file's text: the header lines (if any), the column names, then one row per sample with the
/// shortest digits that read back exactly (columns of different lengths are padded with empty cells).
pub fn csv_text(header: Option<&str>, cols: &[(String, Vec<f64>)]) -> String {
    let mut s = header.unwrap_or("").to_string();
    s += &cols.iter().map(|c| quote(&c.0)).collect::<Vec<_>>().join(",");
    s.push('\n');
    let n = cols.iter().map(|c| c.1.len()).max().unwrap_or(0);
    for i in 0..n {
        let row: Vec<String> = cols.iter().map(|c| c.1.get(i).map(|v| fmt_num(*v)).unwrap_or_default()).collect();
        s += &row.join(",");
        s.push('\n');
    }
    s
}

/// Several runs in one CSV (F194, "Export all kept runs"): a first column `run` with each run's label,
/// then the union of the runs' columns in first-seen order (a column a run lacks is left empty), the
/// runs one after another.
pub fn csv_runs_text(header: Option<&str>, runs: &[(String, Vec<(String, Vec<f64>)>)]) -> String {
    let mut names: Vec<String> = vec![];
    for (_, cols) in runs {
        for (n, _) in cols {
            if !names.contains(n) {
                names.push(n.clone());
            }
        }
    }
    let mut s = header.unwrap_or("").to_string();
    s += "run,";
    s += &names.iter().map(|n| quote(n)).collect::<Vec<_>>().join(",");
    s.push('\n');
    for (label, cols) in runs {
        let idx: Vec<Option<&Vec<f64>>> = names.iter().map(|n| cols.iter().find(|c| &c.0 == n).map(|c| &c.1)).collect();
        let len = cols.iter().map(|c| c.1.len()).max().unwrap_or(0);
        for i in 0..len {
            s += &quote(label);
            for c in &idx {
                s.push(',');
                if let Some(v) = c.and_then(|c| c.get(i)) {
                    s += &fmt_num(*v);
                }
            }
            s.push('\n');
        }
    }
    s
}

/// The current date and time (UTC), "2026-12-07 14:03 UTC".
pub fn now_utc() -> String {
    let secs = SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs() as i64).unwrap_or(0);
    let (days, rem) = (secs.div_euclid(86_400), secs.rem_euclid(86_400));
    // civil date from days since 1970-01-01 (H. Hinnant's algorithm)
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    format!("{y:04}-{m:02}-{d:02} {:02}:{:02} UTC", rem / 3600, rem % 3600 / 60)
}

/// SHA-1 of `data` as 40 hex digits (FIPS 180-4; for identifying a model file, not for security).
pub fn sha1_hex(data: &[u8]) -> String {
    let mut h: [u32; 5] = [0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0];
    let mut msg = data.to_vec();
    let bits = (data.len() as u64).wrapping_mul(8);
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bits.to_be_bytes());
    for chunk in msg.chunks(64) {
        let mut w = [0u32; 80];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([chunk[4 * i], chunk[4 * i + 1], chunk[4 * i + 2], chunk[4 * i + 3]]);
        }
        for i in 16..80 {
            w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
        }
        let [mut a, mut b, mut c, mut d, mut e] = h;
        for (i, wi) in w.iter().enumerate() {
            let (f, k) = match i {
                0..=19 => ((b & c) | (!b & d), 0x5A827999),
                20..=39 => (b ^ c ^ d, 0x6ED9EBA1),
                40..=59 => ((b & c) | (b & d) | (c & d), 0x8F1BBCDC),
                _ => (b ^ c ^ d, 0xCA62C1D6),
            };
            let t = a.rotate_left(5).wrapping_add(f).wrapping_add(e).wrapping_add(k).wrapping_add(*wi);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = t;
        }
        for (x, y) in h.iter_mut().zip([a, b, c, d, e]) {
            *x = x.wrapping_add(y);
        }
    }
    h.iter().map(|x| format!("{x:08x}")).collect()
}
