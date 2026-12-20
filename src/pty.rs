//! A program in a Windows pseudo-console (ConPTY): it runs as in a terminal window, and its output comes
//! here as text and escape codes ([`crate::term`] reads them). Windows 10 1809 or newer.

pub enum Event {
    Output(Vec<u8>),
    /// the program ended, with this exit code
    Exit(u32),
}

#[cfg(windows)]
pub use win::Pty;

#[cfg(not(windows))]
pub struct Pty;
#[cfg(not(windows))]
impl Pty {
    pub fn spawn(_: &std::process::Command, _: (usize, usize), _: impl Fn(Event) + Send + Clone + 'static) -> std::io::Result<Pty> {
        Err(std::io::Error::other("the terminal needs Windows 10 or 11"))
    }
    pub fn write(&self, _: &[u8]) {}
    pub fn resize(&self, _: usize, _: usize) {}
}

/// One argument of a Windows command line, quoted as C programs (and Julia) read it.
#[cfg(windows)]
fn quote(a: &str) -> String {
    if !a.is_empty() && !a.contains([' ', '\t', '"', '\n']) {
        return a.to_string();
    }
    let mut s = String::from("\"");
    let mut slashes = 0;
    for c in a.chars() {
        match c {
            '\\' => slashes += 1,
            '"' => {
                s.push_str(&"\\".repeat(slashes + 1));
                slashes = 0;
            }
            _ => slashes = 0,
        }
        s.push(c);
    }
    s.push_str(&"\\".repeat(slashes));
    s.push('"');
    s
}

#[cfg(windows)]
mod win {
    use super::{Event, quote};
    use std::ffi::{OsStr, OsString, c_void};
    use std::io::{Error, Read, Result, Write};
    use std::os::windows::ffi::OsStrExt;
    use std::os::windows::io::{AsRawHandle, FromRawHandle, OwnedHandle, RawHandle as Handle};
    use std::process::Command;
    use std::sync::mpsc::{Sender, channel};

    #[repr(C)]
    struct StartupInfoEx {
        cb: u32,
        reserved: *mut u16,
        desktop: *mut u16,
        title: *mut u16,
        place: [u32; 4],
        chars_fill: [u32; 3],
        flags: u32,
        show: u16,
        cb_reserved2: u16,
        reserved2: *mut u8,
        std: [Handle; 3],
        attributes: *mut c_void,
    }
    #[repr(C)]
    struct ProcessInfo {
        process: Handle,
        thread: Handle,
        pid: u32,
        tid: u32,
    }
    unsafe extern "system" {
        fn CreatePipe(read: *mut Handle, write: *mut Handle, attr: *const c_void, size: u32) -> i32;
        fn CreatePseudoConsole(size: u32, input: Handle, output: Handle, flags: u32, out: *mut Handle) -> i32;
        fn ResizePseudoConsole(con: Handle, size: u32) -> i32;
        fn ClosePseudoConsole(con: Handle);
        fn InitializeProcThreadAttributeList(list: *mut c_void, n: u32, flags: u32, size: *mut usize) -> i32;
        fn UpdateProcThreadAttribute(list: *mut c_void, flags: u32, attr: usize, value: *const c_void, size: usize,
                                     prev: *mut c_void, ret: *mut usize) -> i32;
        fn DeleteProcThreadAttributeList(list: *mut c_void);
        fn CreateProcessW(app: *const u16, line: *mut u16, pa: *const c_void, ta: *const c_void, inherit: i32, flags: u32,
                          env: *const c_void, dir: *const u16, si: *const StartupInfoEx, pi: *mut ProcessInfo) -> i32;
        fn WaitForSingleObject(h: Handle, ms: u32) -> u32;
        fn GetExitCodeProcess(h: Handle, code: *mut u32) -> i32;
    }

    fn wide(s: &OsStr) -> Vec<u16> {
        s.encode_wide().chain(Some(0)).collect()
    }
    /// a COORD by value: x in the low half, y in the high half
    fn coord(cols: usize, rows: usize) -> u32 {
        cols.clamp(2, 1000) as u32 | (rows.clamp(2, 1000) as u32) << 16
    }
    fn pipe() -> Result<(OwnedHandle, OwnedHandle)> {
        let (mut r, mut w) = (std::ptr::null_mut(), std::ptr::null_mut());
        unsafe {
            if CreatePipe(&mut r, &mut w, std::ptr::null(), 0) == 0 {
                return Err(Error::last_os_error());
            }
            Ok((OwnedHandle::from_raw_handle(r), OwnedHandle::from_raw_handle(w)))
        }
    }
    /// closing waits until the last output is read: not on the window's thread
    fn close(con: usize) {
        std::thread::spawn(move || unsafe { ClosePseudoConsole(con as Handle) });
    }

    pub struct Pty {
        con: usize,
        pid: u32,
        input: Sender<Vec<u8>>,
    }

    impl Pty {
        /// Start `cmd` (its program, arguments, folder and environment) in a pseudo-console of
        /// `(cols, rows)`; `on` gets its output and its end, on other threads.
        pub fn spawn(cmd: &Command, (cols, rows): (usize, usize), on: impl Fn(Event) + Send + Clone + 'static) -> Result<Pty> {
            let (in_r, in_w) = pipe()?;
            let (out_r, out_w) = pipe()?;
            let mut con: Handle = std::ptr::null_mut();
            let hr = unsafe { CreatePseudoConsole(coord(cols, rows), in_r.as_raw_handle(), out_w.as_raw_handle(), 0, &mut con) };
            if hr < 0 {
                return Err(Error::from_raw_os_error(hr & 0xffff));
            }
            // the console has its own copies
            drop((in_r, out_w));
            let started = unsafe { start(cmd, con) };
            let mut out = std::fs::File::from(out_r);
            let on2 = on.clone();
            std::thread::spawn(move || {
                let mut buf = vec![0u8; 65536];
                while let Ok(n @ 1..) = out.read(&mut buf) {
                    on2(Event::Output(buf[..n].to_vec()));
                }
            });
            let pi = started.inspect_err(|_| close(con as usize))?;
            let process = unsafe {
                drop(OwnedHandle::from_raw_handle(pi.thread));
                OwnedHandle::from_raw_handle(pi.process)
            };
            std::thread::spawn(move || {
                let mut code = 0;
                unsafe {
                    WaitForSingleObject(process.as_raw_handle(), u32::MAX);
                    GetExitCodeProcess(process.as_raw_handle(), &mut code);
                }
                // its last words are still on their way through the console
                std::thread::sleep(std::time::Duration::from_millis(150));
                on(Event::Exit(code));
            });
            // writing blocks while the program does not read: not on the window's thread
            let (input, rx) = channel::<Vec<u8>>();
            let mut w = std::fs::File::from(in_w);
            std::thread::spawn(move || {
                for b in rx {
                    if w.write_all(&b).is_err() {
                        break;
                    }
                }
            });
            Ok(Pty { con: con as usize, pid: pi.pid, input })
        }

        pub fn write(&self, b: &[u8]) {
            let _ = self.input.send(b.to_vec());
        }
        pub fn resize(&self, cols: usize, rows: usize) {
            unsafe { ResizePseudoConsole(self.con as Handle, coord(cols, rows)) };
        }
    }

    impl Drop for Pty {
        fn drop(&mut self) {
            crate::julia::kill_pid(self.pid);
            close(self.con);
        }
    }

    unsafe fn start(cmd: &Command, con: Handle) -> Result<ProcessInfo> {
        let mut line = quote(&cmd.get_program().to_string_lossy());
        for a in cmd.get_args() {
            line.push(' ');
            line.push_str(&quote(&a.to_string_lossy()));
        }
        let mut line = wide(OsStr::new(&line));
        // the environment: this program's, with the command's changes (names are case-insensitive)
        let mut env: std::collections::BTreeMap<String, (OsString, OsString)> =
            std::env::vars_os().map(|(k, v)| (k.to_string_lossy().to_uppercase(), (k, v))).collect();
        for (k, v) in cmd.get_envs() {
            let key = k.to_string_lossy().to_uppercase();
            match v {
                Some(v) => env.insert(key, (k.into(), v.into())),
                None => env.remove(&key),
            };
        }
        let mut block: Vec<u16> = vec![];
        for (k, v) in env.values() {
            block.extend(k.encode_wide().chain(Some(b'=' as u16)).chain(v.encode_wide()).chain(Some(0)));
        }
        block.push(0);
        let dir = cmd.get_current_dir().map(|d| wide(d.as_os_str()));
        unsafe {
            let mut size = 0;
            InitializeProcThreadAttributeList(std::ptr::null_mut(), 1, 0, &mut size);
            let mut list = vec![0usize; size.div_ceil(size_of::<usize>())];
            let lp = list.as_mut_ptr() as *mut c_void;
            if InitializeProcThreadAttributeList(lp, 1, 0, &mut size) == 0 {
                return Err(Error::last_os_error());
            }
            const PSEUDOCONSOLE: usize = 0x20016;
            let mut ok = UpdateProcThreadAttribute(lp, 0, PSEUDOCONSOLE, con as *const c_void, size_of::<Handle>(),
                                                   std::ptr::null_mut(), std::ptr::null_mut());
            let mut pi: ProcessInfo = std::mem::zeroed();
            if ok != 0 {
                let mut si: StartupInfoEx = std::mem::zeroed();
                si.cb = size_of::<StartupInfoEx>() as u32;
                // no standard handles of ours: the program uses the pseudo-console's
                si.flags = 0x100; // STARTF_USESTDHANDLES
                si.attributes = lp;
                // EXTENDED_STARTUPINFO_PRESENT | CREATE_UNICODE_ENVIRONMENT
                ok = CreateProcessW(std::ptr::null(), line.as_mut_ptr(), std::ptr::null(), std::ptr::null(), 0, 0x80400,
                                    block.as_ptr() as *const c_void, dir.as_ref().map_or(std::ptr::null(), |d| d.as_ptr()), &si, &mut pi);
            }
            let e = Error::last_os_error();
            DeleteProcThreadAttributeList(lp);
            if ok == 0 { Err(e) } else { Ok(pi) }
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn arguments_are_quoted() {
            for (a, q) in [("a", "a"), ("", "\"\""), ("a b", "\"a b\""), (r"C:\x y\", r#""C:\x y\\""#), (r#"a"b"#, r#""a\"b""#)] {
                assert_eq!(quote(a), q);
            }
        }

        /// A real program: it gets its arguments, environment and typed text, and its end is told.
        #[test]
        fn a_program_runs_in_the_pseudo_console() {
            let mut cmd = Command::new("cmd.exe");
            cmd.args(["/d", "/q", "/k", "prompt $$"]).env("KL_PTY_TEST", "θ is 7").current_dir(std::env::temp_dir());
            let (tx, rx) = channel();
            let p = Pty::spawn(&cmd, (80, 20), move |e| { let _ = tx.send(e); }).unwrap();
            p.write(b"echo [%KL_PTY_TEST%]\r");
            p.write(b"exit 3\r");
            let mut t = crate::term::Term::new(80, 20);
            let code = loop {
                match rx.recv_timeout(std::time::Duration::from_secs(20)).expect("the program ends") {
                    Event::Output(b) => {
                        t.feed(&b);
                        let r = std::mem::take(&mut t.reply);
                        if !r.is_empty() {
                            p.write(&r);
                        }
                    }
                    Event::Exit(c) => break c,
                }
            };
            let text = t.lines_from(0).join("\n");
            assert!(text.contains("[θ is 7]"), "{text}");
            assert_eq!(code, 3);
        }
    }
}
