//! Julia Editor's Command Window: Julia's own REPL in a pseudo-console ([`crate::pty`]), its screen
//! ([`crate::term`]) drawn with egui, and the local socket beside it over which Julia Editor runs files
//! and follows the workspace (`assets/julia_ide_server.jl`).

use super::theme::pal;
use crate::pty::{self, Pty};
use crate::term::{Cell, Col, Style, Term};
use eframe::egui::{self, Color32, Event, FontId, Key, Pos2, Rect, Sense, Stroke, Ui, pos2, vec2};
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::process::Command;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Julia always sees at least this many rows, however low the window is, so it prints a matrix as in
/// an ordinary terminal; the window scrolls.
const MIN_ROWS: usize = 30;

pub enum Ev {
    /// the program's output (already on the screen)
    Text(Vec<u8>),
    /// a line from the socket
    Ctrl(String),
    Exit(u32),
}

/// Julia in its terminal, and the socket beside it.
pub struct Session {
    pty: Pty,
    pub rx: Receiver<Ev>,
    link: Arc<Mutex<Option<TcpStream>>>,
}

impl Session {
    pub fn start(cmd: &mut Command, size: (usize, usize), wake: impl Fn() + Send + Clone + 'static) -> std::io::Result<Session> {
        let (tx, rx) = channel();
        let link = Arc::new(Mutex::new(None));
        let listener = TcpListener::bind(("127.0.0.1", 0))?;
        // only the Julia started here knows the token
        let token = {
            use std::hash::{BuildHasher, Hasher, RandomState};
            format!("{:016x}{:016x}", RandomState::new().build_hasher().finish(), RandomState::new().build_hasher().finish())
        };
        cmd.env("JULIA_EDITOR_LINK", format!("{}:{token}", listener.local_addr()?.port()));
        let (tx2, wake2) = (tx.clone(), wake.clone());
        let pty = Pty::spawn(cmd, size, move |e| {
            let _ = tx2.send(match e {
                pty::Event::Output(b) => Ev::Text(b),
                pty::Event::Exit(c) => Ev::Exit(c),
            });
            wake2();
        })?;
        let slot = link.clone();
        std::thread::spawn(move || accept(listener, &token, &slot, tx, wake));
        Ok(Session { pty, rx, link })
    }

    /// Bytes as if typed.
    pub fn keys(&self, b: &[u8]) {
        self.pty.write(b);
    }
    /// The window has this many columns and rows now.
    pub fn resize(&self, cols: usize, rows: usize) {
        self.pty.resize(cols, rows);
    }
    /// A command line for the server script; false when the socket is not open.
    pub fn send(&self, line: &str) -> bool {
        self.link.lock().unwrap().as_mut().is_some_and(|s| s.write_all(format!("{line}\n").as_bytes()).is_ok())
    }
}

/// Wait for our Julia on the socket, then pass its lines on.
fn accept(listener: TcpListener, token: &str, slot: &Mutex<Option<TcpStream>>, tx: Sender<Ev>, wake: impl Fn()) {
    // Julia connects within seconds; a session that never does (no Julia) ends this thread
    let t0 = Instant::now();
    let _ = listener.set_nonblocking(true);
    while t0.elapsed() < Duration::from_secs(600) {
        let Ok((s, _)) = listener.accept() else {
            std::thread::sleep(Duration::from_millis(20));
            continue;
        };
        let _ = (s.set_nonblocking(false), s.set_nodelay(true), s.set_read_timeout(Some(Duration::from_secs(5))));
        let Ok(w) = s.try_clone() else { continue };
        let mut r = BufReader::new(s);
        let mut l = String::new();
        if r.read_line(&mut l).is_err() || l.trim_end() != token {
            continue;
        }
        let _ = r.get_ref().set_read_timeout(None);
        *slot.lock().unwrap() = Some(w);
        for l in r.lines() {
            let Ok(l) = l else { break };
            if tx.send(Ev::Ctrl(l)).is_err() {
                break;
            }
            wake();
        }
        *slot.lock().unwrap() = None;
        return;
    }
}

/// The Command Window's screen and what is selected in it.
pub struct TermView {
    pub term: Term,
    /// the two ends of the selection: (row name, column)
    sel: Option<((usize, usize), (usize, usize))>,
    /// the size the window has room for, and since when it differs from the terminal's
    want: (usize, usize, Instant),
    /// when the program wrote last
    fed: Instant,
    pub focus: bool,
    /// scroll to the prompt (something was typed)
    to_end: bool,
}

/// What the keyboard and mouse asked for.
#[derive(Default)]
pub struct Asked {
    pub keys: Vec<u8>,
    /// several lines were pasted
    pub paste: Option<String>,
    pub clear: bool,
}

pub fn view_id() -> egui::Id {
    egui::Id::new("julia_terminal")
}

impl TermView {
    pub fn new() -> TermView {
        TermView { term: Term::new(110, MIN_ROWS), sel: None, want: (110, MIN_ROWS, Instant::now()), fed: Instant::now(), focus: true, to_end: false }
    }

    /// What the program wrote.
    pub fn feed(&mut self, b: &[u8]) {
        self.fed = Instant::now();
        self.term.feed(b);
    }

    pub fn selected(&self) -> Option<String> {
        let (a, b) = self.sel.map(|(a, b)| (a.min(b), a.max(b)))?;
        let mut out = String::new();
        for n in a.0..=b.0 {
            let Some(r) = self.term.row(n) else { continue };
            let from = if n == a.0 { a.1.min(r.cells.len()) } else { 0 };
            let to = if n == b.0 { b.1.min(r.cells.len()) } else { r.cells.len() };
            let mut l = String::new();
            r.cells[from..to.max(from)].iter().for_each(|c| c.push_to(&mut l));
            if n == b.0 || r.wrapped {
                out += &l;
            } else {
                out += l.trim_end();
                out.push('\n');
            }
        }
        (!out.is_empty()).then_some(out)
    }

    /// Draw the terminal in the space left, and collect what was typed into it.
    pub fn show(&mut self, ui: &mut Ui, font: &FontId, session: Option<&Session>) -> Asked {
        let mut asked = Asked::default();
        // the M's width, as the column grid's
        let (cw, ch) = ui.fonts_mut(|f| (f.glyph_width(font, 'M'), f.row_height(font).ceil()));
        let id = view_id();
        let ctx = ui.ctx().clone();
        let room = ui.available_size();
        let vis = ((room.y / ch) as usize).max(2);
        let size = ((((room.x - 14.0) / cw) as usize).clamp(20, 400), vis.max(MIN_ROWS));
        self.fit(&ctx, size, session);
        if std::mem::take(&mut self.focus) {
            ui.memory_mut(|m| m.request_focus(id));
        }
        let first = self.term.first();
        // after a clear the screen is taller than its text: show it from its top
        let total = (self.term.end() - first).max(self.term.screen_top() - first + vis.min(self.term.size().1));
        let mut area = egui::ScrollArea::vertical().id_salt("terminal").auto_shrink(false).stick_to_bottom(true);
        if std::mem::take(&mut self.to_end) {
            area = area.vertical_scroll_offset((total as f32 * ch - room.y).max(0.0));
        }
        area.show_viewport(ui, |ui, view| {
            let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), total as f32 * ch), Sense::hover());
            let resp = ui.interact(rect, id, Sense::click_and_drag()).on_hover_cursor(egui::CursorIcon::Text);
            let place = |p: Pos2| (first + ((p.y - rect.top()) / ch).clamp(0.0, (total - 1) as f32) as usize,
                                   ((p.x - rect.left()) / cw + 0.3).clamp(0.0, size.0 as f32) as usize);
            self.mouse(ui, &resp, &place, &mut asked);
            let focused = ui.memory(|m| m.has_focus(id));
            if focused {
                // Tab, the arrows and Esc belong to the REPL
                let lock = egui::EventFilter { tab: true, horizontal_arrows: true, vertical_arrows: true, escape: true };
                ui.memory_mut(|m| m.set_focus_lock_filter(id, lock));
                self.keyboard(ui, &mut asked);
            }
            let p = ui.painter().clone();
            let sel = self.sel.map(|(a, b)| (a.min(b), a.max(b)));
            let top = (view.min.y / ch).floor().max(0.0) as usize;
            for i in top..(top + vis + 2).min(total) {
                let n = first + i;
                let y = rect.top() + i as f32 * ch;
                let Some(row) = self.term.row(n) else { continue };
                if let Some((a, b)) = sel.filter(|(a, b)| a.0 <= n && n <= b.0) {
                    let x0 = if n == a.0 { row.seen(a.1) } else { 0 };
                    let x1 = if n == b.0 { row.seen(b.1) } else { size.0 };
                    let r = Rect::from_min_max(pos2(rect.left() + x0 as f32 * cw, y), pos2(rect.left() + x1 as f32 * cw, y + ch));
                    p.rect_filled(r, 0.0, ui.visuals().selection.bg_fill);
                }
                draw_row(&p, &row.cells, pos2(rect.left(), y), cw, ch, font);
            }
            // the cursor: a block when the keys go here, an outline when they do not
            if self.term.cursor_on && session.is_some() {
                let i = self.term.screen_top() - first + self.term.cy;
                let x = self.term.row(self.term.screen_top() + self.term.cy).map_or(self.term.cx, |r| r.seen(self.term.cx));
                let r = Rect::from_min_size(pos2(rect.left() + x as f32 * cw, rect.top() + i as f32 * ch), vec2(cw, ch));
                if focused {
                    p.rect_filled(r, 1.0, pal().ink.gamma_multiply(0.45));
                    ui.output_mut(|o| o.ime = Some(egui::output::IMEOutput { rect, cursor_rect: r, should_interrupt_composition: false }));
                } else {
                    p.rect_stroke(r.shrink(0.5), 1.0, Stroke::new(1.0, pal().muted), egui::StrokeKind::Inside);
                }
            }
        });
        self.to_end = !asked.keys.is_empty() || asked.paste.is_some();
        asked
    }

    /// Follow the window's size once it has settled (a divider being dragged gives many sizes).
    fn fit(&mut self, ctx: &egui::Context, (cols, rows): (usize, usize), session: Option<&Session>) {
        if (cols, rows) != (self.want.0, self.want.1) {
            self.want = (cols, rows, Instant::now());
        }
        if (cols, rows) == self.term.size() {
            return;
        }
        let wait = Duration::from_millis(200);
        if self.want.2.elapsed() < wait {
            ctx.request_repaint_after(wait);
            return;
        }
        // what is still on its way was laid out for the old size: wait for a pause in the output, but not for ever
        let quiet = Duration::from_millis(100);
        if session.is_some() && self.fed.elapsed() < quiet && self.want.2.elapsed() < Duration::from_secs(4) {
            ctx.request_repaint_after(quiet);
            return;
        }
        self.term.resize(cols, rows);
        self.sel = None;
        if let Some(s) = session {
            s.resize(cols, rows);
        }
    }

    fn mouse(&mut self, ui: &Ui, resp: &egui::Response, place: &dyn Fn(Pos2) -> (usize, usize), asked: &mut Asked) {
        // the row and column under the pointer
        let columns = |t: &Term, p: Pos2| {
            let (n, v) = place(p);
            (n, t.row(n).map_or(v, |r| r.column(v)))
        };
        let pointer = ui.input(|i| i.pointer.interact_pos());
        if resp.clicked() || resp.drag_started() {
            resp.request_focus();
        }
        if resp.drag_started_by(egui::PointerButton::Primary) {
            let from = ui.input(|i| i.pointer.press_origin()).or(pointer);
            self.sel = from.map(|p| columns(&self.term, p)).map(|c| (c, c));
        } else if resp.dragged_by(egui::PointerButton::Primary) {
            if let (Some((_, b)), Some(p)) = (&mut self.sel, pointer) {
                *b = columns(&self.term, p);
            }
        } else if let Some((n, x)) = pointer.filter(|_| resp.double_clicked() || resp.triple_clicked()).map(|p| columns(&self.term, p)) {
            if let Some(r) = self.term.row(n) {
                let word = |c: Option<&Cell>| c.is_some_and(|c| c.c.is_alphanumeric() || c.is_mark() || matches!(c.c, '_' | '!' | '\0'));
                let (mut a, mut b) = (0, r.cells.len());
                if resp.double_clicked() {
                    (a, b) = (x.min(r.cells.len()), x);
                    while a > 0 && word(r.cells.get(a - 1)) { a -= 1 }
                    while word(r.cells.get(b)) { b += 1 }
                }
                self.sel = Some(((n, a), (n, b)));
            }
        } else if resp.clicked() {
            self.sel = None;
        }
        resp.context_menu(|ui| {
            let sel = self.selected();
            if ui.add_enabled(sel.is_some(), egui::Button::new("Copy").shortcut_text("Ctrl+C")).clicked() {
                ui.ctx().copy_text(sel.unwrap_or_default());
                self.sel = None;
                ui.close();
            }
            if ui.add(egui::Button::new("Paste").shortcut_text("Ctrl+V")).clicked() {
                self.focus = true;
                ui.ctx().send_viewport_cmd(egui::ViewportCommand::RequestPaste);
                ui.close();
            }
            if ui.button("Select all").clicked() {
                self.sel = Some(((self.term.first(), 0), (self.term.end().saturating_sub(1), self.term.size().0)));
                ui.close();
            }
            ui.separator();
            if ui.add(egui::Button::new("Clear").shortcut_text("clc")).clicked() {
                asked.clear = true;
                ui.close();
            }
        });
    }

    fn keyboard(&mut self, ui: &Ui, asked: &mut Asked) {
        let (events, mods) = ui.input_mut(|i| {
            let mods = i.modifiers;
            let mut mine = vec![];
            i.events.retain(|e| {
                let take = match e {
                    // the function keys and the interface size stay the program's
                    Event::Key { key, modifiers, .. } => !matches!(key, Key::F1 | Key::F3 | Key::F5 | Key::F9 | Key::F10 | Key::F11 | Key::F12)
                        && !(modifiers.command && matches!(key, Key::Plus | Key::Equals | Key::Minus | Key::Num0)),
                    Event::Text(_) | Event::Paste(_) | Event::Copy | Event::Cut | Event::Ime(_) => true,
                    _ => false,
                };
                if take {
                    mine.push(e.clone());
                }
                !take
            });
            (mine, mods)
        });
        for e in events {
            match e {
                // (with Alt the key itself is sent; AltGr is Ctrl+Alt and types its character)
                Event::Text(t) if !(mods.alt && !mods.ctrl) => asked.keys.extend(t.bytes()),
                Event::Ime(egui::ImeEvent::Commit(t)) => asked.keys.extend(t.bytes()),
                Event::Copy | Event::Cut => match self.selected() {
                    Some(t) => {
                        ui.ctx().copy_text(t);
                        self.sel = None;
                    }
                    // nothing selected: Ctrl+C stops the running code, as in any terminal
                    None if matches!(e, Event::Copy) && !mods.shift => asked.keys.push(3),
                    None => {}
                },
                Event::Paste(t) => {
                    let t = t.replace("\r\n", "\n");
                    match t.trim_end_matches('\n') {
                        one if !one.contains('\n') => asked.keys.extend(one.bytes()),
                        _ => asked.paste = Some(t),
                    }
                }
                Event::Key { key, pressed: true, modifiers, .. } => asked.keys.extend(key_bytes(key, modifiers)),
                _ => {}
            }
        }
        if !asked.keys.is_empty() {
            self.sel = None;
        }
    }
}

/// Code typed into the debug> prompt (F9 while paused): its line ends as Alt+Enter, so comments and open
/// brackets keep their meaning; tabs, which ask the prompt for completions, as spaces.
pub fn prompt_keys(code: &str) -> Vec<u8> {
    format!("{}\r", code.trim().replace('\t', "    ").replace('\n', "\x1b\r")).into_bytes()
}

/// What a terminal sends for a key that types no character.
fn key_bytes(key: Key, m: egui::Modifiers) -> Vec<u8> {
    let modifier = 1 + m.shift as u8 + 2 * m.alt as u8 + 4 * m.ctrl as u8;
    let csi = |last: char| if modifier == 1 { format!("\x1b[{last}") } else { format!("\x1b[1;{modifier}{last}") };
    let tilde = |n: u8| if modifier == 1 { format!("\x1b[{n}~") } else { format!("\x1b[{n};{modifier}~") };
    match key {
        // a new line in the code being typed
        Key::Enter if m.shift || m.alt => b"\x1b\r".to_vec(),
        Key::Enter => b"\r".to_vec(),
        Key::Tab if m.shift => b"\x1b[Z".to_vec(),
        Key::Tab => b"\t".to_vec(),
        Key::Escape => b"\x1b".to_vec(),
        Key::Backspace if m.alt || m.ctrl => b"\x17".to_vec(),
        Key::Backspace => b"\x7f".to_vec(),
        Key::ArrowUp => csi('A').into_bytes(),
        Key::ArrowDown => csi('B').into_bytes(),
        Key::ArrowRight => csi('C').into_bytes(),
        Key::ArrowLeft => csi('D').into_bytes(),
        Key::Home => csi('H').into_bytes(),
        Key::End => csi('F').into_bytes(),
        Key::Insert => tilde(2).into_bytes(),
        Key::Delete => tilde(3).into_bytes(),
        Key::PageUp => tilde(5).into_bytes(),
        Key::PageDown => tilde(6).into_bytes(),
        Key::Space if m.ctrl => vec![0],
        k => {
            let n = k.name().as_bytes();
            let letter = (n.len() == 1 && n[0].is_ascii_alphanumeric()).then(|| n[0].to_ascii_lowercase());
            match letter {
                Some(c) if m.ctrl && !m.alt && c.is_ascii_lowercase() => vec![c & 0x1f],
                Some(c) if m.alt && !m.ctrl => vec![0x1b, if m.shift { c.to_ascii_uppercase() } else { c }],
                _ => vec![],
            }
        }
    }
}

/// The cells of a row: backgrounds, then runs of one style. Characters outside ASCII are placed one by
/// one, so that a symbol from another font does not shift the columns after it.
fn draw_row(p: &egui::Painter, cells: &[Cell], at: Pos2, cw: f32, ch: f32, font: &FontId) {
    // `seen`: the place in the window, where marks take no room
    let (mut i, mut seen) = (0, 0);
    let mut text = String::new();
    while i < cells.len() {
        let st = cells[i].style;
        // (a mark is drawn with the character before it)
        let marked = |k: usize| cells.get(k).is_some_and(|c| c.c == '\0' || c.is_mark());
        let alone = |k: usize| !cells[k].c.is_ascii() || cells[k].c == '\0' || marked(k + 1);
        let mut j = i + 1;
        if alone(i) {
            while marked(j) { j += 1 }
        } else {
            while j < cells.len() && cells[j].style == st && !alone(j) { j += 1 }
        }
        text.clear();
        cells[i..j].iter().for_each(|c| c.push_to(&mut text));
        let (fg, bg) = colours(&st);
        let wide = cells[i..j].iter().filter(|c| !c.is_mark()).count();
        let r = Rect::from_min_size(pos2(at.x + seen as f32 * cw, at.y), vec2(wide as f32 * cw, ch));
        seen += wide;
        if let Some(bg) = bg {
            p.rect_filled(r, 0.0, bg);
        }
        if !text.trim_end().is_empty() {
            p.text(r.min, egui::Align2::LEFT_TOP, &text, font.clone(), fg);
            if st.bold {
                // the code fonts have no bold face here: drawn twice, a hair apart
                p.text(r.min + vec2(0.4, 0.0), egui::Align2::LEFT_TOP, &text, font.clone(), fg);
            }
        }
        if st.underline {
            p.hline(r.x_range(), r.bottom() - 1.5, Stroke::new(1.0, fg));
        }
        i = j;
    }
}

fn colours(s: &Style) -> (Color32, Option<Color32>) {
    let (mut fg, mut bg) = (colour(s.fg), colour(s.bg));
    if s.inverse {
        (fg, bg) = (Some(bg.unwrap_or(pal().canvas)), Some(fg.unwrap_or(pal().ink)));
    }
    let fg = fg.unwrap_or(pal().ink);
    (if s.faint { fg.gamma_multiply(0.65) } else { fg }, bg)
}

/// A terminal colour in the theme: the named colours are the theme's own, so they read on light and
/// dark backgrounds alike.
fn colour(c: Col) -> Option<Color32> {
    let p = pal();
    Some(match c {
        Col::Default => return None,
        Col::Rgb(r, g, b) => Color32::from_rgb(r, g, b),
        Col::Idx(i) => match i {
            0 => p.ink,
            1 | 9 => p.bad,
            2 | 10 => p.ok,
            3 | 11 => p.warn,
            4 | 12 => p.heading,
            5 | 13 => p.jl_keyword,
            6 | 14 => p.jl_func,
            7 | 15 => p.ink,
            8 => p.muted,
            16..=231 => {
                let i = i - 16;
                let l = |v: u8| if v == 0 { 0 } else { 55 + 40 * v };
                Color32::from_rgb(l(i / 36), l(i / 6 % 6), l(i % 6))
            }
            _ => Color32::from_gray(8 + 10 * (i - 232)),
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keys_are_sent_as_a_terminal_does() {
        use egui::Modifiers as M;
        for (k, m, b) in [
            (Key::Enter, M::NONE, &b"\r"[..]), (Key::Enter, M::SHIFT, b"\x1b\r"), (Key::R, M::CTRL, b"\x12"), (Key::L, M::CTRL, b"\x0c"),
            (Key::ArrowUp, M::NONE, b"\x1b[A"), (Key::ArrowLeft, M::CTRL, b"\x1b[1;5D"), (Key::Delete, M::NONE, b"\x1b[3~"),
            (Key::B, M::ALT, b"\x1bb"), (Key::A, M::NONE, b""), (Key::Tab, M::NONE, b"\t"),
        ] {
            assert_eq!(key_bytes(k, m), b, "{k:?} {m:?}");
        }
    }

    /// Frames of the window with these events; what was asked in the last one with any.
    fn frame(ctx: &egui::Context, v: &mut TermView, events: Vec<Event>, modifiers: egui::Modifiers) -> (Asked, egui::PlatformOutput) {
        let input = egui::RawInput { events, modifiers, screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(900.0, 300.0))), ..Default::default() };
        let mut asked = Asked::default();
        let out = ctx.run_ui(input, |ui| {
            let _ = ui.button("another widget");
            asked = v.show(ui, &FontId::monospace(14.0), None);
        });
        (asked, out.platform_output)
    }

    #[test]
    fn the_keyboard_goes_to_the_repl() {
        let key = |key, modifiers| Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers };
        let (no, ctrl) = (egui::Modifiers::NONE, egui::Modifiers { ctrl: true, command: true, ..Default::default() });
        let (ctx, mut v) = (egui::Context::default(), TermView::new());
        v.term.feed(b"julia> sin(1)");
        for _ in 0..3 { frame(&ctx, &mut v, vec![], no); }
        // Tab, the arrows and Esc do not move the focus away
        for (k, b) in [(Key::Tab, &b"\t"[..]), (Key::ArrowUp, b"\x1b[A"), (Key::Escape, b"\x1b"), (Key::Enter, b"\r")] {
            assert_eq!(frame(&ctx, &mut v, vec![key(k, no)], no).0.keys, b, "{k:?}");
            assert!(ctx.memory(|m| m.has_focus(view_id())), "{k:?} lost the focus");
        }
        assert_eq!(frame(&ctx, &mut v, vec![Event::Text("θ".into())], no).0.keys, "θ".as_bytes());
        // the program's keys stay its own
        assert!(frame(&ctx, &mut v, vec![key(Key::F5, no)], no).0.keys.is_empty());
        // Ctrl+C copies a selection, and without one stops the code
        assert_eq!(frame(&ctx, &mut v, vec![Event::Copy], ctrl).0.keys, [3]);
        v.sel = Some(((0, 7), (0, 13)));
        let (a, out) = frame(&ctx, &mut v, vec![Event::Copy], ctrl);
        assert!(a.keys.is_empty());
        assert!(out.commands.iter().any(|c| matches!(c, egui::OutputCommand::CopyText(t) if t == "sin(1)")), "{:?}", out.commands);
        // one line pastes as typed (its end does not run it), several lines go in as one piece
        assert_eq!(frame(&ctx, &mut v, vec![Event::Paste("a = 1\r\n".into())], ctrl).0.keys, b"a = 1");
        assert_eq!(frame(&ctx, &mut v, vec![Event::Paste("a\r\nb".into())], ctrl).0.paste.as_deref(), Some("a\nb"));
    }

    #[test]
    fn a_selection_copies_lines() {
        let mut v = TermView::new();
        v.term.feed(b"julia> 1+1\r\n2\r\n\r\njulia> ");
        v.sel = Some(((1, 1), (0, 7)));
        assert_eq!(v.selected().as_deref(), Some("1+1\n2"));
        v.sel = Some(((0, 0), (3, 110)));
        assert_eq!(v.selected().map(|s| s.trim_end().to_string()).as_deref(), Some("julia> 1+1\n2\n\njulia>"));
    }
}
