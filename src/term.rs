//! A terminal's screen: the text, colours and cursor that a console program's output describes (VT escape
//! codes, as Windows' pseudo-console writes them). Julia Editor's Command Window draws it
//! (`gui/ide_term.rs`); the program behind it is started by [`crate::pty`].

use std::collections::VecDeque;
use unicode_width::UnicodeWidthChar;

const MAX_SCROLLBACK: usize = 20_000;

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Col {
    #[default]
    Default,
    /// one of the 256 palette colours (0–15: the named ones, drawn in the theme's shades)
    Idx(u8),
    Rgb(u8, u8, u8),
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Style {
    pub fg: Col,
    pub bg: Col,
    pub bold: bool,
    pub faint: bool,
    pub italic: bool,
    pub underline: bool,
    pub inverse: bool,
}

/// One column. A wide character (CJK) is followed by a cell with `c == '\0'`. A combining mark (`x̂`, Thai
/// vowels) has a column of its own, as in Windows' console: the program behind places its text by those
/// columns, so with any other count it would write over the wrong place. The window draws the mark on the
/// character before it ([`Row::seen`]).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Cell {
    pub c: char,
    pub style: Style,
}

impl Default for Cell {
    fn default() -> Cell {
        Cell { c: ' ', style: Style::default() }
    }
}

impl Cell {
    pub fn push_to(&self, s: &mut String) {
        if self.c != '\0' {
            s.push(self.c);
        }
    }
    /// a combining mark: it sits on the character before it
    pub fn is_mark(&self) -> bool {
        !self.c.is_ascii() && self.c.width() == Some(0)
    }
    fn blank(&self) -> bool {
        self.c == ' ' && self.style.bg == Col::Default && !self.style.inverse && !self.style.underline
    }
}

#[derive(Clone, Default, Debug)]
pub struct Row {
    pub cells: Vec<Cell>,
    /// the text runs on in the next row (it was longer than the screen is wide)
    pub wrapped: bool,
}

impl Row {
    fn used(&self) -> usize {
        self.cells.iter().rposition(|c| !c.blank()).map_or(0, |i| i + 1)
    }
    /// Where column `x` is drawn: the combining marks before it take no room.
    pub fn seen(&self, x: usize) -> usize {
        x - self.cells[..x.min(self.cells.len())].iter().filter(|c| c.is_mark()).count()
    }
    /// The column drawn at place `v` (the other way round of [`Row::seen`]).
    pub fn column(&self, v: usize) -> usize {
        let mut seen = 0;
        for (x, c) in self.cells.iter().enumerate() {
            if c.is_mark() { continue }
            if seen == v { return x }
            seen += 1;
        }
        self.cells.len() + v - seen
    }
    pub fn text(&self) -> String {
        let mut s = String::new();
        self.cells.iter().for_each(|c| c.push_to(&mut s));
        if self.wrapped { s } else { s.trim_end().to_string() }
    }
}

enum State {
    Ground,
    Esc,
    /// ESC followed by an intermediate byte such as `(`: one more byte ends it
    EscSkip,
    Csi,
    /// OSC, DCS …: skipped up to BEL or ESC \
    Str,
    StrEsc,
}

pub struct Term {
    cols: usize,
    rows: usize,
    screen: Vec<Row>,
    scrollback: VecDeque<Row>,
    /// rows dropped from the front of the scrollback so far: `base + i` names row i for good
    base: usize,
    pub cx: usize,
    pub cy: usize,
    /// the last column is filled: the next character goes to the next row
    wrap_next: bool,
    style: Style,
    saved: (usize, usize, Style),
    top: usize,
    bottom: usize,
    pub cursor_on: bool,
    /// the normal screen while a full-screen program uses the alternate one
    normal: Option<(Vec<Row>, usize, usize)>,
    /// the next "clear the screen" drops the text instead of moving it to the scrollback
    drop_on_clear: bool,
    state: State,
    params: String,
    bytes: Vec<u8>,
    /// what the program asked the terminal to answer
    pub reply: Vec<u8>,
}

fn blank_row(cols: usize) -> Row {
    Row { cells: vec![Cell::default(); cols], wrapped: false }
}

impl Term {
    pub fn new(cols: usize, rows: usize) -> Term {
        let (cols, rows) = (cols.max(2), rows.max(2));
        Term {
            cols, rows, screen: vec![blank_row(cols); rows],
            scrollback: VecDeque::new(), base: 0, cx: 0, cy: 0, wrap_next: false, style: Style::default(),
            saved: (0, 0, Style::default()), top: 0, bottom: rows - 1, cursor_on: true, normal: None, drop_on_clear: false,
            state: State::Ground, params: String::new(), bytes: vec![], reply: vec![],
        }
    }

    pub fn size(&self) -> (usize, usize) {
        (self.cols, self.rows)
    }
    /// The name of the first row kept (see [`Term::row`]).
    pub fn first(&self) -> usize {
        self.base
    }
    /// The name of the screen's first row.
    pub fn screen_top(&self) -> usize {
        self.base + self.scrollback.len()
    }
    /// One past the last row with text or the cursor.
    pub fn end(&self) -> usize {
        self.screen_top() + self.screen_used()
    }
    /// Row `n`; the names stay the same while text scrolls.
    pub fn row(&self, n: usize) -> Option<&Row> {
        let i = n.checked_sub(self.base)?;
        match i.checked_sub(self.scrollback.len()) {
            None => self.scrollback.get(i),
            Some(k) => self.screen.get(k),
        }
    }
    fn filled(&self) -> usize {
        self.screen.iter().rposition(|r| r.used() > 0).map_or(0, |i| i + 1)
    }
    fn screen_used(&self) -> usize {
        self.filled().max(self.cy + 1)
    }

    /// The text of the rows from `n` on, a wrapped line as one line.
    pub fn lines_from(&self, n: usize) -> Vec<String> {
        let mut out: Vec<String> = vec![];
        let mut open = false;
        for i in n.max(self.base)..self.end() {
            let Some(r) = self.row(i) else { break };
            match out.last_mut().filter(|_| open) {
                Some(l) => l.push_str(&r.text()),
                None => out.push(r.text()),
            }
            open = r.wrapped;
        }
        out
    }

    /// Forget everything (the Clear button): the program is asked to redraw its prompt.
    pub fn clear_all(&mut self) {
        self.drop_scrollback();
        self.drop_on_clear = true;
    }
    /// Forget the text above the cursor's row while a program runs. The cursor stays: the program does not
    /// know that anything was cleared, and goes on writing where it was.
    pub fn clear_above(&mut self) {
        self.drop_scrollback();
        let empty = blank_row(self.cols);
        self.screen[..self.cy].fill(empty);
    }
    fn drop_scrollback(&mut self) {
        self.base += self.scrollback.len();
        self.scrollback.clear();
    }

    /// Move the screen's text to the scrollback and start again at the top (a new program).
    pub fn fresh(&mut self) {
        self.alternate(false);
        let n = self.filled();
        self.keep(n);
        self.screen = vec![blank_row(self.cols); self.rows];
        (self.cx, self.cy, self.style) = (0, 0, Style::default());
        (self.cursor_on, self.state, self.drop_on_clear) = (true, State::Ground, false);
        self.bytes.clear();
    }

    /// The editor's own note, on lines of its own (only while no program writes to the screen).
    pub fn note(&mut self, text: &str) {
        if self.cx > 0 {
            self.feed(b"\r\n");
        }
        for l in text.lines() {
            self.feed(format!("\x1b[0;90m{l}\x1b[0m\r\n").as_bytes());
        }
    }

    fn blank_cell(&self) -> Cell {
        Cell { style: Style { bg: self.style.bg, ..Default::default() }, ..Default::default() }
    }
    fn empty_row(&self) -> Row {
        Row { cells: vec![self.blank_cell(); self.cols], wrapped: false }
    }
    /// copy the first `n` screen rows to the scrollback
    fn keep(&mut self, n: usize) {
        if self.normal.is_some() {
            return;
        }
        for r in &self.screen[..n] {
            let mut r = r.clone();
            if !r.wrapped {
                r.cells.truncate(r.used());
            }
            self.scrollback.push_back(r);
        }
        while self.scrollback.len() > MAX_SCROLLBACK {
            self.scrollback.pop_front();
            self.base += 1;
        }
    }

    /// A new size: wrapped lines are joined and wrapped again.
    pub fn resize(&mut self, cols: usize, rows: usize) {
        let (cols, rows) = (cols.max(2), rows.max(2));
        if (cols, rows) == (self.cols, self.rows) {
            return;
        }
        if let Some((s, cx, cy)) = &mut self.normal {
            // a full-screen program redraws itself: cut or pad both screens
            for s in [s, &mut self.screen] {
                for r in s.iter_mut() {
                    r.cells.resize(cols, Cell::default());
                }
                s.resize(rows, blank_row(cols));
            }
            (*cx, *cy) = ((*cx).min(cols - 1), (*cy).min(rows - 1));
            (self.cx, self.cy) = (self.cx.min(cols - 1), self.cy.min(rows - 1));
        } else {
            self.rewrap(cols, rows);
        }
        (self.cols, self.rows, self.top, self.bottom, self.wrap_next) = (cols, rows, 0, rows - 1, false);
    }

    fn rewrap(&mut self, cols: usize, rows: usize) {
        let used = self.screen_used();
        let old_top = self.scrollback.len();
        let mut all: Vec<Row> = std::mem::take(&mut self.scrollback).into();
        all.extend(self.screen.drain(..).take(used));
        let cursor_at = (old_top + self.cy, self.cx + self.wrap_next as usize);
        let mut out: Vec<Row> = vec![];
        let (mut top, mut at) = (0, (0, 0));
        let mut i = 0;
        while i < all.len() {
            // one line: rows i..=j
            let mut j = i;
            // (a line that crosses the top of the screen stays in two: Windows' console has only its tail,
            // and what it writes next is placed by its own rows)
            while all[j].wrapped && j + 1 < all.len() && j + 1 != old_top {
                j += 1;
            }
            if (i..=j).contains(&old_top) {
                top = out.len();
            }
            let mut cells: Vec<Cell> = vec![];
            let mut cursor = None;
            for (k, r) in all.iter().enumerate().take(j + 1).skip(i) {
                if k == cursor_at.0 {
                    cursor = Some(cells.len() + cursor_at.1);
                }
                cells.extend(&r.cells[..if r.wrapped { r.cells.len() } else { r.used() }]);
            }
            let n = cells.len().max(cursor.map_or(0, |c| c + 1)).max(1);
            cells.resize(n, Cell::default());
            let mut a = 0;
            while a < n {
                let mut b = (a + cols).min(n);
                // a wide character is not cut in two
                if b < n && cells[b].c == '\0' && b > a + 1 {
                    b -= 1;
                }
                if let Some(c) = cursor.filter(|c| (a..b).contains(c)) {
                    at = (out.len(), c - a);
                }
                let mut r = cells[a..b].to_vec();
                let on = b == n && all[j].wrapped;
                if !on {
                    r.resize(cols, Cell::default());
                }
                out.push(Row { cells: r, wrapped: b < n || on });
                a = b;
            }
            i = j + 1;
        }
        let top = top.max(out.len().saturating_sub(rows));
        let mut screen = out.split_off(top);
        for r in &mut screen {
            r.cells.resize(cols, Cell::default());
        }
        screen.resize(rows, blank_row(cols));
        self.scrollback = out.into();
        self.screen = screen;
        (self.cy, self.cx) = (at.0.saturating_sub(top).min(rows - 1), at.1.min(cols - 1));
    }

    pub fn feed(&mut self, data: &[u8]) {
        for &b in data {
            match self.state {
                State::Ground => self.ground(b),
                State::Esc => {
                    self.state = State::Ground;
                    self.escape(b);
                }
                State::EscSkip => self.state = State::Ground,
                State::Csi => match b {
                    0x40..=0x7e => {
                        self.state = State::Ground;
                        let p = std::mem::take(&mut self.params);
                        self.csi(b, &p);
                    }
                    0x1b => self.state = State::Esc,
                    0x20..=0x3f if self.params.len() < 256 => self.params.push(b as char),
                    _ => {}
                },
                State::Str => match b {
                    0x07 => self.state = State::Ground,
                    0x1b => self.state = State::StrEsc,
                    _ => {}
                },
                State::StrEsc => self.state = if b == b'\\' { State::Ground } else { State::Str },
            }
        }
    }

    fn ground(&mut self, b: u8) {
        if b >= 0x80 {
            self.bytes.push(b);
            let c = match std::str::from_utf8(&self.bytes) {
                Ok(s) => s.chars().next(),
                // not the start of a longer character: show that it was not text
                Err(e) if e.error_len().is_some() => Some('\u{fffd}'),
                Err(_) => None,
            };
            if let Some(c) = c {
                self.bytes.clear();
                self.put(c);
            }
            return;
        }
        self.bytes.clear();
        match b {
            0x1b => self.state = State::Esc,
            b'\r' => (self.cx, self.wrap_next) = (0, false),
            b'\n' | 0x0b | 0x0c => self.line_feed(),
            // (after a full row Windows' console counts the cursor as past the last column, so its
            // backspace means the last column itself: one more would write over the character there)
            0x08 if self.wrap_next => self.wrap_next = false,
            0x08 => self.cx = self.cx.saturating_sub(1),
            b'\t' => (self.cx, self.wrap_next) = (((self.cx / 8 + 1) * 8).min(self.cols - 1), false),
            0x20..=0x7e => self.put(b as char),
            _ => {}
        }
    }

    fn escape(&mut self, b: u8) {
        match b {
            b'[' => {
                self.params.clear();
                self.state = State::Csi;
            }
            b']' | b'P' | b'X' | b'^' | b'_' => self.state = State::Str,
            b'(' | b')' | b'*' | b'+' | b'#' | b'%' | b' ' => self.state = State::EscSkip,
            b'7' => self.saved = (self.cx, self.cy, self.style),
            b'8' => self.restore(),
            b'D' => self.line_feed(),
            b'E' => {
                self.cx = 0;
                self.line_feed();
            }
            b'M' if self.cy == self.top => self.scroll_down(1),
            b'M' => self.cy = self.cy.saturating_sub(1),
            b'c' => {
                self.style = Style::default();
                self.clear_screen();
                (self.cx, self.cy) = (0, 0);
            }
            _ => {}
        }
    }

    fn restore(&mut self) {
        (self.cx, self.cy, self.style) = self.saved;
        (self.cx, self.cy, self.wrap_next) = (self.cx.min(self.cols - 1), self.cy.min(self.rows - 1), false);
    }

    fn put(&mut self, c: char) {
        let w = c.width().unwrap_or(1).max(1);
        if self.wrap_next || self.cx + w > self.cols {
            self.screen[self.cy].wrapped = true;
            self.cx = 0;
            self.line_feed();
        }
        let (x, style) = (self.cx, self.style);
        let cells = &mut self.screen[self.cy].cells;
        // writing over half of a wide character removes the other half
        if cells[x].c == '\0' && x > 0 {
            cells[x - 1] = Cell::default();
        }
        if x + w < cells.len() && cells[x + w].c == '\0' {
            cells[x + w] = Cell::default();
        }
        cells[x] = Cell { c, style };
        if w == 2 {
            cells[x + 1] = Cell { c: '\0', style };
        }
        self.wrap_next = x + w >= self.cols;
        self.cx = (x + w).min(self.cols - 1);
    }

    fn line_feed(&mut self) {
        self.wrap_next = false;
        if self.cy == self.bottom {
            self.scroll_up(1);
        } else if self.cy + 1 < self.rows {
            self.cy += 1;
        }
    }

    fn scroll_up(&mut self, n: usize) {
        for _ in 0..n.min(self.rows) {
            if self.top == 0 {
                self.keep(1);
            }
            self.screen.remove(self.top);
            let r = self.empty_row();
            self.screen.insert(self.bottom, r);
        }
    }
    fn scroll_down(&mut self, n: usize) {
        for _ in 0..n.min(self.rows) {
            self.screen.remove(self.bottom);
            let r = self.empty_row();
            self.screen.insert(self.top, r);
        }
    }

    fn clear_screen(&mut self) {
        if !std::mem::take(&mut self.drop_on_clear) {
            let n = self.filled();
            self.keep(n);
        }
        self.screen = vec![self.empty_row(); self.rows];
        self.wrap_next = false;
    }

    fn erase(&mut self, y: usize, a: usize, b: usize) {
        let blank = self.blank_cell();
        let r = &mut self.screen[y];
        let b = b.min(r.cells.len());
        if a < b {
            r.cells[a..b].fill(blank);
        }
        if b == r.cells.len() {
            r.wrapped = false;
        }
        self.wrap_next = false;
    }

    fn go(&mut self, x: usize, y: usize) {
        (self.cx, self.cy, self.wrap_next) = (x.min(self.cols - 1), y.min(self.rows - 1), false);
    }

    fn csi(&mut self, f: u8, p: &str) {
        let marks = ['?', '>', '=', '<', '!'];
        let private = p.starts_with(marks);
        let nums: Vec<usize> = p.trim_start_matches(marks).split([';', ':'])
            .map(|s| s.trim().parse::<u16>().unwrap_or(0) as usize).collect();
        let n0 = nums[0];
        let n = n0.max(1);
        let second = nums.get(1).copied().unwrap_or(0);
        if private && !matches!(f, b'h' | b'l') {
            return;
        }
        match f {
            b'A' => self.go(self.cx, self.cy.saturating_sub(n)),
            b'B' | b'e' => self.go(self.cx, self.cy + n),
            b'C' | b'a' => self.go(self.cx + n, self.cy),
            b'D' => self.go(self.cx.saturating_sub(n), self.cy),
            b'E' => self.go(0, self.cy + n),
            b'F' => self.go(0, self.cy.saturating_sub(n)),
            b'G' | b'`' => self.go(n - 1, self.cy),
            b'd' => self.go(self.cx, n - 1),
            b'H' | b'f' => self.go(second.max(1) - 1, n - 1),
            b'J' => match n0 {
                0 => {
                    self.erase(self.cy, self.cx, self.cols);
                    (self.cy + 1..self.rows).for_each(|y| self.erase(y, 0, self.cols));
                }
                1 => {
                    (0..self.cy).for_each(|y| self.erase(y, 0, self.cols));
                    self.erase(self.cy, 0, self.cx + 1);
                }
                2 => self.clear_screen(),
                3 => self.drop_scrollback(),
                _ => {}
            },
            b'K' => match n0 {
                0 => self.erase(self.cy, self.cx, self.cols),
                1 => self.erase(self.cy, 0, self.cx + 1),
                _ => self.erase(self.cy, 0, self.cols),
            },
            b'X' => self.erase(self.cy, self.cx, self.cx + n),
            b'@' => {
                let n = n.min(self.cols - self.cx);
                self.screen[self.cy].cells[self.cx..].rotate_right(n);
                self.erase(self.cy, self.cx, self.cx + n);
            }
            b'P' => {
                let n = n.min(self.cols - self.cx);
                self.screen[self.cy].cells[self.cx..].rotate_left(n);
                self.erase(self.cy, self.cols - n, self.cols);
            }
            b'L' | b'M' if (self.top..=self.bottom).contains(&self.cy) => {
                for _ in 0..n.min(self.rows) {
                    let (from, to) = if f == b'L' { (self.bottom, self.cy) } else { (self.cy, self.bottom) };
                    self.screen.remove(from);
                    let r = self.empty_row();
                    self.screen.insert(to, r);
                }
            }
            b'S' => self.scroll_up(n),
            b'T' => self.scroll_down(n),
            b'r' => {
                let last = if second == 0 { self.rows } else { second.min(self.rows) } - 1;
                if n - 1 < last {
                    (self.top, self.bottom) = (n - 1, last);
                    self.go(0, 0);
                }
            }
            b's' => self.saved = (self.cx, self.cy, self.style),
            b'u' => self.restore(),
            b'm' => self.sgr(&nums),
            b'h' | b'l' if private => {
                let on = f == b'h';
                for m in nums {
                    match m {
                        25 => self.cursor_on = on,
                        47 | 1047 | 1049 => self.alternate(on),
                        _ => {}
                    }
                }
            }
            // "what are you": a VT100-family terminal with colours; "are you well"; "where is the cursor"
            b'c' if n0 == 0 => self.reply.extend(b"\x1b[?61;22c"),
            b'n' if n0 == 5 => self.reply.extend(b"\x1b[0n"),
            b'n' if n0 == 6 => self.reply.extend(format!("\x1b[{};{}R", self.cy + 1, self.cx + 1).bytes()),
            _ => {}
        }
    }

    fn alternate(&mut self, on: bool) {
        if on && self.normal.is_none() {
            let blank = vec![blank_row(self.cols); self.rows];
            self.normal = Some((std::mem::replace(&mut self.screen, blank), self.cx, self.cy));
        } else if !on {
            if let Some((s, x, y)) = self.normal.take() {
                (self.screen, self.cx, self.cy) = (s, x, y);
            }
        }
        (self.top, self.bottom, self.wrap_next) = (0, self.rows - 1, false);
    }

    fn sgr(&mut self, p: &[usize]) {
        let s = &mut self.style;
        let mut i = 0;
        while i < p.len() {
            match p[i] {
                0 => *s = Style::default(),
                1 => s.bold = true,
                2 => s.faint = true,
                3 => s.italic = true,
                4 => s.underline = true,
                7 => s.inverse = true,
                22 => (s.bold, s.faint) = (false, false),
                23 => s.italic = false,
                24 => s.underline = false,
                27 => s.inverse = false,
                v @ 30..=37 => s.fg = Col::Idx((v - 30) as u8),
                v @ 90..=97 => s.fg = Col::Idx((v - 82) as u8),
                v @ 40..=47 => s.bg = Col::Idx((v - 40) as u8),
                v @ 100..=107 => s.bg = Col::Idx((v - 92) as u8),
                39 => s.fg = Col::Default,
                49 => s.bg = Col::Default,
                v @ (38 | 48) => {
                    let g = |k: usize| p.get(i + k).copied().unwrap_or(0).min(255) as u8;
                    let (c, used) = match g(1) {
                        5 => (Col::Idx(g(2)), 2),
                        2 => (Col::Rgb(g(2), g(3), g(4)), 4),
                        _ => (Col::Default, 1),
                    };
                    if v == 38 { s.fg = c } else { s.bg = c }
                    i += used;
                }
                _ => {}
            }
            i += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn term(cols: usize, rows: usize, s: &str) -> Term {
        let mut t = Term::new(cols, rows);
        t.feed(s.as_bytes());
        t
    }
    fn all(t: &Term) -> Vec<String> {
        t.lines_from(0)
    }

    #[test]
    fn text_scrolls_into_the_scrollback() {
        let t = term(10, 3, "1\r\n2\r\n3\r\n4\r\n5");
        assert_eq!(all(&t), ["1", "2", "3", "4", "5"]);
        assert_eq!((t.screen_top(), t.end(), t.cx, t.cy), (2, 5, 1, 2));
    }

    #[test]
    fn long_lines_wrap_and_wrap_again_at_a_new_width() {
        let mut t = term(5, 4, "abcdefghijkl\r\nxy");
        assert_eq!(all(&t), ["abcdefghijkl", "xy"]);
        assert_eq!(t.row(1).unwrap().text(), "fghij");
        for (c, r) in [(8, 4), (3, 4), (20, 2), (5, 9)] {
            t.resize(c, r);
            assert_eq!(all(&t), ["abcdefghijkl", "xy"], "at {c}×{r}");
            assert_eq!((t.cx, t.screen_top() + t.cy + 1), (2, t.end()), "the cursor stays after xy at {c}×{r}");
        }
        // exactly full: the cursor waits at the edge, no empty row
        assert_eq!(all(&term(3, 3, "abc\r\nd")), ["abc", "d"]);
    }

    #[test]
    fn a_progress_bar_rewrites_its_line() {
        assert_eq!(all(&term(20, 3, "10 %\r\x1b[K50 %\r\x1b[K100 %\r\ndone")), ["100 %", "done"]);
        assert_eq!(all(&term(20, 4, "a\r\nb\r\nc\x1b[2A\rX\x1b[2B\rY")), ["X", "b", "Y"]);
    }

    #[test]
    fn colours_and_styles() {
        let t = term(40, 2, "\x1b[32;1mjulia>\x1b[0m \x1b[38;5;208mo\x1b[38;2;1;2;3mr\x1b[91;7mi\x1b[m.");
        let c = &t.row(0).unwrap().cells;
        assert_eq!((c[0].style.fg, c[0].style.bold), (Col::Idx(2), true));
        assert_eq!((c[6].style.fg, c[6].style.bold), (Col::Default, false));
        assert_eq!((c[7].style.fg, c[8].style.fg), (Col::Idx(208), Col::Rgb(1, 2, 3)));
        assert_eq!((c[9].style.fg, c[9].style.inverse, c[10].style), (Col::Idx(9), true, Style::default()));
    }

    #[test]
    fn wide_and_combining_characters() {
        let mut t = Term::new(10, 2);
        // one byte at a time: a character split over two reads
        for b in "θ漢x\u{302}ก\u{e35}".bytes() {
            t.feed(&[b]);
        }
        assert_eq!(all(&t), ["θ漢x\u{302}ก\u{e35}"]);
        assert_eq!(t.cx, 7);
        let r = t.row(0).unwrap();
        // drawn without a gap: the mark on its x, the ก after it
        assert_eq!((0..8).map(|x| r.seen(x)).collect::<Vec<_>>(), [0, 1, 2, 3, 4, 4, 5, 5]);
        assert_eq!((0..7).map(|v| r.column(v)).collect::<Vec<_>>(), [0, 1, 2, 3, 5, 7, 8]);
        // marks count as columns where a line wraps, as in Windows' console
        assert_eq!(all(&term(4, 3, "x\u{302}x\u{302}x\u{302}\r\nb")), ["x\u{302}x\u{302}x\u{302}", "b"]);
        assert_eq!(term(4, 3, "x\u{302}x\u{302}x\u{302}").cy, 1);
    }

    /// Windows' console fills a row, goes back to its last column and goes on writing there.
    #[test]
    fn backspace_after_a_full_row_stays_in_the_last_column() {
        let mut t = term(5, 4, "abc  \x08e");
        assert_eq!(all(&t), ["abc e"]);
        t.feed(b"\r\n\x1b[1;5Hend");
        assert_eq!(all(&t), ["abc end"]);
        assert_eq!(all(&term(5, 4, "abc\x08\x08x")), ["axc"]);
    }

    /// A wrapped line whose start has scrolled away: the screen keeps the rows Windows' console has, so its
    /// repaint after a resize does not write over another line.
    #[test]
    fn a_line_across_the_top_is_not_pulled_back_onto_the_screen() {
        let mut t = term(5, 3, "abcdefghij\r\nk\r\nl");
        assert_eq!((t.screen_top(), t.row(1).unwrap().text().as_str()), (1, "fghij"));
        t.resize(20, 3);
        assert_eq!(all(&t), ["abcdefghij", "k", "l"]);
        assert_eq!((t.screen_top(), t.row(1).unwrap().text().as_str(), t.cy), (1, "fghij", 2));
        t.feed(b"\x1b[Hfghij\x1b[K\r\nk\x1b[K\r\nl\x1b[K");
        assert_eq!(all(&t), ["abcdefghij", "k", "l"]);
        t.resize(4, 3);
        assert_eq!(all(&t), ["abcdefghij", "k", "l"]);
    }

    #[test]
    fn clearing_during_a_run_leaves_the_cursor_where_the_program_has_it() {
        let mut t = term(10, 4, "1\r\n2\r\n3\r\n4\r\n5\r\nab");
        t.clear_above();
        assert_eq!((t.cx, t.cy), (2, 3));
        t.feed(b"c\x1b[4;1HX\r\nend");
        assert_eq!(all(&t).join("|").trim_start_matches('|'), "Xbc|end");
    }

    #[test]
    fn clearing() {
        let mut t = term(10, 3, "old\r\nprompt\x1b[H\x1b[2Jnew");
        assert_eq!(all(&t), ["old", "prompt", "new"], "Ctrl+L keeps what was there above");
        t.clear_all();
        t.feed(b"\x1b[H\x1b[2J>");
        assert_eq!(all(&t), [">"], "the Clear button does not");
        t.fresh();
        t.feed(b"\x1b[2J\x1b[3J\x1b[Hx");
        assert_eq!(all(&t), ["x"]);
    }

    #[test]
    fn a_full_screen_program_leaves_the_text_as_it_was() {
        let t = term(10, 3, "a\r\nb\x1b[?1049h\x1b[H\x1b[2Jmenu\r\n\n\n\n\x1b[?1049lc");
        assert_eq!(all(&t), ["a", "bc"]);
    }

    #[test]
    fn titles_are_skipped_and_questions_answered() {
        let mut t = term(20, 2, "\x1b]0;a title\x07a\x1b]8;;http://x\x1b\\b\x1b(B\x1b[?2004hc");
        assert_eq!(all(&t), ["abc"]);
        t.feed(b"\x1b[c\x1b[6n");
        assert_eq!(t.reply, b"\x1b[?61;22c\x1b[1;4R");
    }

    #[test]
    fn insert_delete_and_regions() {
        assert_eq!(all(&term(10, 2, "abcd\x1b[3D\x1b[2P")), ["ad"]);
        assert_eq!(all(&term(10, 2, "abcd\x1b[3D\x1b[2@")), ["a  bcd"]);
        assert_eq!(all(&term(5, 4, "1\r\n2\r\n3\r\n4\x1b[2;3r\x1b[3;1H\n5")), ["1", "3", "5", "4"]);
        assert_eq!(all(&term(5, 4, "1\r\n2\r\n3\x1b[1;1H\x1b[M")), ["2", "3"]);
    }

    /// Odd sequences, sizes and bytes never panic.
    #[test]
    fn any_bytes_are_safe() {
        let mut x = 12345u32;
        let parts: [&[u8]; 16] = [b"\x1b[", b"\x1b", b";", b"999", b"H", b"J", b"L", b"M", b"r", b"P", b"@", b"abc", b"\r\n",
                                  "漢".as_bytes(), b"\xff\xe0", b"\x1b[?1049h"];
        let mut t = Term::new(7, 4);
        for _ in 0..40_000 {
            x = x.wrapping_mul(1664525).wrapping_add(1013904223);
            t.feed(parts[(x >> 20) as usize % 16]);
            if x >> 24 == 7 {
                t.resize((x >> 8) as usize % 30, (x >> 14) as usize % 12);
            }
            if x >> 24 == 9 {
                t.feed(b"\x1b[?1049l");
            }
        }
        all(&t);
    }
}
