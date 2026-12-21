//! Wire routing of the Model Builder canvas, in diagram coordinates (zoom 1): pure geometry on
//! `[f32; 2]` points and rectangles, so it can be tested without a window (WP34).
//!
//! A wire gets an orthogonal route between its ports (forward, same side or feedback lane, as
//! Simulink draws them). A route that would pass through a block or a block's name, or (a signal
//! wire) run along a frame wire, is searched again on the lines along the blocks' edges (F205).
//! Then a horizontal segment that would run on another source's wire is moved a little aside
//! (F116, F147). A wire the user placed
//! (`Wire::x` / `Wire::y`) is drawn where it was put.

use crate::scape::{BKind, Block, Diagram, PortKind, PortRef};

pub type P = [f32; 2];

/// An axis-aligned rectangle: min and max corners.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct R {
    pub min: P,
    pub max: P,
}

impl R {
    pub fn new(min: P, size: P) -> R {
        R { min, max: [min[0] + size[0], min[1] + size[1]] }
    }
    pub fn expand(&self, m: f32) -> R {
        R { min: [self.min[0] - m, self.min[1] - m], max: [self.max[0] + m, self.max[1] + m] }
    }
    /// The segment a–b (horizontal or vertical) passes through the inside of the rectangle.
    pub fn hit(&self, a: P, b: P) -> bool {
        let (x0, x1) = (a[0].min(b[0]), a[0].max(b[0]));
        let (y0, y1) = (a[1].min(b[1]), a[1].max(b[1]));
        x1 > self.min[0] && x0 < self.max[0] && y1 > self.min[1] && y0 < self.max[1]
    }
}

/// Lead-out stub at a port.
pub const LEAD: f32 = 14.0;
/// Blocks are kept this far from wires.
pub const CLEAR: f32 = 6.0;
/// A moved segment passes an obstacle at this distance.
pub const GAP: f32 = 12.0;
/// A signal wire keeps this far from a frame wire running alongside.
pub const FRAME_GAP: f32 = 12.0;

/// The block's rectangle.
pub fn block_rect(b: &Block) -> R {
    R::new(b.pos, [b.width(), b.height()])
}

/// Where the block's name (and a Gain's "K = …" line) is drawn under it: centred, about as wide
/// as its text (the font's average advance at 12 px, with the halo).
pub fn label_rect(b: &Block) -> R {
    let r = block_rect(b);
    let cx = (r.min[0] + r.max[0]) / 2.0;
    let mut w = b.name.chars().count() as f32 * 6.6 + 6.0;
    let mut h = 16.0;
    if matches!(b.kind, BKind::Gain { .. }) {
        if let BKind::Gain { k } = &b.kind {
            w = w.max(format!("K = {k}").chars().count().min(12) as f32 * 5.8 + 6.0);
        }
        h += 14.0;
    }
    R { min: [cx - w / 2.0, r.max[1] + 2.0], max: [cx + w / 2.0, r.max[1] + 3.0 + h] }
}

/// A masked subsystem draws its port names outside the block, above each port's wire (its title
/// fills the block): their rectangles (9.5 px text), so wires keep off them and Fit shows them
/// (F259, F303). Other blocks draw their port names inside: none.
pub fn port_label_rects(b: &Block) -> Vec<R> {
    if !matches!(&b.kind, BKind::Subsystem { mask: Some(_), .. }) {
        return vec![];
    }
    ports(b).into_iter().map(|(p, s)| {
        let w = p.name.chars().count() as f32 * 5.4 + 4.0;
        let (y0, y1) = (s[1] - 14.0, s[1] - 1.0);
        if p.right { R { min: [s[0] + 3.0, y0], max: [s[0] + 5.0 + w, y1] } } else { R { min: [s[0] - 5.0 - w, y0], max: [s[0] - 3.0, y1] } }
    }).collect()
}

/// The ports of `b` with their positions: on the left and right edges, evenly spaced; a flipped
/// block (Ctrl+I) has them on the other side.
pub fn ports(b: &Block) -> Vec<(crate::scape::Port, P)> {
    let r = block_rect(b);
    let ps = b.kind.ports();
    let nl = ps.iter().filter(|p| !p.right).count();
    let nr = ps.len() - nl;
    let h = r.max[1] - r.min[1];
    let (mut il, mut ir) = (0, 0);
    ps.into_iter().map(|mut p| {
        let (i, n) = if p.right { ir += 1; (ir, nr) } else { il += 1; (il, nl) };
        p.right ^= b.flip;
        let y = r.min[1] + h * i as f32 / (n + 1) as f32;
        let x = if p.right { r.max[0] } else { r.min[0] };
        (p, [x, y])
    }).collect()
}

/// The port of block `id` a wire from `from` connects to when it is dropped on the block's body
/// at `at` (as in Simulink): the nearest port that can take it (an output's wire an input, an
/// input's wire an output, a frame a frame, a terminal a terminal), of the inputs only a free one.
/// The error says why there is none.
pub fn port_for_drop(d: &Diagram, from: &PortRef, id: u32, at: P) -> Result<PortRef, String> {
    let b = d.block(id).ok_or("no such block")?;
    let fk = d.port(from).ok_or("no such port")?.kind;
    let want = match fk {
        PortKind::Out => PortKind::In,
        PortKind::In => PortKind::Out,
        k => k,
    };
    let fits: Vec<(crate::scape::Port, P)> = ports(b).into_iter().filter(|(p, _)| p.kind == want).collect();
    if fits.is_empty() {
        let what = match want {
            PortKind::In => "no input",
            PortKind::Out => "no output",
            PortKind::Frame => "no frame port",
            PortKind::Elec => "no electrical terminal",
        };
        return Err(format!("{} has {what} for this wire", b.name));
    }
    let taken = |p: &crate::scape::Port| p.kind == PortKind::In && d.wires.iter().any(|w| w.b.block == id && w.b.port == p.name);
    let dist = |q: P| (q[0] - at[0]).hypot(q[1] - at[1]);
    fits.iter().filter(|(p, _)| !taken(p)).min_by(|a, b| dist(a.1).total_cmp(&dist(b.1)))
        .map(|(p, _)| PortRef::new(id, &p.name))
        .ok_or_else(|| format!("every input of {} is connected: drop the wire on an input to replace its wire", b.name))
}

/// A port's position and whether it is on the block's right edge.
pub fn port_pos(d: &Diagram, r: &PortRef) -> Option<(P, bool)> {
    let b = d.block(r.block)?;
    ports(b).into_iter().find(|(p, _)| p.name == r.port).map(|(p, s)| (s, p.right))
}

/// Wire `i` is a forward one (out of a right-hand port into a left-hand one further right, or
/// mirrored) without a position set by the user: the x of its vertical segment.
fn auto_forward(d: &Diagram, i: usize) -> Option<f32> {
    let w = d.wires.get(i)?;
    if w.x.is_some() || w.y.is_some() || !w.pts.is_empty() {
        return None;
    }
    let (p1, r1) = port_pos(d, &w.a)?;
    let (p2, r2) = port_pos(d, &w.b)?;
    let (d1, d2) = (if r1 { 1.0 } else { -1.0 }, if r2 { 1.0 } else { -1.0 });
    let (a1, b1) = (p1[0] + d1 * LEAD, p2[0] + d2 * LEAD);
    let forward = (d1 > 0.0 && d2 < 0.0 && p1[0] + 8.0 <= p2[0]) || (d1 < 0.0 && d2 > 0.0 && p1[0] - 8.0 >= p2[0]);
    forward.then_some((a1 + b1) / 2.0)
}

/// Wire `i` is routed automatically as a forward wire (its trunk moves with a dragged branch dot).
pub fn is_auto_forward(d: &Diagram, i: usize) -> bool {
    auto_forward(d, i).is_some()
}

/// Where the shared trunk of the automatically routed wires leaving `a` goes: the middle of the
/// shortest one, so it is left of every destination. None: fewer than two such wires.
pub fn auto_branch_x(d: &Diagram, a: &PortRef) -> Option<f32> {
    let xs: Vec<f32> = (0..d.wires.len()).filter(|&i| d.wires[i].a == *a).filter_map(|i| auto_forward(d, i)).collect();
    if xs.len() < 2 {
        return None;
    }
    let right = port_pos(d, a).is_some_and(|p| p.1);
    Some(if right { xs.iter().cloned().fold(f32::MAX, f32::min) } else { xs.iter().cloned().fold(f32::MIN, f32::max) })
}

/// The basic orthogonal route of wire `lane` (where the user put it, else automatic).
pub fn basic(d: &Diagram, lane: usize) -> Option<Vec<P>> {
    let w = d.wires.get(lane)?;
    let (p1, r1) = port_pos(d, &w.a)?;
    let (p2, r2) = port_pos(d, &w.b)?;
    let (d1, d2) = (if r1 { 1.0 } else { -1.0 }, if r2 { 1.0 } else { -1.0 });
    let a1 = [p1[0] + d1 * LEAD, p1[1]];
    let b1 = [p2[0] + d2 * LEAD, p2[1]];
    if !w.pts.is_empty() {
        return Some(through(p1, d1, &w.pts, Some((p2, d2))));
    }
    if let Some(y) = w.y {
        return Some(vec![p1, a1, [a1[0], y], [b1[0], y], b1, p2]);
    }
    if let Some(x) = w.x {
        return Some(vec![p1, [x, p1[1]], [x, p2[1]], p2]);
    }
    // forward when the far port is ahead of this one, even if their stubs overlap (ports close
    // together): going round below both blocks would double back beside itself
    let forward = (d1 > 0.0 && d2 < 0.0 && p1[0] + 8.0 <= p2[0]) || (d1 < 0.0 && d2 > 0.0 && p1[0] - 8.0 >= p2[0]);
    Some(if forward {
        // several wires from one output share one vertical trunk (Simulink style, with a dot)
        let mx = auto_branch_x(d, &w.a).unwrap_or((a1[0] + b1[0]) / 2.0);
        vec![p1, [mx, p1[1]], [mx, p2[1]], p2]
    } else if d1 == d2 {
        let x = if d1 > 0.0 { a1[0].max(b1[0]) } else { a1[0].min(b1[0]) };
        vec![p1, [x, p1[1]], [x, p2[1]], p2]
    } else {
        // feedback: below both blocks and their names, one lane per wire
        let bot = |r: &PortRef| d.block(r.block).map(|b| label_rect(b).max[1]).unwrap_or(p1[1]);
        let y = bot(&w.a).max(bot(&w.b)) + 14.0 + 7.0 * (lane % 4) as f32;
        vec![p1, a1, [a1[0], y], [b1[0], y], b1, p2]
    })
}

/// The route through the bends the user placed while drawing a wire (N9): out of the port `p1`
/// (facing `d1`, +1 right) along its stub, then horizontally first to each bend, and into the far
/// port `end` (if any) vertically first, so it arrives level with that port.
pub fn through(p1: P, d1: f32, bends: &[P], end: Option<(P, f32)>) -> Vec<P> {
    let aligned = |c: P, q: P| (c[0] - q[0]).abs() < 0.01 || (c[1] - q[1]).abs() < 0.01;
    let mut v = vec![p1, [p1[0] + d1 * LEAD, p1[1]]];
    for q in bends {
        let c = v[v.len() - 1];
        if !aligned(c, *q) {
            v.push([q[0], c[1]]);
        }
        v.push(*q);
    }
    if let Some((p2, d2)) = end {
        let b1 = [p2[0] + d2 * LEAD, p2[1]];
        let c = v[v.len() - 1];
        if !aligned(c, b1) {
            v.push([c[0], b1[1]]);
        }
        v.push(b1);
        v.push(p2);
    }
    simplify(&mut v);
    v
}

/// What a wire must keep clear of: every block (inflated by `CLEAR`), every name label and every
/// port name drawn outside a block (F259).
pub fn obstacles(d: &Diagram) -> Vec<R> {
    let mut v = vec![];
    for b in &d.blocks {
        v.push(block_rect(b).expand(CLEAR));
        v.push(label_rect(b));
        v.extend(port_label_rects(b));
    }
    v
}

/// The obstacles segment `k` of a route with `n` points hits. The stubs at the ports start inside
/// their own block's margin: for the first and last segment the own block counts without it.
fn hits(obs: &[R], ends: (Option<R>, Option<R>), pts: &[P], k: usize) -> Vec<R> {
    let n = pts.len();
    let (a, b) = (pts[k], pts[k + 1]);
    let mut v = vec![];
    for o in obs {
        let own = (k == 0 && ends.0.is_some_and(|e| e.expand(CLEAR) == *o)) || (k + 2 == n && ends.1.is_some_and(|e| e.expand(CLEAR) == *o));
        let r = if own { o.expand(-CLEAR) } else { *o };
        if r.hit(a, b) {
            v.push(*o);
        }
    }
    v
}

fn horizontal(a: P, b: P) -> bool {
    (a[1] - b[1]).abs() < 0.01 && (a[0] - b[0]).abs() > 0.01
}

fn vertical(a: P, b: P) -> bool {
    (a[0] - b[0]).abs() < 0.01 && (a[1] - b[1]).abs() > 0.01
}

/// Move the horizontal segment `k` by `dy`. A segment that starts or ends at a port keeps a stub
/// of length `lead` there and jogs. Returns the index of the moved segment's end point, or None
/// when the segment is too short for the stubs.
pub fn offset_segment(pts: &mut Vec<P>, k: usize, dy: f32, lead: f32) -> Option<usize> {
    let n = pts.len();
    let (a, b) = (pts[k], pts[k + 1]);
    let dir = if b[0] >= a[0] { 1.0 } else { -1.0 };
    let (first, last) = (k == 0, k + 2 == n);
    let need = lead * (first as u8 + last as u8) as f32 + 2.0;
    if (b[0] - a[0]).abs() <= need {
        return None;
    }
    let mut mid = vec![];
    if first {
        let s = [a[0] + dir * lead, a[1]];
        mid.extend([a, s, [s[0], a[1] + dy]]);
    } else {
        mid.push([a[0], a[1] + dy]);
    }
    if last {
        let s = [b[0] - dir * lead, b[1]];
        mid.extend([[s[0], b[1] + dy], s, b]);
    } else {
        mid.push([b[0], b[1] + dy]);
    }
    let end = k + if first { 3 } else { 1 };
    pts.splice(k..=k + 1, mid);
    Some(end)
}

/// Drop points that do not turn the route (zero-length and straight-through), keeping the stubs at
/// the ports (the arrowhead and the branch dots use them).
fn simplify(pts: &mut Vec<P>) {
    let mut i = 1;
    while i + 1 < pts.len() {
        let (a, b, c) = (pts[i - 1], pts[i], pts[i + 1]);
        let same = (a[0] - b[0]).abs() < 0.01 && (a[1] - b[1]).abs() < 0.01;
        let straight = ((a[0] - b[0]).abs() < 0.01 && (b[0] - c[0]).abs() < 0.01)
            || ((a[1] - b[1]).abs() < 0.01 && (b[1] - c[1]).abs() < 0.01);
        if same || (straight && i != 1 && i + 2 != pts.len()) {
            pts.remove(i);
        } else {
            i += 1;
        }
    }
}

/// A frame wire's segment that signal wires must not run along.
type Seg = (P, P);

/// Segment a–b runs along one of the frame segments (parallel, closer than `FRAME_GAP`,
/// overlapping by more than 4).
fn along_frame(a: P, b: P, frames: &[Seg], gap: f32) -> bool {
    frames.iter().any(|(c, e)| {
        if horizontal(a, b) && horizontal(*c, *e) {
            (a[1] - c[1]).abs() < gap && a[0].max(b[0]).min(c[0].max(e[0])) - a[0].min(b[0]).max(c[0].min(e[0])) > 4.0
        } else if vertical(a, b) && vertical(*c, *e) {
            (a[0] - c[0]).abs() < gap && a[1].max(b[1]).min(c[1].max(e[1])) - a[1].min(b[1]).max(c[1].min(e[1])) > 4.0
        } else {
            false
        }
    })
}

/// The route is clear: no segment through an obstacle (the stubs may start inside their own
/// block's margin) and, for a signal wire, none but the stubs along a frame wire.
fn clear(pts: &[P], obs: &[R], ends: (Option<R>, Option<R>), frames: &[Seg]) -> bool {
    let n = pts.len();
    (0..n.saturating_sub(1)).all(|k| {
        let (a, b) = (pts[k], pts[k + 1]);
        let stub = k == 0 || k + 2 == n;
        hits(obs, ends, pts, k).is_empty() && (stub || !along_frame(a, b, frames, FRAME_GAP))
    })
}

/// The shortest clear orthogonal path (length plus a cost per bend) from the stub end `s` (left
/// moving in direction `d1` along x) to the stub end `g` (entered moving in direction −`d2`),
/// on the lines along the obstacles' edges (+ `GAP`). Only the obstacles near the two ends are
/// used. None when there is no such path.
fn search(s: P, d1: f32, g: P, d2: f32, obs: &[R], frames: &[Seg], gap: f32) -> Option<Vec<P>> {
    // near the ends first (quick); a long wire (a return into the plant after Arrange) may need
    // to go round blocks further away
    search_within(s, d1, g, d2, obs, frames, gap, 260.0).or_else(|| search_within(s, d1, g, d2, obs, frames, gap, 1200.0))
}

#[allow(clippy::too_many_arguments)]
fn search_within(s: P, d1: f32, g: P, d2: f32, obs: &[R], frames: &[Seg], gap: f32, reach: f32) -> Option<Vec<P>> {
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;
    const BEND: f32 = 40.0;
    #[allow(non_snake_case)]
    let REACH = reach;
    let bx = (s[0].min(g[0]) - REACH, s[0].max(g[0]) + REACH);
    let by = (s[1].min(g[1]) - REACH, s[1].max(g[1]) + REACH);
    let near: Vec<R> = obs.iter().filter(|o| o.max[0] > bx.0 && o.min[0] < bx.1 && o.max[1] > by.0 && o.min[1] < by.1)
        .copied().collect();
    let mut xs = vec![s[0], g[0], (s[0] + g[0]) / 2.0];
    let mut ys = vec![s[1], g[1], (s[1] + g[1]) / 2.0];
    for o in &near {
        xs.extend([o.min[0] - GAP, o.max[0] + GAP]);
        ys.extend([o.min[1] - GAP, o.max[1] + GAP]);
    }
    let fix = |v: &mut Vec<f32>| {
        v.sort_by(f32::total_cmp);
        v.dedup_by(|a, b| (*a - *b).abs() < 0.5);
    };
    fix(&mut xs);
    fix(&mut ys);
    let idx = |v: &[f32], x: f32| v.iter().position(|q| (q - x).abs() < 0.5);
    let (sx, sy, gx, gy) = (idx(&xs, s[0])?, idx(&ys, s[1])?, idx(&xs, g[0])?, idx(&ys, g[1])?);
    let (nx, ny) = (xs.len(), ys.len());
    let inside_at = |p: P| near.iter().any(|o| o.hit(p, p));
    if inside_at(s) || inside_at(g) {
        return None;
    }
    // each point and each edge between neighbouring grid points is tested once (0 unknown, 1 free,
    // 2 blocked): a point is reached in up to 4 directions
    let mut node_m = vec![0u8; nx * ny];
    let mut edge_m = vec![0u8; nx * ny * 2];
    let mut open = |ix: usize, iy: usize, jx: usize, jy: usize| -> bool {
        let n = jy * nx + jx;
        if node_m[n] == 0 {
            node_m[n] = if inside_at([xs[jx], ys[jy]]) { 2 } else { 1 };
        }
        if node_m[n] == 2 {
            return false;
        }
        let (lx, ly, hz) = (ix.min(jx), iy.min(jy), iy == jy);
        let e = (ly * nx + lx) * 2 + hz as usize;
        if edge_m[e] == 0 {
            let (a, b) = ([xs[ix], ys[iy]], [xs[jx], ys[jy]]);
            let free = !near.iter().any(|o| o.hit(a, b)) && !along_frame(a, b, frames, gap);
            edge_m[e] = if free { 1 } else { 2 };
        }
        edge_m[e] == 1
    };
    // A*: the distance left (no bends counted) never overestimates
    let (gxv, gyv) = (g[0], g[1]);
    let h = |x: f32, y: f32| (x - gxv).abs() + (y - gyv).abs();
    // directions: 0 +x, 1 −x, 2 +y, 3 −y
    let step = [(1i32, 0i32), (-1, 0), (0, 1), (0, -1)];
    let opposite = |d: usize| d ^ 1;
    let key = |ix: usize, iy: usize, d: usize| (iy * nx + ix) * 4 + d;
    let mut best = vec![f32::INFINITY; nx * ny * 4];
    let mut prev = vec![usize::MAX; nx * ny * 4];
    let mut heap = BinaryHeap::new();
    let d0 = if d1 > 0.0 { 0 } else { 1 };
    best[key(sx, sy, d0)] = 0.0;
    heap.push(Reverse((h(s[0], s[1]).to_bits(), key(sx, sy, d0))));
    let end_dir = if d2 > 0.0 { 1 } else { 0 };
    let mut found = None;
    while let Some(Reverse((f, k))) = heap.pop() {
        let f = f32::from_bits(f);
        if found.is_some_and(|(fc, _)| f >= fc) {
            break;
        }
        let (cell, d) = (k / 4, k % 4);
        let (ix, iy) = (cell % nx, cell / nx);
        let c = best[k];
        if f > c + h(xs[ix], ys[iy]) + 1e-3 {
            continue;
        }
        if ix == gx && iy == gy {
            // the last move into the port's stub is horizontal, towards the port
            let extra = if d == end_dir { 0.0 } else if d == opposite(end_dir) { continue } else { BEND };
            if found.is_none_or(|(fc, _)| c + extra < fc) {
                found = Some((c + extra, k));
            }
            continue;
        }
        for (nd, (dx, dy)) in step.iter().enumerate() {
            if nd == opposite(d) {
                continue;
            }
            let (jx, jy) = (ix as i32 + dx, iy as i32 + dy);
            if jx < 0 || jy < 0 || jx >= nx as i32 || jy >= ny as i32 {
                continue;
            }
            let (jx, jy) = (jx as usize, jy as usize);
            if !open(ix, iy, jx, jy) {
                continue;
            }
            let (a, b) = ([xs[ix], ys[iy]], [xs[jx], ys[jy]]);
            let len = (b[0] - a[0]).abs() + (b[1] - a[1]).abs();
            let nc = c + len + if nd == d { 0.0 } else { BEND };
            let nk = key(jx, jy, nd);
            if nc < best[nk] {
                best[nk] = nc;
                prev[nk] = k;
                heap.push(Reverse(((nc + h(b[0], b[1])).to_bits(), nk)));
            }
        }
    }
    let (_, mut k) = found?;
    let mut path = vec![];
    loop {
        let cell = k / 4;
        path.push([xs[cell % nx], ys[cell / nx]]);
        if prev[k] == usize::MAX {
            break;
        }
        k = prev[k];
    }
    path.reverse();
    Some(path)
}

/// Every wire's route in diagram coordinates. A wire keeps its usual route (forward, same side or
/// feedback lane) when that is clear; one that would pass through a block, a block's name or (a
/// signal wire) along a frame wire is routed around them instead (F205). A wire the user placed is
/// left as it is. Then a horizontal segment that would run on another source's wire (within 3,
/// overlapping) is moved 8 aside, signal and frame wires alike (F116, F147).
pub fn routes(d: &Diagram) -> Vec<Option<Vec<P>>> {
    let obs = obstacles(d);
    let n = d.wires.len();
    let frame = |i: usize| d.port(&d.wires[i].a).is_some_and(|p| p.kind == PortKind::Frame);
    let user = |i: usize| d.wires[i].x.is_some() || d.wires[i].y.is_some() || !d.wires[i].pts.is_empty();
    let ends = |i: usize| (d.block(d.wires[i].a.block).map(block_rect), d.block(d.wires[i].b.block).map(block_rect));
    // which way each end's port faces (+1: right edge)
    let side = |r: &PortRef| if port_pos(d, r).is_some_and(|p| p.1) { 1.0 } else { -1.0 };
    let mut rs: Vec<Option<Vec<P>>> = (0..n).map(|i| basic(d, i)).collect();
    let reroute = |pts: &mut Vec<P>, i: usize, frames: &[Seg]| {
        if clear(pts, &obs, ends(i), frames) {
            return;
        }
        let (p1, p2) = (pts[0], pts[pts.len() - 1]);
        let (d1, d2) = (side(&d.wires[i].a), side(&d.wires[i].b));
        // the standard stubs first; a longer or shorter one when another wire runs at its end
        let stubs = [(LEAD, LEAD), (LEAD, LEAD + 8.0), (LEAD + 8.0, LEAD), (LEAD + 8.0, LEAD + 8.0), (LEAD, LEAD + 16.0),
                     (LEAD + 16.0, LEAD), (LEAD - 6.0, LEAD - 6.0)];
        // where frame wires crowd a port, a signal wire may pass them closer (never on them)
        let found = [FRAME_GAP, 5.0].iter().find_map(|gap| stubs.iter().find_map(|(l1, l2)| {
            search([p1[0] + d1 * l1, p1[1]], d1, [p2[0] + d2 * l2, p2[1]], d2, &obs, frames, *gap)
        }));
        if let Some(mid) = found {
            let mut v = vec![p1];
            v.extend(mid);
            v.push(p2);
            simplify(&mut v);
            *pts = v;
        }
    };
    // frame wires first (they define the mechanism), then the signal wires around them
    for i in (0..n).filter(|&i| frame(i) && !user(i)) {
        if let Some(pts) = rs[i].as_mut() {
            reroute(pts, i, &[]);
        }
    }
    let frames: Vec<Seg> = (0..n).filter(|&i| frame(i)).filter_map(|i| rs[i].as_ref())
        .flat_map(|pts| pts.windows(2).map(|s| (s[0], s[1])).collect::<Vec<_>>()).collect();
    for i in (0..n).filter(|&i| !frame(i) && !user(i)) {
        if let Some(pts) = rs[i].as_mut() {
            reroute(pts, i, &frames);
        }
    }
    // a wire drawn bend by bend (N9) keeps the user's bends, but its last leg into the port is
    // made by the program: where that leg would pass a block (or enter the port from behind its
    // block), it goes around, as an automatic wire does
    for i in (0..n).filter(|&i| !d.wires[i].pts.is_empty()) {
        if let Some(pts) = rs[i].as_mut() {
            let fr: &[Seg] = if frame(i) { &[] } else { &frames };
            repair_tail(pts, &d.wires[i].pts, side(&d.wires[i].b), ends(i).1, &obs, fr);
        }
    }
    // wires of different sources do not run on each other
    let off = 8.0;
    let lead = 10.0;
    let mut placed: Vec<(PortRef, f32, f32, f32)> = vec![];
    for i in 0..n {
        let Some(mut pts) = rs[i].take() else { continue };
        let src = &d.wires[i].a;
        let mut k = 0;
        while k + 1 < pts.len() {
            let (a, b) = (pts[k], pts[k + 1]);
            if horizontal(a, b) {
                let (x0, x1) = (a[0].min(b[0]), a[0].max(b[0]));
                let clash = |y: f32| placed.iter().any(|(s, py, p0, p1)| s != src && (py - y).abs() <= 3.0
                                                         && x1.min(*p1) - x0.max(*p0) > 4.0);
                // a step aside must not put the segment into a block
                let free = |y: f32| !obs.iter().any(|o| o.hit([x0 + 0.5, y], [x1 - 0.5, y]));
                if clash(a[1]) {
                    let dy = [1.0, -1.0, 2.0, -2.0, 3.0].iter().map(|m| m * off).find(|d| !clash(a[1] + d) && free(a[1] + d));
                    if let Some(end) = dy.and_then(|dd| offset_segment(&mut pts, k, dd, lead)) {
                        k = end;
                        continue;
                    }
                }
            }
            k += 1;
        }
        for s in pts.windows(2) {
            if horizontal(s[0], s[1]) {
                placed.push((src.clone(), s[0][1], s[0][0].min(s[1][0]), s[0][0].max(s[1][0])));
            }
        }
        rs[i] = Some(pts);
    }
    // F259: each wire gets its own vertical track: a vertical segment that runs on another
    // source's vertical (within 3, overlapping by more than 10) moves sideways, where its
    // neighbouring segments keep their direction and nothing is in the way
    let frames: Vec<Seg> = (0..n).filter(|&i| frame(i)).filter_map(|i| rs[i].as_ref())
        .flat_map(|pts| pts.windows(2).map(|s| (s[0], s[1])).collect::<Vec<_>>()).collect();
    let mut vplaced: Vec<(usize, f32, f32, f32)> = vec![];
    // every segment drawn so far, to choose the side that crosses the fewest of them
    let mut segs: Vec<(PortRef, P, P)> = vec![];
    let crossings = |segs: &[(PortRef, P, P)], src: &PortRef, pts: &[P], ks: std::ops::RangeInclusive<usize>| -> usize {
        ks.map(|j| segs.iter().filter(|(s, c, e)| s != src && crosses(pts[j], pts[j + 1], *c, *e)).count()).sum()
    };
    for i in 0..n {
        let Some(mut pts) = rs[i].take() else { continue };
        let src = d.wires[i].a.clone();
        if !user(i) {
            let np = pts.len();
            for k in 1..np.saturating_sub(2) {
                let (a, b) = (pts[k], pts[k + 1]);
                if !vertical(a, b) {
                    continue;
                }
                let (y0, y1) = (a[1].min(b[1]), a[1].max(b[1]));
                let clash = |x: f32| vplaced.iter().any(|(j, px, p0, p1)| !same_net(d, *j, i) && (px - x).abs() <= 3.0
                                                         && y1.min(*p1) - y0.max(*p0) > 10.0);
                if !clash(a[0]) {
                    continue;
                }
                let ok = |pts: &[P]| {
                    // the stubs keep pointing out of their ports
                    let d1 = side(&d.wires[i].a);
                    let d2 = side(&d.wires[i].b);
                    (pts[1][0] - pts[0][0]) * d1 >= 6.0 && (pts[np - 2][0] - pts[np - 1][0]) * d2 >= 6.0
                        && (k - 1..=k + 1).all(|j| hits(&obs, ends(i), pts, j).is_empty()
                            && (frame(i) || j == 0 || j + 2 == np || !along_frame(pts[j], pts[j + 1], &frames, 5.0)))
                };
                // the free place nearest the old track that crosses the fewest wires
                let mut best: Option<(usize, Vec<P>)> = None;
                for dx in [8.0, -8.0, 16.0, -16.0, 24.0, -24.0, 32.0, -32.0] {
                    if clash(a[0] + dx) {
                        continue;
                    }
                    let mut t = pts.clone();
                    t[k][0] += dx;
                    t[k + 1][0] += dx;
                    if ok(&t) {
                        let c = crossings(&segs, &src, &t, k - 1..=k + 1);
                        if best.as_ref().is_none_or(|(bc, _)| c < *bc) {
                            best = Some((c, t));
                        }
                    }
                }
                if let Some((_, t)) = best {
                    pts = t;
                }
            }
        }
        for s in pts.windows(2) {
            if vertical(s[0], s[1]) {
                vplaced.push((i, s[0][0], s[0][1].min(s[1][1]), s[0][1].max(s[1][1])));
            }
            segs.push((src.clone(), s[0], s[1]));
        }
        rs[i] = Some(pts);
    }
    rs
}

/// The leg of a hand-drawn route `pts` from its last user bend (one of `bends`) into the end port
/// (facing `d2`; its block `end`): searched again around the obstacles when it is not clear.
fn repair_tail(pts: &mut Vec<P>, bends: &[P], d2: f32, end: Option<R>, obs: &[R], frames: &[Seg]) {
    let near = |a: P, b: P| (a[0] - b[0]).abs() < 0.01 && (a[1] - b[1]).abs() < 0.01;
    let n = pts.len();
    let Some(k) = (0..n.saturating_sub(1)).rev().find(|&k| bends.iter().any(|b| near(*b, pts[k]))) else { return };
    if clear(&pts[k..], obs, (None, end), frames) {
        return;
    }
    let (s, p2) = (pts[k], pts[n - 1]);
    for gap in [FRAME_GAP, 5.0] {
        for lead in [LEAD, LEAD + 8.0, LEAD + 16.0] {
            let g = [p2[0] + d2 * lead, p2[1]];
            // leave the bend towards the port's side, or straight at it
            let d1 = if (g[0] - s[0]).abs() < 0.5 { -d2 } else { (g[0] - s[0]).signum() };
            if let Some(mid) = search(s, d1, g, d2, obs, frames, gap) {
                let mut v: Vec<P> = pts[..k].to_vec();
                v.push(s);
                v.extend(mid);
                v.push(p2);
                v.dedup_by(|a, b| near(*a, *b));
                simplify(&mut v);
                *pts = v;
                return;
            }
        }
    }
}

/// A cheap fingerprint of what the routes depend on (block ids, kinds' ports, positions, flips,
/// names; wires and their placements): the canvas re-routes only when it changes.
pub fn fingerprint(d: &Diagram) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    for b in &d.blocks {
        b.id.hash(&mut h);
        b.pos[0].to_bits().hash(&mut h);
        b.pos[1].to_bits().hash(&mut h);
        b.flip.hash(&mut h);
        b.name.hash(&mut h);
        b.height().to_bits().hash(&mut h);
        b.width().to_bits().hash(&mut h);
        for p in b.kind.ports() {
            p.name.hash(&mut h);
            p.right.hash(&mut h);
            (p.kind == PortKind::Frame).hash(&mut h);
        }
        if let BKind::Gain { k } = &b.kind {
            k.to_bits().hash(&mut h);
        }
    }
    for w in &d.wires {
        (w.a.block, &w.a.port, w.b.block, &w.b.port).hash(&mut h);
        w.x.map(f32::to_bits).hash(&mut h);
        w.y.map(f32::to_bits).hash(&mut h);
        for p in &w.pts {
            (p[0].to_bits(), p[1].to_bits()).hash(&mut h);
        }
    }
    h.finish()
}

/// What is wrong with the routes of `d` (WP34's acceptance): automatic segments through a block
/// (inflated by `CLEAR` - 1) or a name label, and signal segments running on a frame segment
/// (parallel, within 3, overlapping by more than 4). Empty when the drawing is clean.
pub fn problems(d: &Diagram) -> Vec<String> {
    let rs = routes(d);
    let mut v = vec![];
    let name = |id: u32| d.block(id).map_or("?".to_string(), |b| b.name.clone());
    let wname = |i: usize| format!("{}.{} → {}.{}", name(d.wires[i].a.block), d.wires[i].a.port, name(d.wires[i].b.block), d.wires[i].b.port);
    for (i, r) in rs.iter().enumerate() {
        let Some(pts) = r else { continue };
        if d.wires[i].x.is_some() || d.wires[i].y.is_some() {
            continue;
        }
        let n = pts.len();
        for k in 0..n - 1 {
            let (a, b) = (pts[k], pts[k + 1]);
            for blk in &d.blocks {
                let own = (k == 0 && blk.id == d.wires[i].a.block) || (k + 2 == n && blk.id == d.wires[i].b.block);
                let r = block_rect(blk).expand(if own { -0.5 } else { CLEAR - 1.0 });
                if r.hit(a, b) {
                    v.push(format!("{} crosses block {} ({a:?} → {b:?})", wname(i), blk.name));
                }
                if label_rect(blk).expand(-1.0).hit(a, b) {
                    v.push(format!("{} crosses the name of {} ({a:?} → {b:?})", wname(i), blk.name));
                }
                for (pr, (p, _)) in port_label_rects(blk).iter().zip(ports(blk)) {
                    if pr.expand(-1.0).hit(a, b) {
                        v.push(format!("{} crosses the port name {}.{} ({a:?} → {b:?})", wname(i), blk.name, p.name));
                    }
                }
            }
        }
    }
    // F259: wires of different sources do not share a vertical track (more than 10 long)
    let auto = |i: usize| d.wires[i].x.is_none() && d.wires[i].y.is_none();
    for i in (0..rs.len()).filter(|&i| auto(i)) {
        for j in (i + 1..rs.len()).filter(|&j| auto(j) && !same_net(d, i, j)) {
            let (Some(pi), Some(pj)) = (&rs[i], &rs[j]) else { continue };
            let shared = pi.windows(2).any(|s| pj.windows(2).any(|t| vertical(s[0], s[1]) && vertical(t[0], t[1])
                && (s[0][0] - t[0][0]).abs() <= 3.0
                && s[0][1].max(s[1][1]).min(t[0][1].max(t[1][1])) - s[0][1].min(s[1][1]).max(t[0][1].min(t[1][1])) > 10.0));
            if shared {
                v.push(format!("{} and {} share a vertical track", wname(i), wname(j)));
            }
        }
    }
    let frame = |i: usize| d.port(&d.wires[i].a).is_some_and(|p| p.kind == PortKind::Frame);
    for i in (0..rs.len()).filter(|&i| !frame(i)) {
        let Some(pi) = &rs[i] else { continue };
        for j in (0..rs.len()).filter(|&j| frame(j)) {
            let Some(pj) = &rs[j] else { continue };
            for s in pi.windows(2) {
                for t in pj.windows(2) {
                    if runs_on(s[0], s[1], t[0], t[1]) {
                        v.push(format!("{} runs on the frame wire {}", wname(i), wname(j)));
                    }
                }
            }
        }
    }
    v
}

/// Wires `i` and `j` carry the same thing: one output, or frame (or electrical) wires that
/// meet at a port, which are one physical node, drawn like a branch.
fn same_net(d: &Diagram, i: usize, j: usize) -> bool {
    let (a, b) = (&d.wires[i], &d.wires[j]);
    if a.a == b.a {
        return true;
    }
    let physical = |w: &crate::scape::Wire| d.port(&w.a).is_some_and(|p| matches!(p.kind, PortKind::Frame | PortKind::Elec));
    physical(a) && physical(b) && (a.b == b.b || a.a == b.b || a.b == b.a)
}

/// A horizontal and a vertical segment cross inside both (not at an end).
pub fn crosses(a: P, b: P, c: P, e: P) -> bool {
    let (h, v) = if horizontal(a, b) && vertical(c, e) { ((a, b), (c, e)) } else if vertical(a, b) && horizontal(c, e) { ((c, e), (a, b)) } else { return false };
    let (x, y) = (v.0[0], h.0[1]);
    x > h.0[0].min(h.1[0]) + 0.5 && x < h.0[0].max(h.1[0]) - 0.5 && y > v.0[1].min(v.1[1]) + 0.5 && y < v.0[1].max(v.1[1]) - 0.5
}

/// Two segments are parallel, within 3 of each other and overlap by more than 4.
fn runs_on(a: P, b: P, c: P, e: P) -> bool {
    if horizontal(a, b) && horizontal(c, e) {
        (a[1] - c[1]).abs() <= 3.0 && a[0].max(b[0]).min(c[0].max(e[0])) - a[0].min(b[0]).max(c[0].min(e[0])) > 4.0
    } else if vertical(a, b) && vertical(c, e) {
        (a[0] - c[0]).abs() <= 3.0 && a[1].max(b[1]).min(c[1].max(e[1])) - a[1].min(b[1]).max(c[1].min(e[1])) > 4.0
    } else {
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_segment_through_a_block_goes_around() {
        // a wire whose straight path passes through an obstacle is moved off it
        let obs = vec![R::new([100.0, 80.0], [96.0, 46.0]).expand(CLEAR)];
        let mid = search([14.0, 100.0], 1.0, [286.0, 100.0], -1.0, &obs, &[], FRAME_GAP).unwrap();
        let mut pts = vec![[0.0, 100.0]];
        pts.extend(mid);
        pts.push([300.0, 100.0]);
        assert!(pts.windows(2).all(|s| !obs[0].hit(s[0], s[1])), "{pts:?}");
        assert_eq!(pts.first(), Some(&[0.0, 100.0]));
        assert_eq!(pts.last(), Some(&[300.0, 100.0]));
    }
}

#[cfg(test)]
mod wp48_tests {
    use super::*;
    use crate::scape::{BKind, Diagram};

    /// WP48 (F259): two wires from different sources into one block each get their own vertical
    /// track; the check reports a shared one.
    #[test]
    fn wires_into_one_block_get_their_own_tracks() {
        let mut d = Diagram::new();
        // both run down into S: their verticals would overlap on one track
        let a = d.add_named("A", BKind::Constant { v: 1.0 }, [0.0, 0.0]);
        let b = d.add_named("B", BKind::Constant { v: 2.0 }, [0.0, 70.0]);
        let s = d.add_named("S", BKind::Sum { signs: "++".into() }, [300.0, 250.0]);
        d.connect(PortRef::new(a, "y"), PortRef::new(s, "in1")).unwrap();
        d.connect(PortRef::new(b, "y"), PortRef::new(s, "in2")).unwrap();
        let rs = routes(&d);
        let xs: Vec<f32> = rs.iter().map(|r| {
            let p = r.as_ref().unwrap();
            p.windows(2).find(|w| vertical(w[0], w[1])).map(|w| w[0][0]).unwrap()
        }).collect();
        assert!((xs[0] - xs[1]).abs() > 3.0, "{xs:?}");
        // and they do not cross
        let (p, q) = (rs[0].as_ref().unwrap(), rs[1].as_ref().unwrap());
        assert!(!p.windows(2).any(|s| q.windows(2).any(|t| crosses(s[0], s[1], t[0], t[1]))), "{p:?} {q:?}");
        assert!(problems(&d).is_empty(), "{:?}", problems(&d));
    }
}
