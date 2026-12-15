//! Bevel of edges and of vertices.
//!
//! Each vertex a bevel touches is replaced by new points: one per run of faces between two
//! bevelled edges, where the edges' offset lines meet (inside the face when the run is a
//! single face), or, where a lone strip ends, one slid along each other edge, as Blender
//! places them. Each bevelled edge becomes a strip of faces following the profile between its
//! two offset lines, and the hole left where strips end is closed by a corner patch.

use std::collections::{BTreeSet, HashMap};
use std::f64::consts::FRAC_PI_2;

use polyforge_mesh::{Edge, M3, Mesh, Sel, Topology, V3, ek};

use crate::{Result, patch, util};

/// The faces around a vertex in winding order: each face's out-edge at the vertex is the
/// next face's in-edge. `ends[i]` is the far end of face i's in-edge; an open fan (at the mesh
/// boundary) has one more, the far end of the last face's out-edge.
struct Fan {
    faces: Vec<usize>,
    ends: Vec<usize>,
    closed: bool,
}

impl Fan {
    /// Index in `ends` of face i's out-edge.
    fn out(&self, i: usize) -> usize {
        if self.closed { (i + 1) % self.faces.len() } else { i + 1 }
    }
}

fn fan(m: &Mesh, t: &Topology, v: usize, op: &str) -> Result<Fan> {
    let bad = || format!("{op}: vertex {v} is not manifold (its faces do not form one consistently wound fan); leave it out");
    let mut fs = t.vert_faces[v].clone();
    fs.sort_unstable();
    fs.dedup();
    if fs.is_empty() {
        return Err(format!("{op}: vertex {v} has no faces; only vertices of faces can be bevelled"));
    }
    // (face, previous vertex, next vertex) at each corner on v
    let corners: Vec<(usize, usize, usize)> = fs
        .iter()
        .map(|&f| {
            let vs = &m.faces[f].verts;
            let (k, c) = (vs.len(), m.faces[f].corner_of(v).unwrap());
            (f, vs[(c + k - 1) % k], vs[(c + 1) % k])
        })
        .collect();
    let mut by_prev = HashMap::new();
    for (i, c) in corners.iter().enumerate() {
        if by_prev.insert(c.1, i).is_some() {
            return Err(bad());
        }
    }
    let nexts: BTreeSet<usize> = corners.iter().map(|c| c.2).collect();
    let open_start = corners.iter().position(|c| !nexts.contains(&c.1));
    let start = open_start.unwrap_or(0);
    let (mut order, mut closed) = (vec![start], false);
    while let Some(&i) = by_prev.get(&corners[*order.last().unwrap()].2) {
        if i == start {
            closed = true;
            break;
        }
        if order.contains(&i) {
            return Err(bad());
        }
        order.push(i);
    }
    if order.len() != corners.len() || (!closed && open_start.is_none()) {
        return Err(bad());
    }
    let mut ends: Vec<usize> = order.iter().map(|&i| corners[i].1).collect();
    if !closed {
        ends.push(corners[*order.last().unwrap()].2);
    }
    Ok(Fan { faces: order.iter().map(|&i| corners[i].0).collect(), ends, closed })
}

/// How one vertex is cut: which fan edges are bevelled, the new points (as offsets from the
/// vertex at unit width), the points that replace the vertex in each fan face (in the face's
/// winding), and the point each unbevelled fan edge now ends at.
struct Cut {
    v: usize,
    fan: Fan,
    bev: Vec<bool>,
    offs: Vec<V3>,
    seqs: Vec<Vec<usize>>,
    ends_at: Vec<Option<usize>>,
}

fn plan_cut(m: &Mesh, t: &Topology, v: usize, bevelled: &BTreeSet<Edge>) -> Result<Cut> {
    let fan = fan(m, t, v, "bevel_edges")?;
    let (nf, ne) = (fan.faces.len(), fan.ends.len());
    if fan.closed && nf < 3 {
        return Err(format!("bevel_edges: vertex {v} has only {nf} edges; each end of a bevelled edge needs at least 3"));
    }
    let p = m.verts[v];
    let bev: Vec<bool> = fan.ends.iter().map(|&x| bevelled.contains(&ek(v, x))).collect();
    let dir = |j: usize| (m.verts[fan.ends[j]] - p).normalize_or_zero();
    let normals: Vec<V3> = fan.faces.iter().map(|&f| m.face_normal(f)).collect();
    // Unit normals, inside each fan face, of its in-edge and its out-edge, pointing into it.
    let inner: Vec<(V3, V3)> = (0..nf)
        .map(|i| (util::inward(normals[i], m.verts[fan.ends[i]], p), util::inward(normals[i], p, m.verts[fan.ends[fan.out(i)]])))
        .collect();
    let (mut offs, mut ends_at, mut seqs) = (vec![], vec![None; ne], vec![vec![]; nf]);
    let sel: Vec<usize> = (0..ne).filter(|&j| bev[j]).collect();
    if fan.closed && sel.len() == 1 {
        // A strip ends here. As in Blender, a point slides along every other edge: to the
        // strip's side lines on the two edges beside it, by the width on the rest.
        let j0 = sel[0];
        for j in (0..ne).filter(|&j| j != j0) {
            ends_at[j] = Some(offs.len());
            offs.push(if j == fan.out(j0) {
                slide(dir(j), inner[j0].0)
            } else if fan.out(j) == j0 {
                slide(dir(j), inner[j].1)
            } else {
                dir(j)
            });
        }
        for (i, seq) in seqs.iter_mut().enumerate() {
            *seq = [i, fan.out(i)].into_iter().filter_map(|j| ends_at[j]).collect();
        }
    } else {
        // Each run of faces between two bevelled edges (or a bevelled edge and the mesh
        // boundary) shares one point, the width away from the bevelled edges beside it.
        let start = if fan.closed { sel[0] } else { 0 };
        let mut run = vec![];
        for step in 0..nf {
            let i = (start + step) % nf;
            run.push(i);
            let (first, last) = (run[0], fan.out(i));
            if !bev[last] && step + 1 < nf {
                continue;
            }
            let id = offs.len();
            offs.push(match (bev[first], bev[last]) {
                (true, true) => {
                    // Where the side lines meet, dropped onto the run's middle face(s) as
                    // Blender does (a no-op when the run is one face or flat).
                    let off = util::miter(inner[first].0, inner[i].1);
                    let mid = &run[(run.len() - 1) / 2..=run.len() / 2];
                    mid.iter().map(|&f| off - normals[f] * off.dot(normals[f])).sum::<V3>() / mid.len() as f64
                }
                (true, false) => slide(dir(last), inner[first].0),
                _ => slide(dir(first), inner[i].1),
            });
            for &f in &run {
                seqs[f] = vec![id];
            }
            for j in run[1..].iter().copied().chain([first, last]).filter(|&j| !bev[j]) {
                ends_at[j] = Some(id);
            }
            run.clear();
        }
    }
    Ok(Cut { v, fan, bev, offs, seqs, ends_at })
}

/// Unit-width offset along an unbevelled edge (unit direction `along`) to the offset line of
/// the bevelled edge whose in-face normal is `inward`; straight or reflex corners fall back
/// to the perpendicular offset.
fn slide(along: V3, inward: V3) -> V3 {
    let c = along.dot(inward);
    if c > 0.05 { along / c } else { inward }
}

/// Link from one new point around a vertex to the next: across bevelled fan edge i (the gap
/// its strip's profile fills) or along the new side of fan face i.
#[derive(Clone, Copy)]
enum Link {
    Gap(usize),
    Face(usize),
}

/// The distinct new points around a cut vertex in fan order, and the link from each to the
/// next (cyclic for a closed fan).
fn ring(c: &Cut) -> (Vec<usize>, Vec<Link>) {
    let (mut pts, mut links) = (vec![], vec![]);
    for (i, seq) in c.seqs.iter().enumerate() {
        if pts.is_empty() {
            pts.push(seq[0]);
        } else if c.bev[i] {
            links.push(Link::Gap(i));
            pts.push(seq[0]);
        } // else seq[0] is the previous point, shared across an unbevelled edge
        for &q in &seq[1..] {
            links.push(Link::Face(i));
            pts.push(q);
        }
    }
    if c.fan.closed {
        if c.bev[0] {
            links.push(Link::Gap(0));
        } else {
            pts.pop();
        }
    }
    (pts, links)
}

/// Blender's superellipse profile in the corner frame, from (1, 0) to (0, 1) at even arc
/// length: 0.5 is the quarter circle, 0.25 a straight line, 1 the square corner, 0 the
/// opposite corner. Its midpoint lands on (√p, √p), as Blender's does.
fn profile_samples(p: f64, s: usize) -> Vec<(f64, f64)> {
    if (p - 0.5).abs() < 1e-9 {
        return (0..=s).map(|i| (FRAC_PI_2 * i as f64 / s as f64).sin_cos()).map(|(y, x)| (x, y)).collect();
    }
    // shortcut: even arc length; Blender's spacing of non-round profiles differs by about
    // 0.004 of the width, match its sampler if exact positions matter.
    let e = if p <= 0.0 { 60.0 } else { (-p.log2()).min(60.0) };
    const N: usize = 1024;
    let curve: Vec<(f64, f64)> = (0..=N)
        .map(|i| match i {
            0 => (1.0, 0.0),
            N => (0.0, 1.0),
            _ => {
                let (y, x) = (FRAC_PI_2 * i as f64 / N as f64).sin_cos();
                (x.powf(e), y.powf(e))
            }
        })
        .collect();
    let mut len = vec![0.0];
    for w in curve.windows(2) {
        len.push(len.last().unwrap() + ((w[1].0 - w[0].0).powi(2) + (w[1].1 - w[0].1).powi(2)).sqrt());
    }
    let total = len[N];
    let mut out: Vec<(f64, f64)> = (0..=s)
        .map(|i| {
            let target = total * i as f64 / s as f64;
            let j = len.partition_point(|&l| l < target).clamp(1, N);
            let f = if len[j] > len[j - 1] { ((target - len[j - 1]) / (len[j] - len[j - 1])).clamp(0.0, 1.0) } else { 0.0 };
            let (a, b) = (curve[j - 1], curve[j]);
            (a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f)
        })
        .collect();
    (out[0], out[s]) = ((1.0, 0.0), (0.0, 1.0));
    out
}

/// Adds the s-1 points of a profile from `a` to `b` bulging towards `corner`, returning the
/// whole profile `[a, .., b]` and its centre (the corner's opposite in the parallelogram).
fn arc(m: &mut Mesh, a: usize, b: usize, corner: V3, samples: &[(f64, f64)]) -> (Vec<usize>, V3) {
    let (pa, pb) = (m.verts[a], m.verts[b]);
    let o = pa + pb - corner;
    let (x, y) = (pa - o, pb - o);
    // Between coplanar faces the profile is flat: even steps along the chord, as in Blender.
    let flat = x.cross(y).length() <= 1e-6 * x.length() * y.length();
    let s = samples.len() - 1;
    let mut ids = vec![a];
    for (i, &(sx, sy)) in samples.iter().enumerate().take(s).skip(1) {
        ids.push(m.add_vert(if flat { pa.lerp(pb, i as f64 / s as f64) } else { o + x * sx + y * sy }));
    }
    ids.push(b);
    (ids, o)
}

/// Bevels edges: each edge is replaced by a strip `segments` faces wide, whose sides sit
/// `width` away from the old edge on each adjacent face (Blender's Offset width, clamped so
/// offsets cannot pass each other). `profile` 0.5 is a round arc, 0..1 from concave to
/// convex (Blender's profile). Edges not between two faces are skipped, as in Blender.
/// Returns the bevel faces: strips and corner patches.
pub fn bevel_edges(m: &mut Mesh, edges: &[Edge], width: f64, segments: usize, profile: f64) -> Result<Sel> {
    check_width(width)?;
    util::count(segments, "segments", 100)?;
    util::finite(profile, "profile")?;
    if !(0.0..=1.0).contains(&profile) {
        return Err(format!("profile must be within 0..1 (0.5 round, 0.25 straight, 1 square), got {profile}"));
    }
    let t = Topology::new(m);
    let mut edges = util::check_edges(m, &t, edges, "bevel_edges")?;
    // Like Blender, skip edges that are not between two faces (boundary and wire edges).
    let faces_of = |e: &Edge| t.edge_faces[t.edge(e[0], e[1]).unwrap()].len();
    if let Some(e) = edges.iter().find(|e| faces_of(e) != 2).filter(|_| edges.iter().all(|e| faces_of(e) != 2)) {
        return Err(format!(
            "bevel_edges: none of the edges is shared by two faces (edge [{}, {}] has {}); only such edges can be bevelled",
            e[0],
            e[1],
            faces_of(e)
        ));
    }
    edges.retain(|e| faces_of(e) == 2);
    let mut left = HashMap::new();
    for &[a, b] in &edges {
        let fs = &t.edge_faces[t.edge(a, b).unwrap()];
        let Some(&l) = fs.iter().find(|&&f| util::runs(m, f, a, b)).filter(|_| fs.iter().any(|&f| util::runs(m, f, b, a))) else {
            return Err(format!("bevel_edges: the faces of edge [{a}, {b}] are wound inconsistently; make the normals consistent first"));
        };
        left.insert([a, b], l);
    }
    let bevelled: BTreeSet<Edge> = edges.iter().copied().collect();
    let verts: BTreeSet<usize> = edges.iter().flatten().copied().collect();
    let cuts: Vec<Cut> = verts.iter().map(|&v| plan_cut(m, &t, v, &bevelled)).collect::<Result<_>>()?;
    let at: HashMap<usize, usize> = cuts.iter().enumerate().map(|(i, c)| (c.v, i)).collect();
    let corner: HashMap<(usize, usize), usize> =
        cuts.iter().flat_map(|c| c.fan.faces.iter().enumerate().map(move |(i, &f)| ((f, c.v), i))).collect();
    let w = clamp(m, &cuts, &at, &corner, width);
    let s = segments;
    let samples = profile_samples(profile, s);
    let orig = m.verts.clone();

    // Vertex of every new point; the cut vertex lends its index to its first.
    let mut ids: Vec<Vec<usize>> = vec![];
    for c in &cuts {
        m.verts[c.v] = orig[c.v] + c.offs[0] * w;
        let mut vs = vec![c.v];
        vs.extend(c.offs[1..].iter().map(|&off| m.add_vert(orig[c.v] + off * w)));
        ids.push(vs);
    }
    let mut seq_ids: Vec<Vec<Vec<usize>>> =
        cuts.iter().zip(&ids).map(|(c, vs)| c.seqs.iter().map(|seq| seq.iter().map(|&q| vs[q]).collect()).collect()).collect();

    // Profiles at every strip end, and what closes each vertex.
    let mut arcs: HashMap<(Edge, usize), Vec<usize>> = HashMap::new();
    let mut fills: Vec<(Vec<usize>, usize)> = vec![];
    for (ci, c) in cuts.iter().enumerate() {
        let (pts, links) = ring(c);
        let np = pts.len();
        let id = |q: usize| ids[ci][q];
        // Two strips sharing both their end points (an edge chain passing the vertex) share
        // one profile, bent around the vertex itself.
        let all_gaps = links.iter().all(|l| matches!(l, Link::Gap(_)));
        let shared = c.fan.closed && np == 2 && all_gaps;
        let mut gaps: Vec<Option<(Vec<usize>, V3)>> = vec![None; links.len()];
        for (j, link) in links.iter().enumerate() {
            let Link::Gap(e) = *link else { continue };
            let profile = match &gaps[0] {
                Some((ids0, o)) if shared && j == 1 => (ids0.iter().rev().copied().collect(), *o),
                _ => {
                    let (a, b) = (id(pts[j]), id(pts[(j + 1) % np]));
                    let k = if shared {
                        orig[c.v]
                    } else {
                        let d = (orig[c.fan.ends[e]] - orig[c.v]).normalize_or_zero();
                        orig[c.v] + d * ((m.verts[a] + m.verts[b]) / 2.0 - orig[c.v]).dot(d)
                    };
                    arc(m, a, b, k, &samples)
                }
            };
            let edge = ek(c.v, c.fan.ends[e]);
            let lr = if c.v == edge[0] { profile.0.clone() } else { profile.0.iter().rev().copied().collect() };
            arcs.insert((edge, c.v), lr);
            gaps[j] = Some(profile);
        }
        if !c.fan.closed || shared || np < 2 {
            continue; // at the mesh boundary the strip ends stay open, like the mesh
        }
        let like = c.fan.faces[0];
        if all_gaps {
            // Three or more strips meet: a rounded patch bounded by their profiles.
            let sides: Vec<Vec<usize>> = gaps.iter().rev().flatten().map(|g| g.0.iter().rev().copied().collect()).collect();
            let centre = gaps.iter().flatten().map(|g| g.1).sum::<V3>() / np as f64;
            let frame = (np == 3).then(|| [0, 1, 2].map(|j| m.verts[id(pts[j])] - centre));
            let (rings, inner) = patch::fill(m, &sides, if frame.is_some() { None } else { Some(centre) });
            if let Some(frame) = frame {
                superellipsoid(m, &inner, centre, frame, profile);
            }
            fills.extend(rings.into_iter().map(|r| (r, like)));
            continue;
        }
        // A strip ends here (one gap): the hole between its profile and the points slid along
        // the other edges is closed as Blender does, by the face beside it taking the profile
        // (three edges), a fan from the point across from it (four) or an n-gon.
        let Some(g) = links.iter().position(|l| matches!(l, Link::Gap(_))) else { continue };
        let Some((profile, _)) = &gaps[g] else { continue };
        match links[(g + 1) % np] {
            Link::Face(i) if np == 2 => {
                seq_ids[ci][i].splice(1..1, profile[1..s].iter().rev().copied());
            }
            _ => {
                // The hole wound like the faces: the gap's end, the profile back to its start,
                // then the slid points.
                let mut outline = vec![id(pts[(g + 1) % np])];
                outline.extend(profile[1..s].iter().rev());
                outline.extend((0..np - 1).map(|j| id(pts[(g + np - j) % np])));
                if np == 3 {
                    let (apex, l) = (outline[outline.len() - 1], outline.len());
                    fills.extend((0..l - 2).map(|k| (vec![apex, outline[k], outline[k + 1]], like)));
                } else {
                    fills.push((outline, like));
                }
            }
        }
    }

    let touched: BTreeSet<usize> = cuts.iter().flat_map(|c| c.fan.faces.iter().copied()).collect();
    for f in touched {
        let ring: Vec<usize> = m.faces[f]
            .verts
            .iter()
            .flat_map(|&v| match at.get(&v) {
                Some(&ci) => seq_ids[ci][corner[&(f, v)]].clone(),
                None => vec![v],
            })
            .collect();
        m.faces[f].verts = ring;
        m.faces[f].uv.clear();
    }
    let mut out = vec![];
    for e in &edges {
        let (pa, pb) = (&arcs[&(*e, e[0])], &arcs[&(*e, e[1])]);
        for j in 0..s {
            out.push(m.add_face_like(vec![pb[j], pa[j], pa[j + 1], pb[j + 1]], left[e]));
        }
    }
    for (ring, like) in fills {
        out.push(m.add_face_like(ring, like));
    }
    // Marks and wire edges follow their edges to the new end points; bevelled edges are gone.
    let end = |v: usize, x: usize| {
        at.get(&v)
            .and_then(|&ci| {
                let c = &cuts[ci];
                c.fan.ends.iter().position(|&y| y == x).and_then(|j| c.ends_at[j]).map(|q| ids[ci][q])
            })
            .unwrap_or(v)
    };
    for marks in [&mut m.sharp, &mut m.seams, &mut m.creases] {
        *marks = std::mem::take(marks)
            .into_iter()
            .filter(|e| !bevelled.contains(e))
            .map(|[a, b]| ek(end(a, b), end(b, a)))
            .filter(|e| e[0] != e[1])
            .collect();
    }
    m.edges = std::mem::take(&mut m.edges).into_iter().map(|[a, b]| ek(end(a, b), end(b, a))).filter(|e| e[0] != e[1]).collect();
    Ok(Sel::from_faces(m, out))
}

fn check_width(width: f64) -> Result<()> {
    util::finite(width, "width")?;
    if width <= 0.0 {
        return Err(format!("bevel width must be more than 0, got {width}"));
    }
    Ok(())
}

/// The largest width up to `width` at which no new point passes another along a face edge
/// (Blender's clamp overlap).
fn clamp(m: &Mesh, cuts: &[Cut], at: &HashMap<usize, usize>, corner: &HashMap<(usize, usize), usize>, width: f64) -> f64 {
    let faces: BTreeSet<usize> = cuts.iter().flat_map(|c| c.fan.faces.iter().copied()).collect();
    let mut w = width;
    for f in faces {
        // Offset of the new point next to the edge leaving (last) or entering corner v.
        let off = |v: usize, last: bool| {
            at.get(&v).map_or(V3::ZERO, |&ci| {
                let c = &cuts[ci];
                let seq = &c.seqs[corner[&(f, v)]];
                c.offs[if last { seq[seq.len() - 1] } else { seq[0] }]
            })
        };
        for (a, b) in m.faces[f].edges() {
            let d = m.verts[b] - m.verts[a];
            let l = d.length();
            let travel = (off(a, true) - off(b, false)).dot(d / l);
            if l > 1e-12 && travel > 1e-12 {
                w = w.min(l / travel);
            }
        }
    }
    w
}

/// Moves a three-sided corner patch's interior points onto the superellipsoid through its
/// boundary profiles: |x|^r + |y|^r + |z|^r = 1 in the frame from the profiles' centre to the
/// corner's three points (a sphere octant at profile 0.5, flat at 0.25).
fn superellipsoid(m: &mut Mesh, inner: &[usize], centre: V3, frame: [V3; 3], profile: f64) {
    let basis = M3::from_cols(frame[0], frame[1], frame[2]);
    if basis.determinant().abs() < 1e-12 {
        return;
    }
    let to_frame = basis.inverse();
    let r = if profile >= 1.0 { f64::INFINITY } else { 4f64.ln() / (1.0 / profile.max(1e-6)).ln() };
    for &v in inner {
        let d = m.verts[v] - centre;
        let c = (to_frame * d).max(V3::ZERO);
        let norm = if r > 50.0 { c.max_element() } else { (c.x.powf(r) + c.y.powf(r) + c.z.powf(r)).powf(1.0 / r) };
        if norm > 1e-12 {
            m.verts[v] = centre + d / norm;
        }
    }
}

/// Bevels vertices: each vertex is cut off `width` along each of its edges (clamped to the
/// edges' length, or half where both ends are cut). With more segments the faces' corners
/// round off and a patch closes the hole. Returns the new faces.
pub fn bevel_verts(m: &mut Mesh, verts: &[usize], width: f64, segments: usize) -> Result<Sel> {
    check_width(width)?;
    util::count(segments, "segments", 100)?;
    let verts = util::check_verts(m, verts, "bevel_verts")?;
    let t = Topology::new(m);
    let fans: Vec<Fan> = verts.iter().map(|&v| fan(m, &t, v, "bevel_verts")).collect::<Result<_>>()?;
    let cut: BTreeSet<usize> = verts.iter().copied().collect();
    let mut w = width;
    for (&v, fan) in verts.iter().zip(&fans) {
        for &x in &fan.ends {
            let l = m.verts[v].distance(m.verts[x]);
            w = w.min(if cut.contains(&x) { l / 2.0 } else { l });
        }
    }
    let orig = m.verts.clone();
    let s = segments;
    let samples = profile_samples(0.5, s);
    let mut seqs: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    let (mut out, mut pts) = (vec![], vec![]);
    for (&v, fan) in verts.iter().zip(&fans) {
        let slides: Vec<usize> = fan
            .ends
            .iter()
            .enumerate()
            .map(|(j, &x)| {
                let pos = orig[v] + (orig[x] - orig[v]).normalize_or_zero() * w;
                if j == 0 {
                    m.verts[v] = pos;
                    v
                } else {
                    m.add_vert(pos)
                }
            })
            .collect();
        pts.extend(&slides);
        // Each face corner becomes a profile from its in-edge's point to its out-edge's,
        // rounding the corner inside the face.
        let profiles: Vec<(Vec<usize>, V3)> =
            (0..fan.faces.len()).map(|i| arc(m, slides[i], slides[fan.out(i)], orig[v], &samples)).collect();
        for (&f, (profile, _)) in fan.faces.iter().zip(&profiles) {
            seqs.insert((f, v), profile.clone());
        }
        if fan.closed {
            let sides: Vec<Vec<usize>> = profiles.iter().rev().map(|(p, _)| p.iter().rev().copied().collect()).collect();
            let centre = profiles.iter().map(|p| p.1).sum::<V3>() / profiles.len() as f64;
            let (rings, _) = patch::fill(m, &sides, Some(centre));
            out.extend(rings.into_iter().map(|r| m.add_face_like(r, fan.faces[0])));
        }
    }
    let touched: BTreeSet<usize> = fans.iter().flat_map(|f| f.faces.iter().copied()).collect();
    for f in touched {
        let ring: Vec<usize> = m.faces[f].verts.iter().flat_map(|&v| seqs.get(&(f, v)).cloned().unwrap_or_else(|| vec![v])).collect();
        m.faces[f].verts = ring;
        m.faces[f].uv.clear();
    }
    Ok(if out.is_empty() { Sel::from_verts(m, pts) } else { Sel::from_faces(m, out) })
}

#[cfg(test)]
mod tests {
    use polyforge_mesh::prim::{self, Fill};

    use super::*;
    use crate::util::testing::*;

    fn cube_edges(m: &Mesh, keep: impl Fn(V3, V3) -> bool) -> Vec<Edge> {
        m.edge_list().into_iter().filter(|e| keep(m.verts[e[0]], m.verts[e[1]])).collect()
    }

    /// Blender 5.3 on the default cube, width 0.2: (segments, counts, volume).
    #[test]
    fn all_cube_edges_match_blender() {
        for (s, c, vol) in
            [(1, (24, 48, 26), 7.562667), (2, (56, 108, 54), 7.736296), (3, (96, 192, 98), 7.77362), (4, (152, 300, 150), 7.787069)]
        {
            let mut m = prim::cube(2.0);
            let all = m.edge_list();
            let sel = bevel_edges(&mut m, &all, 0.2, s, 0.5).unwrap();
            assert_eq!(counts(&m), c, "segments {s}");
            assert_closed(&m);
            // Blender splits the corner patches' non-planar quads along the other diagonal.
            assert!((m.signed_volume() - vol).abs() < 1e-3, "segments {s}: volume {} vs {vol}", m.signed_volume());
            assert_eq!(sel.faces.len(), c.2 - 6);
        }
        let mut m = prim::cube(2.0);
        let all = m.edge_list();
        bevel_edges(&mut m, &all, 0.2, 1, 0.5).unwrap();
        assert!(has_vert(&m, V3::new(0.8, 0.8, 1.0)), "corner points sit width from both edges");
    }

    #[test]
    fn profile_shapes_match_blender() {
        // Straight profile: flat corners, the chamfer's volume. Fuller profile: Blender's 7.924956.
        for (p, vol) in [(0.25, 7.562666), (0.8, 7.924956)] {
            let mut m = prim::cube(2.0);
            let all = m.edge_list();
            bevel_edges(&mut m, &all, 0.2, 3, p).unwrap();
            assert_closed(&m);
            assert!((m.signed_volume() - vol).abs() < 3e-3, "profile {p}: {} vs {vol}", m.signed_volume());
        }
        // Midpoint of a 2-segment profile is at √p of the way to the corner, as in Blender.
        for p in [0.1, 0.25, 0.5, 0.75, 0.9] {
            let mut m = prim::cube(2.0);
            let e = cube_edges(&m, |a, b| a.z > 0.9 && b.z > 0.9 && a.y < -0.9 && b.y < -0.9);
            bevel_edges(&mut m, &e, 0.5, 2, p).unwrap();
            let k = 0.5 + 0.5 * p.sqrt();
            assert!(has_vert(&m, V3::new(1.0, -k, k)), "profile {p}");
        }
    }

    #[test]
    fn single_edge_slides_along_its_neighbours() {
        for (s, c, vol) in [(1, (10, 15, 7), 7.96), (2, (12, 18, 8), 7.976569), (3, (14, 21, 9), 7.98)] {
            let mut m = prim::cube(2.0);
            let e = cube_edges(&m, |a, b| a.z > 0.9 && b.z > 0.9 && a.y < -0.9 && b.y < -0.9);
            bevel_edges(&mut m, &e, 0.2, s, 0.5).unwrap();
            assert_eq!(counts(&m), c, "segments {s}");
            assert_closed(&m);
            assert!((m.signed_volume() - vol).abs() < 1e-4, "segments {s}: {}", m.signed_volume());
            assert!(has_vert(&m, V3::new(1.0, -0.8, 1.0)) && has_vert(&m, V3::new(-1.0, -1.0, 0.8)));
        }
    }

    #[test]
    fn cylinder_rim_matches_blender() {
        for (s, c, vol) in [(1, (96, 160, 66), 6.212575), (2, (128, 224, 98), 6.225005), (3, (160, 288, 130), 6.227592)] {
            let mut m = prim::cylinder(1.0, 2.0, 32, Fill::Ngon);
            let rim = cube_edges(&m, |a, b| a.z > 0.9 && b.z > 0.9);
            assert_eq!(rim.len(), 32);
            bevel_edges(&mut m, &rim, 0.1, s, 0.5).unwrap();
            assert_eq!(counts(&m), c, "segments {s}");
            assert_closed(&m);
            assert!((m.signed_volume() - vol).abs() < 1e-4, "segments {s}: {}", m.signed_volume());
        }
    }

    #[test]
    fn edge_chains_on_a_box_match_blender() {
        let two = |a: V3, b: V3| a.z > 0.9 && b.z > 0.9 && ((a.y < -0.9 && b.y < -0.9) || (a.x > 0.9 && b.x > 0.9));
        let three =
            |a: V3, b: V3| a.y < -0.9 && b.y < -0.9 && ((a.z > 0.9 && b.z > 0.9) || (a.x < -0.9 && b.x < -0.9) || (a.x > 0.9 && b.x > 0.9));
        type Pick = fn(V3, V3) -> bool;
        let cases: [(Pick, usize, (usize, usize, usize), f64); 6] = [
            (two, 1, (11, 17, 8), 7.922667),
            (two, 2, (14, 22, 10), 7.954376),
            (two, 3, (17, 27, 12), 7.960976),
            (three, 1, (12, 19, 9), 7.885333),
            (three, 2, (16, 26, 12), 7.932183),
            (three, 3, (20, 33, 15), 7.941952),
        ];
        for (pick, s, c, vol) in cases {
            let mut m = prim::cube(2.0);
            let e = cube_edges(&m, pick);
            bevel_edges(&mut m, &e, 0.2, s, 0.5).unwrap();
            assert_eq!(counts(&m), c, "{} edges, segments {s}", e.len());
            assert_closed(&m);
            assert!((m.signed_volume() - vol).abs() < 1e-4, "{} edges, segments {s}: {}", e.len(), m.signed_volume());
        }
    }

    /// The grid edges joining each pair of points.
    fn grid_edges(m: &Mesh, pairs: &[[(f64, f64); 2]]) -> Vec<Edge> {
        let at = |(x, y): (f64, f64)| m.verts.iter().position(|p| p.distance(V3::new(x, y, 0.0)) < 1e-9).unwrap();
        pairs.iter().map(|&[a, b]| ek(at(a), at(b))).collect()
    }

    /// Corners where four edges meet, on a 3×3 grid spanning -3..3 (Blender's
    /// `create_grid(size=3)`): Blender 5.3's counts, width 0.2.
    #[test]
    fn grid_corners_match_blender() {
        let (v, x, l, d) = ((-1.0, -1.0), (1.0, -1.0), (-3.0, -1.0), (-1.0, 1.0));
        let cases: [(&[[(f64, f64); 2]], [(usize, usize, usize); 3], (f64, f64)); 4] = [
            // a strip ending inside the grid: points slide along all three other edges
            (&[[v, x]], [(20, 31, 12), (22, 36, 15), (24, 41, 18)], (-1.2, -1.0)),
            // a chain turning at a vertex: the three faces outside the turn share one point
            (&[[v, x], [v, d]], [(21, 33, 13), (24, 40, 17), (27, 47, 21)], (-1.2, -1.2)),
            // a chain passing straight through
            (&[[l, v], [v, x]], [(20, 31, 12), (23, 37, 15), (26, 43, 18)], (-1.0, -1.2)),
            // three strips meeting at a T
            (&[[l, v], [v, x], [v, d]], [(23, 37, 15), (30, 51, 22), (38, 68, 31)], (-1.0, -1.2)),
        ];
        for (pairs, want, point) in cases {
            for (s, c) in (1..=3).zip(want) {
                let mut m = prim::grid(3, 3, 6.0);
                let e = grid_edges(&m, pairs);
                bevel_edges(&mut m, &e, 0.2, s, 0.5).unwrap();
                assert_eq!(counts(&m), c, "{pairs:?} segments {s}");
                m.validate().unwrap();
                assert_consistent(&m);
                assert!((0..m.faces.len()).all(|f| m.face_normal(f).z > 0.99), "{pairs:?} segments {s}: a face is flipped or degenerate");
                assert!(has_vert(&m, V3::new(point.0, point.1, 0.0)), "{pairs:?} segments {s}");
            }
        }
    }

    /// The pole of a UV sphere, where eight edges meet (Blender 5.3, width 0.1).
    #[test]
    fn sphere_pole_matches_blender() {
        let cases: [(&[usize], [(usize, usize, usize); 2]); 4] = [
            (&[0], [(34, 67, 35), (36, 71, 37)]),
            (&[0, 3], [(31, 65, 36), (34, 72, 40)]),
            (&[0, 1], [(31, 65, 36), (34, 72, 40)]),
            (&[0, 2, 5], [(34, 71, 39), (41, 86, 47)]),
        ];
        for (spokes, want) in cases {
            for (s, c) in (1..=2).zip(want) {
                let mut m = prim::uv_sphere(1.0, 8, 4);
                let pole = (0..m.verts.len()).max_by(|&a, &b| m.verts[a].z.total_cmp(&m.verts[b].z)).unwrap();
                let mut ring: Vec<usize> = m.edge_list().iter().filter(|e| e.contains(&pole)).map(|e| e[0] + e[1] - pole).collect();
                ring.sort_by(|&a, &b| m.verts[a].y.atan2(m.verts[a].x).total_cmp(&m.verts[b].y.atan2(m.verts[b].x)));
                let e: Vec<Edge> = spokes.iter().map(|&i| ek(pole, ring[i])).collect();
                bevel_edges(&mut m, &e, 0.1, s, 0.5).unwrap();
                assert_eq!(counts(&m), c, "spokes {spokes:?} segments {s}");
                assert_closed(&m);
            }
        }
    }

    #[test]
    fn width_is_clamped_where_offsets_would_cross() {
        let mut m = prim::cube(2.0);
        let all = m.edge_list();
        bevel_edges(&mut m, &all, 1.5, 1, 0.5).unwrap();
        assert!(has_vert(&m, V3::new(0.0, 0.0, 1.0)), "faces shrink to their centres, as in Blender");
        m.validate().unwrap();
        let mut one = prim::cube(2.0);
        let e = cube_edges(&one, |a, b| a.z > 0.9 && b.z > 0.9 && a.y < -0.9 && b.y < -0.9);
        bevel_edges(&mut one, &e, 5.0, 1, 0.5).unwrap();
        assert!(has_vert(&one, V3::new(1.0, 1.0, 1.0)) && has_vert(&one, V3::new(1.0, -1.0, -1.0)));
    }

    #[test]
    fn edges_without_two_faces_are_skipped_like_blender() {
        let mut m = prim::cube(2.0);
        let top = (0..6).find(|&f| m.face_normal(f).z > 0.9).unwrap();
        m.remove_faces(&[top]);
        let all = m.edge_list();
        bevel_edges(&mut m, &all, 0.2, 1, 0.5).unwrap();
        assert_eq!(counts(&m), (20, 36, 17));
        m.validate().unwrap();
        assert_consistent(&m);
    }

    #[test]
    fn bad_input_is_explained() {
        let mut p = prim::plane(2.0);
        assert!(bevel_edges(&mut p, &[[0, 1]], 0.1, 1, 0.5).unwrap_err().contains("shared by two faces"));
        let mut m = prim::cube(2.0);
        assert!(bevel_edges(&mut m, &[[0, 1]], 0.0, 1, 0.5).is_err());
        assert!(bevel_edges(&mut m, &[[0, 1]], 0.1, 0, 0.5).is_err());
        assert!(bevel_edges(&mut m, &[[0, 1]], 0.1, 1, 1.5).is_err());
        assert!(bevel_edges(&mut m, &[[0, 6]], 0.1, 1, 0.5).unwrap_err().contains("not an edge"));
        assert!(bevel_edges(&mut m, &[], 0.1, 1, 0.5).unwrap_err().starts_with("nothing to"));
        assert_eq!(m, prim::cube(2.0));
    }

    #[test]
    fn marks_follow_their_edges() {
        let mut m = prim::cube(2.0);
        m.sharp = m.edge_list().into_iter().collect();
        let e = cube_edges(&m, |a, b| a.z > 0.9 && b.z > 0.9 && a.y < -0.9 && b.y < -0.9);
        bevel_edges(&mut m, &e, 0.2, 1, 0.5).unwrap();
        assert_eq!(m.sharp.len(), 11);
        let edges: BTreeSet<Edge> = m.edge_list().into_iter().collect();
        assert!(m.sharp.iter().all(|e| edges.contains(e)));
    }

    #[test]
    fn cube_corner_vertex_bevel_matches_blender() {
        for (s, c, vol) in [(1, (10, 15, 7), 7.979167), (2, (14, 21, 9), 7.993736), (3, (19, 30, 13), 7.995074)] {
            let mut m = prim::cube(2.0);
            let v = m.verts.iter().position(|p| p.min_element() > 0.9).unwrap();
            let sel = bevel_verts(&mut m, &[v], 0.5, s).unwrap();
            assert_eq!(counts(&m), c, "segments {s}");
            assert_closed(&m);
            assert!((m.signed_volume() - vol).abs() < 2e-3, "segments {s}: {}", m.signed_volume());
            assert_eq!(sel.faces.len(), c.2 - 6);
        }
        let mut m = prim::cube(2.0);
        bevel_verts(&mut m, &[6], 0.5, 2).unwrap();
        assert!(has_vert(&m, V3::new(0.5, 1.0, 1.0)));
        assert!(m.verts.iter().any(|p| p.distance(V3::new(0.8536, 0.8536, 1.0)) < 1e-3), "corners round inside the faces");
    }

    #[test]
    fn vertex_bevel_clamps_and_handles_neighbours() {
        let mut m = prim::cube(2.0);
        bevel_verts(&mut m, &[0, 1, 2, 3, 4, 5, 6, 7], 3.0, 1).unwrap();
        assert_eq!(counts(&m), (24, 36, 14));
        assert_closed(&m);
        assert!(has_vert(&m, V3::new(0.0, 1.0, 1.0)), "clamped to half of each edge");
        let mut p = prim::plane(2.0);
        let s = bevel_verts(&mut p, &[0], 0.5, 2).unwrap();
        assert_eq!(counts(&p), (6, 6, 1));
        assert_eq!(s.verts.len(), 2);
    }
}
