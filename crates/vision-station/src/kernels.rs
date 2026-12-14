//! Collision kernels: a port of megatron's `collisions.ts` and three.js's `OBB.intersectsOBB` (see `PROVENANCE.md`),
//! plus clearance, which is new in Vision.
//!
//! megatron worked in millimetres; its thresholds are converted to metres here, so the kernels answer as megatron's do
//! on the same shapes in metres.

use ur_kinematics::{DMat3, DVec3};

/// A segment this short (squared, m²) is a point: megatron's 1e-12 mm².
pub const DEGENERATE_LEN2: f64 = 1e-18;
/// Below this (m⁴), two segments are parallel: megatron's 1e-12 mm⁴.
pub const PARALLEL_DENOMINATOR: f64 = 1e-24;
/// A segment's direction component below this (m) is parallel to a box face: megatron's 1e-12 mm.
pub const PARALLEL_COMPONENT: f64 = 1e-15;

/// A segment from `a` to `b`, grown by `radius`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Capsule {
    /// One end.
    pub a: DVec3,
    /// The other end.
    pub b: DVec3,
    /// Its radius.
    pub radius: f64,
}

/// An oriented box: its centre, its axes (the columns of a rotation) and its half edge lengths along them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Obb {
    /// Its centre.
    pub centre: DVec3,
    /// Its axes, as the columns of a rotation matrix.
    pub axes: DMat3,
    /// Half its edge lengths.
    pub half: DVec3,
}

/// A collision shape.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shape {
    /// A link proxy.
    Capsule(Capsule),
    /// An equipment, object or attachment box.
    Box(Obb),
}

/// An axis-aligned bounding box.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aabb {
    /// Its lowest corner.
    pub min: DVec3,
    /// Its highest corner.
    pub max: DVec3,
}

impl Aabb {
    /// Whether the boxes touch or overlap: three.js `Box3.intersectsBox`, which counts touching.
    pub fn overlaps(&self, o: &Aabb) -> bool {
        !(o.max.x < self.min.x
            || o.min.x > self.max.x
            || o.max.y < self.min.y
            || o.min.y > self.max.y
            || o.max.z < self.min.z
            || o.min.z > self.max.z)
    }
}

impl Obb {
    /// A point in the box's own frame.
    pub fn to_local(&self, p: DVec3) -> DVec3 {
        self.axes.transpose() * (p - self.centre)
    }

    /// Its 8 corners.
    pub fn corners(&self) -> [DVec3; 8] {
        let h = self.half;
        let nested = [-1.0, 1.0]
            .map(|x| [-1.0, 1.0].map(|y| [-1.0, 1.0].map(|z| self.centre + self.axes * (h * DVec3::new(x, y, z)))));
        <[DVec3; 8]>::try_from(nested.as_flattened().as_flattened()).unwrap_or([self.centre; 8])
    }

    /// Its 12 edges.
    pub fn edges(&self) -> [(DVec3, DVec3); 12] {
        // Corner k has bit 2 for x, bit 1 for y, bit 0 for z (as `corners` orders them); an edge flips one bit.
        let c = self.corners();
        const EDGES: [(usize, usize); 12] =
            [(0, 4), (1, 5), (2, 6), (3, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 1), (2, 3), (4, 5), (6, 7)];
        EDGES.map(|(i, j)| (c.get(i).copied().unwrap_or_default(), c.get(j).copied().unwrap_or_default()))
    }
}

impl Shape {
    /// Its bounding box, as megatron's `bounds`: a capsule's ends grown by its radius; a box's 8 corners.
    pub fn aabb(&self) -> Aabb {
        match self {
            Shape::Capsule(c) => {
                let r = DVec3::splat(c.radius);
                Aabb { min: c.a.min(c.b) - r, max: c.a.max(c.b) + r }
            }
            Shape::Box(b) => {
                let corners = b.corners();
                let mut aabb = Aabb { min: DVec3::INFINITY, max: DVec3::NEG_INFINITY };
                for p in corners {
                    aabb.min = aabb.min.min(p);
                    aabb.max = aabb.max.max(p);
                }
                aabb
            }
        }
    }

    /// The same shape grown by `by` (m): a capsule's radius, a box's half sizes. Negative shrinks it.
    pub fn grown(&self, by: f64) -> Shape {
        match *self {
            Shape::Capsule(c) => Shape::Capsule(Capsule { radius: c.radius + by, ..c }),
            Shape::Box(b) => Shape::Box(Obb { half: b.half + DVec3::splat(by), ..b }),
        }
    }
}

/// The squared distance between two segments: megatron's `segmentDistanceSquared` (Ericson's clamped closest points).
pub fn segment_segment_dist2(p1: DVec3, q1: DVec3, p2: DVec3, q2: DVec3) -> f64 {
    let (d1, d2, r) = (q1 - p1, q2 - p2, p1 - p2);
    let (aa, ee, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    let clamp = |n: f64| 0.0f64.max(1.0f64.min(n));
    let (mut s, mut t) = (0.0, 0.0);
    if aa <= DEGENERATE_LEN2 && ee <= DEGENERATE_LEN2 {
        return r.length_squared();
    }
    if aa <= DEGENERATE_LEN2 {
        t = clamp(f / ee);
    } else {
        let c = d1.dot(r);
        if ee <= DEGENERATE_LEN2 {
            s = clamp(-c / aa);
        } else {
            let bb = d1.dot(d2);
            let denominator = aa * ee - bb * bb;
            if denominator > PARALLEL_DENOMINATOR {
                s = clamp((bb * f - c * ee) / denominator);
            }
            t = (bb * s + f) / ee;
            if t < 0.0 {
                t = 0.0;
                s = clamp(-c / aa);
            } else if t > 1.0 {
                t = 1.0;
                s = clamp((bb - c) / aa);
            }
        }
    }
    (p1 + d1 * s).distance_squared(p2 + d2 * t)
}

/// The exact squared distance between a segment and the box `[-half, half]` (both in the box's frame): megatron's
/// `segmentBoxDistanceSquared`. The segment is cut where it crosses a face plane; on each piece the distance is a
/// quadratic, minimized in closed form.
pub fn segment_box_dist2(start: DVec3, end: DVec3, half: DVec3) -> f64 {
    let (a, d, h) = (start.to_array(), (end - start).to_array(), half.to_array());
    let mut cuts = [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let mut n = 2;
    for ((ai, di), hi) in a.iter().zip(&d).zip(&h) {
        if di.abs() < PARALLEL_COMPONENT {
            continue;
        }
        for sign in [-1.0, 1.0] {
            let t = (sign * hi - ai) / di;
            if t > 0.0
                && t < 1.0
                && let Some(slot) = cuts.get_mut(n)
            {
                *slot = t;
                n += 1;
            }
        }
    }
    let cuts = cuts.get_mut(..n).unwrap_or_default();
    cuts.sort_by(f64::total_cmp);
    let distance = |t: f64| {
        a.iter().zip(&d).zip(&h).fold(0.0, |sum, ((ai, di), hi)| sum + 0.0f64.max((ai + t * di).abs() - hi).powi(2))
    };
    let mut best = f64::INFINITY;
    for w in cuts.windows(2) {
        let [lo, hi] = [w.first().copied().unwrap_or(0.0), w.last().copied().unwrap_or(1.0)];
        let middle = (lo + hi) / 2.0;
        let (mut numerator, mut denominator) = (0.0, 0.0);
        for ((ai, di), hh) in a.iter().zip(&d).zip(&h) {
            let value = ai + middle * di;
            if value.abs() <= *hh {
                continue;
            }
            numerator += di * (ai - js_sign(value) * hh);
            denominator += di * di;
        }
        let t = if denominator != 0.0 { lo.max(hi.min(-numerator / denominator)) } else { middle };
        best = best.min(distance(lo)).min(distance(hi)).min(distance(t));
    }
    best
}

/// JavaScript's `Math.sign` for a value that is not 0 or NaN here (`value.abs() > half ≥ 0`).
fn js_sign(v: f64) -> f64 {
    if v > 0.0 {
        1.0
    } else if v < 0.0 {
        -1.0
    } else {
        v
    }
}

/// Whether two oriented boxes intersect: three.js `OBB.intersectsOBB` (Ericson 4.4.1, 15 separating axes), with
/// `Number.EPSILON` added to `|R|` against near-parallel edges, as three.js does.
pub fn obb_intersects(a: &Obb, b: &Obb) -> bool {
    let eps = f64::EPSILON;
    let (au, bu) = ([a.axes.x_axis, a.axes.y_axis, a.axes.z_axis], [b.axes.x_axis, b.axes.y_axis, b.axes.z_axis]);
    let (ae, be) = (a.half.to_array(), b.half.to_array());
    let r: [[f64; 3]; 3] = au.map(|ai| bu.map(|bj| ai.dot(bj)));
    let v = b.centre - a.centre;
    let t = au.map(|ai| v.dot(ai));
    let ar: [[f64; 3]; 3] = r.map(|row| row.map(|x| x.abs() + eps));
    let [[r00, r01, r02], [r10, r11, r12], [r20, r21, r22]] = r;
    let [[a00, a01, a02], [a10, a11, a12], [a20, a21, a22]] = ar;
    let [ae0, ae1, ae2] = ae;
    let [be0, be1, be2] = be;
    let [t0, t1, t2] = t;
    // L = A0, A1, A2
    for ((ti, ra), row) in t.iter().zip(&ae).zip(&ar) {
        let [x, y, z] = *row;
        if ti.abs() > ra + (be0 * x + be1 * y + be2 * z) {
            return false;
        }
    }
    // L = B0, B1, B2: column i of |R| and of R.
    let columns =
        [((a00, a10, a20), (r00, r10, r20)), ((a01, a11, a21), (r01, r11, r21)), ((a02, a12, a22), (r02, r12, r22))];
    for (((x0, x1, x2), (y0, y1, y2)), rb) in columns.iter().zip(&be) {
        let ra = ae0 * x0 + ae1 * x1 + ae2 * x2;
        if (t0 * y0 + t1 * y1 + t2 * y2).abs() > ra + rb {
            return false;
        }
    }
    // The 9 cross products, in three.js's order and arithmetic.
    let cross = [
        (ae1 * a20 + ae2 * a10, be1 * a02 + be2 * a01, t2 * r10 - t1 * r20),
        (ae1 * a21 + ae2 * a11, be0 * a02 + be2 * a00, t2 * r11 - t1 * r21),
        (ae1 * a22 + ae2 * a12, be0 * a01 + be1 * a00, t2 * r12 - t1 * r22),
        (ae0 * a20 + ae2 * a00, be1 * a12 + be2 * a11, t0 * r20 - t2 * r00),
        (ae0 * a21 + ae2 * a01, be0 * a12 + be2 * a10, t0 * r21 - t2 * r01),
        (ae0 * a22 + ae2 * a02, be0 * a11 + be1 * a10, t0 * r22 - t2 * r02),
        (ae0 * a10 + ae1 * a00, be1 * a22 + be2 * a21, t1 * r00 - t0 * r10),
        (ae0 * a11 + ae1 * a01, be0 * a22 + be2 * a20, t1 * r01 - t0 * r11),
        (ae0 * a12 + ae1 * a02, be0 * a21 + be1 * a20, t1 * r02 - t0 * r12),
    ];
    cross.iter().all(|(ra, rb, d)| d.abs() <= ra + rb)
}

/// Whether two shapes intersect: megatron's `shapesIntersect`.
pub fn intersects(a: &Shape, b: &Shape) -> bool {
    match (a, b) {
        (Shape::Capsule(p), Shape::Capsule(q)) => {
            segment_segment_dist2(p.a, p.b, q.a, q.b) <= (p.radius + q.radius).powi(2)
        }
        (Shape::Box(p), Shape::Box(q)) => obb_intersects(p, q),
        (Shape::Capsule(c), Shape::Box(o)) | (Shape::Box(o), Shape::Capsule(c)) => {
            segment_box_dist2(o.to_local(c.a), o.to_local(c.b), o.half) <= c.radius.powi(2)
        }
    }
}

/// The distance between two shapes (m): 0 when they touch or overlap, never negative. New in Vision.
///
/// Box to box is the smallest exact distance from any of the 24 edges (12 of each) to the other box. For disjoint
/// boxes some closest pair has a point on an edge; boxes that overlap have a vertex of one inside the other or an edge
/// of one through a face of the other, so the minimum is 0.
pub fn clearance(a: &Shape, b: &Shape) -> f64 {
    let d2 = match (a, b) {
        (Shape::Capsule(p), Shape::Capsule(q)) => {
            return 0.0f64.max(segment_segment_dist2(p.a, p.b, q.a, q.b).sqrt() - p.radius - q.radius);
        }
        (Shape::Capsule(c), Shape::Box(o)) | (Shape::Box(o), Shape::Capsule(c)) => {
            return 0.0f64.max(segment_box_dist2(o.to_local(c.a), o.to_local(c.b), o.half).sqrt() - c.radius);
        }
        (Shape::Box(p), Shape::Box(q)) => {
            let mut best = f64::INFINITY;
            for (x, y) in [(p, q), (q, p)] {
                for (s, e) in x.edges() {
                    best = best.min(segment_box_dist2(y.to_local(s), y.to_local(e), y.half));
                    if best <= 0.0 {
                        return 0.0;
                    }
                }
            }
            best
        }
    };
    d2.sqrt()
}
