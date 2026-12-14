//! The collision kernels: hand cases with known answers, and properties (symmetry, rigid-motion invariance,
//! `intersects` against `clearance`, and exactness against independent bounds).

use std::f64::consts::{FRAC_PI_4, SQRT_2};

use proptest::prelude::*;
use ur_kinematics::{DMat3, DQuat, DVec3};
use vision_station::kernels::{clearance, intersects, segment_box_dist2};
use vision_station::{Aabb, Capsule, Obb, Shape};

fn cap(a: [f64; 3], b: [f64; 3], r: f64) -> Shape {
    Shape::Capsule(Capsule { a: DVec3::from(a), b: DVec3::from(b), radius: r })
}

fn bx(c: [f64; 3], axes: DMat3, half: [f64; 3]) -> Shape {
    Shape::Box(Obb { centre: DVec3::from(c), axes, half: DVec3::from(half) })
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-12
}

// --- hand cases ---

#[test]
fn capsules() {
    let a = cap([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.1);
    // Parallel, 0.5 apart.
    assert!(close(clearance(&a, &cap([0.0, 0.5, 0.0], [1.0, 0.5, 0.0], 0.1)), 0.3));
    // Crossing at right angles, 0.3 above.
    let crossing = cap([0.5, -1.0, 0.3], [0.5, 1.0, 0.3], 0.05);
    assert!(close(clearance(&a, &crossing), 0.15) && !intersects(&a, &crossing));
    // End to end, 0.25 apart, then overlapping.
    assert!(close(clearance(&a, &cap([1.25, 0.0, 0.0], [2.0, 0.0, 0.0], 0.1)), 0.05));
    let overlapping = cap([1.15, 0.0, 0.0], [2.0, 0.0, 0.0], 0.1);
    assert!(intersects(&a, &overlapping) && clearance(&a, &overlapping) == 0.0);
    // A point (link 4's capsule is one), beside the segment's middle and past its end.
    assert!(close(clearance(&a, &cap([0.5, 0.4, 0.0], [0.5, 0.4, 0.0], 0.1)), 0.2));
    assert!(close(clearance(&cap([2.0, 0.0, 0.0], [2.0, 0.0, 0.0], 0.1), &a), 0.8));
    assert!(close(clearance(&cap([2.0; 3], [2.0; 3], 0.1), &cap([2.0, 2.0, 2.5], [2.0, 2.0, 2.5], 0.1)), 0.3));
}

#[test]
fn segment_and_box() {
    let h = DVec3::splat(0.5);
    // Through the box.
    assert_eq!(segment_box_dist2(DVec3::new(-1.0, 0.1, 0.2), DVec3::new(1.0, 0.1, 0.2), h), 0.0);
    // Along a face, 0.1 out.
    assert!(close(segment_box_dist2(DVec3::new(-2.0, 0.6, 0.0), DVec3::new(2.0, 0.6, 0.0), h), 0.01));
    // A point outside a corner: (0.3, 0.4, 0) off the vertex region's edge, so 0.5 away.
    assert!(close(segment_box_dist2(DVec3::new(0.8, 0.9, 0.0), DVec3::new(0.8, 0.9, 0.0), h), 0.25));
    // A diagonal segment passing a vertex: its closest point is inside a piece, not at a cut.
    let d2 = segment_box_dist2(DVec3::new(0.5, 1.5, 0.7), DVec3::new(1.5, 0.5, 0.7), h);
    assert!(close(d2, 0.5 * 0.5 + 0.5 * 0.5 + 0.2 * 0.2), "{d2}");
    // As a capsule: radius subtracted.
    let unit = bx([0.0; 3], DMat3::IDENTITY, [0.5; 3]);
    assert!(close(clearance(&cap([-2.0, 0.6, 0.0], [2.0, 0.6, 0.0], 0.04), &unit), 0.06));
}

#[test]
fn boxes() {
    let a = bx([0.0; 3], DMat3::IDENTITY, [0.5; 3]);
    // Face to face, 0.1 apart.
    let b = bx([1.1, 0.0, 0.0], DMat3::IDENTITY, [0.5; 3]);
    assert!(close(clearance(&a, &b), 0.1) && !intersects(&a, &b));
    // Corner to corner across a diagonal: the gap is (0.1, 0.2, 0.2), so 0.3.
    assert!(close(clearance(&a, &bx([1.1, 1.2, 1.2], DMat3::IDENTITY, [0.5; 3])), 0.3));
    // Turned 45° about z: its vertical edge faces a's face, 0.1 away.
    let turned = bx([0.5 + 0.5 * SQRT_2 + 0.1, 0.0, 0.0], DMat3::from_rotation_z(FRAC_PI_4), [0.5; 3]);
    assert!(close(clearance(&a, &turned), 0.1) && !intersects(&a, &turned));
    // Edge to edge: a vertical edge of one against a horizontal edge of the other, √2 + 0.2 apart centre to centre.
    let p = bx([0.0; 3], DMat3::from_rotation_z(FRAC_PI_4), [0.5; 3]);
    let q = bx([SQRT_2 + 0.2, 0.0, 0.0], DMat3::from_rotation_y(FRAC_PI_4), [0.5; 3]);
    assert!(close(clearance(&p, &q), 0.2), "{}", clearance(&p, &q));
    // Nested.
    let inner = bx([0.1, 0.0, 0.0], DMat3::from_rotation_x(0.3), [0.1; 3]);
    assert!(intersects(&a, &inner) && clearance(&a, &inner) == 0.0 && clearance(&inner, &a) == 0.0);
    // Overlapping in a cross: no vertex inside the other.
    let bar_x = bx([0.0; 3], DMat3::IDENTITY, [1.0, 0.1, 0.1]);
    let bar_y = bx([0.0; 3], DMat3::IDENTITY, [0.1, 1.0, 0.1]);
    assert!(intersects(&bar_x, &bar_y) && clearance(&bar_x, &bar_y) == 0.0);
    // A small box inside a big one whose x axis carries 1e-17 of rounding: on the axis A0 × B0 the projections are
    // ~1e-19 wide but the centres differ by 5e-18 there, so only three.js's epsilon keeps them intersecting.
    let small = Obb { centre: DVec3::ZERO, axes: DMat3::IDENTITY, half: DVec3::splat(0.01) };
    let rounded = DMat3::from_cols(DVec3::new(1.0, 1e-17, 0.0), DVec3::Y, DVec3::Z);
    let big = Obb { centre: DVec3::new(0.0, 0.5, 0.5), axes: rounded, half: DVec3::ONE };
    assert!(vision_station::kernels::obb_intersects(&small, &big));
}

#[test]
fn bounding_boxes_count_touching() {
    let a = Aabb { min: DVec3::ZERO, max: DVec3::ONE };
    let touching = Aabb { min: DVec3::new(1.0, 0.5, 0.5), max: DVec3::splat(2.0) };
    assert!(a.overlaps(&touching) && touching.overlaps(&a), "touching, in either order");
    for axis in 0..3 {
        let mut above = Aabb { min: DVec3::splat(0.5), max: DVec3::splat(2.0) };
        above.min[axis] = 1.0;
        let mut below = Aabb { min: DVec3::splat(-1.0), max: DVec3::splat(0.5) };
        below.max[axis] = 0.0;
        assert!(a.overlaps(&above) && above.overlaps(&a) && a.overlaps(&below) && below.overlaps(&a), "axis {axis}");
    }
    assert!(!a.overlaps(&Aabb { min: DVec3::new(1.0 + 1e-12, 0.5, 0.5), max: DVec3::splat(2.0) }));
    let c = cap([0.0; 3], [1.0, 0.0, 0.0], 0.25).aabb();
    assert_eq!((c.min, c.max), (DVec3::new(-0.25, -0.25, -0.25), DVec3::new(1.25, 0.25, 0.25)));
    let turned = bx([0.0; 3], DMat3::from_rotation_z(FRAC_PI_4), [0.5; 3]).aabb();
    assert!(close(turned.max.x, 0.5 * SQRT_2) && close(turned.max.z, 0.5));
}

// --- properties ---

fn rotation() -> impl Strategy<Value = DMat3> {
    prop::array::uniform4(-1.0..1.0f64)
        .prop_filter("not near zero", |q| q.iter().map(|v| v * v).sum::<f64>() > 0.01)
        .prop_map(|[x, y, z, w]| DMat3::from_quat(DQuat::from_xyzw(x, y, z, w).normalize()))
}

fn point() -> impl Strategy<Value = DVec3> {
    prop::array::uniform3(-0.3..0.3f64).prop_map(DVec3::from)
}

fn shape() -> impl Strategy<Value = Shape> {
    prop_oneof![
        (point(), point(), 0.005..0.08f64).prop_map(|(a, b, radius)| Shape::Capsule(Capsule { a, b, radius })),
        (point(), rotation(), prop::array::uniform3(0.005..0.15f64)).prop_map(|(centre, axes, h)| Shape::Box(Obb {
            centre,
            axes,
            half: DVec3::from(h)
        })),
    ]
}

fn moved(s: &Shape, r: DMat3, t: DVec3) -> Shape {
    match *s {
        Shape::Capsule(c) => Shape::Capsule(Capsule { a: r * c.a + t, b: r * c.b + t, ..c }),
        Shape::Box(b) => Shape::Box(Obb { centre: r * b.centre + t, axes: r * b.axes, ..b }),
    }
}

fn tie(a: &Shape, b: &Shape) -> bool {
    intersects(&a.grown(1e-9), &b.grown(1e-9)) != intersects(&a.grown(-1e-9), &b.grown(-1e-9))
}

/// The distance from `p` to box `b`.
fn point_box(p: DVec3, b: &Obb) -> f64 {
    let l = b.to_local(p);
    (l.abs() - b.half).max(DVec3::ZERO).length()
}

/// Points on a box's surface: an 9 × 9 grid on each face.
fn surface(b: &Obb) -> Vec<DVec3> {
    let mut out = Vec::new();
    let steps: Vec<f64> = (0..=8).map(|k| -1.0 + 2.0 * f64::from(k) / 8.0).collect();
    for axis in 0..3 {
        for side in [-1.0, 1.0] {
            for &u in &steps {
                for &v in &steps {
                    let mut l = [u, v, v];
                    l[axis] = side;
                    l[(axis + 1) % 3] = u;
                    l[(axis + 2) % 3] = v;
                    out.push(b.centre + b.axes * (DVec3::from(l) * b.half));
                }
            }
        }
    }
    out
}

/// The largest gap between the boxes' projections on the 15 separating axes: a lower bound on their distance.
fn sat_gap(a: &Obb, b: &Obb) -> f64 {
    let (au, bu) = ([a.axes.x_axis, a.axes.y_axis, a.axes.z_axis], [b.axes.x_axis, b.axes.y_axis, b.axes.z_axis]);
    let mut axes: Vec<DVec3> = au.iter().chain(&bu).copied().collect();
    for x in au {
        for y in bu {
            axes.push(x.cross(y));
        }
    }
    let radius = |o: &Obb, l: DVec3| {
        o.half.x * o.axes.x_axis.dot(l).abs()
            + o.half.y * o.axes.y_axis.dot(l).abs()
            + o.half.z * o.axes.z_axis.dot(l).abs()
    };
    axes.into_iter()
        .filter(|l| l.length() > 1e-6)
        .map(|l| l.normalize())
        .map(|l| (b.centre - a.centre).dot(l).abs() - radius(a, l) - radius(b, l))
        .fold(f64::NEG_INFINITY, f64::max)
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(2000))]

    #[test]
    fn symmetric(a in shape(), b in shape()) {
        prop_assert!((clearance(&a, &b) - clearance(&b, &a)).abs() <= 1e-12);
        prop_assert!(intersects(&a, &b) == intersects(&b, &a) || tie(&a, &b));
    }

    #[test]
    fn invariant_under_rigid_motion(a in shape(), b in shape(), r in rotation(), t in prop::array::uniform3(-2.0..2.0f64)) {
        let t = DVec3::from(t);
        let (ma, mb) = (moved(&a, r, t), moved(&b, r, t));
        prop_assert!((clearance(&a, &b) - clearance(&ma, &mb)).abs() <= 1e-9);
        prop_assert!(intersects(&a, &b) == intersects(&ma, &mb) || tie(&a, &b));
    }

    #[test]
    fn intersects_matches_clearance(a in shape(), b in shape()) {
        let c = clearance(&a, &b);
        prop_assert!(c >= 0.0);
        if intersects(&a, &b) {
            prop_assert!(c <= 1e-9, "intersects, but clearance {}", c);
        } else {
            prop_assert!(c > 0.0, "apart, but clearance 0");
        }
    }

    #[test]
    fn segment_box_is_exact(s in point(), e in point(), h in prop::array::uniform3(0.005..0.15f64)) {
        let h = DVec3::from(h);
        let exact = segment_box_dist2(s, e, h).sqrt();
        let o = Obb { centre: DVec3::ZERO, axes: DMat3::IDENTITY, half: h };
        let n = 2000;
        let sampled = (0..=n).map(|k| point_box(s.lerp(e, f64::from(k) / f64::from(n)), &o)).fold(f64::INFINITY, f64::min);
        prop_assert!(sampled >= exact - 1e-12, "sampled {} below exact {}", sampled, exact);
        prop_assert!(sampled <= exact + (e - s).length() / f64::from(n) + 1e-12, "sampled {} far above exact {}", sampled, exact);
    }

    #[test]
    fn box_clearance_is_between_independent_bounds(
        ca in point(), ra in rotation(), ha in prop::array::uniform3(0.005..0.15f64),
        cb in point(), rb in rotation(), hb in prop::array::uniform3(0.005..0.15f64),
    ) {
        let a = Obb { centre: ca, axes: ra, half: DVec3::from(ha) };
        let b = Obb { centre: cb, axes: rb, half: DVec3::from(hb) };
        let c = clearance(&Shape::Box(a), &Shape::Box(b));
        prop_assert!(sat_gap(&a, &b) <= c + 1e-12, "SAT gap {} above clearance {}", sat_gap(&a, &b), c);
        let upper = surface(&a).iter().map(|p| point_box(*p, &b))
            .chain(surface(&b).iter().map(|p| point_box(*p, &a)))
            .fold(f64::INFINITY, f64::min);
        prop_assert!(c <= upper + 1e-12, "clearance {} above a sampled distance {}", c, upper);
    }
}
