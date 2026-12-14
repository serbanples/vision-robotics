//! The parts of three.js 0.187 that megatron's station depends on, ported so that every operation happens in the same
//! order with the same rounding: matrices, quaternions, vectors and boxes in `f64`, as JavaScript numbers. Each
//! function names its source (`src/math/<File>.js`). Vertex buffers (`geometry`) are `f32`, as `Float32Array`s are.
//!
//! Matrices are fixed `[f64; 16]` arrays indexed by constants or by loops over their own bounds, so indexing can't fail.

#![allow(clippy::indexing_slicing)]

/// `Math.min` over two numbers: NaN wins, and −0 is less than +0.
pub(crate) fn js_min(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if a < b || (a == b && a.is_sign_negative()) {
        a
    } else {
        b
    }
}

/// `Math.max` over two numbers: NaN wins, and +0 is greater than −0.
pub(crate) fn js_max(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if a > b || (a == b && b.is_sign_negative()) {
        a
    } else {
        b
    }
}

/// `MathUtils.degToRad`.
pub(crate) fn deg_to_rad(degrees: f64) -> f64 {
    degrees * (std::f64::consts::PI / 180.0)
}

/// `MathUtils.radToDeg`.
pub(crate) fn rad_to_deg(radians: f64) -> f64 {
    radians * (180.0 / std::f64::consts::PI)
}

/// A 3-vector (`Vector3.js`).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vector3 {
    /// x.
    pub x: f64,
    /// y.
    pub y: f64,
    /// z.
    pub z: f64,
}

impl Vector3 {
    /// A vector.
    pub const fn new(x: f64, y: f64, z: f64) -> Vector3 {
        Vector3 { x, y, z }
    }

    /// `applyMatrix4`: a point, with the projective divide.
    pub fn apply_matrix4(self, m: &Matrix4) -> Vector3 {
        let (x, y, z) = (self.x, self.y, self.z);
        let e = &m.0;
        let w = 1.0 / (e[3] * x + e[7] * y + e[11] * z + e[15]);
        Vector3 {
            x: (e[0] * x + e[4] * y + e[8] * z + e[12]) * w,
            y: (e[1] * x + e[5] * y + e[9] * z + e[13]) * w,
            z: (e[2] * x + e[6] * y + e[10] * z + e[14]) * w,
        }
    }

    /// `length`.
    pub fn length(self) -> f64 {
        (self.x * self.x + self.y * self.y + self.z * self.z).sqrt()
    }

    /// `setFromMatrixPosition`.
    pub fn from_matrix_position(m: &Matrix4) -> Vector3 {
        Vector3::new(m.0[12], m.0[13], m.0[14])
    }

    /// `setFromMatrixScale`: the lengths of the first three columns.
    pub fn from_matrix_scale(m: &Matrix4) -> Vector3 {
        let column = |i: usize| Vector3::new(m.0[4 * i], m.0[4 * i + 1], m.0[4 * i + 2]).length();
        Vector3::new(column(0), column(1), column(2))
    }

    fn min(self, o: Vector3) -> Vector3 {
        Vector3::new(js_min(self.x, o.x), js_min(self.y, o.y), js_min(self.z, o.z))
    }

    fn max(self, o: Vector3) -> Vector3 {
        Vector3::new(js_max(self.x, o.x), js_max(self.y, o.y), js_max(self.z, o.z))
    }

    /// As `[x, y, z]`.
    pub fn to_array(self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }
}

/// A rotation (`Quaternion.js`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quaternion {
    /// x.
    pub x: f64,
    /// y.
    pub y: f64,
    /// z.
    pub z: f64,
    /// w.
    pub w: f64,
}

impl Quaternion {
    /// The identity.
    pub const IDENTITY: Quaternion = Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };

    /// `setFromRotationMatrix`: from the upper 3×3 of a pure rotation.
    pub fn from_rotation_matrix(m: &Matrix4) -> Quaternion {
        let te = &m.0;
        let (m11, m12, m13) = (te[0], te[4], te[8]);
        let (m21, m22, m23) = (te[1], te[5], te[9]);
        let (m31, m32, m33) = (te[2], te[6], te[10]);
        let trace = m11 + m22 + m33;
        if trace > 0.0 {
            let s = 0.5 / (trace + 1.0).sqrt();
            Quaternion { w: 0.25 / s, x: (m32 - m23) * s, y: (m13 - m31) * s, z: (m21 - m12) * s }
        } else if m11 > m22 && m11 > m33 {
            let s = 2.0 * (1.0 + m11 - m22 - m33).sqrt();
            Quaternion { w: (m32 - m23) / s, x: 0.25 * s, y: (m12 + m21) / s, z: (m13 + m31) / s }
        } else if m22 > m33 {
            let s = 2.0 * (1.0 + m22 - m11 - m33).sqrt();
            Quaternion { w: (m13 - m31) / s, x: (m12 + m21) / s, y: 0.25 * s, z: (m23 + m32) / s }
        } else {
            let s = 2.0 * (1.0 + m33 - m11 - m22).sqrt();
            Quaternion { w: (m21 - m12) / s, x: (m13 + m31) / s, y: (m23 + m32) / s, z: 0.25 * s }
        }
    }

    /// `setFromEuler` with three.js's default order, `XYZ`.
    pub fn from_euler_xyz(x: f64, y: f64, z: f64) -> Quaternion {
        let (c1, c2, c3) = ((x / 2.0).cos(), (y / 2.0).cos(), (z / 2.0).cos());
        let (s1, s2, s3) = ((x / 2.0).sin(), (y / 2.0).sin(), (z / 2.0).sin());
        Quaternion {
            x: s1 * c2 * c3 + c1 * s2 * s3,
            y: c1 * s2 * c3 - s1 * c2 * s3,
            z: c1 * c2 * s3 + s1 * s2 * c3,
            w: c1 * c2 * c3 - s1 * s2 * s3,
        }
    }
}

/// A 4×4 matrix, column-major like three.js's `elements` (`Matrix4.js`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Matrix4(pub [f64; 16]);

impl Default for Matrix4 {
    fn default() -> Matrix4 {
        Matrix4::IDENTITY
    }
}

impl Matrix4 {
    /// The identity.
    pub const IDENTITY: Matrix4 =
        Matrix4([1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]);

    /// `set`: from 16 values in row-major order.
    #[allow(clippy::too_many_arguments)]
    #[rustfmt::skip]
    pub const fn set(
        n11: f64, n12: f64, n13: f64, n14: f64, n21: f64, n22: f64, n23: f64, n24: f64,
        n31: f64, n32: f64, n33: f64, n34: f64, n41: f64, n42: f64, n43: f64, n44: f64,
    ) -> Matrix4 {
        Matrix4([n11, n21, n31, n41, n12, n22, n32, n42, n13, n23, n33, n43, n14, n24, n34, n44])
    }

    /// `makeTranslation(x, y, z)`.
    #[rustfmt::skip]
    pub const fn translation(x: f64, y: f64, z: f64) -> Matrix4 {
        Matrix4::set(1.0, 0.0, 0.0, x, 0.0, 1.0, 0.0, y, 0.0, 0.0, 1.0, z, 0.0, 0.0, 0.0, 1.0)
    }

    /// `makeScale(x, y, z)`.
    #[rustfmt::skip]
    pub const fn scaling(x: f64, y: f64, z: f64) -> Matrix4 {
        Matrix4::set(x, 0.0, 0.0, 0.0, 0.0, y, 0.0, 0.0, 0.0, 0.0, z, 0.0, 0.0, 0.0, 0.0, 1.0)
    }

    /// `makeRotationX(theta)`.
    #[rustfmt::skip]
    pub fn rotation_x(theta: f64) -> Matrix4 {
        let (c, s) = (theta.cos(), theta.sin());
        Matrix4::set(1.0, 0.0, 0.0, 0.0, 0.0, c, -s, 0.0, 0.0, s, c, 0.0, 0.0, 0.0, 0.0, 1.0)
    }

    /// `makeRotationY(theta)`.
    #[rustfmt::skip]
    pub fn rotation_y(theta: f64) -> Matrix4 {
        let (c, s) = (theta.cos(), theta.sin());
        Matrix4::set(c, 0.0, s, 0.0, 0.0, 1.0, 0.0, 0.0, -s, 0.0, c, 0.0, 0.0, 0.0, 0.0, 1.0)
    }

    /// `makeRotationZ(theta)`.
    #[rustfmt::skip]
    pub fn rotation_z(theta: f64) -> Matrix4 {
        let (c, s) = (theta.cos(), theta.sin());
        Matrix4::set(c, -s, 0.0, 0.0, s, c, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    }

    /// `multiplyMatrices(self, b)`: `self · b`.
    #[allow(clippy::many_single_char_names)]
    pub fn multiply(&self, b: &Matrix4) -> Matrix4 {
        let ae = &self.0;
        let be = &b.0;
        let (a11, a12, a13, a14) = (ae[0], ae[4], ae[8], ae[12]);
        let (a21, a22, a23, a24) = (ae[1], ae[5], ae[9], ae[13]);
        let (a31, a32, a33, a34) = (ae[2], ae[6], ae[10], ae[14]);
        let (a41, a42, a43, a44) = (ae[3], ae[7], ae[11], ae[15]);
        let (b11, b12, b13, b14) = (be[0], be[4], be[8], be[12]);
        let (b21, b22, b23, b24) = (be[1], be[5], be[9], be[13]);
        let (b31, b32, b33, b34) = (be[2], be[6], be[10], be[14]);
        let (b41, b42, b43, b44) = (be[3], be[7], be[11], be[15]);
        let mut te = [0.0; 16];
        te[0] = a11 * b11 + a12 * b21 + a13 * b31 + a14 * b41;
        te[4] = a11 * b12 + a12 * b22 + a13 * b32 + a14 * b42;
        te[8] = a11 * b13 + a12 * b23 + a13 * b33 + a14 * b43;
        te[12] = a11 * b14 + a12 * b24 + a13 * b34 + a14 * b44;
        te[1] = a21 * b11 + a22 * b21 + a23 * b31 + a24 * b41;
        te[5] = a21 * b12 + a22 * b22 + a23 * b32 + a24 * b42;
        te[9] = a21 * b13 + a22 * b23 + a23 * b33 + a24 * b43;
        te[13] = a21 * b14 + a22 * b24 + a23 * b34 + a24 * b44;
        te[2] = a31 * b11 + a32 * b21 + a33 * b31 + a34 * b41;
        te[6] = a31 * b12 + a32 * b22 + a33 * b32 + a34 * b42;
        te[10] = a31 * b13 + a32 * b23 + a33 * b33 + a34 * b43;
        te[14] = a31 * b14 + a32 * b24 + a33 * b34 + a34 * b44;
        te[3] = a41 * b11 + a42 * b21 + a43 * b31 + a44 * b41;
        te[7] = a41 * b12 + a42 * b22 + a43 * b32 + a44 * b42;
        te[11] = a41 * b13 + a42 * b23 + a43 * b33 + a44 * b43;
        te[15] = a41 * b14 + a42 * b24 + a43 * b34 + a44 * b44;
        Matrix4(te)
    }

    /// `premultiply(m)`: `m · self`.
    pub fn premultiply(&self, m: &Matrix4) -> Matrix4 {
        m.multiply(self)
    }

    /// `transpose`.
    pub fn transpose(&self) -> Matrix4 {
        let t = &self.0;
        Matrix4([t[0], t[4], t[8], t[12], t[1], t[5], t[9], t[13], t[2], t[6], t[10], t[14], t[3], t[7], t[11], t[15]])
    }

    /// `invert`: the inverse, or all zeros when the determinant is 0.
    pub fn invert(&self) -> Matrix4 {
        let te = &self.0;
        let (n11, n21, n31, n41) = (te[0], te[1], te[2], te[3]);
        let (n12, n22, n32, n42) = (te[4], te[5], te[6], te[7]);
        let (n13, n23, n33, n43) = (te[8], te[9], te[10], te[11]);
        let (n14, n24, n34, n44) = (te[12], te[13], te[14], te[15]);
        let t1 = n11 * n22 - n21 * n12;
        let t2 = n11 * n32 - n31 * n12;
        let t3 = n11 * n42 - n41 * n12;
        let t4 = n21 * n32 - n31 * n22;
        let t5 = n21 * n42 - n41 * n22;
        let t6 = n31 * n42 - n41 * n32;
        let t7 = n13 * n24 - n23 * n14;
        let t8 = n13 * n34 - n33 * n14;
        let t9 = n13 * n44 - n43 * n14;
        let t10 = n23 * n34 - n33 * n24;
        let t11 = n23 * n44 - n43 * n24;
        let t12 = n33 * n44 - n43 * n34;
        let det = t1 * t12 - t2 * t11 + t3 * t10 + t4 * t9 - t5 * t8 + t6 * t7;
        if det == 0.0 {
            return Matrix4([0.0; 16]);
        }
        let d = 1.0 / det;
        Matrix4([
            (n22 * t12 - n32 * t11 + n42 * t10) * d,
            (n31 * t11 - n21 * t12 - n41 * t10) * d,
            (n24 * t6 - n34 * t5 + n44 * t4) * d,
            (n33 * t5 - n23 * t6 - n43 * t4) * d,
            (n32 * t9 - n12 * t12 - n42 * t8) * d,
            (n11 * t12 - n31 * t9 + n41 * t8) * d,
            (n34 * t3 - n14 * t6 - n44 * t2) * d,
            (n13 * t6 - n33 * t3 + n43 * t2) * d,
            (n12 * t11 - n22 * t9 + n42 * t7) * d,
            (n21 * t9 - n11 * t11 - n41 * t7) * d,
            (n14 * t5 - n24 * t3 + n44 * t1) * d,
            (n23 * t3 - n13 * t5 - n43 * t1) * d,
            (n22 * t8 - n12 * t10 - n32 * t7) * d,
            (n11 * t10 - n21 * t8 + n31 * t7) * d,
            (n24 * t2 - n14 * t4 - n34 * t1) * d,
            (n13 * t4 - n23 * t2 + n33 * t1) * d,
        ])
    }

    /// `determinantAffine`: the determinant of the upper 3×3.
    pub fn determinant_affine(&self) -> f64 {
        let te = &self.0;
        let (n11, n12, n13) = (te[0], te[4], te[8]);
        let (n21, n22, n23) = (te[1], te[5], te[9]);
        let (n31, n32, n33) = (te[2], te[6], te[10]);
        n11 * (n22 * n33 - n23 * n32) - n12 * (n21 * n33 - n23 * n31) + n13 * (n21 * n32 - n22 * n31)
    }

    /// `scale(v)`: each of the first three columns times a component of `v`.
    pub fn scale(&self, v: Vector3) -> Matrix4 {
        let mut te = self.0;
        for (column, factor) in [(0, v.x), (4, v.y), (8, v.z)] {
            for row in 0..4 {
                te[column + row] *= factor;
            }
        }
        Matrix4(te)
    }

    /// `compose(position, quaternion, scale)`.
    pub fn compose(position: Vector3, q: Quaternion, scale: Vector3) -> Matrix4 {
        let (x, y, z, w) = (q.x, q.y, q.z, q.w);
        let (x2, y2, z2) = (x + x, y + y, z + z);
        let (xx, xy, xz) = (x * x2, x * y2, x * z2);
        let (yy, yz, zz) = (y * y2, y * z2, z * z2);
        let (wx, wy, wz) = (w * x2, w * y2, w * z2);
        let (sx, sy, sz) = (scale.x, scale.y, scale.z);
        Matrix4([
            (1.0 - (yy + zz)) * sx,
            (xy + wz) * sx,
            (xz - wy) * sx,
            0.0,
            (xy - wz) * sy,
            (1.0 - (xx + zz)) * sy,
            (yz + wx) * sy,
            0.0,
            (xz + wy) * sz,
            (yz - wx) * sz,
            (1.0 - (xx + yy)) * sz,
            0.0,
            position.x,
            position.y,
            position.z,
            1.0,
        ])
    }

    /// `decompose`: position, quaternion and scale; a mirror goes into a negative x scale.
    pub fn decompose(&self) -> (Vector3, Quaternion, Vector3) {
        let te = &self.0;
        let position = Vector3::new(te[12], te[13], te[14]);
        let det = self.determinant_affine();
        if det == 0.0 {
            return (position, Quaternion::IDENTITY, Vector3::new(1.0, 1.0, 1.0));
        }
        let mut sx = Vector3::new(te[0], te[1], te[2]).length();
        let sy = Vector3::new(te[4], te[5], te[6]).length();
        let sz = Vector3::new(te[8], te[9], te[10]).length();
        if det < 0.0 {
            sx = -sx;
        }
        let mut m = *self;
        let (ix, iy, iz) = (1.0 / sx, 1.0 / sy, 1.0 / sz);
        m.0[0] *= ix;
        m.0[1] *= ix;
        m.0[2] *= ix;
        m.0[4] *= iy;
        m.0[5] *= iy;
        m.0[6] *= iy;
        m.0[8] *= iz;
        m.0[9] *= iz;
        m.0[10] *= iz;
        (position, Quaternion::from_rotation_matrix(&m), Vector3::new(sx, sy, sz))
    }
}

/// An axis-aligned box (`Box3.js`). Empty is `min = +∞, max = −∞`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Box3 {
    /// The low corner.
    pub min: Vector3,
    /// The high corner.
    pub max: Vector3,
}

impl Default for Box3 {
    fn default() -> Box3 {
        Box3::EMPTY
    }
}

impl Box3 {
    /// `makeEmpty`.
    pub const EMPTY: Box3 = Box3 {
        min: Vector3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
        max: Vector3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
    };

    /// `expandByPoint`.
    pub fn expand_by_point(&mut self, p: Vector3) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }

    /// `setFromPoints`.
    pub fn from_points(points: impl IntoIterator<Item = Vector3>) -> Box3 {
        let mut b = Box3::EMPTY;
        for p in points {
            b.expand_by_point(p);
        }
        b
    }

    /// `isEmpty`.
    pub fn is_empty(&self) -> bool {
        self.max.x < self.min.x || self.max.y < self.min.y || self.max.z < self.min.z
    }

    /// `union`.
    pub fn union(&mut self, other: &Box3) {
        self.min = self.min.min(other.min);
        self.max = self.max.max(other.max);
    }

    /// `applyMatrix4`: the box around the 8 transformed corners.
    pub fn apply_matrix4(&self, m: &Matrix4) -> Box3 {
        if self.is_empty() {
            return *self;
        }
        let (lo, hi) = (self.min, self.max);
        Box3::from_points(
            [
                (lo.x, lo.y, lo.z),
                (lo.x, lo.y, hi.z),
                (lo.x, hi.y, lo.z),
                (lo.x, hi.y, hi.z),
                (hi.x, lo.y, lo.z),
                (hi.x, lo.y, hi.z),
                (hi.x, hi.y, lo.z),
                (hi.x, hi.y, hi.z),
            ]
            .map(|(x, y, z)| Vector3::new(x, y, z).apply_matrix4(m)),
        )
    }

    /// `getCenter`: (0, 0, 0) when empty.
    pub fn center(&self) -> Vector3 {
        if self.is_empty() {
            return Vector3::default();
        }
        Vector3::new((self.min.x + self.max.x) * 0.5, (self.min.y + self.max.y) * 0.5, (self.min.z + self.max.z) * 0.5)
    }

    /// `getSize`: (0, 0, 0) when empty.
    pub fn size(&self) -> Vector3 {
        if self.is_empty() {
            return Vector3::default();
        }
        Vector3::new(self.max.x - self.min.x, self.max.y - self.min.y, self.max.z - self.min.z)
    }
}
