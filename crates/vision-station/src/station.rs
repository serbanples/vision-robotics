//! The station: arms, shapes, pair rules (a port of megatron's `detectCollisions`, see `PROVENANCE.md`) and a
//! sweep-and-prune broadphase.

use std::collections::HashMap;
use std::path::Path;

use ur_kinematics::{DAffine3, DVec3, JointLimits, Kinematics};
use vision_types::{ArmId, BoxProxy, Joints, Pose, ShapeId, StationDef};

use crate::StationError;
use crate::kernels::{Aabb, Capsule, Obb, Shape, clearance, intersects};

/// One arm's kinematics, in the world.
#[derive(Debug, Clone, PartialEq)]
pub struct ArmKinematics {
    /// The arm's id.
    pub id: ArmId,
    /// Its DH kinematics, with its TCP.
    pub kin: Kinematics,
    /// Its base in the world.
    pub t_world_base: DAffine3,
    /// Its joint limits.
    pub limits: JointLimits,
    /// Its home joints.
    pub home: Joints,
}

/// Who a shape belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Owner {
    /// Equipment or an object: fixed in M0.
    Static,
    /// An arm's link capsule (`link` is its DH frame) or attachment (`link` is `None`).
    Arm {
        /// The arm's index.
        arm: usize,
        /// The capsule's DH frame, or `None` for an attachment.
        link: Option<u8>,
    },
}

/// What a shape is.
#[derive(Debug, Clone, PartialEq)]
pub struct ShapeInfo {
    /// Its id.
    pub id: ShapeId,
    /// Its name.
    pub name: String,
    /// Who it belongs to.
    pub owner: Owner,
}

/// Two shapes that collide, by index (`a < b`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct CollisionPair {
    /// The first shape's index.
    pub a: usize,
    /// The second's.
    pub b: usize,
}

/// How a shape is placed.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Template {
    /// Fixed in the world.
    Static,
    /// A capsule in DH frame `frame` of arm `arm`.
    Capsule { arm: usize, frame: usize, a: DVec3, b: DVec3, radius: f64 },
    /// A box in the flange frame of arm `arm`.
    Attachment { arm: usize, local: DAffine3, half: DVec3 },
}

/// The world shapes for one set of joint values, and the broadphase's buffers. Made by [`Station::shape_set`].
#[derive(Debug, Clone, PartialEq)]
pub struct ShapeSet {
    shapes: Vec<Shape>,
    aabbs: Vec<Aabb>,
    order: Vec<usize>,
    active: Vec<usize>,
}

impl ShapeSet {
    /// The shapes, in the station's order.
    pub fn shapes(&self) -> &[Shape] {
        &self.shapes
    }

    /// Their bounding boxes.
    pub fn aabbs(&self) -> &[Aabb] {
        &self.aabbs
    }
}

/// The station at run time.
#[derive(Debug, Clone, PartialEq)]
pub struct Station {
    def: StationDef,
    arms: Vec<ArmKinematics>,
    info: Vec<ShapeInfo>,
    templates: Vec<Template>,
    statics: Vec<Shape>,
    allowed: Vec<u64>,
}

fn obb(t: &DAffine3, size: [f64; 3]) -> Obb {
    Obb { centre: t.translation, axes: t.matrix3, half: DVec3::from(size) * 0.5 }
}

fn affine(p: &Pose) -> DAffine3 {
    p.to_affine()
}

/// megatron's pair rules 1 and 2: whether two owners' shapes are ever compared.
fn rule_allows(a: Owner, b: Owner) -> bool {
    match (a, b) {
        (Owner::Static, Owner::Static) => false,
        (Owner::Arm { arm: x, link: la }, Owner::Arm { arm: y, link: lb }) if x == y => match (la, lb) {
            (Some(i), Some(j)) => i.abs_diff(j) > 1,
            (None, None) => false,
            // Tool mounting volumes overlap the final two wrist links by construction.
            (None, Some(l)) | (Some(l), None) => l < 4,
        },
        _ => true,
    }
}

impl Station {
    /// Reads, validates and builds the station in a `station.toml`.
    pub fn load(path: &Path) -> Result<Station, StationError> {
        let text =
            std::fs::read_to_string(path).map_err(|source| StationError::Io { path: path.to_owned(), source })?;
        let def: StationDef = toml::from_str(&text)
            .map_err(|e| StationError::Toml { path: path.to_owned(), message: e.message().to_owned() })?;
        Station::new(&def)
    }

    /// Validates and builds a station.
    pub fn new(def: &StationDef) -> Result<Station, StationError> {
        def.validate().map_err(StationError::Invalid)?;
        let mut info = Vec::new();
        let mut templates = Vec::new();
        let mut statics = Vec::new();
        let mut add_static = |info: &mut Vec<ShapeInfo>, parent: &Pose, b: &BoxProxy| {
            info.push(ShapeInfo { id: b.id.clone(), name: b.name.clone(), owner: Owner::Static });
            templates.push(Template::Static);
            statics.push(Shape::Box(obb(&(affine(parent) * affine(&b.pose)), b.size)));
        };
        for e in &def.equipment {
            for b in &e.boxes {
                add_static(&mut info, &e.pose, b);
            }
        }
        for o in &def.objects {
            for b in &o.boxes {
                add_static(&mut info, &o.pose, b);
            }
        }
        let mut arms = Vec::new();
        for (index, a) in def.arms.iter().enumerate() {
            arms.push(ArmKinematics {
                id: a.id.clone(),
                kin: Kinematics::new(a.model.dh()).with_tool(affine(&a.tool.t_flange_tcp)),
                t_world_base: affine(&a.t_world_base),
                limits: a.limits.into(),
                home: a.home,
            });
            for c in &a.link_capsules {
                info.push(ShapeInfo {
                    id: c.id.clone(),
                    name: format!("{} / link {}", a.name, c.frame),
                    owner: Owner::Arm { arm: index, link: Some(c.frame) },
                });
                templates.push(Template::Capsule {
                    arm: index,
                    frame: usize::from(c.frame),
                    a: DVec3::from(c.a),
                    b: DVec3::from(c.b),
                    radius: c.radius,
                });
            }
            for b in &a.attachments {
                info.push(ShapeInfo {
                    id: b.id.clone(),
                    name: b.name.clone(),
                    owner: Owner::Arm { arm: index, link: None },
                });
                templates.push(Template::Attachment {
                    arm: index,
                    local: affine(&b.pose),
                    half: DVec3::from(b.size) * 0.5,
                });
            }
        }
        let n = info.len();
        let index: HashMap<&ShapeId, usize> = info.iter().enumerate().map(|(i, s)| (&s.id, i)).collect();
        let mut allowed = vec![0u64; (n * n).div_ceil(64)];
        let set = |allowed: &mut Vec<u64>, i: usize, j: usize, on: bool| {
            for k in [i * n + j, j * n + i] {
                if let Some(word) = allowed.get_mut(k / 64) {
                    if on {
                        *word |= 1 << (k % 64);
                    } else {
                        *word &= !(1 << (k % 64));
                    }
                }
            }
        };
        for (i, a) in info.iter().enumerate() {
            for (j, b) in info.iter().enumerate().skip(i + 1) {
                set(&mut allowed, i, j, rule_allows(a.owner, b.owner));
            }
        }
        for (a, b) in &def.excluded_pairs {
            if let (Some(&i), Some(&j)) = (index.get(a), index.get(b)) {
                set(&mut allowed, i, j, false);
            }
        }
        Ok(Station { def: def.clone(), arms, info, templates, statics, allowed })
    }

    /// The definition it was built from.
    pub fn def(&self) -> &StationDef {
        &self.def
    }

    /// The arms, in the definition's order.
    pub fn arms(&self) -> &[ArmKinematics] {
        &self.arms
    }

    /// Every arm's home joints, in arm order.
    pub fn home(&self) -> Vec<Joints> {
        self.arms.iter().map(|a| a.home).collect()
    }

    /// The shapes, in order: equipment boxes, object boxes, then each arm's capsules and attachments.
    pub fn shapes(&self) -> &[ShapeInfo] {
        &self.info
    }

    /// A shape's index, by id.
    pub fn shape_index(&self, id: &str) -> Option<usize> {
        self.info.iter().position(|s| s.id.as_str() == id)
    }

    /// Whether the pair rules (and the excluded pairs) let shapes `i` and `j` be compared at all.
    pub fn allowed(&self, i: usize, j: usize) -> bool {
        let k = i * self.info.len() + j;
        i < self.info.len() && j < self.info.len() && self.allowed.get(k / 64).is_some_and(|w| w >> (k % 64) & 1 == 1)
    }

    /// A shape set with every arm at home. Allocates; [`Station::update`] then reuses it.
    pub fn shape_set(&self) -> ShapeSet {
        let n = self.info.len();
        let mut set = ShapeSet {
            shapes: self
                .statics
                .iter()
                .copied()
                .chain(std::iter::repeat_n(
                    Shape::Capsule(Capsule { a: DVec3::ZERO, b: DVec3::ZERO, radius: 0.0 }),
                    n - self.statics.len(),
                ))
                .collect(),
            aabbs: vec![Aabb { min: DVec3::ZERO, max: DVec3::ZERO }; n],
            order: (0..n).collect(),
            active: Vec::with_capacity(n),
        };
        for (shape, aabb) in set.shapes.iter().zip(set.aabbs.iter_mut()) {
            *aabb = shape.aabb();
        }
        // Home joints are finite (validation), so this can't fail.
        _ = self.update(&mut set, &self.home());
        set
    }

    /// Moves the arms' shapes to `joints` (one per arm, in arm order, radians). Doesn't allocate.
    pub fn update(&self, set: &mut ShapeSet, joints: &[Joints]) -> Result<(), StationError> {
        if joints.len() != self.arms.len() {
            return Err(StationError::Joints(format!(
                "{} joint vectors were given for {} arms; give one per arm, in the station's order",
                joints.len(),
                self.arms.len()
            )));
        }
        if let Some(i) = joints.iter().position(|q| q.iter().any(|v| !v.is_finite())) {
            return Err(StationError::Joints(format!("arm {i}'s joints are not all finite: {:?}", joints.get(i))));
        }
        if set.shapes.len() != self.templates.len() {
            return Err(StationError::Joints("the shape set was made by another station".to_owned()));
        }
        for ((template, shape), aabb) in self.templates.iter().zip(set.shapes.iter_mut()).zip(set.aabbs.iter_mut()) {
            let placed = match *template {
                Template::Static => continue,
                Template::Capsule { arm, frame, a, b, radius } => {
                    let (Some(k), Some(q)) = (self.arms.get(arm), joints.get(arm)) else { continue };
                    let frames = k.kin.frames(q);
                    let world = k.t_world_base * frames.get(frame).copied().unwrap_or(DAffine3::IDENTITY);
                    Shape::Capsule(Capsule { a: world.transform_point3(a), b: world.transform_point3(b), radius })
                }
                Template::Attachment { arm, local, half } => {
                    let (Some(k), Some(q)) = (self.arms.get(arm), joints.get(arm)) else { continue };
                    let world = k.t_world_base * k.kin.fk_flange(q) * local;
                    Shape::Box(Obb { centre: world.translation, axes: world.matrix3, half })
                }
            };
            *shape = placed;
            *aabb = placed.aabb();
        }
        Ok(())
    }

    /// The colliding pairs, sorted. Allocates the result; see [`Station::detect_into`].
    pub fn detect(&self, set: &mut ShapeSet) -> Vec<CollisionPair> {
        let mut out = Vec::new();
        self.detect_into(set, &mut out);
        out
    }

    /// The colliding pairs, sorted, into `out` (cleared first): a sweep and prune on x over the bounding boxes, then
    /// the pair rules, the y and z overlap and the kernel. Doesn't allocate once `out` is large enough.
    pub fn detect_into(&self, set: &mut ShapeSet, out: &mut Vec<CollisionPair>) {
        out.clear();
        let ShapeSet { shapes, aabbs, order, active } = set;
        let min_x = |i: &usize| aabbs.get(*i).map_or(f64::NAN, |b| b.min.x);
        // Insertion sort: the order from the last call is nearly right after a small motion.
        for k in 1..order.len() {
            let mut j = k;
            while j > 0 && order.get(j - 1).map(min_x) > order.get(j).map(min_x) {
                order.swap(j - 1, j);
                j -= 1;
            }
        }
        active.clear();
        for &i in order.iter() {
            let (Some(bi), Some(si)) = (aabbs.get(i), shapes.get(i)) else { continue };
            active.retain(|j| aabbs.get(*j).is_some_and(|bj| bj.max.x >= bi.min.x));
            for &j in active.iter() {
                let (Some(bj), Some(sj)) = (aabbs.get(j), shapes.get(j)) else { continue };
                if self.allowed(i, j) && bi.overlaps(bj) && intersects(si, sj) {
                    out.push(CollisionPair { a: i.min(j), b: i.max(j) });
                }
            }
            active.push(i);
        }
        out.sort_unstable();
    }

    /// megatron's loop over every pair, in index order. The broadphase's oracle, for tests and benchmarks.
    pub fn detect_exhaustive(&self, set: &ShapeSet) -> Vec<CollisionPair> {
        let mut out = Vec::new();
        for (i, (si, bi)) in set.shapes.iter().zip(&set.aabbs).enumerate() {
            for (j, (sj, bj)) in set.shapes.iter().zip(&set.aabbs).enumerate().skip(i + 1) {
                if self.allowed(i, j) && bi.overlaps(bj) && intersects(si, sj) {
                    out.push(CollisionPair { a: i, b: j });
                }
            }
        }
        out
    }

    /// The distance between shapes `a` and `b` (m), 0 if they touch or overlap; `None` for an index out of range.
    pub fn clearance(&self, set: &ShapeSet, a: usize, b: usize) -> Option<f64> {
        Some(clearance(set.shapes.get(a)?, set.shapes.get(b)?))
    }
}
