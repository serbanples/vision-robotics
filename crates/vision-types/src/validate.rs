//! [`StationDef::validate`]: the checks serde's types can't express, ported from megatron's `isStation`.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fmt;

use crate::ids::is_valid_id;
use crate::pose::Pose;
use crate::station::{ArmDef, BoxProxy, CapsuleDef, StationDef};

/// How far a pose's quaternion norm may be from 1. It catches `[0, 0, 0, 0]` and Euler angles typed in by mistake;
/// [`Pose::to_affine`] normalizes what is left.
pub const ROTATION_NORM_TOLERANCE: f64 = 1e-6;

/// One thing wrong with a station definition.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Problem {
    /// Where it is, such as `arms[ur10e-1].home[2]`. An element of a list is named by its id when the id is well
    /// formed, and by its index otherwise.
    pub path: String,
    /// A sentence that starts with the path, says what is wrong and how to fix it, in SI units.
    pub message: String,
}

impl fmt::Display for Problem {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl StationDef {
    /// Checks everything deserializing doesn't, and returns every problem found, in document order:
    /// 1. there is at least one arm;
    /// 2. every id is well formed ([`is_valid_id`]), and every name is non-empty;
    /// 3. no id is used twice among arms, equipment, objects and shapes (link capsules, attachments, equipment and
    ///    object boxes);
    /// 4. every number is finite;
    /// 5. every pose's quaternion has norm 1, within [`ROTATION_NORM_TOLERANCE`];
    /// 6. box sizes and capsule radii are positive, and a capsule's DH frame is 0 to 6;
    /// 7. an arm's limits have `min < max` on every joint, within its model's hardware limits;
    /// 8. `home` is within the arm's limits;
    /// 9. a tool's mass is not negative;
    /// 10. every excluded pair names two different shapes that exist, and no pair is listed twice, in either order.
    ///
    /// A value that breaks one rule is not checked against later ones (a NaN in `home` is not also reported as
    /// outside the limits), so each mistake gives one problem.
    pub fn validate(&self) -> Result<(), Vec<Problem>> {
        let mut c = Check::default();
        c.id("id", self.id.as_str());
        c.name("name", &self.name);
        if self.arms.is_empty() {
            c.push("arms", "arms is empty. A station needs at least one arm.".to_owned());
        }
        for (i, arm) in self.arms.iter().enumerate() {
            c.arm(&element("arms", i, arm.id.as_str()), arm);
        }
        for (i, e) in self.equipment.iter().enumerate() {
            c.component(&element("equipment", i, e.id.as_str()), e.id.as_str(), &e.name, &e.pose, &e.boxes);
        }
        for (i, o) in self.objects.iter().enumerate() {
            c.component(&element("objects", i, o.id.as_str()), o.id.as_str(), &o.name, &o.pose, &o.boxes);
        }
        c.unique_ids(self);
        c.excluded_pairs(self);
        if c.problems.is_empty() { Ok(()) } else { Err(c.problems) }
    }
}

/// `list[id]` if `id` is well formed, else `list[index]`.
fn element(list: &str, index: usize, id: &str) -> String {
    if is_valid_id(id) { format!("{list}[{id}]") } else { format!("{list}[{index}]") }
}

/// `a`, `a and b`, `a, b and c`.
fn and_list(items: &[String]) -> String {
    match items {
        [] => String::new(),
        [one] => one.clone(),
        [init @ .., last] => format!("{} and {last}", init.join(", ")),
    }
}

#[derive(Default)]
struct Check {
    problems: Vec<Problem>,
}

impl Check {
    fn push(&mut self, path: &str, message: String) {
        self.problems.push(Problem { path: path.to_owned(), message });
    }

    /// Rule 2, ids.
    fn id(&mut self, path: &str, id: &str) {
        if !is_valid_id(id) {
            self.push(
                path,
                format!(
                    "{path} {id:?} is not a valid id. Use 1 to 64 lowercase letters, digits, `-` and `_`, starting \
                     with a letter or a digit."
                ),
            );
        }
    }

    /// Rule 2, names.
    fn name(&mut self, path: &str, name: &str) {
        if name.trim().is_empty() {
            self.push(path, format!("{path} is empty. Give it a name people can read."));
        }
    }

    /// Rule 4: whether `v` is finite, reporting it if not.
    fn finite(&mut self, path: &str, v: f64) -> bool {
        if !v.is_finite() {
            self.push(path, format!("{path} is {v}. Every number must be finite."));
        }
        v.is_finite()
    }

    /// Rule 4 for each element, as `path[i]`; whether all are finite.
    fn all_finite(&mut self, path: &str, vs: &[f64]) -> bool {
        vs.iter().enumerate().fold(true, |ok, (i, v)| self.finite(&format!("{path}[{i}]"), *v) && ok)
    }

    /// Rules 4 and 5.
    fn pose(&mut self, path: &str, pose: &Pose) {
        self.all_finite(&format!("{path}.translation"), &pose.translation);
        let rotation = format!("{path}.rotation");
        if self.all_finite(&rotation, &pose.rotation) {
            let norm = pose.rotation_norm();
            if (norm - 1.0).abs() > ROTATION_NORM_TOLERANCE {
                self.push(
                    &rotation,
                    format!(
                        "{rotation} has norm {norm:.6}, not 1. Use a unit quaternion [qx, qy, qz, qw] (a rotation of \
                         0 is [0, 0, 0, 1])."
                    ),
                );
            }
        }
    }

    /// Rules 2, 4, 5 and 6 for a box.
    fn box_proxy(&mut self, path: &str, b: &BoxProxy) {
        self.id(&format!("{path}.id"), b.id.as_str());
        self.name(&format!("{path}.name"), &b.name);
        self.pose(&format!("{path}.pose"), &b.pose);
        for (i, &s) in b.size.iter().enumerate() {
            let p = format!("{path}.size[{i}]");
            if self.finite(&p, s) && s <= 0.0 {
                self.push(&p, format!("{p} is {s} m. A box's edge lengths must be positive."));
            }
        }
    }

    /// Rules 2, 4 and 6 for a capsule.
    fn capsule(&mut self, path: &str, c: &CapsuleDef) {
        self.id(&format!("{path}.id"), c.id.as_str());
        if c.frame > 6 {
            let p = format!("{path}.frame");
            self.push(&p, format!("{p} is {}. Use a DH frame from 0 (the base) to 6 (the flange).", c.frame));
        }
        self.all_finite(&format!("{path}.a"), &c.a);
        self.all_finite(&format!("{path}.b"), &c.b);
        let p = format!("{path}.radius");
        if self.finite(&p, c.radius) && c.radius <= 0.0 {
            self.push(&p, format!("{p} is {} m. A capsule's radius must be positive.", c.radius));
        }
    }

    /// Rules 2 and 4 to 9 for an arm.
    fn arm(&mut self, path: &str, arm: &ArmDef) {
        self.id(&format!("{path}.id"), arm.id.as_str());
        self.name(&format!("{path}.name"), &arm.name);
        self.pose(&format!("{path}.t_world_base"), &arm.t_world_base);

        // Rule 7. `usable[j]`: joint j's limits are finite and ordered, so `home[j]` can be checked against them.
        let (min, max) = (arm.limits.min, arm.limits.max);
        let hw = arm.model.hardware_limits();
        let mut usable = [false; 6];
        for j in 0..6 {
            let (pmin, pmax) = (format!("{path}.limits.min[{j}]"), format!("{path}.limits.max[{j}]"));
            let finite = self.finite(&pmin, min[j]) & self.finite(&pmax, max[j]);
            if !finite {
                continue;
            }
            if min[j] >= max[j] {
                self.push(
                    &pmin,
                    format!("{pmin} is {} rad, not below {pmax} ({} rad). Make min smaller than max.", min[j], max[j]),
                );
            } else {
                usable[j] = true;
            }
            let model = arm.model;
            if min[j] < hw.min[j] {
                self.push(
                    &pmin,
                    format!(
                        "{pmin} is {} rad, below the {model}'s hardware limit {} rad. A station can narrow an arm's \
                         limits, never widen them.",
                        min[j], hw.min[j]
                    ),
                );
            }
            if max[j] > hw.max[j] {
                self.push(
                    &pmax,
                    format!(
                        "{pmax} is {} rad, above the {model}'s hardware limit {} rad. A station can narrow an arm's \
                         limits, never widen them.",
                        max[j], hw.max[j]
                    ),
                );
            }
        }

        // Rule 8.
        for (j, &h) in arm.home.iter().enumerate() {
            let p = format!("{path}.home[{j}]");
            if self.finite(&p, h) && usable[j] && !(min[j]..=max[j]).contains(&h) {
                self.push(
                    &p,
                    format!(
                        "{p} is {h} rad, outside the arm's limits {}..{} rad. Move the home pose inside the limits.",
                        min[j], max[j]
                    ),
                );
            }
        }

        // Rules 4, 5 and 9.
        self.pose(&format!("{path}.tool.t_flange_tcp"), &arm.tool.t_flange_tcp);
        let p = format!("{path}.tool.mass_kg");
        if self.finite(&p, arm.tool.mass_kg) && arm.tool.mass_kg < 0.0 {
            self.push(&p, format!("{p} is {} kg. A tool's mass can't be negative.", arm.tool.mass_kg));
        }
        self.all_finite(&format!("{path}.tool.cog_m"), &arm.tool.cog_m);

        for (k, c) in arm.link_capsules.iter().enumerate() {
            self.capsule(&element(&format!("{path}.link_capsules"), k, c.id.as_str()), c);
        }
        for (k, b) in arm.attachments.iter().enumerate() {
            self.box_proxy(&element(&format!("{path}.attachments"), k, b.id.as_str()), b);
        }
    }

    /// Rules 2, 4 and 5 for an equipment component or an object, and rules 2, 4, 5 and 6 for its boxes.
    fn component(&mut self, path: &str, id: &str, name: &str, pose: &Pose, boxes: &[BoxProxy]) {
        self.id(&format!("{path}.id"), id);
        self.name(&format!("{path}.name"), name);
        self.pose(&format!("{path}.pose"), pose);
        for (k, b) in boxes.iter().enumerate() {
            self.box_proxy(&element(&format!("{path}.boxes"), k, b.id.as_str()), b);
        }
    }

    /// Rule 3. Places are named by index, since the id is what they share.
    fn unique_ids(&mut self, s: &StationDef) {
        let mut places: BTreeMap<&str, Vec<String>> = BTreeMap::new();
        let mut add = |id, place: String| places.entry(id).or_default().push(place);
        for (i, arm) in s.arms.iter().enumerate() {
            add(arm.id.as_str(), format!("arms[{i}]"));
            for (k, c) in arm.link_capsules.iter().enumerate() {
                add(c.id.as_str(), format!("arms[{i}].link_capsules[{k}]"));
            }
            for (k, b) in arm.attachments.iter().enumerate() {
                add(b.id.as_str(), format!("arms[{i}].attachments[{k}]"));
            }
        }
        for (i, e) in s.equipment.iter().enumerate() {
            add(e.id.as_str(), format!("equipment[{i}]"));
            for (k, b) in e.boxes.iter().enumerate() {
                add(b.id.as_str(), format!("equipment[{i}].boxes[{k}]"));
            }
        }
        for (i, object) in s.objects.iter().enumerate() {
            add(object.id.as_str(), format!("objects[{i}]"));
            for (k, b) in object.boxes.iter().enumerate() {
                add(b.id.as_str(), format!("objects[{i}].boxes[{k}]"));
            }
        }
        for (id, places) in places.into_iter().filter(|(_, p)| p.len() > 1) {
            let path = format!("{}.id", places[1]);
            self.push(
                &path,
                format!(
                    "{id:?} is the id of {}. Give every arm, equipment component, object and shape its own id.",
                    and_list(&places)
                ),
            );
        }
    }

    /// Rule 10.
    fn excluded_pairs(&mut self, s: &StationDef) {
        let arm_shapes = s.arms.iter().flat_map(|a| {
            a.link_capsules.iter().map(|c| c.id.as_str()).chain(a.attachments.iter().map(|b| b.id.as_str()))
        });
        let object_boxes = s.objects.iter().flat_map(|o| o.boxes.iter().map(|b| b.id.as_str()));
        let equipment_boxes = s.equipment.iter().flat_map(|e| e.boxes.iter().map(|b| b.id.as_str()));
        let shapes: BTreeSet<&str> = arm_shapes.chain(equipment_boxes).chain(object_boxes).collect();

        let mut seen: HashMap<(&str, &str), usize> = HashMap::new();
        for (i, (a, b)) in s.excluded_pairs.iter().enumerate() {
            let (a, b) = (a.as_str(), b.as_str());
            let path = format!("excluded_pairs[{i}]");
            if a == b {
                self.push(&path, format!("{path} names {a:?} twice. A pair needs two different shapes."));
                continue;
            }
            for id in [a, b].into_iter().filter(|id| !shapes.contains(id)) {
                self.push(
                    &path,
                    format!(
                        "{path} names {id:?}, which is not a shape in this station. Use the id of a link capsule, an \
                         attachment, an equipment box or an object's box."
                    ),
                );
            }
            match seen.get(&(a.min(b), a.max(b))) {
                Some(first) => self.push(
                    &path,
                    format!("{path} repeats excluded_pairs[{first}] ({a:?}, {b:?}). List each pair once."),
                ),
                None => {
                    seen.insert((a.min(b), a.max(b)), i);
                }
            }
        }
    }
}
