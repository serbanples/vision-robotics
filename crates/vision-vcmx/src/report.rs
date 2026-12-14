//! The import report, in Markdown: the archive's hash, what the station holds, what was skipped and why, and which
//! catalog components' meshes are missing. It is built from the layout and the station alone, which hold no network
//! settings, so none can appear in it.

use std::fmt::Write;

use crate::Archive;
use crate::layout::Layout;
use crate::station::Import;

/// The names of the entries in which two archives differ, and those only one holds, in the first archive's order.
pub fn differences(a: &Archive, b: &Archive) -> Vec<String> {
    let mut out: Vec<String> = a
        .entries()
        .iter()
        .filter(|e| b.entry(&e.name).is_none_or(|other| other.sha256 != e.sha256))
        .map(|e| e.name.clone())
        .collect();
    out.extend(b.entries().iter().filter(|e| a.entry(&e.name).is_none()).map(|e| e.name.clone()));
    out
}

/// Text for a table cell: `|` escaped, line breaks as spaces.
fn cell(text: &str) -> String {
    text.replace('|', "\\|").replace(['\n', '\r'], " ")
}

impl Import {
    /// The report for this import of `layout`.
    pub fn report(&self, layout: &Layout) -> String {
        let s = &self.station;
        let d = &s.diagnostics;
        let mut r = String::new();
        let _ = writeln!(r, "# Station import report\n");
        let _ = writeln!(
            r,
            "Archive SHA-256: `{}`. PackAndGo: {}.\n",
            layout.sha256,
            if layout.pack_and_go { "on" } else { "off" }
        );
        let _ = writeln!(r, "| What | Count |\n|---|---:|");
        let rows = [
            ("Scene nodes", layout.nodes.len()),
            ("Components", layout.stats.components),
            ("Robots", s.robots.len()),
            ("Tool boxes", s.robots.iter().map(|r| r.attachments.len()).sum()),
            ("Equipment boxes", s.equipment().count()),
            ("Object boxes", s.objects().count()),
            ("Excluded pairs (base mounts)", s.excluded_pairs.len()),
            ("Primitive meshes", d.primitives),
            ("Embedded 3DS meshes", d.embedded_meshes),
            ("Catalog components drawn as stand-ins", d.proxies),
            ("Skipped features", d.skipped.len()),
        ];
        for (what, n) in rows {
            let _ = writeln!(r, "| {what} | {n} |");
        }
        let _ = writeln!(
            r,
            "\n## Robots (base in mm)\n\n| Id | Name | Model | x | y | z | Tools |\n|---|---|---|---:|---:|---:|---:|"
        );
        for robot in &s.robots {
            let [x, y, z] = [robot.base[12], robot.base[13], robot.base[14]];
            let _ = writeln!(
                r,
                "| {} | {} | {} | {x:.1} | {y:.1} | {z:.1} | {} |",
                cell(&robot.id),
                cell(&robot.name),
                cell(&robot.model),
                robot.attachments.len()
            );
        }
        let _ = writeln!(
            r,
            "\n## Missing catalog meshes\n\n| Component file | Instances | Missing meshes |\n|---|---:|---:|"
        );
        for c in &layout.missing_components {
            let _ = writeln!(
                r,
                "| {} | {} | {} |",
                cell(c.file.as_deref().unwrap_or(&c.vcid)),
                c.instances.len(),
                c.resources.len()
            );
        }
        let _ = writeln!(r, "\n## Skipped features\n\n| Line | Reason |\n|---:|---|");
        for skipped in &d.skipped {
            let _ = writeln!(r, "| {} | {} |", skipped.line, cell(&skipped.reason));
        }
        r
    }
}
