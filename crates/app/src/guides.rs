//! Craft guides (the agent "skills"): markdown compiled into the binary, served by get_guide
//! and as guide:// resources. They cost no context until an agent asks for one.

use std::sync::OnceLock;

pub struct Guide {
    pub topic: &'static str,
    pub title: &'static str,
    pub summary: &'static str,
    pub body: &'static str,
}

const FILES: &[(&str, &str)] = &[
    ("modeling", include_str!("../../../guides/modeling.md")),
    ("selection", include_str!("../../../guides/selection.md")),
    ("materials", include_str!("../../../guides/materials.md")),
    ("scene", include_str!("../../../guides/scene.md")),
    ("animation", include_str!("../../../guides/animation.md")),
    ("cleanup", include_str!("../../../guides/cleanup.md")),
    ("export", include_str!("../../../guides/export.md")),
    ("pipeline", include_str!("../../../guides/pipeline.md")),
];

/// Splits `---\ntitle: ..\nsummary: ..\n---\nbody` into its parts.
fn parse(topic: &'static str, text: &'static str) -> Guide {
    let mut g = Guide { topic, title: topic, summary: "", body: text };
    if let Some(rest) = text.strip_prefix("---\n")
        && let Some((head, body)) = rest.split_once("\n---\n")
    {
        for line in head.lines() {
            match line.split_once(':') {
                Some(("title", v)) => g.title = v.trim(),
                Some(("summary", v)) => g.summary = v.trim(),
                _ => {}
            }
        }
        g.body = body.trim_start();
    }
    g
}

pub fn all() -> &'static [Guide] {
    static ALL: OnceLock<Vec<Guide>> = OnceLock::new();
    ALL.get_or_init(|| FILES.iter().map(|(t, s)| parse(t, s)).collect())
}

pub fn get(topic: &str) -> Option<&'static Guide> {
    let t = topic.trim().to_lowercase();
    all().iter().find(|g| g.topic == t)
}

pub fn index() -> String {
    all().iter().map(|g| format!("- {}: {}", g.topic, g.summary)).collect::<Vec<_>>().join("\n")
}

#[cfg(test)]
mod tests {
    #[test]
    fn every_guide_has_a_summary_and_names_only_real_ops() {
        for g in super::all() {
            assert!(!g.summary.is_empty(), "{} has no summary", g.topic);
            // Every {"op": "name"} in a guide must exist, so guides can't drift from the tool.
            for chunk in g.body.split("\"op\": \"").skip(1) {
                let name = chunk.split('"').next().unwrap();
                assert!(crate::ops::find(name).is_some(), "guide {} mentions unknown op {name}", g.topic);
            }
        }
    }
}
