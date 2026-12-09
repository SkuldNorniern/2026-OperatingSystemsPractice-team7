//! Parameters by name. The ROS nodes read their node parameters through [`ParamGet`]; the sim and the offline
//! tools read the same keys from one node's section of team7.yaml ([`YamlSection`]). Each crate builds its
//! params from a `ParamGet` once (`SlamParams::from_params`, ...), so the robot and the sim cannot drift apart.

use std::collections::BTreeMap;

pub trait ParamGet {
    /// a number (integer or float), None when not set
    fn get_f64(&self, name: &str) -> Option<f64>;
    /// an integer, None when not set or not an integer
    fn get_i64(&self, name: &str) -> Option<i64>;
    fn get_bool(&self, name: &str) -> Option<bool>;

    fn f64(&self, name: &str, default: f64) -> f64 {
        self.get_f64(name).unwrap_or(default)
    }
    fn i64(&self, name: &str, default: i64) -> i64 {
        self.get_i64(name).unwrap_or(default)
    }
    fn bool(&self, name: &str, default: bool) -> bool {
        self.get_bool(name).unwrap_or(default)
    }
}

/// `key: value` lines of one top-level section (`node:` then `ros__parameters:`) of a ROS params yaml;
/// comments dropped, quotes kept as written
pub fn yaml_section(yaml: &str, node: &str) -> BTreeMap<String, String> {
    let mut out = BTreeMap::new();
    let mut inside = false;
    for l in yaml.lines() {
        if !l.starts_with(' ') && !l.trim().is_empty() && !l.starts_with('#') {
            inside = l.trim_end().strip_suffix(':') == Some(node);
            continue;
        }
        let t = l.split('#').next().unwrap_or("").trim();
        if inside && let Some((k, v)) = t.split_once(':') && !v.trim().is_empty() {
            out.insert(k.trim().to_owned(), v.trim().to_owned());
        }
    }
    out
}

/// one node's parameters from a ROS params yaml, typed as the node reads them (an integer key given as 1.0 is
/// not an integer, as in ROS)
#[derive(Debug, Clone, Default)]
pub struct YamlSection(pub BTreeMap<String, String>);

impl YamlSection {
    pub fn new(yaml: &str, node: &str) -> Self {
        Self(yaml_section(yaml, node))
    }

    /// a value overridden (or added), e.g. a sim `--set`
    pub fn set(&mut self, name: &str, value: impl ToString) {
        self.0.insert(name.to_owned(), value.to_string());
    }

    pub fn get_str(&self, name: &str) -> Option<&str> {
        self.0.get(name).map(|v| v.trim_matches('"'))
    }
}

impl ParamGet for YamlSection {
    fn get_f64(&self, name: &str) -> Option<f64> {
        self.0.get(name)?.parse().ok()
    }
    fn get_i64(&self, name: &str) -> Option<i64> {
        self.0.get(name)?.parse().ok()
    }
    fn get_bool(&self, name: &str) -> Option<bool> {
        match self.0.get(name)?.as_str() {
            "true" | "True" => Some(true),
            "false" | "False" => Some(false),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_section_reads_typed_values_and_stops_at_the_next_node() {
        let y = "a:\n  ros__parameters:\n    x: 0.5   # note\n    n: 15\n    f: 1.0\n    on: true\n    s: \"/t\"\nb:\n  ros__parameters:\n    x: 9.0\n";
        let a = YamlSection::new(y, "a");
        assert_eq!(a.f64("x", 0.0), 0.5);
        assert_eq!(a.i64("n", 0), 15);
        assert_eq!(a.f64("n", 0.0), 15.0);
        assert_eq!(a.i64("f", 7), 7, "a float is not an integer parameter");
        assert!(a.bool("on", false));
        assert_eq!(a.get_str("s"), Some("/t"));
        assert_eq!(a.f64("missing", 2.5), 2.5);
        assert_eq!(YamlSection::new(y, "b").f64("x", 0.0), 9.0);
    }
}
