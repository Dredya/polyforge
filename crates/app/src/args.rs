//! Op arguments: one spec string per op declares every parameter's type, default and doc, so
//! the help text, the defaults and the validation can't drift apart.
//!
//! Spec lines look like `distance: num = 1 -- how far along the normal`. Types: num, int,
//! bool, str, vec3, color, sel, json, list, enum(a|b|c). A default is JSON, or a bare word
//! taken as a string; no default means optional (or required where the op says so).

use polyforge_mesh::V3;
use serde_json::{Map, Value, json};

pub type Res<T = Value> = Result<T, String>;

pub struct Param {
    pub name: &'static str,
    pub ty: &'static str,
    pub default: Option<&'static str>,
    pub doc: &'static str,
}

pub fn parse_spec(spec: &'static str) -> Vec<Param> {
    spec.lines()
        .map(str::trim)
        .filter(|l| !l.is_empty())
        .map(|l| {
            let (head, doc) = l.split_once(" -- ").unwrap_or((l, ""));
            let (name, rest) = head.split_once(':').unwrap_or((head, "json"));
            let (ty, default) = match rest.split_once('=') {
                Some((t, d)) => (t.trim(), Some(d.trim())),
                None => (rest.trim(), None),
            };
            Param { name: name.trim(), ty, default, doc: doc.trim() }
        })
        .collect()
}

pub struct Args<'a> {
    op: &'a str,
    map: &'a Map<String, Value>,
    spec: Vec<Param>,
}

impl<'a> Args<'a> {
    /// The raw parameters, for handing on to another parser.
    pub fn map(&self) -> &'a Map<String, Value> {
        self.map
    }

    /// Checks that every given key is a known parameter (typos are the commonest agent error).
    pub fn new(op: &'a str, map: &'a Map<String, Value>, spec: &'static str) -> Res<Args<'a>> {
        let spec = parse_spec(spec);
        let open = spec.iter().any(|p| p.name == "*");
        for k in map.keys().filter(|k| *k != "op" && !open) {
            if !spec.iter().any(|p| p.name == k) {
                let names: Vec<&str> = spec.iter().map(|p| p.name).filter(|n| *n != "*").collect();
                // typo, or a shortened name ("color" for "base_color")
                let hint = names.iter().min_by_key(|n| edit_distance(n, k)).filter(|n| edit_distance(n, k) <= 2).or_else(|| {
                    names.iter().find(|n| k.len() >= 3 && (n.ends_with(&format!("_{k}")) || n.starts_with(&format!("{k}_"))))
                });
                return Err(match hint {
                    Some(h) => format!("{op}: unknown parameter '{k}', did you mean '{h}'? Parameters: {}", names.join(", ")),
                    None if names.is_empty() => format!("{op}: takes no parameters, got '{k}'"),
                    None => format!("{op}: unknown parameter '{k}'. Parameters: {}", names.join(", ")),
                });
            }
        }
        Ok(Args { op, map, spec })
    }

    /// Everything that was passed, for ops that forward extra keys (`*` in the spec).
    pub fn raw(&self) -> &'a Map<String, Value> {
        self.map
    }

    pub fn has(&self, name: &str) -> bool {
        self.map.get(name).is_some_and(|v| !v.is_null())
    }

    /// The given value, else the spec default.
    pub fn value(&self, name: &str) -> Option<Value> {
        if let Some(v) = self.map.get(name).filter(|v| !v.is_null()) {
            return Some(v.clone());
        }
        let d = self.spec.iter().find(|p| p.name == name)?.default?;
        Some(serde_json::from_str(d).unwrap_or_else(|_| Value::String(d.to_string())))
    }

    fn need(&self, name: &str) -> Res<Value> {
        self.value(name).ok_or_else(|| format!("{}: missing required parameter '{name}'", self.op))
    }

    fn bad(&self, name: &str, want: &str, got: &Value) -> String {
        format!("{}: '{name}' must be {want}, got {got}", self.op)
    }

    pub fn f64(&self, name: &str) -> Res<f64> {
        let v = self.need(name)?;
        v.as_f64().filter(|x| x.is_finite()).ok_or_else(|| self.bad(name, "a number", &v))
    }

    pub fn opt_f64(&self, name: &str) -> Res<Option<f64>> {
        if self.value(name).is_some() { self.f64(name).map(Some) } else { Ok(None) }
    }

    pub fn int(&self, name: &str) -> Res<i64> {
        let v = self.need(name)?;
        v.as_i64().or_else(|| v.as_f64().filter(|x| x.fract() == 0.0).map(|x| x as i64)).ok_or_else(|| self.bad(name, "an integer", &v))
    }

    /// A non-negative integer no larger than `max` (guards against runaway sizes).
    pub fn count(&self, name: &str, max: usize) -> Res<usize> {
        let n = self.int(name)?;
        if n < 0 || n as usize > max {
            return Err(format!("{}: '{name}' must be between 0 and {max}, got {n}", self.op));
        }
        Ok(n as usize)
    }

    pub fn bool(&self, name: &str) -> Res<bool> {
        let v = self.need(name)?;
        v.as_bool().ok_or_else(|| self.bad(name, "true or false", &v))
    }

    pub fn str(&self, name: &str) -> Res<String> {
        let v = self.need(name)?;
        v.as_str().map(String::from).ok_or_else(|| self.bad(name, "a string", &v))
    }

    pub fn opt_str(&self, name: &str) -> Res<Option<String>> {
        if self.value(name).is_some() { self.str(name).map(Some) } else { Ok(None) }
    }

    /// One of the values listed in the spec type `enum(a|b|c)`, case-insensitive.
    pub fn choice(&self, name: &str) -> Res<String> {
        let s = self.str(name)?.to_lowercase();
        let p = self.spec.iter().find(|p| p.name == name).expect("choice param in spec");
        let opts: Vec<&str> = p.ty.trim_start_matches("enum(").trim_end_matches(')').split('|').collect();
        if opts.contains(&s.as_str()) { Ok(s) } else { Err(format!("{}: '{name}' must be one of {}, got '{s}'", self.op, opts.join(", "))) }
    }

    /// `[x, y, z]`, or one number for all three.
    pub fn vec3(&self, name: &str) -> Res<V3> {
        let v = self.need(name)?;
        to_vec3(&v).ok_or_else(|| self.bad(name, "[x, y, z] (or one number)", &v))
    }

    pub fn opt_vec3(&self, name: &str) -> Res<Option<V3>> {
        if self.value(name).is_some() { self.vec3(name).map(Some) } else { Ok(None) }
    }

    /// Linear RGBA from `[r, g, b]`, `[r, g, b, a]` (0..1, linear) or `"#rrggbb"` (sRGB hex).
    pub fn color(&self, name: &str) -> Res<[f64; 4]> {
        let v = self.need(name)?;
        parse_color(&v).ok_or_else(|| self.bad(name, "[r, g, b] or [r, g, b, a] in 0..1, or \"#rrggbb\"", &v))
    }

    /// A list of strings (one string is a list of one).
    pub fn names(&self, name: &str) -> Res<Vec<String>> {
        match self.need(name)? {
            Value::String(s) => Ok(vec![s]),
            Value::Array(a) if a.iter().all(Value::is_string) => Ok(a.iter().map(|s| s.as_str().unwrap().to_string()).collect()),
            v => Err(self.bad(name, "a name or a list of names", &v)),
        }
    }
}

pub fn to_vec3(v: &Value) -> Option<V3> {
    if let Some(x) = v.as_f64() {
        return Some(V3::splat(x));
    }
    let a = v.as_array()?;
    if a.len() != 3 {
        return None;
    }
    let p = V3::new(a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?);
    p.is_finite().then_some(p)
}

pub fn vec3_json(p: V3) -> Value {
    json!([round(p.x), round(p.y), round(p.z)])
}

/// Rounds for display: 4 decimals is a tenth of a millimetre, and keeps replies short.
pub fn round(x: f64) -> f64 {
    let r = (x * 1e4).round() / 1e4;
    if r == 0.0 { 0.0 } else { r }
}

pub fn parse_color(v: &Value) -> Option<[f64; 4]> {
    if let Some(s) = v.as_str() {
        let h = s.strip_prefix('#')?;
        if h.len() != 6 && h.len() != 8 {
            return None;
        }
        let byte = |i: usize| u8::from_str_radix(&h[i..i + 2], 16).ok().map(|b| b as f64 / 255.0);
        let srgb_to_linear = |c: f64| if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) };
        let a = if h.len() == 8 { byte(6)? } else { 1.0 };
        return Some([srgb_to_linear(byte(0)?), srgb_to_linear(byte(2)?), srgb_to_linear(byte(4)?), a]);
    }
    let a = v.as_array()?;
    let c: Vec<f64> = a.iter().map(Value::as_f64).collect::<Option<_>>()?;
    match c[..] {
        [r, g, b] => Some([r, g, b, 1.0]),
        [r, g, b, a] => Some([r, g, b, a]),
        _ => None,
    }
}

fn edit_distance(a: &str, b: &str) -> usize {
    let b: Vec<char> = b.chars().collect();
    let mut row: Vec<usize> = (0..=b.len()).collect();
    for (i, ca) in a.chars().enumerate() {
        let mut prev = row[0];
        row[0] = i + 1;
        for j in 0..b.len() {
            let cur = row[j + 1];
            row[j + 1] = (prev + usize::from(ca != b[j])).min(row[j] + 1).min(cur + 1);
            prev = cur;
        }
    }
    row[b.len()]
}

#[cfg(test)]
mod tests {
    use super::*;

    const SPEC: &str = "
        distance: num = 1 -- how far
        mode: enum(region|individual) = region -- how
        vector: vec3 -- instead of distance";

    #[test]
    fn defaults_types_and_typos() {
        let m: Map<String, Value> = serde_json::from_str(r#"{"op":"extrude","vector":2}"#).unwrap();
        let a = Args::new("extrude", &m, SPEC).unwrap();
        assert_eq!(a.f64("distance").unwrap(), 1.0);
        assert_eq!(a.choice("mode").unwrap(), "region");
        assert_eq!(a.vec3("vector").unwrap(), V3::splat(2.0));
        let bad: Map<String, Value> = serde_json::from_str(r#"{"distnce":1}"#).unwrap();
        let err = Args::new("extrude", &bad, SPEC).err().unwrap();
        assert!(err.contains("did you mean 'distance'"), "{err}");
        let short: Map<String, Value> = serde_json::from_str(r#"{"color":"red"}"#).unwrap();
        let err = Args::new("material", &short, "base_color: str\nmetallic: num = 0").err().unwrap();
        assert!(err.contains("did you mean 'base_color'"), "{err}");
    }

    #[test]
    fn hex_colors_are_linearised() {
        let c = parse_color(&json!("#ffffff")).unwrap();
        assert_eq!(c, [1.0, 1.0, 1.0, 1.0]);
        let g = parse_color(&json!("#808080")).unwrap();
        assert!((g[0] - 0.2158).abs() < 1e-3);
    }
}
