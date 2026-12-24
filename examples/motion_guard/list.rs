//! Reads `motion_guard/requirements.md`, the one list of what the movement has to do.

use crate::measure::{self, Values};

pub struct Requirement {
    pub id: String,
    pub title: String,
    /// The part of the list it stands in.
    pub group: String,
    pub wanted: String,
    pub look_for: String,
    pub asked: String,
    pub limits: Vec<Limit>,
}

/// `key` must stay between the two values.
pub struct Limit {
    pub key: &'static str,
    pub min: f32,
    pub max: f32,
}

impl Limit {
    pub fn holds(&self, v: f32) -> bool {
        // (Written as shown: to the number's own decimals.)
        let d = 10f32.powi(measure::number(self.key).map_or(2, |n| n.decimals) as i32);
        let v = (v * d).round() / d;
        v >= self.min - 1e-4 && v <= self.max + 1e-4
    }

    pub fn broken_in(&self, values: &Values) -> bool {
        values.iter().find(|v| v.0 == self.key).is_none_or(|v| !self.holds(v.1))
    }

    pub fn text(&self) -> String {
        let unit = measure::number(self.key).map_or("", |n| n.unit);
        let unit = if unit.is_empty() || unit == "°" { unit.to_string() } else { format!(" {unit}") };
        match (self.min.is_finite(), self.max.is_finite()) {
            (true, true) if self.min == self.max => format!("{}{unit}", self.min),
            (true, true) => format!("{} to {}{unit}", self.min, self.max),
            (true, false) => format!("at least {}{unit}", self.min),
            _ => format!("at most {}{unit}", self.max),
        }
    }
}

/// `trunk_lean 8..16`, `fell = 0`, `foot_slide <= 10` or `flip >= 250`.
fn limit(text: &str) -> Result<Limit, String> {
    let bad = || format!("can't read the limit `{text}`");
    let mut parts = text.split_whitespace();
    let key = parts.next().ok_or_else(bad)?;
    let key = measure::number(key).ok_or(format!("`{key}` is not a number the guard measures"))?.key;
    let rest: Vec<&str> = parts.collect();
    let num = |s: &str| s.parse::<f32>().map_err(|_| bad());
    let (min, max) = match rest[..] {
        ["=", v] => (num(v)?, num(v)?),
        [">=", v] => (num(v)?, f32::INFINITY),
        ["<=", v] => (f32::NEG_INFINITY, num(v)?),
        [range] => {
            let (a, b) = range.split_once("..").ok_or_else(bad)?;
            (num(a)?, num(b)?)
        }
        _ => return Err(bad()),
    };
    Ok(Limit { key, min, max })
}

pub fn parse(text: &str) -> Result<Vec<Requirement>, String> {
    let mut out: Vec<Requirement> = Vec::new();
    let mut group = String::new();
    for (n, line) in text.lines().enumerate() {
        let at = |e: String| format!("motion_guard/requirements.md, line {}: {e}", n + 1);
        if let Some(rest) = line.strip_prefix("### ") {
            let (id, title) = rest.split_once(": ").ok_or_else(|| at("expected `### id: title`".into()))?;
            out.push(Requirement {
                id: id.trim().into(),
                title: title.trim().into(),
                group: group.clone(),
                wanted: String::new(),
                look_for: String::new(),
                asked: String::new(),
                limits: Vec::new(),
            });
        } else if let Some(rest) = line.strip_prefix("## ") {
            group = rest.trim().into();
        } else if let (Some(r), Some(rest)) = (out.last_mut(), line.strip_prefix("- **")) {
            let (name, value) = rest.split_once(":** ").ok_or_else(|| at("expected `- **Name:** text`".into()))?;
            match name {
                "Wanted" => r.wanted = value.into(),
                "Look for" => r.look_for = value.into(),
                "Asked" => r.asked = value.into(),
                "Limits" => {
                    for l in value.split(',').map(|l| l.trim().trim_matches('`')).filter(|l| !l.is_empty()) {
                        r.limits.push(limit(l).map_err(at)?);
                    }
                }
                _ => return Err(at(format!("unknown line `{name}`"))),
            }
        }
    }
    Ok(out)
}
