//! Values as miercuri's importer held them: JavaScript values, so that object keys, `undefined` and number formatting
//! come out of [`Value::to_json`] exactly as `JSON.stringify` wrote megatron's manifest.

/// A JavaScript value.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum Value {
    /// `undefined`: left out of an object, `null` in a list.
    #[default]
    Undefined,
    /// `null`.
    Null,
    /// A boolean.
    Bool(bool),
    /// A number. Never NaN or infinite here, since only finite numbers are converted from text.
    Number(f64),
    /// A string.
    String(String),
    /// An array.
    List(Vec<Value>),
    /// An object.
    Object(Object),
}

impl Value {
    /// A string value, or `undefined` for `None`.
    pub fn opt_string(s: Option<&str>) -> Value {
        s.map_or(Value::Undefined, |s| Value::String(s.to_owned()))
    }

    /// A string value, or `null` for `None` (JavaScript's `?? null`).
    pub fn string_or_null(s: Option<&str>) -> Value {
        s.map_or(Value::Null, |s| Value::String(s.to_owned()))
    }

    /// A JSON value as a JavaScript value (`JSON.parse`).
    pub fn from_json(v: &serde_json::Value) -> Value {
        use serde_json::Value as J;
        match v {
            J::Null => Value::Null,
            J::Bool(b) => Value::Bool(*b),
            J::Number(n) => Value::Number(n.as_f64().unwrap_or(f64::NAN)),
            J::String(s) => Value::String(s.clone()),
            J::Array(items) => Value::List(items.iter().map(Value::from_json).collect()),
            J::Object(map) => {
                let mut o = Object::new();
                for (k, v) in map {
                    o.set(k.clone(), Value::from_json(v));
                }
                Value::Object(o)
            }
        }
    }

    /// The string, if this is one.
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::String(s) => Some(s),
            _ => None,
        }
    }

    /// The number, if this is one.
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Value::Number(n) => Some(*n),
            _ => None,
        }
    }

    /// The object, if this is one.
    pub fn as_object(&self) -> Option<&Object> {
        match self {
            Value::Object(o) => Some(o),
            _ => None,
        }
    }

    /// An `{ expression }` object's expression text.
    pub fn expression(&self) -> Option<&str> {
        self.as_object()?.get("expression")?.as_str()
    }

    /// Whether JavaScript treats it as true.
    pub fn truthy(&self) -> bool {
        match self {
            Value::Undefined | Value::Null => false,
            Value::Bool(b) => *b,
            Value::Number(n) => *n != 0.0 && !n.is_nan(),
            Value::String(s) => !s.is_empty(),
            Value::List(_) | Value::Object(_) => true,
        }
    }

    /// As `JSON.stringify` would write it, `undefined` as `null`. Integers within ±2^53 are written as integers.
    pub fn to_json(&self) -> serde_json::Value {
        use serde_json::Value as J;
        match self {
            Value::Undefined | Value::Null => J::Null,
            Value::Bool(b) => J::Bool(*b),
            Value::Number(n) => number(*n),
            Value::String(s) => J::String(s.clone()),
            Value::List(items) => J::Array(items.iter().map(Value::to_json).collect()),
            Value::Object(o) => o.to_json(),
        }
    }
}

fn number(n: f64) -> serde_json::Value {
    const SAFE: f64 = 9_007_199_254_740_992.0;
    if n.fract() == 0.0 && n.abs() < SAFE {
        serde_json::Value::from(n as i64)
    } else {
        serde_json::Number::from_f64(n).map_or(serde_json::Value::Null, serde_json::Value::Number)
    }
}

/// A JavaScript object: keys in insertion order, a key set again keeps its first place, and keys that are array
/// indices (`"0"`, `"12"`) come first, in numeric order, as JavaScript enumerates them.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Object(Vec<(String, Value)>);

impl Object {
    /// An empty object.
    pub fn new() -> Object {
        Object(Vec::new())
    }

    /// `object[key] = value`.
    pub fn set(&mut self, key: impl Into<String>, value: Value) {
        let key = key.into();
        match self.0.iter_mut().find(|(k, _)| *k == key) {
            Some(slot) => slot.1 = value,
            None => self.0.push((key, value)),
        }
    }

    /// The value at `key`.
    pub fn get(&self, key: &str) -> Option<&Value> {
        self.0.iter().find(|(k, _)| k == key).map(|(_, v)| v)
    }

    /// The value at `key`, or `undefined`.
    pub fn get_or_undefined(&self, key: &str) -> Value {
        self.get(key).cloned().unwrap_or_default()
    }

    /// `{ ...self, ...other }`: `other`'s entries set over a copy of `self`.
    pub fn spread(&self, other: &Object) -> Object {
        let mut o = self.clone();
        for (k, v) in other.entries() {
            o.set(k, v.clone());
        }
        o
    }

    /// The entries in JavaScript's enumeration order, `undefined` values included.
    pub fn entries(&self) -> Vec<(&str, &Value)> {
        let mut indexed: Vec<(u32, &str, &Value)> =
            self.0.iter().filter_map(|(k, v)| array_index(k).map(|i| (i, k.as_str(), v))).collect();
        indexed.sort_by_key(|(i, _, _)| *i);
        indexed
            .into_iter()
            .map(|(_, k, v)| (k, v))
            .chain(self.0.iter().filter(|(k, _)| array_index(k).is_none()).map(|(k, v)| (k.as_str(), v)))
            .collect()
    }

    /// As `JSON.stringify` would write it: keys in enumeration order, `undefined` values left out.
    pub fn to_json(&self) -> serde_json::Value {
        serde_json::Value::Object(
            self.entries()
                .into_iter()
                .filter(|(_, v)| **v != Value::Undefined)
                .map(|(k, v)| (k.to_owned(), v.to_json()))
                .collect(),
        )
    }
}

/// The index, if `key` is an array index: a canonical decimal integer below 2^32 − 1.
fn array_index(key: &str) -> Option<u32> {
    let canonical = key == "0" || (!key.starts_with('0') && !key.is_empty());
    if !canonical || !key.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    key.parse::<u32>().ok().filter(|&i| i != u32::MAX)
}
