//! VC expressions: a port of megatron's `vc-expression.js` (see `PROVENANCE.md`), a deliberately small interpreter.
//! Unknown syntax, functions and operators fail closed, and nothing is ever executed.
//!
//! Values are JavaScript values ([`JsValue`]), and the operators follow JavaScript where the station's data reaches
//! them: `+` joins strings, arithmetic on a matrix gives NaN, `==` is `===`, `&&`/`||` give an operand. Errors carry
//! megatron's messages, since its oracle records them.

use crate::js::js_number;
use crate::rsc::js_space;
use crate::three::{Matrix4, Vector3, deg_to_rad, js_max, js_min, rad_to_deg};
use crate::value::{Object, Value};

/// The deepest chain of variables evaluated through each other (megatron's limit).
const MAX_DEPTH: usize = 20;
/// The deepest nesting of parentheses, calls and operators parsed; JavaScript would overflow its stack far later.
const MAX_PARSE_DEPTH: usize = 200;

/// A JavaScript value as the evaluator sees it.
#[derive(Debug, Clone, PartialEq)]
pub enum JsValue {
    /// `undefined`.
    Undefined,
    /// `null`.
    Null,
    /// A boolean.
    Bool(bool),
    /// A number.
    Number(f64),
    /// A string.
    String(String),
    /// A three.js `Matrix4`.
    Matrix(Matrix4),
    /// A three.js `Vector3`.
    Vector(Vector3),
    /// Data that isn't an expression (a list or an object), passed through as it is.
    Data(Value),
}

/// Why an expression failed, with megatron's message.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[error("{0}")]
pub struct ExprError(pub String);

fn fail<T>(message: impl Into<String>) -> Result<T, ExprError> {
    Err(ExprError(message.into()))
}

impl JsValue {
    /// A layout value as the evaluator receives it (not evaluated).
    pub fn from_value(v: &Value) -> JsValue {
        match v {
            Value::Undefined => JsValue::Undefined,
            Value::Null => JsValue::Null,
            Value::Bool(b) => JsValue::Bool(*b),
            Value::Number(n) => JsValue::Number(*n),
            Value::String(s) => JsValue::String(s.clone()),
            other => JsValue::Data(other.clone()),
        }
    }

    /// JavaScript truthiness.
    pub fn truthy(&self) -> bool {
        match self {
            JsValue::Undefined | JsValue::Null => false,
            JsValue::Bool(b) => *b,
            JsValue::Number(n) => *n != 0.0 && !n.is_nan(),
            JsValue::String(s) => !s.is_empty(),
            JsValue::Matrix(_) | JsValue::Vector(_) | JsValue::Data(_) => true,
        }
    }

    /// `ToPrimitive`: objects become their string forms (three.js objects have no `valueOf`).
    fn primitive(&self) -> JsValue {
        match self {
            JsValue::Matrix(_) | JsValue::Vector(_) => JsValue::String("[object Object]".to_owned()),
            JsValue::Data(Value::List(items)) => JsValue::String(join(items)),
            JsValue::Data(_) => JsValue::String("[object Object]".to_owned()),
            other => other.clone(),
        }
    }

    /// `ToNumber`.
    pub fn to_number(&self) -> f64 {
        match self.primitive() {
            JsValue::Undefined => f64::NAN,
            JsValue::Null => 0.0,
            JsValue::Bool(b) => f64::from(u8::from(b)),
            JsValue::Number(n) => n,
            JsValue::String(s) => js_number(&s),
            _ => f64::NAN,
        }
    }

    /// As text for a message or a colour name: `ToString`.
    pub fn to_number_or_text(&self) -> String {
        self.to_js_string()
    }

    /// `ToString`, for primitives.
    fn to_js_string(&self) -> String {
        match self.primitive() {
            JsValue::Undefined => "undefined".to_owned(),
            JsValue::Null => "null".to_owned(),
            JsValue::Bool(b) => b.to_string(),
            JsValue::Number(n) => number_to_string(n),
            JsValue::String(s) => s,
            _ => "[object Object]".to_owned(),
        }
    }
}

/// `Array.prototype.join(",")` over layout values: `null` and `undefined` as empty strings.
fn join(items: &[Value]) -> String {
    items
        .iter()
        .map(|v| match v {
            Value::Undefined | Value::Null => String::new(),
            other => JsValue::from_value(other).to_js_string(),
        })
        .collect::<Vec<_>>()
        .join(",")
}

/// `Number.prototype.toString()` for the numbers that occur: integers and Rust's shortest round-trip form, which is
/// JavaScript's for values between 1e-6 and 1e21.
fn number_to_string(n: f64) -> String {
    if n.is_nan() {
        "NaN".to_owned()
    } else if n.is_infinite() {
        if n > 0.0 { "Infinity" } else { "-Infinity" }.to_owned()
    } else if n == 0.0 {
        "0".to_owned()
    } else {
        format!("{n}")
    }
}

// --- tokens and syntax ---

#[derive(Debug, Clone)]
enum Node {
    Literal(JsValue),
    Variable(String),
    Call(String, Vec<Node>),
    Condition(Box<Node>, Box<Node>, Box<Node>),
    Unary(char, Box<Node>),
    Binary(&'static str, Box<Node>, Box<Node>),
}

const OPERATORS: [(&str, u8); 14] = [
    ("||", 1),
    ("&&", 2),
    ("==", 3),
    ("!=", 3),
    (">", 4),
    ("<", 4),
    (">=", 4),
    ("<=", 4),
    ("+", 5),
    ("-", 5),
    ("*", 6),
    ("/", 6),
    ("%", 6),
    (".", 7),
];

fn precedence(token: Option<&str>) -> Option<(&'static str, u8)> {
    let token = token?;
    OPERATORS.iter().find(|(op, _)| *op == token).copied()
}

fn is_word_start(c: char) -> bool {
    c.is_ascii_alphabetic() || c == '_'
}

fn is_word(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_'
}

/// The length in bytes of the token at the start of `s`, following megatron's regular expression and its order of
/// alternatives.
fn token_len(s: &str) -> Option<usize> {
    let b = s.as_bytes();
    let digits = |from: usize| b.get(from..).map_or(0, |r| r.iter().take_while(|c| c.is_ascii_digit()).count());
    let exponent = |at: usize| {
        if matches!(b.get(at), Some(b'e' | b'E')) {
            let sign = usize::from(matches!(b.get(at + 1), Some(b'+' | b'-')));
            let n = digits(at + 1 + sign);
            if n > 0 {
                return 1 + sign + n;
            }
        }
        0
    };
    // \d*\.\d+(?:[eE][+-]?\d+)?
    let int = digits(0);
    if b.get(int) == Some(&b'.') {
        let frac = digits(int + 1);
        if frac > 0 {
            let end = int + 1 + frac;
            return Some(end + exponent(end));
        }
    }
    // \d+(?:[eE][+-]?\d+)?
    if int > 0 {
        return Some(int + exponent(int));
    }
    // [A-Za-z_]\w*(?:::[A-Za-z_]\w*)*
    let word = |from: usize| {
        let rest = s.get(from..).unwrap_or("");
        let mut chars = rest.chars();
        match chars.next() {
            Some(c) if is_word_start(c) => 1 + chars.take_while(|c| is_word(*c)).count(),
            _ => 0,
        }
    };
    let first = word(0);
    if first > 0 {
        let mut end = first;
        while s.get(end..end + 2) == Some("::") && word(end + 2) > 0 {
            end += 2 + word(end + 2);
        }
        return Some(end);
    }
    // "(?:\\.|[^"\\])*"
    if s.starts_with('"') {
        let mut chars = s.char_indices().skip(1);
        while let Some((i, c)) = chars.next() {
            match c {
                '"' => return Some(i + 1),
                '\\' => match chars.next() {
                    Some((_, '\n' | '\r' | '\u{2028}' | '\u{2029}')) | None => return None,
                    Some(_) => {}
                },
                _ => {}
            }
        }
        return None;
    }
    for op in ["==", "!=", ">=", "<=", "&&", "||"] {
        if s.starts_with(op) {
            return Some(2);
        }
    }
    s.chars().next().filter(|c| "()+-*/%,.<>!?:".contains(*c)).map(char::len_utf8)
}

/// `JSON.parse` of a string token.
fn json_string(token: &str) -> Result<String, ExprError> {
    serde_json::from_str::<String>(token).or_else(|_| fail(format!("Invalid string literal {token}")))
}

struct Parser<'a> {
    text: &'a str,
    tokens: Vec<&'a str>,
    pos: usize,
    depth: usize,
}

impl<'a> Parser<'a> {
    fn new(text: &'a str) -> Result<Parser<'a>, ExprError> {
        let mut tokens = Vec::new();
        let mut i = 0;
        while let Some(rest) = text.get(i..).filter(|r| !r.is_empty()) {
            let Some(c) = rest.chars().next() else { break };
            if js_space(c) {
                i += c.len_utf8();
                continue;
            }
            let Some(len) = token_len(rest) else {
                let at: String = rest.chars().take(24).collect();
                return fail(format!("Unsupported expression at {at}"));
            };
            tokens.push(rest.get(..len).unwrap_or(""));
            i += len;
        }
        Ok(Parser { text, tokens, pos: 0, depth: 0 })
    }

    fn peek(&self) -> Option<&'a str> {
        self.tokens.get(self.pos).copied()
    }

    fn take(&mut self, token: &str) -> Result<(), ExprError> {
        if self.peek() != Some(token) {
            return fail(format!("Expected {token} in {}", self.text));
        }
        self.pos += 1;
        Ok(())
    }

    fn enter(&mut self) -> Result<(), ExprError> {
        self.depth += 1;
        if self.depth > MAX_PARSE_DEPTH {
            return fail(format!("Expression nests more than {MAX_PARSE_DEPTH} deep: {}", self.text));
        }
        Ok(())
    }

    fn primary(&mut self) -> Result<Node, ExprError> {
        self.enter()?;
        let token = self.peek();
        self.pos += 1;
        let node = match token {
            Some(t @ ("+" | "-" | "!")) => {
                let op = t.chars().next().unwrap_or('+');
                Node::Unary(op, Box::new(self.primary()?))
            }
            Some("(") => {
                let n = self.expression(0)?;
                self.take(")")?;
                n
            }
            Some(t) if t.starts_with('"') => Node::Literal(JsValue::String(json_string(t)?)),
            Some(t) if js_number(t).is_finite() => Node::Literal(JsValue::Number(js_number(t))),
            Some(t) if is_name(t) => {
                if self.peek() == Some("(") {
                    self.pos += 1;
                    let mut args = Vec::new();
                    if self.peek() != Some(")") {
                        args.push(self.expression(0)?);
                        while self.peek() == Some(",") {
                            self.pos += 1;
                            args.push(self.expression(0)?);
                        }
                    }
                    self.take(")")?;
                    Node::Call(t.to_owned(), args)
                } else {
                    Node::Variable(t.to_owned())
                }
            }
            _ => return fail(format!("Invalid expression: {}", self.text)),
        };
        self.depth -= 1;
        Ok(node)
    }

    fn expression(&mut self, min: u8) -> Result<Node, ExprError> {
        self.enter()?;
        let mut left = self.primary()?;
        while let Some((op, p)) = precedence(self.peek()).filter(|(_, p)| *p >= min) {
            self.pos += 1;
            let right = self.expression(p + 1)?;
            left = Node::Binary(op, Box::new(left), Box::new(right));
        }
        if min == 0 && self.peek() == Some("?") {
            self.pos += 1;
            let yes = self.expression(0)?;
            self.take(":")?;
            let no = self.expression(0)?;
            left = Node::Condition(Box::new(left), Box::new(yes), Box::new(no));
        }
        self.depth -= 1;
        Ok(left)
    }
}

fn is_name(t: &str) -> bool {
    t.split("::").all(|part| {
        let mut chars = part.chars();
        chars.next().is_some_and(is_word_start) && chars.all(is_word)
    })
}

fn parse(text: &str) -> Result<Node, ExprError> {
    let mut parser = Parser::new(text)?;
    let ast = parser.expression(0)?;
    if parser.pos != parser.tokens.len() {
        return fail(format!("Trailing expression tokens: {text}"));
    }
    Ok(ast)
}

// --- evaluation ---

/// Evaluates `input` with the variables `vars` (`evaluate(input, vars)`): an `{ expression }` object is parsed and
/// run (an empty or missing expression is the identity matrix); anything else comes back as it is.
pub fn evaluate(input: &Value, vars: &Object) -> Result<JsValue, ExprError> {
    evaluate_at(input, vars, 0)
}

fn evaluate_at(input: &Value, vars: &Object, depth: usize) -> Result<JsValue, ExprError> {
    if depth > MAX_DEPTH {
        return fail("Circular or overdeep expression");
    }
    let Some(object) = input.as_object().filter(|o| o.get("expression").is_some()) else {
        return Ok(JsValue::from_value(input));
    };
    let text = match object.get("expression") {
        Some(Value::String(s)) if !s.trim_matches(js_space).is_empty() => s,
        _ => return Ok(JsValue::Matrix(Matrix4::IDENTITY)),
    };
    let text = text.replace("{mm}", "").replace("{deg}", "");
    let text = text.trim_matches(js_space);
    let ast = parse(text)?;
    let result = Run { vars, depth }.run(&ast)?;
    if matches!(result, JsValue::Number(n) if !n.is_finite()) {
        return fail("Non-finite expression result");
    }
    Ok(result)
}

struct Run<'a> {
    vars: &'a Object,
    depth: usize,
}

impl Run<'_> {
    fn run(&self, n: &Node) -> Result<JsValue, ExprError> {
        Ok(match n {
            Node::Literal(v) => v.clone(),
            Node::Variable(name) => {
                let Some(value) = self.vars.get(name) else { return fail(format!("Missing property {name}")) };
                evaluate_at(value, self.vars, self.depth + 1)?
            }
            Node::Call(name, args) => {
                if !FUNCTIONS.contains(&name.as_str()) {
                    return fail(format!("Unsupported function {name}"));
                }
                let args = args.iter().map(|a| self.run(a)).collect::<Result<Vec<_>, _>>()?;
                call(name, &args)?
            }
            Node::Condition(c, yes, no) => {
                if self.run(c)?.truthy() {
                    self.run(yes)?
                } else {
                    self.run(no)?
                }
            }
            Node::Unary(op, arg) => {
                let v = self.run(arg)?;
                match op {
                    '!' => JsValue::Bool(!v.truthy()),
                    '-' => JsValue::Number(-v.to_number()),
                    _ => JsValue::Number(v.to_number()),
                }
            }
            Node::Binary(op, left, right) => {
                let a = self.run(left)?;
                match *op {
                    "&&" => return if a.truthy() { self.run(right) } else { Ok(a) },
                    "||" => return if a.truthy() { Ok(a) } else { self.run(right) },
                    _ => {}
                }
                let b = self.run(right)?;
                binary(op, &a, &b)?
            }
        })
    }
}

fn binary(op: &str, a: &JsValue, b: &JsValue) -> Result<JsValue, ExprError> {
    let num = |f: fn(f64, f64) -> f64| JsValue::Number(f(a.to_number(), b.to_number()));
    Ok(match op {
        "." => match (a, b) {
            (JsValue::Matrix(x), JsValue::Matrix(y)) => JsValue::Matrix(x.multiply(y)),
            _ => return fail("Only matrix composition is supported"),
        },
        "+" => {
            let (pa, pb) = (a.primitive(), b.primitive());
            if matches!(pa, JsValue::String(_)) || matches!(pb, JsValue::String(_)) {
                JsValue::String(pa.to_js_string() + &pb.to_js_string())
            } else {
                JsValue::Number(pa.to_number() + pb.to_number())
            }
        }
        "-" => num(|x, y| x - y),
        "*" => num(|x, y| x * y),
        "/" => num(|x, y| x / y),
        "%" => num(|x, y| x % y),
        "==" => JsValue::Bool(strict_equals(a, b)),
        "!=" => JsValue::Bool(!strict_equals(a, b)),
        ">" | "<" | ">=" | "<=" => {
            let (pa, pb) = (a.primitive(), b.primitive());
            let ordering = match (&pa, &pb) {
                (JsValue::String(x), JsValue::String(y)) => Some(x.encode_utf16().cmp(y.encode_utf16())),
                _ => pa.to_number().partial_cmp(&pb.to_number()),
            };
            JsValue::Bool(ordering.is_some_and(|o| match op {
                ">" => o.is_gt(),
                "<" => o.is_lt(),
                ">=" => o.is_ge(),
                _ => o.is_le(),
            }))
        }
        other => return fail(format!("Unsupported operator {other}")),
    })
}

/// `===`. Matrices and vectors are new objects each time, so never identical; pass-through data is compared by
/// content, where JavaScript compares identity (the same variable read twice is identical in both).
fn strict_equals(a: &JsValue, b: &JsValue) -> bool {
    match (a, b) {
        (JsValue::Number(x), JsValue::Number(y)) => x == y,
        (JsValue::Matrix(_), _) | (JsValue::Vector(_), _) => false,
        _ => a == b,
    }
}

const FUNCTIONS: [&str; 14] =
    ["min", "max", "sind", "asind", "Vector", "Tx", "Ty", "Tz", "Rx", "Ry", "Rz", "Sx", "Sy", "Sz"];

fn call(name: &str, args: &[JsValue]) -> Result<JsValue, ExprError> {
    let arg = |i: usize| args.get(i).cloned().unwrap_or(JsValue::Undefined);
    let n = |i: usize| arg(i).to_number();
    Ok(match name {
        "min" => JsValue::Number(args.iter().fold(f64::INFINITY, |m, v| js_min(m, v.to_number()))),
        "max" => JsValue::Number(args.iter().fold(f64::NEG_INFINITY, |m, v| js_max(m, v.to_number()))),
        "sind" => JsValue::Number(deg_to_rad(n(0)).sin()),
        "asind" => JsValue::Number(rad_to_deg(n(0).asin())),
        "Vector" => {
            let c = |i: usize| match arg(i) {
                JsValue::Undefined => 0.0,
                v => v.to_number(),
            };
            JsValue::Vector(Vector3::new(c(0), c(1), c(2)))
        }
        "Tx" => match arg(0) {
            JsValue::Vector(v) => JsValue::Matrix(Matrix4::translation(v.x, v.y, v.z)),
            JsValue::Undefined | JsValue::Null => {
                let which = if arg(0) == JsValue::Null { "null" } else { "undefined" };
                return fail(format!("Cannot read properties of {which} (reading 'isVector3')"));
            }
            v => JsValue::Matrix(Matrix4::translation(v.to_number(), 0.0, 0.0)),
        },
        "Ty" => JsValue::Matrix(Matrix4::translation(0.0, n(0), 0.0)),
        "Tz" => JsValue::Matrix(Matrix4::translation(0.0, 0.0, n(0))),
        "Rx" => JsValue::Matrix(Matrix4::rotation_x(deg_to_rad(n(0)))),
        "Ry" => JsValue::Matrix(Matrix4::rotation_y(deg_to_rad(n(0)))),
        "Rz" => JsValue::Matrix(Matrix4::rotation_z(deg_to_rad(n(0)))),
        "Sx" => JsValue::Matrix(Matrix4::scaling(n(0), 1.0, 1.0)),
        "Sy" => JsValue::Matrix(Matrix4::scaling(1.0, n(0), 1.0)),
        "Sz" => JsValue::Matrix(Matrix4::scaling(1.0, 1.0, n(0))),
        other => return fail(format!("Unsupported function {other}")),
    })
}
