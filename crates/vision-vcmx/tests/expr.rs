//! The expression evaluator: all 943 calls megatron made while building the station (`expressions.json`), unit cases
//! whose expected values Node 22.18.0 printed, and one failing case per rule.

mod common;

use std::fs;

use common::root;
use serde_json::Value as Json;
use vision_vcmx::expr::{JsValue, evaluate};
use vision_vcmx::three::Matrix4;
use vision_vcmx::{Object, Value};

fn expr(text: &str) -> Value {
    let mut o = Object::new();
    o.set("expression", Value::String(text.to_owned()));
    Value::Object(o)
}

fn vars(pairs: &[(&str, Value)]) -> Object {
    let mut o = Object::new();
    for (k, v) in pairs {
        o.set(*k, v.clone());
    }
    o
}

fn eval(text: &str) -> JsValue {
    evaluate(&expr(text), &Object::new()).unwrap_or_else(|e| panic!("{text}: {e}"))
}

fn error(text: &str, v: &Object) -> String {
    evaluate(&expr(text), v).expect_err(text).0
}

fn close(a: f64, b: f64) -> bool {
    a == b || (a - b).abs() <= 1e-12 * a.abs().max(b.abs()).max(1.0)
}

#[test]
#[ignore = "needs the lab station data, which is not public"]
fn every_call_megatron_made() {
    let text = fs::read_to_string(root().join("assets/oracle/expressions.json")).unwrap();
    let oracle: Json = serde_json::from_str(&text).unwrap();
    let all_vars: Vec<Object> = oracle["header"]["vars"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| Value::from_json(v).as_object().unwrap().clone())
        .collect();
    let records = oracle["records"].as_array().unwrap();
    assert_eq!(records.len(), 943);
    let (mut exact, mut worst) = (0, 0.0f64);
    for (i, r) in records.iter().enumerate() {
        let input = Value::from_json(&r["input"]);
        let v = &all_vars[r["vars"].as_u64().unwrap() as usize];
        let got = evaluate(&input, v);
        let at = format!("record {i} ({})", r["input"]);
        if let Some(message) = r.get("error") {
            assert_eq!(got.as_ref().map_err(|e| e.0.as_str()), Err(message.as_str().unwrap()), "{at}");
            exact += 1;
            continue;
        }
        let got = got.unwrap_or_else(|e| panic!("{at}: {e}"));
        let result = r["result"].as_object().unwrap();
        let (tag, want) = result.iter().next().unwrap();
        let numbers: Vec<f64> = match (tag.as_str(), &got) {
            ("number", JsValue::Number(n)) => vec![*n],
            ("matrix4", JsValue::Matrix(m)) => m.0.to_vec(),
            ("string", JsValue::String(s)) => {
                assert_eq!(s, want.as_str().unwrap(), "{at}");
                vec![]
            }
            ("passthrough", JsValue::Data(d)) => {
                assert_eq!(d, &Value::from_json(want), "{at}");
                vec![]
            }
            ("passthrough", other) => {
                assert_eq!(other, &JsValue::from_value(&Value::from_json(want)), "{at}");
                vec![]
            }
            (tag, other) => panic!("{at}: megatron gave a {tag}, Vision {other:?}"),
        };
        let wanted: Vec<f64> = match (tag.as_str(), want) {
            ("matrix4", Json::Array(a)) => a.iter().map(|x| x.as_f64().unwrap()).collect(),
            ("number", Json::Number(n)) => vec![n.as_f64().unwrap()],
            _ => vec![],
        };
        assert_eq!(numbers.len(), wanted.len(), "{at}");
        let mut all_exact = true;
        for (a, b) in numbers.iter().zip(&wanted) {
            assert!(close(*a, *b), "{at}: {a} vs {b}");
            worst = worst.max((a - b).abs());
            all_exact &= a == b;
        }
        exact += usize::from(all_exact);
    }
    println!("{exact} of {} calls bit-identical; largest difference {worst:e}", records.len());
}

#[test]
fn javascript_semantics() {
    assert_eq!(eval("1 + 2 * 3"), JsValue::Number(7.0));
    assert_eq!(eval("(1 + 2) * 3"), JsValue::Number(9.0));
    assert_eq!(eval("10 - 4 - 3"), JsValue::Number(3.0), "left to right");
    assert_eq!(eval("7 % 3"), JsValue::Number(1.0));
    assert_eq!(eval("-7 % 3"), JsValue::Number(-1.0));
    assert_eq!(eval("1 ? 2 : 3"), JsValue::Number(2.0));
    assert_eq!(eval("0 ? 2 : 1 ? 4 : 5"), JsValue::Number(4.0));
    assert_eq!(eval("\"a\" + 1"), JsValue::String("a1".to_owned()));
    assert_eq!(eval("\"5\" * 2"), JsValue::Number(10.0));
    assert_eq!(eval("1 == 1.0"), JsValue::Bool(true));
    assert_eq!(eval("\"1\" == 1"), JsValue::Bool(false), "== is ===");
    assert_eq!(eval("0 || \"x\""), JsValue::String("x".to_owned()), "|| gives an operand");
    assert_eq!(eval("2 && 3"), JsValue::Number(3.0));
    assert_eq!(eval("!0"), JsValue::Bool(true));
    assert_eq!(eval("\"b\" > \"a\""), JsValue::Bool(true));
    assert_eq!(eval("min(3, 1, 2)"), JsValue::Number(1.0));
    assert_eq!(eval("50 {mm} + 1"), JsValue::Number(51.0));
    assert_eq!(eval("sind(90)"), JsValue::Number(1.0));
    let v = vars(&[("Advanced::Width", Value::Number(12.0)), ("W", expr("Advanced::Width * 2"))]);
    assert_eq!(evaluate(&expr("W + 1"), &v), Ok(JsValue::Number(25.0)), "variables are expressions too");
    // Matrix composition: Tx(100).Rz(90).Tx(20) puts the origin at (100, 20, 0).
    let JsValue::Matrix(m) = eval("Tx(100).Rz(90).Tx(20)") else { panic!() };
    assert!((m.0[12] - 100.0).abs() < 1e-9 && (m.0[13] - 20.0).abs() < 1e-9);
    assert_eq!(eval("\"\""), JsValue::String(String::new()));
    assert_eq!(evaluate(&expr("   "), &Object::new()), Ok(JsValue::Matrix(Matrix4::IDENTITY)));
    let mut null = Object::new();
    null.set("expression", Value::Null);
    assert_eq!(evaluate(&Value::Object(null), &Object::new()), Ok(JsValue::Matrix(Matrix4::IDENTITY)));
    assert_eq!(evaluate(&Value::Number(4.0), &Object::new()), Ok(JsValue::Number(4.0)), "data passes through");
}

#[test]
fn every_rule_fails_with_megatrons_message() {
    let none = Object::new();
    assert_eq!(error("1 # 2", &none), "Unsupported expression at # 2");
    assert_eq!(error("f(1)", &none), "Unsupported function f");
    assert_eq!(error("J1 + 1", &none), "Missing property J1");
    assert_eq!(error("1 2", &none), "Trailing expression tokens: 1 2");
    assert_eq!(error("min(1", &none), "Expected ) in min(1");
    assert_eq!(error("*", &none), "Invalid expression: *");
    assert_eq!(error("1/0", &none), "Non-finite expression result");
    assert_eq!(error("max()", &none), "Non-finite expression result", "Math.max() is -Infinity");
    assert_eq!(error("Tz(1)*Tz(2)", &none), "Non-finite expression result", "a matrix times a matrix is NaN");
    assert_eq!(error("1.Tx(2)", &none), "Only matrix composition is supported");
    let circular = vars(&[("x", expr("x"))]);
    assert_eq!(error("x", &circular), "Circular or overdeep expression");
    // A chain of 20 variables is allowed; 21 is not.
    let mut chain = vars(&[("v0", Value::Number(1.0))]);
    for i in 1..=21 {
        chain.set(format!("v{i}"), expr(&format!("v{}", i - 1)));
    }
    assert_eq!(evaluate(&expr("v19"), &chain), Ok(JsValue::Number(1.0)));
    assert_eq!(error("v21", &chain), "Circular or overdeep expression");
    assert!(
        error(&"(".repeat(10_000), &none).starts_with("Expression nests more than"),
        "deep input fails, never overflows"
    );
}
