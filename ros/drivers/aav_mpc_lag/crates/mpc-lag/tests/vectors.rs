//! The model held to the Python's own numbers, step for step (vectors.json, made by the
//! Python `lag_model.py` before it went on 3 Dec: git tag `save/mpc-variants`). Frozen: the
//! model must not drift from them. The tracker no longer matches the Python's commands (the
//! one MPC smooths its line, costs the sideways jerk and plans the steering's deadband).

use car_model::ActuatorConfig;
use mpc_lag::model::{self, PiLoop, NU, NX};
use serde_json::Value;
use spine_core::speed_loop::SpeedLoopProfile;

fn vectors() -> Value {
    let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/vectors.json"))
        .expect("vectors.json");
    serde_json::from_str(&text).expect("vectors.json is JSON")
}

fn numbers(v: &Value) -> Vec<f64> {
    v.as_array()
        .expect("a list")
        .iter()
        .map(|x| x.as_f64().expect("a number"))
        .collect()
}

fn car(v: &Value) -> ActuatorConfig {
    serde_json::from_value(v.clone()).expect("an ActuatorConfig")
}

fn profile(name: &str) -> SpeedLoopProfile {
    name.parse().expect("a speed loop profile")
}

#[test]
fn the_model_gives_the_pythons_states() {
    let data = vectors();
    let cars = &data["cars"];
    let mut worst: f64 = 0.0;
    let cases = data["model"].as_array().expect("model cases");
    assert!(cases.len() >= 200);
    for (i, case) in cases.iter().enumerate() {
        let c = car(&cars[case["car"].as_str().expect("a car")]);
        let lp =
            PiLoop::from_profile(profile(case["loop"].as_str().expect("a loop"))).expect("a PI");
        let x: [f64; NX] = numbers(&case["x"]).try_into().expect("NX numbers");
        let u: [f64; NU] = numbers(&case["u"]).try_into().expect("NU numbers");
        let substeps = case["substeps"].as_u64().expect("substeps") as usize;
        let kappa = case["kappa"].as_f64().expect("kappa");
        let dt = case["dt"].as_f64().expect("dt");
        let out = model::step(&c, &lp, &x, &u, kappa, dt, substeps);
        for (row, (got, want)) in out.iter().zip(numbers(&case["out"])).enumerate() {
            let err = (got - want).abs();
            worst = worst.max(err);
            assert!(
                err < 1e-9,
                "case {i} ({}, {}) row {row}: {got} against {want}",
                case["car"],
                case["loop"]
            );
        }
    }
    println!("model: {} cases, worst {worst:.1e}", cases.len());
}
