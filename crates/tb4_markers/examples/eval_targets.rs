//! Score a run's targets.csv against the real marker positions.
//!
//! cargo run --release -p tb4_markers --example eval_targets -- --targets TARGETS.csv --truth TRUTH.csv [--tol 0.25]
//!
//! TRUTH.csv: id,x,y (real marker centres in the map frame, m; measured by tape from the map origin), the same
//! columns as targets.csv. Reports per truth id: found or missed (false negative) and the position error; every
//! confirmed id not in the truth list is a false positive.

use std::collections::BTreeMap;
use std::process::exit;

fn usage(why: &str) -> ! {
    if !why.is_empty() {
        eprintln!("{why}");
    }
    eprintln!("usage: eval_targets --targets TARGETS.csv --truth TRUTH.csv [--tol 0.25]");
    exit(2)
}

/// id -> (x, y) from a csv with an `id,x,y` header (column order taken from the header)
fn read(path: &str) -> BTreeMap<i64, (f64, f64)> {
    let text = std::fs::read_to_string(path).unwrap_or_else(|e| usage(&format!("cannot read {path}: {e}")));
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().unwrap_or_default().split(',').map(str::trim).collect();
    let col = |name: &str| header.iter().position(|h| *h == name).unwrap_or_else(|| usage(&format!("{path}: no '{name}' column")));
    let (ci, cx, cy) = (col("id"), col("x"), col("y"));
    let mut out = BTreeMap::new();
    for (n, line) in lines.enumerate().filter(|(_, l)| !l.trim().is_empty()) {
        let f: Vec<&str> = line.split(',').map(str::trim).collect();
        let get = |c: usize| f.get(c).and_then(|v| v.parse::<f64>().ok());
        match (get(ci), get(cx), get(cy)) {
            (Some(id), Some(x), Some(y)) => {
                out.insert(id as i64, (x, y));
            }
            _ => usage(&format!("{path}: bad line {}: {line}", n + 2)),
        }
    }
    out
}

fn main() {
    let (mut targets, mut truth, mut tol) = (None, None, 0.25);
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut val = || args.next().unwrap_or_else(|| usage(&format!("{a} needs a value")));
        match a.as_str() {
            "--targets" => targets = Some(val()),
            "--truth" => truth = Some(val()),
            "--tol" => tol = val().parse().unwrap_or_else(|_| usage("bad --tol")),
            "-h" | "--help" => usage(""),
            other => usage(&format!("unknown argument {other}")),
        }
    }
    let found = read(&targets.unwrap_or_else(|| usage("--targets is required")));
    let truth = read(&truth.unwrap_or_else(|| usage("--truth is required")));
    let mut missed = 0;
    for (id, (tx, ty)) in &truth {
        match found.get(id) {
            Some((fx, fy)) => {
                let err = (fx - tx).hypot(fy - ty);
                let verdict = if err <= tol { "OK" } else { "POSITION OFF" };
                println!("id {id:4}: found at ({fx:.2}, {fy:.2}), error {:.0} cm {verdict}", err * 100.0);
            }
            None => {
                missed += 1;
                println!("id {id:4}: MISSED (false negative)");
            }
        }
    }
    let mut false_pos = 0;
    for (id, (x, y)) in found.iter().filter(|(id, _)| !truth.contains_key(id)) {
        false_pos += 1;
        println!("id {id:4}: confirmed but not a real target (false positive) at ({x:.2}, {y:.2})");
    }
    println!("summary: {}/{} real found, {missed} missed, {false_pos} false positives", truth.len() - missed, truth.len());
}
