// Quality score of every id printed cleanly (synthetic, light paper around it): which ids a min_view_quality
// gate would drop even when printed perfectly.
// cargo run --release -p tb4_aruco --example quality_ids [DICT] [side_px]
use tb4_aruco::synth::{gaussian_blur, render, square_corners};
use tb4_aruco::{Dictionary, Marker};

fn main() {
    let name = std::env::args().nth(1).unwrap_or("ARUCO_ORIGINAL".into());
    let side: f64 = std::env::args().nth(2).and_then(|s| s.parse().ok()).unwrap_or(30.0);
    let dict = Dictionary::by_name(&name).expect("dictionary");
    let (mut low2, mut low5) = (Vec::new(), Vec::new());
    for id in 0..dict.len() as u32 {
        let q = square_corners(50.0, 50.0, side, 0.1);
        let img = gaussian_blur(&render(100, 100, &dict, &[(id, q)], 4), 0.7);
        let m = Marker { id, corners: q.map(|c| [c[0] as f32, c[1] as f32]), hamming: 0 };
        let s = tb4_aruco::quality(&img, &m, &dict).score;
        if s < 0.2 { low2.push(id) }
        if s < 0.5 { low5.push(id) }
    }
    println!("{name} {side}px: {} ids, score < 0.2: {} {:?}, score < 0.5: {}", dict.len(), low2.len(), &low2[..low2.len().min(20)], low5.len());
}
