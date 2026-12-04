// Writes rendered test frames with known marker corners, for scoring detectors (ours and OpenCV) on corner
// accuracy and recall: 600x600 like the robot's preview, 1-3 markers each, side 10-90 px, perspective,
// blur and noise.
// cargo run --release -p tb4_aruco --example synth_set -- OUT_DIR [N]   (OUT_DIR/truth.txt: file id:x,y;x,y;x,y;x,y ...)
use std::io::Write;
use tb4_aruco::Dictionary;
use tb4_aruco::synth::{add_noise, gaussian_blur, render};

struct Rng(u64);
impl Rng {
    fn f(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.f()
    }
}

fn main() {
    let mut args = std::env::args().skip(1);
    let out = args.next().expect("OUT_DIR");
    let n: usize = args.next().map_or(600, |v| v.parse().unwrap());
    std::fs::create_dir_all(&out).unwrap();
    let dict = Dictionary::aruco_original();
    let barcode = dict.barcode_ids(1);
    let mut truth = std::fs::File::create(format!("{out}/truth.txt")).unwrap();
    let mut rng = Rng(7);
    for k in 0..n {
        let mut ms: Vec<(u32, [[f64; 2]; 4])> = Vec::new();
        let count = 1 + (rng.f() * 3.0) as usize;
        let mut tries = 0;
        while ms.len() < count && tries < 50 {
            tries += 1;
            let side = rng.range(10.0, 90.0);
            let (cx, cy) = (rng.range(side + 10.0, 590.0 - side), rng.range(side + 10.0, 590.0 - side));
            if ms.iter().any(|(_, q)| ((q[0][0] + q[2][0]) / 2.0 - cx).hypot((q[0][1] + q[2][1]) / 2.0 - cy) < 2.0 * side + 100.0) {
                continue;
            }
            let id = loop {
                let i = (rng.f() * 1024.0) as u32;
                if !barcode.contains(&(i as i64)) {
                    break i;
                }
            };
            let a = rng.range(0.0, std::f64::consts::TAU);
            // a square, then each corner moved by up to 12 % of the side: perspective / viewing angle
            let h = side / 2.0;
            let mut q = [[0.0; 2]; 4];
            for (j, (dx, dy)) in [(-h, -h), (h, -h), (h, h), (-h, h)].iter().enumerate() {
                let (x, y) = (dx * a.cos() - dy * a.sin(), dx * a.sin() + dy * a.cos());
                q[j] = [cx + x + rng.range(-0.12, 0.12) * side, cy + y + rng.range(-0.12, 0.12) * side];
            }
            ms.push((id, q));
        }
        let img = render(600, 600, &dict, &ms, 4);
        let mut img = gaussian_blur(&img, rng.range(0.4, 1.4));
        add_noise(&mut img, rng.range(2.0, 9.0) as i32, k as u64);
        let name = format!("s{k:05}.pgm");
        let mut f = std::fs::File::create(format!("{out}/{name}")).unwrap();
        write!(f, "P5\n600 600\n255\n").unwrap();
        f.write_all(&img.data).unwrap();
        let s: Vec<String> = ms
            .iter()
            .map(|(id, q)| format!("{id}:{}", q.iter().map(|c| format!("{:.3},{:.3}", c[0], c[1])).collect::<Vec<_>>().join(";")))
            .collect();
        writeln!(truth, "{name} 0 {}", s.join(" ")).unwrap();
    }
}
