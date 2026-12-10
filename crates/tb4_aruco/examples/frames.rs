// cargo run --release -p tb4_aruco --example frames -- <dir of .pgm> [dict]
// one line per frame: file ms id:x0,y0;x1,y1;x2,y2;x3,y3 ... (corners), for comparing with other detectors
// LIVE=1: the robot's settings from team7.yaml (max_border_errors 0, barcode filter off)
use tb4_aruco::{Detector, DetectorParams, Dictionary, GrayImage};

fn load_pgm(bytes: &[u8]) -> Option<GrayImage> {
    let mut fields = Vec::new();
    let mut i = 0;
    while fields.len() < 4 {
        while bytes.get(i)?.is_ascii_whitespace() {
            i += 1;
        }
        let s = i;
        while !bytes.get(i)?.is_ascii_whitespace() {
            i += 1;
        }
        fields.push(std::str::from_utf8(&bytes[s..i]).ok()?.to_string());
    }
    let (w, h): (usize, usize) = (fields[1].parse().ok()?, fields[2].parse().ok()?);
    GrayImage::from_mono8(w, h, bytes.get(i + 1..i + 1 + w * h)?)
}

fn main() {
    let mut args = std::env::args().skip(1);
    let dir = args.next().expect("dir");
    let dict = Dictionary::by_name(&args.next().unwrap_or("ARUCO_ORIGINAL".into())).expect("dict");
    let mut files: Vec<_> = std::fs::read_dir(&dir).unwrap().filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|e| e == "pgm")).collect();
    files.sort();
    let mut p = DetectorParams::default();
    if std::env::var("LIVE").is_ok_and(|v| v == "1") {
        p.max_border_errors = 0;
        p.max_stripe_flips = None;
    }
    // experiments: TW=7,23 threshold windows, SL=0,0.25,0.5 sharpen levels
    let list = |k: &str| std::env::var(k).ok().map(|v| v.split(',').map(|x| x.trim().to_string()).collect::<Vec<_>>());
    if let Some(v) = list("TW") {
        p.thresh_windows = v.iter().map(|x| x.parse().unwrap()).collect();
    }
    if let Some(v) = list("SL") {
        p.sharpen_levels = v.iter().map(|x| x.parse().unwrap()).collect();
    }
    if std::env::var("THREADS").is_ok_and(|v| v == "1") {
        p.parallel_windows = false;
    }
    let mut det = Detector::new(p);
    let imgs: Vec<_> = files.iter().map(|f| load_pgm(&std::fs::read(f).unwrap()).unwrap()).collect();
    let mut total = 0.0;
    for (f, img) in files.iter().zip(&imgs) {
        let t = std::time::Instant::now();
        let ms = det.detect(img, &dict);
        let dt = t.elapsed().as_secs_f64() * 1e3;
        total += dt;
        let s: Vec<String> = ms
            .iter()
            .map(|m| format!("{}:{}", m.id, m.corners.iter().map(|c| format!("{:.2},{:.2}", c[0], c[1])).collect::<Vec<_>>().join(";")))
            .collect();
        println!("{} {dt:.3} {}", f.file_name().unwrap().to_string_lossy(), s.join(" "));
    }
    eprintln!("{} frames, {:.2} ms each (decode excluded)", files.len(), total / files.len().max(1) as f64);
}
