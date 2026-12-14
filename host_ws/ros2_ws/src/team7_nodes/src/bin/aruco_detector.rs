use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use std::time::Instant;

use futures::StreamExt;
use futures::executor::LocalPool;
use futures::task::LocalSpawnExt;
use r2r::aruco_opencv_msgs::msg::{ArucoDetection, MarkerPose};
use r2r::sensor_msgs::msg::{CameraInfo, CompressedImage, Image};
use r2r::{QosProfile, log_info, log_warn};
use tb4_aruco::{CameraModel, DepthImage, DepthParams, Detector, DetectorParams, Dictionary, GrayImage, Marker};
use team7_nodes::{Params, topic};
use zune_jpeg::JpegDecoder;
use zune_jpeg::zune_core::colorspace::ColorSpace;
use zune_jpeg::zune_core::options::DecoderOptions;

struct State {
    cam: Option<CameraModel>,
    img: GrayImage,
    det: Detector,
    dict: Dictionary,
    markers: Vec<Marker>,
    frames: u64,
    // older frames dropped because a newer one had arrived by the time the node got to them
    skipped: u64,
    total_ms: f64,
    warned: bool,
    /// the frame's colour source, decoded only when a debug image is sent
    colour: Colour,
    /// optical frame of the camera_info, which an aligned depth image must share
    cam_frame: String,
    /// latest depth images (stamp ns, image), newest last
    depth: VecDeque<(i64, DepthImage)>,
    depth_used: u64,
}

#[derive(Default)]
enum Colour {
    #[default]
    None,
    Jpeg(Vec<u8>),
    Raw { w: usize, h: usize, step: usize, bgr: bool, data: Vec<u8> },
}

impl Colour {
    fn decode(self) -> Option<(usize, usize, Vec<u8>)> {
        match self {
            Colour::None => None,
            Colour::Jpeg(data) => decode_jpeg_rgb(&data),
            Colour::Raw { w, h, step, bgr, data } => rgb_from_raw(w, h, step, &data, bgr),
        }
    }
}

fn stamp_ns(h: &r2r::std_msgs::msg::Header) -> i64 {
    h.stamp.sec as i64 * 1_000_000_000 + h.stamp.nanosec as i64
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "aruco_detector", "")?;
    let log = node.logger().to_owned();
    let p = Params(&node);

    let image_topic = p.string("image_topic", "/oakd/rgb/image_raw");
    let info_topic = p.string("camera_info_topic", "");
    let info_topic = if info_topic.is_empty() {
        match image_topic.rsplit_once('/') {
            Some((dir, _)) => format!("{dir}/camera_info"),
            None => "camera_info".to_owned(),
        }
    } else {
        info_topic
    };
    // compressed: subscribe <image_topic>/compressed (jpeg), less wifi load than raw
    let compressed = p.string("image_transport", "compressed") == "compressed";
    let dict_name = p.string("marker_dict", "ARUCO_ORIGINAL");
    let Some(dict) = Dictionary::by_name(&dict_name) else {
        return Err(format!("unknown marker_dict {dict_name}, one of {}", Dictionary::names().join(" ")).into());
    };
    let marker_size = p.f64("marker_size", 0.10);
    // px, replaces camera_info's fx and fy when > 0. The OAK-D's 1056 px image is a crop that its camera_info
    // does not scale for: turning in place moved markers 1.70x the odom turn at fx 848.7 (6 bags, 12-12)
    let camera_fx = p.f64("camera_fx", 0.0);
    let debug_every = p.i64("debug_every", 1).max(0) as u64;
    // JPEG quality of the compressed debug view: 90 is ~60 KB a 600 px frame, still far under the 1.1 MB raw one
    let jpeg_quality = p.i64("debug_jpeg_quality", 90).clamp(1, 100) as u8;
    // debug view this many times smaller a side, detection stays full size
    let debug_scale = p.i64("debug_scale", 1).clamp(1, 8) as usize;
    // depth aligned to this camera (OAK-D: stereo aligned to RGB, sensor_msgs/Image 16UC1 mm): the range to each
    // marker read on its face goes to marker_mapper in orientation.y. Empty = off (raw depth is heavy on wifi)
    let depth_topic = p.string("depth_topic", "");
    let depth_max_skew = (p.f64("depth_max_skew", 0.08) * 1e9) as i64;
    let dd = DepthParams::default();
    let depth_params = DepthParams {
        shrink: p.f64("depth_shrink", dd.shrink),
        min_coverage: p.f64("depth_min_coverage", dd.min_coverage),
        max_iqr: p.f64("depth_max_iqr", dd.max_iqr),
        min_depth: p.f64("depth_min", dd.min_depth),
        max_depth: p.f64("depth_max", dd.max_depth),
        ..dd
    };
    let d = DetectorParams::default();
    let dp = DetectorParams {
        max_hamming: p.i64("max_hamming", d.max_hamming as i64) as u32,
        min_side_px: p.f64("min_side_px", d.min_side_px),
        refine_corners: p.bool("refine_corners", d.refine_corners),
        max_border_errors: p.i64("max_border_errors", d.max_border_errors as i64).max(0) as u32,
        exact_stripe_ids: p.bool("exact_stripe_ids", d.exact_stripe_ids),
        stripe_min_side_px: p.f64("stripe_min_side_px", d.stripe_min_side_px),
        // barcode filter: -1 = off
        max_stripe_flips: u32::try_from(p.i64("max_stripe_flips", d.max_stripe_flips.map_or(-1, i64::from))).ok(),
        ..d
    };
    log_info!(&log, "{image_topic}{} (+ {info_topic}), {dict_name} ({} ids, corrects {} bits), marker {marker_size} m, fx {}",
        if compressed { "/compressed" } else { "" }, dict.len(), dp.max_hamming.min(dict.max_correction),
        if camera_fx > 0.0 { format!("{camera_fx} px") } else { "from camera_info".into() });
    if !depth_topic.is_empty() {
        log_info!(&log, "marker ranges from depth {depth_topic} (aligned to the camera, within {} ms)", depth_max_skew / 1_000_000);
    }

    let pool = LocalPool::new();
    let spawner = pool.spawner();
    team7_nodes::spawn_param_services(&mut node, &spawner)?;
    let state = Rc::new(RefCell::new(State {
        cam: None,
        colour: Colour::None,
        img: GrayImage::new(1, 1),
        det: Detector::new(dp),
        dict,
        markers: Vec::new(),
        cam_frame: String::new(),
        depth: VecDeque::new(),
        depth_used: 0,
        frames: 0,
        skipped: 0,
        total_ms: 0.0,
        warned: false,
    }));

    let infos = node.subscribe::<CameraInfo>(&info_topic, QosProfile::sensor_data())?;
    let st = state.clone();
    spawner.spawn_local(infos.for_each(move |m| {
        if m.k.len() == 9 && m.k[0] > 0.0 {
            let mut k: [f64; 9] = m.k[..9].try_into().unwrap();
            if camera_fx > 0.0 {
                (k[0], k[4]) = (camera_fx, camera_fx);
            }
            let mut s = st.borrow_mut();
            s.cam = Some(CameraModel::from_k_d(&k, &m.d));
            s.cam_frame = m.header.frame_id.clone();
        }
        futures::future::ready(())
    }))?;

    if !depth_topic.is_empty() {
        let depths = node.subscribe::<Image>(&depth_topic, QosProfile::sensor_data())?;
        let st = state.clone();
        let log_d = log.clone();
        let mut warned = false;
        spawner.spawn_local(depths.for_each(move |m| {
            let mut s = st.borrow_mut();
            let img = DepthImage::from_ros(&m.encoding, m.width as usize, m.height as usize, m.step as usize, m.is_bigendian != 0, &m.data);
            // aligned depth carries the RGB optical frame; another frame (the stereo pair's) would need a reprojection
            let aligned = s.cam_frame.is_empty() || m.header.frame_id == s.cam_frame;
            match img {
                Some(img) if aligned => {
                    s.depth.push_back((stamp_ns(&m.header), img));
                    if s.depth.len() > 4 {
                        s.depth.pop_front();
                    }
                }
                _ if !warned => {
                    warned = true;
                    log_warn!(&log_d, "depth image {} {}x{} in frame '{}' not used: needs 16UC1 or 32FC1 aligned to '{}'",
                        m.encoding, m.width, m.height, m.header.frame_id, s.cam_frame);
                }
                _ => {}
            }
            futures::future::ready(())
        }))?;
    }

    let det_pub = node.create_publisher::<ArucoDetection>(topic::ARUCO_DETECTIONS, QosProfile::default())?;
    let dbg_pub = node.create_publisher::<Image>("/team7/aruco/debug", QosProfile::sensor_data())?;
    // the same view as JPEG (~50 KB): a raw 600 px frame is 1.1 MB, past Fast DDS's 512 KB shared memory segment, and
    // went out in UDP fragments best effort; with 30 Hz in, 2.7 Hz of it reached a viewer
    let dbg_jpeg_pub =
        node.create_publisher::<CompressedImage>("/team7/aruco/debug/compressed", QosProfile::sensor_data())?;
    let log_in = log.clone();
    let handle = move |s: &mut State, header: &r2r::std_msgs::msg::Header| {
        let Some(cam) = s.cam else {
            if !s.warned {
                log_warn!(&log, "no camera_info yet on {info_topic}");
                s.warned = true;
            }
            return;
        };
        let t0 = Instant::now();
        s.det.detect_into(&s.img, &s.dict, &mut s.markers);
        s.total_ms += t0.elapsed().as_secs_f64() * 1e3;
        s.frames += 1;
        if s.frames % 300 == 0 {
            log_info!(&log, "{} frames ({} older ones skipped), mean detect {:.2} ms", s.frames, s.skipped, s.total_ms / s.frames as f64);
        }

        let mut out = ArucoDetection { header: header.clone(), ..Default::default() };
        let t = stamp_ns(header);
        let depth = s.depth.iter().filter(|(ts, _)| (ts - t).abs() <= depth_max_skew).min_by_key(|(ts, _)| (ts - t).abs()).map(|(_, d)| d);
        let rgb_size = (s.img.width, s.img.height);
        let mut depth_hits = 0;
        for mk in &s.markers {
            let ray = tb4_aruco::marker_bearing(mk, &cam);
            let mut range = tb4_aruco::estimate_range(mk, &cam, marker_size);
            if !range.is_finite() || range <= 0.0 {
                range = 1.0;
            }
            let mut mp = MarkerPose { marker_id: mk.id as u16, ..Default::default() };
            mp.pose.position.x = ray[0] * range;
            mp.pose.position.y = ray[1] * range;
            mp.pose.position.z = ray[2] * range;
            mp.pose.orientation.w = 1.0;
            // team7 extension: 1 + detection quality (tb4_aruco::quality, 0..1) in the unused orientation.x;
            // marker_mapper reads it, 0 means unknown
            mp.pose.orientation.x = 1.0 + tb4_aruco::quality(&s.img, mk, &s.dict).score;
            // team7 extension: range along the bearing from the aligned depth image (m) in orientation.y, 0 = none.
            // The depth is along the optical axis; the bearing's z component turns it into range along the ray
            if let Some(r) = depth.and_then(|d| tb4_aruco::marker_depth(d, mk, rgb_size, &depth_params)).map(|d| d.z / ray[2]) {
                if r.is_finite() && r > 0.0 && ray[2] > 0.1 {
                    mp.pose.orientation.y = r;
                    depth_hits += 1;
                }
            }
            out.markers.push(mp);
        }
        let _ = det_pub.publish(&out);
        if depth_hits > 0 {
            s.depth_used += 1;
            if s.depth_used == 1 || s.depth_used % 300 == 0 {
                log_info!(&log, "depth ranges on {} detection frames", s.depth_used);
            }
        }

        // every frame with a marker gets its box on screen: the detections are counted on every frame, so a
        // debug image only every debug_every frames showed the count rising with no box
        let colour = std::mem::take(&mut s.colour);
        let wanted = |n: r2r::Result<usize>| n.map_or(true, |n| n > 0);
        let (raw, jpeg) = (
            wanted(dbg_pub.get_inter_process_subscription_count()),
            wanted(dbg_jpeg_pub.get_inter_process_subscription_count()),
        );
        if debug_every > 0 && (s.frames % debug_every == 0 || !s.markers.is_empty()) && (raw || jpeg) {
            let img = shrink(debug_image_color(colour.decode(), &s.img, &s.markers, &cam, marker_size, header), debug_scale);
            if jpeg && let Some(c) = jpeg_of(&img, jpeg_quality) {
                let _ = dbg_jpeg_pub.publish(&c);
            }
            if raw {
                let _ = dbg_pub.publish(&img);
            }
        }
    };

    // newest frame only: frames that queued up while one was being handled (a Wi-Fi burst, a slow debug publish)
    // are dropped, so each detection runs on the newest frame that has arrived. In the 12/09 run the node added
    // 25 ms per frame (median) and 1.3 s at worst, on top of images already 0.85 s old on arrival.
    let st = state.clone();
    if compressed {
        let images = node.subscribe::<CompressedImage>(&format!("{image_topic}/compressed"), QosProfile::sensor_data())?;
        let mut bad = false;
        spawner.spawn_local(images.ready_chunks(16).for_each(move |mut batch| {
            let Some(mut m) = batch.pop() else { return futures::future::ready(()) };
            let mut guard = st.borrow_mut();
            let s = &mut *guard;
            s.skipped += batch.len() as u64;
            match decode_jpeg_gray(&m.data) {
                Some((w, h, gray)) if s.img.set_mono8(w, h, w, &gray) => {
                    s.colour = Colour::Jpeg(std::mem::take(&mut m.data));
                    handle(s, &m.header)
                }
                _ if !bad => {
                    bad = true;
                    log_warn!(&log_in, "cannot decode compressed image format '{}'", m.format);
                }
                _ => {}
            }
            futures::future::ready(())
        }))?;
    } else {
        let images = node.subscribe::<Image>(&image_topic, QosProfile::sensor_data())?;
        let mut bad = false;
        spawner.spawn_local(images.ready_chunks(16).for_each(move |mut batch| {
            let Some(mut m) = batch.pop() else { return futures::future::ready(()) };
            let mut guard = st.borrow_mut();
            let s = &mut *guard;
            s.skipped += batch.len() as u64;
            let (w, h, step) = (m.width as usize, m.height as usize, m.step as usize);
            // colour kept for the debug view, so the box is green on this transport too
            let ok = match m.encoding.as_str() {
                "mono8" => {
                    s.colour = Colour::None;
                    s.img.set_mono8(w, h, step, &m.data)
                }
                enc @ ("bgr8" | "rgb8") => {
                    let bgr = enc == "bgr8";
                    let ok = s.img.set_color(w, h, step, &m.data, bgr);
                    s.colour = Colour::Raw { w, h, step, bgr, data: std::mem::take(&mut m.data) };
                    ok
                }
                _ => false,
            };
            if ok {
                handle(s, &m.header);
            } else if !bad {
                bad = true;
                log_warn!(&log_in, "unsupported image {} {}x{}", m.encoding, w, h);
            }
            futures::future::ready(())
        }))?;
    }

    team7_nodes::run(node, pool, || false);
    Ok(())
}

/// jpeg straight to luma, no colour conversion needed for detection
/// rgb8 image k times smaller a side, mean of each k x k block, odd edge dropped
fn shrink(img: Image, k: usize) -> Image {
    let (w, h) = (img.width as usize, img.height as usize);
    if k <= 1 || w < k || h < k || img.data.len() < w * h * 3 {
        return img;
    }
    let (sw, sh) = (w / k, h / k);
    let mut out = vec![0u8; sw * sh * 3];
    if k == 2 {
        // fast path, the general loop was 21 % of the detector
        for (oy, o) in out.chunks_exact_mut(sw * 3).enumerate() {
            let r0 = &img.data[2 * oy * w * 3..][..sw * 6];
            let r1 = &img.data[(2 * oy + 1) * w * 3..][..sw * 6];
            for ((o, a), b) in o.chunks_exact_mut(3).zip(r0.chunks_exact(6)).zip(r1.chunks_exact(6)) {
                for c in 0..3 {
                    o[c] = ((a[c] as u16 + a[c + 3] as u16 + b[c] as u16 + b[c + 3] as u16 + 2) >> 2) as u8;
                }
            }
        }
        return Image { width: sw as u32, height: sh as u32, step: (sw * 3) as u32, data: out, ..img };
    }
    let mut row = vec![0u32; sw * 3];
    let n = (k * k) as u32;
    for oy in 0..sh {
        row.fill(0);
        for y in oy * k..oy * k + k {
            let src = &img.data[y * w * 3..y * w * 3 + sw * k * 3];
            for (ox, block) in src.chunks_exact(k * 3).enumerate() {
                for px in block.chunks_exact(3) {
                    row[ox * 3] += px[0] as u32;
                    row[ox * 3 + 1] += px[1] as u32;
                    row[ox * 3 + 2] += px[2] as u32;
                }
            }
        }
        for (o, v) in out[oy * sw * 3..(oy + 1) * sw * 3].iter_mut().zip(&row) {
            *o = ((v + n / 2) / n) as u8;
        }
    }
    Image { width: sw as u32, height: sh as u32, step: (sw * 3) as u32, data: out, ..img }
}

/// an rgb8 debug image as a CompressedImage at `quality` (1-100)
fn jpeg_of(img: &Image, quality: u8) -> Option<CompressedImage> {
    let (w, h) = (u16::try_from(img.width).ok()?, u16::try_from(img.height).ok()?);
    let mut data = Vec::with_capacity(img.data.len() / 10);
    jpeg_encoder::Encoder::new(&mut data, quality).encode(&img.data, w, h, jpeg_encoder::ColorType::Rgb).ok()?;
    Some(CompressedImage { header: img.header.clone(), format: "rgb8; jpeg compressed bgr8".into(), data })
}

fn decode_jpeg_gray(data: &[u8]) -> Option<(usize, usize, Vec<u8>)> {
    let opts = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::Luma);
    let mut dec = JpegDecoder::new_with_options(std::io::Cursor::new(data), opts);
    let gray = dec.decode().ok()?;
    let info = dec.info()?;
    let (w, h) = (info.width as usize, info.height as usize);
    (gray.len() == w * h).then_some((w, h, gray))
}

/// raw bgr8/rgb8 frame to tightly packed rgb, for the debug view only (detection stays on gray)
fn rgb_from_raw(w: usize, h: usize, step: usize, data: &[u8], bgr: bool) -> Option<(usize, usize, Vec<u8>)> {
    if h > 0 && (step < w * 3 || data.len() < (h - 1) * step + w * 3) {
        return None;
    }
    let mut px = Vec::with_capacity(w * h * 3);
    for y in 0..h {
        for p in data[y * step..y * step + w * 3].chunks_exact(3) {
            if bgr {
                px.extend_from_slice(&[p[2], p[1], p[0]]);
            } else {
                px.extend_from_slice(p);
            }
        }
    }
    Some((w, h, px))
}

/// colour decode of the same JPEG, for the debug view only (detection stays on gray)
fn decode_jpeg_rgb(data: &[u8]) -> Option<(usize, usize, Vec<u8>)> {
    let opts = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB);
    let mut dec = JpegDecoder::new_with_options(std::io::Cursor::new(data), opts);
    let px = dec.decode().ok()?;
    let info = dec.info()?;
    let (w, h) = (info.width as usize, info.height as usize);
    (px.len() == w * h * 3).then_some((w, h, px))
}

/// 3x5 pixel digits for marker id labels
const DIGITS: [[u8; 5]; 10] = [
    [0b111, 0b101, 0b101, 0b101, 0b111],
    [0b010, 0b110, 0b010, 0b010, 0b111],
    [0b111, 0b001, 0b111, 0b100, 0b111],
    [0b111, 0b001, 0b111, 0b001, 0b111],
    [0b101, 0b101, 0b111, 0b001, 0b001],
    [0b111, 0b100, 0b111, 0b001, 0b111],
    [0b111, 0b100, 0b111, 0b101, 0b111],
    [0b111, 0b001, 0b010, 0b010, 0b010],
    [0b111, 0b101, 0b111, 0b101, 0b111],
    [0b111, 0b101, 0b111, 0b001, 0b111],
];

/// draw a marker id with the 3x5 digit font, scaled 3x, top-left at (x0, y0)
fn draw_label(put: &mut dyn FnMut(f64, f64, [u8; 3]), x0: i64, y0: i64, text: &str, c: [u8; 3]) {
    let mut cx = x0;
    for ch in text.chars() {
        let Some(d) = ch.to_digit(10) else { continue };
        let glyph = DIGITS[d as usize];
        for (ry, row) in glyph.iter().enumerate() {
            for rx in 0..3 {
                if row & (0b100 >> rx) != 0 {
                    for sy in 0..3 {
                        for sx in 0..3 {
                            put((cx + rx as i64 * 3 + sx) as f64, (y0 + ry as i64 * 3 + sy) as f64, c);
                        }
                    }
                }
            }
        }
        cx += 12;
    }
}

/// colour debug view at the detection resolution (1x, so one lost fragment costs less on wifi):
/// green marker outlines, red first corner, id label per marker. A gray frame with no matching
/// colour frame is replicated to rgb, so the same green box is drawn on every transport.
fn debug_image_color(
    rgb: Option<(usize, usize, Vec<u8>)>,
    img: &GrayImage,
    markers: &[Marker],
    cam: &CameraModel,
    marker_size: f64,
    header: &r2r::std_msgs::msg::Header,
) -> Image {
    let (w, h) = (img.width, img.height);
    let mut data = match rgb {
        Some((rw, rh, px)) if rw == w && rh == h && px.len() == w * h * 3 => px,
        _ => img.data.iter().flat_map(|&v| [v, v, v]).collect(),
    };
    let mut put = |x: f64, y: f64, c: [u8; 3]| {
        let (xi, yi) = (x.round() as i64, y.round() as i64);
        if xi >= 0 && yi >= 0 && (xi as usize) < w && (yi as usize) < h {
            let i = (yi as usize * w + xi as usize) * 3;
            data[i..i + 3].copy_from_slice(&c);
        }
    };
    // line half width (px): 3 at 600-720 px (7 px lines; 3 px were too thin to see on the preview)
    let r = (w.max(h) as i64 / 200).max(2);
    let line = |put: &mut dyn FnMut(f64, f64, [u8; 3]), a: [f64; 2], b: [f64; 2], c: [u8; 3]| {
        let n = ((b[0] - a[0]).hypot(b[1] - a[1]).ceil() as usize).clamp(1, 4000);
        for i in 0..=n {
            let t = i as f64 / n as f64;
            let (x, y) = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t);
            for dy in -r..=r {
                for dx in -r..=r {
                    put(x + dx as f64, y + dy as f64, c);
                }
            }
        }
    };
    for mk in markers {
        let c = mk.corners_f64();
        for k in 0..4 {
            line(&mut put, c[k], c[(k + 1) % 4], [0, 255, 0]);
        }
        line(&mut put, c[0], c[0], [255, 0, 0]);
        let top = c.iter().map(|p| p[1]).fold(f64::INFINITY, f64::min);
        let bottom = c.iter().map(|p| p[1]).fold(f64::NEG_INFINITY, f64::max);
        let left = c.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
        draw_label(&mut put, left as i64, top as i64 - 22, &mk.id.to_string(), [255, 255, 0]);
        // the face normal as a pose axis (blue, as OpenCV draws z) and the angle off square-on in degrees (cyan)
        if let Some(f) = tb4_aruco::marker_facing(mk, cam, marker_size) {
            let ctr = mk.center();
            line(&mut put, [ctr[0] as f64, ctr[1] as f64], f.axis_tip, [0, 120, 255]);
            draw_label(&mut put, left as i64, bottom as i64 + 2 * r + 4, &format!("{:.0}", f.incidence.to_degrees()), [0, 255, 255]);
        }
    }
    Image {
        header: header.clone(),
        height: h as u32,
        width: w as u32,
        encoding: "rgb8".into(),
        is_bigendian: 0,
        step: (w * 3) as u32,
        data,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shrink_averages_blocks_and_drops_the_odd_edge() {
        // 5 x 2 rgb: two 2x2 blocks and a fifth column that is dropped
        let px: Vec<u8> = (0..10u8).flat_map(|i| [i * 10, 100, 255 - i]).collect();
        let img = Image { width: 5, height: 2, step: 15, encoding: "rgb8".into(), data: px, ..Default::default() };
        let out = shrink(img, 2);
        assert_eq!((out.width, out.height, out.step), (2, 1, 6));
        // block 0: pixels 0, 1, 5, 6 -> red (0 + 10 + 50 + 60) / 4 = 30, blue 255 - 3 = 252
        assert_eq!(&out.data[..3], &[30, 100, 252]);
        assert_eq!(out.encoding, "rgb8");
        // k = 2 takes its own path: same means as the general one
        let px: Vec<u8> = (0..16u8).flat_map(|i| [i * 7, i, 200 - i * 3]).collect();
        let fast = shrink(Image { width: 4, height: 4, step: 12, data: px.clone(), ..Default::default() }, 2);
        let mean = |x: usize, y: usize, c: usize| {
            let at = |xx: usize, yy: usize| px[(yy * 4 + xx) * 3 + c] as u32;
            ((at(2 * x, 2 * y) + at(2 * x + 1, 2 * y) + at(2 * x, 2 * y + 1) + at(2 * x + 1, 2 * y + 1) + 2) / 4) as u8
        };
        for y in 0..2 {
            for x in 0..2 {
                for c in 0..3 {
                    assert_eq!(fast.data[(y * 2 + x) * 3 + c], mean(x, y, c));
                }
            }
        }
        let same = shrink(Image { width: 1, height: 1, step: 3, data: vec![1, 2, 3], ..Default::default() }, 1);
        assert_eq!(same.data, vec![1, 2, 3]);
    }
}
