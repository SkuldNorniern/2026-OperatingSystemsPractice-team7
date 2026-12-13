//! `DistanceField::from_grid` on the GPU: the same exact transform (Felzenszwalb-Huttenlocher), one thread per
//! column, then one per row. f32 is exact here: squared distances in cells stay far below 2^24.

use std::mem::size_of_val;
use std::slice::from_raw_parts;
use std::sync::Mutex;

use tb4_core::{Grid, grid::UNKNOWN};
use zengpu::{Bindings, BufferDesc, BufferHandle, BufferUsage, ComputePipelineDesc, MemoryUsage, PipelineHandle, Scalar, ZslShader, zsl};

use crate::{Gpu, gpu};

/// squared distance transform of `lines` lines of `n` values, element j of line i at i * ils + j * ies; a
/// negative value is "no obstacle" (infinite). `last` = 1 writes sqrt x res, else the squared value. v, z: one
/// lower envelope of n + 1 entries per line. ZSL has no while: each loop step pops or moves on, at most 2n
const EDT: ZslShader = zsl!(
    push E { lines: u32, n: u32, ils: u32, ies: u32, ols: u32, oes: u32, last: u32, res: f32 }
    @workgroup_size(64)
    kernel edt(fin: device buffer<f32>, fout: device mut buffer<f32>, vb: device mut buffer<f32>, zb: device mut buffer<f32>, e: E, id: global_id) {
        let i = id.x
        if i < e.lines {
            let L: u32 = e.lines
            let ib: u32 = i * e.ils
            let k: i32 = 0 - 1
            let q: u32 = 0
            for step in 0..(2 * e.n + 2) {
                if q < e.n {
                    let fq: f32 = fin[ib + q * e.ies]
                    let qf: f32 = f32(q)
                    if fq < 0.0 {
                        q = q + 1
                    } else {
                        if k < 0 {
                            k = 0
                            vb[i] = qf
                            zb[i] = 0.0 - 3.0e38
                            zb[L + i] = 3.0e38
                            q = q + 1
                        } else {
                            let ku: u32 = u32(k)
                            let vk: f32 = vb[ku * L + i]
                            let fv: f32 = fin[ib + u32(vk) * e.ies]
                            let s: f32 = ((fq + qf * qf) - (fv + vk * vk)) / (2.0 * qf - 2.0 * vk)
                            if s <= zb[ku * L + i] {
                                k = k - 1
                            } else {
                                k = k + 1
                                vb[(ku + 1) * L + i] = qf
                                zb[(ku + 1) * L + i] = s
                                zb[(ku + 2) * L + i] = 3.0e38
                                q = q + 1
                            }
                        }
                    }
                }
            }
            let ob: u32 = i * e.ols
            if k < 0 {
                for j in 0..e.n {
                    fout[ob + j * e.oes] = 0.0 - 1.0
                }
            } else {
                let kk: u32 = 0
                let r: u32 = 0
                for step in 0..(e.n + u32(k) + 2) {
                    if r < e.n {
                        let rf: f32 = f32(r)
                        if kk < u32(k) && zb[(kk + 1) * L + i] < rf {
                            kk = kk + 1
                        } else {
                            let vk: f32 = vb[kk * L + i]
                            let d: f32 = (rf - vk) * (rf - vk) + fin[ib + u32(vk) * e.ies]
                            if e.last == 1 {
                                fout[ob + r * e.oes] = sqrt(d) * e.res
                            } else {
                                fout[ob + r * e.oes] = d
                            }
                            r = r + 1
                        }
                    }
                }
            }
        }
    }
);

fn bytes<T>(s: &[T]) -> &[u8] {
    // SAFETY: plain f32 slices, read as bytes for the upload
    unsafe { from_raw_parts(s.as_ptr() as *const u8, size_of_val(s)) }
}

struct Bufs {
    pipe: PipelineHandle,
    /// input mask, column pass out, row pass out, v, z
    b: [Option<(BufferHandle, u64)>; 5],
}

impl Bufs {
    fn fit(&mut self, g: &Gpu, i: usize, size: u64) -> Option<BufferHandle> {
        if let Some((h, s)) = self.b[i]
            && s >= size
        {
            return Some(h);
        }
        if let Some((h, _)) = self.b[i].take() {
            g.dev.destroy_buffer(h);
        }
        let size = size.max(16).next_power_of_two();
        let h = g
            .dev
            .create_buffer(BufferDesc { size, usage: BufferUsage::STORAGE | BufferUsage::READBACK, memory: MemoryUsage::Upload })
            .ok()?;
        self.b[i] = Some((h, size));
        Some(h)
    }
}

static BUFS: Mutex<Option<Bufs>> = Mutex::new(None);

/// `DistanceField::from_grid(g, occupied_threshold, unknown_is_obstacle).dist` on the GPU; None without one
pub fn distance_field(g: &Grid, occupied_threshold: i8, unknown_is_obstacle: bool) -> Option<Vec<f32>> {
    let gpu = gpu()?;
    let (w, h) = (g.meta.width, g.meta.height);
    if w == 0 || h == 0 {
        return None;
    }
    let mut lock = BUFS.lock().ok()?;
    if lock.is_none() {
        let shader = gpu.dev.create_shader(EDT.spirv_desc().ok()?).ok()?;
        let pipe = gpu.dev.create_compute_pipeline(ComputePipelineDesc { shader, entry: "main", block: [64, 1, 1] }).ok()?;
        *lock = Some(Bufs { pipe, b: [None; 5] });
    }
    let bufs = lock.as_mut()?;
    let cells = u64::from(w) * u64::from(h);
    let mask: Vec<f32> = g
        .data
        .iter()
        .map(|&v| if v >= occupied_threshold || (unknown_is_obstacle && v == UNKNOWN) { 0.0 } else { -1.0 })
        .collect();
    let fin = bufs.fit(gpu, 0, cells * 4)?;
    let cols = bufs.fit(gpu, 1, cells * 4)?;
    let out = bufs.fit(gpu, 2, cells * 4)?;
    let scratch = (u64::from(w) * u64::from(h + 1)).max(u64::from(h) * u64::from(w + 1)) * 4;
    let vb = bufs.fit(gpu, 3, scratch)?;
    let zb = bufs.fit(gpu, 4, scratch)?;
    gpu.dev.write_buffer(fin, 0, bytes(&mask)).ok()?;
    let pass = |src: BufferHandle, dst: BufferHandle, lines: u32, n: u32, ils: u32, ies: u32, ols: u32, last: u32| {
        gpu.dev.dispatch(
            bufs.pipe,
            Bindings {
                buffers: &[src.index(), dst.index(), vb.index(), zb.index()],
                scalars: &[
                    Scalar::U32(lines),
                    Scalar::U32(n),
                    Scalar::U32(ils),
                    Scalar::U32(ies),
                    Scalar::U32(ols),
                    Scalar::U32(1),
                    Scalar::U32(last),
                    Scalar::F32(g.meta.resolution as f32),
                ],
                textures: &[],
                images: &[],
            },
            [lines.div_ceil(64), 1, 1],
        )
    };
    // columns: line x, element y at y * w + x, out column-major at x * h + y
    pass(fin, cols, w, h, 1, w, h, 0).ok()?;
    // rows: line y, element x at x * h + y, out row-major at y * w + x
    pass(cols, out, h, w, 1, h, w, 1).ok()?;
    let b = gpu.dev.read_buffer(out, 0, cells * 4).ok()?;
    Some(
        b.chunks_exact(4)
            .map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .map(|d| if d < 0.0 { f32::INFINITY } else { d })
            .collect(),
    )
}

#[cfg(test)]
mod tests {
    use tb4_core::{Cell, DistanceField, GridMeta};

    use super::*;

    fn check(g: &Grid, thr: i8, unknown: bool) {
        let Some(gpu) = distance_field(g, thr, unknown) else {
            eprintln!("no Vulkan GPU, skipped");
            return;
        };
        let cpu = DistanceField::from_grid_threads(g, thr, unknown, 1);
        assert_eq!(gpu.len(), cpu.dist.len());
        for (i, (a, b)) in gpu.iter().zip(&cpu.dist).enumerate() {
            assert!(a == b || (a - b).abs() <= 1e-5 * b.max(1.0), "cell {i}: gpu {a} cpu {b}");
        }
    }

    #[test]
    fn the_gpu_transform_is_the_cpu_one() {
        let meta = GridMeta { width: 333, height: 217, resolution: 0.05, origin_x: -3.0, origin_y: 2.0 };
        let mut g = Grid::filled(meta, 0);
        // walls, a pillar, scattered points and an unknown band
        let mut seed = 12345u32;
        for y in 0..217u32 {
            for x in 0..333u32 {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let v = if x == 0 || y == 0 || x == 332 || y == 216 || ((100..120).contains(&x) && (50..90).contains(&y)) {
                    100
                } else if (200..210).contains(&x) {
                    -1
                } else if seed >> 24 == 7 {
                    100
                } else {
                    0
                };
                g.set(Cell { x, y }, v);
            }
        }
        check(&g, 65, false);
        check(&g, 65, true);
        // no obstacle at all: everything infinite
        check(&Grid::filled(meta, 0), 65, false);
        // one obstacle cell
        let mut one = Grid::filled(meta, 0);
        one.set(Cell { x: 5, y: 200 }, 100);
        check(&one, 65, false);
    }
}
