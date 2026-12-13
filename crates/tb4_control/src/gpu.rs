//! MPPI samples on the GPU (ZenGPU, ZSL kernels, Vulkan): the same cost as `Ctx::sample` in f32, one thread per
//! sample. The weighted mean runs there too, so the n x h controls never come back to the CPU.

use std::mem::size_of_val;
use std::slice::from_raw_parts;

use zengpu::{
    AdapterRequest, Bindings, BufferDesc, BufferHandle, BufferUsage, ComputePipelineDesc, DeviceRequest, GpuDevice,
    GpuInstance, MemoryUsage, PipelineHandle, Scalar, VulkanInstance, ZslShader, zsl,
};

use crate::model::Control;

type Device = Box<dyn GpuDevice>;

/// floats per window point in the path buffer: x, y, aim x, aim y, arc length
pub(crate) const PATH_STRIDE: usize = 5;
/// prm buffer: the kernel reads these indices
pub(crate) const PRM_LEN: usize = 49;

// prm: 0 x0, 1 y0, 2 yaw0, 3 v0, 4 w0, 5 dt, 6 noise_v, 7 noise_w, 8 v_lo, 9 v_hi, 10 vx_min, 11 vx_max, 12 wz_max,
// 13 dv, 14 dw, 15 inv_dv, 16 inv_dw, 17 collide_r, 18 r_infl, 19 inflation, 20 follow x, 21 follow y, 22 s_follow,
// 23 goal x, 24 goal y, 25 goal yaw, 26 path_active, 27 angle_active, 28 goal_active, 29 heading_active, 30 has_df,
// 31 df res, 32 df origin x, 33 df origin y, 34 path_distance_weight, 35 path_angle_weight, 36 goal_weight,
// 37 goal_heading_weight, 38 obstacle_weight, 39 smoothness_weight, 40 twirl_weight, 41 prefer_forward_weight,
// 42 path_follow_weight, 43 collision_cost, 44 deadband_v, 45 deadband_w, 46 deadband cost, 47 safe steps,
// 48 late_collision_cost. alive: 1 driving, 0 collided, 2 ended by a late hit
const ROLLOUT: ZslShader = zsl!(
    push P { n: u32, h: u32, gw: u32, gh: u32, m: u32, seed: u32 }
    @workgroup_size(64)
    kernel rollout(
        prm: device buffer<f32>,
        u: device buffer<f32>,
        df: device buffer<f32>,
        path: device buffer<f32>,
        ctrl: device mut buffer<f32>,
        cost: device mut buffer<f32>,
        col: device mut buffer<u32>,
        p: P,
        id: global_id,
    ) {
        let k = id.x
        if k < p.n {
            let x: f32 = prm[0]
            let y: f32 = prm[1]
            let yaw: f32 = prm[2]
            let pv: f32 = prm[3]
            let pw: f32 = prm[4]
            let dt: f32 = prm[5]
            let pd: f32 = 0.0
            let ang: f32 = 0.0
            let gd: f32 = 0.0
            let gh: f32 = 0.0
            let obs: f32 = 0.0
            let sm: f32 = 0.0
            let tw: f32 = 0.0
            let bk: f32 = 0.0
            let vabs: f32 = 0.0
            let wabs: f32 = 0.0
            let alive: u32 = 1
            let late: f32 = 0.0
            let base: u32 = k * p.h * 2
            for t in 0..p.h {
                let wv: f32 = u[t * 2]
                let ww: f32 = u[t * 2 + 1]
                if alive == 1 {
                    if k != 0 {
                        let s: u32 = (k * 2654435761 + t * 2246822519 + p.seed) * 747796405 + 2891336453
                        let a: u32 = ((s >> ((s >> 28) + 4)) ^ s) * 277803737
                        a = (a >> 22) ^ a
                        let s2: u32 = (a + 1013904223) * 747796405 + 2891336453
                        let b: u32 = ((s2 >> ((s2 >> 28) + 4)) ^ s2) * 277803737
                        b = (b >> 22) ^ b
                        let u1: f32 = (f32(a >> 8) + 0.5) / 16777216.0
                        let u2: f32 = f32(b >> 8) / 16777216.0
                        let r: f32 = sqrt(0.0 - 2.0 * log(u1))
                        wv = wv + prm[6] * r * cos(6.2831855 * u2)
                        ww = ww + prm[7] * r * sin(6.2831855 * u2)
                    }
                    let cv: f32 = clamp(clamp(wv, prm[8], prm[9]), pv - prm[13], pv + prm[13])
                    cv = clamp(cv, prm[10], prm[11])
                    let cw: f32 = clamp(clamp(ww, 0.0 - prm[12], prm[12]), pw - prm[14], pw + prm[14])
                    cw = clamp(cw, 0.0 - prm[12], prm[12])
                    ctrl[base + t * 2] = wv
                    ctrl[base + t * 2 + 1] = ww
                    let hy: f32 = yaw + 0.5 * cw * dt
                    x = x + cv * cos(hy) * dt
                    y = y + cv * sin(hy) * dt
                    yaw = yaw + cw * dt
                    yaw = yaw - 6.2831855 * floor((yaw + 3.1415927) / 6.2831855)
                    let dvn: f32 = (cv - pv) * prm[15]
                    let dwn: f32 = (cw - pw) * prm[16]
                    sm = sm + dvn * dvn + dwn * dwn
                    tw = tw + abs(cw)
                    vabs = vabs + abs(cv)
                    wabs = wabs + abs(cw)
                    bk = bk + max(0.0 - cv, 0.0)
                    pv = cv
                    pw = cw
                    if prm[30] > 0.5 {
                        let gx: f32 = floor((x - prm[32]) / prm[31])
                        let gy: f32 = floor((y - prm[33]) / prm[31])
                        let clr: f32 = 0.0
                        if gx >= 0.0 && gy >= 0.0 && gx < f32(p.gw) && gy < f32(p.gh) {
                            clr = df[u32(gy) * p.gw + u32(gx)]
                        }
                        if clr < prm[17] {
                            alive = 2
                            if f32(t) < prm[47] {
                                alive = 0
                            }
                            late = f32(p.h - t) / f32(p.h)
                        } else {
                            if clr < prm[18] {
                                let e: f32 = (prm[18] - clr) / prm[19]
                                obs = obs + e * e
                            }
                        }
                    }
                    if alive == 1 {
                        let ax: f32 = prm[20]
                        let ay: f32 = prm[21]
                        if prm[26] > 0.5 {
                            let best: f32 = 3.0e38
                            let bj: u32 = 0
                            for j in 0..p.m {
                                let qx: f32 = path[j * 5] - x
                                let qy: f32 = path[j * 5 + 1] - y
                                let d2: f32 = qx * qx + qy * qy
                                if d2 < best {
                                    best = d2
                                    bj = j
                                }
                            }
                            pd = pd + sqrt(best)
                            ax = path[bj * 5 + 2]
                            ay = path[bj * 5 + 3]
                        }
                        if prm[27] > 0.5 {
                            let dx: f32 = ax - x
                            let dy: f32 = ay - y
                            if dx * dx + dy * dy > 0.0025 {
                                let e: f32 = atan2(dy, dx) - yaw
                                e = e - 6.2831855 * floor((e + 3.1415927) / 6.2831855)
                                ang = ang + abs(e)
                            }
                        }
                        if prm[28] > 0.5 {
                            gd = gd + sqrt((x - prm[23]) * (x - prm[23]) + (y - prm[24]) * (y - prm[24]))
                        }
                        if prm[29] > 0.5 {
                            let e: f32 = yaw - prm[25]
                            e = e - 6.2831855 * floor((e + 3.1415927) / 6.2831855)
                            gh = gh + abs(e)
                        }
                    }
                } else {
                    ctrl[base + t * 2] = wv
                    ctrl[base + t * 2 + 1] = ww
                }
            }
            if alive == 0 {
                cost[k] = prm[43]
                col[k] = 1
            } else {
                let fl: f32 = 0.0
                if prm[26] > 0.5 {
                    fl = sqrt((x - prm[20]) * (x - prm[20]) + (y - prm[21]) * (y - prm[21]))
                } else {
                    let best: f32 = 3.0e38
                    let bj: u32 = 0
                    for j in 0..p.m {
                        let qx: f32 = path[j * 5] - x
                        let qy: f32 = path[j * 5 + 1] - y
                        let d2: f32 = qx * qx + qy * qy
                        if d2 < best {
                            best = d2
                            bj = j
                        }
                    }
                    fl = max(prm[22] - path[bj * 5 + 4], 0.0)
                }
                let nh: f32 = f32(p.h)
                let stage: f32 = prm[34] * pd + prm[35] * ang + prm[36] * gd + prm[37] * gh + prm[38] * obs + prm[39] * sm + prm[40] * tw + prm[41] * bk
                let dead: f32 = 0.0
                let mv: f32 = vabs / nh
                let mw: f32 = wabs / nh
                if prm[44] > 0.0 && mv > 0.0 && mv < prm[44] {
                    dead = dead + prm[46]
                }
                if prm[45] > 0.0 && mw > 0.0 && mw < prm[45] {
                    dead = dead + prm[46]
                }
                let lc: f32 = 0.0
                if late > 0.0 {
                    lc = prm[48] * late
                }
                cost[k] = stage / nh + prm[42] * fl + dead + lc
                col[k] = 0
            }
        }
    }
);

/// samples per partial sum of the weighted mean
const CHUNK: u32 = 64;

/// weighted controls summed over one chunk of CHUNK samples, one thread per (chunk, step, v or w); the CPU adds
/// the chunks. One thread per (step, v or w) over all samples left the GPU mostly idle (240 threads)
const WSUM: ZslShader = zsl!(
    push Q { n: u32, h: u32 }
    @workgroup_size(64)
    kernel wsum(ctrl: device buffer<f32>, wts: device buffer<f32>, out: device mut buffer<f32>, q: Q, id: global_id) {
        let h2: u32 = q.h * 2
        let chunks: u32 = (q.n + 63) / 64
        let g = id.x
        if g < h2 * chunks {
            let c: u32 = g / h2
            let i: u32 = g - c * h2
            let acc: f32 = 0.0
            let end: u32 = min(c * 64 + 64, q.n)
            for k in c * 64..end {
                let w: f32 = wts[k]
                if w > 0.0 {
                    acc = acc + w * ctrl[k * h2 + i]
                }
            }
            out[g] = acc
        }
    }
);

fn bytes<T>(s: &[T]) -> &[u8] {
    // SAFETY: plain f32 / u32 slices, read as bytes for the upload
    unsafe { from_raw_parts(s.as_ptr() as *const u8, size_of_val(s)) }
}

fn f32s(b: &[u8]) -> impl Iterator<Item = f32> + '_ {
    b.chunks_exact(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]]))
}

/// one buffer that grows when a call needs more
struct Buf {
    h: Option<BufferHandle>,
    size: u64,
}

impl Buf {
    const fn new() -> Self {
        Self { h: None, size: 0 }
    }

    fn fit(&mut self, dev: &Device, size: u64) -> zengpu::Result<BufferHandle> {
        let size = size.max(16);
        if let Some(h) = self.h
            && self.size >= size
        {
            return Ok(h);
        }
        if let Some(h) = self.h.take() {
            dev.destroy_buffer(h);
        }
        let size = size.next_power_of_two();
        let h = dev.create_buffer(BufferDesc {
            size,
            usage: BufferUsage::STORAGE | BufferUsage::READBACK,
            memory: MemoryUsage::Upload,
        })?;
        self.h = Some(h);
        self.size = size;
        Ok(h)
    }
}

/// what one rollout call needs besides the field
pub(crate) struct RolloutIn<'a> {
    pub prm: &'a [f32; PRM_LEN],
    pub u: &'a [f32],
    pub path: &'a [f32],
    pub n: u32,
    pub h: u32,
    pub seed: u32,
}

pub(crate) struct GpuRollouts {
    dev: Device,
    rollout: PipelineHandle,
    wsum: PipelineHandle,
    name: String,
    prm: Buf,
    u: Buf,
    df: Buf,
    path: Buf,
    ctrl: Buf,
    cost: Buf,
    col: Buf,
    wts: Buf,
    out: Buf,
    /// the uploaded field's size, for the dispatch
    grid: (u32, u32),
    last: (u32, u32),
}

impl std::fmt::Debug for GpuRollouts {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "GpuRollouts({})", self.name)
    }
}

impl GpuRollouts {
    /// the first Vulkan GPU, None without one (no driver, no device, a kernel that does not build)
    pub fn open() -> Option<Self> {
        let inst = VulkanInstance::new().ok()?;
        let adapter = inst.request_adapter(AdapterRequest::default())?;
        let name = adapter.info().name.clone();
        let dev = adapter.open(DeviceRequest::default()).ok()?;
        let pipe = |s: &ZslShader, dev: &Device| {
            let shader = dev.create_shader(s.spirv_desc().ok()?).ok()?;
            dev.create_compute_pipeline(ComputePipelineDesc { shader, entry: "main", block: [64, 1, 1] }).ok()
        };
        let rollout = pipe(&ROLLOUT, &dev)?;
        let wsum = pipe(&WSUM, &dev)?;
        Some(Self {
            dev,
            rollout,
            wsum,
            name,
            prm: Buf::new(),
            u: Buf::new(),
            df: Buf::new(),
            path: Buf::new(),
            ctrl: Buf::new(),
            cost: Buf::new(),
            col: Buf::new(),
            wts: Buf::new(),
            out: Buf::new(),
            grid: (0, 0),
            last: (0, 0),
        })
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// the distance field for the next rollouts (width, height, row-major metres)
    pub fn set_field(&mut self, w: u32, h: u32, dist: &[f32]) -> zengpu::Result<()> {
        let b = self.df.fit(&self.dev, (dist.len() * 4) as u64)?;
        self.dev.write_buffer(b, 0, bytes(dist))?;
        self.grid = (w, h);
        Ok(())
    }

    /// costs and collisions of `n` samples; their controls stay on the GPU for `weighted` and `sequence`
    pub fn rollout(&mut self, r: &RolloutIn<'_>, costs: &mut [f64], collided: &mut [bool]) -> zengpu::Result<()> {
        let (n, h) = (r.n, r.h);
        let dev = &self.dev;
        let prm = self.prm.fit(dev, (PRM_LEN * 4) as u64)?;
        dev.write_buffer(prm, 0, bytes(r.prm))?;
        let u = self.u.fit(dev, (r.u.len() * 4) as u64)?;
        dev.write_buffer(u, 0, bytes(r.u))?;
        let path = self.path.fit(dev, (r.path.len() * 4) as u64)?;
        dev.write_buffer(path, 0, bytes(r.path))?;
        let df = self.df.fit(dev, 16)?;
        let ctrl = self.ctrl.fit(dev, u64::from(n) * u64::from(h) * 8)?;
        let cost = self.cost.fit(dev, u64::from(n) * 4)?;
        let col = self.col.fit(dev, u64::from(n) * 4)?;
        let m = (r.path.len() / PATH_STRIDE) as u32;
        dev.dispatch(
            self.rollout,
            Bindings {
                buffers: &[prm.index(), u.index(), df.index(), path.index(), ctrl.index(), cost.index(), col.index()],
                scalars: &[
                    Scalar::U32(n),
                    Scalar::U32(h),
                    Scalar::U32(self.grid.0.max(1)),
                    Scalar::U32(self.grid.1.max(1)),
                    Scalar::U32(m),
                    Scalar::U32(r.seed),
                ],
                textures: &[],
                images: &[],
            },
            [n.div_ceil(64), 1, 1],
        )?;
        let c = dev.read_buffer(cost, 0, u64::from(n) * 4)?;
        for (o, v) in costs.iter_mut().zip(f32s(&c)) {
            *o = f64::from(v);
        }
        let l = dev.read_buffer(col, 0, u64::from(n) * 4)?;
        for (o, v) in collided.iter_mut().zip(l.chunks_exact(4)) {
            *o = v != [0, 0, 0, 0];
        }
        self.last = (n, h);
        Ok(())
    }

    /// sum over the last rollout's samples of `wts[k]` x their controls
    pub fn weighted(&mut self, wts: &[f32]) -> zengpu::Result<Vec<Control>> {
        let (n, h) = self.last;
        let dev = &self.dev;
        let wb = self.wts.fit(dev, (wts.len() * 4) as u64)?;
        dev.write_buffer(wb, 0, bytes(wts))?;
        let chunks = n.div_ceil(CHUNK);
        let out = self.out.fit(dev, u64::from(chunks) * u64::from(h) * 8)?;
        let ctrl = self.ctrl.fit(dev, u64::from(n) * u64::from(h) * 8)?;
        dev.dispatch(
            self.wsum,
            Bindings {
                buffers: &[ctrl.index(), wb.index(), out.index()],
                scalars: &[Scalar::U32(n), Scalar::U32(h)],
                textures: &[],
                images: &[],
            },
            [(chunks * h * 2).div_ceil(64), 1, 1],
        )?;
        let b = dev.read_buffer(out, 0, u64::from(chunks) * u64::from(h) * 8)?;
        let h2 = (h * 2) as usize;
        let mut v = vec![0.0f32; h2];
        for (j, x) in f32s(&b).enumerate() {
            v[j % h2] += x;
        }
        Ok(v.chunks_exact(2).map(|c| Control::new(f64::from(c[0]), f64::from(c[1]))).collect())
    }

    /// sample `k`'s controls from the last rollout
    pub fn sequence(&mut self, k: usize) -> zengpu::Result<Vec<Control>> {
        let (n, h) = self.last;
        let ctrl = self.ctrl.fit(&self.dev, u64::from(n) * u64::from(h) * 8)?;
        let b = self.dev.read_buffer(ctrl, k as u64 * u64::from(h) * 8, u64::from(h) * 8)?;
        let v: Vec<f32> = f32s(&b).collect();
        Ok(v.chunks_exact(2).map(|c| Control::new(f64::from(c[0]), f64::from(c[1]))).collect())
    }
}

impl Drop for GpuRollouts {
    fn drop(&mut self) {
        for b in [&mut self.prm, &mut self.u, &mut self.df, &mut self.path, &mut self.ctrl, &mut self.cost, &mut self.col, &mut self.wts, &mut self.out] {
            if let Some(h) = b.h.take() {
                self.dev.destroy_buffer(h);
            }
        }
        self.dev.destroy_pipeline(self.rollout);
        self.dev.destroy_pipeline(self.wsum);
    }
}
