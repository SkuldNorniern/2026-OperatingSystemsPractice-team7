//! One Vulkan GPU per process, shared by every kernel (MPPI samples, distance transforms). TB4_NO_GPU=1 keeps
//! everything on the CPU.

mod edt;

use std::sync::OnceLock;

pub use edt::distance_field;
pub use zengpu;
use zengpu::{AdapterRequest, DeviceRequest, GpuDevice, GpuInstance, VulkanInstance};

pub struct Gpu {
    pub dev: Box<dyn GpuDevice>,
    pub name: String,
}

/// the first Vulkan GPU, opened on the first call; None without one
pub fn gpu() -> Option<&'static Gpu> {
    static GPU: OnceLock<Option<Gpu>> = OnceLock::new();
    GPU.get_or_init(|| {
        if std::env::var("TB4_NO_GPU").is_ok_and(|v| v != "0") {
            return None;
        }
        let inst = VulkanInstance::new().ok()?;
        let adapter = inst.request_adapter(AdapterRequest::default())?;
        let name = adapter.info().name.clone();
        let dev = adapter.open(DeviceRequest::default()).ok()?;
        Some(Gpu { dev, name })
    })
    .as_ref()
}

/// big `DistanceField::from_grid` calls go to the GPU from now on; the GPU's name, None without one
pub fn install_distance_field() -> Option<&'static str> {
    let g = gpu()?;
    tb4_core::dist::set_gpu_transform(distance_field);
    Some(&g.name)
}
