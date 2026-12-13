//! One Vulkan GPU per process, shared by its kernels (MPPI samples). TB4_NO_GPU=1 keeps everything on the CPU.
//! The distance transform stays on the CPU: exact on the GPU it took 15 ms on the laptop's Vega 6 against 5 ms
//! on 8 CPU threads (690 x 521 live map)

use std::sync::OnceLock;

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
