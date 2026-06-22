//! EPICS IOC integration: the `ADKinetixConfig` startup command.
//!
//! Mirrors the C++ `ADKinetixConfig(deviceIndex, portName, maxSizeX, maxSizeY,
//! dataType, maxBuffers, maxMemory, priority, stackSize)` iocsh function. It
//! opens the camera backend, builds the driver + acquisition task via
//! [`create_ad_kinetix`], registers the asyn port, and wires the driver into
//! the plugin manager so downstream NDPlugins can attach.
//!
//! Backend selection is by cargo feature: with `pvcam`, the real SDK backend is
//! used; otherwise the always-available simulation backend.

use std::sync::{Arc, Mutex, OnceLock};

use ad_core_rs::ioc::GenericDriverContext;
use ad_core_rs::plugin::channel::NDArrayOutput;
use ad_plugins_rs::ioc::AdIoc;
use epics_base_rs::server::iocsh::registry::{
    ArgDesc, ArgType, ArgValue, CommandContext, CommandDef, CommandOutcome,
};

use crate::backend::CameraBackend;
use crate::driver::{KinetixRuntime, create_ad_kinetix};

/// Process-lifetime store keeping each detector's runtime (actor + acquisition
/// task + backend) alive for the duration of the IOC.
fn runtime_store() -> &'static Mutex<Vec<KinetixRuntime>> {
    static STORE: OnceLock<Mutex<Vec<KinetixRuntime>>> = OnceLock::new();
    STORE.get_or_init(|| Mutex::new(Vec::new()))
}

fn arg_int(args: &[ArgValue], i: usize) -> Option<i64> {
    match args.get(i) {
        Some(ArgValue::Int(n)) => Some(*n),
        _ => None,
    }
}

fn arg_str(args: &[ArgValue], i: usize) -> Option<String> {
    match args.get(i) {
        Some(ArgValue::String(s)) if !s.is_empty() => Some(s.clone()),
        _ => None,
    }
}

/// Open the configured camera backend. Real SDK under `pvcam`, simulation
/// otherwise.
#[cfg(feature = "pvcam")]
fn open_backend(
    device_index: i32,
    _max_x: u16,
    _max_y: u16,
) -> Result<Arc<dyn CameraBackend>, String> {
    let cam = crate::backend::pvcam::PvcamCamera::open(device_index).map_err(|e| e.to_string())?;
    Ok(Arc::new(cam))
}

#[cfg(not(feature = "pvcam"))]
fn open_backend(
    device_index: i32,
    max_x: u16,
    max_y: u16,
) -> Result<Arc<dyn CameraBackend>, String> {
    let cam = crate::backend::sim::SimCamera::open(device_index, max_x, max_y)
        .map_err(|e| e.to_string())?;
    Ok(Arc::new(cam))
}

/// Register the `ADKinetixConfig` startup command on an [`AdIoc`].
pub fn register(ioc: &mut AdIoc) {
    let mgr = ioc.mgr().clone();
    let trace = ioc.trace().clone();

    let arg_defs = vec![
        ArgDesc {
            name: "deviceIndex",
            arg_type: ArgType::Int,
            optional: false,
        },
        ArgDesc {
            name: "portName",
            arg_type: ArgType::String,
            optional: false,
        },
        ArgDesc {
            name: "maxSizeX",
            arg_type: ArgType::Int,
            optional: true,
        },
        ArgDesc {
            name: "maxSizeY",
            arg_type: ArgType::Int,
            optional: true,
        },
        ArgDesc {
            name: "dataType",
            arg_type: ArgType::Int,
            optional: true,
        },
        ArgDesc {
            name: "maxBuffers",
            arg_type: ArgType::Int,
            optional: true,
        },
        ArgDesc {
            name: "maxMemory",
            arg_type: ArgType::Int,
            optional: true,
        },
        ArgDesc {
            name: "priority",
            arg_type: ArgType::Int,
            optional: true,
        },
        ArgDesc {
            name: "stackSize",
            arg_type: ArgType::Int,
            optional: true,
        },
    ];

    ioc.register_startup_command(CommandDef::new(
        "ADKinetixConfig",
        arg_defs,
        "ADKinetixConfig deviceIndex portName [maxSizeX] [maxSizeY] [dataType] \
         [maxBuffers] [maxMemory] [priority] [stackSize]",
        move |args: &[ArgValue], _ctx: &CommandContext| {
            let device_index = arg_int(args, 0).unwrap_or(0) as i32;
            let port_name =
                arg_str(args, 1).ok_or_else(|| "ADKinetixConfig: portName required".to_string())?;

            // Kinetix sensor is 3200×3200; used as defaults / pool sizing.
            let max_size_x = arg_int(args, 2).filter(|&v| v > 0).unwrap_or(3200) as i32;
            let max_size_y = arg_int(args, 3).filter(|&v| v > 0).unwrap_or(3200) as i32;
            // dataType (arg 4) and maxBuffers (arg 5) are not used: the data type
            // is derived from the selected readout mode, and the pool is bounded
            // by memory rather than a fixed buffer count.
            let max_memory = match arg_int(args, 6) {
                Some(v) if v > 0 => v as usize,
                _ => 1usize << 30, // 1 GiB default
            };

            if asyn_rs::asyn_record::get_port(&port_name).is_some() {
                println!("ADKinetixConfig: port={port_name} already configured, skipping");
                return Ok(CommandOutcome::Continue);
            }

            let backend = open_backend(device_index, max_size_x as u16, max_size_y as u16)?;

            let runtime = create_ad_kinetix(
                &port_name,
                max_size_x,
                max_size_y,
                max_memory,
                backend,
                NDArrayOutput::new(),
            )
            .map_err(|e| format!("ADKinetixConfig: driver init failed: {e}"))?;

            // Make the asyn port reachable by @asyn() device support.
            asyn_rs::asyn_record::register_port(
                &port_name,
                runtime.port_handle().clone(),
                trace.clone(),
            );

            // Expose the driver's pool + array output to the plugin manager so
            // NDPlugin configure commands can attach downstream.
            mgr.set_driver(Arc::new(GenericDriverContext::new(
                runtime.pool().clone(),
                runtime.array_output().clone(),
                &port_name,
                mgr.wiring(),
            )));

            // Keep the runtime (actor + acquisition task + backend) alive.
            runtime_store().lock().unwrap().push(runtime);

            println!("ADKinetixConfig: port={port_name} device={device_index}");
            Ok(CommandOutcome::Continue)
        },
    ));
}
