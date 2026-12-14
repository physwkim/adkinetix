//! The `ADKinetix` driver: parameter wiring + `write_int32`/`write_float64`.
//!
//! All parameter access here runs with exclusive `&mut self` inside the port
//! actor, so it never races the acquisition task (which only reaches the
//! parameter table through `PortHandle` RPC). This is the structural reason the
//! C++ lock/unlock bugs cannot recur.

use std::sync::Arc;

use asyn_rs::error::AsynResult;
use asyn_rs::port::{InterfaceMask, PortDriver, PortDriverBase};
use asyn_rs::port_handle::PortHandle;
use asyn_rs::registry::PortClaim;
use asyn_rs::runtime::config::RuntimeConfig;
use asyn_rs::runtime::port::{PortRuntimeHandle, create_port_runtime};
use asyn_rs::user::AsynUser;

use ad_core_rs::driver::{ADDriver, ADDriverBase};
use ad_core_rs::ndarray_pool::DriverPool;
use ad_core_rs::params::ADBaseParams;
use ad_core_rs::plugin::channel::{ArrayPublisher, NDArrayOutput, NDArraySender};
use ad_core_rs::plugin::runtime::ASYN_CANBLOCK;
use ad_core_rs::runtime as rt;

use crate::backend::CameraBackend;
use crate::params::KinetixParams;
use crate::task::{
    AcqCommand, AcquisitionContext, TemperatureMonitorContext, start_acquisition_task,
    start_temperature_monitor,
};
use crate::types::{ModeInfo, ModeSelection, compute_mode_info};

/// Default per-frame wait timeout in milliseconds (`KINETIX_WAIT_FOR_FRAME_TO`).
const DEFAULT_WAIT_FOR_FRAME_MS: i32 = 5000;

pub struct ADKinetix {
    pub ad: ADDriverBase,
    pub kx: KinetixParams,
    backend: Arc<dyn CameraBackend>,
    acq_tx: rt::CommandSender<AcqCommand>,
}

impl ADKinetix {
    fn new(
        port_name: &str,
        max_memory: usize,
        backend: Arc<dyn CameraBackend>,
        acq_tx: rt::CommandSender<AcqCommand>,
    ) -> AsynResult<Self> {
        // C++ passes asynEnumMask for both masks, but this port has no
        // `read_enum`, so it declares no interface beyond ADDriver's own.
        let mut ad = ADDriverBase::new(
            port_name,
            1,
            max_memory,
            ASYN_CANBLOCK,
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        )?;
        let kx = KinetixParams::create(&mut ad.port_base)?;

        let params = ad.params;
        let info = backend.info();

        {
            let base = &mut ad.port_base;

            // Identity (C++ constructor: ADManufacturer/ADModel/ADSerialNumber/
            // ADFirmwareVersion/ADSDKVersion).
            base.set_string_param(params.base.manufacturer, 0, info.vendor.clone())?;
            base.set_string_param(params.base.model, 0, info.model.clone())?;
            base.set_string_param(params.base.serial_number, 0, info.serial_number.clone())?;
            base.set_string_param(
                params.base.firmware_version,
                0,
                info.firmware_version.clone(),
            )?;
            base.set_string_param(params.base.sdk_version, 0, info.sdk_version.clone())?;

            base.set_int32_param(kx.comm_interface, 0, info.interface as i32)?;

            // Full-sensor region with 1x1 binning.
            //
            // NOTE: the C++ constructor sets `ADMaxSizeY` to `sensorResX`
            // (ADKinetix.cpp:632) — a copy/paste bug. We set it to `sensorResY`.
            base.set_int32_param(params.max_size_x, 0, info.sensor_res_x as i32)?;
            base.set_int32_param(params.max_size_y, 0, info.sensor_res_y as i32)?;
            base.set_int32_param(params.min_x, 0, 0)?;
            base.set_int32_param(params.min_y, 0, 0)?;
            base.set_int32_param(params.bin_x, 0, 1)?;
            base.set_int32_param(params.bin_y, 0, 1)?;
            base.set_int32_param(params.size_x, 0, info.sensor_res_x as i32)?;
            base.set_int32_param(params.size_y, 0, info.sensor_res_y as i32)?;
            base.set_int32_param(
                params.base.color_mode,
                0,
                ad_core_rs::color::NDColorMode::Mono as i32,
            )?;

            // Default readout-mode selection (port/speed/gain = 0/0/0).
            base.set_int32_param(kx.readout_port_idx, 0, 0)?;
            base.set_int32_param(kx.speed_idx, 0, 0)?;
            base.set_int32_param(kx.gain_idx, 0, 0)?;

            base.set_int32_param(params.base.array_counter, 0, 0)?;
            base.set_int32_param(params.num_images_counter, 0, 0)?;
            base.set_int32_param(kx.stop_acq_on_timeout, 0, 0)?;
            base.set_int32_param(kx.wait_for_frame_timeout, 0, DEFAULT_WAIT_FOR_FRAME_MS)?;
            // Default millisecond exposure resolution (matches the template's
            // PINI default and the crate's prior fixed-ms behaviour). The
            // camera's PARAM_EXP_RES is owned by `acq_setup`, which applies this
            // selection together with the exposure value, so no camera write is
            // needed here.
            base.set_int32_param(
                kx.min_exp_res,
                0,
                crate::types::MinExpRes::Milliseconds as i32,
            )?;
            base.set_int32_param(kx.mode_valid, 0, 0)?;
            base.set_int32_param(kx.expose_out_mode, 0, 0)?;

            // The base constructor seeds ADImageMode/ADNumImages/AcquireTime
            // etc., but not ADTriggerMode or NDArrayCallbacks' wait-for-plugins.
            // Seed them here so the driver has a complete, self-consistent
            // initial state without relying on a database — the acquisition
            // task reads these on every Start.
            base.set_int32_param(
                params.trigger_mode,
                0,
                crate::types::TriggerMode::Internal as i32,
            )?;
            base.set_int32_param(params.base.wait_for_plugins, 0, 0)?;
        }

        let mut driver = Self {
            ad,
            kx,
            backend,
            acq_tx,
        };

        // Apply the default readout mode to hardware and publish its
        // descriptions (C++ selectSpeedTableMode in the constructor).
        let default_sel = ModeSelection {
            port_idx: 0,
            speed_idx: 0,
            gain_idx: 0,
        };
        match driver.backend.select_mode(default_sel) {
            Ok(info) => driver.write_mode_info(&info, true)?,
            Err(e) => driver.report_backend_error(&e)?,
        }

        // Initial post-processing read-back (C++ getPpSettings) and temperature.
        driver.refresh_pp_settings()?;
        if let Ok(temp) = driver.backend.temperature() {
            driver
                .ad
                .port_base
                .set_float64_param(driver.kx.temperature, 0, temp)?;
        }

        // NOTE: deliberately do NOT flush here. Construction runs before any
        // record has subscribed for I/O Intr, so a flush now would deliver to
        // zero subscribers and clear the changed flags — leaving the readbacks
        // blank at iocInit. Leaving the params dirty lets the first
        // post-subscription flush deliver them (matches sim-detector).
        Ok(driver)
    }

    fn current_selection(&self) -> ModeSelection {
        let base = &self.ad.port_base;
        ModeSelection {
            port_idx: base
                .get_int32_param(self.kx.readout_port_idx, 0)
                .unwrap_or(0)
                .max(0) as usize,
            speed_idx: base
                .get_int32_param(self.kx.speed_idx, 0)
                .unwrap_or(0)
                .max(0) as usize,
            gain_idx: base
                .get_int32_param(self.kx.gain_idx, 0)
                .unwrap_or(0)
                .max(0) as usize,
        }
    }

    /// Write the mode description strings / data type / valid flag.
    ///
    /// `set_readout_mode` is true only when the mode is actually being applied
    /// to hardware (`selectSpeedTableMode`); for the read-back-only path
    /// (`updateReadoutPortDesc`) the "Mode: ..." summary string is left alone.
    fn write_mode_info(&mut self, info: &ModeInfo, set_readout_mode: bool) -> AsynResult<()> {
        let base = &mut self.ad.port_base;
        base.set_string_param(self.kx.readout_port_desc, 0, info.port_desc.clone())?;
        base.set_string_param(self.kx.speed_desc, 0, info.speed_desc.clone())?;
        base.set_string_param(self.kx.gain_desc, 0, info.gain_desc.clone())?;
        if set_readout_mode {
            base.set_string_param(self.kx.readout_mode, 0, info.readout_mode.clone())?;
        }
        if info.valid {
            base.set_int32_param(self.ad.params.base.data_type, 0, info.data_type as i32)?;
            base.set_int32_param(self.kx.mode_valid, 0, 1)?;
        } else {
            base.set_int32_param(self.kx.mode_valid, 0, 0)?;
        }
        Ok(())
    }

    /// `updateReadoutPortDesc`: recompute descriptions from the current
    /// indices without touching hardware.
    fn update_readout_port_desc(&mut self) -> AsynResult<()> {
        let sel = self.current_selection();
        let info = compute_mode_info(self.backend.speed_table(), sel);
        self.write_mode_info(&info, false)
    }

    /// `selectSpeedTableMode` triggered by `KINETIX_APPLY_MODE`: apply the
    /// selection to hardware, then publish its descriptions.
    fn apply_readout_mode(&mut self) -> AsynResult<()> {
        let mode_valid = self
            .ad
            .port_base
            .get_int32_param(self.kx.mode_valid, 0)
            .unwrap_or(0);
        if mode_valid != 1 {
            self.ad.port_base.set_string_param(
                self.ad.params.status_message,
                0,
                "Configured readout mode invalid!",
            )?;
            return Ok(());
        }
        let sel = self.current_selection();
        match self.backend.select_mode(sel) {
            Ok(info) => self.write_mode_info(&info, true)?,
            Err(e) => self.report_backend_error(&e)?,
        }
        Ok(())
    }

    /// `getPpSettings`: read every post-processing value from the camera into
    /// its read-back parameter.
    fn refresh_pp_settings(&mut self) -> AsynResult<()> {
        for (param_idx, feat, param) in self.kx.pp_map_full() {
            if let Ok(v) = self.backend.get_pp(feat, param) {
                self.ad.port_base.set_int32_param(param_idx, 0, v as i32)?;
            }
        }
        Ok(())
    }

    /// `reportKinetixError`: surface a backend error on `ADStatusMessage` /
    /// `ADStatus`.
    fn report_backend_error(&mut self, err: &crate::backend::BackendError) -> AsynResult<()> {
        let base = &mut self.ad.port_base;
        base.set_string_param(self.ad.params.status_message, 0, err.message.clone())?;
        base.set_int32_param(
            self.ad.params.status,
            0,
            ad_core_rs::driver::ADStatus::Error as i32,
        )?;
        Ok(())
    }
}

impl PortDriver for ADKinetix {
    fn base(&self) -> &PortDriverBase {
        &self.ad.port_base
    }

    fn base_mut(&mut self) -> &mut PortDriverBase {
        &mut self.ad.port_base
    }

    fn write_int32(&mut self, user: &mut AsynUser, value: i32) -> AsynResult<()> {
        let reason = user.reason;
        let addr = user.addr;

        if reason == self.ad.params.acquire {
            // C++ writeInt32 ADAcquire branch + acquireStart/acquireStop.
            self.ad.set_acquire(value)?;
            if value != 0 {
                self.ad.port_base.set_string_param(
                    self.ad.params.status_message,
                    0,
                    "Acquiring data",
                )?;
                let _ = self.acq_tx.try_send(AcqCommand::Start);
            } else {
                self.ad.port_base.set_string_param(
                    self.ad.params.status_message,
                    0,
                    "Acquisition stopped",
                )?;
                // Unblock the acquisition task's frame wait, then ask it to
                // wind down (C++ acquireStop → pl_exp_abort + flag).
                self.backend.request_abort();
                let _ = self.acq_tx.try_send(AcqCommand::Stop);
            }
        } else if reason == self.kx.apply_readout_mode {
            self.ad.port_base.set_int32_param(reason, addr, value)?;
            self.apply_readout_mode()?;
        } else if reason == self.kx.readout_port_idx
            || reason == self.kx.speed_idx
            || reason == self.kx.gain_idx
        {
            self.ad.port_base.set_int32_param(reason, addr, value)?;
            self.update_readout_port_desc()?;
        } else if reason == self.kx.rst_pp_set {
            self.ad.port_base.set_int32_param(reason, addr, value)?;
            if let Err(e) = self.backend.pp_reset() {
                self.report_backend_error(&e)?;
            }
            self.refresh_pp_settings()?;
        } else if reason == self.kx.fan_speed {
            // C++ writeInt32 KTX_FanSpeed: changing the fan setpoint is refused
            // while acquiring; otherwise apply it to the camera
            // (PARAM_FAN_SPEED_SETPOINT). On refusal the parameter is left
            // unchanged so it keeps reflecting the camera's current setpoint.
            let acquiring = self
                .ad
                .port_base
                .get_int32_param(self.ad.params.acquire, 0)
                .unwrap_or(0);
            if acquiring != 0 {
                self.ad.port_base.set_string_param(
                    self.ad.params.status_message,
                    0,
                    "Changing fan speed while acquiring is not permitted!",
                )?;
            } else {
                self.ad.port_base.set_int32_param(reason, addr, value)?;
                match self.backend.set_fan_speed(value) {
                    Ok(()) => self.ad.port_base.set_string_param(
                        self.ad.params.status_message,
                        0,
                        "Updated fan speed",
                    )?,
                    Err(e) => self.report_backend_error(&e)?,
                }
            }
        } else if let Some((feat, param)) = self.kx.pp_target(reason) {
            // C++ writeInt32 despeckle/PP branches: set, then read back the
            // (possibly clamped) value the camera accepted.
            self.ad.port_base.set_int32_param(reason, addr, value)?;
            if let Err(e) = self.backend.set_pp(feat, param, value as u32) {
                self.report_backend_error(&e)?;
            }
            if let Ok(rb) = self.backend.get_pp(feat, param) {
                self.ad.port_base.set_int32_param(reason, 0, rb as i32)?;
            }
        } else {
            self.ad.port_base.set_int32_param(reason, addr, value)?;
        }

        self.ad.port_base.call_param_callbacks(0)?;
        Ok(())
    }

    fn write_float64(&mut self, user: &mut AsynUser, value: f64) -> AsynResult<()> {
        let reason = user.reason;
        self.ad
            .port_base
            .set_float64_param(reason, user.addr, value)?;

        // C++ writeFloat64 ADAcquireTime branch: keep AcquirePeriod >=
        // AcquireTime.
        if reason == self.ad.params.acquire_time {
            let period = self
                .ad
                .port_base
                .get_float64_param(self.ad.params.acquire_period, 0)
                .unwrap_or(0.0);
            if value > period {
                self.ad
                    .port_base
                    .set_float64_param(self.ad.params.acquire_period, 0, value)?;
            }
        }

        self.ad.port_base.call_param_callbacks(0)?;
        Ok(())
    }
}

impl ADDriver for ADKinetix {
    fn ad_base(&self) -> &ADDriverBase {
        &self.ad
    }

    fn ad_base_mut(&mut self) -> &mut ADDriverBase {
        &mut self.ad
    }
}

/// Handle to a running `ADKinetix` driver + its acquisition task.
pub struct KinetixRuntime {
    pub runtime_handle: PortRuntimeHandle,
    pub ad_params: ADBaseParams,
    pub kx_params: KinetixParams,
    pool: DriverPool,
    array_output: Arc<parking_lot::Mutex<NDArrayOutput>>,
    #[allow(dead_code)]
    task_handle: Option<std::thread::JoinHandle<()>>,
    #[allow(dead_code)]
    temp_task_handle: Option<std::thread::JoinHandle<()>>,
}

impl KinetixRuntime {
    pub fn port_handle(&self) -> &PortHandle {
        self.runtime_handle.port_handle()
    }

    pub fn pool(&self) -> &DriverPool {
        &self.pool
    }

    pub fn array_output(&self) -> &Arc<parking_lot::Mutex<NDArrayOutput>> {
        &self.array_output
    }

    /// Connect a downstream plugin's sender to this detector's output fan-out.
    pub fn connect_downstream(&self, sender: NDArraySender) {
        self.array_output.lock().add(sender);
    }
}

/// Build an `ADKinetix` driver around an already-opened camera backend under
/// `claim` (the port name, held before the driver is built), wire it to the
/// actor runtime, and spawn the acquisition task.
pub fn create_ad_kinetix(
    claim: &PortClaim,
    max_memory: usize,
    backend: Arc<dyn CameraBackend>,
    array_output: NDArrayOutput,
) -> AsynResult<KinetixRuntime> {
    let (acq_tx, acq_rx) = rt::command_channel(16);

    let driver = ADKinetix::new(claim.name(), max_memory, backend.clone(), acq_tx)?;

    let ad_params = driver.ad.params;
    let kx_params = driver.kx;
    let pool = driver.ad.pool.clone();

    let (runtime_handle, _actor_jh) = create_port_runtime(claim, driver, RuntimeConfig::default())?;

    let shared_output = Arc::new(parking_lot::Mutex::new(array_output));

    // Periodic sensor-temperature monitor (C++ monitorThread). Shares the
    // camera backend with the acquisition task; clone before the latter moves it.
    let temp_task_handle = start_temperature_monitor(TemperatureMonitorContext {
        port_handle: runtime_handle.port_handle().clone(),
        backend: backend.clone(),
        temperature_param: kx_params.temperature,
        acquire_param: ad_params.acquire,
    });

    let task_handle = start_acquisition_task(AcquisitionContext {
        acq_rx,
        port_handle: runtime_handle.port_handle().clone(),
        publisher: ArrayPublisher::new(shared_output.clone()),
        backend,
        ad: ad_params,
        kx: kx_params,
        pool: pool.clone(),
    });

    Ok(KinetixRuntime {
        runtime_handle,
        ad_params,
        kx_params,
        pool,
        array_output: shared_output,
        task_handle: Some(task_handle),
        temp_task_handle: Some(temp_task_handle),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::sim::SimCamera;
    use ad_core_rs::driver::ImageMode;
    use ad_core_rs::plugin::channel::NDArrayOutput;
    use asyn_rs::registry::claim_port;
    use std::time::Duration;

    fn make(port: &str) -> KinetixRuntime {
        let backend = Arc::new(SimCamera::open(0, 128, 96).unwrap());
        create_ad_kinetix(
            &claim_port(port).unwrap(),
            10_000_000,
            backend,
            NDArrayOutput::new(),
        )
        .unwrap()
    }

    #[test]
    fn constructor_sets_identity_and_size() {
        let rt = make("KX_ID");
        let h = rt.port_handle();
        assert_eq!(
            h.read_int32_blocking(rt.ad_params.max_size_x, 0).unwrap(),
            128
        );
        // Fix vs C++: MAX_SIZE_Y is the real sensor Y, not a copy of X.
        assert_eq!(
            h.read_int32_blocking(rt.ad_params.max_size_y, 0).unwrap(),
            96
        );
    }

    #[test]
    fn constructor_applies_default_mode_16bit() {
        let rt = make("KX_MODE");
        let h = rt.port_handle();
        // Default port 0 is 16-bit → DATA_TYPE = UInt16 (ordinal 3), valid = 1.
        assert_eq!(
            h.read_int32_blocking(rt.ad_params.base.data_type, 0)
                .unwrap(),
            3
        );
        assert_eq!(
            h.read_int32_blocking(rt.kx_params.mode_valid, 0).unwrap(),
            1
        );
    }

    #[test]
    fn changing_port_to_8bit_updates_data_type_after_apply() {
        let rt = make("KX_APPLY");
        let h = rt.port_handle();
        // Select port 1 (8-bit) and apply.
        h.write_int32_blocking(rt.kx_params.readout_port_idx, 0, 1)
            .unwrap();
        // After index change, read-back marks mode valid and updates data type.
        assert_eq!(
            h.read_int32_blocking(rt.ad_params.base.data_type, 0)
                .unwrap(),
            1
        );
        h.write_int32_blocking(rt.kx_params.apply_readout_mode, 0, 1)
            .unwrap();
        assert_eq!(
            h.read_int32_blocking(rt.ad_params.base.data_type, 0)
                .unwrap(),
            1
        );
    }

    #[test]
    fn acquire_time_bumps_period() {
        let rt = make("KX_TIME");
        let h = rt.port_handle();
        h.write_float64_blocking(rt.ad_params.acquire_period, 0, 0.01)
            .unwrap();
        h.write_float64_blocking(rt.ad_params.acquire_time, 0, 0.5)
            .unwrap();
        let period = h
            .read_float64_blocking(rt.ad_params.acquire_period, 0)
            .unwrap();
        assert!(
            (period - 0.5).abs() < 1e-9,
            "period should track longer exposure"
        );
    }

    #[test]
    fn pp_enable_writeback_clamps() {
        let rt = make("KX_PP");
        let h = rt.port_handle();
        // Enable is 0/1; writing 5 reads back clamped to 1.
        h.write_int32_blocking(rt.kx_params.des_brt_low_enable, 0, 5)
            .unwrap();
        assert_eq!(
            h.read_int32_blocking(rt.kx_params.des_brt_low_enable, 0)
                .unwrap(),
            1
        );
    }

    #[test]
    fn temperature_is_populated() {
        let rt = make("KX_TEMP");
        let h = rt.port_handle();
        assert_eq!(
            h.read_float64_blocking(rt.kx_params.temperature, 0)
                .unwrap(),
            -15.0
        );
    }

    #[test]
    fn fan_speed_write_applies_when_idle() {
        let sim = Arc::new(SimCamera::open(0, 64, 48).unwrap());
        let rt = create_ad_kinetix(
            &claim_port("KX_FAN").unwrap(),
            10_000_000,
            sim.clone(),
            NDArrayOutput::new(),
        )
        .unwrap();
        let h = rt.port_handle();
        h.write_int32_blocking(rt.kx_params.fan_speed, 0, 2)
            .unwrap();
        // Param holds the new setpoint and the backend received it.
        assert_eq!(h.read_int32_blocking(rt.kx_params.fan_speed, 0).unwrap(), 2);
        assert_eq!(
            sim.fan_speed(),
            2,
            "fan-speed write must reach the backend when idle"
        );
    }

    #[test]
    fn fan_speed_write_refused_while_acquiring() {
        let sim = Arc::new(SimCamera::open(0, 16, 16).unwrap());
        let rt = create_ad_kinetix(
            &claim_port("KX_FANACQ").unwrap(),
            50_000_000,
            sim.clone(),
            NDArrayOutput::new(),
        )
        .unwrap();
        let h = rt.port_handle();
        // Baseline fan speed applied while idle.
        h.write_int32_blocking(rt.kx_params.fan_speed, 0, 1)
            .unwrap();
        assert_eq!(sim.fan_speed(), 1);

        // Long continuous acquisition so it stays acquiring across the write.
        h.write_int32_blocking(rt.ad_params.image_mode, 0, ImageMode::Continuous as i32)
            .unwrap();
        h.write_float64_blocking(rt.ad_params.acquire_time, 0, 10.0)
            .unwrap();
        h.write_int32_blocking(rt.ad_params.acquire, 0, 1).unwrap();
        std::thread::sleep(Duration::from_millis(80));

        // Attempt to change the fan speed while acquiring — must be refused:
        // neither the backend nor the (camera-reflecting) param changes.
        h.write_int32_blocking(rt.kx_params.fan_speed, 0, 3)
            .unwrap();
        assert_eq!(
            sim.fan_speed(),
            1,
            "fan speed must not reach the backend while acquiring"
        );
        assert_eq!(
            h.read_int32_blocking(rt.kx_params.fan_speed, 0).unwrap(),
            1,
            "refused fan-speed param must keep reflecting the camera setpoint"
        );

        // Stop so the acquisition task winds down before the runtime drops.
        h.write_int32_blocking(rt.ad_params.acquire, 0, 0).unwrap();
        std::thread::sleep(Duration::from_millis(100));
    }
}
