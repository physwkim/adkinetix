//! Background acquisition task.
//!
//! ## The lock/unlock fix
//!
//! In the C++ `ADKinetix`, the acquisition thread called `getIntegerParam` /
//! `setIntegerParam` / `callParamCallbacks` / `pNDArrayPool->alloc` /
//! `doCallbacksGenericPointer` with **no asyn lock held** (every `lock()` /
//! `unlock()` in `acquisitionThread` was commented out), racing `writeInt32` /
//! `writeFloat64` which hold the lock.
//!
//! Here the task owns **no** parameter state. It:
//! * reads the configuration once, up front, through [`PortHandle`] RPC
//!   ([`KinetixAcqConfig::read_via_handle`]), which the actor serializes;
//! * writes per-frame read-backs through `set_params_and_notify`, also via the
//!   actor;
//! * touches the camera only through the shared [`CameraBackend`];
//! * touches the NDArray output only through the `Arc`-shared, internally
//!   synchronized [`ArrayPublisher`].
//!
//! There is no shared mutable parameter table and therefore no lock to take or
//! forget — the entire data-race class is gone by construction.
//!
//! Stop is delivered out-of-band: the driver calls
//! [`CameraBackend::request_abort`] (which unblocks the frame wait) and sends
//! [`AcqCommand::Stop`] (which the outer loop consumes), mirroring the C++
//! `acquireStop` → `pl_exp_abort` + event signal.

use std::sync::Arc;
use std::time::Duration;

use asyn_rs::param::ParamValue;
use asyn_rs::port_handle::PortHandle;
use asyn_rs::request::ParamSetValue;

use ad_core_rs::attributes::{NDAttrSource, NDAttrValue, NDAttribute};
use ad_core_rs::color::NDColorMode;
use ad_core_rs::driver::{ADStatus, ImageMode};
use ad_core_rs::ndarray::NDDimension;
use ad_core_rs::ndarray_pool::DriverPool;
use ad_core_rs::params::ADBaseParams;
use ad_core_rs::plugin::channel::ArrayPublisher;
use ad_core_rs::runtime as rt;
use ad_core_rs::timestamp::EpicsTimestamp;

use crate::backend::{AcqConfig, CameraBackend, FrameOutcome};
use crate::params::{KinetixAcqConfig, KinetixParams};

/// Circular buffer depth for `ImageMode::Multiple` (C++ `KINETIX_CIRC_BUFF_SIZE`).
const CIRC_BUFF_FRAMES: u32 = 50;

/// Commands from the driver to the acquisition task.
pub enum AcqCommand {
    Start,
    Stop,
}

/// State handed to the acquisition task thread.
pub(crate) struct AcquisitionContext {
    pub acq_rx: rt::CommandReceiver<AcqCommand>,
    pub port_handle: PortHandle,
    pub publisher: ArrayPublisher,
    pub backend: Arc<dyn CameraBackend>,
    pub ad: ADBaseParams,
    pub kx: KinetixParams,
    /// The driver's pool: frames are allocated from it, and its owner counts
    /// the arrays still queued in plugins.
    pub pool: DriverPool,
}

impl AcquisitionContext {
    /// Drain in-flight arrays (if requested) and return to Idle with
    /// `ADAcquire`/`ADAcquireBusy` cleared. Mirrors the end of the C++
    /// acquisition loop.
    async fn finalize(&self, wait_for_plugins: bool) {
        if wait_for_plugins {
            self.pool
                .owner()
                .queued()
                .wait_until_zero(Duration::from_secs(5));
        }
        let _ = self
            .port_handle
            .set_params_and_notify(
                0,
                vec![
                    ParamSetValue::new(self.ad.status, 0, ParamValue::Int32(ADStatus::Idle as i32)),
                    ParamSetValue::new(self.ad.acquire, 0, ParamValue::Int32(0)),
                    ParamSetValue::new(self.ad.acquire_busy, 0, ParamValue::Int32(0)),
                ],
            )
            .await;
    }

    /// Set a single Int32 parameter via the actor. Returns false if the actor
    /// is gone (IOC shutdown) so the caller can stop without further writeback.
    async fn set_status(&self, status: ADStatus) -> bool {
        self.port_handle
            .set_params_and_notify(
                0,
                vec![ParamSetValue::new(
                    self.ad.status,
                    0,
                    ParamValue::Int32(status as i32),
                )],
            )
            .await
            .is_ok()
    }
}

/// Spawn the acquisition task thread.
pub(crate) fn start_acquisition_task(ctx: AcquisitionContext) -> std::thread::JoinHandle<()> {
    // C++ acquisitionThread: epicsThreadPriorityHigh, epicsThreadStackBig.
    rt::run_thread_named(
        "KinetixAcqTask",
        rt::ThreadPriority::High,
        rt::StackSizeClass::Big,
        move || acquisition_loop_async(ctx),
    )
}

/// Poll interval for the sensor-temperature monitor (C++ `monitorThread`:
/// `epicsThreadSleep(1)`).
const TEMP_POLL_INTERVAL: Duration = Duration::from_secs(1);

/// State handed to the temperature-monitor task.
pub(crate) struct TemperatureMonitorContext {
    pub port_handle: PortHandle,
    pub backend: Arc<dyn CameraBackend>,
    pub temperature_param: usize,
    pub acquire_param: usize,
}

/// Spawn the temperature-monitor task thread.
pub(crate) fn start_temperature_monitor(
    ctx: TemperatureMonitorContext,
) -> std::thread::JoinHandle<()> {
    // C++ monitorThread: epicsThreadPriorityMedium, epicsThreadStackMedium.
    rt::run_thread_named(
        "KinetixTempMonitor",
        rt::ThreadPriority::Medium,
        rt::StackSizeClass::Medium,
        move || temperature_monitor_loop(ctx),
    )
}

/// Periodically read the sensor temperature into `KINETIX_TEMP`, but only while
/// not acquiring — mirrors the C++ `monitorThread`, which polls `PARAM_TEMP`
/// once per second and skips entirely while `acquisitionActive`.
///
/// The C++ coordinated the brief monitor/acquisition overlap with a
/// `pollingTemperature` busy-wait spun on by the acquisition thread. Here the
/// gate is the actor-owned `ADAcquire` flag, read through the serialized
/// [`PortHandle`]: while acquiring, the camera is never touched by this task, so
/// no spin-wait is needed. (For the PVCAM backend, serializing the residual
/// gate→read window against camera setup is part of the unverified backend's
/// hardware bring-up; the simulation backend reads temperature without touching
/// acquisition state.)
async fn temperature_monitor_loop(ctx: TemperatureMonitorContext) {
    loop {
        rt::sleep(TEMP_POLL_INTERVAL).await;

        // Skip only while definitively acquiring (C++ `if (!acquisitionActive)`).
        // An undefined ADAcquire (fresh start, never acquired) or a transient
        // read error falls through to a poll; actor-gone (IOC shutdown) is
        // detected by the `set` below failing.
        if matches!(
            ctx.port_handle.read_int32(ctx.acquire_param, 0).await,
            Ok(v) if v != 0
        ) {
            continue;
        }

        // A transient backend read error is retried on the next tick rather than
        // spamming ADStatusMessage every second.
        let Ok(temp) = ctx.backend.temperature() else {
            continue;
        };

        let ok = ctx
            .port_handle
            .set_params_and_notify(
                0,
                vec![ParamSetValue::new(
                    ctx.temperature_param,
                    0,
                    ParamValue::Float64(temp),
                )],
            )
            .await
            .is_ok();
        if !ok {
            break; // actor gone (IOC shutdown)
        }
    }
}

async fn acquisition_loop_async(mut ctx: AcquisitionContext) {
    loop {
        // Wait for a Start (C++ acquisitionThread: epicsEventWait(startEvent_)).
        match ctx.acq_rx.recv().await {
            Some(AcqCommand::Start) => {}
            Some(AcqCommand::Stop) => continue, // stale stop, ignore
            None => break,                      // command channel closed = shutdown
        }

        run_one_acquisition(&mut ctx).await;
    }
}

/// Run one acquisition session (one Start → stop/finish), then return to Idle.
async fn run_one_acquisition(ctx: &mut AcquisitionContext) {
    let config = match KinetixAcqConfig::read_via_handle(&ctx.port_handle, &ctx.ad, &ctx.kx).await {
        Ok(cfg) => cfg,
        Err(_) => return, // actor gone
    };

    // C++ acquisitionThread: bail out if the selected readout mode is invalid.
    if !config.mode_valid {
        let _ = ctx
            .port_handle
            .set_params_and_notify(
                0,
                vec![
                    ParamSetValue::new(
                        ctx.ad.status_message,
                        0,
                        ParamValue::Octet(
                            "Selected mode invalid! Check readout settings!"
                                .as_bytes()
                                .into(),
                        ),
                    ),
                    ParamSetValue::new(ctx.ad.status, 0, ParamValue::Int32(ADStatus::Error as i32)),
                    ParamSetValue::new(ctx.ad.acquire, 0, ParamValue::Int32(0)),
                    ParamSetValue::new(ctx.ad.acquire_busy, 0, ParamValue::Int32(0)),
                ],
            )
            .await;
        return;
    }

    let acq_cfg = AcqConfig {
        image_mode: config.image_mode,
        region: config.region,
        // Convert the acquire time (seconds) into the selected resolution's
        // unit; the backend sets PARAM_EXP_RES to match (C++
        // `exposureTime * pow(1000, minExpRes)`).
        exposure_units: config.min_exp_res.exposure_units(config.acquire_time),
        min_exp_res: config.min_exp_res,
        trigger: config.trigger,
        expose_out_mode: config.expose_out_mode,
        circ_buffer_frames: CIRC_BUFF_FRAMES,
    };

    let geom = match ctx.backend.acq_setup(&acq_cfg) {
        Ok(g) => g,
        Err(e) => {
            let _ = ctx
                .port_handle
                .set_params_and_notify(
                    0,
                    vec![
                        ParamSetValue::new(
                            ctx.ad.status_message,
                            0,
                            ParamValue::Octet(e.message.into_bytes().into()),
                        ),
                        ParamSetValue::new(
                            ctx.ad.status,
                            0,
                            ParamValue::Int32(ADStatus::Error as i32),
                        ),
                    ],
                )
                .await;
            ctx.finalize(config.wait_for_plugins).await;
            return;
        }
    };

    if let Err(e) = ctx.backend.acq_start() {
        let _ = ctx
            .port_handle
            .set_params_and_notify(
                0,
                vec![ParamSetValue::new(
                    ctx.ad.status_message,
                    0,
                    ParamValue::Octet(e.message.into_bytes().into()),
                )],
            )
            .await;
        ctx.finalize(config.wait_for_plugins).await;
        return;
    }

    // External trigger ⇒ Waiting until first frame; internal ⇒ Acquire.
    let start_status = if config.trigger != crate::types::TriggerMode::Internal {
        ADStatus::Waiting
    } else {
        ADStatus::Acquire
    };
    let _ = ctx
        .port_handle
        .set_params_and_notify(
            0,
            vec![
                ParamSetValue::new(ctx.ad.num_images_counter, 0, ParamValue::Int32(0)),
                ParamSetValue::new(ctx.ad.status, 0, ParamValue::Int32(start_status as i32)),
            ],
        )
        .await;

    let mut array_counter = ctx
        .port_handle
        .read_int32(ctx.ad.base.array_counter, 0)
        .await
        .unwrap_or(0);
    let mut num_counter: i32 = 0;

    let deadtime = (config.acquire_period - config.acquire_time).max(0.0);
    let wait_timeout = Duration::from_millis(config.wait_for_frame_to_ms as u64);

    let mut clean_finish = true;

    loop {
        // Blocking wait for the next frame. Stop is delivered by the driver
        // calling backend.request_abort(), which makes this return Aborted.
        match ctx.backend.acq_wait_frame(wait_timeout) {
            FrameOutcome::Frame(buf) => {
                // C++ acquisitionThread: allocate from the driver's pool after
                // the EOF, and end the acquisition in error if it refuses.
                let mut frame = match ctx.pool.alloc_sized(
                    vec![NDDimension::new(geom.width), NDDimension::new(geom.height)],
                    buf.data_type(),
                    buf.total_bytes(),
                ) {
                    Ok(frame) => frame,
                    Err(_) => {
                        let _ = ctx
                            .port_handle
                            .set_params_and_notify(
                                0,
                                vec![
                                    ParamSetValue::new(
                                        ctx.ad.status_message,
                                        0,
                                        ParamValue::Octet(
                                            "Failed to allocate array!".as_bytes().into(),
                                        ),
                                    ),
                                    ParamSetValue::new(
                                        ctx.ad.status,
                                        0,
                                        ParamValue::Int32(ADStatus::Error as i32),
                                    ),
                                ],
                            )
                            .await;
                        break;
                    }
                };

                num_counter += 1;
                array_counter += 1;

                let ts = EpicsTimestamp::now();
                {
                    let mut fill = frame.fill();
                    fill.data_mut()
                        .as_u8_slice_mut()
                        .copy_from_slice(buf.as_u8_slice());
                    fill.set_unique_id(array_counter);
                    fill.set_timestamp(ts);
                    fill.attributes_mut().add(NDAttribute::new_static(
                        "ColorMode",
                        "Color Mode",
                        NDAttrSource::Driver,
                        NDAttrValue::Int32(NDColorMode::Mono as i32),
                    ));
                }

                let total_bytes = frame.data().total_bytes() as i32;

                let ok = ctx
                    .port_handle
                    .set_params_and_notify(
                        0,
                        vec![
                            ParamSetValue::new(
                                ctx.ad.base.array_counter,
                                0,
                                ParamValue::Int32(array_counter),
                            ),
                            ParamSetValue::new(
                                ctx.ad.num_images_counter,
                                0,
                                ParamValue::Int32(num_counter),
                            ),
                            ParamSetValue::new(
                                ctx.ad.base.unique_id,
                                0,
                                ParamValue::Int32(array_counter),
                            ),
                            ParamSetValue::new(
                                ctx.ad.base.array_size_x,
                                0,
                                ParamValue::Int32(geom.width as i32),
                            ),
                            ParamSetValue::new(
                                ctx.ad.base.array_size_y,
                                0,
                                ParamValue::Int32(geom.height as i32),
                            ),
                            ParamSetValue::new(
                                ctx.ad.base.array_size,
                                0,
                                ParamValue::Int32(total_bytes),
                            ),
                            ParamSetValue::new(
                                ctx.ad.status,
                                0,
                                ParamValue::Int32(ADStatus::Acquire as i32),
                            ),
                            ParamSetValue::new(
                                ctx.ad.base.timestamp_rbv,
                                0,
                                ParamValue::Float64(ts.as_f64()),
                            ),
                            ParamSetValue::new(
                                ctx.ad.base.epics_ts_sec,
                                0,
                                ParamValue::Int32(ts.sec as i32),
                            ),
                            ParamSetValue::new(
                                ctx.ad.base.epics_ts_nsec,
                                0,
                                ParamValue::Int32(ts.nsec as i32),
                            ),
                        ],
                    )
                    .await
                    .is_ok();
                if !ok {
                    clean_finish = false; // actor gone (IOC shutdown)
                    break;
                }

                if config.array_callbacks {
                    ctx.publisher.publish(frame).await;
                }

                // Stop after the final frame for finite modes; Continuous and
                // not-yet-complete Multiple keep going.
                let done = match config.image_mode {
                    ImageMode::Single => true,
                    ImageMode::Multiple => num_counter >= config.num_images,
                    ImageMode::Continuous => false,
                };
                if done {
                    break;
                }

                // Honour acquire-period > exposure *between* frames (C++ deadtime
                // sleep). Not applied after the last frame.
                if deadtime > 0.0 {
                    rt::sleep(Duration::from_secs_f64(deadtime)).await;
                }
            }
            FrameOutcome::Timeout => {
                if config.stop_acq_on_timeout {
                    let _ = ctx.set_status(ADStatus::Aborting).await;
                    break;
                } else {
                    // Keep waiting (C++ "trying again" branch).
                    if !ctx.set_status(ADStatus::Waiting).await {
                        clean_finish = false;
                        break;
                    }
                }
            }
            FrameOutcome::Aborted => break,
            FrameOutcome::Error(e) => {
                let _ = ctx
                    .port_handle
                    .set_params_and_notify(
                        0,
                        vec![
                            ParamSetValue::new(
                                ctx.ad.status_message,
                                0,
                                ParamValue::Octet(e.message.into_bytes().into()),
                            ),
                            ParamSetValue::new(
                                ctx.ad.status,
                                0,
                                ParamValue::Int32(ADStatus::Error as i32),
                            ),
                        ],
                    )
                    .await;
                break;
            }
        }
    }

    // Hardware teardown (abort/finish + free buffers) on the task thread,
    // never concurrently from the driver thread.
    let _ = ctx.backend.acq_stop();

    if clean_finish {
        ctx.finalize(config.wait_for_plugins).await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::sim::SimCamera;
    use crate::driver::create_ad_kinetix;
    use ad_core_rs::plugin::channel::NDArrayOutput;
    use asyn_rs::registry::claim_port;

    fn make(port: &str, x: i32, y: i32) -> crate::driver::KinetixRuntime {
        let backend = Arc::new(SimCamera::open(0, x as u16, y as u16).unwrap());
        create_ad_kinetix(
            &claim_port(port).unwrap(),
            50_000_000,
            backend,
            NDArrayOutput::new(),
        )
        .unwrap()
    }

    /// Build a runtime but keep the concrete `SimCamera` so a test can drive its
    /// simulated temperature.
    fn make_with_sim(port: &str) -> (crate::driver::KinetixRuntime, Arc<SimCamera>) {
        let sim = Arc::new(SimCamera::open(0, 16, 16).unwrap());
        let rt = create_ad_kinetix(
            &claim_port(port).unwrap(),
            50_000_000,
            sim.clone(),
            NDArrayOutput::new(),
        )
        .unwrap();
        (rt, sim)
    }

    #[test]
    fn temperature_monitor_updates_when_idle() {
        let (rt, sim) = make_with_sim("KX_TEMPMON");
        let h = rt.port_handle();
        // Constructor seeded the param from the initial sim temperature.
        assert_eq!(
            h.read_float64_blocking(rt.kx_params.temperature, 0)
                .unwrap(),
            -15.0
        );
        // Change the simulated temperature; the idle monitor must poll it in.
        sim.set_temperature(-23.5);
        std::thread::sleep(TEMP_POLL_INTERVAL + Duration::from_millis(400));
        assert_eq!(
            h.read_float64_blocking(rt.kx_params.temperature, 0)
                .unwrap(),
            -23.5,
            "idle temperature monitor must poll the changed value"
        );
    }

    #[test]
    fn temperature_monitor_skips_while_acquiring() {
        let (rt, sim) = make_with_sim("KX_TEMPACQ");
        let h = rt.port_handle();
        // Long continuous acquisition so it stays acquiring across a poll tick.
        h.write_int32_blocking(rt.ad_params.image_mode, 0, ImageMode::Continuous as i32)
            .unwrap();
        h.write_float64_blocking(rt.ad_params.acquire_time, 0, 10.0)
            .unwrap();
        h.write_int32_blocking(rt.ad_params.acquire, 0, 1).unwrap();
        std::thread::sleep(Duration::from_millis(50));

        // Change the temperature while acquiring; the monitor must NOT poll it.
        sim.set_temperature(-77.0);
        std::thread::sleep(TEMP_POLL_INTERVAL + Duration::from_millis(400));
        assert_eq!(
            h.read_float64_blocking(rt.kx_params.temperature, 0)
                .unwrap(),
            -15.0,
            "temperature must not be polled while acquiring"
        );

        // Stop so the acquisition task winds down before the runtime drops.
        h.write_int32_blocking(rt.ad_params.acquire, 0, 0).unwrap();
        std::thread::sleep(Duration::from_millis(100));
    }

    #[test]
    fn single_mode_produces_one_frame_and_stops() {
        let rt = make("KX_SINGLE", 32, 32);
        let h = rt.port_handle();
        h.write_int32_blocking(rt.ad_params.image_mode, 0, ImageMode::Single as i32)
            .unwrap();
        h.write_float64_blocking(rt.ad_params.acquire_time, 0, 0.005)
            .unwrap();
        h.write_int32_blocking(rt.ad_params.acquire, 0, 1).unwrap();

        std::thread::sleep(Duration::from_millis(300));

        assert_eq!(
            h.read_int32_blocking(rt.ad_params.acquire, 0).unwrap(),
            0,
            "Single mode must auto-stop"
        );
        assert!(
            h.read_int32_blocking(rt.ad_params.base.array_counter, 0)
                .unwrap()
                >= 1
        );
        assert_eq!(
            h.read_int32_blocking(rt.ad_params.status, 0).unwrap(),
            ADStatus::Idle as i32
        );
    }

    #[test]
    fn multiple_mode_stops_after_n_frames() {
        let rt = make("KX_MULTI", 16, 16);
        let h = rt.port_handle();
        h.write_int32_blocking(rt.ad_params.image_mode, 0, ImageMode::Multiple as i32)
            .unwrap();
        h.write_int32_blocking(rt.ad_params.num_images, 0, 3)
            .unwrap();
        h.write_float64_blocking(rt.ad_params.acquire_time, 0, 0.005)
            .unwrap();
        h.write_float64_blocking(rt.ad_params.acquire_period, 0, 0.005)
            .unwrap();
        h.write_int32_blocking(rt.ad_params.acquire, 0, 1).unwrap();

        std::thread::sleep(Duration::from_millis(400));

        assert_eq!(h.read_int32_blocking(rt.ad_params.acquire, 0).unwrap(), 0);
        let n = h
            .read_int32_blocking(rt.ad_params.num_images_counter, 0)
            .unwrap();
        assert_eq!(
            n, 3,
            "Multiple mode should collect exactly num_images frames"
        );
    }

    #[test]
    fn continuous_mode_runs_until_stopped() {
        let rt = make("KX_CONT", 16, 16);
        let h = rt.port_handle();
        h.write_int32_blocking(rt.ad_params.image_mode, 0, ImageMode::Continuous as i32)
            .unwrap();
        h.write_float64_blocking(rt.ad_params.acquire_time, 0, 0.003)
            .unwrap();
        h.write_float64_blocking(rt.ad_params.acquire_period, 0, 0.003)
            .unwrap();
        h.write_int32_blocking(rt.ad_params.acquire, 0, 1).unwrap();

        std::thread::sleep(Duration::from_millis(150));
        let mid = h
            .read_int32_blocking(rt.ad_params.base.array_counter, 0)
            .unwrap();
        assert!(
            mid >= 2,
            "continuous should keep producing frames, got {mid}"
        );

        // Stop.
        h.write_int32_blocking(rt.ad_params.acquire, 0, 0).unwrap();
        std::thread::sleep(Duration::from_millis(100));
        assert_eq!(h.read_int32_blocking(rt.ad_params.acquire, 0).unwrap(), 0);
        assert_eq!(
            h.read_int32_blocking(rt.ad_params.status, 0).unwrap(),
            ADStatus::Idle as i32
        );
    }

    #[test]
    fn stop_during_long_exposure_is_prompt() {
        let rt = make("KX_STOP", 16, 16);
        let h = rt.port_handle();
        h.write_int32_blocking(rt.ad_params.image_mode, 0, ImageMode::Continuous as i32)
            .unwrap();
        // Long exposure: stop must not wait for it to elapse.
        h.write_float64_blocking(rt.ad_params.acquire_time, 0, 10.0)
            .unwrap();
        h.write_int32_blocking(rt.ad_params.acquire, 0, 1).unwrap();
        std::thread::sleep(Duration::from_millis(50));

        let t0 = std::time::Instant::now();
        h.write_int32_blocking(rt.ad_params.acquire, 0, 0).unwrap();
        std::thread::sleep(Duration::from_millis(100));
        assert!(t0.elapsed() < Duration::from_secs(2));
        assert_eq!(h.read_int32_blocking(rt.ad_params.acquire, 0).unwrap(), 0);
    }

    #[test]
    fn invalid_mode_sets_error_and_does_not_acquire() {
        let rt = make("KX_INVALID", 16, 16);
        let h = rt.port_handle();
        // Force an invalid readout selection (out-of-range port), which
        // update_readout_port_desc marks mode_valid = 0.
        h.write_int32_blocking(rt.kx_params.readout_port_idx, 0, 99)
            .unwrap();
        assert_eq!(
            h.read_int32_blocking(rt.kx_params.mode_valid, 0).unwrap(),
            0
        );

        h.write_int32_blocking(rt.ad_params.image_mode, 0, ImageMode::Single as i32)
            .unwrap();
        h.write_int32_blocking(rt.ad_params.acquire, 0, 1).unwrap();
        std::thread::sleep(Duration::from_millis(150));

        assert_eq!(
            h.read_int32_blocking(rt.ad_params.status, 0).unwrap(),
            ADStatus::Error as i32
        );
        assert_eq!(h.read_int32_blocking(rt.ad_params.acquire, 0).unwrap(), 0);
        assert_eq!(
            h.read_int32_blocking(rt.ad_params.base.array_counter, 0)
                .unwrap(),
            0,
            "no frames should be produced for an invalid mode"
        );
    }
}
