//! Pure-Rust simulation backend.
//!
//! Generates synthetic frames so the driver can be built, tested and demoed on
//! any host without the PVCAM SDK or real hardware. It honours exposure time,
//! region/binning geometry, the selected bit depth, and abort signalling, so it
//! exercises the same driver/task code paths the real camera would.

use std::time::{Duration, Instant};

use parking_lot::{Condvar, Mutex};

use ad_core_rs::driver::ImageMode;
use ad_core_rs::ndarray::NDDataViewMut;
use ad_core_rs::ndarray_pool::{DriverArray, DriverPool};

use super::{AcqConfig, BackendError, BackendResult, CameraBackend, FrameGeom, FrameOutcome};
use crate::types::{
    CameraInfo, CommInterface, ImageFormat, ModeInfo, ModeSelection, PpFeature, PpParameter,
    SpdtabGain, SpdtabPort, SpdtabSpeed, compute_mode_info,
};

struct ArmedAcq {
    geom: FrameGeom,
    exposure: Duration,
    /// `true` once at least one frame has been delivered (used only for the
    /// moving synthetic pattern).
    image_mode: ImageMode,
}

struct SimState {
    sel: ModeSelection,
    image_format: ImageFormat,
    /// `pp[feature_index][param_index]` current value.
    pp: Vec<Vec<u32>>,
    armed: Option<ArmedAcq>,
    frame_seq: u64,
    /// Last fan-speed setpoint applied (PVCAM enum ordinal; 0 = High default).
    fan_speed: i32,
}

/// Simulated Kinetix camera.
pub struct SimCamera {
    info: CameraInfo,
    speed_table: Vec<SpdtabPort>,
    pp_features: Vec<PpFeature>,
    state: Mutex<SimState>,
    /// Simulated sensor temperature (deg C). Settable so the temperature
    /// monitor can be exercised; decoupled from `state` so a temperature read
    /// never contends with the acquisition state lock.
    temp_c: Mutex<f64>,
    abort: Mutex<bool>,
    abort_cv: Condvar,
}

impl SimCamera {
    /// Open a simulated camera with the given sensor size.
    pub fn open(device_index: i32, sensor_x: u16, sensor_y: u16) -> BackendResult<Self> {
        let info = CameraInfo {
            cam_name: format!("SimKinetix{device_index}"),
            model: "Kinetix (simulated)".into(),
            vendor: "Teledyne Photometrics".into(),
            serial_number: format!("SIM-{device_index:04}"),
            firmware_version: "1.0".into(),
            sdk_version: "3.9.0".into(),
            interface: CommInterface::PcieX8,
            sensor_res_x: sensor_x,
            sensor_res_y: sensor_y,
        };

        let speed_table = default_speed_table();
        let pp_features = default_pp_features();
        let pp = pp_features
            .iter()
            .map(|f| f.parameters.iter().map(|p| p.def_value).collect())
            .collect();

        let sel = ModeSelection {
            port_idx: 0,
            speed_idx: 0,
            gain_idx: 0,
        };
        let image_format = ImageFormat::from_bit_depth(speed_table[0].speeds[0].gains[0].bit_depth);

        Ok(Self {
            info,
            speed_table,
            pp_features,
            state: Mutex::new(SimState {
                sel,
                image_format,
                pp,
                armed: None,
                frame_seq: 0,
                fan_speed: 0,
            }),
            temp_c: Mutex::new(-15.0),
            abort: Mutex::new(false),
            abort_cv: Condvar::new(),
        })
    }

    /// Set the simulated sensor temperature (deg C). Used by tests to verify
    /// the temperature monitor; no equivalent on the real backend.
    pub fn set_temperature(&self, celsius: f64) {
        *self.temp_c.lock() = celsius;
    }

    /// Last fan-speed setpoint the driver applied (PVCAM enum ordinal). Used by
    /// tests to confirm the fan-speed write reached the backend.
    pub fn fan_speed(&self) -> i32 {
        self.state.lock().fan_speed
    }

    fn make_frame(
        &self,
        pool: &DriverPool,
        geom: FrameGeom,
        seq: u64,
    ) -> BackendResult<DriverArray> {
        let mut frame =
            geom.alloc_frame(pool, geom.num_pixels() * geom.data_type.element_size())?;
        let w = geom.width.max(1);
        let s = seq as usize;
        match frame.fill().data_mut().view_mut() {
            NDDataViewMut::U8(v) => {
                for (i, px) in v.iter_mut().enumerate() {
                    let x = i % w;
                    let y = i / w;
                    *px = ((x + y + s) & 0xFF) as u8;
                }
            }
            NDDataViewMut::U16(v) => {
                for (i, px) in v.iter_mut().enumerate() {
                    let x = i % w;
                    let y = i / w;
                    *px = (((x + y) * 16 + s * 7) & 0xFFFF) as u16;
                }
            }
            // `geom.data_type` is an `ImageFormat`'s: Mono8 or Mono16 only.
            _ => {}
        }
        Ok(frame)
    }
}

impl CameraBackend for SimCamera {
    fn info(&self) -> &CameraInfo {
        &self.info
    }

    fn speed_table(&self) -> &[SpdtabPort] {
        &self.speed_table
    }

    fn pp_features(&self) -> &[PpFeature] {
        &self.pp_features
    }

    fn select_mode(&self, sel: ModeSelection) -> BackendResult<ModeInfo> {
        let info = compute_mode_info(&self.speed_table, sel);
        let mut s = self.state.lock();
        if info.valid {
            s.sel = sel;
            s.image_format = if info.bit_depth == 8 {
                ImageFormat::Mono8
            } else {
                ImageFormat::Mono16
            };
        }
        Ok(info)
    }

    fn temperature(&self) -> BackendResult<f64> {
        // Simulated sensor temperature (deg C); defaults to -15.0, settable via
        // `set_temperature`.
        Ok(*self.temp_c.lock())
    }

    fn set_fan_speed(&self, value: i32) -> BackendResult<()> {
        self.state.lock().fan_speed = value;
        Ok(())
    }

    fn get_pp(&self, feat_idx: i16, param_idx: i16) -> BackendResult<u32> {
        let s = self.state.lock();
        s.pp.get(feat_idx as usize)
            .and_then(|f| f.get(param_idx as usize))
            .copied()
            .ok_or_else(|| BackendError::new("pp index out of range"))
    }

    fn set_pp(&self, feat_idx: i16, param_idx: i16, value: u32) -> BackendResult<()> {
        let desc = self
            .pp_features
            .get(feat_idx as usize)
            .and_then(|f| f.parameters.get(param_idx as usize))
            .ok_or_else(|| BackendError::new("pp index out of range"))?;
        let clamped = value.clamp(desc.min_value, desc.max_value);
        let mut s = self.state.lock();
        s.pp[feat_idx as usize][param_idx as usize] = clamped;
        Ok(())
    }

    fn pp_reset(&self) -> BackendResult<()> {
        let mut s = self.state.lock();
        for (fi, feat) in self.pp_features.iter().enumerate() {
            for (pi, p) in feat.parameters.iter().enumerate() {
                s.pp[fi][pi] = p.def_value;
            }
        }
        Ok(())
    }

    fn acq_setup(&self, cfg: &AcqConfig) -> BackendResult<FrameGeom> {
        let width = cfg.region.width();
        let height = cfg.region.height();
        if width == 0 || height == 0 {
            return Err(BackendError::new("empty region"));
        }
        let data_type = {
            let s = self.state.lock();
            s.image_format.nd_data_type()
        };
        let geom = FrameGeom {
            width,
            height,
            data_type,
        };
        *self.abort.lock() = false;
        let mut s = self.state.lock();
        s.armed = Some(ArmedAcq {
            geom,
            exposure: cfg.min_exp_res.duration_for_units(cfg.exposure_units),
            image_mode: cfg.image_mode,
        });
        Ok(geom)
    }

    fn acq_start(&self) -> BackendResult<()> {
        Ok(())
    }

    fn acq_wait_frame(&self, timeout: Duration, pool: &DriverPool) -> FrameOutcome {
        let (geom, exposure) = {
            let s = self.state.lock();
            match &s.armed {
                Some(a) => (a.geom, a.exposure),
                None => return FrameOutcome::Error(BackendError::new("not armed")),
            }
        };

        // The synthetic frame "arrives" after `exposure`; the caller waits at
        // most `timeout`. Sleep that interval, but return early on abort.
        let wait_dur = exposure.min(timeout);
        let deadline = Instant::now() + wait_dur;
        {
            let mut aborted = self.abort.lock();
            loop {
                if *aborted {
                    return FrameOutcome::Aborted;
                }
                let now = Instant::now();
                if now >= deadline {
                    break;
                }
                self.abort_cv.wait_for(&mut aborted, deadline - now);
            }
            if *aborted {
                return FrameOutcome::Aborted;
            }
        }

        if exposure > timeout {
            // Frame did not arrive within the per-frame timeout.
            return FrameOutcome::Timeout;
        }

        let seq = {
            let mut s = self.state.lock();
            s.frame_seq = s.frame_seq.wrapping_add(1);
            // `image_mode` retained for future per-mode behaviour differences.
            let _ = s.armed.as_ref().map(|a| a.image_mode);
            s.frame_seq
        };
        match self.make_frame(pool, geom, seq) {
            Ok(frame) => FrameOutcome::Frame(frame),
            Err(e) => FrameOutcome::Error(e),
        }
    }

    fn acq_stop(&self) -> BackendResult<()> {
        *self.abort.lock() = false;
        let mut s = self.state.lock();
        s.armed = None;
        Ok(())
    }

    fn request_abort(&self) {
        let mut aborted = self.abort.lock();
        *aborted = true;
        self.abort_cv.notify_all();
    }
}

/// A small but realistic Kinetix-like speed table:
/// - port 0 "Sensitivity": one 16-bit speed,
/// - port 1 "Speed": one 8-bit speed.
fn default_speed_table() -> Vec<SpdtabPort> {
    vec![
        SpdtabPort {
            value: 0,
            name: "Sensitivity".into(),
            speeds: vec![SpdtabSpeed {
                index: 0,
                pix_time_ns: 1000,
                gains: vec![SpdtabGain {
                    index: 1,
                    name: "Full Well".into(),
                    bit_depth: 16,
                }],
            }],
        },
        SpdtabPort {
            value: 1,
            name: "Speed".into(),
            speeds: vec![SpdtabSpeed {
                index: 0,
                pix_time_ns: 250,
                gains: vec![SpdtabGain {
                    index: 1,
                    name: "Standard".into(),
                    bit_depth: 8,
                }],
            }],
        },
    ]
}

/// Post-processing tree matching the feature/parameter indices the driver
/// reads in `getPpSettings` (despeckle bright/dark, large cluster, frame avg).
fn default_pp_features() -> Vec<PpFeature> {
    let enable = |id: u32, name: &str| PpParameter {
        index: 0,
        id,
        name: name.into(),
        min_value: 0,
        max_value: 1,
        def_value: 0,
    };
    let threshold = |id: u32, name: &str| PpParameter {
        index: 1,
        id,
        name: name.into(),
        min_value: 0,
        max_value: 65535,
        def_value: 100,
    };
    let min_adu = |id: u32, name: &str| PpParameter {
        index: 2,
        id,
        name: name.into(),
        min_value: 0,
        max_value: 65535,
        def_value: 0,
    };

    vec![
        PpFeature {
            index: 0,
            id: 0,
            name: "Despeckle Bright Low".into(),
            parameters: vec![enable(0, "ENABLED"), threshold(1, "THRESHOLD")],
        },
        PpFeature {
            index: 1,
            id: 1,
            name: "Despeckle Bright High".into(),
            parameters: vec![
                enable(2, "ENABLED"),
                threshold(3, "THRESHOLD"),
                min_adu(4, "MIN_ADU_AFFECTED"),
            ],
        },
        PpFeature {
            index: 2,
            id: 2,
            name: "Despeckle Dark Low".into(),
            parameters: vec![enable(5, "ENABLED"), threshold(6, "THRESHOLD")],
        },
        PpFeature {
            index: 3,
            id: 3,
            name: "Despeckle Dark High".into(),
            parameters: vec![
                enable(7, "ENABLED"),
                threshold(8, "THRESHOLD"),
                min_adu(9, "MIN_ADU_AFFECTED"),
            ],
        },
        PpFeature {
            index: 4,
            id: 4,
            name: "Large Cluster Correction".into(),
            parameters: vec![enable(10, "ENABLED")],
        },
        PpFeature {
            index: 5,
            id: 5,
            name: "Frame Average".into(),
            parameters: vec![
                enable(11, "ENABLED"),
                PpParameter {
                    index: 1,
                    id: 12,
                    name: "FRAME_COUNT".into(),
                    min_value: 1,
                    max_value: 100,
                    def_value: 1,
                },
            ],
        },
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::types::{MinExpRes, Region, TriggerMode};
    use ad_core_rs::ndarray::NDDataType;

    fn cfg(width: u16, height: u16, exposure_ms: u32, mode: ImageMode) -> AcqConfig {
        AcqConfig {
            image_mode: mode,
            region: Region {
                s1: 0,
                s2: width - 1,
                sbin: 1,
                p1: 0,
                p2: height - 1,
                pbin: 1,
            },
            // Millisecond resolution: `exposure_units` is the value in ms, so
            // the recovered duration is `from_millis(exposure_ms)` as before.
            exposure_units: exposure_ms,
            min_exp_res: MinExpRes::Milliseconds,
            trigger: TriggerMode::Internal,
            expose_out_mode: 0,
            circ_buffer_frames: 16,
        }
    }

    #[test]
    fn open_reports_default_mode_16bit() {
        let cam = SimCamera::open(0, 64, 48).unwrap();
        assert_eq!(cam.info().sensor_res_x, 64);
        let geom = cam.acq_setup(&cfg(64, 48, 1, ImageMode::Single)).unwrap();
        assert_eq!(geom.width, 64);
        assert_eq!(geom.height, 48);
        assert_eq!(geom.data_type, NDDataType::UInt16);
    }

    #[test]
    fn select_speed_port_changes_bit_depth() {
        let cam = SimCamera::open(0, 32, 32).unwrap();
        // Port 1 ("Speed") is 8-bit.
        let info = cam
            .select_mode(ModeSelection {
                port_idx: 1,
                speed_idx: 0,
                gain_idx: 0,
            })
            .unwrap();
        assert!(info.valid);
        assert_eq!(info.bit_depth, 8);
        assert_eq!(info.data_type, NDDataType::UInt8);
        let geom = cam.acq_setup(&cfg(32, 32, 1, ImageMode::Single)).unwrap();
        assert_eq!(geom.data_type, NDDataType::UInt8);
    }

    #[test]
    fn invalid_mode_selection_is_marked_invalid() {
        let cam = SimCamera::open(0, 32, 32).unwrap();
        let info = cam
            .select_mode(ModeSelection {
                port_idx: 99,
                speed_idx: 0,
                gain_idx: 0,
            })
            .unwrap();
        assert!(!info.valid);
    }

    #[test]
    fn wait_frame_returns_frame_of_correct_size() {
        let cam = SimCamera::open(0, 16, 8).unwrap();
        cam.acq_setup(&cfg(16, 8, 1, ImageMode::Continuous))
            .unwrap();
        cam.acq_start().unwrap();
        match cam.acq_wait_frame(Duration::from_millis(500), &DriverPool::standalone(0)) {
            FrameOutcome::Frame(frame) => {
                assert_eq!(frame.dims[0].size, 16);
                assert_eq!(frame.dims[1].size, 8);
                assert_eq!(frame.data().len(), 16 * 8);
                assert_eq!(frame.data().data_type(), NDDataType::UInt16);
            }
            _ => panic!("expected a frame"),
        }
    }

    #[test]
    fn request_abort_unblocks_wait() {
        use std::sync::Arc;
        let cam = Arc::new(SimCamera::open(0, 16, 16).unwrap());
        // Long exposure so the wait would block well past the abort.
        cam.acq_setup(&cfg(16, 16, 10_000, ImageMode::Continuous))
            .unwrap();
        cam.acq_start().unwrap();

        let cam2 = cam.clone();
        let h = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(20));
            cam2.request_abort();
        });
        let t0 = Instant::now();
        let outcome = cam.acq_wait_frame(Duration::from_millis(10_000), &DriverPool::standalone(0));
        assert!(matches!(outcome, FrameOutcome::Aborted));
        assert!(t0.elapsed() < Duration::from_millis(2_000));
        h.join().unwrap();
    }

    #[test]
    fn pp_set_get_clamps_to_range() {
        let cam = SimCamera::open(0, 8, 8).unwrap();
        // Feature 0 param 0 is an enable (max 1): writing 5 clamps to 1.
        cam.set_pp(0, 0, 5).unwrap();
        assert_eq!(cam.get_pp(0, 0).unwrap(), 1);
        // pp_reset restores defaults (enable default 0).
        cam.pp_reset().unwrap();
        assert_eq!(cam.get_pp(0, 0).unwrap(), 0);
    }
}
