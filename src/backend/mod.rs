//! Hardware abstraction for the Kinetix camera.
//!
//! The driver and the acquisition task talk to the camera only through the
//! [`CameraBackend`] trait, never to PVCAM directly. This keeps the driver
//! logic testable on hosts without the SDK and isolates every `unsafe` FFI call
//! in one place.
//!
//! All methods take `&self`: a backend is shared (`Arc<dyn CameraBackend>`)
//! between the actor-owned driver and the acquisition task, exactly like the
//! C++ `CameraContext*` was shared between `writeInt32` and the acquisition
//! thread. Backends use interior mutability for their mutable state.

use std::fmt;
use std::time::Duration;

use ad_core_rs::driver::ImageMode;
use ad_core_rs::ndarray::{NDDataType, NDDimension};
use ad_core_rs::ndarray_pool::{DriverArray, DriverPool};

use crate::types::{
    CameraInfo, MinExpRes, ModeInfo, ModeSelection, PpFeature, Region, SpdtabPort, TriggerMode,
};

pub mod sim;

#[cfg(feature = "pvcam")]
pub mod pvcam;

/// Error from a backend / SDK call. Mirrors `pl_error_code` +
/// `pl_error_message`.
#[derive(Debug, Clone)]
pub struct BackendError {
    pub code: i32,
    pub message: String,
}

impl BackendError {
    pub fn new(message: impl Into<String>) -> Self {
        Self {
            code: 0,
            message: message.into(),
        }
    }

    pub fn with_code(code: i32, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
        }
    }
}

impl fmt::Display for BackendError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.code != 0 {
            write!(f, "PVCAM error {} | {}", self.code, self.message)
        } else {
            f.write_str(&self.message)
        }
    }
}

impl std::error::Error for BackendError {}

pub type BackendResult<T> = Result<T, BackendError>;

/// Everything the backend needs to arm one acquisition.
#[derive(Debug, Clone)]
pub struct AcqConfig {
    pub image_mode: ImageMode,
    pub region: Region,
    /// Exposure value in the unit selected by `min_exp_res` — the acquire time
    /// in seconds times `min_exp_res.units_per_second()`, truncated to an
    /// integer. This is exactly the `pl_exp_setup_*` exposure argument.
    pub exposure_units: u32,
    /// Exposure-time resolution. `acq_setup` owns it: it sets the camera's
    /// PVCAM `PARAM_EXP_RES` to this *and* reads `exposure_units` in the same
    /// unit, so the resolution and the exposure value can never disagree. The
    /// simulation backend uses it to recover the real exposure duration.
    pub min_exp_res: MinExpRes,
    pub trigger: TriggerMode,
    /// "Expose-out" mode bits OR'd with the trigger mode (C++ `exposeOutMode`).
    pub expose_out_mode: i32,
    /// Circular-buffer depth for `ImageMode::Multiple` (C++
    /// `KINETIX_CIRC_BUFF_SIZE`).
    pub circ_buffer_frames: u32,
}

/// Geometry of the frames an armed acquisition will produce.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameGeom {
    pub width: usize,
    pub height: usize,
    pub data_type: NDDataType,
}

impl FrameGeom {
    /// Number of pixels per frame.
    pub fn num_pixels(&self) -> usize {
        self.width * self.height
    }

    /// The `width × height` array a backend writes an arrived frame into:
    /// `data_size` bytes of `data_type` from the driver's pool (C++
    /// `pNDArrayPool->alloc` after the EOF), whose refusal is a backend error.
    pub(crate) fn alloc_frame(
        &self,
        pool: &DriverPool,
        data_size: usize,
    ) -> BackendResult<DriverArray> {
        pool.alloc_sized(
            vec![NDDimension::new(self.width), NDDimension::new(self.height)],
            self.data_type,
            data_size,
        )
        .map_err(|_| BackendError::new("Failed to allocate array!"))
    }
}

/// Result of waiting for the next frame.
pub enum FrameOutcome {
    /// A frame arrived, written straight into an array from the driver's pool.
    Frame(DriverArray),
    /// No frame arrived within the timeout (C++ `waitForEofEvent` false /
    /// timeout branch).
    Timeout,
    /// Acquisition was aborted via [`CameraBackend::request_abort`] (user stop).
    Aborted,
    /// A hardware/SDK error occurred while acquiring.
    Error(BackendError),
}

/// Camera operations used by the driver and acquisition task.
pub trait CameraBackend: Send + Sync {
    /// Static identity collected when the camera was opened.
    fn info(&self) -> &CameraInfo;

    /// Readout speed table (ports → speeds → gains). Immutable after open.
    fn speed_table(&self) -> &[SpdtabPort];

    /// Post-processing feature/parameter tree. Immutable after open.
    fn pp_features(&self) -> &[PpFeature];

    /// Apply a readout-mode selection (port / speed / gain). Mirrors
    /// `selectSpeedTableMode` + `updateReadoutPortDesc`.
    fn select_mode(&self, sel: ModeSelection) -> BackendResult<ModeInfo>;

    /// Current sensor temperature in degrees Celsius (C++ `PARAM_TEMP / 100`).
    fn temperature(&self) -> BackendResult<f64>;

    /// Set the fan-speed setpoint (`PARAM_FAN_SPEED_SETPOINT`). The value is the
    /// PVCAM enum ordinal selected by the operator; the driver forbids changes
    /// while acquiring (C++ `writeInt32` `KTX_FanSpeed` branch).
    fn set_fan_speed(&self, value: i32) -> BackendResult<()>;

    /// Read a post-processing parameter value (`GetPpParamValue`).
    fn get_pp(&self, feat_idx: i16, param_idx: i16) -> BackendResult<u32>;

    /// Write a post-processing parameter value (`SetPpParamValue`).
    fn set_pp(&self, feat_idx: i16, param_idx: i16, value: u32) -> BackendResult<()>;

    /// Reset all post-processing settings to defaults (`pl_pp_reset`).
    fn pp_reset(&self) -> BackendResult<()>;

    /// Arm an acquisition (`pl_exp_setup_seq` / `pl_exp_setup_cont`), returning
    /// the frame geometry. Clears any pending abort flag.
    fn acq_setup(&self, cfg: &AcqConfig) -> BackendResult<FrameGeom>;

    /// Start the armed acquisition (`pl_exp_start_seq` / `pl_exp_start_cont`).
    fn acq_start(&self) -> BackendResult<()>;

    /// Block until the next frame, an abort, or `timeout`. Mirrors
    /// `waitForEofEvent` + the per-mode re-arm logic of the C++ loop: in
    /// sequence modes the backend re-arms internally between frames, so the
    /// caller just keeps calling this. An arrived frame is copied once, into
    /// an array from `pool` ([`FrameGeom::alloc_frame`]).
    fn acq_wait_frame(&self, timeout: Duration, pool: &DriverPool) -> FrameOutcome;

    /// Tear down the current acquisition (abort/finish + free buffers).
    fn acq_stop(&self) -> BackendResult<()>;

    /// Signal a pending [`acq_wait_frame`] to return [`FrameOutcome::Aborted`].
    ///
    /// Called from the driver (actor thread) when the user clears `ADAcquire`,
    /// mirroring the C++ `acquireStop` setting `threadAbortFlag` and notifying
    /// the EOF condition. This only unblocks the wait; the actual hardware
    /// teardown happens on the acquisition thread via [`acq_stop`].
    fn request_abort(&self);
}
