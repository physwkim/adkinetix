//! Real PVCAM SDK backend (`libpvcam` FFI).
//!
//! **Build gating.** This module is compiled only under the `pvcam` cargo
//! feature and linked only on a host with the Teledyne Photometrics PVCAM SDK
//! (`libpvcam`) installed — i.e. Linux. The `#[link(name = "pvcam")]` directive
//! pulls in `-lpvcam` at final link time; building the *library* (rlib) or
//! running `cargo check`/`clippy` does not link, so the Rust here is validated
//! on any host, but a runnable binary requires the SDK.
//!
//! **Verification status.** The constants, type layouts and `pl_*` signatures
//! below are transcribed directly from the SDK headers (`master.h`, `pvcam.h`);
//! none are guessed. The code has been compile-checked but has **not** been run
//! against real hardware or the SDK on this machine (the SDK is Linux-only and
//! absent here). Treat the acquisition timing/loop as needing a hardware
//! bring-up pass before production use.
//!
//! **Concurrency.** Like the simulation backend, all hardware access is done on
//! the acquisition task thread (the polling loop) or the driver actor thread
//! (configuration); the two never touch the camera concurrently because the
//! driver and task are serialized by the actor model (see crate docs). Abort is
//! delivered by setting an atomic flag that the polling loop checks — no
//! cross-thread `pl_exp_abort` is needed (the task itself calls `acq_stop`).

#![allow(non_upper_case_globals)]

use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use parking_lot::Mutex;

use ad_core_rs::ndarray::NDDataType;
use ad_core_rs::ndarray_pool::{DriverArray, DriverPool};

use super::{AcqConfig, BackendError, BackendResult, CameraBackend, FrameGeom, FrameOutcome};
use crate::types::{
    CameraInfo, CommInterface, ImageFormat, MinExpRes, ModeInfo, ModeSelection, PpFeature,
    PpParameter, SpdtabGain, SpdtabPort, SpdtabSpeed, compute_mode_info,
};

use ad_core_rs::driver::ImageMode;

// ───────────────────────────── FFI layer ──────────────────────────────────
// Types and constants transcribed from master.h / pvcam.h.

mod ffi {
    use std::ffi::c_void;

    // master.h base typedefs.
    pub type Int16 = i16;
    pub type Uns16 = u16;
    pub type Int32 = i32;
    pub type Uns32 = u32;
    /// `rs_bool` is `unsigned short`; PV_OK (TRUE) == 1, PV_FAIL (FALSE) == 0.
    pub type RsBool = u16;

    pub const PV_OK: RsBool = 1;

    /// pvcam.h `rgn_type`.
    #[repr(C)]
    #[derive(Clone, Copy)]
    pub struct RgnType {
        pub s1: Uns16,
        pub s2: Uns16,
        pub sbin: Uns16,
        pub p1: Uns16,
        pub p2: Uns16,
        pub pbin: Uns16,
    }

    // Parameter id encoding: (CLASS << 16) + (TYPE << 24) + index.
    const fn param_id(class: u32, ty: u32, index: u32) -> Uns32 {
        (class << 16) + (ty << 24) + index
    }
    // CLASS macros.
    const CLASS0: u32 = 0;
    const CLASS2: u32 = 2;
    const CLASS3: u32 = 3;
    // TYPE macros.
    const TYPE_INT16: u32 = 1;
    const TYPE_UNS16: u32 = 6;
    const TYPE_UNS32: u32 = 7;
    const TYPE_ENUM: u32 = 9;
    const TYPE_CHAR_PTR: u32 = 13;

    pub const PARAM_CAM_INTERFACE_TYPE: Uns32 = param_id(CLASS0, TYPE_ENUM, 10);
    pub const PARAM_VENDOR_NAME: Uns32 = param_id(CLASS2, TYPE_CHAR_PTR, 131);
    pub const PARAM_PRODUCT_NAME: Uns32 = param_id(CLASS2, TYPE_CHAR_PTR, 132);
    // pvcam.h: PARAM_HEAD_SER_NUM_ALPHA = (CLASS2<<16)+(TYPE_CHAR_PTR<<24)+533.
    // The camera-head alpha serial NEW upstream reports as ADSerialNumber.
    // (OLD's PARAM_CAMERA_PART_NUMBER, index 133, was the part number, not the
    // serial, and is no longer read.)
    pub const PARAM_HEAD_SER_NUM_ALPHA: Uns32 = param_id(CLASS2, TYPE_CHAR_PTR, 533);
    pub const PARAM_PAR_SIZE: Uns32 = param_id(CLASS2, TYPE_UNS16, 57);
    pub const PARAM_SER_SIZE: Uns32 = param_id(CLASS2, TYPE_UNS16, 58);
    pub const PARAM_TEMP: Uns32 = param_id(CLASS2, TYPE_INT16, 525);
    // pvcam.h: PARAM_FAN_SPEED_SETPOINT = (CLASS2<<16)+(TYPE_ENUM<<24)+710.
    pub const PARAM_FAN_SPEED_SETPOINT: Uns32 = param_id(CLASS2, TYPE_ENUM, 710);
    pub const PARAM_CAM_FW_VERSION: Uns32 = param_id(CLASS2, TYPE_UNS16, 532);
    pub const PARAM_BIT_DEPTH: Uns32 = param_id(CLASS2, TYPE_INT16, 511);
    pub const PARAM_IMAGE_FORMAT: Uns32 = param_id(CLASS2, TYPE_ENUM, 248);
    pub const PARAM_GAIN_INDEX: Uns32 = param_id(CLASS2, TYPE_INT16, 512);
    pub const PARAM_SPDTAB_INDEX: Uns32 = param_id(CLASS2, TYPE_INT16, 513);
    pub const PARAM_GAIN_NAME: Uns32 = param_id(CLASS2, TYPE_CHAR_PTR, 514);
    pub const PARAM_READOUT_PORT: Uns32 = param_id(CLASS2, TYPE_ENUM, 247);
    pub const PARAM_PIX_TIME: Uns32 = param_id(CLASS2, TYPE_UNS16, 516);

    // Exposure resolution selector (pvcam.h: (CLASS3<<16)+(TYPE_ENUM<<24)+2).
    pub const PARAM_EXP_RES: Uns32 = param_id(CLASS3, TYPE_ENUM, 2);

    // Post-processing tree.
    pub const PARAM_PP_INDEX: Uns32 = param_id(CLASS2, TYPE_INT16, 543);
    pub const PARAM_PP_FEAT_NAME: Uns32 = param_id(CLASS2, TYPE_CHAR_PTR, 542);
    pub const PARAM_PP_FEAT_ID: Uns32 = param_id(CLASS2, TYPE_UNS16, 549);
    pub const PARAM_PP_PARAM_INDEX: Uns32 = param_id(CLASS2, TYPE_INT16, 545);
    pub const PARAM_PP_PARAM_NAME: Uns32 = param_id(CLASS2, TYPE_CHAR_PTR, 546);
    pub const PARAM_PP_PARAM_ID: Uns32 = param_id(CLASS2, TYPE_UNS16, 550);
    pub const PARAM_PP_PARAM: Uns32 = param_id(CLASS2, TYPE_UNS32, 547);

    // get_param attributes (enum, sequential from 0).
    pub const ATTR_CURRENT: Int16 = 0;
    pub const ATTR_COUNT: Int16 = 1;
    pub const ATTR_MIN: Int16 = 3;
    pub const ATTR_MAX: Int16 = 4;
    pub const ATTR_DEFAULT: Int16 = 5;
    pub const ATTR_AVAIL: Int16 = 8;

    // pl_exp_check_status return states (PL_IMAGE_STATUSES, sequential from 0).
    pub const READOUT_COMPLETE: Int16 = 3; // == FRAME_AVAILABLE
    pub const READOUT_FAILED: Int16 = 4;

    // Open mode.
    pub const OPEN_EXCLUSIVE: Int16 = 0;
    // Abort/halt state.
    pub const CCS_HALT: Int16 = 1;

    // Exposure / trigger modes (pvcam.h: value = (7 + n) << 8).
    pub const EXT_TRIG_INTERNAL: Int16 = 7 << 8; // (7 + 0) << 8 = 1792
    pub const EXT_TRIG_EDGE_RISING: Int16 = 9 << 8; // (7 + 2) << 8 = 2304
    pub const EXT_TRIG_LEVEL: Int16 = 10 << 8; // (7 + 3) << 8 = 2560
    pub const EXPOSE_OUT_FIRST_ROW: Int16 = 0;

    // Exposure-resolution enum values (pvcam.h PL_EXP_RES_MODES; NOT the same
    // ordering as the EPICS MinExpRes menu — `acq_setup` remaps).
    pub const EXP_RES_ONE_MILLISEC: Int32 = 0;
    pub const EXP_RES_ONE_MICROSEC: Int32 = 1;
    pub const EXP_RES_ONE_SEC: Int32 = 2;

    // Image formats.
    pub const PL_IMAGE_FORMAT_MONO16: Int32 = 0;
    pub const PL_IMAGE_FORMAT_MONO8: Int32 = 1;

    // Circular buffer mode.
    pub const CIRC_OVERWRITE: Int16 = 1;

    // Interface types (PL_CAM_IFC_TYPES).
    pub const PL_CAM_IFC_TYPE_USB: Int32 = 0x200;
    pub const PL_CAM_IFC_TYPE_USB_1_1: Int32 = 0x201;
    pub const PL_CAM_IFC_TYPE_USB_2_0: Int32 = 0x202;
    pub const PL_CAM_IFC_TYPE_USB_3_0: Int32 = 0x203;
    pub const PL_CAM_IFC_TYPE_USB_3_1: Int32 = 0x204;
    pub const PL_CAM_IFC_TYPE_PCIE: Int32 = 0x800;
    pub const PL_CAM_IFC_TYPE_PCIE_X1: Int32 = 0x802;
    pub const PL_CAM_IFC_TYPE_PCIE_X4: Int32 = 0x803;
    pub const PL_CAM_IFC_TYPE_PCIE_X8: Int32 = 0x804;
    pub const PL_CAM_IFC_TYPE_VIRTUAL: Int32 = 0x1000;
    pub const PL_CAM_IFC_TYPE_ETHERNET: Int32 = 0x2000;

    pub const CAM_NAME_LEN: usize = 32;
    pub const ERROR_MSG_LEN: usize = 256;
    pub const MAX_PP_NAME_LEN: usize = 32;

    #[link(name = "pvcam")]
    unsafe extern "C" {
        pub fn pl_pvcam_init() -> RsBool;
        pub fn pl_pvcam_uninit() -> RsBool;
        pub fn pl_pvcam_get_ver(version: *mut Uns16) -> RsBool;

        pub fn pl_error_code() -> Int16;
        pub fn pl_error_message(err_code: Int16, msg: *mut u8) -> RsBool;

        pub fn pl_cam_get_total(total: *mut Int16) -> RsBool;
        pub fn pl_cam_get_name(cam_num: Int16, name: *mut u8) -> RsBool;
        pub fn pl_cam_open(name: *mut u8, hcam: *mut Int16, o_mode: Int16) -> RsBool;
        pub fn pl_cam_close(hcam: Int16) -> RsBool;

        pub fn pl_get_param(
            hcam: Int16,
            param_id: Uns32,
            param_attribute: Int16,
            param_value: *mut c_void,
        ) -> RsBool;
        pub fn pl_set_param(hcam: Int16, param_id: Uns32, param_value: *mut c_void) -> RsBool;
        pub fn pl_get_enum_param(
            hcam: Int16,
            param_id: Uns32,
            index: Uns32,
            value: *mut Int32,
            desc: *mut u8,
            length: Uns32,
        ) -> RsBool;
        pub fn pl_enum_str_length(
            hcam: Int16,
            param_id: Uns32,
            index: Uns32,
            length: *mut Uns32,
        ) -> RsBool;

        pub fn pl_pp_reset(hcam: Int16) -> RsBool;

        pub fn pl_exp_setup_seq(
            hcam: Int16,
            exp_total: Uns16,
            rgn_total: Uns16,
            rgn_array: *const RgnType,
            exp_mode: Int16,
            exposure_time: Uns32,
            exp_bytes: *mut Uns32,
        ) -> RsBool;
        pub fn pl_exp_setup_cont(
            hcam: Int16,
            rgn_total: Uns16,
            rgn_array: *const RgnType,
            exp_mode: Int16,
            exposure_time: Uns32,
            exp_bytes: *mut Uns32,
            buffer_mode: Int16,
        ) -> RsBool;
        pub fn pl_exp_start_seq(hcam: Int16, pixel_stream: *mut c_void) -> RsBool;
        pub fn pl_exp_start_cont(hcam: Int16, pixel_stream: *mut c_void, size: Uns32) -> RsBool;
        pub fn pl_exp_check_status(
            hcam: Int16,
            status: *mut Int16,
            bytes_arrived: *mut Uns32,
        ) -> RsBool;
        pub fn pl_exp_check_cont_status(
            hcam: Int16,
            status: *mut Int16,
            bytes_arrived: *mut Uns32,
            buffer_cnt: *mut Uns32,
        ) -> RsBool;
        pub fn pl_exp_get_latest_frame(hcam: Int16, frame: *mut *mut c_void) -> RsBool;
        pub fn pl_exp_finish_seq(hcam: Int16, pixel_stream: *mut c_void, hbuf: Int16) -> RsBool;
        pub fn pl_exp_abort(hcam: Int16, cam_state: Int16) -> RsBool;
        pub fn pl_exp_stop_cont(hcam: Int16, cam_state: Int16) -> RsBool;
    }
}

use ffi::*;

/// Build a `BackendError` from the current PVCAM error code/message.
fn pvcam_err(context: &str) -> BackendError {
    let code = unsafe { pl_error_code() };
    let mut buf = [0u8; ERROR_MSG_LEN];
    let msg = unsafe {
        if pl_error_message(code, buf.as_mut_ptr()) == PV_OK {
            cstr_to_string(&buf)
        } else {
            String::new()
        }
    };
    BackendError::with_code(code as i32, format!("{context}: {msg} (pvcam code {code})"))
}

/// Convert a NUL-terminated C buffer to a Rust `String` (lossy).
fn cstr_to_string(buf: &[u8]) -> String {
    let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
    String::from_utf8_lossy(&buf[..end]).into_owned()
}

fn map_interface(ifc: i32) -> CommInterface {
    match ifc {
        x if x == PL_CAM_IFC_TYPE_USB => CommInterface::Usb,
        x if x == PL_CAM_IFC_TYPE_USB_1_1 => CommInterface::Usb11,
        x if x == PL_CAM_IFC_TYPE_USB_2_0 => CommInterface::Usb20,
        x if x == PL_CAM_IFC_TYPE_USB_3_0 => CommInterface::Usb30,
        x if x == PL_CAM_IFC_TYPE_USB_3_1 => CommInterface::Usb31,
        x if x == PL_CAM_IFC_TYPE_PCIE => CommInterface::Pcie,
        x if x == PL_CAM_IFC_TYPE_PCIE_X1 => CommInterface::PcieX1,
        x if x == PL_CAM_IFC_TYPE_PCIE_X4 => CommInterface::PcieX4,
        x if x == PL_CAM_IFC_TYPE_PCIE_X8 => CommInterface::PcieX8,
        x if x == PL_CAM_IFC_TYPE_VIRTUAL => CommInterface::Virtual,
        x if x == PL_CAM_IFC_TYPE_ETHERNET => CommInterface::Ethernet,
        _ => CommInterface::Unknown,
    }
}

/// State that the acquisition setup establishes for the polling loop.
struct ArmedAcq {
    geom: FrameGeom,
    image_mode: ImageMode,
    frame_bytes: usize,
    /// Buffer the SDK fills: one frame for seq mode, `circ_frames` frames for
    /// continuous (circular) mode.
    buffer: Vec<u8>,
    /// Continuous (circular-buffer) mode uses `pl_exp_*_cont`.
    continuous_buffer: bool,
    /// Number of frames already delivered from the circular buffer.
    delivered: u32,
}

struct PvcamState {
    armed: Option<ArmedAcq>,
}

/// Real Kinetix camera over the PVCAM SDK.
pub struct PvcamCamera {
    hcam: Int16,
    info: CameraInfo,
    speed_table: Vec<SpdtabPort>,
    pp_features: Vec<PpFeature>,
    state: Mutex<PvcamState>,
    abort: AtomicBool,
    /// Tracks whether `pl_pvcam_init` was called by this process (for uninit).
    library_owned: bool,
}

// PVCAM handles are plain integers and all access is serialized by the actor
// model; the raw pointers used transiently inside calls never escape.
unsafe impl Send for PvcamCamera {}
unsafe impl Sync for PvcamCamera {}

impl PvcamCamera {
    /// Initialize PVCAM (if needed), open camera `device_index`, and read its
    /// static information, speed table and post-processing tree.
    pub fn open(device_index: i32) -> BackendResult<Self> {
        unsafe {
            if pl_pvcam_init() != PV_OK {
                return Err(pvcam_err("pl_pvcam_init"));
            }
        }

        let mut total: Int16 = 0;
        if unsafe { pl_cam_get_total(&mut total) } != PV_OK {
            unsafe { pl_pvcam_uninit() };
            return Err(pvcam_err("pl_cam_get_total"));
        }
        if device_index < 0 || device_index >= total as i32 {
            unsafe { pl_pvcam_uninit() };
            return Err(BackendError::new(format!(
                "camera index {device_index} out of range (found {total} cameras)"
            )));
        }

        let mut name = [0u8; CAM_NAME_LEN];
        if unsafe { pl_cam_get_name(device_index as Int16, name.as_mut_ptr()) } != PV_OK {
            unsafe { pl_pvcam_uninit() };
            return Err(pvcam_err("pl_cam_get_name"));
        }

        let mut hcam: Int16 = -1;
        if unsafe { pl_cam_open(name.as_mut_ptr(), &mut hcam, OPEN_EXCLUSIVE) } != PV_OK {
            unsafe { pl_pvcam_uninit() };
            return Err(pvcam_err("pl_cam_open"));
        }

        let mut cam = PvcamCamera {
            hcam,
            info: CameraInfo {
                cam_name: cstr_to_string(&name),
                model: String::new(),
                vendor: String::new(),
                serial_number: String::new(),
                firmware_version: String::new(),
                sdk_version: String::new(),
                interface: CommInterface::Unknown,
                sensor_res_x: 0,
                sensor_res_y: 0,
            },
            speed_table: Vec::new(),
            pp_features: Vec::new(),
            state: Mutex::new(PvcamState { armed: None }),
            abort: AtomicBool::new(false),
            library_owned: true,
        };

        if let Err(e) = cam.read_info() {
            cam.close_inner();
            return Err(e);
        }
        cam.speed_table = cam.read_speed_table().unwrap_or_default();
        cam.pp_features = cam.read_pp_features().unwrap_or_default();
        Ok(cam)
    }

    fn read_info(&mut self) -> BackendResult<()> {
        self.info.vendor = self.get_str(PARAM_VENDOR_NAME).unwrap_or_default();
        self.info.model = self.get_str(PARAM_PRODUCT_NAME).unwrap_or_default();
        // ADSerialNumber: the camera-head alpha serial (NEW upstream). OLD read
        // PARAM_CAMERA_PART_NUMBER here, which is the part number, not the serial.
        self.info.serial_number = self.get_str(PARAM_HEAD_SER_NUM_ALPHA).unwrap_or_default();

        let fw: Uns16 = self.get_param_scalar(PARAM_CAM_FW_VERSION, ATTR_CURRENT)?;
        self.info.firmware_version = format!("{}.{}", (fw >> 8) & 0xff, fw & 0xff);

        let mut ver: Uns16 = 0;
        if unsafe { pl_pvcam_get_ver(&mut ver) } == PV_OK {
            self.info.sdk_version =
                format!("{}.{}.{}", (ver >> 8) & 0xff, (ver >> 4) & 0xf, ver & 0xf);
        }

        let ifc: Int32 = self.get_param_scalar(PARAM_CAM_INTERFACE_TYPE, ATTR_CURRENT)?;
        self.info.interface = map_interface(ifc);

        self.info.sensor_res_x = self.get_param_scalar::<Uns16>(PARAM_SER_SIZE, ATTR_CURRENT)?;
        self.info.sensor_res_y = self.get_param_scalar::<Uns16>(PARAM_PAR_SIZE, ATTR_CURRENT)?;
        Ok(())
    }

    /// Read a fixed-size scalar parameter attribute.
    fn get_param_scalar<T: Copy + Default>(&self, pid: Uns32, attr: Int16) -> BackendResult<T> {
        let mut value = T::default();
        let ok = unsafe { pl_get_param(self.hcam, pid, attr, &mut value as *mut T as *mut c_void) };
        if ok != PV_OK {
            return Err(pvcam_err("pl_get_param"));
        }
        Ok(value)
    }

    fn set_param_scalar<T: Copy>(&self, pid: Uns32, mut value: T) -> BackendResult<()> {
        let ok = unsafe { pl_set_param(self.hcam, pid, &mut value as *mut T as *mut c_void) };
        if ok != PV_OK {
            return Err(pvcam_err("pl_set_param"));
        }
        Ok(())
    }

    /// Read a `TYPE_CHAR_PTR` parameter (length from `ATTR_COUNT`).
    fn get_str(&self, pid: Uns32) -> BackendResult<String> {
        let count: Uns32 = self.get_param_scalar(pid, ATTR_COUNT)?;
        let mut buf = vec![0u8; (count as usize).max(1) + 1];
        let ok = unsafe {
            pl_get_param(
                self.hcam,
                pid,
                ATTR_CURRENT,
                buf.as_mut_ptr() as *mut c_void,
            )
        };
        if ok != PV_OK {
            return Err(pvcam_err("pl_get_param(str)"));
        }
        Ok(cstr_to_string(&buf))
    }

    /// Read one enum entry: `(value, description)`.
    fn get_enum(&self, pid: Uns32, index: u32) -> BackendResult<(i32, String)> {
        let mut len: Uns32 = 0;
        if unsafe { pl_enum_str_length(self.hcam, pid, index, &mut len) } != PV_OK {
            return Err(pvcam_err("pl_enum_str_length"));
        }
        let mut desc = vec![0u8; (len as usize) + 1];
        let mut value: Int32 = 0;
        let ok = unsafe {
            pl_get_enum_param(
                self.hcam,
                pid,
                index,
                &mut value,
                desc.as_mut_ptr(),
                len + 1,
            )
        };
        if ok != PV_OK {
            return Err(pvcam_err("pl_get_enum_param"));
        }
        Ok((value, cstr_to_string(&desc)))
    }

    /// Enumerate the readout-port / speed / gain tree (C++ `getSpeedTable`).
    fn read_speed_table(&self) -> BackendResult<Vec<SpdtabPort>> {
        let port_count: Uns32 = self.get_param_scalar(PARAM_READOUT_PORT, ATTR_COUNT)?;
        let mut ports = Vec::with_capacity(port_count as usize);

        for pi in 0..port_count {
            let (port_value, port_name) = self.get_enum(PARAM_READOUT_PORT, pi)?;
            self.set_param_scalar(PARAM_READOUT_PORT, port_value)?;

            let speed_count: Uns32 = self.get_param_scalar(PARAM_SPDTAB_INDEX, ATTR_COUNT)?;
            let mut speeds = Vec::with_capacity(speed_count as usize);

            for si in 0..speed_count {
                self.set_param_scalar(PARAM_SPDTAB_INDEX, si as Int16)?;
                let pix_time: Uns16 = self.get_param_scalar(PARAM_PIX_TIME, ATTR_CURRENT)?;

                let gain_min: Int16 = self.get_param_scalar(PARAM_GAIN_INDEX, ATTR_MIN)?;
                let gain_max: Int16 = self.get_param_scalar(PARAM_GAIN_INDEX, ATTR_MAX)?;
                let mut gains = Vec::new();
                for gi in gain_min..=gain_max {
                    self.set_param_scalar(PARAM_GAIN_INDEX, gi)?;
                    let bit_depth: Int16 = self.get_param_scalar(PARAM_BIT_DEPTH, ATTR_CURRENT)?;
                    let name = self.get_str(PARAM_GAIN_NAME).unwrap_or_default();
                    gains.push(SpdtabGain {
                        index: gi as i32,
                        name,
                        bit_depth,
                    });
                }

                speeds.push(SpdtabSpeed {
                    index: si as i32,
                    pix_time_ns: pix_time,
                    gains,
                });
            }

            ports.push(SpdtabPort {
                value: port_value,
                name: port_name,
                speeds,
            });
        }
        Ok(ports)
    }

    /// Enumerate the post-processing feature/parameter tree (C++ `getPpTree`).
    fn read_pp_features(&self) -> BackendResult<Vec<PpFeature>> {
        // ATTR_AVAIL gates whether PP exists at all.
        let avail: RsBool = self
            .get_param_scalar(PARAM_PP_INDEX, ATTR_AVAIL)
            .unwrap_or(0);
        if avail != PV_OK {
            return Ok(Vec::new());
        }
        let feat_count: Uns32 = self.get_param_scalar(PARAM_PP_INDEX, ATTR_COUNT)?;
        let mut features = Vec::with_capacity(feat_count as usize);

        for fi in 0..feat_count {
            self.set_param_scalar(PARAM_PP_INDEX, fi as Int16)?;
            let id: Uns16 = self.get_param_scalar(PARAM_PP_FEAT_ID, ATTR_CURRENT)?;
            let name = self.get_str(PARAM_PP_FEAT_NAME).unwrap_or_default();

            let param_count: Uns32 = self.get_param_scalar(PARAM_PP_PARAM_INDEX, ATTR_COUNT)?;
            let mut parameters = Vec::with_capacity(param_count as usize);
            for pi in 0..param_count {
                self.set_param_scalar(PARAM_PP_PARAM_INDEX, pi as Int16)?;
                let pid: Uns16 = self.get_param_scalar(PARAM_PP_PARAM_ID, ATTR_CURRENT)?;
                let pname = self.get_str(PARAM_PP_PARAM_NAME).unwrap_or_default();
                let min_value: Uns32 = self.get_param_scalar(PARAM_PP_PARAM, ATTR_MIN)?;
                let max_value: Uns32 = self.get_param_scalar(PARAM_PP_PARAM, ATTR_MAX)?;
                let def_value: Uns32 = self.get_param_scalar(PARAM_PP_PARAM, ATTR_DEFAULT)?;
                parameters.push(PpParameter {
                    index: pi as i16,
                    id: pid as u32,
                    name: pname,
                    min_value,
                    max_value,
                    def_value,
                });
            }

            features.push(PpFeature {
                index: fi as i16,
                id: id as u32,
                name,
                parameters,
            });
        }
        let _ = MAX_PP_NAME_LEN; // documented buffer cap; get_str sizes dynamically.
        Ok(features)
    }

    /// Select a PP feature+param pair as the active one.
    fn select_pp(&self, feat_idx: i16, param_idx: i16) -> BackendResult<()> {
        self.set_param_scalar(PARAM_PP_INDEX, feat_idx)?;
        self.set_param_scalar(PARAM_PP_PARAM_INDEX, param_idx)?;
        Ok(())
    }

    fn close_inner(&mut self) {
        unsafe {
            pl_cam_close(self.hcam);
            if self.library_owned {
                pl_pvcam_uninit();
            }
        }
        self.library_owned = false;
    }
}

impl Drop for PvcamCamera {
    fn drop(&mut self) {
        // Best-effort hardware teardown; abort any running acquisition first.
        unsafe {
            pl_exp_abort(self.hcam, CCS_HALT);
        }
        self.close_inner();
    }
}

/// Copy one SDK frame into an array from the driver's pool: C++'s `memcpy`
/// from `eofFrame` into `pArray`, the only copy a frame takes.
fn copy_frame(pool: &DriverPool, geom: &FrameGeom, bytes: &[u8]) -> BackendResult<DriverArray> {
    let n = bytes.len() - bytes.len() % geom.data_type.element_size();
    let mut frame = geom.alloc_frame(pool, n)?;
    frame
        .fill()
        .data_mut()
        .as_u8_slice_mut()
        .copy_from_slice(&bytes[..n]);
    Ok(frame)
}

impl CameraBackend for PvcamCamera {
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
        if !info.valid {
            return Ok(info);
        }
        let Some(port) = self.speed_table.get(sel.port_idx) else {
            return Ok(compute_mode_info(&self.speed_table, sel));
        };
        // Apply port → speed → gain to hardware (C++ selectSpeedTableMode).
        self.set_param_scalar(PARAM_READOUT_PORT, port.value as Int32)?;
        self.set_param_scalar(PARAM_SPDTAB_INDEX, sel.speed_idx as Int16)?;
        let gain_index = port
            .speeds
            .get(sel.speed_idx)
            .and_then(|s| s.gains.get(sel.gain_idx))
            .map(|g| g.index)
            .unwrap_or(1);
        self.set_param_scalar(PARAM_GAIN_INDEX, gain_index as Int16)?;

        // Force the image format to match the gain bit depth.
        let fmt = match ImageFormat::from_bit_depth(info.bit_depth) {
            ImageFormat::Mono8 => PL_IMAGE_FORMAT_MONO8,
            ImageFormat::Mono16 => PL_IMAGE_FORMAT_MONO16,
        };
        let _ = self.set_param_scalar(PARAM_IMAGE_FORMAT, fmt);
        Ok(info)
    }

    fn temperature(&self) -> BackendResult<f64> {
        // PARAM_TEMP is in hundredths of a degree C.
        let raw: Int16 = self.get_param_scalar(PARAM_TEMP, ATTR_CURRENT)?;
        Ok(raw as f64 / 100.0)
    }

    fn set_fan_speed(&self, value: i32) -> BackendResult<()> {
        // PARAM_FAN_SPEED_SETPOINT is a TYPE_ENUM; pl_set_param takes the enum
        // ordinal as int32 (C++ passes `&value` with `value` an `int`).
        self.set_param_scalar(PARAM_FAN_SPEED_SETPOINT, value as Int32)
    }

    fn get_pp(&self, feat_idx: i16, param_idx: i16) -> BackendResult<u32> {
        self.select_pp(feat_idx, param_idx)?;
        self.get_param_scalar(PARAM_PP_PARAM, ATTR_CURRENT)
    }

    fn set_pp(&self, feat_idx: i16, param_idx: i16, value: u32) -> BackendResult<()> {
        self.select_pp(feat_idx, param_idx)?;
        self.set_param_scalar::<Uns32>(PARAM_PP_PARAM, value)
    }

    fn pp_reset(&self) -> BackendResult<()> {
        if unsafe { pl_pp_reset(self.hcam) } != PV_OK {
            return Err(pvcam_err("pl_pp_reset"));
        }
        Ok(())
    }

    fn acq_setup(&self, cfg: &AcqConfig) -> BackendResult<FrameGeom> {
        let rgn = RgnType {
            s1: cfg.region.s1,
            s2: cfg.region.s2,
            sbin: cfg.region.sbin,
            p1: cfg.region.p1,
            p2: cfg.region.p2,
            pbin: cfg.region.pbin,
        };
        // exp_mode = trigger | expose-out (C++ ORs the two enums).
        let trig = match cfg.trigger {
            crate::types::TriggerMode::Internal => EXT_TRIG_INTERNAL,
            crate::types::TriggerMode::Edge => EXT_TRIG_EDGE_RISING,
            crate::types::TriggerMode::Gate => EXT_TRIG_LEVEL,
        };
        let expose_out = if cfg.expose_out_mode == 0 {
            EXPOSE_OUT_FIRST_ROW
        } else {
            cfg.expose_out_mode as Int16
        };
        let exp_mode = trig | expose_out;

        // Match the camera's exposure resolution to the request, then hand it
        // the exposure value in that unit (C++ setMinExpRes + the
        // `exposureTime * pow(1000, minExpRes)` arg). The two MUST agree, so a
        // single owner (this call) applies both: PARAM_EXP_RES first, then the
        // exposure value below. The EPICS menu order is not the PVCAM enum
        // order, so remap explicitly.
        let exp_res = match cfg.min_exp_res {
            MinExpRes::Seconds => EXP_RES_ONE_SEC,
            MinExpRes::Milliseconds => EXP_RES_ONE_MILLISEC,
            MinExpRes::Microseconds => EXP_RES_ONE_MICROSEC,
        };
        self.set_param_scalar(PARAM_EXP_RES, exp_res)?;

        let data_type = {
            // Image format chosen by the last select_mode.
            let fmt: Int32 = self
                .get_param_scalar(PARAM_IMAGE_FORMAT, ATTR_CURRENT)
                .unwrap_or(PL_IMAGE_FORMAT_MONO16);
            if fmt == PL_IMAGE_FORMAT_MONO8 {
                NDDataType::UInt8
            } else {
                NDDataType::UInt16
            }
        };

        self.abort.store(false, Ordering::SeqCst);
        let continuous_buffer = matches!(cfg.image_mode, ImageMode::Multiple);
        let mut frame_bytes: Uns32 = 0;

        if continuous_buffer {
            let ok = unsafe {
                pl_exp_setup_cont(
                    self.hcam,
                    1,
                    &rgn,
                    exp_mode,
                    cfg.exposure_units,
                    &mut frame_bytes,
                    CIRC_OVERWRITE,
                )
            };
            if ok != PV_OK {
                return Err(pvcam_err("pl_exp_setup_cont"));
            }
        } else {
            let ok = unsafe {
                pl_exp_setup_seq(
                    self.hcam,
                    1,
                    1,
                    &rgn,
                    exp_mode,
                    cfg.exposure_units,
                    &mut frame_bytes,
                )
            };
            if ok != PV_OK {
                return Err(pvcam_err("pl_exp_setup_seq"));
            }
        }

        let frame_bytes = frame_bytes as usize;
        let geom = FrameGeom {
            width: cfg.region.width(),
            height: cfg.region.height(),
            data_type,
        };

        let buf_frames = if continuous_buffer {
            cfg.circ_buffer_frames.max(1) as usize
        } else {
            1
        };
        let buffer = vec![0u8; frame_bytes * buf_frames];

        let mut state = self.state.lock();
        state.armed = Some(ArmedAcq {
            geom,
            image_mode: cfg.image_mode,
            frame_bytes,
            buffer,
            continuous_buffer,
            delivered: 0,
        });
        Ok(geom)
    }

    fn acq_start(&self) -> BackendResult<()> {
        let mut state = self.state.lock();
        let armed = state
            .armed
            .as_mut()
            .ok_or_else(|| BackendError::new("acq_start before acq_setup"))?;
        let ptr = armed.buffer.as_mut_ptr() as *mut c_void;
        let total = armed.buffer.len() as Uns32;
        let ok = if armed.continuous_buffer {
            unsafe { pl_exp_start_cont(self.hcam, ptr, total) }
        } else {
            unsafe { pl_exp_start_seq(self.hcam, ptr) }
        };
        if ok != PV_OK {
            return Err(pvcam_err("pl_exp_start"));
        }
        Ok(())
    }

    fn acq_wait_frame(&self, timeout: Duration, pool: &DriverPool) -> FrameOutcome {
        let deadline = Instant::now() + timeout;
        loop {
            if self.abort.load(Ordering::SeqCst) {
                return FrameOutcome::Aborted;
            }
            if Instant::now() >= deadline {
                return FrameOutcome::Timeout;
            }

            let mut status: Int16 = 0;
            let mut bytes: Uns32 = 0;

            let mut state = self.state.lock();
            let Some(armed) = state.armed.as_mut() else {
                return FrameOutcome::Error(BackendError::new("not armed"));
            };

            if armed.continuous_buffer {
                let mut buf_cnt: Uns32 = 0;
                let ok = unsafe {
                    pl_exp_check_cont_status(self.hcam, &mut status, &mut bytes, &mut buf_cnt)
                };
                if ok != PV_OK {
                    return FrameOutcome::Error(pvcam_err("pl_exp_check_cont_status"));
                }
                if status == READOUT_FAILED {
                    return FrameOutcome::Error(pvcam_err("readout failed"));
                }
                if buf_cnt > armed.delivered {
                    armed.delivered = buf_cnt;
                    let mut frame_ptr: *mut c_void = std::ptr::null_mut();
                    if unsafe { pl_exp_get_latest_frame(self.hcam, &mut frame_ptr) } != PV_OK
                        || frame_ptr.is_null()
                    {
                        return FrameOutcome::Error(pvcam_err("pl_exp_get_latest_frame"));
                    }
                    let n = armed.frame_bytes;
                    let slice = unsafe { std::slice::from_raw_parts(frame_ptr as *const u8, n) };
                    return match copy_frame(pool, &armed.geom, slice) {
                        Ok(frame) => FrameOutcome::Frame(frame),
                        Err(e) => FrameOutcome::Error(e),
                    };
                }
            } else {
                let ok = unsafe { pl_exp_check_status(self.hcam, &mut status, &mut bytes) };
                if ok != PV_OK {
                    return FrameOutcome::Error(pvcam_err("pl_exp_check_status"));
                }
                if status == READOUT_FAILED {
                    return FrameOutcome::Error(pvcam_err("readout failed"));
                }
                if status == READOUT_COMPLETE {
                    let n = armed.frame_bytes;
                    let frame = match copy_frame(pool, &armed.geom, &armed.buffer[..n]) {
                        Ok(frame) => frame,
                        Err(e) => return FrameOutcome::Error(e),
                    };
                    let continuous = matches!(armed.image_mode, ImageMode::Continuous);
                    let ptr = armed.buffer.as_mut_ptr() as *mut c_void;
                    drop(state);
                    // Continuous (seq) re-arms for the next frame; Single leaves
                    // the sequence finished for acq_stop to clean up.
                    if continuous {
                        unsafe {
                            pl_exp_finish_seq(self.hcam, ptr, 0);
                            if pl_exp_start_seq(self.hcam, ptr) != PV_OK {
                                return FrameOutcome::Error(pvcam_err("pl_exp_start_seq(re-arm)"));
                            }
                        }
                    }
                    return FrameOutcome::Frame(frame);
                }
            }
            drop(state);
            std::thread::sleep(Duration::from_millis(1));
        }
    }

    fn acq_stop(&self) -> BackendResult<()> {
        let mut state = self.state.lock();
        let continuous = state
            .armed
            .as_ref()
            .map(|a| a.continuous_buffer)
            .unwrap_or(false);
        let ptr = state
            .armed
            .as_mut()
            .map(|a| a.buffer.as_mut_ptr() as *mut c_void);

        unsafe {
            if continuous {
                pl_exp_stop_cont(self.hcam, CCS_HALT);
            } else {
                pl_exp_abort(self.hcam, CCS_HALT);
                if let Some(p) = ptr {
                    pl_exp_finish_seq(self.hcam, p, 0);
                }
            }
        }
        state.armed = None;
        Ok(())
    }

    fn request_abort(&self) {
        self.abort.store(true, Ordering::SeqCst);
    }
}
