//! Plain-Rust domain types shared by the driver and the camera backends.
//!
//! These mirror the enums and small structs from the C++ `ADKinetix.h` /
//! `ADKinetixDS.h`, but expressed as Rust types that do not depend on the
//! PVCAM headers. The FFI backend translates between these and the raw PVCAM
//! constants; the simulation backend uses them directly.

use std::time::Duration;

use ad_core_rs::ndarray::NDDataType;

/// EPICS-facing trigger mode (`KINETIX_TRIGGER_MODE` in `ADKinetix.h`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum TriggerMode {
    Internal = 0,
    Edge = 1,
    Gate = 2,
}

impl TriggerMode {
    pub fn from_i32(v: i32) -> Self {
        match v {
            1 => Self::Edge,
            2 => Self::Gate,
            _ => Self::Internal,
        }
    }
}

/// Minimum exposure-time resolution (`KINETIX_MIN_EXP_RES`, NEW upstream's
/// `setMinExpRes`). Selects the unit the exposure time is handed to PVCAM in.
///
/// The exposure value passed to `pl_exp_setup_*` is the acquire time in seconds
/// times [`units_per_second`](Self::units_per_second) truncated to an integer
/// (C++ `(uns32)(exposureTime * pow(1000, minExpRes))`); the FFI backend also
/// sets the camera's `PARAM_EXP_RES` to the matching resolution so the value is
/// read in the right unit.
///
/// The discriminants are the EPICS menu values (S=0, MS=1, US=2). They do
/// **not** equal the PVCAM `EXP_RES_*` constants
/// (`MILLISEC=0`, `MICROSEC=1`, `SEC=2`) — `pvcam.rs` remaps them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum MinExpRes {
    Seconds = 0,
    Milliseconds = 1,
    Microseconds = 2,
}

impl MinExpRes {
    pub fn from_i32(v: i32) -> Self {
        match v {
            0 => Self::Seconds,
            2 => Self::Microseconds,
            _ => Self::Milliseconds,
        }
    }

    /// Number of resolution units in one second (C++ `pow(1000, minExpRes)`).
    pub fn units_per_second(self) -> u32 {
        match self {
            Self::Seconds => 1,
            Self::Milliseconds => 1_000,
            Self::Microseconds => 1_000_000,
        }
    }

    /// Exposure time in seconds as an integer count of this unit — exactly the
    /// `pl_exp_setup_*` exposure argument
    /// (C++ `(uns32)(exposureTime * pow(1000, minExpRes))`).
    pub fn exposure_units(self, seconds: f64) -> u32 {
        (seconds.max(0.0) * self.units_per_second() as f64) as u32
    }

    /// Recover a real exposure [`Duration`] from a unit count — used by the
    /// simulation backend, which waits in wall-clock time.
    pub fn duration_for_units(self, units: u32) -> Duration {
        Duration::from_secs_f64(units as f64 / self.units_per_second() as f64)
    }
}

/// Communication interface reported by the camera
/// (`KINETIX_COMM_INTERFACE` in `ADKinetix.h`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum CommInterface {
    Unknown = 0,
    Usb = 1,
    Usb11 = 2,
    Usb20 = 3,
    Usb30 = 4,
    Usb31 = 5,
    Pcie = 6,
    PcieX1 = 7,
    PcieX4 = 8,
    PcieX8 = 9,
    Virtual = 10,
    Ethernet = 11,
}

/// Pixel/image format reported by the camera after acquisition setup.
///
/// PVCAM reports many formats; this driver only handles the monochrome ones
/// that the C++ driver supported (`PL_IMAGE_FORMAT_MONO8` / `MONO16`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImageFormat {
    Mono8,
    Mono16,
}

impl ImageFormat {
    /// areaDetector data type for this image format.
    pub fn nd_data_type(self) -> NDDataType {
        match self {
            Self::Mono8 => NDDataType::UInt8,
            Self::Mono16 => NDDataType::UInt16,
        }
    }

    /// Image format implied by a gain's bit depth (C++ `selectSpeedTableMode`:
    /// bit depth 8 ⇒ MONO8, otherwise MONO16).
    pub fn from_bit_depth(bit_depth: i16) -> Self {
        if bit_depth == 8 {
            Self::Mono8
        } else {
            Self::Mono16
        }
    }
}

/// Sensor region of interest + binning (mirrors PVCAM `rgn_type`).
///
/// `s1`/`s2` are the serial (X) start/stop pixels (inclusive), `p1`/`p2` the
/// parallel (Y) start/stop pixels (inclusive), `sbin`/`pbin` the binning
/// factors. This matches `ADKinetix::updateCameraRegion`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Region {
    pub s1: u16,
    pub s2: u16,
    pub sbin: u16,
    pub p1: u16,
    pub p2: u16,
    pub pbin: u16,
}

impl Region {
    /// Width in (binned) pixels — C++ `getCurrentFrameDimensions` dim[0].
    pub fn width(&self) -> usize {
        let sbin = self.sbin.max(1);
        ((self.s2 as i32 - self.s1 as i32 + 1).max(0) as usize) / sbin as usize
    }

    /// Height in (binned) pixels — C++ `getCurrentFrameDimensions` dim[1].
    pub fn height(&self) -> usize {
        let pbin = self.pbin.max(1);
        ((self.p2 as i32 - self.p1 as i32 + 1).max(0) as usize) / pbin as usize
    }

    /// Build a region from areaDetector ROI parameters (raw, as read from
    /// `ADMinX`/`ADSizeX`/`ADBinX` and the Y equivalents).
    ///
    /// `min_*` is the first readout pixel, `size_*` the readout extent, `bin_*`
    /// the binning. The PVCAM stop pixel is **inclusive**, so the stop is
    /// `s2 = min + size - 1` — the start offset MUST be added. Using `size - 1`
    /// (as OLD ADKinetix did) mis-sizes any ROI with a non-zero origin and only
    /// coincides at full frame (`min == 0`); NEW upstream
    /// (`updateCameraRegion`: `stop = start + size`) is matched here.
    ///
    /// Inputs are clamped: `min >= 0`, `size >= 1`, `bin >= 1`, so the result
    /// always satisfies `s2 >= s1` / `p2 >= p1`.
    pub fn from_ad_roi(
        min_x: i32,
        size_x: i32,
        bin_x: i32,
        min_y: i32,
        size_y: i32,
        bin_y: i32,
    ) -> Self {
        let s1 = min_x.max(0) as u16;
        let p1 = min_y.max(0) as u16;
        Self {
            s1,
            s2: s1.saturating_add(size_x.max(1) as u16).saturating_sub(1),
            sbin: bin_x.max(1) as u16,
            p1,
            p2: p1.saturating_add(size_y.max(1) as u16).saturating_sub(1),
            pbin: bin_y.max(1) as u16,
        }
    }
}

/// One gain entry under a speed (`SpdtabGain` in `ADKinetixDS.h`).
#[derive(Debug, Clone)]
pub struct SpdtabGain {
    /// 1-based gain index.
    pub index: i32,
    pub name: String,
    pub bit_depth: i16,
}

/// One readout-rate entry under a port (`SpdtabSpeed`).
#[derive(Debug, Clone)]
pub struct SpdtabSpeed {
    /// 0-based speed index.
    pub index: i32,
    pub pix_time_ns: u16,
    pub gains: Vec<SpdtabGain>,
}

/// One readout-port entry (`SpdtabPort`).
#[derive(Debug, Clone)]
pub struct SpdtabPort {
    /// PVCAM enum value of the port (not necessarily zero-based).
    pub value: i32,
    pub name: String,
    pub speeds: Vec<SpdtabSpeed>,
}

/// Selection into the speed table (port / speed / gain indices).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModeSelection {
    pub port_idx: usize,
    pub speed_idx: usize,
    pub gain_idx: usize,
}

/// Result of applying a [`ModeSelection`] (`selectSpeedTableMode` /
/// `updateReadoutPortDesc`).
#[derive(Debug, Clone)]
pub struct ModeInfo {
    pub valid: bool,
    pub data_type: NDDataType,
    pub bit_depth: i16,
    pub pix_time_ns: u16,
    /// "Mode: <port> @ <nspp> nspp w/ <bpp> bpp" readout-mode summary.
    pub readout_mode: String,
    pub port_desc: String,
    pub speed_desc: String,
    pub gain_desc: String,
}

/// Static information about an opened camera (C++ collects this in the
/// constructor).
#[derive(Debug, Clone)]
pub struct CameraInfo {
    pub cam_name: String,
    pub model: String,
    pub vendor: String,
    pub serial_number: String,
    pub firmware_version: String,
    pub sdk_version: String,
    pub interface: CommInterface,
    pub sensor_res_x: u16,
    pub sensor_res_y: u16,
}

/// One post-processing parameter (`PvcamPpParameter`).
#[derive(Debug, Clone)]
pub struct PpParameter {
    pub index: i16,
    pub id: u32,
    pub name: String,
    pub min_value: u32,
    pub max_value: u32,
    pub def_value: u32,
}

/// One post-processing feature with its parameters (`PvcamPpFeature`).
#[derive(Debug, Clone)]
pub struct PpFeature {
    pub index: i16,
    pub id: u32,
    pub name: String,
    pub parameters: Vec<PpParameter>,
}

/// Compute [`ModeInfo`] for a selection against a speed table.
///
/// Mirrors `updateReadoutPortDesc` + the description building in
/// `selectSpeedTableMode`: it builds the port/speed/gain description strings and
/// resolves the data type from the selected gain's bit depth. It does **not**
/// touch hardware — the driver uses it for read-back display, the backend's
/// `select_mode` uses it after applying the selection.
pub fn compute_mode_info(table: &[SpdtabPort], sel: ModeSelection) -> ModeInfo {
    let port = table.get(sel.port_idx);
    let speed = port.and_then(|p| p.speeds.get(sel.speed_idx));
    let gain = speed.and_then(|s| s.gains.get(sel.gain_idx));

    match (port, speed, gain) {
        (Some(port), Some(speed), Some(gain)) => {
            let fmt = ImageFormat::from_bit_depth(gain.bit_depth);
            ModeInfo {
                valid: true,
                data_type: fmt.nd_data_type(),
                bit_depth: gain.bit_depth,
                pix_time_ns: speed.pix_time_ns,
                readout_mode: format!(
                    "Mode: {} @ {} nspp w/ {} bpp",
                    port.name, speed.pix_time_ns, gain.bit_depth
                ),
                port_desc: port.name.clone(),
                speed_desc: format!("Pixel time: {} ns", speed.pix_time_ns),
                gain_desc: format!("{}, {} bpp", gain.name, gain.bit_depth),
            }
        }
        _ => ModeInfo {
            valid: false,
            data_type: NDDataType::UInt16,
            bit_depth: 16,
            pix_time_ns: 0,
            readout_mode: "Invalid".into(),
            port_desc: port
                .map(|p| p.name.clone())
                .unwrap_or_else(|| "Not Available".into()),
            speed_desc: "Invalid".into(),
            gain_desc: "Invalid".into(),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::{MinExpRes, Region};

    #[test]
    fn from_ad_roi_adds_start_offset_to_stop() {
        // Full frame (MinX = 0): stop = size - 1, behaviour unchanged.
        let full = Region::from_ad_roi(0, 512, 1, 0, 480, 1);
        assert_eq!((full.s1, full.s2), (0, 511));
        assert_eq!((full.p1, full.p2), (0, 479));
        assert_eq!((full.width(), full.height()), (512, 480));

        // Offset ROI (the bug): readout extent MUST equal ADSizeX/ADSizeY
        // regardless of the origin — i.e. stop = min + size - 1, not size - 1.
        let roi = Region::from_ad_roi(100, 512, 1, 40, 480, 1);
        assert_eq!((roi.s1, roi.s2), (100, 611));
        assert_eq!((roi.p1, roi.p2), (40, 519));
        assert_eq!((roi.width(), roi.height()), (512, 480));

        // Binning divides the (offset) extent, not the absolute stop.
        let binned = Region::from_ad_roi(100, 512, 2, 40, 480, 4);
        assert_eq!((binned.s1, binned.s2), (100, 611));
        assert_eq!((binned.width(), binned.height()), (256, 120));

        // Clamps: min floored to 0, size to 1, bin to 1; never s2 < s1.
        let clamped = Region::from_ad_roi(-5, 0, 0, -5, 0, 0);
        assert_eq!((clamped.s1, clamped.s2), (0, 0));
        assert!(clamped.s2 >= clamped.s1 && clamped.p2 >= clamped.p1);
        assert_eq!((clamped.width(), clamped.height()), (1, 1));
    }

    #[test]
    fn min_exp_res_from_i32_maps_menu_values() {
        assert_eq!(MinExpRes::from_i32(0), MinExpRes::Seconds);
        assert_eq!(MinExpRes::from_i32(1), MinExpRes::Milliseconds);
        assert_eq!(MinExpRes::from_i32(2), MinExpRes::Microseconds);
        // Out-of-range collapses to the default (ms), never panics.
        assert_eq!(MinExpRes::from_i32(7), MinExpRes::Milliseconds);
        assert_eq!(MinExpRes::from_i32(-1), MinExpRes::Milliseconds);
    }

    #[test]
    fn exposure_units_scales_seconds_per_resolution() {
        // 2.5 s expressed in each unit (C++ exposureTime * pow(1000, n)).
        assert_eq!(MinExpRes::Seconds.exposure_units(2.5), 2); // truncates 2.5 -> 2 s
        assert_eq!(MinExpRes::Milliseconds.exposure_units(2.5), 2_500);
        assert_eq!(MinExpRes::Microseconds.exposure_units(2.5), 2_500_000);
    }

    #[test]
    fn exposure_units_boundary_sub_unit_truncates_to_zero() {
        // A 1 ms request at second resolution truncates to 0 (matches the C++
        // (uns32) cast); at us resolution it is exact.
        assert_eq!(MinExpRes::Seconds.exposure_units(0.001), 0);
        assert_eq!(MinExpRes::Microseconds.exposure_units(0.001), 1_000);
        // Negative/zero exposure never underflows.
        assert_eq!(MinExpRes::Milliseconds.exposure_units(-1.0), 0);
        assert_eq!(MinExpRes::Milliseconds.exposure_units(0.0), 0);
    }

    #[test]
    fn duration_for_units_inverts_exposure_units() {
        // The simulation backend recovers the real wall-clock exposure.
        let secs = 0.25;
        for res in [
            MinExpRes::Seconds,
            MinExpRes::Milliseconds,
            MinExpRes::Microseconds,
        ] {
            let units = res.exposure_units(secs);
            let back = res.duration_for_units(units).as_secs_f64();
            // Within one unit of truncation error.
            let tol = 1.0 / res.units_per_second() as f64;
            assert!(
                (back - secs).abs() <= tol,
                "{res:?}: {back} vs {secs} (tol {tol})"
            );
        }
    }
}
