//! Kinetix-specific parameters (on top of the standard AD/NDArray params) and
//! the per-acquisition configuration snapshot.

use asyn_rs::error::{AsynError, AsynResult};
use asyn_rs::param::ParamType;
use asyn_rs::port::PortDriverBase;
use asyn_rs::port_handle::PortHandle;

use ad_core_rs::driver::ImageMode;
use ad_core_rs::params::ADBaseParams;

use crate::types::{MinExpRes, Region, TriggerMode};

/// Indices of the Kinetix-specific parameters (mirrors the `createParam`
/// block in the C++ `ADKinetix` constructor).
#[derive(Clone, Copy)]
pub struct KinetixParams {
    pub temperature: usize,
    pub fan_speed: usize,
    pub comm_interface: usize,
    pub stop_acq_on_timeout: usize,
    pub wait_for_frame_timeout: usize,
    pub min_exp_res: usize,

    pub readout_mode: usize,
    pub apply_readout_mode: usize,
    pub mode_valid: usize,
    pub readout_port_idx: usize,
    pub readout_port_desc: usize,
    pub speed_idx: usize,
    pub speed_desc: usize,
    pub gain_idx: usize,
    pub gain_desc: usize,
    pub expose_out_mode: usize,

    // Post-processing: despeckle bright/dark, large-cluster, frame-average.
    pub des_brt_low_enable: usize,
    pub des_brt_low_thres: usize,
    pub des_brt_high_enable: usize,
    pub des_brt_high_thres: usize,
    pub des_brt_high_min_adu_aff: usize,
    pub des_dark_low_enable: usize,
    pub des_dark_low_thres: usize,
    pub des_dark_high_enable: usize,
    pub des_dark_high_thres: usize,
    pub des_dark_high_min_adu_aff: usize,
    pub lg_cluster_corr_enable: usize,
    pub frm_avg_enable: usize,
    pub frm_avg_cnt: usize,
    pub rst_pp_set: usize,
}

impl KinetixParams {
    pub fn create(base: &mut PortDriverBase) -> AsynResult<Self> {
        Ok(Self {
            temperature: base.create_param("KINETIX_TEMP", ParamType::Float64)?,
            fan_speed: base.create_param("KINETIX_FAN_SPEED", ParamType::Int32)?,
            comm_interface: base.create_param("KINETIX_INTERFACE", ParamType::Int32)?,
            stop_acq_on_timeout: base.create_param("KINETIX_STOP_ACQ_ON_TO", ParamType::Int32)?,
            wait_for_frame_timeout: base
                .create_param("KINETIX_WAIT_FOR_FRAME_TO", ParamType::Int32)?,
            min_exp_res: base.create_param("KINETIX_MIN_EXP_RES", ParamType::Int32)?,

            readout_mode: base.create_param("KINETIX_READOUT_MODE", ParamType::Octet)?,
            apply_readout_mode: base.create_param("KINETIX_APPLY_MODE", ParamType::Int32)?,
            mode_valid: base.create_param("KINETIX_MODE_VALID", ParamType::Int32)?,
            readout_port_idx: base.create_param("KINETIX_READOUT_PORT_IDX", ParamType::Int32)?,
            readout_port_desc: base.create_param("KINETIX_READOUT_PORT_DESC", ParamType::Octet)?,
            speed_idx: base.create_param("KINETIX_SPEED_IDX", ParamType::Int32)?,
            speed_desc: base.create_param("KINETIX_SPEED_DESC", ParamType::Octet)?,
            gain_idx: base.create_param("KINETIX_GAIN_IDX", ParamType::Int32)?,
            gain_desc: base.create_param("KINETIX_GAIN_DESC", ParamType::Octet)?,
            expose_out_mode: base.create_param("KINETIX_EXPOSE_OUT_MODE", ParamType::Int32)?,

            des_brt_low_enable: base.create_param("DESP_BRT_LOW_ENABLE", ParamType::Int32)?,
            des_brt_low_thres: base.create_param("DESP_BRT_LOW_THRES", ParamType::Int32)?,
            des_brt_high_enable: base.create_param("DESP_BRT_HIGH_ENABLE", ParamType::Int32)?,
            des_brt_high_thres: base.create_param("DESP_BRT_HIGH_THRES", ParamType::Int32)?,
            des_brt_high_min_adu_aff: base
                .create_param("DESP_BRT_HIGH_MIN_ADU_AFFECT", ParamType::Int32)?,
            des_dark_low_enable: base.create_param("DESP_DARK_LOW_ENABLE", ParamType::Int32)?,
            des_dark_low_thres: base.create_param("DESP_DARK_LOW_THRES", ParamType::Int32)?,
            des_dark_high_enable: base.create_param("DESP_DARK_HIGH_ENABLE", ParamType::Int32)?,
            des_dark_high_thres: base.create_param("DESP_DARK_HIGH_THRES", ParamType::Int32)?,
            des_dark_high_min_adu_aff: base
                .create_param("DESP_DARK_HIGH_MIN_ADU_AFFECT", ParamType::Int32)?,
            lg_cluster_corr_enable: base
                .create_param("LG_CLUSTER_CORR_ENABLE", ParamType::Int32)?,
            frm_avg_enable: base.create_param("FRM_AVG_ENABLE", ParamType::Int32)?,
            frm_avg_cnt: base.create_param("FRM_AVG_CNT", ParamType::Int32)?,
            rst_pp_set: base.create_param("RST_PP_SET", ParamType::Int32)?,
        })
    }

    /// Mapping from each post-processing parameter index to its
    /// `(feature_index, parameter_index)` in the PVCAM PP tree. Mirrors the
    /// `(feat, param)` pairs used in `getPpSettings` / `writeInt32`.
    pub fn pp_map(&self) -> [(usize, i16, i16); 12] {
        [
            (self.des_brt_low_enable, 0, 0),
            (self.des_brt_low_thres, 0, 1),
            (self.des_brt_high_enable, 1, 0),
            (self.des_brt_high_thres, 1, 1),
            (self.des_brt_high_min_adu_aff, 1, 2),
            (self.des_dark_low_enable, 2, 0),
            (self.des_dark_low_thres, 2, 1),
            (self.des_dark_high_enable, 3, 0),
            (self.des_dark_high_thres, 3, 1),
            (self.des_dark_high_min_adu_aff, 3, 2),
            (self.lg_cluster_corr_enable, 4, 0),
            (self.frm_avg_enable, 5, 0),
        ]
        // Note: frm_avg_cnt (feat 5, param 1) is handled alongside the others;
        // it's appended in `pp_map_full` to keep this array a fixed 12 entries
        // matching the despeckle-family writeInt32 branches.
    }

    /// Full PP mapping including the frame-average count (feature 5, param 1).
    pub fn pp_map_full(&self) -> Vec<(usize, i16, i16)> {
        let mut v = self.pp_map().to_vec();
        v.push((self.frm_avg_cnt, 5, 1));
        v
    }

    /// If `reason` is a post-processing parameter, return its `(feature_index,
    /// parameter_index)`.
    pub fn pp_target(&self, reason: usize) -> Option<(i16, i16)> {
        self.pp_map_full()
            .into_iter()
            .find(|(idx, _, _)| *idx == reason)
            .map(|(_, f, p)| (f, p))
    }
}

/// Snapshot of all parameters the acquisition task needs for one acquisition.
///
/// Read once at the start of an acquisition through the actor (`PortHandle`),
/// so the task never touches the parameter table concurrently — the structural
/// fix for the C++ lock/unlock race.
#[derive(Debug, Clone)]
pub struct KinetixAcqConfig {
    pub image_mode: ImageMode,
    pub num_images: i32,
    pub trigger: TriggerMode,
    pub expose_out_mode: i32,
    pub min_exp_res: MinExpRes,
    pub acquire_time: f64,
    pub acquire_period: f64,
    pub region: Region,
    pub stop_acq_on_timeout: bool,
    pub wait_for_frame_to_ms: u32,
    pub array_callbacks: bool,
    pub wait_for_plugins: bool,
    pub mode_valid: bool,
}

/// A setting's value, or `default` (its database `VAL`) while no record has
/// set it: C's acquisitionThread reads its settings with the status ignored,
/// so an undefined one does not stop an acquisition. Any other failure, such
/// as a port that is gone, stays an error.
fn or_default<T>(read: AsynResult<T>, default: T) -> AsynResult<T> {
    match read {
        Err(e) if matches!(e.param_failure(), AsynError::ParamUndefined(_)) => Ok(default),
        read => read,
    }
}

impl KinetixAcqConfig {
    pub async fn read_via_handle(
        handle: &PortHandle,
        ad: &ADBaseParams,
        kx: &KinetixParams,
    ) -> AsynResult<Self> {
        // Region from ADMinX/ADSizeX/ADMinY/ADSizeY/ADBinX/ADBinY
        // (C++ updateCameraRegion). `from_ad_roi` owns the offset/clamp math
        // (stop = min + size - 1).
        let min_x = or_default(handle.read_int32(ad.min_x, 0).await, 0)?;
        let size_x = or_default(handle.read_int32(ad.size_x, 0).await, 1)?;
        let min_y = or_default(handle.read_int32(ad.min_y, 0).await, 0)?;
        let size_y = or_default(handle.read_int32(ad.size_y, 0).await, 1)?;
        let bin_x = or_default(handle.read_int32(ad.bin_x, 0).await, 1)?;
        let bin_y = or_default(handle.read_int32(ad.bin_y, 0).await, 1)?;

        let region = Region::from_ad_roi(min_x, size_x, bin_x, min_y, size_y, bin_y);

        Ok(Self {
            image_mode: ImageMode::from_i32(or_default(
                handle.read_int32(ad.image_mode, 0).await,
                ImageMode::Continuous as i32,
            )?),
            num_images: or_default(handle.read_int32(ad.num_images, 0).await, 1)?,
            trigger: TriggerMode::from_i32(or_default(
                handle.read_int32(ad.trigger_mode, 0).await,
                TriggerMode::Internal as i32,
            )?),
            expose_out_mode: or_default(handle.read_int32(kx.expose_out_mode, 0).await, 0)?,
            // Default ms (1) — matches the template's PINI default and the
            // crate's prior fixed-millisecond exposure behaviour.
            min_exp_res: MinExpRes::from_i32(or_default(
                handle.read_int32(kx.min_exp_res, 0).await,
                1,
            )?),
            acquire_time: or_default(handle.read_float64(ad.acquire_time, 0).await, 1.0)?,
            acquire_period: or_default(handle.read_float64(ad.acquire_period, 0).await, 0.0)?,
            region,
            stop_acq_on_timeout: or_default(handle.read_int32(kx.stop_acq_on_timeout, 0).await, 0)?
                != 0,
            wait_for_frame_to_ms: or_default(
                handle.read_int32(kx.wait_for_frame_timeout, 0).await,
                1000,
            )?
            .max(1) as u32,
            array_callbacks: or_default(handle.read_int32(ad.base.array_callbacks, 0).await, 1)?
                != 0,
            wait_for_plugins: or_default(handle.read_int32(ad.base.wait_for_plugins, 0).await, 0)?
                != 0,
            mode_valid: or_default(handle.read_int32(kx.mode_valid, 0).await, 0)? != 0,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use asyn_rs::port::{InterfaceMask, PortDriverBase, PortFlags};

    #[test]
    fn create_params_registers_names() {
        let mut base = PortDriverBase::new(
            "test",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let kx = KinetixParams::create(&mut base).unwrap();
        assert!(base.find_param("KINETIX_TEMP").is_some());
        assert!(base.find_param("KINETIX_MIN_EXP_RES").is_some());
        assert!(base.find_param("KINETIX_READOUT_MODE").is_some());
        assert!(base.find_param("DESP_BRT_LOW_ENABLE").is_some());
        assert!(base.find_param("FRM_AVG_CNT").is_some());
        assert_eq!(
            kx.des_brt_low_enable,
            base.find_param("DESP_BRT_LOW_ENABLE").unwrap()
        );
    }

    #[test]
    fn pp_target_maps_reason_to_feature_param() {
        let mut base = PortDriverBase::new(
            "test",
            1,
            PortFlags::default(),
            InterfaceMask::NONE,
            InterfaceMask::NONE,
        );
        let kx = KinetixParams::create(&mut base).unwrap();
        assert_eq!(kx.pp_target(kx.des_brt_low_enable), Some((0, 0)));
        assert_eq!(kx.pp_target(kx.des_brt_high_min_adu_aff), Some((1, 2)));
        assert_eq!(kx.pp_target(kx.frm_avg_cnt), Some((5, 1)));
        assert_eq!(kx.pp_target(kx.temperature), None);
    }
}
