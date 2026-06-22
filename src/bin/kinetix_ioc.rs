//! ADKinetix IOC entry point — serves the detector over Channel Access and
//! pvAccess (QSRV bridge).
//!
//! Usage: `kinetix_ioc <st.cmd>`
//!
//! The startup script configures the detector with `ADKinetixConfig` and any
//! NDPlugins, then `iocInit`. Built with the default (simulation) backend; add
//! `--features pvcam` for the real PVCAM SDK backend (Linux + SDK only).

use ad_plugins_rs::ioc::AdIoc;
use epics_base_rs::error::CaResult;

#[epics_base_rs::epics_main]
async fn main() -> CaResult<()> {
    // Resolve $(ADKINETIX) in startup scripts to this crate's root.
    epics_base_rs::runtime::env::set_default("ADKINETIX", env!("CARGO_MANIFEST_DIR"));

    let mut ioc = AdIoc::new();
    ad_kinetix_rs::ioc_support::register(&mut ioc);
    ioc.run_from_args_with_pva().await
}
