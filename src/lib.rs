//! # ad-kinetix-rs
//!
//! areaDetector driver for Teledyne Photometrics **Kinetix** sCMOS cameras,
//! built on the `epics-rs` areaDetector framework (`ad-core-rs`). This is a
//! Rust port of the C++ `ADKinetix` driver.
//!
//! ## Why this is not a literal transcription
//!
//! The C++ `ADKinetix` acquisition thread accessed the asyn parameter library
//! (`getIntegerParam` / `setIntegerParam` / `callParamCallbacks` /
//! `pNDArrayPool->alloc` / `doCallbacksGenericPointer`) **without holding the
//! asyn port lock** — every `lock()` / `unlock()` in the acquisition thread was
//! commented out (`ADKinetix.cpp` lines 924, 995, 1038, 1040). That is a data
//! race against `writeInt32` / `writeFloat64`, which run with the lock held.
//!
//! `epics-rs` removes this entire bug class **by construction**:
//!
//! * The driver object is owned by a single port actor. `write_int32` /
//!   `write_float64` run with exclusive `&mut self`, so there is no shared
//!   mutable parameter state to race.
//! * The background acquisition task is a separate thread that **cannot touch
//!   the parameter table directly**. It reads and writes parameters only
//!   through [`PortHandle`](asyn_rs::port_handle::PortHandle) RPC, which the
//!   actor serializes, and it touches the NDArray pool / output only through
//!   `Arc`-shared, internally-synchronized types.
//!
//! The "lock/unlock errors" therefore cannot recur: there is no lock for the
//! acquisition task to forget to take.
//!
//! ## Hardware abstraction
//!
//! All PVCAM SDK access is behind the [`CameraBackend`](backend::CameraBackend)
//! trait. Two backends are provided:
//!
//! * [`SimCamera`](backend::sim::SimCamera) — a pure-Rust simulation backend
//!   that generates synthetic frames. Always compiled; lets the crate build,
//!   test and run on any host (no SDK required). This is what the unit tests
//!   exercise.
//! * `PvcamCamera` — the real `libpvcam` FFI backend, behind the `pvcam`
//!   cargo feature. Only built on a host with the PVCAM SDK installed.

#![allow(clippy::too_many_arguments)]

pub mod backend;
pub mod driver;
pub mod params;
pub mod task;
pub mod types;

#[cfg(feature = "ioc")]
pub mod ioc_support;

pub use driver::{ADKinetix, KinetixRuntime, create_ad_kinetix};
pub use types::{CommInterface, TriggerMode};
