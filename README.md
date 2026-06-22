# ad-kinetix-rs

areaDetector driver for Teledyne Photometrics **Kinetix** sCMOS cameras — an
[epics-rs](../../codes/epics-rs) port of the C++
[ADKinetix](https://github.com/areaDetector/ADKinetix) driver.

The driver is owned by a single `PortActor`; write handlers run with exclusive
`&mut self` and the background acquisition task reaches parameters only through
serialized `PortHandle` RPC. This removes the C++ lock/unlock data-race bug
class by construction rather than by adding locks.

## Backends

Camera access goes through the `CameraBackend` trait, never PVCAM directly.

| Backend | Cargo feature | Host | Notes |
|---|---|---|---|
| Simulation | (always on) | any (macOS/Linux) | default; no native deps |
| PVCAM SDK | `pvcam` | Linux + SDK | real hardware (`libpvcam`) |

## Build & run (simulation)

`ioc` is a **default** feature, so a bare build produces the IOC:

```sh
cargo build                                   # builds kinetix_ioc (sim backend)
cargo run --bin kinetix_ioc -- ioc/st.cmd     # boot the IOC
```

Fast lib-only path (driver/task/sim logic without the EPICS server stack):

```sh
cargo test --no-default-features
```

## Build & run against a real Kinetix (PVCAM SDK)

Requires a Linux host with the Teledyne Photometrics PVCAM SDK present.

### What the SDK provides

The only SDK library this crate links is **`libpvcam.so`** — the sole native
link directive is `#[link(name = "pvcam")]` (`src/backend/pvcam.rs`). On a
typical install the lib directory holds a SONAME symlink chain:

```
libpvcam.so  ->  libpvcam.so.2  ->  libpvcam.so.2.6     # all needed (same lib)
libADKinetix.a   libADKinetix.so                         # NOT needed
```

`-lpvcam` resolves through `libpvcam.so`; the runtime loader follows it to
`libpvcam.so.2.6`, so all three symlink targets must sit in the same directory.
`libADKinetix.{a,so}` are the **original C++ driver** — this crate reimplements
that driver in Rust and does not link them.

You also need the PVCAM **headers** (`master.h`, `pvcam.h`) to verify the FFI
(see "Hardware bring-up" below); they are not required to compile, because the
constants and the `#[repr(C)]` `RgnType` layout are transcribed into
`pvcam.rs`.

### Linking (no `build.rs` yet)

`#[link(name = "pvcam")]` only names the library; the linker still needs the
search path. Point it at the lib directory, e.g.
`/home/<user>/ADKinetix/lib/linux-x86_64`:

```sh
# one-off
RUSTFLAGS="-L native=/home/bl7c/ADKinetix/lib/linux-x86_64" \
  cargo build --features pvcam
```

or persist it in `.cargo/config.toml` (machine-specific path — do not commit):

```toml
[build]
rustflags = ["-L", "native=/home/bl7c/ADKinetix/lib/linux-x86_64"]
```

At **runtime** the same directory must be on the dynamic loader path:

```sh
LD_LIBRARY_PATH=/home/bl7c/ADKinetix/lib/linux-x86_64 \
  ./target/debug/kinetix_ioc ioc/st.cmd
```

(or embed an rpath at link time:
`RUSTFLAGS="-L native=/… -C link-arg=-Wl,-rpath,/…"`).

The `ADKinetixConfig` startup command then opens the real camera instead of the
simulator (selected automatically by the `pvcam` feature in `ioc_support.rs`).

### Hardware bring-up (unverified)

The PVCAM backend is **compile-checked only — it has not been run against the
SDK or hardware** (`pvcam.rs` module header says so). Before production:

- cross-check the hand-transcribed constants, param IDs, and the `RgnType`
  layout against your **installed SDK version's** headers (PVCAM versions
  differ; an ABI mismatch corrupts memory silently);
- validate the acquisition loop end-to-end
  (`acq_setup → start → check_status poll → get_latest_frame → copy → re-arm`)
  and the frame format/size for each readout mode.

> Ergonomic follow-up (not yet done): a `pvcam`-gated `build.rs` that reads a
> `PVCAM_LIB_DIR` env var and emits `cargo:rustc-link-search` + rpath, so the
> `RUSTFLAGS` dance above becomes `PVCAM_LIB_DIR=… cargo build --features pvcam`.

## Layout

```
src/driver.rs        driver struct + param write handlers (actor-owned)
src/task.rs          background acquisition task (serialized via PortHandle)
src/backend/mod.rs   CameraBackend trait + shared types
src/backend/sim.rs   simulation backend (default)
src/backend/pvcam.rs PVCAM SDK FFI backend (feature = "pvcam")
src/ioc_support.rs   ADKinetixConfig iocsh command
db/ADKinetix.template  Kinetix-specific records
ioc/st.cmd             example startup script
```
