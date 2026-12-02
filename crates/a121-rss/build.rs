//! Generates the RSS bindings from a local Acconeer SDK and links the RSS library.
//!
//! The SDK is licensed and is not part of this repository. Set `ACCONEER_SDK_DIR` to the
//! SDK directory that holds `Inc/` and `lib/`. Without it, or on docs.rs, or for a target
//! that is not ARM, the crate builds without the `a121_rss_sdk` cfg: only the parts that do
//! not call the library are compiled.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

/// The SDK headers that declare the API this crate wraps.
const HEADERS: [&str; 8] = [
    "acc_rss_a121.h",
    "acc_sensor.h",
    "acc_processing.h",
    "acc_config.h",
    "acc_config_subsweep.h",
    "acc_version.h",
    "acc_detector_distance.h",
    "acc_detector_presence.h",
];

/// The static libraries to link, without the `lib` prefix and `.a` suffix.
///
/// The detector libraries call into the RSS library, so they come first: the linker
/// resolves static libraries in order.
const LIBRARIES: [&str; 3] = [
    "acc_detector_distance_a121",
    "acc_detector_presence_a121",
    "acconeer_a121",
];

fn main() {
    println!("cargo::rustc-check-cfg=cfg(a121_rss_sdk)");
    println!("cargo::rerun-if-env-changed=ACCONEER_SDK_DIR");
    println!("cargo::rerun-if-env-changed=DOCS_RS");

    let Some(sdk) = sdk_dir() else {
        return;
    };

    let out = PathBuf::from(env::var_os("OUT_DIR").expect("cargo sets OUT_DIR"));
    generate_bindings(&sdk, &out);
    link_libraries(&sdk);
    println!("cargo::rustc-cfg=a121_rss_sdk");
}

/// Returns the SDK directory, or `None` if this build must not use the SDK.
fn sdk_dir() -> Option<PathBuf> {
    if env::var_os("DOCS_RS").is_some() {
        return None;
    }

    let sdk = PathBuf::from(env::var_os("ACCONEER_SDK_DIR")?);
    let arch = env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();
    if arch != "arm" {
        println!(
            "cargo::warning=ACCONEER_SDK_DIR is set, but the RSS library is for ARM; \
             target arch `{arch}` builds without the SDK"
        );
        return None;
    }

    Some(sdk)
}

/// Runs bindgen on the SDK headers and writes `bindings.rs` into `out`.
fn generate_bindings(sdk: &Path, out: &Path) {
    let include = sdk.join("Inc");
    let shim = write_libc_shim(out);

    let mut wrapper = String::new();
    for header in HEADERS {
        println!("cargo::rerun-if-changed={}", include.join(header).display());
        wrapper.push_str("#include \"");
        wrapper.push_str(header);
        wrapper.push_str("\"\n");
    }

    let bindings = bindgen::Builder::default()
        .header_contents("a121_rss_wrapper.h", &wrapper)
        .clang_arg("-ffreestanding")
        .clang_arg(format!("-I{}", include.display()))
        .clang_arg(format!("-I{}", shim.display()))
        .use_core()
        .ctypes_prefix("core::ffi")
        .generate_comments(false)
        .prepend_enum_name(false)
        .allowlist_function("acc_.*")
        .allowlist_type("acc_.*")
        .allowlist_var("ACC_.*")
        .generate()
        .expect("bindgen must parse the SDK headers");

    bindings
        .write_to_file(out.join("bindings.rs"))
        .expect("OUT_DIR is writable");
}

/// Writes minimal `inttypes.h` and `stdlib.h` headers for a freestanding target.
///
/// The SDK headers include them, but only need the fixed-width integers and `size_t`.
/// The compiler's own `stdint.h` and `stddef.h` supply these.
fn write_libc_shim(out: &Path) -> PathBuf {
    let shim = out.join("libc-shim");
    fs::create_dir_all(&shim).expect("OUT_DIR is writable");
    fs::write(shim.join("inttypes.h"), "#include <stdint.h>\n").expect("OUT_DIR is writable");
    fs::write(shim.join("stdlib.h"), "#include <stddef.h>\n").expect("OUT_DIR is writable");

    shim
}

/// Tells cargo to link the RSS static libraries of the SDK.
fn link_libraries(sdk: &Path) {
    println!(
        "cargo::rustc-link-search=native={}",
        sdk.join("lib").display()
    );
    for library in LIBRARIES {
        println!("cargo::rustc-link-lib=static={library}");
    }
}
