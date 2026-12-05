use std::{env, path::PathBuf};

fn main() {
    // The crate manifest stays at its original path for existing callers.
    // Its sources live outside the package, under the firmware license tree.
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let source = manifest.join("../../firmware/src/third_party/decdrm-core/src");
    println!("cargo:rerun-if-changed={}", source.canonicalize().unwrap().display());
}
