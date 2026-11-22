use std::{env, fs, path::PathBuf};

fn main() {
    let mut ft8 = cc::Build::new();
    ft8.include("vendor/ft8/ft8")
        .include("vendor/ft8/fft")
        .define("KISS_FFT_USE_ALLOCA", None)
        .flag_if_supported("-ffunction-sections")
        .flag_if_supported("-fdata-sections");
    for name in ["decode", "ldpc", "constants", "crc", "message", "text"] {
        ft8.file(format!("vendor/ft8/ft8/{name}.c"));
    }
    for name in ["kiss_fft", "kiss_fftr"] {
        ft8.file(format!("vendor/ft8/fft/{name}.c"));
    }
    ft8.file("vendor/ft8/bridge.c")
        .warnings(false)
        .compile("lionel_ft8");
    println!("cargo:rerun-if-changed=vendor/ft8");
    if env::var("CARGO_CFG_TARGET_ARCH").as_deref() == Ok("arm") {
        let output = std::process::Command::new("arm-none-eabi-gcc")
            .args([
                "-mcpu=cortex-m33",
                "-mthumb",
                "-mfloat-abi=hard",
                "-mfpu=fpv5-sp-d16",
                "-print-file-name=libm.a",
            ])
            .output()
            .expect("arm-none-eabi-gcc is needed for the FT8 C library");
        let path = String::from_utf8(output.stdout).expect("invalid compiler output");
        let directory = std::path::Path::new(path.trim())
            .parent()
            .expect("missing libm directory");
        println!("cargo:rustc-link-search=native={}", directory.display());
        println!("cargo:rustc-link-lib=static=m");
        println!("cargo:rustc-link-lib=static=c");
    } else {
        println!("cargo:rustc-link-lib=m");
    }

    println!("cargo:rerun-if-env-changed=SOURCE_DATE_EPOCH");
    let mut date = std::process::Command::new("date");
    date.arg("-u");
    if let Ok(epoch) = env::var("SOURCE_DATE_EPOCH") {
        date.arg("-d").arg(format!("@{epoch}"));
    }
    let build_date = date
        .arg("+%Y-%m-%d")
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .unwrap_or_else(|| "unknown".into());
    println!("cargo:rustc-env=LIONEL_BUILD_DATE={}", build_date.trim());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-env-changed=LIONEL_USB_VID");
    println!("cargo:rerun-if-env-changed=LIONEL_USB_PID");
    if env::var_os("CARGO_FEATURE_BOARD_LIONEL").is_some() {
        let vid = env::var("LIONEL_USB_VID").ok();
        let pid = env::var("LIONEL_USB_PID").ok();
        let parse = |name: &str, value: &str| {
            let number = if let Some(hex) = value.strip_prefix("0x") {
                u16::from_str_radix(hex, 16)
            } else {
                value.parse::<u16>()
            }
            .unwrap_or_else(|_| panic!("{name} must be a decimal or 0x-prefixed 16-bit integer"));
            assert!(
                number != 0 && number != u16::MAX,
                "{name} must be between 1 and 65534"
            );
            number
        };
        let (vid, pid) = match (vid, pid) {
            (None, None) => (0xc0de, 0x091a),
            (Some(vid), Some(pid)) => {
                (parse("LIONEL_USB_VID", &vid), parse("LIONEL_USB_PID", &pid))
            }
            _ => panic!("LIONEL_USB_VID and LIONEL_USB_PID must be set together"),
        };
        let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
        fs::write(
            out.join("lionel_usb_identity.rs"),
            format!("pub const VID: u16 = {vid};\npub const PID: u16 = {pid};\n"),
        )
        .unwrap();
    }
    if env::var("CARGO_CFG_TARGET_ARCH").as_deref() == Ok("arm") {
        let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
        let layout = fs::read_to_string("memory.x").unwrap();
        let layout = if env::var_os("CARGO_FEATURE_BOARD_LIONEL").is_some() {
            let ram = "RAM   : ORIGIN = 0x20000000, LENGTH = 512K";
            assert!(
                layout.contains("4M - 8K") && layout.contains(ram),
                "unexpected base memory layout"
            );
            let layout = layout
                .replace("4M - 8K", "16M - 8K")
                .replace(ram, "RAM   : ORIGIN = 0x20000000, LENGTH = 520K");
            format!(
                "{layout}\n\
                 _stack_end = _stack_start - 32K;\n\
                 __decoder_workspace_start = ALIGN(__euninit, 8);\n\
                 __decoder_workspace_end = _stack_end;\n\
                 ASSERT(__decoder_workspace_start <= __decoder_workspace_end, \"Lionel requires 32 KiB for the core-0 stack\");\n"
            )
        } else {
            layout
        };
        fs::write(out.join("memory.x"), layout).unwrap();
        println!("cargo:rustc-link-search={}", out.display());
    }
}
