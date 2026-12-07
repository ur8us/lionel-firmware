use std::{env, fs, fmt::Write as _, path::PathBuf};

fn write_ui_font_rows() {
    use embedded_graphics::{image::GetPixel, mono_font::ascii::FONT_10X20, pixelcolor::BinaryColor, prelude::*};
    let font = FONT_10X20;
    let width = font.character_size.width;
    let height = font.character_size.height;
    let columns = font.image.size().width / width;
    let mut rows = Vec::new();
    for glyph in 0..96 {
        let left = glyph % columns * width;
        let top = glyph / columns * height;
        for y in 0..height {
            let mut ink = 0u16;
            for x in 0..width {
                let point = Point::new((left + x) as i32, (top + y) as i32);
                if font.image.pixel(point) == Some(BinaryColor::On) {
                    ink |= 1 << x;
                }
            }
            rows.extend(ink.to_le_bytes());
        }
    }
    let output = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("lionel_font_rows.bin");
    fs::write(output, rows).expect("write the Lionel UI font rows");
}

fn write_tuning_arrow_spans() {
    use embedded_graphics::{
        pixelcolor::BinaryColor, prelude::*, primitives::{PrimitiveStyle, Triangle},
    };
    let mut spans = Vec::new();
    for (width, height) in [(24, 44), (14, 32)] {
        for (base, tip) in [(width, 0), (0, width)] {
            let triangle = Triangle::new(
                Point::new(base, 0),
                Point::new(tip, height / 2),
                Point::new(base, height),
            ).into_styled(PrimitiveStyle::with_fill(BinaryColor::On));
            let mut rows = vec![(u8::MAX, 0u8); height as usize + 1];
            for Pixel(p, _) in triangle.pixels() {
                let (start, end) = &mut rows[p.y as usize];
                *start = (*start).min(p.x as u8);
                *end = (*end).max(p.x as u8 + 1);
            }
            for (start, end) in rows {
                spans.extend(if end > start { [start, end - start] } else { [0, 0] });
            }
        }
    }
    let output = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("lionel_arrow_spans.bin");
    fs::write(output, spans).expect("write the tuning arrow spans");
}

// Positive-time windowed 1/(2πt) coefficients for the FT sideband tap.
fn write_ft_sideband_weights() {
    let weights: Vec<f32> = (1..=256).map(|t| {
        let angle = std::f64::consts::PI * f64::from(t) / 256.0;
        let window = 0.42 + 0.5 * angle.cos() + 0.08 * (2.0 * angle).cos();
        (window / (std::f64::consts::TAU * f64::from(t))) as f32
    }).collect();
    let output = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("ft_sideband_weights.rs");
    fs::write(output, format!("{weights:?}")).expect("write FT sideband coefficients");

    // At 24 ksample/s the quarter-rate mixer repeats every four taps.
    // Pack the I and Q coefficients together for the Cortex-M33 DSP MAC.
    let pack = |i: i16, q: i16| u32::from(i as u16) | (u32::from(q as u16) << 16);
    let fixed: Vec<_> = weights.chunks_exact(4).map(|w| {
        let quantize = |value: f32| (value * (1 << 17) as f32).round() as i16;
        let first = quantize(w[0]);
        let second = quantize(2.0 * w[1]);
        let third = quantize(w[2]);
        [
            [pack(first, first), pack(first, -first)],
            [pack(0, second), pack(0, -second)],
            [pack(-third, third), pack(-third, -third)],
        ]
    }).collect();
    let output = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("ft_sideband_fixed.rs");
    fs::write(output, format!("{fixed:?}")).expect("write packed FT sideband coefficients");
}

// Derive the packed OSD parity masks from the standard parity graph.
fn write_ft8_parity_masks(out: &std::path::Path) {
    let source = fs::read_to_string("vendor/ft8/ft8/constants.c").expect("read FT8 parity graph");
    let (_, rows) = source.split_once("kFTX_LDPC_Nm[FTX_LDPC_M][7] = {")
        .expect("find FT8 parity graph");
    let (rows, _) = rows.split_once("};").expect("find end of FT8 parity graph");
    let mut words = String::new();
    let mut count = 0;
    for row in rows.split('{').skip(1) {
        let (row, _) = row.split_once('}').expect("read one FT8 parity check");
        let bits: Vec<usize> = row.split(',').map(|bit| bit.trim().parse::<usize>().expect("FT8 bit index"))
            .filter(|&bit| bit != 0).map(|bit| bit - 1).collect();
        assert!(bits.len() == 6 || bits.len() == 7);
        let mut mask = [0u32; 6];
        for bit in bits {
            assert!(bit < 174);
            mask[bit / 32] |= 1 << (bit % 32);
        }
        writeln!(&mut words, "    {{ {:#010x}, {:#010x}, {:#010x}, {:#010x}, {:#010x}, {:#010x} }},",
            mask[0], mask[1], mask[2], mask[3], mask[4], mask[5]).unwrap();
        count += 1;
    }
    assert_eq!(count, 83);
    fs::write(out.join("ft8_parity_words.inc"), words).expect("write FT8 OSD parity masks");
}

fn main() {
    write_ft_sideband_weights();
    write_ui_font_rows();
    write_tuning_arrow_spans();
    let dictionary = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("js8_dictionary.bin");
    println!("cargo:rerun-if-env-changed=LIONEL_JS8_SOURCE");
    if let Some(source) = env::var_os("LIONEL_JS8_SOURCE") {
        let source = PathBuf::from(source).join("jsc_map.cpp");
        let script = "../scripts/build_js8_dictionary.py";
        println!("cargo:rerun-if-changed={script}");
        println!("cargo:rerun-if-changed={}", source.display());
        let status = std::process::Command::new("python3")
            .arg(script)
            .arg(source)
            .arg(&dictionary)
            .status()
            .expect("run JS8 dictionary generator");
        assert!(status.success(), "failed to generate JS8 dictionary");
    } else {
        fs::write(&dictionary, []).expect("write empty JS8 dictionary");
    }

    let mut ft8 = cc::Build::new();
    if env::var("TARGET").as_deref() == Ok("thumbv8m.main-none-eabihf") {
        // The RP2350 implements the optional DSP extension used by the paired FT8 mixer.
        ft8.flag("-march=armv8-m.main+dsp+fp");
        let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
        write_ft8_parity_masks(&out);
        ft8.include(&out).define("LIONEL_OSD_PARITY_MASKS", None);
        if env::var("OPT_LEVEL").as_deref() == Ok("3") {
            // Keep the release debug information while freeing a register in FT search loops.
            ft8.force_frame_pointer(false).flag("-fomit-frame-pointer");
        }
    }
    ft8.include("vendor/ft8/ft8")
        .include("src/third_party/kissfft")
        .define("KISS_FFT_USE_ALLOCA", None)
        .flag_if_supported("-ffunction-sections")
        .flag_if_supported("-fdata-sections");
    // Keep the monitor's KISS FFT separate from Codec 2's implementation.
    for symbol in [
        "kiss_fft",
        "kiss_fft_alloc",
        "kiss_fft_cleanup",
        "kiss_fft_next_fast_size",
        "kiss_fft_stride",
        "kiss_fftr",
        "kiss_fftr_alloc",
        "kiss_fftri",
    ] {
        ft8.define(symbol, Some(format!("lionel_ft8_{symbol}").as_str()));
    }
    for name in ["decode", "coherent", "four", "ldpc", "constants", "crc", "message", "text"] {
        ft8.file(format!("vendor/ft8/ft8/{name}.c"));
    }
    for name in ["kiss_fft", "kiss_fftr"] {
        ft8.file(format!("src/third_party/kissfft/{name}.c"));
    }
    ft8.file("vendor/ft8/bridge.c")
        .warnings(false)
        .compile("lionel_ft8");
    println!("cargo:rerun-if-changed=vendor/ft8");
    if env::var_os("CARGO_FEATURE_BASIC_RECEIVER").is_none() {
        let mut mbe = cc::Build::new();
        mbe.include("src/third_party/mbelib")
            .flag_if_supported("-ffunction-sections")
            .flag_if_supported("-fdata-sections");
        for name in ["ambe3600x2450", "ecc", "mbelib", "lionel_bridge"] {
            mbe.file(format!("src/third_party/mbelib/{name}.c"));
        }
        mbe.warnings(false).compile("lionel_mbe");
        println!("cargo:rerun-if-changed=src/third_party/mbelib");
    }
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
    if env::var_os("CARGO_FEATURE_FREEDV").is_some() {
        println!("cargo:rerun-if-env-changed=LIONEL_CODEC2_LIB_DIR");
        let dir = PathBuf::from(
            env::var_os("LIONEL_CODEC2_LIB_DIR")
                .expect("set LIONEL_CODEC2_LIB_DIR to the directory containing libcodec2.a"),
        );
        println!(
            "cargo:rerun-if-changed={}",
            dir.join("libcodec2.a").display()
        );
        println!("cargo:rustc-link-search=native={}", dir.display());
        println!("cargo:rustc-link-lib=static=codec2");
        if env::var("CARGO_CFG_TARGET_ARCH").as_deref() == Ok("arm") {
            println!("cargo:rerun-if-changed=src/lionel_codec2_platform.c");
            cc::Build::new()
                .file("src/lionel_codec2_platform.c")
                .flag_if_supported("-ffunction-sections")
                .compile("lionel_codec2_platform");
            println!("cargo:rustc-link-lib=static=nosys");
        }
    }
    if env::var_os("CARGO_FEATURE_DRM_HF_AUDIO").is_some() {
        println!("cargo:rerun-if-env-changed=LIONEL_FDK_SOURCE");
        println!("cargo:rerun-if-env-changed=LIONEL_FDK_LIB_DIR");
        println!("cargo:rerun-if-changed=src/lionel_drm_fdk.c");
        let source = PathBuf::from(
            env::var_os("LIONEL_FDK_SOURCE")
                .expect("set LIONEL_FDK_SOURCE to the FDK AAC source tree"),
        );
        let lib =
            PathBuf::from(env::var_os("LIONEL_FDK_LIB_DIR").expect(
                "set LIONEL_FDK_LIB_DIR to the target-specific build containing libfdk-aac.a",
            ));
        println!("cargo:rerun-if-changed={}", lib.join("libfdk-aac.a").display());
        cc::Build::new()
            .file("src/lionel_drm_fdk.c")
            .include(source.join("libAACdec/include"))
            .include(source.join("libSYS/include"))
            .compile("lionel_drm_fdk");
        println!("cargo:rustc-link-search=native={}", lib.display());
        println!("cargo:rustc-link-lib=static=fdk-aac");
        if env::var("CARGO_CFG_TARGET_ARCH").as_deref() == Ok("arm") {
            println!("cargo:rustc-link-lib=static=nosys");
            for symbol in ["malloc", "calloc", "free", "realloc"] {
                println!("cargo:rustc-link-arg-bin=lionel=--wrap={symbol}");
            }
        }
    }

    println!("cargo:rerun-if-env-changed=SOURCE_DATE_EPOCH");
    println!("cargo:rerun-if-changed=src");
    let mut date = std::process::Command::new("date");
    date.arg("-u");
    if let Ok(epoch) = env::var("SOURCE_DATE_EPOCH") {
        date.arg("-d").arg(format!("@{epoch}"));
    }
    let timestamp = date
        .arg("+%Y-%m-%d %H:%M:%S")
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .unwrap_or_else(|| "unknown".into());
    let timestamp = timestamp.trim();
    println!("cargo:rustc-env=LIONEL_BUILD_TIMESTAMP={timestamp}");
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-env-changed=LIONEL_USB_VID");
    println!("cargo:rerun-if-env-changed=LIONEL_USB_PID");
    if env::var_os("CARGO_FEATURE_BOARD_LIONEL").is_some() {
        if env::var("CARGO_CFG_TARGET_ARCH").as_deref() == Ok("arm") {
            println!("cargo:rustc-link-arg-bin=lionel=--wrap=memcpy");
        }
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
            // In the optional image the DSP configuration call alone can
            // reserve 24 KiB, before driver frames and nested interrupts.
            let stack_kib = if env::var_os("CARGO_FEATURE_BASIC_RECEIVER").is_some() {
                32
            } else if env::var_os("CARGO_FEATURE_DRM_HF").is_none() {
                // Leave room for high-rate capture interrupts during RF recovery.
                64
            } else if env::var_os("CARGO_FEATURE_DRM_HF_AUDIO").is_some() {
                // FDK AAC runs on core 0 alongside the capture and USB
                // interrupt handlers. A 48 KiB stack overflowed during AAC.
                64
            } else {
                48
            };
            let workspace_minimum = if env::var_os("CARGO_FEATURE_BASIC_RECEIVER").is_some() {
                ""
            } else if env::var_os("CARGO_FEATURE_DRM_HF").is_some() {
                // The DRM reserve is available to timed decoders when PSRAM
                // is absent. Leave enough for WSPR and its audio history.
                "ASSERT(__decoder_workspace_end - __decoder_workspace_start >= 234K, \"Lionel DRM requires SRAM for timed decoders without PSRAM\");\n"
            } else {
                "ASSERT(__decoder_workspace_end - __decoder_workspace_start >= 220192, \"Lionel requires room for the shared LCD frame\");\n"
            };
            format!(
                "{layout}\n\
                 /* Reserve the DMA ring at the already aligned start of SRAM. */\n\
                 SECTIONS {{\n\
                     .capture_dma ORIGIN(RAM) (NOLOAD) : {{ KEEP(*(.capture_dma)); }} > RAM\n\
                 }} INSERT BEFORE .data;\n\
                 _stack_end = _stack_start - {stack_kib}K;\n\
                 __decoder_workspace_start = ALIGN(__euninit, 8);\n\
                 __decoder_workspace_end = _stack_end;\n\
                 ASSERT(__decoder_workspace_start <= __decoder_workspace_end, \"Lionel requires {stack_kib} KiB for the core-0 stack\");\n{workspace_minimum}"
            )
        } else {
            layout
        };
        fs::write(out.join("memory.x"), layout).unwrap();
        println!("cargo:rustc-link-search={}", out.display());
    }
}
