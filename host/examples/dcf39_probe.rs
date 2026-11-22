//! Decode a 12 kHz signed PCM capture of DCF39 at 1000/1340 Hz.
fn main() {
    let path = std::env::args().nth(1).expect("PCM file required");
    let data = std::fs::read(path).unwrap();
    let mut d = astra918_firmware::lionel_dcf39::Decoder::default();
    for (n, p) in data.chunks_exact(2).enumerate() {
        if let Some(f) = d.push(i16::from_le_bytes([p[0], p[1]])) {
            println!(
                "{:.3} {:02x?}",
                n as f64 / 12000.,
                &f.bytes[..f.length as usize]
            );
        }
    }
    println!(
        "packets={} framing_errors={} checksum_errors={}",
        d.packets, d.framing_errors, d.framer.errors
    );
}
