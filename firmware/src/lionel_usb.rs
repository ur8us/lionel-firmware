//! Stable USB serial formatting for the RP2350 ROM chip identifier.

/// Format the two ROM chip-ID words in the same byte order as Pico SDK's
/// `pico_get_unique_board_id_string`.
pub fn serial_from_chip_id(low: u32, high: u32) -> [u8; 16] {
    let mut bytes = [0u8; 8];
    bytes[..4].copy_from_slice(&high.to_be_bytes());
    bytes[4..].copy_from_slice(&low.to_be_bytes());
    let mut serial = [0u8; 16];
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    for (index, byte) in bytes.into_iter().enumerate() {
        serial[index * 2] = HEX[usize::from(byte >> 4)];
        serial[index * 2 + 1] = HEX[usize::from(byte & 15)];
    }
    serial
}

#[cfg(test)]
mod tests {
    #[test]
    fn serial_matches_pico_sdk_byte_order_and_is_stable() {
        assert_eq!(
            &super::serial_from_chip_id(0x7654_3210, 0xfedc_ba98),
            b"FEDCBA9876543210"
        );
        assert_ne!(
            super::serial_from_chip_id(0x7654_3210, 0xfedc_ba98),
            super::serial_from_chip_id(0x7654_3211, 0xfedc_ba98)
        );
    }
}
