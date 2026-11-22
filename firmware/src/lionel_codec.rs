//! ES8311 playback configuration for the Waveshare 3.49-inch module.
//!
//! The codec generates BCLK and LRCLK from the 6.144 MHz clock on GP3.
//! Register fields are defined by the Everest Semiconductor ES8311 datasheet.
//! See the README for the ES8311 configuration references.
use embedded_hal_async::{delay::DelayNs, i2c::I2c};

pub const ADDRESS: u8 = 0x18;
// CHIP_ID1 is the low byte in Lionel's 16-bit device identity.
pub const EXPECTED_CHIP_ID: u16 = 0x1183;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Rate {
    Hz12000,
    Hz48000,
}

// ES8311 clock manager and serial port fields.
const RESET: u8 = 0x00;
const CSM_ON: u8 = 1 << 7;
const SERIAL_MASTER: u8 = 1 << 6;
const RESET_BLOCKS: u8 = 0x1f;
const CLOCK_ENABLE: u8 = 0x01;
const ENABLE_MCLK_AND_CLOCKS: u8 = 0x3f;
const CLOCK_SCALE: u8 = 0x02;
const ADC_OSR: u8 = 0x03;
const DAC_OSR: u8 = 0x04;
const OSR_64: u8 = 16;
const ADC_DAC_DIV: u8 = 0x05;
const BCLK_CTRL: u8 = 0x06;
const BCLK_DIV_4: u8 = 3;
const LRCLK_HIGH: u8 = 0x07;
const LRCLK_LOW: u8 = 0x08;
const LRCLK_DIV_256: u16 = 255;
const SERIAL_IN: u8 = 0x09;
const SERIAL_OUT: u8 = 0x0a;
const I2S_16_BIT: u8 = 3 << 2;
const DAC_CONTROL: u8 = 0x31;
const DAC_MUTE: u8 = 0x60;

impl Rate {
    const fn clock_scale(self) -> u8 {
        // The digital clock is 256 × LRCLK, which is 3.072 or 12.288 MHz.
        // DIV_PRE is encoded as divisor minus one. MULT_PRE encodes log2.
        match self {
            Self::Hz12000 => 1 << 5,
            Self::Hz48000 => 1 << 3,
        }
    }
}

async fn write<I: I2c>(bus: &mut I, register: u8, value: u8) -> Result<(), I::Error> {
    bus.write(ADDRESS, &[register, value]).await
}

async fn read<I: I2c>(bus: &mut I, register: u8) -> Result<u8, I::Error> {
    let mut value = [0];
    bus.write_read(ADDRESS, &[register], &mut value).await?;
    Ok(value[0])
}

pub async fn chip_id<I: I2c>(bus: &mut I) -> Result<u16, I::Error> {
    let low = read(bus, 0xfd).await?;
    let high = read(bus, 0xfe).await?;
    Ok(u16::from_le_bytes([low, high]))
}

/// Read back the identity and the clock/serial configuration needed for
/// playback. Call while the amplifier is disabled and the DAC is muted.
pub async fn verify_playback<I: I2c>(bus: &mut I, rate: Rate) -> Result<bool, I::Error> {
    let matches = [
        (RESET, SERIAL_MASTER, SERIAL_MASTER),
        (CLOCK_ENABLE, 0x3f, ENABLE_MCLK_AND_CLOCKS),
        (CLOCK_SCALE, 0xf8, rate.clock_scale()),
        (ADC_OSR, 0xff, OSR_64),
        (DAC_OSR, 0xff, OSR_64),
        (ADC_DAC_DIV, 0xff, 0),
        (BCLK_CTRL, 0x1f, BCLK_DIV_4),
        (LRCLK_HIGH, 0x3f, (LRCLK_DIV_256 >> 8) as u8),
        (LRCLK_LOW, 0xff, LRCLK_DIV_256 as u8),
        (SERIAL_IN, 0xff, I2S_16_BIT),
        (DAC_CONTROL, DAC_MUTE, DAC_MUTE),
    ];
    if chip_id(bus).await? != EXPECTED_CHIP_ID {
        return Ok(false);
    }
    for (register, mask, expected) in matches {
        if read(bus, register).await? & mask != expected {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Configure clock divisors for a running 6.144 MHz MCLK.
pub async fn set_rate<I: I2c>(bus: &mut I, rate: Rate) -> Result<(), I::Error> {
    let preserved = read(bus, CLOCK_SCALE).await? & 0x07;
    write(bus, CLOCK_SCALE, preserved | rate.clock_scale()).await?;
    for (register, value) in [(ADC_OSR, OSR_64), (DAC_OSR, OSR_64), (ADC_DAC_DIV, 0)] {
        write(bus, register, value).await?;
    }
    let bclk_flags = read(bus, BCLK_CTRL).await? & 0xe0;
    write(bus, BCLK_CTRL, bclk_flags | BCLK_DIV_4).await?;
    let lrclk_flags = read(bus, LRCLK_HIGH).await? & 0xc0;
    write(bus, LRCLK_HIGH, lrclk_flags | (LRCLK_DIV_256 >> 8) as u8).await?;
    write(bus, LRCLK_LOW, LRCLK_DIV_256 as u8).await
}

/// Initialize in 16-bit I²S master mode with the DAC powered and muted.
pub async fn initialize<I: I2c, D: DelayNs>(
    bus: &mut I,
    delay: &mut D,
    rate: Rate,
) -> Result<(), I::Error> {
    // Reset the clock and serial blocks before powering the state machine.
    write(bus, RESET, RESET_BLOCKS).await?;
    delay.delay_ms(20).await;
    for (register, value) in [
        (RESET, 0),
        (RESET, CSM_ON),
        (CLOCK_ENABLE, ENABLE_MCLK_AND_CLOCKS),
    ] {
        write(bus, register, value).await?;
    }
    let clock = read(bus, BCLK_CTRL).await?;
    write(bus, BCLK_CTRL, clock | BCLK_DIV_4).await?;
    set_rate(bus, rate).await?;
    let reset = read(bus, RESET).await?;
    write(bus, RESET, reset | SERIAL_MASTER).await?;
    for (register, value) in [
        (SERIAL_IN, I2S_16_BIT),
        (SERIAL_OUT, I2S_16_BIT),
        (0x0d, 0x01),
        (0x0e, 0x02),
        (0x12, 0x00),
        (0x13, 0x10),
        (0x1c, 0x6a),
        (0x37, 0x08),
    ] {
        write(bus, register, value).await?;
    }
    mute(bus, true).await
}

pub async fn set_volume<I: I2c>(bus: &mut I, volume: u8) -> Result<(), I::Error> {
    let volume = u16::from(volume.min(100));
    let value = if volume == 0 {
        0
    } else {
        (volume * 256 / 100 - 1) as u8
    };
    write(bus, 0x32, value).await
}

pub async fn mute<I: I2c>(bus: &mut I, muted: bool) -> Result<(), I::Error> {
    let value = read(bus, DAC_CONTROL).await?;
    let flags = if muted { DAC_MUTE } else { 0 };
    write(bus, DAC_CONTROL, (value & !DAC_MUTE) | flags).await
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::convert::Infallible;
    use embedded_hal::i2c::{ErrorType, Operation};
    use futures::executor::block_on;

    struct Bus {
        registers: [u8; 256],
        selected: u8,
    }

    impl ErrorType for Bus {
        type Error = Infallible;
    }

    impl I2c for Bus {
        async fn transaction(
            &mut self,
            address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Self::Error> {
            assert_eq!(address, ADDRESS);
            for operation in operations {
                match operation {
                    Operation::Write(data) => {
                        self.selected = data[0];
                        if data.len() == 2 {
                            self.registers[usize::from(data[0])] = data[1];
                        }
                    }
                    Operation::Read(data) => data[0] = self.registers[usize::from(self.selected)],
                }
            }
            Ok(())
        }
    }

    #[derive(Default)]
    struct Delay(u64);
    impl DelayNs for Delay {
        async fn delay_ns(&mut self, ns: u32) {
            self.0 += u64::from(ns);
        }
    }

    #[test]
    fn initialization_enables_master_clock_and_starts_muted() {
        let mut bus = Bus {
            registers: [0; 256],
            selected: 0,
        };
        let mut delay = Delay::default();
        block_on(initialize(&mut bus, &mut delay, Rate::Hz12000)).unwrap();
        assert!(delay.0 >= 20_000_000);
        assert_eq!(bus.registers[0x00] & 0x40, 0x40);
        assert_eq!(bus.registers[0x01], 0x3f);
        assert_eq!(bus.registers[0x02] & 0xf8, 0x20);
        assert_eq!(bus.registers[0x09], 0x0c);
        assert_eq!(bus.registers[0x31] & 0x60, 0x60);
    }

    #[test]
    fn readback_rejects_wrong_identity_rate_and_configuration() {
        let mut bus = Bus {
            registers: [0; 256],
            selected: 0,
        };
        bus.registers[0xfd] = 0x83;
        bus.registers[0xfe] = 0x11;
        block_on(initialize(&mut bus, &mut Delay::default(), Rate::Hz12000)).unwrap();
        assert_eq!(block_on(chip_id(&mut bus)).unwrap(), EXPECTED_CHIP_ID);
        assert!(block_on(verify_playback(&mut bus, Rate::Hz12000)).unwrap());
        assert!(!block_on(verify_playback(&mut bus, Rate::Hz48000)).unwrap());
        bus.registers[0xfd] = 0;
        assert!(!block_on(verify_playback(&mut bus, Rate::Hz12000)).unwrap());
        bus.registers[0xfd] = 0x83;
        bus.registers[0x09] = 0;
        assert!(!block_on(verify_playback(&mut bus, Rate::Hz12000)).unwrap());
        bus.registers[0x09] = 0x0c;
        block_on(set_rate(&mut bus, Rate::Hz48000)).unwrap();
        assert!(block_on(verify_playback(&mut bus, Rate::Hz48000)).unwrap());
    }

    #[test]
    fn rate_and_mute_preserve_unrelated_register_bits() {
        let mut bus = Bus {
            registers: [0; 256],
            selected: 0,
        };
        bus.registers[0x02] = 0x05;
        bus.registers[0x06] = 0xa0;
        bus.registers[0x07] = 0xc0;
        bus.registers[0x31] = 0x83;
        block_on(set_rate(&mut bus, Rate::Hz12000)).unwrap();
        assert_eq!(bus.registers[0x02], 0x25);
        assert_eq!(bus.registers[0x06], 0xa3);
        assert_eq!(bus.registers[0x07], 0xc0);
        block_on(set_rate(&mut bus, Rate::Hz48000)).unwrap();
        assert_eq!(bus.registers[0x02], 0x0d);
        block_on(mute(&mut bus, true)).unwrap();
        assert_eq!(bus.registers[0x31], 0xe3);
        block_on(mute(&mut bus, false)).unwrap();
        assert_eq!(bus.registers[0x31], 0x83);
        block_on(set_volume(&mut bus, 100)).unwrap();
        assert_eq!(bus.registers[0x32], 255);
        block_on(set_volume(&mut bus, 0)).unwrap();
        assert_eq!(bus.registers[0x32], 0);
    }
}
