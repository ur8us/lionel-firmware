//! AXS15231B quad-SPI display driver for the Waveshare 3.49-inch board.
use astra918_firmware::lionel_display::{STRIP_BYTES as BYTES, STRIP_ROWS as ROWS, Strip};
use core::sync::atomic::{AtomicBool, Ordering};
use embassy_rp::{
    Peri, dma,
    gpio::{Level, Output},
    interrupt, pac,
    peripherals::{
        DMA_CH1, PIN_20, PIN_21, PIN_22, PIN_23, PIN_24, PIN_25, PIN_34, PIN_36, PIN_37, PIO1,
        PWM_SLICE10,
    },
    pio::{self, Direction, FifoJoin, ShiftConfig, ShiftDirection},
};
use embassy_time::{Duration, Instant, Timer, with_timeout};

static DMA_ERROR: AtomicBool = AtomicBool::new(false);

/// Preserve Embassy's completion wakeup while turning its panic-on-bus-error
/// behavior into a display-local failure that the task can recover from.
pub struct DmaInterrupt;
impl interrupt::typelevel::Handler<interrupt::typelevel::DMA_IRQ_0> for DmaInterrupt {
    unsafe fn on_interrupt() {
        let channel = pac::DMA.ch(1);
        if channel.ctrl_trig().read().ahb_error() {
            DMA_ERROR.store(true, Ordering::Release);
            channel.ctrl_trig().modify(|w| {
                w.set_read_error(true);
                w.set_write_error(true);
            });
        }
        // SAFETY: this wrapper is invoked by the IRQ bound to this handler.
        unsafe {
            <dma::InterruptHandler<DMA_CH1> as interrupt::typelevel::Handler<
                interrupt::typelevel::DMA_IRQ_0,
            >>::on_interrupt();
        }
    }
}

pub struct Display {
    _common: pio::Common<'static, PIO1>,
    _program: pio::LoadedProgram<'static, PIO1>,
    _pins: [pio::Pin<'static, PIO1>; 5],
    sm: pio::StateMachine<'static, PIO1, 0>,
    config: pio::Config<'static, PIO1>,
    dma: dma::Channel<'static>,
    cs: Output<'static>,
    reset: Output<'static>,
    _power: Output<'static>,
    backlight: embassy_rp::pwm::Pwm<'static>,
}

impl Display {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        peripheral: Peri<'static, PIO1>,
        dma: Peri<'static, DMA_CH1>,
        clk: Peri<'static, PIN_20>,
        d0: Peri<'static, PIN_21>,
        d1: Peri<'static, PIN_22>,
        d2: Peri<'static, PIN_23>,
        d3: Peri<'static, PIN_24>,
        cs: Peri<'static, PIN_25>,
        reset: Peri<'static, PIN_34>,
        backlight: Peri<'static, PIN_36>,
        power: Peri<'static, PIN_37>,
        pwm: Peri<'static, PWM_SLICE10>,
        irqs: crate::Irqs,
    ) -> Self {
        let pio::Pio {
            mut common,
            mut sm0,
            ..
        } = pio::Pio::new(peripheral, irqs);
        let clk = common.make_pio_pin(clk);
        let d0 = common.make_pio_pin(d0);
        let d1 = common.make_pio_pin(d1);
        let d2 = common.make_pio_pin(d2);
        let d3 = common.make_pio_pin(d3);
        let assembly = ::pio::pio_asm!(
            ".side_set 1 opt",
            ".wrap_target",
            "out pins, 4 side 0",
            "nop side 1",
            ".wrap",
        );
        let program = common.load_program(&assembly.program);
        let mut config = pio::Config::default();
        config.use_program(&program, &[&clk]);
        config.set_out_pins(&[&d0, &d1, &d2, &d3]);
        config.clock_divider = fixed::FixedU32::from_num(2);
        config.shift_out = ShiftConfig {
            auto_fill: true,
            threshold: 8,
            direction: ShiftDirection::Left,
        };
        config.fifo_join = FifoJoin::TxOnly;
        sm0.set_config(&config);
        sm0.set_pin_dirs(Direction::Out, &[&clk, &d0, &d1, &d2, &d3]);
        sm0.set_enable(true);
        Self {
            _common: common,
            _program: program,
            _pins: [clk, d0, d1, d2, d3],
            sm: sm0,
            config,
            dma: dma::Channel::new(dma, irqs),
            cs: Output::new(cs, Level::High),
            reset: Output::new(reset, Level::High),
            _power: Output::new(power, Level::High),
            backlight: embassy_rp::pwm::Pwm::new_output_a(
                pwm,
                backlight,
                Self::brightness_config(0),
            ),
        }
    }

    async fn byte(&mut self, byte: u8) {
        // The controller receives command bytes serially on D0, encoded as
        // four 4-bit transfers through the same PIO program as pixel data.
        for pair in (0..4).rev() {
            let encoded = ((byte >> (2 * pair)) & 1) | (((byte >> (2 * pair + 1)) & 1) << 4);
            self.sm.tx().wait_push(u32::from(encoded) << 24).await;
        }
    }

    async fn drain(&mut self) {
        while !self.sm.tx().empty() {
            embassy_futures::yield_now().await;
        }
        Timer::after_micros(2).await;
    }

    async fn register(&mut self, register: u8, data: &[u8]) {
        self.cs.set_low();
        for byte in [0x02, 0, register, 0] {
            self.byte(byte).await;
        }
        for &byte in data {
            self.byte(byte).await;
        }
        self.drain().await;
        self.cs.set_high();
    }

    pub async fn initialize(&mut self) {
        Timer::after_millis(200).await;
        self.reset.set_low();
        Timer::after_millis(200).await;
        self.reset.set_high();
        Timer::after_millis(200).await;
        for &(command, data) in crate::lcd_init::INIT {
            self.register(command, data).await;
        }
        self.set_brightness(100);
    }

    /// Leave CS inactive and discard partial framing after a timed-out write.
    fn recover(&mut self) {
        self.cs.set_high();
        self.set_brightness(0);
        pac::DMA.ch(1).ctrl_trig().modify(|w| {
            w.set_read_error(true);
            w.set_write_error(true);
        });
        pac::DMA.ints(0).write_value(1 << 1);
        DMA_ERROR.store(false, Ordering::Release);
        self.sm.set_enable(false);
        self.sm.clear_fifos();
        self.sm.restart();
        self.sm.set_config(&self.config);
        self.sm.set_enable(true);
    }

    pub async fn initialize_checked(&mut self) -> bool {
        if with_timeout(Duration::from_secs(2), self.initialize())
            .await
            .is_ok()
        {
            true
        } else {
            crate::LCD_FAULTS.fetch_add(1, Ordering::Relaxed);
            self.recover();
            false
        }
    }

    fn brightness_config(brightness: u8) -> embassy_rp::pwm::Config {
        let mut config = embassy_rp::pwm::Config::default();
        config.top = 100;
        config.divider = fixed::FixedU16::from_num(50);
        config.compare_a = if brightness == 0 {
            101
        } else {
            u16::from(100 - brightness.min(100))
        };
        config
    }

    pub fn set_brightness(&mut self, brightness: u8) {
        self.backlight
            .set_config(&Self::brightness_config(brightness));
    }

    async fn strip(&mut self, first_row: u16, pixels: &[u8; BYTES]) -> Result<(), ()> {
        let (columns, rows) =
            astra918_firmware::lionel_display::native_window(usize::from(first_row), ROWS)
                .expect("strip lies inside the native panel");
        self.register(0x2a, &columns).await;
        self.register(0x2b, &rows).await;
        // Waveshare's SetWindows issues RAMWR once before the quad pixel
        // transaction, whose header selects RAMWR again in quad mode.
        self.register(0x2c, &[]).await;
        self.cs.set_low();
        for byte in [0x32, 0, 0x2c, 0] {
            self.byte(byte).await;
        }
        DMA_ERROR.store(false, Ordering::Release);
        self.sm.tx().dma_push(&mut self.dma, pixels, false).await;
        let hardware_error = pac::DMA.ch(1).ctrl_trig().read().ahb_error();
        let irq_error = DMA_ERROR.swap(false, Ordering::AcqRel);
        if hardware_error || irq_error {
            return Err(());
        }
        self.drain().await;
        self.cs.set_high();
        Ok(())
    }

    pub async fn redraw(
        &mut self,
        panel: &astra918_firmware::lionel_ui::Panel,
        settings: &astra918_firmware::lionel::Settings,
        level: u8,
        recording: bool,
        status: astra918_firmware::lionel_ui::ReceiverStatus,
        rows: Option<core::ops::Range<usize>>,
    ) -> bool {
        let mut pixels = [0u8; BYTES];
        let orientation = panel.orientation.min(3);
        let rows = if orientation % 2 == 1 {
            rows.map(|_| {
                let logical = if panel.screen == astra918_firmware::lionel_ui::Screen::Home {
                    0..160
                } else if panel.screen == astra918_firmware::lionel_ui::Screen::Time {
                    592..640
                } else {
                    0..640
                };
                if orientation == 3 {
                    640 - logical.end..640 - logical.start
                } else {
                    logical
                }
            })
        } else {
            rows
        };
        let rows = rows
            .map(|r| {
                if orientation == 2 {
                    640 - r.end..640 - r.start
                } else {
                    r
                }
            })
            .unwrap_or(0..640);
        for row in rows.step_by(ROWS) {
            let started = Instant::now();
            pixels.fill(0);
            let mut target = Strip::oriented(row, &mut pixels, orientation).unwrap();
            let _ = astra918_firmware::lionel_ui::draw(&mut target, panel, settings);
            if panel.screen == astra918_firmware::lionel_ui::Screen::Home && orientation % 2 == 0 {
                let _ = astra918_firmware::lionel_ui::draw_status_state(
                    &mut astra918_firmware::lionel_ui::ThemeTarget::new(
                        &mut target,
                        settings.theme,
                    ),
                    level,
                    recording,
                    status,
                );
            }
            if !matches!(
                with_timeout(Duration::from_millis(50), self.strip(row as u16, &pixels)).await,
                Ok(Ok(()))
            ) {
                crate::LCD_FAULTS.fetch_add(1, Ordering::Relaxed);
                self.recover();
                return false;
            }
            crate::LCD_STRIP_US_MAX.fetch_max(
                started.elapsed().as_micros().min(u64::from(u32::MAX)) as u32,
                Ordering::Relaxed,
            );
            embassy_futures::yield_now().await;
        }
        true
    }
}
