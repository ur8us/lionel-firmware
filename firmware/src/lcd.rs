//! AXS15231B quad-SPI display driver for the Waveshare 3.49-inch board.
#[cfg(not(feature = "basic-receiver"))]
use astra918_firmware::lionel_display::{NATIVE_WIDTH, Strip};
#[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
use astra918_firmware::lionel_display::Frame;
#[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
use embassy_rp::{gpio::{Input, Pull}, peripherals::PIN_35};
use core::sync::atomic::{AtomicBool, Ordering};
use embassy_rp::{
    Peri, dma,
    gpio::{Level, Output},
    interrupt, pac,
    peripherals::{
        DMA_CH1, PIN_20, PIN_21, PIN_22, PIN_23, PIN_24, PIN_25, PIN_34, PIN_36, PIO1,
        PWM_SLICE10,
    },
    pio::{self, Direction, FifoJoin, ShiftConfig, ShiftDirection},
};
use embassy_time::{Duration, Instant, Timer, with_timeout};

static DMA_ERROR: AtomicBool = AtomicBool::new(false);
const LCD_DMA_IRQ_MASK: u32 = 1 << 1;
// Match the Waveshare demo bus rate at its 150 MHz system clock.
const LCD_QSPI_HZ: u32 = 37_500_000;
#[cfg(not(feature = "basic-receiver"))]
const LCD_TILE_ROWS: usize = if cfg!(feature = "drm-hf") { 16 } else { 40 };
#[cfg(not(feature = "basic-receiver"))]
const LCD_TILE_BYTES: usize = NATIVE_WIDTH * LCD_TILE_ROWS * 2;
#[cfg(not(feature = "basic-receiver"))]
static LCD_TILE: static_cell::ConstStaticCell<[u8; LCD_TILE_BYTES]> =
    static_cell::ConstStaticCell::new([0; LCD_TILE_BYTES]);
#[cfg(feature = "basic-receiver")]
static FRAME: static_cell::ConstStaticCell<astra918_firmware::lionel_display::Frame> =
    static_cell::ConstStaticCell::new(astra918_firmware::lionel_display::Frame::new());

/// Preserve Embassy's completion wakeup while turning its panic-on-bus-error
/// behavior into a display-local failure that the task can recover from.
pub struct DmaInterrupt;
impl interrupt::typelevel::Handler<interrupt::typelevel::DMA_IRQ_0> for DmaInterrupt {
    unsafe fn on_interrupt() {
        if pac::DMA.ints(0).read() & LCD_DMA_IRQ_MASK == 0 {
            return;
        }
        let channel = pac::DMA.ch(1);
        if channel.ctrl_trig().read().ahb_error() {
            DMA_ERROR.store(true, Ordering::Release);
            stop_and_clear_dma(channel);
            if channel.ctrl_trig().read().ahb_error() {
                // The transfer timeout will recover the display if the
                // error is still latched. Embassy would panic on it.
                pac::DMA.ints(0).write_value(LCD_DMA_IRQ_MASK);
                return;
            }
        }
        // SAFETY: this wrapper is invoked by the IRQ bound to this handler.
        unsafe {
            <dma::InterruptHandler<DMA_CH1> as interrupt::typelevel::Handler<
                interrupt::typelevel::DMA_IRQ_0,
            >>::on_interrupt();
        }
    }
}

fn stop_and_clear_dma(channel: pac::dma::Channel) {
    let mut ctrl = channel.ctrl_trig().read();
    ctrl.set_en(false);
    ctrl.set_read_error(true);
    ctrl.set_write_error(true);
    // CTRL_TRIG can start the failed transfer again. Use its non-triggering alias.
    channel.al1_ctrl().write_value(ctrl.0);
}

pub struct Display {
    screenshot: u32,
    #[cfg(feature = "basic-receiver")]
    frame: &'static mut astra918_firmware::lionel_display::Frame,
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    external_frame: Option<&'static mut Frame>,
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    external_frame_valid: bool,
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    te: Input<'static>,
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    te_active: bool,
    #[cfg(not(feature = "basic-receiver"))]
    tile: Option<&'static mut [u8; LCD_TILE_BYTES]>,
    #[cfg(not(feature = "basic-receiver"))]
    spectrum_history: astra918_firmware::lionel_spectrum::History,
    _common: pio::Common<'static, PIO1>,
    _program: pio::LoadedProgram<'static, PIO1>,
    _pins: [pio::Pin<'static, PIO1>; 5],
    sm: pio::StateMachine<'static, PIO1, 0>,
    config: pio::Config<'static, PIO1>,
    dma: dma::Channel<'static>,
    cs: Output<'static>,
    reset: Output<'static>,
    enable: Output<'static>,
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
        #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
        te: Peri<'static, PIN_35>,
        backlight: Peri<'static, PIN_36>,
        power: Output<'static>,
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
        let system_hz = u64::from(embassy_rp::clocks::clk_sys_freq());
        // Each QSPI clock takes two PIO instructions. Round the fixed-point
        // divider up so that overclocking the MCU cannot overclock the panel.
        let divider = (system_hz * 128).div_ceil(u64::from(LCD_QSPI_HZ));
        config.clock_divider = fixed::FixedU32::from_bits(divider.max(512) as u32);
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
            screenshot: 0,
            #[cfg(feature = "basic-receiver")]
            frame: FRAME.take(),
            #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
            external_frame: None,
            #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
            external_frame_valid: false,
            #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
            te: Input::new(te, Pull::Down),
            #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
            te_active: true,
            #[cfg(not(feature = "basic-receiver"))]
            tile: Some(LCD_TILE.take()),
            #[cfg(not(feature = "basic-receiver"))]
            spectrum_history: Default::default(),
            _common: common,
            _program: program,
            _pins: [clk, d0, d1, d2, d3],
            sm: sm0,
            config,
            dma: dma::Channel::new(dma, irqs),
            cs: Output::new(cs, Level::High),
            reset: Output::new(reset, Level::High),
            enable: power,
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
        self.set_brightness(0);
        Timer::after_millis(200).await;
        self.reset.set_low();
        Timer::after_millis(200).await;
        self.reset.set_high();
        Timer::after_millis(200).await;
        for &(command, data) in crate::lcd_init::INIT {
            self.register(command, data).await;
        }
        // The controller's cold-start sequence calls for more than 120 ms
        // between Sleep Out and Display On.
        self.register(0x11, &[]).await;
        Timer::after_millis(130).await;
        self.register(0x3a, &[0x55]).await; // RGB565
        #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
        self.register(0x35, &[0x00]).await; // TE pulses at vertical blanking.
        self.register(0x29, &[]).await;
        // Let the controller start scanning while the backlight is still off.
        Timer::after_millis(35).await;
    }

    /// Leave CS inactive and discard partial framing after a timed-out write.
    fn recover(&mut self) {
        self.cs.set_high();
        self.set_brightness(0);
        stop_and_clear_dma(pac::DMA.ch(1));
        pac::DMA.ints(0).write_value(LCD_DMA_IRQ_MASK);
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
            defmt::warn!("LCD initialization timed out");
            crate::LCD_FAULTS.fetch_add(1, Ordering::Relaxed);
            self.recover();
            false
        }
    }

    fn brightness_config(brightness: u8) -> embassy_rp::pwm::Config {
        let mut config = embassy_rp::pwm::Config::default();
        config.top = 100;
        config.divider = fixed::FixedU16::from_num(50);
        config.compare_a = astra918_firmware::lionel::backlight_compare(brightness);
        config
    }

    pub fn set_brightness(&mut self, brightness: u8) {
        if brightness == 0 { self.enable.set_low(); }
        self.backlight
            .set_config(&Self::brightness_config(brightness));
        if brightness != 0 { self.enable.set_high(); }
    }

    async fn begin_pixels(&mut self, end_row: usize) {
        let (columns, rows) =
            astra918_firmware::lionel_display::native_window(0, end_row)
                .expect("pixel window lies inside the native panel");
        self.register(0x2a, &columns).await;
        self.register(0x2b, &rows).await;
        // Waveshare's SetWindows issues RAMWR once before the quad pixel
        // transaction, whose header selects RAMWR again in quad mode.
        self.register(0x2c, &[]).await;
        self.cs.set_low();
        for byte in [0x32, 0, 0x2c, 0] {
            self.byte(byte).await;
        }
    }

    async fn send_strip(&mut self, pixels: &[u8]) -> Result<(), ()> {
        DMA_ERROR.store(false, Ordering::Release);
        self.sm.tx().dma_push(&mut self.dma, pixels, false).await;
        let hardware_error = pac::DMA.ch(1).ctrl_trig().read().ahb_error();
        let irq_error = DMA_ERROR.swap(false, Ordering::AcqRel);
        if hardware_error || irq_error {
            return Err(());
        }
        Ok(())
    }

    /// The caller owns this reserved portion of mapped PSRAM for the display.
    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    pub unsafe fn enable_external_frame(&mut self, address: usize) {
        // SAFETY: Startup reserves an aligned, exclusive Frame allocation.
        let storage = unsafe { &mut *(address as *mut core::mem::MaybeUninit<Frame>) };
        Frame::initialize(storage);
        // SAFETY: Frame::initialize writes every field in place.
        self.external_frame = Some(unsafe { storage.assume_init_mut() });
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
        self.screenshot = crate::lionel_screenshot::begin(panel.display_orientation()).await;
        let rows = if self.screenshot != 0 { None } else { rows };
        let ok = self.redraw_inner(panel, settings, level, recording, status, rows).await;
        crate::lionel_screenshot::finish(self.screenshot, ok).await;
        self.screenshot = 0;
        ok
    }

    #[cfg(not(feature = "basic-receiver"))]
    async fn redraw_inner(
        &mut self,
        panel: &astra918_firmware::lionel_ui::Panel,
        settings: &astra918_firmware::lionel::Settings,
        level: u8,
        recording: bool,
        status: astra918_firmware::lionel_ui::ReceiverStatus,
        rows: Option<core::ops::Range<usize>>,
    ) -> bool {
        #[cfg(feature = "drm-hf-audio")]
        let _transfer = crate::lionel_drm_runtime::LCD_TRANSFER.lock().await;
        if panel.screen.is_spectrum()
            && let Some(mut workspace) = crate::Workspace::try_acquire()
        {
            let clear = self.spectrum_history.epoch != panel.spectrum_epoch;
            if let Some((tile, history)) = workspace.spectrum_buffers(320 * NATIVE_WIDTH * 2, clear) {
                if clear {
                    self.spectrum_history = Default::default();
                    self.spectrum_history.epoch = panel.spectrum_epoch;
                }
                if let Some(row) = &panel.spectrum {
                    self.spectrum_history.push(history, panel.spectrum_row, row, panel.spectrum_scale.unwrap_or_default());
                }
                #[cfg(feature = "drm-hf")]
                { self.external_frame_valid = false; }
                #[cfg(not(feature = "drm-hf"))]
                crate::WORKSPACE_FRAME_VALID.store(false, Ordering::Relaxed);
                return self.redraw_tile::<false>(
                    panel, settings, level, recording, status, rows, tile, Some(history),
                ).await;
            }
        }
        #[cfg(not(feature = "drm-hf"))]
        if let Some(mut workspace) = crate::Workspace::try_acquire()
            && let Some((frame, valid)) = workspace.lcd_frame()
        {
            return self.redraw_sram(frame, valid, panel, settings, level, recording, status, rows).await;
        }
        #[cfg(feature = "drm-hf")]
        if let Some(mut workspace) = crate::Workspace::try_acquire()
            && let Some(pixels) = workspace.display_tile(320 * NATIVE_WIDTH * 2)
        {
            // Most screens and the FM, RDS and DRM analyzers leave the
            // decoder arena free. Render in two SRAM passes without writing
            // each pixel through the shared flash/PSRAM bus.
            self.external_frame_valid = false;
            return self.redraw_tile::<false>(panel, settings, level, recording, status, rows, pixels, None).await;
        }
        let pixels = self.tile.take().unwrap();
        let ok = self.redraw_tile::<true>(panel, settings, level, recording, status, rows, pixels, None).await;
        self.tile = Some(pixels);
        ok
    }

    #[cfg(not(any(feature = "basic-receiver", feature = "drm-hf")))]
    async fn redraw_sram(
        &mut self,
        frame: &mut astra918_firmware::lionel_display::Frame,
        valid: bool,
        panel: &astra918_firmware::lionel_ui::Panel,
        settings: &astra918_firmware::lionel::Settings,
        level: u8,
        recording: bool,
        status: astra918_firmware::lionel_ui::ReceiverStatus,
        rows: Option<core::ops::Range<usize>>,
    ) -> bool {
        use astra918_firmware::{lionel_portrait, lionel_ui::{self, ReceiverStatus, Screen, ThemeTarget}};
        let started = Instant::now();
        let orientation = panel.display_orientation();
        let rows = rows.filter(|_| valid);
        let status_only = panel.screen == Screen::Home
            && rows.as_ref() == Some(&(224..640)) && panel.pressed_bounds().is_none();
        let decoder_cycle = panel.shows_decoder_cycle();
        let native_rows = rows.map(|rows| match orientation {
            1 if panel.screen == Screen::Home => 0..280,
            3 if panel.screen == Screen::Home => 360..640,
            1 if decoder_cycle => rows,
            3 if decoder_cycle => 640 - rows.end..640 - rows.start,
            1 | 3 => 0..640,
            2 => 640 - rows.end..640 - rows.start,
            _ => rows,
        }).unwrap_or(0..640);
        let end = if decoder_cycle { 640 } else { native_rows.end };
        frame.set_orientation(orientation);
        frame.set_native_rows(native_rows);
        if !status_only {
            let _ = lionel_ui::draw(frame, panel, settings);
        }
        if panel.screen == Screen::Home {
            let mut target = ThemeTarget::new(frame, settings.theme);
            if orientation % 2 == 0
                && (status_only || panel.seeking || recording || status != ReceiverStatus::Ready)
            {
                let status = if panel.seeking { ReceiverStatus::Searching } else { status };
                let _ = lionel_ui::draw_receive_status(&mut target, panel, settings, level, recording, status);
            } else if orientation % 2 == 1 && status_only {
                let _ = lionel_portrait::draw_receive_status(&mut target, panel, settings, recording);
            }
        }
        #[cfg(feature = "touch-trace")]
        panel.draw_touch_dots(frame);
        crate::LCD_DRAW_US_MAX.fetch_max(started.elapsed().as_micros() as u32, Ordering::Relaxed);
        self.send_frame_pixels(frame.pixels(), end, started).await
    }

    #[cfg(not(any(feature = "basic-receiver", feature = "drm-hf")))]
    async fn send_frame_pixels(&mut self, pixels: &[u8], end: usize, started: Instant) -> bool {
        if end == 0 {
            return true;
        }
        crate::lionel_screenshot::pixels(self.screenshot, &pixels[..end * NATIVE_WIDTH * 2]).await;
        let transfer = with_timeout(Duration::from_millis(50), async {
            // Restart RAMWR at zero, even when only a prefix changed.
            self.begin_pixels(end).await;
            self.send_strip(&pixels[..end * NATIVE_WIDTH * 2]).await?;
            self.drain().await;
            self.cs.set_high();
            Ok::<(), ()>(())
        }).await;
        if !matches!(transfer, Ok(Ok(()))) {
            crate::LCD_FAULTS.fetch_add(1, Ordering::Relaxed);
            self.recover();
            return false;
        }
        crate::LCD_FRAME_US_MAX.fetch_max(started.elapsed().as_micros() as u32, Ordering::Relaxed);
        true
    }

    #[cfg(all(feature = "drm-hf", not(feature = "basic-receiver")))]
    async fn send_drm_pixels(&mut self, pixels: &[u8], end: usize, tile: &mut [u8]) -> bool {
        crate::lionel_screenshot::pixels(self.screenshot, &pixels[..end * NATIVE_WIDTH * 2]).await;
        let half = tile.len() / 2;
        let (mut sending, mut next) = tile.split_at_mut(half);
        let mut strips = pixels[..end * NATIVE_WIDTH * 2].chunks(half);
        let first = strips.next().unwrap();
        sending[..first.len()].copy_from_slice(first);
        let mut length = first.len();

        if self.te_active
            && with_timeout(Duration::from_millis(25), self.te.wait_for_rising_edge()).await.is_err()
        {
            self.te_active = false;
            defmt::warn!("LCD vertical sync unavailable");
        }
        let started = Instant::now();
        // A busy receiver can take longer than one deadline to copy and
        // transmit a whole frame. Watch for lack of progress on each DMA
        // strip, so a healthy transfer never triggers a dark panel reset.
        let deadline = Duration::from_millis(80);
        let result: Result<(), ()> = async {
            with_timeout(deadline, self.begin_pixels(end)).await.map_err(|_| ())?;
            // Overlap the PSRAM copy with the previous strip's transfer.
            // The DMA reads internal SRAM exclusively, with CS held low.
            for source in strips {
                DMA_ERROR.store(false, Ordering::Release);
                let dma = self.sm.tx().dma_push(&mut self.dma, &sending[..length], false);
                next[..source.len()].copy_from_slice(source);
                with_timeout(deadline, dma).await.map_err(|_| ())?;
                if DMA_ERROR.swap(false, Ordering::AcqRel) || pac::DMA.ch(1).ctrl_trig().read().ahb_error() {
                    return Err(());
                }
                length = source.len();
                core::mem::swap(&mut sending, &mut next);
            }
            with_timeout(deadline, self.send_strip(&sending[..length])).await.map_err(|_| ())??;
            with_timeout(deadline, self.drain()).await.map_err(|_| ())?;
            self.cs.set_high();
            Ok(())
        }.await;
        if result.is_ok() {
            defmt::trace!("LCD DRM frame rows={} synchronized={} transfer_us={=u64}",
                end, self.te_active, started.elapsed().as_micros());
            true
        } else {
            defmt::warn!("LCD staged frame transfer stalled or DMA failed");
            crate::LCD_FAULTS.fetch_add(1, Ordering::Relaxed);
            self.recover();
            false
        }
    }

    #[cfg(not(any(feature = "basic-receiver", feature = "drm-hf")))]
    pub async fn redraw_tuning(
        &mut self,
        panel: &astra918_firmware::lionel_ui::Panel,
        settings: &astra918_firmware::lionel::Settings,
        digits_changed: bool,
        status: Option<(u32, bool, astra918_firmware::lionel_ui::ReceiverStatus)>,
    ) -> bool {
        use astra918_firmware::{lionel_portrait, lionel_ui::{self, ReceiverStatus, ThemeTarget}};
        if let Some(mut workspace) = crate::Workspace::try_acquire()
            && let Some((frame, true)) = workspace.lcd_frame()
        {
            let started = Instant::now();
            let orientation = panel.display_orientation();
            frame.set_orientation(orientation);
            frame.set_native_rows(0..640);
            let _ = lionel_ui::redraw_home_tuning(frame, panel, settings, digits_changed);
            if let Some((level, recording, state)) = status {
                let mut target = ThemeTarget::new(frame, settings.theme);
                if orientation % 2 == 0 {
                    let _ = lionel_ui::draw_receive_status(&mut target, panel, settings, level as u8, recording, state);
                } else {
                    let _ = lionel_portrait::draw_receive_status(&mut target, panel, settings, recording);
                }
            }
            let end = match orientation {
                0 if !digits_changed && status.is_none() => 224,
                1 if status.is_none() => 206,
                1 => 245,
                _ => 640,
            };
            return self.send_frame_pixels(frame.pixels(), end, started).await;
        }
        let (level, recording, state) = status.unwrap_or((
            u32::from(panel.meter), panel.recording,
            if panel.ready { ReceiverStatus::Ready } else { ReceiverStatus::Starting },
        ));
        self.redraw(panel, settings, level as u8, recording, state, None).await
    }

    #[cfg(not(feature = "basic-receiver"))]
    async fn redraw_tile<const EXTERNAL: bool>(
        &mut self,
        panel: &astra918_firmware::lionel_ui::Panel,
        settings: &astra918_firmware::lionel::Settings,
        level: u8,
        recording: bool,
        status: astra918_firmware::lionel_ui::ReceiverStatus,
        rows: Option<core::ops::Range<usize>>,
        pixels: &mut [u8],
        waterfall: Option<&[u8]>,
    ) -> bool {
        let redraw_started = Instant::now();
        let status = if panel.seeking { astra918_firmware::lionel_ui::ReceiverStatus::Searching } else { status };
        let orientation = panel.display_orientation();
        let decoder_cycle = panel.shows_decoder_cycle();
        let tile_rows = pixels.len() / (NATIVE_WIDTH * 2);
        #[cfg(feature = "drm-hf")]
        let rows = if EXTERNAL && self.external_frame.is_some() && !self.external_frame_valid {
            None
        } else {
            rows
        };
        let rows = if orientation % 2 == 1 {
            rows.map(|rows| {
                let logical = if panel.screen == astra918_firmware::lionel_ui::Screen::Home {
                    0..280
                } else if panel.screen == astra918_firmware::lionel_ui::Screen::Time {
                    592..640
                } else if decoder_cycle {
                    rows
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
        // Restart RAMWR at row zero and keep CS asserted across DMA strips.
        // On this QSPI controller a new RAMWR can reset the write cursor even
        // after changing RASET. A prefix refresh leaves the remaining rows intact.
        if rows.is_empty() {
            return true;
        }
        // Live cycle updates can end at a different LCD row each time.
        // Keep the panel's write window and transfer full-size on this view.
        let end = if decoder_cycle { 640 } else { rows.end };
        #[cfg(feature = "drm-hf")]
        if EXTERNAL && let Some(frame) = self.external_frame.as_deref_mut() {
            use astra918_firmware::lionel_ui;
            frame.set_orientation(orientation);
            frame.set_native_rows(rows.clone());
            let _ = lionel_ui::draw(frame, panel, settings);
            if panel.screen == lionel_ui::Screen::Home && orientation % 2 == 0 {
                let _ = lionel_ui::draw_receive_status(
                    &mut lionel_ui::ThemeTarget::new(frame, settings.theme),
                    panel, settings, level, recording, status,
                );
            }
            #[cfg(feature = "touch-trace")]
            panel.draw_touch_dots(frame);
        }
        #[cfg(feature = "drm-hf")]
        if EXTERNAL
            && (decoder_cycle || matches!(panel.screen, astra918_firmware::lionel_ui::Screen::Drm
                | astra918_firmware::lionel_ui::Screen::DrmServices
                | astra918_firmware::lionel_ui::Screen::DrmJournaline))
            && let Some(frame) = self.external_frame.take()
        {
            let ok = self.send_drm_pixels(frame.pixels(), end, pixels).await;
            self.external_frame = Some(frame);
            self.external_frame_valid = ok;
            if ok {
                crate::LCD_FRAME_US_MAX.fetch_max(redraw_started.elapsed().as_micros() as u32, Ordering::Relaxed);
            }
            return ok;
        }
        if with_timeout(Duration::from_millis(50), self.begin_pixels(end))
            .await
            .is_err()
        {
            defmt::warn!("LCD pixel command timed out");
            crate::LCD_FAULTS.fetch_add(1, Ordering::Relaxed);
            self.recover();
            return false;
        }
        for row in (0..end).step_by(tile_rows) {
            let started = Instant::now();
            let bytes = (end - row).min(tile_rows) * NATIVE_WIDTH * 2;
            #[cfg(feature = "drm-hf")]
            let external_pixels = self.external_frame.as_ref().filter(|_| EXTERNAL).map(|frame| {
                let offset = row * NATIVE_WIDTH * 2;
                &frame.pixels()[offset..offset + bytes]
            });
            #[cfg(not(feature = "drm-hf"))]
            let external_pixels: Option<&[u8]> = None;
            if let Some(source) = external_pixels {
                pixels[..bytes].copy_from_slice(source);
            } else {
                use astra918_firmware::lionel_ui;
                pixels.fill(0);
                let mut target = Strip::tile(row, pixels, orientation).unwrap();
                target.draw_panel(panel, settings);
                if panel.spectrum_waterfall && panel.spectrum.is_some()
                    && let Some(pixels) = waterfall
                {
                    target.draw_waterfall(&self.spectrum_history, pixels, panel.spectrum_marker_column(settings));
                }
                if panel.screen == lionel_ui::Screen::Home && orientation % 2 == 0 {
                    let _ = lionel_ui::draw_receive_status(
                        &mut lionel_ui::ThemeTarget::new(&mut target, settings.theme),
                        panel, settings, level, recording, status,
                    );
                }
            }
            #[cfg(feature = "touch-trace")]
            if external_pixels.is_none() {
                panel.draw_touch_dots(&mut Strip::tile(row, pixels, orientation).unwrap());
            }
            crate::lionel_screenshot::pixels(self.screenshot, &pixels[..bytes]).await;
            let transfer = with_timeout(Duration::from_millis(50), self.send_strip(&pixels[..bytes])).await;
            if !matches!(transfer, Ok(Ok(()))) {
                defmt::warn!("LCD DMA failed at row={} timeout={}", row, transfer.is_err());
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
        if with_timeout(Duration::from_millis(50), self.drain())
            .await
            .is_err()
        {
            defmt::warn!("LCD pixel drain timed out");
            crate::LCD_FAULTS.fetch_add(1, Ordering::Relaxed);
            self.recover();
            return false;
        }
        self.cs.set_high();
        #[cfg(feature = "drm-hf")]
        if EXTERNAL {
            self.external_frame_valid = self.external_frame.is_some();
        }
        crate::LCD_FRAME_US_MAX.fetch_max(redraw_started.elapsed().as_micros() as u32, Ordering::Relaxed);
        true
    }

    #[cfg(feature = "basic-receiver")]
    async fn redraw_inner(
        &mut self,
        panel: &astra918_firmware::lionel_ui::Panel,
        settings: &astra918_firmware::lionel::Settings,
        level: u8,
        recording: bool,
        status: astra918_firmware::lionel_ui::ReceiverStatus,
        rows: Option<core::ops::Range<usize>>,
    ) -> bool {
        let started = Instant::now();
        let status = if panel.seeking { astra918_firmware::lionel_ui::ReceiverStatus::Searching } else { status };
        let orientation = panel.display_orientation();
        self.frame.set_orientation(orientation);
        let full_redraw = rows.is_none();
        let status_only = panel.screen == astra918_firmware::lionel_ui::Screen::Home
            && rows.as_ref() == Some(&(224..640));
        let rows = rows.map(|rows| match orientation {
            1 | 3 => {
                let logical = if panel.screen == astra918_firmware::lionel_ui::Screen::Home {
                    0..280
                } else if panel.screen == astra918_firmware::lionel_ui::Screen::Time {
                    592..640
                } else {
                    0..640
                };
                if orientation == 3 { 640 - logical.end..640 - logical.start } else { logical }
            }
            2 => 640 - rows.end..640 - rows.start,
            _ => rows,
        }).unwrap_or(0..640);
        self.frame.set_native_rows(rows);
        if !status_only {
            let _ = astra918_firmware::lionel_ui::draw(self.frame, panel, settings);
        }
        if panel.screen == astra918_firmware::lionel_ui::Screen::Home && (status_only || orientation % 2 == 0) {
            self.paint_receive_status(panel, settings, (u32::from(level), recording, status));
        }
        #[cfg(feature = "touch-trace")]
        panel.draw_touch_dots(self.frame);
        let draw_us = started.elapsed().as_micros() as u32;
        crate::LCD_DRAW_US_MAX.fetch_max(draw_us, Ordering::Relaxed);
        if !self.send_frame().await {
            return false;
        }
        let frame_us = started.elapsed().as_micros() as u32;
        crate::LCD_FRAME_US_MAX.fetch_max(frame_us, Ordering::Relaxed);
        if full_redraw {
            defmt::info!("frame screen={} draw_us={} total_us={}", panel.screen as u8, draw_us, frame_us);
        }
        true
    }

    #[cfg(feature = "basic-receiver")]
    pub async fn redraw_tuning(
        &mut self,
        panel: &astra918_firmware::lionel_ui::Panel,
        settings: &astra918_firmware::lionel::Settings,
        digits_changed: bool,
        status: Option<(u32, bool, astra918_firmware::lionel_ui::ReceiverStatus)>,
    ) -> bool {
        let started = Instant::now();
        self.frame.set_native_rows(0..640);
        let _ = astra918_firmware::lionel_ui::redraw_home_tuning(
            self.frame, panel, settings, digits_changed,
        );
        if let Some(status) = status {
            self.paint_receive_status(panel, settings, status);
        }
        let draw_us = started.elapsed().as_micros() as u32;
        if !self.send_frame().await {
            return false;
        }
        defmt::info!(
            "tuning frame digits={} draw_us={} total_us={}",
            digits_changed, draw_us, started.elapsed().as_micros(),
        );
        true
    }

    #[cfg(feature = "basic-receiver")]
    fn paint_receive_status(
        &mut self,
        panel: &astra918_firmware::lionel_ui::Panel,
        settings: &astra918_firmware::lionel::Settings,
        (level, recording, status): (u32, bool, astra918_firmware::lionel_ui::ReceiverStatus),
    ) {
        use astra918_firmware::lionel_ui;
        let mut target = lionel_ui::ThemeTarget::new(self.frame, settings.theme);
        if panel.display_orientation() % 2 == 0 {
            let _ = lionel_ui::draw_receive_status(&mut target, panel, settings, level as u8, recording, status);
        } else {
            let _ = astra918_firmware::lionel_portrait::draw_receive_status(&mut target, panel, settings, recording);
        }
    }

    #[cfg(feature = "basic-receiver")]
    async fn send_frame(&mut self) -> bool {
        crate::lionel_screenshot::pixels(self.screenshot, self.frame.pixels()).await;
        let _bus = crate::LCD_TOUCH_BUS.lock().await;
        let transfer = with_timeout(Duration::from_millis(100), async {
            self.begin_pixels(640).await;
            DMA_ERROR.store(false, Ordering::Release);
            self.sm.tx().dma_push(&mut self.dma, self.frame.pixels(), false).await;
            if pac::DMA.ch(1).ctrl_trig().read().ahb_error()
                || DMA_ERROR.swap(false, Ordering::AcqRel)
            {
                return Err(());
            }
            self.drain().await;
            self.cs.set_high();
            Ok(())
        }).await;
        if !matches!(transfer, Ok(Ok(()))) {
            crate::LCD_FAULTS.fetch_add(1, Ordering::Relaxed);
            self.recover();
            return false;
        }
        true
    }

}
