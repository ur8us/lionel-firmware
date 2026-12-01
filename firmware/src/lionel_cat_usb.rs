//! Observe CDC DTR transitions without consuming the CDC class request.
use embassy_usb::{
    Handler,
    control::{OutResponse, Recipient, Request, RequestType},
};

pub struct CatLineObserver {
    interface: u8,
    dtr: bool,
    baud_1200: bool,
}

impl CatLineObserver {
    pub const fn new(interface: u8) -> Self {
        Self {
            interface,
            dtr: false,
            baud_1200: false,
        }
    }
}

impl Handler for CatLineObserver {
    fn reset(&mut self) {
        self.baud_1200 = false;
        self.dtr = false;
        // Reset must wake a CAT write even if the host never asserted DTR.
        crate::cat_line_changed();
    }

    fn configured(&mut self, configured: bool) {
        if !configured {
            self.baud_1200 = false;
            self.dtr = false;
            crate::cat_line_changed();
        }
    }

    fn enabled(&mut self, enabled: bool) {
        if !enabled {
            self.baud_1200 = false;
            self.dtr = false;
            crate::cat_line_changed();
        }
    }

    fn control_out(&mut self, request: Request, data: &[u8]) -> Option<OutResponse> {
        if request.request_type != RequestType::Class
            || request.recipient != Recipient::Interface
            || request.index != u16::from(self.interface)
        {
            return None;
        }
        match request.request {
            0x20 if request.value == 0 && request.length == 7 && data.len() == 7 => {
                self.baud_1200 = data[..4] == 1200u32.to_le_bytes();
            }
            0x22 if request.length == 0 && data.is_empty() => {
                let dtr = request.value & 1 != 0;
                if self.dtr != dtr {
                    self.dtr = dtr;
                    crate::cat_line_changed();
                    if self.baud_1200 && !dtr {
                        crate::request_usb_boot();
                    }
                }
            }
            _ => {}
        }
        // The CDC handler still owns validation and acknowledgement.
        None
    }
}
