//! Observe CDC DTR transitions without consuming the CDC class request.
use embassy_usb::{
    Handler,
    control::{OutResponse, Recipient, Request, RequestType},
};

pub struct CatLineObserver {
    interface: u8,
    dtr: bool,
}

impl CatLineObserver {
    pub const fn new(interface: u8) -> Self {
        Self {
            interface,
            dtr: false,
        }
    }
}

impl Handler for CatLineObserver {
    fn reset(&mut self) {
        self.dtr = false;
        // Reset must wake a CAT write even if the host never asserted DTR.
        crate::cat_line_changed();
    }

    fn configured(&mut self, configured: bool) {
        if !configured {
            self.dtr = false;
            crate::cat_line_changed();
        }
    }

    fn enabled(&mut self, enabled: bool) {
        if !enabled {
            self.dtr = false;
            crate::cat_line_changed();
        }
    }

    fn control_out(&mut self, request: Request, data: &[u8]) -> Option<OutResponse> {
        if request.request_type == RequestType::Class
            && request.recipient == Recipient::Interface
            && request.index == u16::from(self.interface)
            && request.request == 0x22 // CDC SET_CONTROL_LINE_STATE
            && request.length == 0
            && data.is_empty()
        {
            let dtr = request.value & 1 != 0;
            if self.dtr != dtr {
                self.dtr = dtr;
                crate::cat_line_changed();
            }
        }
        // The CDC handler still owns validation and acknowledgement.
        None
    }
}
