// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! A display on the STM32H7's LTDC: a panel of `WIDTH` by `HEIGHT`, shown
//! one layer of 8-bit palette indices (L8) through the controller's colour
//! look-up table.
//!
//! The frame the controller scans out is this task's, in SRAM4, which the
//! LTDC can reach (it cannot reach the TCMs); a client's frame is copied
//! into it, out of the client's lease, when the client says it is done
//! drawing. So a client draws at its own pace into memory of its own, and
//! no frame is shown half drawn but for the copy itself.
//!
//! Use the display-api crate to talk to it.

#![no_std]
#![no_main]

use core::mem::MaybeUninit;

use drv_display_api::DisplayError;
use drv_stm32xx_sys_api::{Peripheral, Sys};
use idol_runtime::{
    ClientError, Leased, LenLimit, NotificationHandler, R, RequestError,
};
use userlib::{RecvMessage, task_slot};

#[cfg(feature = "h743")]
use stm32h7::stm32h743 as device;
#[cfg(feature = "h753")]
use stm32h7::stm32h753 as device;

task_slot!(SYS, sys);

/// The panel: Doom's screen.
const WIDTH: usize = 320;
const HEIGHT: usize = 200;
const FRAME: usize = WIDTH * HEIGHT;

/// What the controller scans out.
#[unsafe(link_section = ".frame")]
static mut FRAME_SHOWN: MaybeUninit<[u8; FRAME]> = MaybeUninit::uninit();

struct ServerImpl {
    ltdc: &'static device::ltdc::RegisterBlock,
}

impl ServerImpl {
    /// The controller driving the panel: a sync pulse and back porch of a
    /// pixel each way, the active area, then a front porch of one -- each
    /// timing register holding the running total, less one -- and layer 1
    /// over all of it.
    fn turn_on(sys: &Sys) -> Self {
        sys.enable_clock(Peripheral::Ltdc);
        sys.leave_reset(Peripheral::Ltdc);
        let ltdc = unsafe { &*device::LTDC::ptr() };
        let (w, h) = (WIDTH as u32, HEIGHT as u32);
        ltdc.sscr.write(|r| unsafe { r.bits(0) });
        ltdc.bpcr.write(|r| unsafe { r.bits(1 << 16 | 1) });
        ltdc.awcr
            .write(|r| unsafe { r.bits((1 + w) << 16 | (1 + h)) });
        ltdc.twcr
            .write(|r| unsafe { r.bits((2 + w) << 16 | (2 + h)) });
        let layer = &ltdc.layer1;
        layer.whpcr.write(|r| unsafe { r.bits((1 + w) << 16 | 2) });
        layer.wvpcr.write(|r| unsafe { r.bits((1 + h) << 16 | 2) });
        // PF 5, L8.
        layer.pfcr.write(|r| unsafe { r.bits(5) });
        layer.cacr.write(|r| unsafe { r.bits(0xFF) });
        layer
            .cfbar
            .write(|r| unsafe { r.bits((&raw const FRAME_SHOWN) as u32) });
        // The pitch in bytes, and the line's length plus seven, as RM0433
        // has it.
        layer.cfblr.write(|r| unsafe { r.bits(w << 16 | (w + 7)) });
        layer.cfblnr.write(|r| unsafe { r.bits(h) });
        // LEN and CLUTEN.
        layer.cr.write(|r| unsafe { r.bits(1 << 4 | 1) });
        // IMR: the shadow registers taken now.
        ltdc.srcr.write(|r| unsafe { r.bits(1) });
        ltdc.gcr.modify(|r, wr| unsafe { wr.bits(r.bits() | 1) });
        ServerImpl { ltdc }
    }
}

impl idl::InOrderDisplayImpl for ServerImpl {
    fn show(
        &mut self,
        _: &RecvMessage,
        frame: LenLimit<Leased<R, [u8]>, 65536>,
    ) -> Result<(), RequestError<DisplayError>> {
        if frame.len() != FRAME {
            return Err(DisplayError::WrongSize.into());
        }
        let shown =
            unsafe { &mut *(&raw mut FRAME_SHOWN).cast::<[u8; FRAME]>() };
        frame
            .read_range(0..FRAME, shown)
            .map_err(|()| RequestError::Fail(ClientError::WentAway))?;
        // VBR: a reload at the next vertical blank, which is when a panel
        // takes a frame as a whole.
        self.ltdc.srcr.write(|r| unsafe { r.bits(1 << 1) });
        Ok(())
    }

    fn set_palette(
        &mut self,
        _: &RecvMessage,
        colours: LenLimit<Leased<R, [u8]>, 768>,
    ) -> Result<(), RequestError<DisplayError>> {
        if colours.len() != 768 {
            return Err(DisplayError::WrongSize.into());
        }
        let mut rgb = [0u8; 768];
        colours
            .read_range(0..768, &mut rgb)
            .map_err(|()| RequestError::Fail(ClientError::WentAway))?;
        for (index, c) in rgb.chunks_exact(3).enumerate() {
            let word = (index as u32) << 24
                | u32::from(c[0]) << 16
                | u32::from(c[1]) << 8
                | u32::from(c[2]);
            self.ltdc.layer1.clutwr.write(|r| unsafe { r.bits(word) });
        }
        Ok(())
    }
}

impl NotificationHandler for ServerImpl {
    fn current_notification_mask(&self) -> u32 {
        0
    }

    fn handle_notification(&mut self, _bits: userlib::NotificationBits) {
        unreachable!()
    }
}

#[unsafe(export_name = "main")]
fn main() -> ! {
    let sys = Sys::from(SYS.get_task_id());
    let mut server = ServerImpl::turn_on(&sys);
    let mut incoming = [0u8; idl::INCOMING_SIZE];
    loop {
        idol_runtime::dispatch(&mut incoming, &mut server);
    }
}

mod idl {
    use super::DisplayError;

    include!(concat!(env!("OUT_DIR"), "/server_stub.rs"));
}
