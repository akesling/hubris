// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Doom, as a Hubris task.
//!
//! The game is doomgeneric's C (`doomgeneric/`, built by `build.rs`), and
//! its platform is in `port/`; this is the board under both, which the
//! platform reaches through the `hubris_` functions below:
//!
//! - The WAD is in a NOR flash on the QUADSPI, which the task puts in
//!   memory-mapped mode, so the game reads its lumps where they are and
//!   never copies one. The shareware WAD is 4 MiB, twice the H7's flash.
//! - The screen is the display server's (`drv-stm32h7-ltdc`): each frame,
//!   Doom's own 320x200 of palette indices, is lent to it to show, and the
//!   palette sent when it changes.
//! - The keyboard is on USART3, which a Nucleo wires to its ST-LINK's
//!   virtual COM port: scan codes in, as port/doomgeneric_hubris.c reads
//!   them. What the game prints goes out the same port.
//! - The zone, Doom's heap, is what RAM is left, in three pieces: a part of
//!   DTCM, what the task's own RAM in AXI SRAM has left after the game's
//!   statics, and all of SRAM1 and 2.

#![no_std]
#![no_main]

use core::ffi::c_char;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU32, Ordering};

use drv_display_api::Display;
use drv_stm32h7_usart::Usart;
use drv_stm32xx_sys_api::{
    Alternate, OutputType, Peripheral, Port, Pull, Speed, Sys,
};
use stm32h7::stm32h753 as device;
use userlib::{hl, sys_get_timer, task_slot};

task_slot!(SYS, sys);
task_slot!(DISPLAY, display);

task_config::optional_task_config! {
    /// More of the game's command line, after `-iwad doom1.wad`: `-warp
    /// 1 7` to start in E1M7, say, or `-timedemo demo1` to time a demo. A
    /// string, so quoted twice in the app's TOML: `'"-warp 1 7"'`.
    args: &'static str,
}

const WIDTH: usize = 320;
const HEIGHT: usize = 200;

/// The NOR's window, and its size: 16 MiB, a W25Q128.
const NOR: usize = 0x9000_0000;
const NOR_SIZE: usize = 16 << 20;

/// The zone's pieces, in address order. The one in the task's own RAM is
/// in `.uninit`, which startup does not zero, as the zone needs no zeroing;
/// it is what the RAM has left, which the build says when it is too much.
const ZONE_IN_DTCM: usize = 0x1_0000;
const ZONE_IN_AXI: usize = 120 * 1024;
const ZONE_IN_SRAM12: usize = 0x4_0000;
#[unsafe(link_section = ".zone_dtcm")]
static mut ZONE_DTCM: MaybeUninit<[u8; ZONE_IN_DTCM]> = MaybeUninit::uninit();
#[unsafe(link_section = ".uninit")]
static mut ZONE_AXI: MaybeUninit<[u8; ZONE_IN_AXI]> = MaybeUninit::uninit();
#[unsafe(link_section = ".zone_sram12")]
static mut ZONE_SRAM12: MaybeUninit<[u8; ZONE_IN_SRAM12]> =
    MaybeUninit::uninit();

/// When the task started, in the kernel's ticks: the game's time is from
/// here.
static STARTED: AtomicU32 = AtomicU32::new(0);

unsafe extern "C" {
    fn doomgeneric_Create(argc: i32, argv: *mut *mut c_char);
    fn doomgeneric_Tick();
}

#[unsafe(export_name = "main")]
fn main() -> ! {
    let sys = Sys::from(SYS.get_task_id());
    STARTED.store(sys_get_timer().now as u32, Ordering::Relaxed);

    // The virtual COM port, PD8 and PD9, at 115200 baud from PCLK1's 100
    // MHz. Polled: the game asks for keys once a tic.
    let usart = Usart::turn_on(
        &sys,
        usart3(),
        Peripheral::Usart3,
        &[(Port::D.pin(8).and_pin(9), Alternate::AF7)],
        100_000_000,
        115_200,
        false,
    );
    usart.disable_rx_interrupt();

    map_nor(&sys);

    // The game's command line: the one WAD there is, and what the task's
    // configuration adds, each made a C string in TEXT.
    static mut ARGV: [*const c_char; 16] = [core::ptr::null(); 16];
    static mut TEXT: [u8; 256] = [0; 256];
    let (argv, text) =
        unsafe { (&mut *(&raw mut ARGV), &mut *(&raw mut TEXT)) };
    let more = TASK_CONFIG.map_or("", |config| config.args);
    let mut argc = 0;
    let mut at = 0;
    for arg in ["doom", "-iwad", "doom1.wad"]
        .into_iter()
        .chain(more.split_whitespace())
    {
        let bytes = arg.as_bytes();
        if argc + 1 >= argv.len() || at + bytes.len() + 1 > text.len() {
            panic!("the command line is too long");
        }
        text[at..at + bytes.len()].copy_from_slice(bytes);
        argv[argc] = text[at..].as_ptr().cast();
        at += bytes.len() + 1;
        argc += 1;
    }
    unsafe {
        doomgeneric_Create(argc as i32, argv.as_mut_ptr().cast());
    }
    loop {
        unsafe { doomgeneric_Tick() };
    }
}

fn usart3() -> &'static device::usart1::RegisterBlock {
    unsafe { &*device::USART3::ptr() }
}

/// Puts the QUADSPI in memory-mapped mode over the NOR: reads of its
/// window become Fast Read Quad Output commands (0x6B) -- instruction and
/// 24-bit address on one line, eight dummy cycles, data on four -- issued
/// by the controller itself.
fn map_nor(sys: &Sys) {
    sys.enable_clock(Peripheral::QuadSpi);
    sys.leave_reset(Peripheral::QuadSpi);
    // CLK on PB2 and NCS on PB6; IO0 to 3 on PD11, PD12, PE2 and PD13.
    for (pins, af) in [
        (Port::B.pin(2), Alternate::AF9),
        (Port::B.pin(6), Alternate::AF10),
        (Port::D.pin(11).and_pin(12).and_pin(13), Alternate::AF9),
        (Port::E.pin(2), Alternate::AF9),
    ] {
        sys.gpio_configure_alternate(
            pins,
            OutputType::PushPull,
            Speed::VeryHigh,
            Pull::None,
            af,
        );
    }
    let qspi = unsafe { &*device::QUADSPI::ptr() };
    // DCR: FSIZE, the flash is 2^(FSIZE + 1) bytes; CSHT, one cycle high
    // between commands.
    let fsize = NOR_SIZE.trailing_zeros() - 1;
    qspi.dcr.write(|w| unsafe { w.bits(fsize << 16 | 1 << 8) });
    // CR: the kernel clock (HCLK3, 200 MHz) halved; enabled.
    qspi.cr.write(|w| unsafe { w.bits(1 << 24 | 1) });
    // CCR: FMODE memory-mapped, DMODE four lines, DCYC 8, ADSIZE 24 bits,
    // ADMODE and IMODE one line, the instruction.
    qspi.ccr.write(|w| unsafe {
        w.bits(
            0b11 << 26
                | 0b11 << 24
                | 8 << 18
                | 0b10 << 12
                | 0b01 << 10
                | 0b01 << 8
                | 0x6B,
        )
    });
}

//
// What the game's platform asks of the board.
//

#[unsafe(no_mangle)]
extern "C" fn hubris_now_ms() -> u32 {
    (sys_get_timer().now as u32).wrapping_sub(STARTED.load(Ordering::Relaxed))
}

#[unsafe(no_mangle)]
extern "C" fn hubris_sleep_ms(ms: u32) {
    hl::sleep_for(u64::from(ms));
}

#[unsafe(no_mangle)]
extern "C" fn hubris_scancode() -> i32 {
    let usart = usart3();
    // A byte lost to an overrun loses its key, nothing more: each byte is
    // a whole event.
    if usart.isr.read().ore().bit() {
        usart.icr.write(|w| w.orecf().set_bit());
    }
    if usart.isr.read().rxne().bit() {
        i32::from(usart.rdr.read().bits() as u8)
    } else {
        -1
    }
}

#[unsafe(no_mangle)]
extern "C" fn hubris_show(frame: *const u8) {
    let frame = unsafe { core::slice::from_raw_parts(frame, WIDTH * HEIGHT) };
    // The display gone is a frame not shown; the next will be.
    let _ = Display::from(DISPLAY.get_task_id()).show(frame);
}

#[unsafe(no_mangle)]
extern "C" fn hubris_palette(colours: *const u8) {
    let colours = unsafe { core::slice::from_raw_parts(colours, 768) };
    // The display gone is a palette lost; Doom sets it often.
    let _ = Display::from(DISPLAY.get_task_id()).set_palette(colours);
}

/// The WAD, and how long it is: its directory is its last part, so it
/// ends where the directory does. NULL if what is on the NOR is not a WAD.
#[unsafe(no_mangle)]
extern "C" fn hubris_wad(length: *mut u32) -> *const u8 {
    let wad = NOR as *const u8;
    let header = unsafe { core::slice::from_raw_parts(wad, 12) };
    let word =
        |at: usize| u32::from_le_bytes(header[at..at + 4].try_into().unwrap());
    let end = u64::from(word(8)) + 16 * u64::from(word(4));
    if !matches!(&header[..4], b"IWAD" | b"PWAD") || end > NOR_SIZE as u64 {
        return core::ptr::null();
    }
    unsafe { *length = end as u32 };
    wad
}

#[unsafe(no_mangle)]
extern "C" fn hubris_zone(n: i32, size: *mut i32) -> *mut u8 {
    let (base, bytes): (*mut u8, usize) = match n {
        0 => ((&raw mut ZONE_DTCM).cast(), ZONE_IN_DTCM),
        1 => ((&raw mut ZONE_AXI).cast(), ZONE_IN_AXI),
        2 => ((&raw mut ZONE_SRAM12).cast(), ZONE_IN_SRAM12),
        _ => return core::ptr::null_mut(),
    };
    unsafe { *size = bytes as i32 };
    base
}

#[unsafe(no_mangle)]
extern "C" fn hubris_console(text: *const u8, length: usize) {
    let usart = usart3();
    for &byte in unsafe { core::slice::from_raw_parts(text, length) } {
        if byte == b'\n' {
            put(usart, b'\r');
        }
        put(usart, byte);
    }
}

fn put(usart: &device::usart1::RegisterBlock, byte: u8) {
    while !usart.isr.read().txe().bit() {}
    usart.tdr.write(|w| w.tdr().bits(u16::from(byte)));
}

/// The game is over: by I_Error, whose message has gone out the console,
/// or by quitting. Either way the task faults, and the supervisor starts
/// the game again.
#[unsafe(no_mangle)]
extern "C" fn hubris_exit(status: i32) -> ! {
    panic!("doom exited with status {status}");
}
