// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Doom, as a Hubris task.
//!
//! The game is doomgeneric's C (`doomgeneric/`, built by `build.rs`), and
//! its platform is in `port/`; this is the board under both, which the
//! platform reaches through the `hubris_` functions below:
//!
//! - The WAD is in a NOR flash on the QUADSPI, which the kernel's startup
//!   puts in memory-mapped mode (the app's `qspi-nor`), so the game reads
//!   its lumps where they are and never copies one. The shareware WAD is
//!   4 MiB, twice the H7's flash.
//! - The screen is the display server's (`drv-stm32h7-ltdc`): each frame,
//!   Doom's own 320x200 of palette indices, is lent to it to show, and the
//!   palette sent when it changes.
//! - The keyboard is on USART3, which a Nucleo wires to its ST-LINK's
//!   virtual COM port: scan codes in, as port/doomgeneric_hubris.c reads
//!   them. What the game prints goes out the same port.
//! - The network is the net task's (`task-net`): one UDP socket, the app's
//!   `doom`, over IPv6 link-local, which the game's network module
//!   (port/net_hubris.c) sends and receives on through `hubris_net_send`
//!   and `hubris_net_recv`, never waiting.
//! - The zone, Doom's heap, is what RAM is left, in three pieces: all of
//!   DTCM, what the task's own RAM in AXI SRAM has left after the game's
//!   statics, and all of SRAM1 and 2 (memory-doom.toml).

#![no_std]
#![no_main]

use core::ffi::c_char;
use core::mem::MaybeUninit;
use core::sync::atomic::{AtomicU32, Ordering};

use drv_display_api::Display;
use drv_stm32h7_usart::Usart;
use drv_stm32xx_sys_api::{Alternate, Peripheral, Port, Sys};
use stm32h7::stm32h753 as device;
use task_net_api::{
    Address, Ipv6Address, LargePayloadBehavior, Net, RecvError, SendError,
    SocketName, UdpMetadata,
};
use userlib::{hl, sys_get_timer, task_slot};

task_slot!(SYS, sys);
task_slot!(DISPLAY, display);
task_slot!(NET, net);

task_config::optional_task_config! {
    /// More of the game's command line, after `-iwad doom1.wad`: `-warp
    /// 1 7` to start in E1M7, say, or `-timedemo demo1` to time a demo,
    /// or a netgame's part, `-server ...` or `-autojoin` (as
    /// app-doom-server.toml and app-doom-client.toml have it). A string,
    /// so quoted twice in the app's TOML: `'"-warp 1 7"'`. The NOR's
    /// arguments block, if there is one, adds more after these.
    args: &'static str,
}

const WIDTH: usize = 320;
const HEIGHT: usize = 200;

/// The NOR's window, and its size: 16 MiB, a W25Q128, mapped at boot.
const NOR: usize = 0x9000_0000;
const NOR_SIZE: usize = 16 << 20;

/// The zone's pieces, in address order. The one in the task's own RAM is
/// in `.uninit`, which startup does not zero, as the zone needs no zeroing;
/// it is what the RAM has left, which the build says when it is too much.
/// It was 187 KiB before the network, whose statics -- the server's
/// clients' send queues and the windows of tics, 13 KiB at BACKUPTICS 16
/// -- and code's literal pools take 12 KiB of it, BACKUPTICS 32 (windows
/// of tics that hold a slow link's round trip) 12 KiB more, and the command
/// line's room for the NOR's arguments 1 KiB. DTCM is the game's
/// whole, the kernel and the other tasks being in ITCM: 64 KiB more than
/// the half it had, and in one piece, for the larger blocks -- a
/// netgame's client ran out of the zone, 511 KiB, where its server did
/// not, its view of the level needing a 32 KiB texture the server's had
/// not drawn.
const ZONE_IN_DTCM: usize = 0x2_0000;
const ZONE_IN_AXI: usize = 162 * 1024;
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
    fn hubris_print_address(address: *const u8);
}

#[unsafe(export_name = "main")]
fn main() -> ! {
    let sys = Sys::from(SYS.get_task_id());
    STARTED.store(sys_get_timer().now as u32, Ordering::Relaxed);

    // The virtual COM port, PD8 and PD9, at 115200 baud from PCLK1's 100
    // MHz. Polled: the game asks for keys and the mouse once a tic.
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
    // With its FIFO, which holds eight bytes where RDR holds one: a tic is
    // 28 ms, and a mouse packet three bytes 87 us apart, so polled once a
    // tic, a lone RDR would lose all but the first byte of every burst.
    // FIFOEN can be set only with the USART off (RM0433, 48.7.1).
    let cr1 = &usart3().cr1;
    cr1.modify(|_, w| w.ue().clear_bit());
    cr1.modify(|_, w| w.fifoen().set_bit());
    cr1.modify(|_, w| w.ue().set_bit());

    // The game's command line: the one WAD there is, what the task's
    // configuration adds when the image is built, and what the NOR's
    // arguments block adds when the board boots (nor_args), each made a C
    // string in TEXT: room for the block's 1023 characters and the rest.
    static mut ARGV: [*const c_char; 48] = [core::ptr::null(); 48];
    static mut TEXT: [u8; 1280] = [0; 1280];
    let (argv, text) =
        unsafe { (&mut *(&raw mut ARGV), &mut *(&raw mut TEXT)) };
    // The board's own address, for a lobby that matches boards to know
    // which to tell its clients to -connect to: the link-local address
    // the net task makes of its MAC, as the other boards see it.
    let address = link_local(Net::from(NET.get_task_id()).get_mac_address().0);
    unsafe { hubris_print_address(address.as_ptr()) };

    let more = TASK_CONFIG.map_or("", |config| config.args);
    let booted = nor_args();
    if !booted.is_empty() {
        let line = b"NOR args: ";
        hubris_console(line.as_ptr(), line.len());
        hubris_console(booted.as_ptr(), booted.len());
        hubris_console(b"\n".as_ptr(), 1);
    }
    let mut argc = 0;
    let mut at = 0;
    for arg in ["doom", "-iwad", "doom1.wad"]
        .into_iter()
        .chain(more.split_whitespace())
        .chain(booted.split_whitespace())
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

/// The link-local address of a MAC, as the net task makes it
/// (`link_local_iface_addr`): fe80::, then the MAC's EUI-64 -- its first
/// three bytes with the universal/local bit flipped, FF FE, and its last
/// three.
fn link_local(mac: [u8; 6]) -> [u8; 16] {
    let mut address = [0; 16];
    address[..2].copy_from_slice(&[0xfe, 0x80]);
    address[8..11].copy_from_slice(&mac[..3]);
    address[8] ^= 0b10;
    address[11..13].copy_from_slice(&[0xff, 0xfe]);
    address[13..].copy_from_slice(&mac[3..]);
    address
}

/// Where on the NOR a lobby leaves the game's arguments for its next
/// boot: 15 MiB in, past any WAD there is room for (the shareware WAD is 4
/// MiB). The magic, and then ASCII text, NUL-terminated, 1024 bytes at
/// most with the NUL; erased, 0xff, when there is none.
const ARGS_BLOCK: usize = NOR + 0x00F0_0000;
const ARGS_MAGIC: &[u8; 8] = b"ZQARGS1\0";
const ARGS_MAX: usize = 1024;

/// The arguments the NOR has for this boot, or nothing when its block is
/// not there or is not text ending within ARGS_MAX.
fn nor_args() -> &'static str {
    let block = unsafe {
        core::slice::from_raw_parts(ARGS_BLOCK as *const u8, 8 + ARGS_MAX)
    };
    if &block[..8] != ARGS_MAGIC {
        return "";
    }
    let text = &block[8..];
    let Some(end) = text.iter().position(|&b| b == 0) else {
        return "";
    };
    match core::str::from_utf8(&text[..end]) {
        Ok(args) if args.is_ascii() => args,
        _ => "",
    }
}

fn usart3() -> &'static device::usart1::RegisterBlock {
    unsafe { &*device::USART3::ptr() }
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
    // A byte lost to an overrun loses its key, or garbles a mouse packet:
    // nothing that lasts past it.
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

//
// The network, for port/net_hubris.c: the app's one UDP socket, `doom`.
//

/// Queues a datagram of `length` bytes to `address` (sixteen bytes, an
/// IPv6 address) and `port`: 0 if it was queued, -1 if the queue was full
/// and -2 if the net task restarted, either way lost, as UDP may lose it.
#[unsafe(no_mangle)]
extern "C" fn hubris_net_send(
    address: *const u8,
    port: u16,
    data: *const u8,
    length: usize,
) -> i32 {
    let address = unsafe { *address.cast::<[u8; 16]>() };
    let data = unsafe { core::slice::from_raw_parts(data, length) };
    let metadata = UdpMetadata {
        addr: Address::Ipv6(Ipv6Address(address)),
        port,
        size: length as u32,
    };
    match Net::from(NET.get_task_id()).send_packet(
        SocketName::doom,
        metadata,
        data,
    ) {
        Ok(()) => 0,
        Err(SendError::QueueFull) => -1,
        Err(SendError::ServerRestarted) => -2,
    }
}

/// The next datagram the socket has, into `buffer`: its length, and its
/// sender's address (sixteen bytes) and port; -1 if none is waiting. Never
/// waits: the game asks again when it next runs its network. A datagram
/// longer than `capacity` is thrown away.
#[unsafe(no_mangle)]
extern "C" fn hubris_net_recv(
    address: *mut u8,
    port: *mut u16,
    buffer: *mut u8,
    capacity: usize,
) -> i32 {
    let buffer = unsafe { core::slice::from_raw_parts_mut(buffer, capacity) };
    let net = Net::from(NET.get_task_id());
    // A restarted net task has lost what it held: ask the new one.
    for _ in 0..2 {
        match net.recv_packet(
            SocketName::doom,
            LargePayloadBehavior::Discard,
            buffer,
        ) {
            Ok(metadata) => {
                let Address::Ipv6(Ipv6Address(from)) = metadata.addr;
                unsafe {
                    *address.cast::<[u8; 16]>() = from;
                    *port = metadata.port;
                }
                return metadata.size as i32;
            }
            Err(RecvError::QueueEmpty) => return -1,
            Err(RecvError::ServerRestarted) => continue,
        }
    }
    -1
}
