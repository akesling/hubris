// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Builds the game: doomgeneric's C, the port's platform for it and the C
//! library it is built against, compiled by clang for the task's target
//! and linked into the task as objects.
//!
//! Objects rather than an archive, because the archiver a host has to hand
//! (macOS's) does not index ELF members, and the linker wants an index;
//! and since every object is linked, the task's `--gc-sections` is what
//! leaves out what the game never calls. The compiler is `clang`, or
//! `DOOM_CC`.

use std::path::{Path, PathBuf};
use std::process::Command;

fn main() {
    let here = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap());
    let out = PathBuf::from(std::env::var("OUT_DIR").unwrap());
    let cc = std::env::var("DOOM_CC").unwrap_or_else(|_| "clang".into());
    println!("cargo:rerun-if-env-changed=DOOM_CC");
    println!("cargo:rerun-if-env-changed=HUBRIS_TASK_CONFIG");
    for dir in ["doomgeneric", "port"] {
        println!("cargo:rerun-if-changed={}", here.join(dir).display());
    }

    let game = here.join("doomgeneric");
    let mut sources: Vec<(PathBuf, &[&str])> = Vec::new();
    for entry in std::fs::read_dir(&game).unwrap() {
        let path = entry.unwrap().path();
        let name = path.file_name().unwrap().to_str().unwrap().to_owned();
        // w_file.c picks among ways of reading a file; the port has the
        // one way there is, and its own W_OpenFile.
        if name.ends_with(".c") && name != "w_file.c" {
            sources.push((path, &[]));
        }
    }
    sources.sort();
    sources.push((here.join("port/doomgeneric_hubris.c"), &[]));
    // The network's module, over the net task, for SDL_net's; and what
    // the port has of the waiting screen and the server query, for
    // net_gui.c's and net_query.c's.
    sources.push((here.join("port/net_hubris.c"), &[]));
    sources.push((here.join("port/net_lobby.c"), &[]));
    // -onelife, and the markers a lobby reads off the console.
    sources.push((here.join("port/onelife.c"), &[]));
    // The C library is what the compiler would otherwise turn its loops
    // into calls to.
    sources.push((here.join("port/libc/libc.c"), &["-fno-builtin"]));

    let flags = [
        "--target=thumbv7em-none-eabihf",
        "-mcpu=cortex-m7",
        "-mfpu=fpv5-d16",
        "-mfloat-abi=hard",
        "-O2",
        // Line tables and call frames, for Humility to unwind a stack
        // through C, in DWARF 4, as the Rust's is. No more: Humility reads
        // DWARF's types as Rust has them, and C's -- anonymous enums, say --
        // it refuses.
        "-gdwarf-4",
        "-gline-tables-only",
        "-ffunction-sections",
        "-fdata-sections",
        "-fno-common",
        "-fno-unwind-tables",
        "-fno-asynchronous-unwind-tables",
        "-fembed-bitcode=off",
        "-nostdinc",
        // doomgeneric's platform knobs: a 320x200 screen of palette
        // indices, shown as it is, and only when a tic has changed it; the
        // zone's memory from the platform; the screen melt in one screen's
        // worth of it; no dialogs. And the C library's heap, which holds
        // the WAD's directory: 35 KiB of it.
        "-DCMAP256",
        "-DDOOMGENERIC_RESX=320",
        "-DDOOMGENERIC_RESY=200",
        "-DDOOMGENERIC_ZONE",
        "-DDOOMGENERIC_NOGUI",
        "-DDOOMGENERIC_DIRECT",
        "-DDOOMGENERIC_SMALL_WIPE",
        "-DDOOMGENERIC_DRAW_ON_TIC",
        "-DDOOMGENERIC_MOUSE",
        // The network's limits, Chocolate Doom's for any of its games,
        // brought down to Doom's: four players, and no more nodes than
        // that, no drones or three-screen monitors among them.
        "-DNET_MAXPLAYERS=4",
        "-DMAXNETNODES=4",
        // How far ahead of the game a board may make its tics (d_loop.c's
        // BuildNewTic): 8, 229 ms, Chocolate Doom's for its new sync,
        // which is now the default (net_client.c's clock sync, backported,
        // and -oldsync to opt out), and for the classic sync too, where
        // vanilla's 5 let a board run only 4 tics a round trip. More lets
        // a slow link keep up, at the cost of that much more input lag
        // when one board -- the server, which does the most -- runs
        // slower than the rest: they make tics up to it, and wait. 12
        // measured no faster than 8 over 100 ms each way. -lookahead N
        // sets it at run time.
        "-DHUBRIS_LOOKAHEAD=8",
        // The tics kept, by the game (d_loop.c) and by the network's
        // server and client, each a window of them. A server's window
        // must hold a client's newest tic the lookahead (8), the tics of a
        // round trip (10 at 150 ms each way) and the tic or two of an
        // acknowledgement past its oldest: 32 is that with room. Chocolate
        // Doom keeps 128, which here would be 70 KiB; 32 costs 12 KiB more
        // than 16 did. A tic past the window is dropped, and sent again
        // when asked for: a stall, not a failure.
        "-DBACKUPTICS=32",
        "-DHUBRIS_HEAP_SIZE=40960",
        // It is 1990s C, warnings and all.
        "-w",
    ];
    let resource = String::from_utf8(
        Command::new(&cc)
            .arg("-print-resource-dir")
            .output()
            .expect("running the C compiler")
            .stdout,
    )
    .unwrap();
    // Debug information names the sources by their place in the tree, as
    // the Rust's does, not by where the tree is.
    let remap = format!("-ffile-prefix-map={}=task/doom", here.display());
    let includes = [
        format!("-isystem{}", here.join("port/libc/include").display()),
        format!("-isystem{}/include", resource.trim()),
        format!("-I{}", game.display()),
        format!("-I{}", here.join("port").display()),
    ];

    // In parallel: there are eighty of them.
    let objects: Vec<PathBuf> = std::thread::scope(|scope| {
        let jobs: Vec<_> = sources
            .iter()
            .map(|(source, extra)| {
                let object = out.join(
                    Path::new(source.file_name().unwrap()).with_extension("o"),
                );
                let (cc, flags, includes, remap) =
                    (&cc, &flags, &includes, &remap);
                scope.spawn(move || {
                    let status = Command::new(cc)
                        .args(flags.iter())
                        .args(includes.iter())
                        .arg(remap)
                        .args(extra.iter())
                        .arg("-c")
                        .arg(source)
                        .arg("-o")
                        .arg(&object)
                        .status()
                        .expect("running the C compiler");
                    assert!(status.success(), "compiling {}", source.display());
                    object
                })
            })
            .collect();
        jobs.into_iter().map(|job| job.join().unwrap()).collect()
    });

    for object in objects {
        println!("cargo:rustc-link-arg={}", object.display());
    }
}
