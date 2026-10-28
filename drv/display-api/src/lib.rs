// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.

//! Client API for a display of palette indices.

#![no_std]

use derive_idol_err::IdolError;
use userlib::{FromPrimitive, sys_send};

#[derive(Copy, Clone, Debug, FromPrimitive, IdolError, counters::Count)]
pub enum DisplayError {
    /// A frame that is not the display's size, or a palette that is not
    /// 256 colours.
    WrongSize = 1,
    #[idol(server_death)]
    ServerRestarted,
}

include!(concat!(env!("OUT_DIR"), "/client_stub.rs"));
