//
// Copyright(C) 2026 Alex Kesling
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// DESCRIPTION:
//	The network module for a Hubris task: UDP over IPv6, through the
//	board's net task, in place of Chocolate Doom's SDL_net module.
//

#ifndef NET_HUBRIS_H
#define NET_HUBRIS_H

#include "net_defs.h"

// The port the app gives the game's socket ([config.net.sockets.doom]),
// and so the port every board's game is at: Chocolate Doom's.
#define NET_HUBRIS_PORT 2342

extern net_module_t net_hubris_module;

#endif /* #ifndef NET_HUBRIS_H */
