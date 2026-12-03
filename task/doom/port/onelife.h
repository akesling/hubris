//
// Copyright(C) 2026 Alex Kesling
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// DESCRIPTION:
//	-onelife, and the markers a lobby reads off the serial line
//	(onelife.c).
//

#ifndef ONELIFE_H
#define ONELIFE_H

#include "doomtype.h"

// Whether -onelife was given: no player respawns.
boolean Hubris_OneLife(void);

// "doom: <marker>" on a line of its own.
void Hubris_Marker(const char *marker);

// "doom: player N": this board's console player, 1-based.
void Hubris_Player(int number);

// "doom: frag K V": player K (0 for none) killed player V, 1-based.
void Hubris_Frag(int killer, int victim);

// The marker, and then sleep for ever, the task alive.
void Hubris_Park(const char *marker) __attribute__((noreturn));

// A tic of the console player's death, under -onelife.
void Hubris_OneLifeDeathTic(void);

#endif /* #ifndef ONELIFE_H */
