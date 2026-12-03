//
// Copyright(C) 2026 Alex Kesling
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// DESCRIPTION:
//	-onelife, a deathmatch where a death is the end of a player's game,
//	and the markers a lobby watching a board's serial line goes by:
//
//	  doom: waiting       the net lobby entered (net_lobby.c)
//	  doom: launched      the netgame started (d_loop.c)
//	  doom: player N      this board's player, 1-based, just after
//	  doom: frag K V      player K killed player V, 1-based; K is 0 for a
//	                      death no player caused, V for a suicide
//	                      (p_inter.c), on every board alike
//	  doom: dead          the console player dead, its death seen out
//	  doom: left          a client, dead, out of the netgame
//	  doom: disconnected  a client that lost its server
//
//	After "left" or "disconnected" the game parks: it sleeps for ever,
//	the task alive, so that its supervisor does not start it again.
//

#include <stdio.h>

#include "d_loop.h"
#include "d_player.h"
#include "doomstat.h"
#include "i_timer.h"
#include "m_argv.h"

// The death seen out before the board says so: three seconds of tics.
#define DEATH_CAM_TICS (3 * TICRATE)

boolean Hubris_OneLife(void)
{
    static int onelife = -1;

    if (onelife < 0)
    {
        onelife = M_CheckParm("-onelife") > 0;
    }

    return onelife;
}

void Hubris_Marker(const char *marker)
{
    printf("doom: %s\n", marker);
}

void Hubris_Player(int number)
{
    printf("doom: player %d\n", number);
}

void Hubris_Frag(int killer, int victim)
{
    printf("doom: frag %d %d\n", killer, victim);
}

void Hubris_Park(const char *marker)
{
    Hubris_Marker(marker);

    for (;;)
    {
        I_Sleep(1000);
    }
}

// Called a tic at a time while the console player is dead, under
// -onelife: when the death has been seen for DEATH_CAM_TICS, says so,
// and a client leaves the game as quitting would, so that its server
// drops it ("Player N left the game") at once rather than at a timeout.
// The server's own player stays, dead, the server serving on.
void Hubris_OneLifeDeathTic(void)
{
    static int tics_dead = 0;

    if (tics_dead > DEATH_CAM_TICS)
    {
        return;
    }

    if (++tics_dead <= DEATH_CAM_TICS)
    {
        return;
    }

    Hubris_Marker("dead");

    if (M_CheckParm("-server") > 0 || M_CheckParm("-privateserver") > 0)
    {
        return;
    }

    D_QuitNetGame();
    Hubris_Park("left");
}
