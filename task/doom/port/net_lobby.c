//
// Copyright(C) 2005-2014 Simon Howard
// Copyright(C) 2026 Alex Kesling
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// DESCRIPTION:
//	What a board has of Chocolate Doom's net_gui.c, net_query.c and
//	net_dedicated.c, which are not built:
//
//	- The waiting screen, as lines on the console: who has joined, and
//	  the game launched by its controller when -nodes have; "doom:
//	  waiting" as it opens, and "doom: disconnected" if the server goes
//	  (onelife.c).
//	- -autojoin: a query for servers to the link-local all-nodes group,
//	  and the first to answer joined.
//	- No master server: a server is never registered with one, and
//	  -search, -query, -localsearch and -dedicated are errors.
//

#include <stdio.h>
#include <stdlib.h>

#include "doomtype.h"
#include "i_system.h"
#include "i_timer.h"
#include "m_argv.h"
#include "net_client.h"
#include "net_defs.h"
#include "net_gui.h"
#include "net_hubris.h"
#include "net_io.h"
#include "net_packet.h"
#include "net_query.h"
#include "net_server.h"
#include "onelife.h"

//
// The waiting screen (net_gui.c), as text.
//

static void PrintWaitData(void)
{
    net_waitdata_t *data = &net_client_wait_data;
    int i;

    printf("Waiting: %i of %i players", data->num_players, data->max_players);
    if (data->num_drones > 0)
    {
        printf(", %i drones", data->num_drones);
    }
    printf("%s\n", data->is_controller ? " (we are the controller)" : "");

    for (i = 0; i < data->num_players; ++i)
    {
        printf("  %i: %s at %s%s\n", i + 1, data->player_names[i],
               data->player_addrs[i],
               i == data->consoleplayer ? " (us)" : "");
    }
}

void NET_WaitForLaunch(void)
{
    int expected_nodes = 0;
    int shown_players = -1, shown_drones = -1;
    int i;

    //!
    // @arg <n>
    // @category net
    //
    // Autostart the netgame when n nodes (clients) have joined the server.
    //

    i = M_CheckParmWithArgs("-nodes", 1);
    if (i > 0)
    {
        expected_nodes = atoi(myargv[i + 1]);
    }

    Hubris_Marker("waiting");
    printf("NET_WaitForLaunch: waiting for the game to start%s.\n",
           expected_nodes > 0 ? "" : " (no -nodes: the controller "
                                     "will wait for ever)");

    while (net_waiting_for_launch)
    {
        if (net_client_received_wait_data
         && (net_client_wait_data.num_players != shown_players
          || net_client_wait_data.num_drones != shown_drones))
        {
            shown_players = net_client_wait_data.num_players;
            shown_drones = net_client_wait_data.num_drones;
            PrintWaitData();
        }

        // As net_gui.c's CheckAutoLaunch.
        if (net_client_received_wait_data
         && net_client_wait_data.is_controller
         && expected_nodes > 0
         && net_client_wait_data.num_players
          + net_client_wait_data.num_drones >= expected_nodes)
        {
            printf("NET_WaitForLaunch: %i nodes; launching.\n",
                   expected_nodes);
            NET_CL_LaunchGame();
            expected_nodes = 0;
        }

        NET_CL_Run();
        NET_SV_Run();

        // Lost, as a client loses its server in the game (d_loop.c).
        if (!net_client_connected)
        {
            printf("NET_WaitForLaunch: lost connection to server\n");
            Hubris_Park("disconnected");
        }

        I_Sleep(100);
    }
}

//
// Finding a server (net_query.c's), on the one link there is.
//

// How long -autojoin looks, and how often it asks again.
#define LAN_SEARCH_MS 10000
#define LAN_QUERY_EVERY_MS 1000

net_addr_t *NET_FindLANServer(void)
{
    unsigned int start, last_query = 0;
    boolean asked = false;

    net_hubris_module.InitClient();

    start = I_GetTimeMS();

    while (I_GetTimeMS() - start < LAN_SEARCH_MS)
    {
        net_addr_t *addr;
        net_packet_t *packet;

        if (!asked || I_GetTimeMS() - last_query >= LAN_QUERY_EVERY_MS)
        {
            packet = NET_NewPacket(10);
            NET_WriteInt16(packet, NET_PACKET_TYPE_QUERY);
            net_hubris_module.SendPacket(&net_broadcast_addr, packet);
            NET_FreePacket(packet);
            last_query = I_GetTimeMS();
            asked = true;
        }

        while (net_hubris_module.RecvPacket(&addr, &packet))
        {
            unsigned int packet_type;

            if (NET_ReadInt16(packet, &packet_type)
             && packet_type == NET_PACKET_TYPE_QUERY_RESPONSE)
            {
                NET_FreePacket(packet);
                return addr;
            }

            // Another client's query, say.
            NET_FreePacket(packet);
            net_hubris_module.FreeAddress(addr);
        }

        I_Sleep(50);
    }

    return NULL;
}

//
// No master server.
//

net_addr_t *NET_Query_ResolveMaster(net_context_t *context)
{
    return NULL;
}

void NET_Query_AddToMaster(net_addr_t *master_addr)
{
}

void NET_Query_MasterResponse(net_packet_t *packet)
{
}

void NET_LANQuery(void)
{
    I_Error("-localsearch: not on this board; -autojoin finds a server");
}

void NET_MasterQuery(void)
{
    I_Error("-search: there is no master server here");
}

void NET_QueryAddress(char *addr)
{
    I_Error("-query: not on this board");
}

void NET_DedicatedServer(void)
{
    I_Error("-dedicated: not on this board; -server plays as well");
}
