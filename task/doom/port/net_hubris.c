//
// Copyright(C) 2026 Alex Kesling
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// DESCRIPTION:
//	The network module for a Hubris task, in place of Chocolate
//	Doom's net_sdl.c: UDP over IPv6, link-local, through the board's
//	net task, which the task reaches through hubris_net_send and
//	hubris_net_recv (src/main.rs).
//
//	There is one socket, the app's, bound to one port (NET_HUBRIS_PORT)
//	on every board, so a server and its clients all send from and to
//	that port; -port is not looked at. An address is an IPv6 address
//	and a port.
//

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "doomtype.h"
#include "i_system.h"
#include "m_misc.h"
#include "net_defs.h"
#include "net_hubris.h"
#include "net_io.h"
#include "net_packet.h"

// The task's side, in Rust.

// Queues a datagram of length bytes to address (sixteen bytes) and port.
// 0 when queued; less than 0 when it was not, the queue being full or
// the net task restarted: a datagram lost, as UDP may lose one.
extern int hubris_net_send(const uint8_t *address, uint16_t port,
                           const uint8_t *data, size_t length);
// The next datagram waiting, if there is one: its length, with its
// sender's address (sixteen bytes) and port; less than 0 if there is
// none. Never waits. One longer than capacity is thrown away.
extern int hubris_net_recv(uint8_t *address, uint16_t *port,
                           uint8_t *buffer, size_t capacity);

// The longest datagram an Ethernet frame holds: 1500 bytes, less IPv6's
// header (40) and UDP's (8). Chocolate Doom's largest is a resend of
// BACKUPTICS tics, well short of it.
#define MAX_DATAGRAM 1452

// The link-local all-nodes group, where a broadcast goes (a query for
// servers, from -autojoin).
static const uint8_t all_nodes[16] =
    { 0xff, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x01 };

typedef struct
{
    net_addr_t net_addr;
    uint8_t ip[16];
    uint16_t port;
    boolean used;
} hubris_addr_t;

// Every address the game holds, as net_sdl.c keeps them: each sender
// is one net_addr_t until it is freed, as the game compares them by
// pointer. MAXNETNODES of them, for a server's clients, and a few more
// for strangers, which the game frees as soon as it has looked at them.
#define ADDR_TABLE_SIZE (MAXNETNODES + 4)

static hubris_addr_t addr_table[ADDR_TABLE_SIZE];

static net_addr_t *FindAddress(const uint8_t *ip, uint16_t port)
{
    hubris_addr_t *empty = NULL;
    int i;

    for (i = 0; i < ADDR_TABLE_SIZE; ++i)
    {
        hubris_addr_t *entry = &addr_table[i];

        if (entry->used)
        {
            if (entry->port == port && !memcmp(entry->ip, ip, 16))
            {
                return &entry->net_addr;
            }
        }
        else if (empty == NULL)
        {
            empty = entry;
        }
    }

    // A full table drops the datagram, as a full queue would have.
    if (empty == NULL)
    {
        return NULL;
    }

    memcpy(empty->ip, ip, 16);
    empty->port = port;
    empty->used = true;
    empty->net_addr.module = &net_hubris_module;
    empty->net_addr.handle = empty;

    return &empty->net_addr;
}

static void NET_Hubris_FreeAddress(net_addr_t *addr)
{
    hubris_addr_t *entry = addr->handle;

    if (entry < addr_table || entry >= addr_table + ADDR_TABLE_SIZE
     || !entry->used)
    {
        I_Error("NET_Hubris_FreeAddress: Attempted to remove an unused address!");
    }

    entry->used = false;
}

// The socket is the app's, bound before the game starts: there is
// nothing to open.

static boolean NET_Hubris_InitClient(void)
{
    return true;
}

static boolean NET_Hubris_InitServer(void)
{
    return true;
}

static void NET_Hubris_SendPacket(net_addr_t *addr, net_packet_t *packet)
{
    const uint8_t *ip;
    uint16_t port;

    if (addr == &net_broadcast_addr)
    {
        ip = all_nodes;
        port = NET_HUBRIS_PORT;
    }
    else
    {
        hubris_addr_t *entry = addr->handle;

        ip = entry->ip;
        port = entry->port;
    }

    // Lost if the queue is full: the game's own resends are for that.
    hubris_net_send(ip, port, packet->data, packet->len);
}

static boolean NET_Hubris_RecvPacket(net_addr_t **addr, net_packet_t **packet)
{
    uint8_t buffer[MAX_DATAGRAM];
    uint8_t ip[16];
    uint16_t port;
    int length;

    for (;;)
    {
        net_addr_t *from;

        length = hubris_net_recv(ip, &port, buffer, sizeof(buffer));

        if (length < 0)
        {
            return false;
        }

        from = FindAddress(ip, port);

        if (length == 0 || from == NULL)
        {
            continue;
        }

        *packet = NET_NewPacket(length);
        memcpy((*packet)->data, buffer, length);
        (*packet)->len = length;
        *addr = from;

        return true;
    }
}

// fe80::1:2:3:4, its longest run of zero groups as "::", in brackets
// and with its port after when that is not the game's.
static void FormatAddress(const uint8_t *ip, uint16_t port, char *buffer,
                          int buffer_len)
{
    char text[56];
    int groups[8];
    int run_start = -1, run_length = 0;
    int i, at = 0;

    for (i = 0; i < 8; ++i)
    {
        groups[i] = ip[2 * i] << 8 | ip[2 * i + 1];
    }

    for (i = 0; i < 8; )
    {
        int j = i;

        while (j < 8 && groups[j] == 0)
        {
            ++j;
        }
        if (j - i > run_length && j - i > 1)
        {
            run_start = i;
            run_length = j - i;
        }
        i = j > i ? j : i + 1;
    }

    if (port != NET_HUBRIS_PORT)
    {
        text[at++] = '[';
    }

    for (i = 0; i < 8; ++i)
    {
        if (i == run_start)
        {
            text[at++] = ':';
            if (i == 0)
            {
                text[at++] = ':';
            }
            i += run_length - 1;
            continue;
        }
        at += M_snprintf(text + at, sizeof(text) - at, "%x", groups[i]);
        if (i < 7)
        {
            text[at++] = ':';
        }
    }
    text[at] = '\0';

    if (port != NET_HUBRIS_PORT)
    {
        M_snprintf(text + at, sizeof(text) - at, "]:%i", port);
    }

    M_StringCopy(buffer, text, buffer_len);
}

static void NET_Hubris_AddrToString(net_addr_t *addr, char *buffer,
                                    int buffer_len)
{
    hubris_addr_t *entry = addr->handle;

    FormatAddress(entry->ip, entry->port, buffer, buffer_len);
}

// The board's own address (sixteen bytes), as the other boards see it and
// as -connect takes it, on its own line for a lobby to read: called by
// the task (src/main.rs) at every boot, before the game starts.
void hubris_print_address(const uint8_t *ip)
{
    char text[56];

    FormatAddress(ip, NET_HUBRIS_PORT, text, sizeof(text));
    printf("doom: address %s\n", text);
}

static int HexDigit(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

// An IPv6 address in text, from text up to end: eight groups of hex, a
// run of zero groups of them perhaps as "::". No embedded IPv4.
static boolean ParseIPv6(const char *text, const char *end, uint8_t *ip)
{
    int groups[8];
    int count = 0, gap = -1;
    const char *p = text;
    int i;

    if (p + 1 < end && p[0] == ':' && p[1] == ':')
    {
        gap = 0;
        p += 2;
    }

    while (p < end)
    {
        int value = 0, digits = 0;

        while (p < end && HexDigit(*p) >= 0)
        {
            value = value << 4 | HexDigit(*p);
            ++p;
            if (++digits > 4)
                return false;
        }
        if (digits == 0 || count == 8)
            return false;
        groups[count++] = value;

        if (p == end)
            break;
        if (*p != ':')
            return false;
        ++p;
        if (p < end && *p == ':')
        {
            if (gap >= 0)
                return false;
            gap = count;
            ++p;
        }
        else if (p == end)
        {
            return false;
        }
    }

    if (gap < 0 ? count != 8 : count > 7)
    {
        return false;
    }

    memset(ip, 0, 16);
    for (i = 0; i < count; ++i)
    {
        // The groups after the gap go at the end.
        int at = gap >= 0 && i >= gap ? i + 8 - count : i;

        ip[2 * at] = groups[i] >> 8;
        ip[2 * at + 1] = groups[i] & 0xff;
    }

    return true;
}

// fe80::1:2:3:4, fe80::1:2:3:4%eth0 (the board has one link: the zone
// is ignored) or [fe80::1:2:3:4]:2342.
static net_addr_t *NET_Hubris_ResolveAddress(char *address)
{
    const char *start = address, *end;
    uint16_t port = NET_HUBRIS_PORT;
    uint8_t ip[16];

    if (address == NULL)
    {
        return NULL;
    }

    if (*start == '[')
    {
        ++start;
        end = strchr(start, ']');
        if (end == NULL)
        {
            return NULL;
        }
        if (end[1] == ':')
        {
            port = atoi(end + 2);
        }
        else if (end[1] != '\0')
        {
            return NULL;
        }
    }
    else
    {
        end = start + strlen(start);
    }

    {
        const char *zone = memchr(start, '%', end - start);

        if (zone != NULL)
        {
            end = zone;
        }
    }

    if (!ParseIPv6(start, end, ip))
    {
        return NULL;
    }

    return FindAddress(ip, port);
}

net_module_t net_hubris_module =
{
    NET_Hubris_InitClient,
    NET_Hubris_InitServer,
    NET_Hubris_SendPacket,
    NET_Hubris_RecvPacket,
    NET_Hubris_AddrToString,
    NET_Hubris_FreeAddress,
    NET_Hubris_ResolveAddress,
};
