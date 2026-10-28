//
// Copyright(C) 2026 Alex Kesling
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// DESCRIPTION:
//	doomgeneric's platform, for a Hubris task: the board's half of
//	the game. What it needs of the board -- time, the display, the
//	keyboard, the WAD and memory -- it asks of the task around it
//	(src/main.rs), through the hubris_ functions below.
//

#include <stdint.h>
#include <string.h>
#include <strings.h>

#include "doomgeneric.h"
#include "doomkeys.h"
#include "i_video.h"
#include "w_file.h"

// The task's side, in Rust.

// Milliseconds since the task started, as the kernel's timer has them.
extern uint32_t hubris_now_ms(void);
extern void hubris_sleep_ms(uint32_t ms);
// The next byte from the keyboard -- a scancode, or a byte of a mouse
// packet, as below -- or -1 when there is none waiting.
extern int hubris_scancode(void);
// A whole frame drawn, of DOOMGENERIC_RESX by DOOMGENERIC_RESY palette
// indices: shown from now on, until the next.
extern void hubris_show(const uint8_t *frame);
// The display's palette, 256 colours, each three bytes: red, green, blue.
extern void hubris_palette(const uint8_t *colours);
// The WAD, where the board has it in memory.
extern const uint8_t *hubris_wad(uint32_t *length);
// The memory for the zone, Doom's heap, in pieces: the nth, or NULL past
// the last. Each is at a higher address than the one before.
extern uint8_t *hubris_zone(int n, int *size);

// Built DOOMGENERIC_DIRECT: the frame shown is Doom's own screen, which
// the display copies when it is done (src/main.rs).

void DG_Init(void)
{
}

void DG_DrawFrame(void)
{
    if (palette_changed)
    {
        uint8_t colours[256 * 3];
        int i;

        for (i = 0; i < 256; ++i)
        {
            colours[3 * i] = colors[i].r;
            colours[3 * i + 1] = colors[i].g;
            colours[3 * i + 2] = colors[i].b;
        }
        hubris_palette(colours);
        palette_changed = false;
    }

    hubris_show(DG_ScreenBuffer);
}

void DG_SleepMs(uint32_t ms)
{
    hubris_sleep_ms(ms);
}

uint32_t DG_GetTicksMs(void)
{
    return hubris_now_ms();
}

void DG_SetWindowTitle(const char *title)
{
}

unsigned char *DG_ZoneBase(int *size)
{
    return hubris_zone(0, size);
}

unsigned char *DG_ZoneMore(int n, int *size)
{
    return hubris_zone(n, size);
}

//
// The keyboard speaks scan code set 1, as an AT keyboard did to the PCs
// Doom was written for: a key's make code when it goes down, the same
// with the top bit set when it comes up, and 0xe0 before either for the
// keys the AT added -- the arrows, the right-hand Ctrl and Alt. Every byte
// is a whole event or that prefix, so a byte lost loses only that key.
//

static const unsigned char scancodes[0x59] =
{
    [0x01] = KEY_ESCAPE,
    [0x02] = '1', [0x03] = '2', [0x04] = '3', [0x05] = '4', [0x06] = '5',
    [0x07] = '6', [0x08] = '7', [0x09] = '8', [0x0a] = '9', [0x0b] = '0',
    [0x0c] = KEY_MINUS, [0x0d] = KEY_EQUALS, [0x0e] = KEY_BACKSPACE,
    [0x0f] = KEY_TAB,
    [0x10] = 'q', [0x11] = 'w', [0x12] = 'e', [0x13] = 'r', [0x14] = 't',
    [0x15] = 'y', [0x16] = 'u', [0x17] = 'i', [0x18] = 'o', [0x19] = 'p',
    [0x1a] = '[', [0x1b] = ']', [0x1c] = KEY_ENTER, [0x1d] = KEY_FIRE,
    [0x1e] = 'a', [0x1f] = 's', [0x20] = 'd', [0x21] = 'f', [0x22] = 'g',
    [0x23] = 'h', [0x24] = 'j', [0x25] = 'k', [0x26] = 'l', [0x27] = ';',
    [0x28] = '\'', [0x29] = '`', [0x2a] = KEY_RSHIFT, [0x2b] = '\\',
    [0x2c] = 'z', [0x2d] = 'x', [0x2e] = 'c', [0x2f] = 'v', [0x30] = 'b',
    [0x31] = 'n', [0x32] = 'm',
    // Vanilla Doom's strafe keys.
    [0x33] = KEY_STRAFE_L, [0x34] = KEY_STRAFE_R,
    [0x35] = '/', [0x36] = KEY_RSHIFT, [0x38] = KEY_LALT, [0x39] = KEY_USE,
    [0x3b] = KEY_F1, [0x3c] = KEY_F2, [0x3d] = KEY_F3, [0x3e] = KEY_F4,
    [0x3f] = KEY_F5, [0x40] = KEY_F6, [0x41] = KEY_F7, [0x42] = KEY_F8,
    [0x43] = KEY_F9, [0x44] = KEY_F10, [0x57] = KEY_F11, [0x58] = KEY_F12,
};

// The keys after 0xe0.
static unsigned char Extended(unsigned char code)
{
    switch (code)
    {
        case 0x1c: return KEY_ENTER;
        case 0x1d: return KEY_FIRE;
        case 0x38: return KEY_RALT;
        case 0x47: return KEY_HOME;
        case 0x48: return KEY_UPARROW;
        case 0x49: return KEY_PGUP;
        case 0x4b: return KEY_LEFTARROW;
        case 0x4d: return KEY_RIGHTARROW;
        case 0x4f: return KEY_END;
        case 0x50: return KEY_DOWNARROW;
        case 0x51: return KEY_PGDN;
        case 0x52: return KEY_INS;
        case 0x53: return KEY_DEL;
        default: return 0;
    }
}

//
// The mouse shares the line. Its packets are three bytes: 0xf0 with the
// buttons held in the low three bits (left, right, middle: fire, strafe,
// forward, as Doom has them), then how far it moved across and up since
// the last, each a signed byte. Scan code set 1 never sends 0xf0 to 0xf7,
// so a packet is told from a key by its first byte, and the two after it
// are never read as keys.
//

#define MOUSE 0xf0

// What the line has said and the game has not yet asked for: keys, and
// mouse packets, each in its order.
static struct { unsigned char pressed, key; } keys[16];
static int keys_in, keys_out;
static struct { int buttons, dx, dy; } moves[8];
static int moves_in, moves_out;

static void Poll(void)
{
    static int extended;
    // A mouse packet's bytes so far: how many, and what they were.
    static int packet;
    static unsigned char bytes[3];
    int byte;

    while ((byte = hubris_scancode()) >= 0)
    {
        unsigned char code = byte & 0x7f;
        unsigned char doomkey;

        if (packet == 0 && (byte & 0xf8) == MOUSE)
        {
            bytes[packet++] = byte;
            continue;
        }
        if (packet > 0)
        {
            bytes[packet++] = byte;
            if (packet == 3)
            {
                packet = 0;
                if ((moves_in + 1) % 8 != moves_out)
                {
                    moves[moves_in].buttons = bytes[0] & 7;
                    moves[moves_in].dx = (signed char) bytes[1];
                    moves[moves_in].dy = (signed char) bytes[2];
                    moves_in = (moves_in + 1) % 8;
                }
            }
            continue;
        }

        if (byte == 0xe0)
        {
            extended = 1;
            continue;
        }

        if (extended)
        {
            doomkey = Extended(code);
        }
        else
        {
            doomkey = code < sizeof(scancodes) ? scancodes[code] : 0;
        }
        extended = 0;

        if (doomkey != 0 && (keys_in + 1) % 16 != keys_out)
        {
            keys[keys_in].pressed = (byte & 0x80) == 0;
            keys[keys_in].key = doomkey;
            keys_in = (keys_in + 1) % 16;
        }
    }
}

int DG_GetKey(int *pressed, unsigned char *key)
{
    Poll();
    if (keys_out == keys_in)
    {
        return 0;
    }
    *pressed = keys[keys_out].pressed;
    *key = keys[keys_out].key;
    keys_out = (keys_out + 1) % 16;
    return 1;
}

// A page's pointer moves in CSS pixels, and a full turn in Doom is 8192 of
// its mouse's counts: across is made eight counts a pixel, a turn every
// 1024 pixels, and up two, a walk's pace for an ordinary push.
//
// Doom takes a mouse event's movement as the tic's, not adding it to what
// came before (G_Responder), so the packets the tic brought are one event:
// all of them with the same buttons held as the first, their movement
// summed; and when the buttons change, the movement so far carried on to
// the event that says so, posted after this one in the same tic.
int DG_GetMouse(int *buttons, int *dx, int *dy)
{
    int x, y;

    Poll();
    if (moves_out == moves_in)
    {
        return 0;
    }
    *buttons = moves[moves_out].buttons;
    x = moves[moves_out].dx;
    y = moves[moves_out].dy;
    moves_out = (moves_out + 1) % 8;
    while (moves_out != moves_in && moves[moves_out].buttons == *buttons)
    {
        x += moves[moves_out].dx;
        y += moves[moves_out].dy;
        moves_out = (moves_out + 1) % 8;
    }
    if (moves_out != moves_in)
    {
        moves[moves_out].dx += x;
        moves[moves_out].dy += y;
        x = y = 0;
    }
    *dx = 8 * x;
    *dy = 2 * y;
    return 1;
}

//
// The WAD is in the board's memory, mapped, so it is never read: a lump
// is a pointer into it (see W_CacheLumpNum), and takes no zone memory.
// That is what lets 4 MiB of WAD play in a few hundred KiB of RAM.
//

static wad_file_t *OpenMapped(char *path);
static void CloseMapped(wad_file_t *wad);
static size_t ReadMapped(wad_file_t *wad, unsigned int offset,
                         void *buffer, size_t buffer_len);

static wad_file_class_t mapped_wad_file =
{
    OpenMapped,
    CloseMapped,
    ReadMapped,
};

static wad_file_t the_wad;

// The board has the one WAD, and it is whatever WAD is asked for; anything
// else -- a demo's .lmp, which -timedemo tries for first -- is not there.
static wad_file_t *OpenMapped(char *path)
{
    size_t n = strlen(path);
    uint32_t length;

    if (n < 4 || strcasecmp(path + n - 4, ".wad") != 0)
    {
        return NULL;
    }

    the_wad.file_class = &mapped_wad_file;
    the_wad.mapped = (byte *) hubris_wad(&length);
    the_wad.length = length;

    return the_wad.mapped != NULL ? &the_wad : NULL;
}

static void CloseMapped(wad_file_t *wad)
{
}

static size_t ReadMapped(wad_file_t *wad, unsigned int offset,
                         void *buffer, size_t buffer_len)
{
    if (offset >= wad->length)
    {
        return 0;
    }
    if (buffer_len > wad->length - offset)
    {
        buffer_len = wad->length - offset;
    }
    memcpy(buffer, wad->mapped + offset, buffer_len);
    return buffer_len;
}

// What w_file.c would be, with the one class there is.

wad_file_t *W_OpenFile(char *path)
{
    return mapped_wad_file.OpenFile(path);
}

void W_CloseFile(wad_file_t *wad)
{
    wad->file_class->CloseFile(wad);
}

size_t W_Read(wad_file_t *wad, unsigned int offset,
              void *buffer, size_t buffer_len)
{
    return wad->file_class->Read(wad, offset, buffer, buffer_len);
}
