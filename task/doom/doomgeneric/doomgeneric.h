#ifndef DOOM_GENERIC
#define DOOM_GENERIC

#include <stdlib.h>
#include <stdint.h>

#ifndef DOOMGENERIC_RESX
#define DOOMGENERIC_RESX 640
#endif  // DOOMGENERIC_RESX

#ifndef DOOMGENERIC_RESY
#define DOOMGENERIC_RESY 400
#endif  // DOOMGENERIC_RESY


// DOOMGENERIC_DIRECT: the platform shows I_VideoBuffer itself, which
// DG_ScreenBuffer points to in DG_DrawFrame; with CMAP256 at 320x200.

#ifdef CMAP256

typedef uint8_t pixel_t;

#else  // CMAP256

typedef uint32_t pixel_t;

#endif  // CMAP256


extern pixel_t* DG_ScreenBuffer;

#ifdef __cplusplus
extern "C" {
#endif

void doomgeneric_Create(int argc, char **argv);
void doomgeneric_Tick();


//Implement below functions for your platform
void DG_Init();
void DG_DrawFrame();
void DG_SleepMs(uint32_t ms);
uint32_t DG_GetTicksMs();
int DG_GetKey(int* pressed, unsigned char* key);
#ifdef DOOMGENERIC_MOUSE
// The next mouse report, if there is one: the buttons held (bit 0 fire,
// 1 strafe, 2 forward) and how far it moved, across and up, in Doom's
// mouse counts.
int DG_GetMouse(int* buttons, int* dx, int* dy);
#endif
void DG_SetWindowTitle(const char * title);

#ifdef DOOMGENERIC_ZONE
// The zone's memory, and its size in bytes, for a platform without a heap
// to take it from: the first of it, and then each more there is, its nth,
// at a higher address than the last, until NULL.
unsigned char *DG_ZoneBase(int *size);
unsigned char *DG_ZoneMore(int n, int *size);
#endif

#ifdef __cplusplus
}
#endif

#endif //DOOM_GENERIC
