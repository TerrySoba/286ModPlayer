/*
 * GAMEDEMO - example of the MODPLAY library in a game loop (plain C).
 *
 * VGA mode 13h, waits for the vertical retrace every frame, moves a bar
 * across the screen and calls mp_update() after drawing. At the end it shows
 * the frame rate and how much of the time mp_update() took.
 *
 * Raster line: while mp_update() runs, the background colour is red, so a red
 * band from the top of the screen shows how much of each frame the music
 * takes (the whole screen height = one frame). R switches it on and off,
 * ESC quits.
 *
 * Usage: GAMEDEMO [file.mod] [/R:rate] [/M] [/F] [/Q] [/B:ms] [/T:frames] [/O]
 *   /R /M /F /Q  as in MODPLAY.EXE        /B  sound buffer length in ms
 *   /T:n  quit after n frames (for tests)  /O  play the song once and quit
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <conio.h>
#include <dos.h>
#include <i86.h>

#include "modplay.h"

#define BAR_H     16
#define BAR_COLOR 14        /* yellow (not red: that's the raster line) */

static unsigned char __far *vga = (unsigned char __far *)MK_FP(0xA000, 0);
static volatile unsigned long __far *bios_ticks = (volatile unsigned long __far *)MK_FP(0x40, 0x6C);

static void set_mode(unsigned char mode)
{
    union REGS r;
    r.w.ax = mode;
    int86(0x10, &r, &r);
}

static void wait_vsync(void)
{
    while (inp(0x3DA) & 8) ;        /* end of the current retrace */
    while (!(inp(0x3DA) & 8)) ;     /* start of the next one */
}

/* Set palette entry 0 (the background and the border) */
static void set_background(unsigned char r, unsigned char g, unsigned char b)
{
    outp(0x3C8, 0);
    outp(0x3C9, r);
    outp(0x3C9, g);
    outp(0x3C9, b);
}

static void draw_line(int y, unsigned char color)
{
    _fmemset(vga + y * 320, color, 320);
}

int main(int argc, char **argv)
{
    const char *file = "TEST\\CRYSTAL.MOD";
    unsigned rate = 0, flags = 0, buffer_ms = 0;
    unsigned long max_frames = 0, frames = 0, t0, ticks, t1, music_ticks = 0;
    int once = 0, y = 0, dy = 1, i, raster = 1, quit = 0;

    for (i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (a[0] == '/' || a[0] == '-') {
            const char *v = a + 2;
            if (*v == ':' || *v == '=') v++;
            switch (a[1] | 0x20) {
                case 'r': rate = (unsigned)strtoul(v, 0, 10); break;
                case 'b': buffer_ms = (unsigned)strtoul(v, 0, 10); break;
                case 't': max_frames = strtoul(v, 0, 10); break;
                case 'm': flags |= MP_MONO; break;
                case 'f': flags |= MP_FAST; break;
                case 'q': flags |= MP_QUALITY; break;
                case 'o': once = 1; break;
            }
        } else {
            file = a;
        }
    }

    /* The game would go on without music on an error; the demo stops. */
    if (mp_init(rate, flags, buffer_ms) != 0 || mp_load(file) != 0 || mp_play(!once) != 0) {
        printf("Music: %s\n", mp_error());
        mp_shutdown();
        return 1;
    }

    set_mode(0x13);
    t0 = *bios_ticks;
    while (!quit) {
        wait_vsync();

        /* the "game": move a bar up and down by one line per frame */
        if (dy > 0) { draw_line(y, 0); draw_line(y + BAR_H, BAR_COLOR); }
        else        { draw_line(y + BAR_H - 1, 0); draw_line(y - 1, BAR_COLOR); }
        y += dy;
        if (y <= 0 || y >= 200 - BAR_H) dy = -dy;

        /* after drawing, once per frame. The BIOS tick counter measures the
           time it takes: coarse, but correct on average over many frames. */
        t1 = *bios_ticks;
        if (raster) set_background(63, 0, 0);
        mp_update();
        if (raster) set_background(0, 0, 0);
        music_ticks += *bios_ticks - t1;

        while (kbhit()) {
            int c = getch();
            if (c == 0 || c == 0xE0) getch();                   /* extended key */
            else if (c == 27) quit = 1;
            else if (c == 'r' || c == 'R') raster = !raster;
        }

        frames++;
        if (!mp_playing()) break;   /* song over (with /O) or an error */
        if (max_frames && frames >= max_frames) break;
    }
    ticks = *bios_ticks - t0;
    set_mode(0x03);

    printf("%lu frames in %lu.%lu s = %lu frames per second, %u dropouts\n",
           frames, ticks * 10 / 182, ticks * 100 / 182 % 10,
           ticks ? frames * 182 / (ticks * 10) : 0, mp_dropouts());
    printf("mp_update() used %lu%% of the time\n", ticks ? music_ticks * 100 / ticks : 0);
    if (mp_error()[0]) printf("Music error: %s\n", mp_error());
    mp_shutdown();
    return 0;
}
