/*
 * MODPLAY library - Amiga MOD background music for DOS games.
 *
 * Plays a MOD file on a Sound Blaster (1.x, 2.0, Pro, 16 and compatibles)
 * while the game runs. Nothing happens in the background except a tiny
 * interrupt handler: the game calls mp_update() once per frame, and that call
 * mixes exactly as much music as the card has played since the last call.
 * So it costs about the same time every frame and never a sudden long pause.
 *
 * Requirements:
 *   - Open Watcom C or C++, 16-bit DOS, large memory model (-ml).
 *   - Link with MODPLAY.LIB and 'option eliminate' (leaves out the parts of
 *     the library the game doesn't use, about 9 KB). Use a stack of at least
 *     4 KB (wlink ... option stack=8192 is a good choice).
 *   - The card settings come from the BLASTER environment variable
 *     (e.g. SET BLASTER=A220 I5 D1 H5 T6); without it A220 I7 D1 is assumed.
 *
 * Memory: the library needs less than 1 KB of the game's DGROUP. Its
 * tables and buffers (47 KB) are allocated from DOS by the first mp_load(),
 * before the module itself, and freed again by mp_shutdown().
 *
 * Interrupts: while mp_update() mixes, the mixer runs on a 2 KB stack of its
 * own, so an interrupt handler of the game may find SS != DGROUP (as it can
 * during any DOS call). Watcom __interrupt functions are fine: they load DS
 * themselves. But code they call must not rely on SS == DGROUP; compile it
 * with -zu, or keep the handler self-contained.
 *
 * Typical use:
 *
 *     if (mp_init(0, 0, 0) != 0 || mp_load("MUSIC.MOD") != 0 || mp_play(1) != 0)
 *         printf("No music: %s\n", mp_error());     (the game can go on)
 *     while (running) {
 *         wait_for_vsync();
 *         draw_frame();
 *         mp_update();                              (after drawing)
 *     }
 *     mp_shutdown();
 *
 * All functions may be called even if mp_init() failed; they then do
 * nothing (mp_load/mp_play return an error). Never call them from an
 * interrupt handler.
 *
 * If mp_update() isn't called for longer than the buffer (e.g. while a level
 * loads), the card repeats the last buffer until the next call. Call
 * mp_update() between the loading steps, or mp_stop() the music first.
 *
 * CPU time taken by mp_update(), measured in DOSBox-X for a 4-channel MOD in
 * stereo with 70 calls a second (more calls cost a little more):
 *     8 MHz 286, 8-bit mixer:   8000 Hz 37%, 11025 Hz 45%, 22050 Hz 72%
 *    12 MHz 286, 8-bit mixer:  11025 Hz 22%, 22050 Hz 35%
 *    33 MHz 386, 16-bit mixer: 22050 Hz 17%, 44100 Hz 31%
 * These are averages of busy songs; single calls vary by about 15% of a
 * frame (new notes cost more), the buffer evens that out (mp_init). MP_MONO saves
 * little. A 4.77 MHz 8088 needs about 75% at 8000 Hz, which leaves too
 * little for a game. mp_dropouts() tells whether the game kept up.
 */
#ifndef MODPLAY_H
#define MODPLAY_H

#ifdef __cplusplus
extern "C" {
#endif

/* flags for mp_init() */
#define MP_MONO     0x01    /* mono output (less CPU time)                     */
#define MP_FAST     0x02    /* 8-bit mixer (default on 8086/8088 and 286)      */
#define MP_QUALITY  0x04    /* 16-bit mixer (default on 386 and later)         */

/*
 * Find the Sound Blaster and set the output options.
 *   rate       mixing rate in Hz, 4000..44100. 0 = default for the CPU:
 *              8000 on an 8086/8088, 11025 on a 286, 22050 on a 386 or later.
 *              Older cards may play a slightly different rate; the music
 *              still plays at the right speed and pitch.
 *   flags      MP_MONO, MP_FAST, MP_QUALITY (or 0)
 *   buffer_ms  length of the sound buffer in milliseconds (0 = 200).
 *              The game must call mp_update() at least this often; a
 *              longer buffer tolerates slow frames (e.g. while loading).
 *              Up to 3/4 of it are used to spread the mixing work evenly
 *              over the frames: after a late frame, the music catches up
 *              over the next frames instead of doubling the next one.
 * Returns 0, or -1 on error (see mp_error()). Also registers mp_shutdown()
 * with atexit(), so the sound card is released even after exit().
 */
int mp_init(unsigned rate, unsigned flags, unsigned buffer_ms);

/* Load a MOD file (stops the music that is playing). 0 or -1. */
int mp_load(const char *filename);

/* Start the loaded MOD from the beginning; loop = 1 repeats it forever,
   0 plays it once. 0 or -1. */
int mp_play(int loop);

/* Call once per frame, after drawing. Refills the sound buffer. */
void mp_update(void);

/* Stop the music (mp_play() starts it again from the beginning). */
void mp_stop(void);

/* 1 while music is playing; 0 after mp_stop(), at the end of a song that
   isn't looped, or after an error (then mp_error() says why). */
int mp_playing(void);

/* Number of times the buffer ran empty since mp_play() (an audible gap:
   mp_update() was called too rarely or the CPU is too slow). */
unsigned mp_dropouts(void);

/* Text of the last error, or "" if there was none. */
const char *mp_error(void);

/* Stop the music, restore the sound card and interrupt settings and free
   all memory. Call it before the game ends. */
void mp_shutdown(void);

#ifdef __cplusplus
}
#endif

#endif
