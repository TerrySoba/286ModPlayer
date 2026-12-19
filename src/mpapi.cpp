// MODPLAY library: the C interface declared in modplay.h, built on the same
// Sound Blaster streaming (sb.cpp) and MOD replayer (mod.cpp) as MODPLAY.EXE.

#include <stdlib.h>

#include "modplay.h"
#include "sb.h"
#include "mod.h"

// Allocated in mp_init(), not static objects: no static constructors are
// needed, so a game written in C can link the library.
static SoundBlaster *g_card   = 0;
static ModSource    *g_mod    = 0;
static Player       *g_player = 0;
static bool          g_loaded = false;
static bool          g_atexit = false;
static u32           g_rate;
static bool          g_mono, g_fast;
static u16           g_bufMs;
static unsigned      g_drops;
static const char   *g_err = "";

static int fail(const char *e)
{
    g_err = e;
    return -1;
}

// Stop the card and free the player. Keeps the dropout count of the run.
static void endPlayer()
{
    if (!g_player) return;
    g_drops += g_player->dropouts;
    g_player->shutdown();
    delete g_player;
    g_player = 0;
}

extern "C" int mp_init(unsigned rate, unsigned flags, unsigned buffer_ms)
{
    if (g_card) return 0;                       // already done
    g_err = "";

    int cpu = cpuType();
    if (rate == 0) rate = cpu == 0 ? 8000 : cpu == 2 ? 11025 : 22050;
    if (rate < 4000 || rate > 44100) return fail("mixing rate must be 4000..44100");
    g_rate  = rate;
    g_mono  = (flags & MP_MONO) != 0;
    g_fast  = (flags & MP_FAST) ? true : (flags & MP_QUALITY) ? false : cpu < 3;
    g_bufMs = buffer_ms ? (u16)buffer_ms : 200;

    g_card = new SoundBlaster;
    g_mod  = new ModSource;
    if (!g_card || !g_mod) {
        mp_shutdown();
        return fail("not enough memory");
    }
    g_card->parseBlaster();                     // defaults if BLASTER isn't set
    if (!g_card->detect()) {
        mp_shutdown();
        return fail("no Sound Blaster found (check BLASTER)");
    }
    if (!g_atexit) {
        atexit(mp_shutdown);
        g_atexit = true;
    }
    return 0;
}

extern "C" int mp_load(const char *filename)
{
    if (!g_card) return fail("mp_init() has not succeeded");
    endPlayer();
    g_loaded = false;
    const char *e = g_mod->open(filename);
    if (e) return fail(e);
    g_loaded = true;
    g_err = "";
    return 0;
}

extern "C" int mp_play(int loop)
{
    if (!g_card)   return fail("mp_init() has not succeeded");
    if (!g_loaded) return fail("no MOD loaded");
    endPlayer();
    g_drops = 0;
    g_err = "";

    g_mod->setOptions(g_rate, g_mono, loop != 0, g_fast);
    g_player = new Player(*g_card, *g_mod);
    if (!g_player) return fail("not enough memory");
    const char *e = g_player->setup(g_bufMs);
    if (e) {
        endPlayer();
        return fail(e);
    }
    g_player->setLeveling(true);
    g_player->start();
    return 0;
}

extern "C" void mp_update(void)
{
    if (!g_player) return;
    if (!g_player->update(0)) {                 // song over, or an error
        if (g_player->error()) g_err = g_player->error();
        endPlayer();
    }
}

extern "C" void mp_stop(void)
{
    endPlayer();
}

extern "C" int mp_playing(void)
{
    return g_player != 0;
}

extern "C" unsigned mp_dropouts(void)
{
    return g_drops + (g_player ? g_player->dropouts : 0);
}

extern "C" const char *mp_error(void)
{
    return g_err;
}

extern "C" void mp_shutdown(void)
{
    endPlayer();
    delete g_mod;
    g_mod = 0;
    delete g_card;
    g_card = 0;
    g_loaded = false;
}
