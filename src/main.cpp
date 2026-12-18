// MODPLAY - Amiga MOD and WAV player for Sound Blaster cards, 16-bit DOS.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>

#include "sb.h"
#include "wav.h"
#include "mod.h"

static void onBreak(int)
{
    g_quit = 1;
    signal(SIGINT, onBreak);
    signal(SIGBREAK, onBreak);
}

static void usage()
{
    printf("Usage: MODPLAY file [options]\n"
           "  file   Amiga MOD (4-8 channels, 15/31 samples) or PCM WAV\n"
           "  /R:n   MOD mixing rate in Hz (default 22050, on 8086/8088 8000;\n"
           "         lower = less CPU)\n"
           "  /M     MOD: mono output\n"
           "  /L     MOD: loop the song forever\n"
           "  /F     MOD: fast 8-bit mixer (default on 8086/8088/286)\n"
           "  /Q     MOD: quality 16-bit mixer (default on 386 and up)\n"
           "Card settings come from BLASTER, e.g. SET BLASTER=A220 I5 D1 H5\n");
}

// 0 = 8086/8088 (or V20/V30), 2 = 80286, 3 = 80386 or later.
// Uses the FLAGS bits 12-15: always set on an 8086, always clear in real
// mode on a 286, changeable on a 386.
static int cpuType()
{
    int r;
    _asm {
        pushf                   ; keep the original flags
        pushf
        pop  ax
        and  ax, 0FFFh          ; try to clear bits 12-15
        push ax
        popf
        pushf
        pop  ax
        mov  bx, 0
        and  ax, 0F000h
        cmp  ax, 0F000h
        je   done               ; still set: 8086
        or   ax, 0F000h         ; try to set bits 12-15
        push ax
        popf
        pushf
        pop  ax
        mov  bx, 2
        test ax, 0F000h
        jz   done               ; still clear: 286
        mov  bx, 3
    done:
        popf
        mov  r, bx
    }
    return r;
}

static bool isWav(const char *name)
{
    FILE *f = fopen(name, "rb");
    if (!f) return false;
    char h[12];
    bool wav = fread(h, 1, 12, f) == 12 && !memcmp(h, "RIFF", 4) && !memcmp(h + 8, "WAVE", 4);
    fclose(f);
    return wav;
}

int main(int argc, char **argv)
{
    setvbuf(stdout, 0, _IONBF, 0);
    printf("MODPLAY - MOD/WAV player for Sound Blaster\n");

    const char *file = 0;
    u32  rate = 0;              // 0 = default for the CPU
    bool mono = false, loop = false;
    int  mixer = -1;            // -1 = by CPU, 0 = quality, 1 = fast
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (a[0] == '/' || a[0] == '-') {
            char o = a[1];
            if (o >= 'a' && o <= 'z') o -= 32;
            const char *v = a + 2;
            if (*v == ':' || *v == '=') v++;
            if (o == 'R')      rate = strtoul(v, 0, 10);
            else if (o == 'M') mono = true;
            else if (o == 'L') loop = true;
            else if (o == 'F') mixer = 1;
            else if (o == 'Q') mixer = 0;
            else { usage(); return 1; }
        } else {
            file = a;
        }
    }
    if (!file) { usage(); return 1; }
    int cpu = cpuType();
    if (rate == 0) rate = cpu == 0 ? 8000 : 22050;
    if (rate < 4000 || rate > 44100) { printf("Rate must be 4000..44100.\n"); return 1; }

    // Static, not on the stack: ModSource is a few KB and the DOS stack is small.
    static WavSource wav;
    static ModSource mod;
    AudioSource *src;
    const char *err;
    if (isWav(file)) {
        err = wav.open(file);
        if (err) { printf("%s: %s\n", file, err); return 1; }
        wav.printInfo(file);
        src = &wav;
    } else {
        bool fast = mixer < 0 ? cpu < 3 : mixer == 1;
        printf("CPU: %s, mixer: %s\n",
               cpu == 0 ? "8086/8088" : cpu == 2 ? "80286" : "80386 or later",
               fast ? "fast 8-bit (/Q for quality)" : "quality 16-bit (/F for fast)");
        mod.setOptions(rate, mono, loop, fast);
        err = mod.open(file);
        if (err) { printf("%s: %s\n", file, err); return 1; }
        mod.printInfo(file);
        src = &mod;
    }

    SoundBlaster sb;
    if (!sb.parseBlaster())
        printf("BLASTER not set, assuming A220 I7 D1.\n");
    if (!sb.detect()) {
        printf("No Sound Blaster found at port %Xh.\n", sb.base);
        return 1;
    }
    printf("Sound Blaster DSP %u.%02u at %Xh, IRQ %u, DMA %u",
           sb.verMajor, sb.verMinor, sb.base, sb.irq, sb.dma8);
    if (sb.dma16) printf(", HDMA %u", sb.dma16);
    printf("\n");

    signal(SIGINT, onBreak);
    signal(SIGBREAK, onBreak);

    int rc = 0;
    {
        Player player(sb, *src);
        err = player.setup();
        if (!err) {
            const OutFormat &f = player.format();
            printf("Output: %lu Hz, %u bit, %s\n", f.rate, f.bits,
                   f.channels == 2 ? "stereo" : "mono");
            err = player.play();
            if (!err && player.dropouts && src == &mod)
                printf("Try a lower mixing rate, e.g. /R:%lu%s.\n", f.rate * 3 / 4,
                       f.channels == 2 ? ", or /M (mono)" : "");
        }
        player.shutdown();
        if (err) { printf("\nError: %s\n", err); rc = 1; }
    }
    return rc;
}
