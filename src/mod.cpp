// Amiga MOD player: loader, Protracker-style replayer and a software mixer
// written to run on an 8086 or 80286.
//
// Mixer design (all integer, no FPU). Each channel steps through its 8-bit
// sample with a 16.16 fixed point increment; one table lookup gives
// sample*volume. There are two mixers:
//  * Fast (default on 8086/286, mixfast.asm): 8-bit mixing, two channels
//    per pass. The volume tables also divide by the channels per output
//    side, so the sum cannot overflow and no clipping pass is needed.
//  * Quality (default on 386+, inline asm below): channels are summed into
//    16-bit buffers, which are then turned into 8-bit or 16-bit output
//    through a clipping lookup table.
// Samples may be up to 128 KB, so the far pointer is re-normalised for each
// chunk; inside a chunk the 16-bit offset can never overflow.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include <dos.h>
#include <i86.h>

#include "mod.h"

// ---------------------------------------------------------------------------
// Tables and mixer buffers (in a segment of their own, see MixSeg)
// ---------------------------------------------------------------------------

static const u16 MIXMAX = 1024;            // max frames mixed in one chunk

// Work leveling. Costs in units of mixing one output frame, measured on the
// fast mixer at 22 kHz (ticks, chunks and mixing all scale with the channel
// count). A call may spend the average of the recent calls' other work
// (ticks, chunks) on top of its frames: so a call with a new row (notes
// starting) mixes fewer frames, and is not longer than the others.
static const u16 ROW_UNITS   = 85;     // a tick that starts a row
static const u16 TICK_UNITS  = 30;     // another tick
static const u16 CHUNK_UNITS = 65;     // a mixing chunk (mixFast call)

static const u16 AREA = 12288;
static const u16 AREA_OFS = 33280;         // offset of MixSeg::area

// Fast mixer interface, see mixfast.asm. All offsets are in the mixer segment.
// Per-channel state of the fast mixer. Positions are segment:offset with
// offset < 16; only mixFast moves them, the replayer sets them on a new note.
struct FastVoice {
    u16 seg, off, frac;     // sample position
    u16 stepF, stepI;
    u16 row;                // unbiased volume table row
    u16 endSeg, endOff;     // loop end, or sample end
    u16 loopSeg, loopOff;   // loop start
    u16 loopLenLo, loopLenHi;   // 0 = no loop
    u8  active;             // playing
    u8  side;               // 0 = left, 1 = right
    u8  vol;                // 0 = silent (only advanced)
    u8  approx;             // need is only a lower bound
    u16 need;               // frames until the end, 0 = compute again
};
struct FastJob {
    u16 count;              // output frames
    u16 stride;             // 1 = mono, 2 = stereo
    u16 numCh;
    u16 dst;                // offset of the first output byte
    u16 bias;               // voltabB - voltab
    u16 ringStart;          // output ring: wraps from ringEnd to ringStart
    u16 ringEnd;
};
// The mixer segment: everything the mixers touch per sample, allocated from
// DOS when the first MOD is opened, so that it does not fill up the game's
// DGROUP. The fast mixer runs with SS (and its own stack) in this segment,
// the quality mixer with DS. Interrupts during mixing use that stack too.
struct MixSeg {
    s8        voltab[65 * 256];     // [volume][sample byte] (offset 0)
    s8        voltabB[65 * 256];    // fast mixer: same + 80h bias
    u8        area[AREA];           // the quality mixer's buffers, or with
                                    // the fast mixer the DMA ring itself (it
                                    // then mixes straight into it) or else
                                    // its output buffer
    FastVoice voice[MOD_MAX_CH];    // fast mixer: channels
    FastJob   job;                  //   what to mix
    u16       asmVars[32];          //   its own variables
    u8        stack[2048];          //   its stack, up to the end
};
// mixfast.asm and the inline asm below use these offsets as numbers
#define CHECK(name, cond) typedef char name[(cond) ? 1 : -1]
CHECK(checkVoiceSize, sizeof(FastVoice) == 30);     // F_... in mixfast.asm
CHECK(checkJobSize,   sizeof(FastJob) == 14);       // FJ_...
CHECK(checkVoltab,    offsetof(MixSeg, voltab) == 0);
CHECK(checkArea,      offsetof(MixSeg, area) == AREA_OFS);
CHECK(checkVoice,     offsetof(MixSeg, voice) == 45568);    // MS_VOICE
CHECK(checkJob,       offsetof(MixSeg, job) == 45808);      // MS_JOB
CHECK(checkVars,      offsetof(MixSeg, asmVars) == 45822);  // MS_VARS
CHECK(checkEnd,       sizeof(MixSeg) == 47934);             // MS_STKTOP

static MixSeg __far *ms = 0;
#define voltab    (ms->voltab)
#define voltabB   (ms->voltabB)
#define area      (ms->area)
#define mixBuf    ((s16 *)area)                 // [2 * MIXMAX], left then right
#define clip8     (area + 4096)                 // [2048] mix sum + 1024 -> 8-bit
#define clip16    ((s16 *)(area + 6144))        // [2048] mix sum + 1024 -> 16-bit
#define fastBuf   (area)                        // [2 * MIXMAX] fast mixer output
#define fastVoice (ms->voice)
#define fastJob   (ms->job)

extern "C" {
u16 mixSeg = 0;             // segment of *ms, for mixfast.asm
void __cdecl mixFast();     // mix a chunk of all channels
}

// Sample segment + 32-bit offset -> normalised segment:offset.
static void farPos(u16 base, u32 pos, u16 &seg, u16 &off)
{
    seg = base + ((u16)(pos >> 16) << 12) + ((u16)pos >> 4);
    off = (u16)pos & 15;
}

// parameters for the asm loops
static u16 m_count4, m_rem, m_seg, m_off, m_frac, m_stepF, m_stepI, m_vol, m_dst;
static u16 c_count, c_dstSeg, c_dstOff;

// ProTracker's period table: 36 notes (C-1..B-3) for each finetune, indexed
// by the finetune nibble (0..7 = +0..+7, 8..15 = -8..-1). Copied from the
// ProTracker replay routine; it can't be derived by halving the lowest
// octave, because the original values were rounded differently.
static const u16 __far periodTab[16][36] = {
    { // finetune +0
      856, 808, 762, 720, 678, 640, 604, 570, 538, 508, 480, 453,
      428, 404, 381, 360, 339, 320, 302, 285, 269, 254, 240, 226,
      214, 202, 190, 180, 170, 160, 151, 143, 135, 127, 120, 113
    },
    { // finetune +1
      850, 802, 757, 715, 674, 637, 601, 567, 535, 505, 477, 450,
      425, 401, 379, 357, 337, 318, 300, 284, 268, 253, 239, 225,
      213, 201, 189, 179, 169, 159, 150, 142, 134, 126, 119, 113
    },
    { // finetune +2
      844, 796, 752, 709, 670, 632, 597, 563, 532, 502, 474, 447,
      422, 398, 376, 355, 335, 316, 298, 282, 266, 251, 237, 224,
      211, 199, 188, 177, 167, 158, 149, 141, 133, 125, 118, 112
    },
    { // finetune +3
      838, 791, 746, 704, 665, 628, 592, 559, 528, 498, 470, 444,
      419, 395, 373, 352, 332, 314, 296, 280, 264, 249, 235, 222,
      209, 198, 187, 176, 166, 157, 148, 140, 132, 125, 118, 111
    },
    { // finetune +4
      832, 785, 741, 699, 660, 623, 588, 555, 524, 495, 467, 441,
      416, 392, 370, 350, 330, 312, 294, 278, 262, 247, 233, 220,
      208, 196, 185, 175, 165, 156, 147, 139, 131, 124, 117, 110
    },
    { // finetune +5
      826, 779, 736, 694, 655, 619, 584, 551, 520, 491, 463, 437,
      413, 390, 368, 347, 328, 309, 292, 276, 260, 245, 232, 219,
      206, 195, 184, 174, 164, 155, 146, 138, 130, 123, 116, 109
    },
    { // finetune +6
      820, 774, 730, 689, 651, 614, 580, 547, 516, 487, 460, 434,
      410, 387, 365, 345, 325, 307, 290, 274, 258, 244, 230, 217,
      205, 193, 183, 172, 163, 154, 145, 137, 129, 122, 115, 109
    },
    { // finetune +7
      814, 768, 725, 684, 646, 610, 575, 543, 513, 484, 457, 431,
      407, 384, 363, 342, 323, 305, 288, 272, 256, 242, 228, 216,
      204, 192, 181, 171, 161, 152, 144, 136, 128, 121, 114, 108
    },
    { // finetune -8
      907, 856, 808, 762, 720, 678, 640, 604, 570, 538, 508, 480,
      453, 428, 404, 381, 360, 339, 320, 302, 285, 269, 254, 240,
      226, 214, 202, 190, 180, 170, 160, 151, 143, 135, 127, 120
    },
    { // finetune -7
      900, 850, 802, 757, 715, 675, 636, 601, 567, 535, 505, 477,
      450, 425, 401, 379, 357, 337, 318, 300, 284, 268, 253, 238,
      225, 212, 200, 189, 179, 169, 159, 150, 142, 134, 126, 119
    },
    { // finetune -6
      894, 844, 796, 752, 709, 670, 632, 597, 563, 532, 502, 474,
      447, 422, 398, 376, 355, 335, 316, 298, 282, 266, 251, 237,
      223, 211, 199, 188, 177, 167, 158, 149, 141, 133, 125, 118
    },
    { // finetune -5
      887, 838, 791, 746, 704, 665, 628, 592, 559, 528, 498, 470,
      444, 419, 395, 373, 352, 332, 314, 296, 280, 264, 249, 235,
      222, 209, 198, 187, 176, 166, 157, 148, 140, 132, 125, 118
    },
    { // finetune -4
      881, 832, 785, 741, 699, 660, 623, 588, 555, 524, 494, 467,
      441, 416, 392, 370, 350, 330, 312, 294, 278, 262, 247, 233,
      220, 208, 196, 185, 175, 165, 156, 147, 139, 131, 123, 117
    },
    { // finetune -3
      875, 826, 779, 736, 694, 655, 619, 584, 551, 520, 491, 463,
      437, 413, 390, 368, 347, 328, 309, 292, 276, 260, 245, 232,
      219, 206, 195, 184, 174, 164, 155, 146, 138, 130, 123, 116
    },
    { // finetune -2
      868, 820, 774, 730, 689, 651, 614, 580, 547, 516, 487, 460,
      434, 410, 387, 365, 345, 325, 307, 290, 274, 258, 244, 230,
      217, 205, 193, 183, 172, 163, 154, 145, 137, 129, 122, 115
    },
    { // finetune -1
      862, 814, 768, 725, 684, 646, 610, 575, 543, 513, 484, 457,
      431, 407, 384, 363, 342, 323, 305, 288, 272, 256, 242, 228,
      216, 203, 192, 181, 171, 161, 152, 144, 136, 128, 121, 114
    }
};
#define basePeriods (periodTab[0])          // finetune 0

static const u8 sineTab[32] = {
      0,  24,  49,  74,  97, 120, 141, 161, 180, 197, 212, 224, 235, 244, 250, 253,
    255, 253, 250, 244, 235, 224, 212, 197, 180, 161, 141, 120,  97,  74,  49,  24
};

static const u32 AMIGA_CLOCK = 3546895UL;  // PAL Paula clock

// 32 / 16 bit unsigned division with two DIV instructions (the compiler's
// generic 32-bit division is much slower on an 8086).
static u32 udiv32(u32 a, u16 b)
{
    u16 hi = (u16)(a >> 16), lo = (u16)a, qh, ql;
    _asm {
        mov  bx, b
        mov  ax, hi
        xor  dx, dx
        div  bx
        mov  qh, ax
        mov  ax, lo
        div  bx                 ; DX holds the remainder of the high word
        mov  ql, ax
    }
    return ((u32)qh << 16) | ql;
}

// ---------------------------------------------------------------------------
// Inner mixing loop
// ---------------------------------------------------------------------------

// Adds m_count4*4 + m_rem samples from m_seg:m_off, scaled by volume m_vol,
// to the words at mixSeg:m_dst. Updates m_off and m_frac.
// DS is the mixer segment (voltab at offset 0) while the loop runs; the
// statics are in DGROUP, which in the large model is always SS (outside of
// interrupt handlers), so they are reached with ss:.
static void mixInner()
{
    _asm {
        push ds
        push bp
        mov  es, word ptr ss:m_seg
        mov  si, word ptr ss:m_off
        mov  di, word ptr ss:m_dst
        mov  dx, word ptr ss:m_frac
        mov  cx, word ptr ss:m_stepF
        mov  bh, byte ptr ss:m_vol
        mov  ax, word ptr ss:mixSeg
        mov  ds, ax
        mov  bp, word ptr ss:m_stepI
        cmp  word ptr ss:m_count4, 0
        je   do_rem
    lp4:
        mov  bl, es:[si]
        mov  al, [bx]                   ; voltab
        cbw
        add  [di], ax
        add  dx, cx
        adc  si, bp
        mov  bl, es:[si]
        mov  al, [bx]                   ; voltab
        cbw
        add  [di+2], ax
        add  dx, cx
        adc  si, bp
        mov  bl, es:[si]
        mov  al, [bx]                   ; voltab
        cbw
        add  [di+4], ax
        add  dx, cx
        adc  si, bp
        mov  bl, es:[si]
        mov  al, [bx]                   ; voltab
        cbw
        add  [di+6], ax
        add  dx, cx
        adc  si, bp
        add  di, 8
        dec  word ptr ss:m_count4
        jnz  lp4
    do_rem:
        cmp  word ptr ss:m_rem, 0
        je   done
    lp1:
        mov  bl, es:[si]
        mov  al, [bx]                   ; voltab
        cbw
        add  [di], ax
        add  di, 2
        add  dx, cx
        adc  si, bp
        dec  word ptr ss:m_rem
        jnz  lp1
    done:
        pop  bp
        mov  word ptr ss:m_off, si
        mov  word ptr ss:m_frac, dx
        pop  ds
    }
}

// Output conversion: c_count frames from mixBuf through the clip table to
// c_dstSeg:c_dstOff. A mix sum is at most +-1024 (8 channels on one side).
// DS is the mixer segment: mixBuf at 33280, clip8 at 33280 + 4096, clip16 at
// 33280 + 6144 (area + the offsets of the macros above).
static void convert8(bool stereo)
{
    if (stereo) _asm {
        push ds
        mov  es, word ptr ss:c_dstSeg
        mov  di, word ptr ss:c_dstOff
        mov  cx, word ptr ss:c_count
        mov  ax, word ptr ss:mixSeg
        mov  ds, ax
        mov  si, 33280                     ; mixBuf
    st8:
        mov  bx, [si]
        mov  al, [bx+33280+4096+1024]        ; clip8
        mov  bx, [si+2048]                 ; right half: MIXMAX * 2 bytes on
        mov  ah, [bx+33280+4096+1024]
        stosw
        add  si, 2
        loop st8
        pop  ds
    } else _asm {
        push ds
        mov  es, word ptr ss:c_dstSeg
        mov  di, word ptr ss:c_dstOff
        mov  cx, word ptr ss:c_count
        mov  ax, word ptr ss:mixSeg
        mov  ds, ax
        mov  si, 33280                     ; mixBuf
    mo8:
        lodsw
        mov  bx, ax
        mov  al, [bx+33280+4096+1024]        ; clip8
        stosb
        loop mo8
        pop  ds
    }
}

static void convert16(bool stereo)
{
    if (stereo) _asm {
        push ds
        mov  es, word ptr ss:c_dstSeg
        mov  di, word ptr ss:c_dstOff
        mov  cx, word ptr ss:c_count
        mov  ax, word ptr ss:mixSeg
        mov  ds, ax
        mov  si, 33280                     ; mixBuf
    st16:
        mov  bx, [si]
        shl  bx, 1
        mov  ax, word ptr [bx+33280+6144+2048]   ; clip16
        stosw
        mov  bx, [si+2048]
        shl  bx, 1
        mov  ax, word ptr [bx+33280+6144+2048]
        stosw
        add  si, 2
        loop st16
        pop  ds
    } else _asm {
        push ds
        mov  es, word ptr ss:c_dstSeg
        mov  di, word ptr ss:c_dstOff
        mov  cx, word ptr ss:c_count
        mov  ax, word ptr ss:mixSeg
        mov  ds, ax
        mov  si, 33280                     ; mixBuf
    mo16:
        lodsw
        mov  bx, ax
        shl  bx, 1
        mov  ax, word ptr [bx+33280+6144+2048]   ; clip16
        stosw
        loop mo16
        pop  ds
    }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static u16 be16(const u8 *p) { return (u16)((p[0] << 8) | p[1]); }

// Index of the note in the finetune-0 table closest to 'period', or -1.
static int noteFromPeriod(u16 period)
{
    // binary search for the first (highest) note with basePeriods[i] <= period
    int lo = 0, hi = 36;
    while (lo < hi) {
        int mid = (lo + hi) >> 1;
        if (basePeriods[mid] <= period) hi = mid;
        else lo = mid + 1;
    }
    if (lo == 36) return period >= 108 ? 35 : -1;
    if (lo > 0 && basePeriods[lo - 1] - period < period - basePeriods[lo]) return lo - 1;
    return lo;
}

// Read 'bytes' bytes into consecutive memory starting at segment 'seg'.
static u32 readFar(FILE *f, unsigned seg, u32 bytes)
{
    u32 done = 0;
    while (done < bytes) {
        u16 chunk = (bytes - done > 32768UL) ? 32768U : (u16)(bytes - done);
        void __far *p = MK_FP(seg + (u16)(done >> 4), (u16)(done & 15));
        u16 got = (u16)fread(p, 1, chunk, f);
        done += got;
        if (got < chunk) break;
    }
    return done;
}

static void zeroFar(unsigned seg, u32 from, u32 to)
{
    while (from < to) {
        u16 n = (to - from > 32768UL) ? 32768U : (u16)(to - from);
        _fmemset(MK_FP(seg + (u16)(from >> 4), (u16)(from & 15)), 0, n);
        from += n;
    }
}

// Copy 'len' bytes inside the block at 'seg' from offset 'from' to 'to'
// (to > from, the ranges do not overlap).
static void copyFar(unsigned seg, u32 from, u32 to, u32 len)
{
    while (len) {
        u16 n = len > 32768UL ? 32768U : (u16)len;
        _fmemcpy(MK_FP(seg + (u16)(to >> 4), (u16)(to & 15)),
                 MK_FP(seg + (u16)(from >> 4), (u16)(from & 15)), n);
        from += n; to += n; len -= n;
    }
}

// Sample loops shorter than this are unrolled (repeated in memory) when
// loading. Each time a loop wraps the mixer needs a new call with its setup,
// and chiptunes use loops of only 8-32 bytes.
static const u32 MIN_LOOP = 1024;

// ---------------------------------------------------------------------------
// Loading
// ---------------------------------------------------------------------------

ModSource::ModSource()
    : optRate(22050), optMono(false), optLoop(false), optFast(false), numCh(4), numSamples(31),
      numPatterns(0), songLen(0), restartPos(0), ust(false), patSeg(0),
      ringBuf(0), ringSize(0), ringDirect(false),
      lvOn(false), lvStop(false), lvMin(0), lvLeft(0), lvOver(0), avgOver(0)
{
    memset(samples, 0, sizeof(samples));
    memset(chan, 0, sizeof(chan));
    memset(orders, 0, sizeof(orders));
    title[0] = 0;
    out.rate = 22050; out.bits = 8; out.channels = 2;
}

ModSource::~ModSource()
{
    close();
    if (mixSeg) _dos_freemem(mixSeg);
    mixSeg = 0;
    ms = 0;
}

void ModSource::close()
{
    for (int i = 0; i < 31; i++)
        if (samples[i].seg) _dos_freemem(samples[i].seg);
    if (patSeg) _dos_freemem(patSeg);
    memset(samples, 0, sizeof(samples));
    patSeg = 0;
    title[0] = 0;
}

void ModSource::setOptions(u32 rate, bool mono, bool loop, bool fast)
{
    optRate = rate; optMono = mono; optLoop = loop; optFast = fast;
}

// True if the mixer segment's area at 'seg' would cross a 64K DMA page.
static bool areaCrosses(unsigned seg)
{
    u32 a = ((u32)seg << 4) + AREA_OFS;
    return (a & 0xFFFFUL) + AREA > 0x10000UL;
}

const char *ModSource::open(const char *name)
{
    close();
    if (!mixSeg) {          // first: below the module's memory
        // The area should not cross a 64K page, so that the fast mixer can
        // use it as the DMA buffer. If it does, the next block (which DOS
        // places right after this one) cannot, and the first is released.
        const u16 paras = (sizeof(MixSeg) + 15) >> 4;
        unsigned seg, seg2;
        if (_dos_allocmem(paras, &seg) != 0)
            return "not enough conventional memory for the mixer";
        if (areaCrosses(seg) && _dos_allocmem(paras, &seg2) == 0) {
            if (areaCrosses(seg2)) _dos_freemem(seg2);
            else { _dos_freemem(seg); seg = seg2; }
        }
        mixSeg = (u16)seg;
        ms = (MixSeg __far *)MK_FP(seg, 0);
    }
    FILE *f = fopen(name, "rb");
    if (!f) return "cannot open file";

    static u8 __far hdr[1084];             // not in DGROUP
    u16 hdrLen = (u16)fread(hdr, 1, sizeof(hdr), f);
    if (hdrLen < 600) { fclose(f); return "file too short for a MOD"; }

    // ---- format detection from the signature at offset 1080 --------------
    const u8 *sig = hdr + 1080;
    numSamples = 31;
    numCh = 0;
    if (hdrLen == 1084) {
        if (!memcmp(sig, "M.K.", 4) || !memcmp(sig, "M!K!", 4) || !memcmp(sig, "FLT4", 4) ||
            !memcmp(sig, "M&K!", 4) || !memcmp(sig, "N.T.", 4))
            numCh = 4;
        else if (!memcmp(sig, "OCTA", 4) || !memcmp(sig, "CD81", 4))
            numCh = 8;
        else if (!memcmp(sig, "FLT8", 4)) {
            fclose(f); return "FLT8 modules are not supported";
        } else if (sig[0] >= '1' && sig[0] <= '9' && !memcmp(sig + 1, "CHN", 3))
            numCh = sig[0] - '0';
        else if (sig[0] >= '1' && sig[0] <= '9' && sig[1] >= '0' && sig[1] <= '9' &&
                 sig[2] == 'C' && sig[3] == 'H')
            numCh = (sig[0] - '0') * 10 + (sig[1] - '0');
    }
    if (numCh == 0) {
        // No signature: old 15-sample Soundtracker module.
        numSamples = 15;
        numCh = 4;
        u8 len = hdr[470];
        if (len == 0 || len > 128) { fclose(f); return "not a MOD file"; }
        for (int i = 0; i < 15; i++)
            if (hdr[20 + i * 30 + 25] > 64) { fclose(f); return "not a MOD file"; }
    }
    if (numCh > MOD_MAX_CH) { fclose(f); return "too many channels (max 8)"; }

    memcpy(title, hdr, 20);
    title[20] = 0;

    // ---- sample headers ----------------------------------------------------
    for (int i = 0; i < numSamples; i++) {
        const u8 *h = hdr + 20 + i * 30;
        ModSample &s = samples[i];
        memcpy(s.name, h, 22);
        s.name[22] = 0;
        s.length = (u32)be16(h + 22) * 2;
        u8 ft = h[24] & 0x0F;
        s.finetune = (s8)(ft < 8 ? ft : ft - 16);
        s.volume = h[25] > 64 ? 64 : h[25];
        u32 ls = be16(h + 26);
        u32 ll = (u32)be16(h + 28) * 2;
        if (numSamples == 15) {
            // Soundtracker: loop start is given in bytes
        } else {
            // Protracker: in words. Some old converted files use bytes.
            if (ls * 2 + ll > s.length && ls + ll <= s.length) { /* bytes */ }
            else ls *= 2;
        }
        s.loopStart = ls;
        s.loopEnd   = 0;
        if (ll > 2 && ls < s.length) {
            if (ls + ll > s.length) ll = s.length - ls;
            s.loopEnd = ls + ll;
        }
        s.start = 0;
    }

    // ---- song arrangement ------------------------------------------------
    u16 ordOff = 20 + numSamples * 30;
    songLen    = hdr[ordOff];
    restartPos = hdr[ordOff + 1];
    memcpy(orders, hdr + ordOff + 2, 128);
    if (songLen == 0 || songLen > 128) { fclose(f); return "bad song length"; }
    if (restartPos >= songLen) restartPos = 0;

    // The number of stored patterns is the highest one in the whole order
    // list (as Protracker does). If the file is too short for that, count
    // only the orders that are actually played.
    u8 maxAll = 0, maxPlayed = 0;
    for (int i = 0; i < 128; i++) {
        if (orders[i] > 127) orders[i] = 0;
        if (orders[i] > maxAll) maxAll = orders[i];
        if (i < songLen && orders[i] > maxPlayed) maxPlayed = orders[i];
    }
    u32 smpBytes = 0;
    for (int i = 0; i < numSamples; i++) smpBytes += samples[i].length;
    u16 patOff = ordOff + 130 + (numSamples == 31 ? 4 : 0);
    u32 patSize = 64UL * numCh * 4;
    fseek(f, 0, SEEK_END);
    u32 fileSize = (u32)ftell(f);
    numPatterns = maxAll + 1;
    if (patOff + numPatterns * patSize + smpBytes > fileSize &&
        patOff + (maxPlayed + 1) * patSize + smpBytes <= fileSize)
        numPatterns = maxPlayed + 1;

    // ---- pattern data ------------------------------------------------------
    u32 patBytes = (u32)numPatterns * patSize;
    fseek(f, patOff, SEEK_SET);
    if (_dos_allocmem((u16)(patBytes >> 4), &patSeg) != 0) {
        patSeg = 0; fclose(f); return "not enough memory for patterns";
    }
    if (readFar(f, patSeg, patBytes) != patBytes) {
        fclose(f); return "file is truncated (pattern data)";
    }

    // Ultimate Soundtracker uses effect 1 = arpeggio, 2 = pitch bend.
    // Treat a 15-sample module as UST unless it uses later effects.
    ust = false;
    if (numSamples == 15) {
        ust = true;
        for (u32 off = 0; off < patBytes && ust; off += 4) {
            u8 __far *c = (u8 __far *)MK_FP(patSeg + (u16)(off >> 4), (u16)(off & 15));
            if ((c[2] & 0x0F) > 2) ust = false;
        }
    }

    // ---- sample data ---------------------------------------------------------
    for (int i = 0; i < numSamples; i++) {
        ModSample &s = samples[i];
        if (s.length == 0) continue;
        u32 loopLen = s.loopEnd ? s.loopEnd - s.loopStart : 0;
        u32 reps = 1;
        while (loopLen && loopLen * reps < MIN_LOOP) reps *= 2;
        u32 size = s.length;
        if (s.loopStart + loopLen * reps > size) size = s.loopStart + loopLen * reps;
        u16 paras = (u16)((size + 15) >> 4);
        if (_dos_allocmem(paras, &s.seg) != 0) {
            s.seg = 0; fclose(f); return "not enough memory for samples";
        }
        u32 got = readFar(f, s.seg, s.length);
        if (got < s.length) zeroFar(s.seg, got, s.length);   // truncated file
        // Unroll a short loop by doubling it. Data after the loop is never
        // played, so it may be overwritten.
        for (u32 n = loopLen; n < loopLen * reps; n *= 2)
            copyFar(s.seg, s.loopStart, s.loopStart + n, n);
        if (reps > 1) s.loopEnd = s.loopStart + loopLen * reps;
        // UST plays only the looped part of a looping sample
        if (ust && s.loopEnd) s.start = s.loopStart;
    }
    fclose(f);
    return 0;
}

void ModSource::printInfo(const char *name) const
{
    printf("%s: MOD \"%s\", %u channels, %u samples, %u positions%s\n",
           name, title, numCh, numSamples, songLen,
           ust ? " (Ultimate Soundtracker)" : "");
}

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------

OutFormat ModSource::wanted() const
{
    OutFormat w;
    w.rate = optRate;
    w.bits = optFast ? 8 : 16;      // 16 only if the card can do it
    w.channels = optMono ? 1 : 2;
    return w;
}

u32 ModSource::pickRate(u32 maxRate)
{
    return optRate < maxRate ? optRate : maxRate;
}

// fmt.rate is the rate the card really plays at, so pitch and tempo are exact
// even when an older card can only approximate the requested rate.
const char *ModSource::begin(const OutFormat &fmt)
{
    out = fmt;

    stepConst = ((AMIGA_CLOCK << 8) / out.rate) << 8;

    // Channels per output side: hard Amiga panning L R R L.
    int perSide = out.channels == 2 ? (numCh + 1) / 2 : numCh;

    // volume table: sample * vol / 64; for the fast mixer also divided by
    // the channels per side, so that their sum always fits into a byte
    s16 div = optFast ? 64 * perSide : 64;
    for (int v = 0; v <= 64; v++)
        for (int s = 0; s < 256; s++)
            voltab[v * 256 + s] = (s8)((s16)(s8)s * v / div);
    for (u16 i = 0; i < 65 * 256; i++)
        voltabB[i] = (s8)(voltab[i] ^ 0x80);

    // clip tables for the quality mixer (the fast mixer uses their space)
    if (!optFast) for (int i = 0; i < 2048; i++) {
        s32 sum = i - 1024L;
        s32 v8  = sum * 2 / perSide;            // one full channel = full scale
        if (v8 < -128) v8 = -128;
        if (v8 > 127)  v8 = 127;
        clip8[i] = (u8)(v8 + 128);
        s32 v16 = sum * 512 / perSide;
        if (v16 < -32768L) v16 = -32768L;
        if (v16 > 32767L)  v16 = 32767L;
        clip16[i] = (s16)v16;
    }

    // song state
    memset(chan, 0, sizeof(chan));
    memset(fastVoice, 0, sizeof(fastVoice));
    for (int c = 0; c < numCh; c++) {
        int k = c & 3;
        chan[c].right = (k == 1 || k == 2) ? 1 : 0;
        fastVoice[c].side = chan[c].right;
    }
    fastJob.stride = out.channels == 2 ? 2 : 1;
    fastJob.numCh  = numCh;
    fastJob.dst    = FP_OFF(fastBuf);
    fastJob.bias   = FP_OFF(voltabB) - FP_OFF(voltab);
    fastJob.ringStart = FP_OFF(fastBuf);
    fastJob.ringEnd   = 0xFFFF;
    speed = 6; bpm = 125;
    order = 0; row = 0; rowTick = 0; patDelay = 0;
    breakRow = jumpOrder = loopJumpRow = -1;
    ended = false;
    memset(visited, 0, sizeof(visited));
    visited[0] = 1;
    tickLeft = 0; tickRem = 0; tickBpm = 0;
    avgOver = (CHUNK_UNITS + TICK_UNITS) << 4;     // until calls are seen
    return 0;
}

// ---------------------------------------------------------------------------
// Replayer
// ---------------------------------------------------------------------------

void ModSource::trigger(ModChannel &ch, u32 offset)
{
    if (!ch.instr) return;
    const ModSample &s = samples[ch.instr - 1];
    ch.trig    = 1;
    ch.trigSmp = &s;
    ch.trigPos = s.start + offset;
    u32 end = s.loopEnd ? s.loopEnd : s.length;
    if (!s.seg) ch.trigSmp = 0;
    else if (ch.trigPos >= end) {
        if (s.loopEnd) ch.trigPos = s.loopStart;
        else ch.trigSmp = 0;
    }
    if (!(ch.vibWave & 4))  ch.vibPos = 0;
    if (!(ch.tremWave & 4)) ch.tremPos = 0;
}

void ModSource::playRow()
{
    u32 off = ((u32)orders[order] * 64 + row) * numCh * 4;
    const u8 __far *cell = (const u8 __far *)MK_FP(patSeg + (u16)(off >> 4), (u16)(off & 15));

    for (int c = 0; c < numCh; c++, cell += 4) {
        ModChannel &ch = chan[c];
        u16 period = ((cell[0] & 0x0F) << 8) | cell[1];
        u8  ins    = (cell[0] & 0xF0) | (cell[2] >> 4);
        u8  eff    = cell[2] & 0x0F;
        u8  prm    = cell[3];

        if (ust) {
            if (eff == 1)      eff = 0;                       // arpeggio
            else if (eff == 2) {                              // pitch bend
                if (prm & 0x0F) { eff = 1; prm &= 0x0F; }
                else            { eff = 2; prm >>= 4; }
            } else { eff = 0; prm = 0; }
        }
        ch.effect = eff;
        ch.param  = prm;

        if (ins && ins <= numSamples) {
            ch.instr    = ins;
            ch.volume   = samples[ins - 1].volume;
            ch.finetune = samples[ins - 1].finetune;
        }

        if (period) {
            if (eff == 0xE && (prm >> 4) == 0x5) {
                u8 ft = prm & 0x0F;
                ch.finetune = (s8)(ft < 8 ? ft : ft - 16);
            }
            int n = noteFromPeriod(period);
            u16 p = n >= 0 ? periodTab[ch.finetune & 15][n] : period;

            if (eff == 3 || eff == 5) {
                ch.target = p;
            } else if (eff == 0xE && (prm >> 4) == 0xD && (prm & 0x0F)) {
                ch.delayPeriod = p;                           // note delay
            } else {
                u32 offset = 0;
                if (eff == 9) {
                    if (prm) ch.offsetMem = prm;
                    offset = (u32)ch.offsetMem << 8;
                }
                ch.period = p;
                trigger(ch, offset);
            }
        }

        // effects that act on tick 0
        switch (eff) {
        case 0x3:
            if (prm) ch.portaSpeed = prm;
            break;
        case 0x4:
            if (prm & 0x0F) ch.vibDepth = prm & 0x0F;
            if (prm >> 4)   ch.vibSpeed = prm >> 4;
            break;
        case 0x7:
            if (prm & 0x0F) ch.tremDepth = prm & 0x0F;
            if (prm >> 4)   ch.tremSpeed = prm >> 4;
            break;
        case 0xB:
            jumpOrder = prm;
            break;
        case 0xC:
            ch.volume = prm > 64 ? 64 : prm;
            break;
        case 0xD:
            breakRow = (prm >> 4) * 10 + (prm & 0x0F);
            if (breakRow > 63) breakRow = 0;
            break;
        case 0xE: {
            u8 x = prm & 0x0F;
            switch (prm >> 4) {
            case 0x1:                                         // fine slide up
                ch.period = ch.period > 113 + x ? ch.period - x : 113;
                break;
            case 0x2:                                         // fine slide down
                ch.period = ch.period + x < 856 ? ch.period + x : 856;
                break;
            case 0x4: ch.vibWave  = x; break;
            case 0x7: ch.tremWave = x; break;
            case 0x6:                                         // pattern loop
                if (x == 0) ch.loopRow = row;
                else if (ch.loopCount == 0) { ch.loopCount = x; loopJumpRow = ch.loopRow; }
                else if (--ch.loopCount)    { loopJumpRow = ch.loopRow; }
                break;
            case 0xA:                                         // fine volume up
                ch.volume = ch.volume + x > 64 ? 64 : ch.volume + x;
                break;
            case 0xB:                                         // fine volume down
                ch.volume = ch.volume > x ? ch.volume - x : 0;
                break;
            case 0xC:
                if (x == 0) ch.volume = 0;
                break;
            case 0xE:                                         // pattern delay
                if (patDelay == 0) patDelay = x;
                break;
            }
            break;
        }
        case 0xF:
            if (prm == 0) break;
            if (prm < 32) speed = prm;
            else          bpm   = prm;
            break;
        }
    }
}

static void volSlide(ModChannel &ch)
{
    u8 up = ch.param >> 4, down = ch.param & 0x0F;
    if (up) ch.volume = ch.volume + up > 64 ? 64 : ch.volume + up;
    else    ch.volume = ch.volume > down ? ch.volume - down : 0;
}

static void tonePorta(ModChannel &ch)
{
    if (!ch.target) return;
    if (ch.period < ch.target) {
        ch.period += ch.portaSpeed;
        if (ch.period > ch.target) ch.period = ch.target;
    } else if (ch.period > ch.target) {
        ch.period = ch.period > ch.target + ch.portaSpeed ? ch.period - ch.portaSpeed : ch.target;
    }
    if (ch.period == ch.target) ch.target = 0;   // reached: Protracker forgets it
}

// Vibrato/tremolo offset: table value * depth >> shift, negative in the
// second half of the cycle (scaled before the sign, as Protracker does).
// Waveforms: 0 sine, 1 ramp down, 2 and 3 square (Protracker has no random).
// 'rampPos' picks the ramp half: Protracker's tremolo wrongly uses the
// vibrato position there, which players emulate.
static int waveDelta(u8 wave, u8 pos, u8 depth, u8 shift, u8 rampPos)
{
    int v;
    switch (wave & 3) {
    case 0:  v = sineTab[pos & 31]; break;
    case 1:  v = (pos & 31) * 8; if (!(rampPos & 32)) v = 255 - v; break;
    default: v = 255; break;
    }
    v = (v * depth) >> shift;
    return (pos & 32) ? -v : v;
}

void ModSource::tickEffects(ModChannel &ch, u8 tick)
{
    u8 x = ch.param >> 4, y = ch.param & 0x0F;
    switch (ch.effect) {
    case 0x1:
        ch.period = ch.period > 113 + ch.param ? ch.period - ch.param : 113;
        break;
    case 0x2:
        ch.period = ch.period + ch.param < 856 ? ch.period + ch.param : 856;
        break;
    case 0x3: tonePorta(ch); break;
    case 0x5: tonePorta(ch); volSlide(ch); break;
    case 0x6: volSlide(ch); break;
    case 0xA: volSlide(ch); break;
    case 0xE:
        if (x == 0x9 && y && tick % y == 0) trigger(ch, 0);         // retrigger
        else if (x == 0xC && tick == y) ch.volume = 0;              // note cut
        else if (x == 0xD && tick == y && ch.delayPeriod) {         // note delay
            ch.period = ch.delayPeriod;
            ch.delayPeriod = 0;
            trigger(ch, 0);
        }
        break;
    }
}

void ModSource::updateOutput(ModChannel &ch, u8 tick)
{
    u16 p = ch.period;
    int v = ch.volume;

    if (ch.effect == 0 && ch.param && tick) {                       // arpeggio
        u8 k = tick % 3;
        if (k) {
            const u16 *tab = periodTab[ch.finetune & 15];
            int n = 0;
            while (n < 35 && tab[n] > p) n++;
            n += (k == 1) ? (ch.param >> 4) : (ch.param & 0x0F);
            if (n > 35) n = 35;
            p = tab[n];
        }
    }
    if ((ch.effect == 4 || ch.effect == 6) && tick) {               // vibrato
        p = (u16)(p + waveDelta(ch.vibWave, ch.vibPos, ch.vibDepth, 7, ch.vibPos));
        ch.vibPos = (ch.vibPos + ch.vibSpeed) & 63;
    }
    if (ch.effect == 7 && tick) {                                   // tremolo
        v += waveDelta(ch.tremWave, ch.tremPos, ch.tremDepth, 6, ch.vibPos);
        if (v < 0)  v = 0;
        if (v > 64) v = 64;
        ch.tremPos = (ch.tremPos + ch.tremSpeed) & 63;
    }

    ch.newVol = (u8)v;
    if (p < 56) p = 56;
    if (p != ch.stepPeriod) {               // 32-bit division is slow on 8086
        ch.newStep = udiv32(stepConst, p);
        ch.stepPeriod = p;
    }
}

void ModSource::setOrder(int n)
{
    if (n >= songLen) {
        if (!optLoop) { ended = true; return; }
        n = restartPos;
    }
    if (!optLoop && visited[n]) { ended = true; return; }   // song loops back
    visited[n] = 1;
    order = (u8)n;
}

void ModSource::advanceRow()
{
    patDelay = 0;
    if (loopJumpRow >= 0) {
        row = (u8)loopJumpRow;
    } else if (jumpOrder >= 0 || breakRow >= 0) {
        int n = jumpOrder >= 0 ? jumpOrder : order + 1;
        row = (u8)(breakRow >= 0 ? breakRow : 0);
        setOrder(n);
    } else if (++row >= 64) {
        row = 0;
        setOrder(order + 1);
    }
    loopJumpRow = jumpOrder = breakRow = -1;
}

void ModSource::doTick()
{
    // Effects with work on every tick: 1-7, A, E (and 0 = arpeggio if the
    // parameter is not 0). Other channels only change at the start of a row.
    static const u16 tickFx = 0x44FE;

    u8 tick = (u8)(rowTick % speed);
    if (rowTick == 0) {
        playRow();
        for (int c = 0; c < numCh; c++) updateOutput(chan[c], 0);
    } else {
        for (int c = 0; c < numCh; c++) {
            ModChannel &ch = chan[c];
            if (!((tickFx >> ch.effect) & 1) && !(ch.effect == 0 && ch.param)) continue;
            if (tick) tickEffects(ch, tick);
            updateOutput(ch, tick);
        }
    }

    // Length of this tick: rate * 2.5 / bpm output frames. The division is
    // only redone when the tempo changes.
    u16 den = (u16)bpm * 2;
    if (bpm != tickBpm) {
        u32 num  = out.rate * 5;
        tickBase = (u16)(num / den);
        tickFrac = (u16)(num % den);
        tickBpm  = bpm;
        if (tickRem >= den) tickRem = 0;
    }
    tickLeft = tickBase;
    tickRem += tickFrac;
    if (tickRem >= den) { tickRem -= den; tickLeft++; }

    if (++rowTick >= (u16)speed * (patDelay + 1)) {
        rowTick = 0;
        advanceRow();
    }
}

// ---------------------------------------------------------------------------
// Mixer
// ---------------------------------------------------------------------------

// Quality mixer: add n frames of one channel to dst in mixBuf (stride 2,
// one word per frame). A channel with volume 0 only advances.
// This runs once per channel and tick, so it avoids 32-bit library calls
// where it can (they are slow on an 8086).
void ModSource::mixChannel(ModChannel &ch, u8 __far *dst, u16 stride, u16 n)
{
    while (n && ch.smp) {
        const ModSample &s = *ch.smp;
        u32 end = s.loopEnd ? s.loopEnd : s.length;
        u16 stepI = (u16)(ch.step >> 16);
        u16 stepF = (u16)ch.step;
        u16 k = n;

        // Frames until the end of the sample / loop is reached. n <= MIXMAX
        // and stepI < 64, so the bound fits into 16 bits.
        u32 remain = end - ch.pos;
        if ((u16)(remain >> 16) == 0 && (u16)remain <= (stepI + 1) * n) {
            u32 need = ((remain << 16) - ch.frac + ch.step - 1) / ch.step;
            if (need < k) k = (u16)need;
        }

        u16 off = (u16)ch.pos & 15;
        u16 seg = s.seg + (u16)(ch.pos >> 4);
        if (!ch.mixVol) {
            u32 total = (u32)ch.frac + ch.step * k;     // silent: just advance
            ch.pos  += total >> 16;
            ch.frac  = (u16)total;
        } else {
            m_seg    = seg;
            m_off    = off;
            m_frac   = ch.frac;
            m_stepF  = stepF;
            m_stepI  = stepI;
            m_vol    = ch.mixVol;               // asm loads it into BH
            m_dst    = FP_OFF(dst);
            m_count4 = k >> 2;
            m_rem    = k & 3;
            if (m_count4 || m_rem) mixInner();
            ch.pos  += (u16)(m_off - off);
            ch.frac  = m_frac;
        }
        dst += k * stride;
        n   -= k;

        if (ch.pos >= end) {
            if (s.loopEnd) {
                u32 len  = s.loopEnd - s.loopStart;
                u32 over = ch.pos - end;
                if (over >= len) over %= len;
                ch.pos = s.loopStart + over;
            } else {
                ch.smp = 0;
            }
        }
    }
}

// Copy mixed bytes from fastBuf + 'from' to the output (a word at a time).
static void copyOut(u8 __far *dst, u16 from, u16 bytes)
{
    u16 src = FP_OFF(fastBuf) + from;
    u16 sseg = mixSeg;
    _asm {
        push ds
        push si
        push di
        les  di, dst
        mov  si, src
        mov  cx, bytes
        mov  ds, sseg
        shr  cx, 1
        rep  movsw
        adc  cx, cx
        rep  movsb
        pop  di
        pop  si
        pop  ds
    }
}

void ModSource::mixChunk(u8 __far *dst, u16 n)
{
    bool stereo = out.channels == 2;

    memset(mixBuf, 0, n * 2);
    if (stereo) memset(mixBuf + MIXMAX, 0, n * 2);

    u8 __far *bufL = (u8 __far *)mixBuf;
    u8 __far *bufR = (u8 __far *)(mixBuf + MIXMAX);
    for (int c = 0; c < numCh; c++)
        if (chan[c].smp)
            mixChannel(chan[c], (stereo && chan[c].right) ? bufR : bufL, 2, n);

    c_count  = n;
    c_dstSeg = FP_SEG(dst);
    c_dstOff = FP_OFF(dst);
    if (out.bits == 8) convert8(stereo);
    else               convert16(stereo);
}

// True if the last tick changed anything the mixer uses.
bool ModSource::mixChanged() const
{
    for (int c = 0; c < numCh; c++) {
        const ModChannel &ch = chan[c];
        if (ch.trig || ch.newVol != ch.mixVol || ch.newStep != ch.step) return true;
    }
    return false;
}

void ModSource::applyChanges()
{
    for (int c = 0; c < numCh; c++) {
        ModChannel &ch = chan[c];
        if (ch.trig) {
            const ModSample *s = ch.trigSmp;
            ch.smp  = s;
            ch.pos  = ch.trigPos;
            ch.frac = 0;
            ch.trig = 0;
            if (optFast) {
                FastVoice &v = fastVoice[c];
                v.active = s != 0;
                if (s) {
                    u32 end = s->loopEnd ? s->loopEnd : s->length;
                    u32 len = s->loopEnd ? s->loopEnd - s->loopStart : 0;
                    farPos(s->seg, ch.pos, v.seg, v.off);
                    farPos(s->seg, end, v.endSeg, v.endOff);
                    farPos(s->seg, s->loopStart, v.loopSeg, v.loopOff);
                    v.loopLenLo = (u16)len;
                    v.loopLenHi = (u16)(len >> 16);
                    v.frac = 0;
                }
                v.need = 0;
            }
        }
        if (optFast) {
            FastVoice &v = fastVoice[c];
            v.vol   = ch.newVol;
            v.row   = FP_OFF(voltab) + ((u16)ch.newVol << 8);
            if (ch.newStep != ch.step) {
                v.stepF = (u16)ch.newStep;
                v.stepI = (u16)(ch.newStep >> 16);
                v.need  = 0;            // frames to the end change
            }
        }
        ch.mixVol = ch.newVol;
        ch.step   = ch.newStep;
    }
}

// Work leveling (see the unit costs at the top).
void ModSource::limitWork(u16 minFrames, u16 frames)
{
    lvOn   = frames != NO_LIMIT;
    lvMin  = minFrames;
    u16 over = avgOver >> 4;
    lvLeft = frames < NO_LIMIT - over ? frames + over : NO_LIMIT;
    lvOver = 0;
    lvStop = false;
}

void ModSource::charge(u16 units)
{
    lvLeft = lvLeft > units ? lvLeft - units : 0;
}

u8 __far *ModSource::ringArea(u16 &size)
{
    size = optFast ? AREA : 0;
    return optFast ? (u8 __far *)area : 0;
}

u16 ModSource::fill(u8 __far *dst, u16 bytes)
{
    return fillRing(dst, 0, 0, bytes);
}

// n frames to ring offset 'pos'. The fast mixer mixes into fastBuf, so the
// wrap at the end of the ring costs only a second copy.
void ModSource::mixAt(u16 pos, u16 n)
{
    u16 frameBytes = out.channels * (out.bits / 8);
    u16 bytes = n * frameBytes;
    u16 first = (u32)pos + bytes > ringSize ? (u16)(ringSize - pos) : bytes;
    if (optFast) {
        fastJob.count = n;
        if (ringDirect) {                       // straight into the ring
            fastJob.dst = FP_OFF(ringBuf) + pos;
            mixFast();
            return;
        }
        fastJob.dst = FP_OFF(fastBuf);
        mixFast();
        copyOut(ringBuf + pos, 0, first);
        if (first < bytes) copyOut(ringBuf, first, bytes - first);
        return;
    }
    u16 k = first / frameBytes;
    mixChunk(ringBuf + pos, k);
    if (k < n) mixChunk(ringBuf, n - k);
}

u16 ModSource::fillRing(u8 __far *ring, u16 size, u16 pos, u16 bytes)
{
    u16 frameBytes = out.channels * (out.bits / 8);
    ringBuf  = ring;
    ringSize = size ? size : 0x10000UL;
    // the ring is our own area: the fast mixer writes into it directly
    ringDirect = optFast && size && FP_SEG(ring) == FP_SEG((u8 __far *)area) &&
                 FP_OFF(ring) >= FP_OFF(area) && FP_OFF(ring) - FP_OFF(area) + size <= AREA;
    if (optFast) {
        fastJob.ringStart = ringDirect ? FP_OFF(ring) : FP_OFF(fastBuf);
        fastJob.ringEnd   = ringDirect ? FP_OFF(ring) + size : 0xFFFF;
    }
    u16 frames = bytes / frameBytes;
    u16 done = 0;       // frames mixed
    u16 pend = 0;       // frames after those, not mixed yet

    // Frames are collected over several ticks as long as no channel changes;
    // then they are mixed in one go (the per-chunk setup is slow on an 8086).
    lvStop = false;
    if (lvOn) chargeOver(CHUNK_UNITS);              // the call's own chunk
    while (done + pend < frames) {
        u16 have = done + pend;
        if (tickLeft == 0) {
            if (ended) break;
            if (lvOn) {
                u16 cost = rowTick == 0 ? ROW_UNITS : TICK_UNITS;
                if (have >= lvMin && lvLeft < cost + CHUNK_UNITS) { lvStop = true; break; }
                chargeOver(cost);
            }
            doTick();
            if (mixChanged()) {
                if (pend) {     // mix the collected frames with the old state
                    if (lvOn) chargeOver(CHUNK_UNITS);
                    mixAt(pos, pend);
                    done += pend;
                    pos  += pend * frameBytes;
                    if (pos >= ringSize) pos -= (u16)ringSize;
                    pend  = 0;
                }
                applyChanges();
            }
            continue;
        }
        u16 n = frames - have;
        if (n > tickLeft)        n = tickLeft;
        if (n > MIXMAX - pend)   n = MIXMAX - pend;
        if (lvOn) {
            u16 allow = lvLeft;
            if (have < lvMin && lvMin - have > allow) allow = lvMin - have;
            if (allow == 0) { lvStop = true; break; }
            if (n > allow) n = allow;
            charge(n);
        }
        pend     += n;
        tickLeft -= n;
        if (pend == MIXMAX) {
            mixAt(pos, pend);
            done += pend;
            pos  += pend * frameBytes;
            if (pos >= ringSize) pos -= (u16)ringSize;
            pend  = 0;
        }
    }
    if (pend) mixAt(pos, pend);
    done += pend;
    lvMin = lvMin > done ? lvMin - done : 0;
    if (lvOn) avgOver = avgOver - (avgOver >> 4) + lvOver;
    return done * frameBytes;
}

void ModSource::status(char *buf)
{
    sprintf(buf, "Pos %02u/%02u  Row %02u", order, songLen, row);
}
