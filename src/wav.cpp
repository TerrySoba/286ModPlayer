// WAV file reader with on-the-fly conversion to what the card can play.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "wav.h"

static const u16 TMP_SIZE = 4096;           // scratch buffer for conversion

static u16 rd16(const u8 *p) { return (u16)(p[0] | (p[1] << 8)); }
static u32 rd32(const u8 *p) { return (u32)rd16(p) | ((u32)rd16(p + 2) << 16); }

WavSource::WavSource()
    : f(0), channels(0), bits(0), rate(0), blockAlign(0), dataLen(0),
      dataLeft(0), decim(1), tmp(0)
{
    out.rate = 0; out.bits = 8; out.channels = 1;
}

WavSource::~WavSource()
{
    if (f) fclose(f);
    if (tmp) free(tmp);
}

const char *WavSource::open(const char *name)
{
    f = fopen(name, "rb");
    if (!f) return "cannot open file";

    u8 hdr[40];
    if (fread(hdr, 1, 12, f) != 12) return "file too short";
    if (memcmp(hdr, "RIFF", 4) || memcmp(hdr + 8, "WAVE", 4))
        return "not a RIFF/WAVE file";

    u16 format = 0;
    bool haveFmt = false;
    for (;;) {
        if (fread(hdr, 1, 8, f) != 8) return "no data chunk found";
        u32 size = rd32(hdr + 4);

        if (!memcmp(hdr, "fmt ", 4)) {
            if (size < 16) return "bad fmt chunk";
            u16 n = size > sizeof(hdr) ? sizeof(hdr) : (u16)size;
            if (fread(hdr, 1, n, f) != n) return "bad fmt chunk";
            format     = rd16(hdr + 0);
            channels   = rd16(hdr + 2);
            rate       = rd32(hdr + 4);
            bits       = rd16(hdr + 14);
            if (format == 0xFFFE && n >= 26) format = rd16(hdr + 24); // EXTENSIBLE subformat
            u32 skip = size - n + (size & 1);
            if (skip) fseek(f, (long)skip, SEEK_CUR);
            haveFmt = true;
        } else if (!memcmp(hdr, "data", 4)) {
            if (!haveFmt) return "data chunk before fmt chunk";
            dataLen = size;
            break;
        } else {
            fseek(f, (long)(size + (size & 1)), SEEK_CUR);
        }
    }

    if (format != 1)                       return "only uncompressed PCM is supported";
    if (channels != 1 && channels != 2)    return "only mono or stereo is supported";
    if (bits != 8 && bits != 16)           return "only 8 or 16 bit samples are supported";
    if (rate < 4000 || rate > 48000)       return "unsupported sample rate";
    blockAlign = channels * (bits / 8);
    dataLen -= dataLen % blockAlign;
    dataLeft = dataLen;
    return 0;
}

void WavSource::printInfo(const char *name) const
{
    printf("%s: WAV, %lu Hz, %u bit, %s\n", name, rate, bits,
           channels == 2 ? "stereo" : "mono");
}

OutFormat WavSource::wanted() const
{
    OutFormat w;
    w.rate = rate; w.bits = (u8)bits; w.channels = (u8)channels;
    return w;
}

u32 WavSource::pickRate(u32 maxRate)
{
    decim = 1;
    while (rate / decim > maxRate) decim++;
    if (decim > 1)
        printf("Note: card is limited to %lu Hz, playing at %lu Hz.\n",
               maxRate, rate / decim);
    return rate / decim;
}

const char *WavSource::begin(const OutFormat &fmt)
{
    out = fmt;

    tmp = (u8 __far *)malloc(TMP_SIZE);
    if (!tmp) return "out of memory";
    return 0;
}

u32 WavSource::seconds() const
{
    return dataLen / ((u32)rate * blockAlign);
}

// Read up to 'bytes' bytes of sample data. Returns bytes read.
u16 WavSource::read(void __far *buf, u16 bytes)
{
    if ((u32)bytes > dataLeft) bytes = (u16)dataLeft;
    if (!bytes) return 0;
    u16 got = (u16)fread(buf, 1, bytes, f);
    got -= got % blockAlign;
    dataLeft -= got;
    if (got < bytes) dataLeft = 0;   // truncated file
    return got;
}

u16 WavSource::fill(u8 __far *dst, u16 bytes)
{
    if (!needsConversion())
        return read(dst, bytes);

    // Conversion path: output is always 8-bit unsigned (out.channels).
    // Only every 'decim'-th input frame is used.
    u16 outCh     = out.channels;
    u16 inStep    = blockAlign * decim;
    u16 framesOut = bytes / outCh;
    u16 done      = 0;   // frames written
    u8 __far *o   = dst;

    while (done < framesOut) {
        u16 want = framesOut - done;
        if (want > TMP_SIZE / inStep) want = TMP_SIZE / inStep;
        u16 framesIn = read(tmp, want * inStep) / blockAlign;
        u16 got = (framesIn + decim - 1) / decim;
        const u8 __far *s = tmp;
        u16 i;

        if (bits == 8) {
            if (channels == 1)                          // 8 mono
                for (i = 0; i < got; i++, s += inStep) *o++ = s[0];
            else if (outCh == 2)                        // 8 stereo
                for (i = 0; i < got; i++, s += inStep) { *o++ = s[0]; *o++ = s[1]; }
            else                                        // 8 stereo -> mono
                for (i = 0; i < got; i++, s += inStep)
                    *o++ = (u8)(((u16)s[0] + s[1]) >> 1);
        } else {
            // 16 -> 8 bit: take the high byte and flip the sign bit
            if (channels == 1)                          // 16 mono
                for (i = 0; i < got; i++, s += inStep) *o++ = (u8)(s[1] ^ 0x80);
            else if (outCh == 2)                        // 16 stereo
                for (i = 0; i < got; i++, s += inStep) {
                    *o++ = (u8)(s[1] ^ 0x80);
                    *o++ = (u8)(s[3] ^ 0x80);
                }
            else                                        // 16 stereo -> mono
                for (i = 0; i < got; i++, s += inStep)
                    *o++ = (u8)((((s16)(s8)s[1] + (s16)(s8)s[3]) >> 1) ^ 0x80);
        }

        done += got;
        if (framesIn < want * decim) break;   // end of data
    }
    return done * outCh;
}
