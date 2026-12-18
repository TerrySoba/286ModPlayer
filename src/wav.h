#ifndef WAV_H
#define WAV_H

#include <stdio.h>
#include "types.h"

// Uncompressed PCM WAV file (8/16 bit, mono/stereo) as an audio source.
class WavSource : public AudioSource {
public:
    WavSource();
    ~WavSource();

    const char *open(const char *name);
    void printInfo(const char *name) const;

    OutFormat   wanted() const;
    u32         pickRate(u32 maxRate);
    const char *begin(const OutFormat &fmt);
    u16         fill(u8 __far *dst, u16 bytes);
    u32         seconds() const;

private:
    FILE     *f;
    u16       channels;
    u16       bits;
    u32       rate;
    u16       blockAlign;
    u32       dataLen;
    u32       dataLeft;
    OutFormat out;
    u8        decim;       // keep every n-th input frame
    u8 __far *tmp;         // conversion scratch buffer

    u16  read(void __far *buf, u16 bytes);
    bool needsConversion() const
    { return out.bits != bits || out.channels != channels || decim != 1; }
};

#endif
