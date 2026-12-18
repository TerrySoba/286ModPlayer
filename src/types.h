#ifndef TYPES_H
#define TYPES_H

typedef unsigned char  u8;
typedef unsigned short u16;
typedef unsigned long  u32;
typedef signed char    s8;
typedef signed short   s16;
typedef signed long    s32;

// Output format the sound card will play.
struct OutFormat {
    u32 rate;
    u8  bits;       // 8 or 16
    u8  channels;   // 1 or 2
};

// Something that produces sample data: a WAV file reader or the MOD replayer.
class AudioSource {
public:
    virtual ~AudioSource() {}

    // The format this source would like to play in.
    virtual OutFormat wanted() const = 0;

    // Pick the sample rate to request, given the card's limit for the
    // chosen bits/channels.
    virtual u32 pickRate(u32 maxRate) = 0;

    // Called with the final format; fmt.rate is the rate the card really
    // plays at (older cards can only approximate the requested rate).
    // Returns an error text or 0.
    virtual const char *begin(const OutFormat &fmt) = 0;

    // Fill 'bytes' bytes of output. Returns the number of bytes of real
    // audio written; the rest must be filled with silence. 0 = finished.
    virtual u16 fill(u8 __far *dst, u16 bytes) = 0;

    // Short progress text for the status line, e.g. "Pos 03/20 Row 12".
    virtual void status(char *buf) { buf[0] = 0; }

    // Total length in seconds, or 0 if unknown.
    virtual u32 seconds() const { return 0; }
};

#endif
