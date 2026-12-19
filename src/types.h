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

    // Like fill(), into a ring buffer: 'bytes' bytes from offset 'pos' on,
    // continuing at the start of the ring after its end.
    virtual u16 fillRing(u8 __far *ring, u16 size, u16 pos, u16 bytes)
    {
        u16 first = size - pos;
        if (bytes <= first) return fill(ring + pos, bytes);
        u16 got = fill(ring + pos, first);
        if (got < first) return got;
        return got + fill(ring, bytes - first);
    }

    // Memory the source offers as the DMA ring (it can then write to it
    // without copying), or 0. 'size' gets its length.
    virtual u8 __far *ringArea(u16 &size) { size = 0; return 0; }

    // Work leveling, for callers that refill a little at a time (a game,
    // once per frame): until the next call, fill() may return early, without
    // having finished, once it has written at least 'minFrames' frames and
    // done about as much work as mixing 'frames' frames plus the average
    // other work of a call (replay ticks and so on). frames = NO_LIMIT
    // switches this off. stoppedEarly() tells such an early return from the
    // end of the sound.
    enum { NO_LIMIT = 0xFFFF };
    virtual void limitWork(u16 minFrames, u16 frames) { (void)minFrames; (void)frames; }
    virtual bool stoppedEarly() const { return false; }

    // Short progress text for the status line, e.g. "Pos 03/20 Row 12".
    virtual void status(char *buf) { buf[0] = 0; }

    // Total length in seconds, or 0 if unknown.
    virtual u32 seconds() const { return 0; }
};

#endif
