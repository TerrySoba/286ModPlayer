#ifndef SB_H
#define SB_H

#include "types.h"

// Sound Blaster DSP access (SB 1.x, 2.x, Pro, 16 and compatibles).
class SoundBlaster {
public:
    u16 base;
    u8  irq;
    u8  dma8;
    u8  dma16;          // 0 = none
    u8  verMajor;
    u8  verMinor;

    SoundBlaster();

    bool parseBlaster();         // read BLASTER env var; false if not set
    bool detect();               // reset DSP and read version
    bool reset();
    bool write(u8 v);
    int  read();
    void mixerWrite(u8 reg, u8 val);
    u8   mixerRead(u8 reg);

    bool isSB16()       const { return verMajor >= 4; }
    bool hasStereo()    const { return verMajor >= 3; }
    bool hasAutoInit()  const { return verMajor >= 2; }
    bool hasHighSpeed() const { return verMajor > 2 || (verMajor == 2 && verMinor >= 1); }

    // Pick the best playable bits/channels for the wanted format and return
    // the highest sample rate the card supports in that mode. If the format
    // had to be reduced, 'note' says why (else 0).
    u32 chooseFormat(const OutFormat &want, OutFormat &out, const char **note) const;

    // DSP time constant (pre-SB16 cards) and the rate it really produces.
    static u8 timeConstant(u32 rate, u8 channels);
    u32 actualRate(u32 rate, u8 channels) const;
};

// Streams an AudioSource to the card through an auto-init DMA ring buffer.
// update() refills exactly the part the card has played since the last call
// (read from the DMA controller), so calling it once per game frame costs
// about the same time every frame.
class Player {
public:
    Player(SoundBlaster &card, AudioSource &src);
    ~Player();

    // Negotiate the format and allocate the ring buffer, about 'bufferMs'
    // milliseconds of sound (at most 32 KB). Returns an error text or 0.
    const char *setup(u16 bufferMs);
    void start();                // fill the whole buffer and start the card
    // Refill what has been played, if at least 'minBytes' are free. Returns
    // false once the source has ended and all of it has been played, or on
    // an error (then error() is set).
    bool update(u16 minBytes);
    // Level the work of update() over the calls (for games that call it once
    // per frame): a call mixes at most 1/16 more than the usual amount per
    // call, as long as at least a quarter of the ring stays filled. After a slow
    // frame the backlog is made up over the next calls, instead of in one
    // call that takes twice as long (and makes the next frame late too).
    void setLeveling(bool on) { leveling = on; }
    const char *play();          // MODPLAY.EXE: blocks until finished or ESC
    void shutdown();             // stop playback, restore hardware state

    const OutFormat &format() const { return fmt; }
    const char *error() const { return err; }
    const char *formatNote() const { return fmtNote; }  // why the format was reduced, or 0
    u16 dropouts;                // buffer underruns (approximate)

private:
    SoundBlaster &sb;
    AudioSource  &source;
    OutFormat     fmt;
    unsigned      dmaMem;        // DOS segment of the allocated block
    u8 __far     *dmaBuf;
    u32           dmaPhys;
    u8            dmaCh;
    bool          highSpeed;
    bool          running;
    bool          isrInstalled;
    bool          mixerSaved;
    u8            mixer0E;
    u8            picWasMasked;
    u32           fillTicks;     // BIOS ticks spent inside source.fill()
    u16           ringBytes;     // DMA ring buffer size
    u16           writePos;      // next byte of the ring to fill
    u16           lastIrq;       // g_irqCount at the previous update()
    u32           halves;        // half-buffers played (for the time display)
    u32           startTicks;
    bool          srcEnded;      // the source has delivered its last sample
    u16           drainLeft;     // bytes to play after the end before stopping
    bool          leveling;
    u16           usualFrames;   // frames played between two calls, smoothed
    u16           levPos;        // DMA position at the previous mixing call
    const char   *err;
    const char   *fmtNote;

    u16  outFrameBytes() const { return fmt.channels * (fmt.bits / 8); }
    u8   silence()       const { return fmt.bits == 8 ? 0x80 : 0x00; }
    u16  writeRing(u16 pos, u16 n);
    void silenceRing(u16 pos, u16 n);
    u16  dmaPos() const;
    void installIsr();
    void removeIsr();
    bool waitIrq(u16 count, u16 ticks);
    void stereoSync();
};

extern volatile int g_quit;      // set by Ctrl-C / Ctrl-Break (MODPLAY.EXE)

// 0 = 8086/8088 (or V20/V30), 2 = 80286, 3 = 80386 or later.
int cpuType();

#endif
