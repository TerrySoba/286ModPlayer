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
    // the highest sample rate the card supports in that mode.
    u32 chooseFormat(const OutFormat &want, OutFormat &out) const;

    // DSP time constant (pre-SB16 cards) and the rate it really produces.
    static u8 timeConstant(u32 rate, u8 channels);
    u32 actualRate(u32 rate, u8 channels) const;
};

// Streams an AudioSource to the card with auto-init DMA double buffering.
class Player {
public:
    Player(SoundBlaster &card, AudioSource &src);
    ~Player();

    const char *setup();         // negotiate format, allocate buffers
    const char *play();          // blocks until finished or ESC
    void shutdown();             // stop playback, restore hardware state

    const OutFormat &format() const { return fmt; }
    u16 dropouts;                // buffer underruns during the last play()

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

    u16  outFrameBytes() const { return fmt.channels * (fmt.bits / 8); }
    u8   silence()       const { return fmt.bits == 8 ? 0x80 : 0x00; }
    u16  fill(u8 __far *dst);
    void installIsr();
    void removeIsr();
    bool waitIrq(u16 count, u16 ticks);
    void stereoSync();
    void start();
};

extern volatile int g_quit;      // set by Ctrl-C / Ctrl-Break

#endif
