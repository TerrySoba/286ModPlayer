#ifndef MOD_H
#define MOD_H

#include "types.h"

#define MOD_MAX_CH 8

struct ModSample {
    char     name[23];
    u32      length;      // bytes of sample data
    u32      start;       // where a note starts playing (UST: the loop start)
    u32      loopStart;   // bytes
    u32      loopEnd;     // 0 = no loop
    s8       finetune;    // -8..7
    u8       volume;      // 0..64
    unsigned seg;         // DOS memory block holding the data (0 = none)
};

struct ModChannel {
    // ---- mixer state
    const ModSample *smp; // sample being played, 0 = silent
    u32  pos;             // integer sample position
    u16  frac;            // fractional position
    u32  step;            // 16.16 increment per output sample
    u8   mixVol;          // 0..64, includes tremolo
    u8   right;           // 1 = panned right

    // ---- requested by the replayer, applied to the mixer state between
    // ticks (so that ticks without changes can be mixed in one go)
    u8   trig;            // 1 = start trigSmp at trigPos
    const ModSample *trigSmp;
    u32  trigPos;
    u32  newStep;
    u8   newVol;
    u16  stepPeriod;      // period 'newStep' was computed for (0 = none)

    // ---- replay state
    u8   instr;           // last instrument number (1-based), 0 = none
    u16  period;          // current base period
    u16  target;          // tone portamento target
    u16  delayPeriod;     // note held back by EDx
    u8   portaSpeed;
    u8   volume;
    s8   finetune;
    u8   effect;
    u8   param;
    u8   vibPos, vibSpeed, vibDepth, vibWave;
    u8   tremPos, tremSpeed, tremDepth, tremWave;
    u8   loopRow, loopCount;
    u8   offsetMem;
};

// Amiga Protracker / Soundtracker module player.
class ModSource : public AudioSource {
public:
    ModSource();
    ~ModSource();

    // fast: 8-bit mixer for 8086/286, else 16-bit mixing with clipping
    void setOptions(u32 rate, bool mono, bool loop, bool fast);
    const char *open(const char *name);   // closes the previous module first
    void close();                         // free the module's memory
    void printInfo(const char *name) const;

    OutFormat   wanted() const;
    u32         pickRate(u32 maxRate);
    const char *begin(const OutFormat &fmt);
    u16         fill(u8 __far *dst, u16 bytes);
    u16         fillRing(u8 __far *ring, u16 size, u16 pos, u16 bytes);
    u8 __far   *ringArea(u16 &size);
    void        limitWork(u16 minFrames, u16 units);
    bool        stoppedEarly() const { return lvStop; }
    void        status(char *buf);

private:
    // options
    u32  optRate;
    bool optMono;
    bool optLoop;
    bool optFast;

    // module data
    char      title[21];
    u8        numCh;
    u8        numSamples;     // 15 or 31
    u8        numPatterns;
    u8        songLen;
    u8        restartPos;
    bool      ust;            // Ultimate Soundtracker effect semantics
    u8        orders[128];
    unsigned  patSeg;         // DOS memory block with all pattern data
    ModSample samples[31];

    // replay state
    ModChannel chan[MOD_MAX_CH];
    OutFormat  out;
    u32  stepConst;           // (Amiga clock << 16) / output rate
    u8   speed;               // ticks per row
    u8   bpm;
    u8   order;
    u8   row;
    u16  rowTick;             // tick inside the current row (incl. EEx)
    u8   patDelay;
    int  breakRow;            // -1 = none
    int  jumpOrder;           // -1 = none
    int  loopJumpRow;         // -1 = none
    bool ended;
    u8   visited[128];
    u16  tickLeft;            // output frames left in the current tick
    u16  tickRem;             // remainder for exact tick length
    u8   tickBpm;             // bpm that tickBase/tickFrac were computed for
    u16  tickBase;            // whole frames per tick
    u16  tickFrac;            // remainder per tick, out of 2 * bpm

    // work leveling (see AudioSource::limitWork)
    bool lvOn;
    bool lvStop;              // the last fill() stopped at the work limit
    u16  lvMin;               // frames that must still be written
    u16  lvLeft;              // units left
    u16  lvOver;              // units spent on other work than frames
    u16  avgOver;             // lvOver of the recent calls, average * 16
    void charge(u16 units);
    void chargeOver(u16 units) { charge(units); lvOver += units; }

    void trigger(ModChannel &ch, u32 offset);
    void playRow();
    void tickEffects(ModChannel &ch, u8 tick);
    void updateOutput(ModChannel &ch, u8 tick);
    void advanceRow();
    void setOrder(int n);
    void doTick();
    bool mixChanged() const;
    void applyChanges();
    void mixChannel(ModChannel &ch, u8 __far *dst, u16 stride, u16 n);
    void mixChunk(u8 __far *dst, u16 n);
    void mixAt(u16 pos, u16 n);
    u8 __far *ringBuf;        // output of fill(): a ring, or a plain buffer
    u32  ringSize;            //   (then larger than any write)
    bool ringDirect;          // the ring is our area: no copying
};

#endif
