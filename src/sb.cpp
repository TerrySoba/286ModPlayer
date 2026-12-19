// Sound Blaster output: DSP, 8237 DMA, IRQ handler and the streaming player
// (auto-init DMA ring buffer, refilled up to the DMA controller's position).
//
// Must be compiled without stack checking (-s): the interrupt handler runs
// on whatever stack was active when the IRQ fired.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <conio.h>
#include <dos.h>
#include <i86.h>

#include "sb.h"

static const u16 MAX_RING = 32768;           // largest DMA ring buffer

// BIOS timer tick counter (18.2 Hz)
static volatile u32 __far *const biosTicks = (volatile u32 __far *)MK_FP(0x40, 0x6C);

volatile int g_quit = 0;

// ---------------------------------------------------------------------------
// 8237 DMA controller
// ---------------------------------------------------------------------------

static const u8 dmaPage8[4]  = { 0x87, 0x83, 0x81, 0x82 };
static const u8 dmaPage16[4] = { 0x8F, 0x8B, 0x89, 0x8A };

// Program a DMA channel for memory->device transfer.
// 'len' is in bytes (also for 16-bit channels).
static void dmaProgram(u8 ch, u32 phys, u16 len, bool autoInit)
{
    u8 mode = autoInit ? 0x58 : 0x48;   // single mode, increment, read
    if (ch < 4) {
        u16 cnt = len - 1;
        outp(0x0A, ch | 4);              // mask channel
        outp(0x0C, 0);                   // clear flip-flop
        outp(0x0B, mode | ch);
        outp(ch << 1, (u8)phys);
        outp(ch << 1, (u8)(phys >> 8));
        outp(dmaPage8[ch], (u8)(phys >> 16));
        outp((ch << 1) + 1, (u8)cnt);
        outp((ch << 1) + 1, (u8)(cnt >> 8));
        outp(0x0A, ch);                  // unmask channel
    } else {
        u8  c    = ch - 4;
        u16 addr = (u16)(phys >> 1);     // 16-bit DMA counts words
        u16 cnt  = (len >> 1) - 1;
        outp(0xD4, c | 4);
        outp(0xD8, 0);
        outp(0xD6, mode | c);
        outp(0xC0 + c * 4, (u8)addr);
        outp(0xC0 + c * 4, (u8)(addr >> 8));
        outp(dmaPage16[c], (u8)(phys >> 16) & 0xFE);
        outp(0xC2 + c * 4, (u8)cnt);
        outp(0xC2 + c * 4, (u8)(cnt >> 8));
        outp(0xD4, c);
    }
}

// Current count register of a DMA channel (transfers left - 1). The two
// bytes are read separately while the count runs, so read twice and accept
// a consistent pair.
static u16 dmaCount(u8 ch)
{
    u16 port = ch < 4 ? (ch << 1) + 1 : 0xC2 + (ch - 4) * 4;
    u16 ff   = ch < 4 ? 0x0C : 0xD8;
    u16 a = 0, b = 0;
    for (int tries = 0; tries < 8; tries++) {
        _disable();
        outp(ff, 0);                     // clear flip-flop: low byte first
        a  = (u16)inp(port);
        a |= (u16)inp(port) << 8;
        b  = (u16)inp(port);
        b |= (u16)inp(port) << 8;
        _enable();
        if ((u16)(a - b) < 32) break;    // counts down: a little or no change
    }
    return b;
}

static void dmaMask(u8 ch)
{
    if (ch < 4) outp(0x0A, ch | 4);
    else        outp(0xD4, (ch - 4) | 4);
}

// ---------------------------------------------------------------------------
// Interrupt handler state (shared with the ISR, so kept as plain globals)
// ---------------------------------------------------------------------------

static volatile u16 g_irqCount     = 0;   // number of blocks completed
static volatile u8  g_singleCycle  = 0;   // DSP 1.x: restart block in ISR
static u16          g_singleLen    = 0;   // block length - 1 for restart
static u16          g_sbBase       = 0x220;
static u8           g_irq          = 7;
static u8           g_ack16        = 0;   // ack via 16-bit status port

static void (__interrupt __far *g_oldVec)() = 0;

static void __interrupt __far sbIsr()
{
    // acknowledge the DSP interrupt
    if (g_ack16) inp(g_sbBase + 0x0F);
    else         inp(g_sbBase + 0x0E);

    if (g_singleCycle) {
        // DSP 1.x has no auto-init mode: start the next block right away.
        // (The DMA controller itself runs in auto-init mode.)
        u16 port = g_sbBase + 0x0C;
        while (inp(port) & 0x80) ;
        outp(port, 0x14);
        while (inp(port) & 0x80) ;
        outp(port, (u8)g_singleLen);
        while (inp(port) & 0x80) ;
        outp(port, (u8)(g_singleLen >> 8));
    }

    g_irqCount++;

    if (g_irq >= 8) outp(0xA0, 0x20);
    outp(0x20, 0x20);
}

// ---------------------------------------------------------------------------
// Sound Blaster DSP
// ---------------------------------------------------------------------------

int cpuType()
{
    // FLAGS bits 12-15: always set on an 8086, always clear in real mode on
    // a 286, changeable on a 386.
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

SoundBlaster::SoundBlaster()
    : base(0x220), irq(7), dma8(1), dma16(0), verMajor(0), verMinor(0) {}

// True if a second (slave) 8259 interrupt controller exists (AT and later).
// Its mask register must keep a value written to it; on a PC/XT nothing
// answers at port A1h.
static bool hasSlavePic()
{
    u8 old = (u8)inp(0xA1);
    outp(0xA1, 0x55);
    bool ok = (u8)inp(0xA1) == 0x55;
    outp(0xA1, 0xAA);
    ok = ok && (u8)inp(0xA1) == 0xAA;
    outp(0xA1, old);
    return ok;
}

bool SoundBlaster::parseBlaster()
{
    const char *env = getenv("BLASTER");
    if (!env) return false;
    const char *p = env;
    while (*p) {
        char c = *p;
        if (c >= 'a' && c <= 'z') c -= 32;
        char *end = (char *)p + 1;
        switch (c) {
            case 'A': base  = (u16)strtoul(p + 1, &end, 16); break;
            case 'I': irq   = (u8)strtoul(p + 1, &end, 10);  break;
            case 'D': dma8  = (u8)strtoul(p + 1, &end, 10);  break;
            case 'H': dma16 = (u8)strtoul(p + 1, &end, 10);  break;
            default: break;
        }
        p = end;
        while (*p && *p != ' ' && *p != '\t') p++;
        while (*p == ' ' || *p == '\t') p++;
    }
    // On AT machines IRQ 2 is the cascade from the second interrupt
    // controller and the card's IRQ 2 line arrives as IRQ 9. A PC/XT has only
    // one controller and IRQ 2 is a normal interrupt.
    if (irq == 2 && hasSlavePic()) irq = 9;
    if (dma16 < 4 || dma16 > 7) dma16 = 0;
    return true;
}

bool SoundBlaster::write(u8 v)
{
    for (u16 i = 0; i < 0xFFFF; i++) {
        if (!(inp(base + 0x0C) & 0x80)) { outp(base + 0x0C, v); return true; }
    }
    return false;
}

int SoundBlaster::read()
{
    for (u16 i = 0; i < 0xFFFF; i++) {
        if (inp(base + 0x0E) & 0x80) return inp(base + 0x0A);
    }
    return -1;
}

bool SoundBlaster::reset()
{
    outp(base + 0x06, 1);
    for (int i = 0; i < 16; i++) inp(base + 0x06);   // wait > 3 us
    outp(base + 0x06, 0);
    for (u16 i = 0; i < 1000; i++) {
        if (read() == 0xAA) return true;
    }
    return false;
}

bool SoundBlaster::detect()
{
    if (!reset()) return false;
    if (!write(0xE1)) return false;
    int hi = read();
    int lo = read();
    if (hi < 0 || lo < 0) return false;
    verMajor = (u8)hi;
    verMinor = (u8)lo;
    return true;
}

void SoundBlaster::mixerWrite(u8 reg, u8 val) { outp(base + 4, reg); outp(base + 5, val); }
u8   SoundBlaster::mixerRead(u8 reg)          { outp(base + 4, reg); return (u8)inp(base + 5); }

u8 SoundBlaster::timeConstant(u32 rate, u8 channels)
{
    u32 eff = rate * channels;
    return (u8)(256 - (u16)((1000000UL + eff / 2) / eff));      // rounded
}

u32 SoundBlaster::actualRate(u32 rate, u8 channels) const
{
    if (isSB16()) return rate;
    u16 div = 256 - timeConstant(rate, channels);
    return (1000000UL / div + channels / 2) / channels;
}

u32 SoundBlaster::chooseFormat(const OutFormat &want, OutFormat &out, const char **note) const
{
    *note = 0;
    out.rate = want.rate;
    if (isSB16()) {
        out.channels = want.channels;
        out.bits     = (want.bits == 16 && dma16) ? 16 : 8;
        if (want.bits == 16 && !dma16)
            *note = "no 16-bit DMA channel (H) in BLASTER, playing as 8 bit";
        return 44100UL;
    }
    out.bits     = 8;
    out.channels = 1;
    if (want.channels == 2 && hasStereo()) {
        if (want.rate <= 22050) out.channels = 2;
        else *note = "SB Pro stereo is limited to 22 kHz, playing as mono";
    }
    if (!hasHighSpeed()) return 22222UL;
    return out.channels == 2 ? 22050UL : 44100UL;
}

// ---------------------------------------------------------------------------
// Player
// ---------------------------------------------------------------------------

Player::Player(SoundBlaster &card, AudioSource &src)
    : sb(card), source(src), dmaMem(0), dmaBuf(0), dmaPhys(0), dmaCh(1),
      highSpeed(false), running(false), isrInstalled(false), mixerSaved(false),
      mixer0E(0), picWasMasked(0), fillTicks(0), ringBytes(0), writePos(0),
      lastIrq(0), halves(0), startTicks(0), srcEnded(false), drainLeft(0),
      leveling(false), usualFrames(0), levPos(0), err(0), fmtNote(0)
{
    dropouts = 0;
    fmt.rate = 0; fmt.bits = 8; fmt.channels = 1;
}

Player::~Player() { shutdown(); }

const char *Player::setup(u16 bufferMs)
{
    OutFormat want = source.wanted();
    const char *note;
    u32 maxRate = sb.chooseFormat(want, fmt, &note);
    fmtNote = note;
    fmt.rate = sb.actualRate(source.pickRate(maxRate), fmt.channels);
    const char *e = source.begin(fmt);
    if (e) return e;
    dmaCh = fmt.bits == 16 ? sb.dma16 : sb.dma8;

    // ring size: whole frames, two equal halves (one DSP block each)
    u16 unit  = outFrameBytes() * 2;
    if (bufferMs > 1000) bufferMs = 1000;
    u32 bytes = fmt.rate * outFrameBytes() * bufferMs / 1000;
    if (bytes > MAX_RING) bytes = MAX_RING;
    if (bytes < 256) bytes = 256;
    ringBytes = (u16)(bytes - bytes % unit);
    const u16 DMA_SIZE = ringBytes;

    // ---- the source's own memory, if the ring fits without crossing a page
    u16 areaSize;
    u8 __far *area = source.ringArea(areaSize);
    if (area && areaSize >= DMA_SIZE) {
        u32 a = ((u32)FP_SEG(area) << 4) + FP_OFF(area);
        u16 off = 0xFFFF;
        if ((a & 0xFFFFUL) + DMA_SIZE <= 0x10000UL) off = 0;
        else {
            u16 skip = (u16)(0x10000UL - (a & 0xFFFFUL));   // start at the page
            if ((u32)skip + DMA_SIZE <= areaSize) off = skip;
        }
        if (off != 0xFFFF) {
            dmaMem  = 0;
            dmaPhys = a + off;
            dmaBuf  = area + off;
            _fmemset(dmaBuf, silence(), DMA_SIZE);
            return 0;
        }
    }

    // ---- allocate a DMA buffer that does not cross a 64K page -------------
    // If the first block straddles a page boundary, the next block (which
    // DOS places right after it) cannot; then the first one is released.
    const u16 paras = (DMA_SIZE + 15) >> 4;
    unsigned first;
    if (_dos_allocmem(paras, &first) != 0)
        return "not enough conventional memory for DMA buffer";
    u32 phys = (u32)first << 4;
    if ((phys & 0xFFFFUL) + DMA_SIZE > 0x10000UL) {
        unsigned second;
        unsigned rc = _dos_allocmem(paras, &second);
        _dos_freemem(first);
        if (rc != 0) return "not enough conventional memory for DMA buffer";
        first = second;
        phys  = (u32)first << 4;
        if ((phys & 0xFFFFUL) + DMA_SIZE > 0x10000UL) {
            _dos_freemem(first);
            return "could not place DMA buffer inside a 64K page";
        }
    }
    dmaMem  = first;
    dmaPhys = phys;
    dmaBuf  = (u8 __far *)MK_FP(first, 0);
    _fmemset(dmaBuf, silence(), DMA_SIZE);
    return 0;
}

// Silence 'n' bytes of the ring from offset 'pos' on (wrapping at its end).
void Player::silenceRing(u16 pos, u16 n)
{
    if (pos >= ringBytes) pos -= ringBytes;
    u16 first = ringBytes - pos;
    if (first > n) first = n;
    _fmemset(dmaBuf + pos, silence(), first);
    if (first < n) _fmemset(dmaBuf, silence(), n - first);
}

// Write 'n' bytes of sound (or silence after the end) to the ring, from
// offset 'pos' on, wrapping at the end. Returns the bytes written: fewer
// than n only if the source stopped at its work limit.
u16 Player::writeRing(u16 pos, u16 n)
{
    if (!srcEnded) {
        u32 t0 = *biosTicks;
        u16 got = source.fillRing(dmaBuf, ringBytes, pos, n);
        fillTicks += *biosTicks - t0;
        if (got < n && source.stoppedEarly()) return got;
        if (got < n) {
            silenceRing(pos + got, n - got);
            srcEnded  = true;
            drainLeft = ringBytes;      // the last sound is at most a ring ahead
        }
    } else {
        silenceRing(pos, n);
        drainLeft -= n < drainLeft ? n : drainLeft;
    }
    return n;
}

// Offset in the ring of the next byte the DMA controller will read.
u16 Player::dmaPos() const
{
    u16 left = dmaCount(dmaCh) + 1;          // transfers left in this pass
    if (dmaCh >= 4) left <<= 1;               // 16-bit DMA counts words
    return left >= ringBytes ? 0 : ringBytes - left;
}

void Player::installIsr()
{
    g_sbBase   = sb.base;
    g_irq      = sb.irq;
    g_ack16    = (fmt.bits == 16);
    g_irqCount = 0;

    u8 vec     = sb.irq < 8 ? 0x08 + sb.irq : 0x70 + (sb.irq - 8);
    u16 pic    = sb.irq < 8 ? 0x21 : 0xA1;
    u8 bit     = (u8)(1 << (sb.irq & 7));

    _disable();
    g_oldVec = _dos_getvect(vec);
    _dos_setvect(vec, sbIsr);
    u8 mask = (u8)inp(pic);
    picWasMasked = mask & bit;
    outp(pic, mask & ~bit);
    _enable();
    isrInstalled = true;
}

void Player::removeIsr()
{
    if (!isrInstalled) return;
    u8 vec  = sb.irq < 8 ? 0x08 + sb.irq : 0x70 + (sb.irq - 8);
    u16 pic = sb.irq < 8 ? 0x21 : 0xA1;
    _disable();
    if (picWasMasked) outp(pic, inp(pic) | picWasMasked);
    _dos_setvect(vec, g_oldVec);
    _enable();
    isrInstalled = false;
}

bool Player::waitIrq(u16 count, u16 ticks)
{
    u32 t0 = *biosTicks;
    while (g_irqCount < count) {
        if (*biosTicks - t0 > ticks) return false;
    }
    return true;
}

// SB Pro stereo quirk: play one silent byte first, otherwise the left and
// right channels may come out swapped.
void Player::stereoSync()
{
    u8 save = dmaBuf[0];
    dmaBuf[0] = 0x80;
    dmaProgram(sb.dma8, dmaPhys, 1, false);
    sb.write(0x14);
    sb.write(0x00);
    sb.write(0x00);
    waitIrq(1, 4);
    g_irqCount = 0;
    dmaBuf[0] = save;
}

void Player::start()
{
    const u16 HALF_SIZE = ringBytes / 2;
    const u16 DMA_SIZE  = ringBytes;
    u16 frames = HALF_SIZE / outFrameBytes();

    srcEnded = false;
    drainLeft = 0;
    // Leveling starts from one 70 Hz frame per call (VGA modes 13h and 3)
    // and then follows what is really played between two calls.
    usualFrames = (u16)(fmt.rate / 70);
    levPos = 0;                                 // the DMA starts at 0
    writeRing(0, ringBytes);                    // prefill everything
    writePos = 0;
    fillTicks = 0;                              // only count time while playing
    dropouts = 0;
    lastIrq = 0;
    halves = 0;
    installIsr();
    startTicks = *biosTicks;

    if (sb.isSB16()) {
        dmaProgram(dmaCh, dmaPhys, DMA_SIZE, true);
        sb.write(0x41);                         // set output sample rate
        sb.write((u8)(fmt.rate >> 8));
        sb.write((u8)fmt.rate);
        u16 len = frames * fmt.channels - 1;    // in samples
        u8 mode = (fmt.bits == 16 ? 0x10 : 0x00) | (fmt.channels == 2 ? 0x20 : 0x00);
        sb.write(fmt.bits == 16 ? 0xB6 : 0xC6); // auto-init DMA output, FIFO on
        sb.write(mode);
        sb.write((u8)len);
        sb.write((u8)(len >> 8));
    } else {
        sb.write(0xD1);                         // speaker on

        if (sb.hasStereo()) {
            mixer0E = sb.mixerRead(0x0E);
            mixerSaved = true;
            u8 v = mixer0E & ~0x02;
            if (fmt.channels == 2) v |= 0x22;   // stereo, output filter off
            sb.mixerWrite(0x0E, v);
        }

        u32 effRate = fmt.rate * fmt.channels;
        sb.write(0x40);                         // set time constant
        sb.write(SoundBlaster::timeConstant(fmt.rate, fmt.channels));

        if (fmt.channels == 2) stereoSync();

        dmaProgram(dmaCh, dmaPhys, DMA_SIZE, true);
        u16 len = HALF_SIZE - 1;

        // DSP 2.01+ normal mode is limited to time constant 210 (21739 Hz)
        // on some cards (and in DOSBox-X); above that use high-speed mode.
        if (effRate > 21739UL && sb.hasHighSpeed()) {
            highSpeed = true;
            sb.write(0x48);                     // block size
            sb.write((u8)len);
            sb.write((u8)(len >> 8));
            sb.write(0x90);                     // high-speed auto-init 8-bit
        } else if (sb.hasAutoInit()) {
            sb.write(0x48);
            sb.write((u8)len);
            sb.write((u8)(len >> 8));
            sb.write(0x1C);                     // auto-init 8-bit
        } else {
            g_singleLen   = len;
            g_singleCycle = 1;
            sb.write(0x14);                     // single-cycle 8-bit
            sb.write((u8)len);
            sb.write((u8)(len >> 8));
        }
    }
    running = true;
}

void Player::shutdown()
{
    if (running) {
        g_singleCycle = 0;
        if (sb.isSB16()) {
            sb.write(fmt.bits == 16 ? 0xD5 : 0xD0);  // pause
            sb.write(fmt.bits == 16 ? 0xD9 : 0xDA);  // exit auto-init
        } else if (!highSpeed && sb.hasAutoInit()) {
            sb.write(0xD0);
            sb.write(0xDA);
        }
        sb.reset();                                  // also ends high-speed mode
        sb.write(0xD3);                              // speaker off
        dmaMask(dmaCh);
        running = false;
    }
    if (mixerSaved) {
        sb.mixerWrite(0x0E, mixer0E);
        mixerSaved = false;
    }
    removeIsr();
    if (dmaMem) { _dos_freemem(dmaMem); dmaMem = 0; dmaBuf = 0; }
}

bool Player::update(u16 minBytes)
{
    if (!running) return false;

    u16 cnt = g_irqCount;
    if (cnt == 0 && *biosTicks - startTicks > 3 * 18) {
        err = "no interrupt from the sound card - check IRQ/DMA in BLASTER";
        return false;
    }
    u16 done = cnt - lastIrq;                   // half-buffers since last call
    if (done >= 3) dropouts++;                  // played more than the ring
    halves += done;
    lastIrq = cnt;

    u16 pos  = dmaPos();
    u16 free = pos >= writePos ? pos - writePos : ringBytes - writePos + pos;
    free -= free % outFrameBytes();
    if (free == 0 || free < minBytes) return !(srcEnded && drainLeft == 0);

    if (leveling && !srcEnded) {
        // Mix about the usual amount per call: what the card played between
        // two calls, smoothed. It rises slowly, so a single late frame (two
        // frames played) does not make the next call twice as long, which
        // would make that frame late as well, and so on. Anything missing is
        // made up with 1/16 extra per call, from the buffer, as long as at
        // least a quarter of the ring stays filled; below that the ring must
        // be filled up to a quarter.
        u16 fb = outFrameBytes();
        u16 played = (pos >= levPos ? pos - levPos : ringBytes - levPos + pos) / fb;
        levPos = pos;
        if (played < usualFrames) usualFrames -= (usualFrames - played) / 4;
        else usualFrames += (played - usualFrames + 15) / 16;
        u16 lead = ringBytes - free;
        u16 safe = ringBytes / 4;
        u16 minFrames = lead < safe ? (safe - lead) / fb : 0;
        source.limitWork(minFrames, usualFrames + usualFrames / 16 + 4);
    }
    writePos += writeRing(writePos, free);      // less at the work limit
    if (writePos >= ringBytes) writePos -= ringBytes;
    if (leveling) source.limitWork(0, AudioSource::NO_LIMIT);
    return !(srcEnded && drainLeft == 0);
}

const char *Player::play()
{
    start();

    u32 total     = source.seconds();
    u32 halfFrames = ringBytes / 2 / outFrameBytes();
    u32 t0        = *biosTicks;
    u32 lastShown = 0xFFFFFFFFUL;
    char info[48];
    char line[96];

    printf("Playing... press ESC to stop.\n");

    while (!g_quit) {
        if (kbhit()) {
            int c = getch();
            if (c == 0 || c == 0xE0) getch();
            else if (c == 27 || c == 'q' || c == 'Q') break;
        }

        // refill in pieces of at least a quarter ring (the mixers are more
        // efficient with longer pieces)
        if (!update(ringBytes / 4)) {
            if (err) return err;
            break;                              // everything played
        }

        // status line, refreshed once a second and written with a single
        // DOS call (console output is slow on an XT)
        u32 now = *biosTicks;
        u32 elapsed = now - t0;
        if (elapsed / 18 != lastShown) {
            lastShown = elapsed / 18;
            u32 played = halves * halfFrames / fmt.rate;
            if (total && played > total) played = total;
            char *p = line;
            p += sprintf(p, "\r  %02lu:%02lu", played / 60, played % 60);
            if (total) p += sprintf(p, " / %02lu:%02lu", total / 60, total % 60);
            source.status(info);
            if (info[0]) p += sprintf(p, "  %s", info);
            if (elapsed >= 36) p += sprintf(p, "  CPU %3lu%%", fillTicks * 100 / elapsed);
            strcpy(p, "  ");
            fputs(line, stdout);
        }
    }
    printf("\n");
    if (dropouts)
        printf("Warning: the computer could not keep up (%u dropouts).\n", dropouts);
    return 0;
}
