; Fast 8-bit MOD mixer for 8086/8088 and 80286 (Open Watcom WASM syntax).
;
; mixFast mixes one chunk of output frames for all channels into an 8-bit
; unsigned buffer in the mixer segment (stride 1 = mono, 2 = stereo): the
; DMA ring itself (pieces end at its end, then continue at its start) or a
; buffer that the C code copies to the ring.
;
; The mixer segment (struct MixSeg in mod.cpp, allocated from DOS) holds the
; volume tables, the output buffer, the channel state and the variables
; below, and a stack: while mixFast runs, SS:SP point into it, so the loops
; can reach tables and output with SS while DS and ES hold the samples, and
; none of it takes room in the game's DGROUP. Interrupts that arrive during
; mixing run on that stack (2 KB).
;
; The volume tables already divide by the number of channels per output side,
; so the sum of all channels can never overflow a byte: no 16-bit mix buffer,
; no clipping and no conversion pass. The first pass of an output side
; stores, later passes add. A storing pass uses the biased table (value +
; 80h) for one of its channels, which turns the signed sum into unsigned
; 8-bit output.
;
; Channels are mixed in pairs, so every output byte is written once per two
; channels. Per output sample (16 times unrolled), 9 instructions for two
; channels:
;       mov  bl, es:[si]            ; channel A sample byte (BH = 0)
;       mov  al, ss:[bx+rowA]       ; A * volume
;       mov  bl, [di]               ; channel B sample byte (DS)
;       add  al, ss:[bx+rowB]       ; + B * volume
;       mov  [bp+k], al             ; or add (SS = mixer segment)
;       add  dx, stepFracA          ; 16.16 position steps
;       adc  si, stepIntA
;       add  cx, stepFracB
;       adc  di, stepIntB
; There are no registers left for the volume rows and steps, so they are
; written into the instructions as immediates before the loop runs
; (self-modifying code, fine in real mode: the jump into the patched code
; flushes the prefetch queue). Each variant remembers the values it holds
; and only rewrites those that changed; stereo has one variant per side.
; A single remaining channel takes 5 instructions per sample.
;
; A count that is not a multiple of 16 enters the unrolled block in the
; middle (with the output pointer moved back to match), so there is no slow
; loop for the remainder.
;
; The channel state lives in the C array fastVoice: the position as
; segment:offset (offset < 16 between pieces), the form the loops need, and
; the number of output frames until the sample (or loop) end. That count is
; exact, so a piece of mixing stops right at the end; it is only computed
; again (one division) after the pitch changed or the sample looped. The
; replayer writes fastVoice when a note starts or volume or pitch change.

.8086
        name    mixfast

; struct FastVoice (one per channel)
F_SEG    equ    0       ; position: segment
F_OFF    equ    2       ;   offset (< 16 between pieces)
F_FRAC   equ    4       ;   fraction
F_STF    equ    6       ; step, fraction
F_STI    equ    8       ; step, integer
F_ROW    equ    10      ; unbiased volume table row
F_ENDSEG equ    12      ; loop end (or sample end), normalised
F_ENDOFF equ    14
F_LSEG   equ    16      ; loop start, normalised
F_LOFF   equ    18
F_LLENLO equ    20      ; loop length, 0 = no loop
F_LLENHI equ    22
F_ACTIVE equ    24      ; byte: playing
F_SIDE   equ    25      ; byte: 0 = left, 1 = right
F_VOL    equ    26      ; byte: 0 = silent (only advanced)
F_APPROX equ    27      ; byte: F_NEED is only a lower bound
F_NEED   equ    28      ; frames until the end, 0 = compute again
F_SIZE   equ    30

; struct FastJob
FJ_COUNT  equ   0       ; output frames
FJ_STRIDE equ   2       ; 1 = mono, 2 = stereo
FJ_NUMCH  equ   4       ; channels
FJ_DST    equ   6       ; offset of the first output byte
FJ_BIAS   equ   8       ; biased table - unbiased table (added to a row)
FJ_RSTART equ   10      ; output ring: wraps from FJ_REND to FJ_RSTART
FJ_REND   equ   12

PBSIZE  equ     34      ; bytes per pair body (checked below)
OBSIZE  equ     12      ; bytes per single body

; the mixer segment (offsets checked in mod.cpp)
MS_VOICE  equ   45568   ; FastVoice voice[8]
MS_JOB    equ   45808   ; FastJob job
MS_VARS   equ   45822   ; the variables below (64 bytes)
MS_STKTOP equ   47934   ; end of the stack (2048 bytes)

_fastVoice equ  MS_VOICE
_fastJob   equ  MS_JOB
blocks  equ     MS_VARS+0               ; 16-frame blocks left (incl. partial)
d_side  equ     MS_VARS+2               ; output side
d_store equ     MS_VARS+4               ; 1 = the side's first pass
d_pos   equ     MS_VARS+6               ; output offset of the current piece
d_n     equ     MS_VARS+8               ; frames left in the current pass
d_k     equ     MS_VARS+10              ; frames in the current piece
d_cnt   equ     MS_VARS+12              ; audible voices of the side * 2
d_list  equ     MS_VARS+14              ; their FastVoice offsets (8 words)
d_va    equ     MS_VARS+30              ; voices of the current pair
d_vb    equ     MS_VARS+32
d_pvar  equ     MS_VARS+34              ; patch entry of the pair variant
d_entry equ     MS_VARS+36              ; jump target into the unrolled loop
t_nlo   equ     MS_VARS+38              ; calcNeed: numerator
t_nhi   equ     MS_VARS+40
t_slo   equ     MS_VARS+42              ;   step
t_shi   equ     MS_VARS+44

DGROUP  group   _DATA
_DATA   segment word public 'DATA'
        extrn   _mixSeg:word            ; segment of the mixer segment
_DATA   ends

MIXFAST_TEXT segment byte public 'CODE'
        assume  cs:MIXFAST_TEXT, ds:nothing, es:nothing, ss:nothing

; ---------------------------------------------------------------------------
; Two channels. The 1234h values are placeholders that force 16-bit
; immediates/displacements. Patch offsets: rows +3 (after the ss: prefix,
; opcode and ModRM byte), steps +2 (after opcode and ModRM byte).

PBODY   macro   v, i, disp, store
v&_b&i:
        mov     bl, es:[si]
v&_ra&i:
        mov     al, ss:[bx+1234h]
        mov     bl, [di]
v&_rb&i:
        add     al, ss:[bx+1234h]
if store
        mov     [bp+disp], al
else
        add     [bp+disp], al
endif
v&_fa&i:
        add     dx, 1234h
v&_ia&i:
        adc     si, 1234h
v&_fb&i:
        add     cx, 1234h
v&_ib&i:
        adc     di, 1234h
        endm

PPATCH1 macro   v, tag, i, offs, reg
        mov     word ptr cs:[v&_&tag&i+offs], reg
        endm

; Patch one value into all 16 copies of the body, unless it is unchanged.
PVALUE  macro   v, tag, k, offs, reg
        cmp     reg, word ptr cs:[v&_cache+k*2]
        je      v&_same&k
        mov     word ptr cs:[v&_cache+k*2], reg
        n = 0
        rept    16
        PPATCH1 v, tag, %n, offs, reg
        n = n + 1
        endm
v&_same&k:
        endm

; One complete pair variant: the patch code (AX/BX = rows A/B, CX/DX =
; step A, SI/DI = step B), then the 16-sample block loop. The values
; currently patched in are kept next to the code (they start as the 1234h
; placeholders, so the two always agree).
PVARIANT macro  v, stride, store
v&_patch:
        PVALUE  v, ra, 0, 3, ax
        PVALUE  v, rb, 1, 3, bx
        PVALUE  v, fa, 2, 2, cx
        PVALUE  v, ia, 3, 2, dx
        PVALUE  v, fb, 4, 2, si
        PVALUE  v, ib, 5, 2, di
        mov     ax, offset v&_b0
        mov     bx, stride
        jmp     pair_go
v&_cache dw     6 dup (1234h)
v&_top:
        n = 0
        rept    16
        PBODY   v, %n, %(n*stride), store
        n = n + 1
        endm
        add     bp, 16*stride
        dec     word ptr ss:[blocks]
        jz      v&_out
        jmp     v&_top
v&_out:
        jmp     pair_end
        endm

; Single channel: BX = volume row, CX/DI = step, DX = fraction.
OBODY   macro   v, i, disp, store
v&_b&i:
        mov     al, es:[si]
        db      36h, 0D7h               ; ss: xlat
if store
        mov     [bp+disp], al
else
        add     [bp+disp], al
endif
        add     dx, cx
        adc     si, di
        endm

OVARIANT macro  v, stride, store
v&_top:
        n = 0
        rept    16
        OBODY   v, %n, %(n*stride), store
        n = n + 1
        endm
        add     bp, 16*stride
        dec     word ptr ss:[blocks]
        jz      v&_out
        jmp     v&_top
v&_out:
        jmp     one_end
        endm

; Set 'blocks' and d_entry for d_k frames at d_pos. AX = first body of the
; block, DX = body size, BX = stride. A partial block is entered at body
; 16 - (k mod 16), with the output pointer (returned in BP) moved back by as
; many samples. Uses AX, BX, CX, DX, BP.
setEntry proc   near
        mov     bp, word ptr ss:[d_pos]
        mov     cx, word ptr ss:[d_k]
        push    cx
        shr     cx, 1
        shr     cx, 1
        shr     cx, 1
        shr     cx, 1
        mov     word ptr ss:[blocks], cx
        pop     cx
        and     cx, 15
        jz      se_full
        inc     word ptr ss:[blocks]      ; the partial block
        neg     cx
        add     cx, 16                  ; bodies to skip
        push    ax
        mov     ax, cx
        mul     dx
        pop     dx
        add     ax, dx                  ; entry = block + skip * size
        mov     word ptr ss:[d_entry], ax
        mov     ax, cx
        mul     bx
        sub     bp, ax                  ; output pointer back by skip * stride
        ret
se_full:
        mov     word ptr ss:[d_entry], ax
        ret
setEntry endp

; Entered by jump from the patch code: AX = first body, BX = stride.
pair_go:
        mov     dx, PBSIZE
        call    setEntry
        mov     bx, word ptr ss:[d_vb]
        mov     ds, word ptr ss:[bx+F_SEG]
        mov     di, word ptr ss:[bx+F_OFF]
        mov     cx, word ptr ss:[bx+F_FRAC]
        mov     bx, word ptr ss:[d_va]
        mov     es, word ptr ss:[bx+F_SEG]
        mov     si, word ptr ss:[bx+F_OFF]
        mov     dx, word ptr ss:[bx+F_FRAC]
        xor     bx, bx
        jmp     word ptr ss:[d_entry]

        PVARIANT pm_store,  1, 1
        PVARIANT pm_add,    1, 0
        PVARIANT psl_store, 2, 1
        PVARIANT psl_add,   2, 0
        PVARIANT psr_store, 2, 1
        PVARIANT psr_add,   2, 0

; The loops end here; returns to the caller of the patch code.
pair_end:
        mov     bx, word ptr ss:[d_va]
        mov     word ptr ss:[bx+F_OFF], si
        mov     word ptr ss:[bx+F_FRAC], dx
        mov     bx, word ptr ss:[d_vb]
        mov     word ptr ss:[bx+F_OFF], di
        mov     word ptr ss:[bx+F_FRAC], cx
        push    ss
        pop     ds
        ret

        OVARIANT om_store, 1, 1
        OVARIANT om_add,   1, 0
        OVARIANT os_store, 2, 1
        OVARIANT os_add,   2, 0

one_end:
        mov     bx, word ptr ss:[d_va]
        mov     word ptr ss:[bx+F_OFF], si
        mov     word ptr ss:[bx+F_FRAC], dx
        push    ss
        pop     ds
        ret

; patch entries: [mono, left, right][add, store]
pvTab   dw      pm_add_patch, pm_store_patch
        dw      psl_add_patch, psl_store_patch
        dw      psr_add_patch, psr_store_patch
; single loops: [mono, stereo][add, store]
ovTab   dw      om_add_b0, om_store_b0
        dw      os_add_b0, os_store_b0

; The body sizes must match PBSIZE / OBSIZE (an error here means they don't).
if (pm_store_b1 - pm_store_b0) ne PBSIZE
        .err    <pair body size>
endif
if (psr_add_b1 - psr_add_b0) ne PBSIZE
        .err    <pair body size>
endif
if (om_store_b1 - om_store_b0) ne OBSIZE
        .err    <single body size>
endif
if (os_add_b1 - os_add_b0) ne OBSIZE
        .err    <single body size>
endif

; ===========================================================================
; mixFast: one chunk of fastJob.count frames into the output buffer.
; Channels in pairs per side (the first pass of a side stores), a single
; remaining channel, or silence; silent channels (volume 0) only advance.

        public  _mixFast
_mixFast proc   far
        push    bp
        push    si
        push    di
        push    ds
        push    es
        push    bx
        push    cx
        push    dx
        ; switch to the stack in the mixer segment (SS = DGROUP here)
        mov     ax, word ptr ss:_mixSeg
        mov     bx, ss
        mov     cx, sp
        cli
        mov     ss, ax
        mov     sp, MS_STKTOP
        sti
        push    bx                      ; the caller's stack
        push    cx
        push    ss
        pop     ds                      ; DS = mixer segment while in here
        cld
        mov     word ptr ss:[d_side], 0
mf_side:
        ; ---- collect the voices of this side
        xor     bx, bx
        mov     si, _fastVoice
        mov     cx, word ptr ss:[_fastJob+FJ_NUMCH]
mf_scan:
        cmp     byte ptr [si+F_ACTIVE], 0
        je      mf_next
        cmp     word ptr ss:[_fastJob+FJ_STRIDE], 2
        jne     mf_take
        mov     al, [si+F_SIDE]
        xor     ah, ah
        cmp     ax, word ptr ss:[d_side]
        jne     mf_next
mf_take:
        cmp     byte ptr [si+F_VOL], 0
        jne     mf_audible
        mov     ax, word ptr ss:[_fastJob+FJ_COUNT]
        call    advance
        jmp     mf_next
mf_audible:
        mov     word ptr ss:[d_list][bx], si
        add     bx, 2
mf_next:
        add     si, F_SIZE
        loop    mf_scan
        mov     word ptr ss:[d_cnt], bx

        ; ---- pairs, then a single voice, else silence
        mov     word ptr ss:[d_store], 1
        xor     bx, bx
mf_pairs:
        mov     ax, bx
        add     ax, 2
        cmp     ax, word ptr ss:[d_cnt]
        jae     mf_single
        push    bx
        mov     si, word ptr ss:[d_list][bx]
        mov     di, word ptr ss:[d_list][bx+2]
        call    pairPass
        pop     bx
        mov     word ptr ss:[d_store], 0
        add     bx, 4
        jmp     mf_pairs
mf_single:
        cmp     bx, word ptr ss:[d_cnt]
        jae     mf_silent
        mov     si, word ptr ss:[d_list][bx]
        call    startPass
        call    onePass
        mov     word ptr ss:[d_store], 0
mf_silent:
        cmp     word ptr ss:[d_store], 0
        je      mf_sidedone
        call    startPass
        call    silence
mf_sidedone:
        inc     word ptr ss:[d_side]
        mov     ax, word ptr ss:[d_side]
        cmp     ax, word ptr ss:[_fastJob+FJ_STRIDE]
        jb      mf_side

        pop     cx                      ; back to the caller's stack
        pop     bx
        cli
        mov     ss, bx
        mov     sp, cx
        sti
        pop     dx
        pop     cx
        pop     bx
        pop     es
        pop     ds
        pop     di
        pop     si
        pop     bp
        retf
_mixFast endp

; d_n = all frames, d_pos = first output byte of the side
startPass proc  near
        mov     ax, word ptr ss:[_fastJob+FJ_COUNT]
        mov     word ptr ss:[d_n], ax
        mov     ax, word ptr ss:[_fastJob+FJ_DST]
        add     ax, word ptr ss:[d_side]
        mov     word ptr ss:[d_pos], ax
        ret
startPass endp

; After a piece of d_k frames: move the output position on (wrapping at
; the end of the ring).
nextPiece proc  near
        mov     ax, word ptr ss:[d_k]
        sub     word ptr ss:[d_n], ax
        cmp     word ptr ss:[_fastJob+FJ_STRIDE], 2
        jne     np_one
        shl     ax, 1
np_one:
        add     ax, word ptr ss:[d_pos]
        cmp     ax, word ptr ss:[_fastJob+FJ_REND]
        jb      np_set
        sub     ax, word ptr ss:[_fastJob+FJ_REND]
        add     ax, word ptr ss:[_fastJob+FJ_RSTART]
np_set:
        mov     word ptr ss:[d_pos], ax
        ret
nextPiece endp

; AX = min(AX, frames from d_pos to the end of the ring). Keeps the others.
ringLimit proc  near
        push    dx
        mov     dx, word ptr ss:[_fastJob+FJ_REND]
        sub     dx, word ptr ss:[d_pos]   ; bytes left, >= 1
        cmp     word ptr ss:[_fastJob+FJ_STRIDE], 2
        jne     rl_one
        inc     dx                      ; samples at d_pos, d_pos + 2, ...
        shr     dx, 1
rl_one:
        cmp     ax, dx
        jbe     rl_ret
        mov     ax, dx
rl_ret:
        pop     dx
        ret
ringLimit endp

; Two voices SI and DI over the whole side (d_store, d_side).
pairPass proc   near
        call    startPass
        ; pick the variant: [mono, left, right][add, store]
        xor     bx, bx
        cmp     word ptr ss:[_fastJob+FJ_STRIDE], 2
        jne     pp_kind
        mov     bx, 4
        add     bx, word ptr ss:[d_side]
        add     bx, word ptr ss:[d_side]
        add     bx, word ptr ss:[d_side]
        add     bx, word ptr ss:[d_side]
pp_kind:
        add     bx, word ptr ss:[d_store]
        add     bx, word ptr ss:[d_store]
        mov     ax, word ptr cs:pvTab[bx]
        mov     word ptr ss:[d_pvar], ax
pp_loop:
        cmp     word ptr ss:[d_n], 0
        je      pp_ret
        cmp     byte ptr [si+F_ACTIVE], 0
        je      pp_aend
        cmp     byte ptr [di+F_ACTIVE], 0
        je      pp_bend
        mov     ax, word ptr ss:[d_n]
        call    ringLimit
        call    needMin
        xchg    si, di
        call    needMin
        xchg    si, di
        mov     word ptr ss:[d_k], ax
        mov     word ptr ss:[d_va], si
        mov     word ptr ss:[d_vb], di
        ; patch values
        mov     bx, [di+F_ROW]
        cmp     word ptr ss:[d_store], 0
        je      pp_unbiased
        add     bx, word ptr ss:[_fastJob+FJ_BIAS]
pp_unbiased:
        mov     ax, [si+F_ROW]
        mov     cx, [si+F_STF]
        mov     dx, [si+F_STI]
        mov     bp, di
        mov     si, [bp+F_STF]
        mov     di, [bp+F_STI]
        call    word ptr ss:[d_pvar]      ; patch, mix, back here
        mov     si, word ptr ss:[d_va]
        mov     di, word ptr ss:[d_vb]
        mov     ax, word ptr ss:[d_k]
        call    afterPiece
        xchg    si, di
        call    afterPiece
        xchg    si, di
        call    nextPiece
        jmp     pp_loop
pp_aend:
        mov     si, di                  ; A has ended: B finishes alone
pp_bend:
        call    onePass                 ; (B has ended: A finishes alone)
pp_ret:
        ret
pairPass endp

; One voice SI for the rest of the pass (d_n frames at d_pos); silence after
; its end if this is the side's storing pass.
onePass proc    near
op_loop:
        cmp     word ptr ss:[d_n], 0
        je      op_ret
        cmp     byte ptr [si+F_ACTIVE], 0
        je      op_end
        mov     ax, word ptr ss:[d_n]
        call    ringLimit
        call    needMin
        mov     word ptr ss:[d_k], ax
        mov     word ptr ss:[d_va], si
        ; loop entry: [mono, stereo][add, store]
        xor     bx, bx
        cmp     word ptr ss:[_fastJob+FJ_STRIDE], 2
        jne     op_kind
        mov     bx, 4
op_kind:
        add     bx, word ptr ss:[d_store]
        add     bx, word ptr ss:[d_store]
        mov     ax, word ptr cs:ovTab[bx]
        mov     bx, word ptr ss:[_fastJob+FJ_STRIDE]
        mov     dx, OBSIZE
        call    setEntry
        mov     bx, [si+F_ROW]
        cmp     word ptr ss:[d_store], 0
        je      op_unbiased
        add     bx, word ptr ss:[_fastJob+FJ_BIAS]
op_unbiased:
        mov     cx, [si+F_STF]
        mov     di, [si+F_STI]
        mov     dx, [si+F_FRAC]
        mov     es, [si+F_SEG]
        mov     si, [si+F_OFF]
        call    word ptr ss:[d_entry]     ; mix, back here
        mov     si, word ptr ss:[d_va]
        mov     ax, word ptr ss:[d_k]
        call    afterPiece
        call    nextPiece
        jmp     op_loop
op_end:
        cmp     word ptr ss:[d_store], 0
        je      op_ret
        call    silence
op_ret:
        ret
onePass endp

; Fill d_n frames at d_pos with silence (80h), in pieces up to the end of
; the ring. Leaves d_n = 0.
silence proc    near
        push    cx
        push    di
        push    ss
        pop     es
si_piece:
        mov     ax, word ptr ss:[d_n]
        or      ax, ax
        jz      si_done
        call    ringLimit
        mov     word ptr ss:[d_k], ax
        mov     cx, ax
        mov     di, word ptr ss:[d_pos]
        mov     al, 80h
        cmp     word ptr ss:[_fastJob+FJ_STRIDE], 2
        je      si_stereo
        rep     stosb
        jmp     si_next
si_stereo:
        mov     byte ptr ss:[di], al
        add     di, 2
        loop    si_stereo
si_next:
        call    nextPiece
        jmp     si_piece
si_done:
        pop     di
        pop     cx
        ret
silence endp

; AX = min(AX, frames until voice SI reaches its end). Keeps all other
; registers.
needMin proc    near
        cmp     word ptr [si+F_NEED], 0
        jne     nm_have
        call    calcNeed
nm_have:
        cmp     ax, [si+F_NEED]
        jbe     nm_ret
        mov     ax, [si+F_NEED]
nm_ret:
        ret
needMin endp

; F_NEED of voice SI = frames until it reaches its end: the smallest k with
; k * step >= end - position (counting the fraction). Far from the end, or
; with a tiny step, only a lower bound (F_APPROX = 1). Keeps all registers.
calcNeed proc   near
        push    ax
        push    bx
        push    cx
        push    dx
        push    di
        mov     byte ptr [si+F_APPROX], 1
        mov     cx, [si+F_STI]
        mov     ax, [si+F_ENDSEG]
        sub     ax, [si+F_SEG]
        cmp     ax, 2048
        jae     cn_far                  ; 32 KB or more ahead
        mov     cl, 4
        shl     ax, cl
        add     ax, [si+F_ENDOFF]
        sub     ax, [si+F_OFF]          ; bytes to the end, 1..32767
        mov     cx, ax
        ; N = (remain << 16) - frac + step - 1; need = N / step
        mov     dx, cx
        xor     ax, ax
        sub     ax, [si+F_FRAC]
        sbb     dx, 0
        add     ax, [si+F_STF]
        adc     dx, [si+F_STI]
        sub     ax, 1
        sbb     dx, 0
        cmp     word ptr [si+F_STI], 0
        jne     cn_big
        mov     cx, [si+F_STF]          ; 16-bit step: 32/16 division in two steps
        jcxz    cn_max                  ; step 0: never reaches the end
        mov     di, ax
        mov     ax, dx
        xor     dx, dx
        div     cx
        or      ax, ax
        jnz     cn_max                  ; 65536 frames or more
        mov     ax, di
        div     cx
        jmp     cn_exact
cn_big:
        ; step >= 1.0: shift N and step right until the step fits 16 bits,
        ; divide, then correct the estimate with exact multiplications
        mov     word ptr ss:[t_nlo], ax
        mov     word ptr ss:[t_nhi], dx
        mov     cx, [si+F_STF]
        mov     di, [si+F_STI]
        mov     word ptr ss:[t_slo], cx
        mov     word ptr ss:[t_shi], di
cb_shift:
        shr     di, 1
        rcr     cx, 1
        shr     dx, 1
        rcr     ax, 1
        or      di, di
        jnz     cb_shift
        div     cx                      ; estimate (< 2^15 + 2)
        mov     cx, ax
cb_down:                                ; while q * step > N: q--
        call    mulStep
        cmp     dx, word ptr ss:[t_nhi]
        ja      cb_dec
        jb      cb_up
        cmp     ax, word ptr ss:[t_nlo]
        jbe     cb_up
cb_dec:
        dec     cx
        jmp     cb_down
cb_up:                                  ; while (q + 1) * step <= N: q++
        inc     cx
        call    mulStep
        cmp     dx, word ptr ss:[t_nhi]
        ja      cb_done
        jb      cb_up
        cmp     ax, word ptr ss:[t_nlo]
        jbe     cb_up
cb_done:
        dec     cx
        mov     ax, cx
cn_exact:
        mov     byte ptr [si+F_APPROX], 0
        jmp     cn_set
cn_far:
        ; at least 32752 bytes ahead, step < (stepI + 1): a lower bound is
        ; 32752 / (stepI + 1) frames (>= 511)
        inc     cx
        mov     ax, 32752
        xor     dx, dx
        div     cx
        jmp     cn_set
cn_max:
        mov     ax, 0FFFFh
cn_set:
        mov     [si+F_NEED], ax
        pop     di
        pop     dx
        pop     cx
        pop     bx
        pop     ax
        ret
calcNeed endp

; DX:AX = CX * step (t_shi:t_slo)
mulStep proc    near
        push    bx
        mov     ax, cx
        mul     word ptr ss:[t_slo]
        mov     bx, dx
        push    ax
        mov     ax, cx
        mul     word ptr ss:[t_shi]
        add     bx, ax
        pop     ax
        mov     dx, bx
        pop     bx
        ret
mulStep endp

; Voice SI has moved AX frames: normalise its position (offset < 16), count
; down F_NEED, and at the end wrap into the loop or stop the voice.
; Keeps AX, SI, DI.
afterPiece proc near
        mov     bx, [si+F_OFF]
        mov     dx, bx
        and     dx, 15
        mov     [si+F_OFF], dx
        mov     cl, 4
        shr     bx, cl
        add     [si+F_SEG], bx
        sub     [si+F_NEED], ax
        jnz     ap_ret
        cmp     byte ptr [si+F_APPROX], 0
        jne     ap_ret                  ; only a bound: compute again next time
        ; at (or just past) the end
        mov     bx, [si+F_LLENLO]
        or      bx, [si+F_LLENHI]
        jnz     ap_loop
        mov     byte ptr [si+F_ACTIVE], 0
ap_ret:
        ret
ap_loop:
        push    ax
        ; BX:AX = position - end (DX = offset)
        mov     ax, [si+F_SEG]
        sub     ax, [si+F_ENDSEG]
        mov     bx, ax
        mov     cl, 12
        shr     bx, cl
        mov     cl, 4
        shl     ax, cl
        add     ax, dx
        adc     bx, 0
        sub     ax, [si+F_ENDOFF]
        sbb     bx, 0
ap_mod:                                 ; over %= loop length
        cmp     bx, [si+F_LLENHI]
        jb      ap_set
        ja      ap_sub
        cmp     ax, [si+F_LLENLO]
        jb      ap_set
ap_sub:
        sub     ax, [si+F_LLENLO]
        sbb     bx, [si+F_LLENHI]
        jmp     ap_mod
ap_set:
        ; position = loop start + over
        mov     dx, ax
        and     dx, 15
        add     dx, [si+F_LOFF]         ; 0..30
        mov     cl, 4
        shr     ax, cl
        mov     cl, 12
        shl     bx, cl
        or      ax, bx                  ; over >> 4
        add     ax, [si+F_LSEG]
        mov     bx, dx
        mov     cl, 4
        shr     bx, cl
        add     ax, bx
        and     dx, 15
        mov     [si+F_SEG], ax
        mov     [si+F_OFF], dx
        pop     ax
        ret                             ; F_NEED is 0: computed again
afterPiece endp

; Advance the silent voice SI by AX frames (with end/loop handling).
advance proc    near
        push    bx
        push    cx
        push    dx
        mov     bx, ax
adv_loop:
        or      bx, bx
        jz      adv_ret
        cmp     byte ptr [si+F_ACTIVE], 0
        je      adv_ret
        mov     ax, bx
        call    needMin
        mov     cx, ax                  ; k
        mul     word ptr [si+F_STF]
        add     ax, [si+F_FRAC]
        adc     dx, 0
        mov     [si+F_FRAC], ax
        push    dx                      ; whole samples from the fraction
        mov     ax, cx
        mul     word ptr [si+F_STI]
        pop     dx
        add     ax, dx
        add     [si+F_OFF], ax
        mov     ax, cx
        push    bx
        push    cx
        call    afterPiece
        pop     cx
        pop     bx
        sub     bx, cx
        jmp     adv_loop
adv_ret:
        pop     dx
        pop     cx
        pop     bx
        ret
advance endp

MIXFAST_TEXT ends
        end
