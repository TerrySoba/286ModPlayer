; Fast 8-bit MOD mixer for 8086/8088 and 80286 (Open Watcom WASM syntax).
;
; Mixes into an 8-bit unsigned output buffer in DGROUP (stride 1 = mono,
; 2 = stereo). The volume tables (also in DGROUP) already divide by the
; number of channels per output side, so the sum of all channels can never
; overflow a byte: no 16-bit mix buffer, no clipping and no conversion pass.
; The first pass of an output side stores, later passes add. A storing pass
; uses the biased table (value + 80h) for one of its channels, which turns
; the signed sum into unsigned 8-bit output.
;
; mixPair mixes two channels in one pass, so every output byte is written
; once per two channels. Per output sample (8 times unrolled), 9 instructions
; for two channels:
;       mov  bl, es:[si]            ; channel A sample byte (BH = 0)
;       mov  al, ss:[bx+rowA]       ; A * volume
;       mov  bl, [di]               ; channel B sample byte (DS)
;       add  al, ss:[bx+rowB]       ; + B * volume
;       mov  [bp+k], al             ; or add (SS = DGROUP)
;       add  dx, stepFracA          ; 16.16 position steps
;       adc  si, stepIntA
;       add  cx, stepFracB
;       adc  di, stepIntB
; There are no registers left for the volume rows and steps, so they are
; written into the instructions as immediates before the loop runs
; (self-modifying code, fine in real mode: the jump into the patched code
; flushes the prefetch queue). Each variant remembers the values it holds
; and only rewrites those that changed; stereo has one variant per side.
;
; mixOne mixes a single channel (5 instructions per output sample).
;
; Both read their parameters from the C struct mixJob (in DGROUP) and write
; the new sample offsets and fractions back to it.

.8086
        name    mixfast

; struct MixJob, all words
J_STRIDE equ    0       ; 1 = mono, 2 = stereo
J_STORE  equ    2       ; 1 = store, 0 = add
J_COUNT  equ    4       ; output frames
J_DST    equ    6       ; DGROUP offset of the first output byte
J_SEGA   equ    8       ; channel A: sample segment
J_OFFA   equ    10      ;   offset (updated)
J_FRACA  equ    12      ;   fraction (updated)
J_STFA   equ    14      ;   step, fraction
J_STIA   equ    16      ;   step, integer
J_ROWA   equ    18      ;   DGROUP offset of the volume table row
J_SEGB   equ    20      ; channel B, same layout
J_OFFB   equ    22
J_FRACB  equ    24
J_STFB   equ    26
J_STIB   equ    28
J_ROWB   equ    30
J_SIDE   equ    32      ; stereo: 0 = left, 1 = right (picks the variant)

DGROUP  group   _DATA
_DATA   segment word public 'DATA'
        extrn   _mixJob:byte
blocks  dw      0                       ; count / 8
rest    dw      0                       ; count % 8
pairLoop dw     0                       ; entry of the selected pair variant
_DATA   ends

MIXFAST_TEXT segment byte public 'CODE'
        assume  cs:MIXFAST_TEXT, ds:nothing, es:nothing, ss:DGROUP

; ---------------------------------------------------------------------------
; Two channels. The 1234h values are placeholders that force 16-bit
; immediates/displacements. Patch offsets: rows +3 (after the ss: prefix,
; opcode and ModRM byte), steps +2 (after opcode and ModRM byte).

PBODY   macro   v, i, disp, store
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

; Patch one value into all 9 copies of the body, unless it is unchanged.
PVALUE  macro   v, tag, k, offs, reg
        cmp     reg, word ptr ss:[v&_cache+k*2]
        je      v&_same&k
        mov     word ptr ss:[v&_cache+k*2], reg
        n = 0
        rept    9
        PPATCH1 v, tag, %n, offs, reg
        n = n + 1
        endm
v&_same&k:
        endm

; One complete pair variant: the patch code, then 8-sample blocks, then the
; remaining samples one by one.
PVARIANT macro  v, stride, store
_DATA   segment
v&_cache dw     6 dup (0FFFFh)          ; values currently patched in
_DATA   ends
v&_patch:
        PVALUE  v, ra, 0, 3, ax
        PVALUE  v, rb, 1, 3, bx
        PVALUE  v, fa, 2, 2, cx
        PVALUE  v, ia, 3, 2, dx
        PVALUE  v, fb, 4, 2, si
        PVALUE  v, ib, 5, 2, di
        mov     word ptr ss:pairLoop, offset v
        jmp     pair_go
v:
        cmp     word ptr ss:blocks, 0
        je      v&_rest
v&_blk:
        n = 0
        rept    8
        PBODY   v, %n, %(n*stride), store
        n = n + 1
        endm
        add     bp, 8*stride
        dec     word ptr ss:blocks
        jz      v&_rest
        jmp     v&_blk
v&_rest:
        cmp     word ptr ss:rest, 0
        je      v&_done
v&_one:
        PBODY   v, 8, 0, store
        add     bp, stride
        dec     word ptr ss:rest
        jnz     v&_one
v&_done:
        jmp     pair_end
        endm

        public  _mixPair
_mixPair proc   far
        push    bp
        push    si
        push    di
        push    ds
        push    es
        push    bx
        push    cx

        ; patch values: AX row A, BX row B, CX/DX step A, SI/DI step B
        mov     ax, word ptr ss:_mixJob+J_ROWA
        mov     bx, word ptr ss:_mixJob+J_ROWB
        mov     cx, word ptr ss:_mixJob+J_STFA
        mov     dx, word ptr ss:_mixJob+J_STIA
        mov     si, word ptr ss:_mixJob+J_STFB
        mov     di, word ptr ss:_mixJob+J_STIB
        cmp     word ptr ss:_mixJob+J_STRIDE, 2
        je      pair_stereo
        cmp     word ptr ss:_mixJob+J_STORE, 0
        je      pm_add_j
        jmp     pm_store_patch
pm_add_j:
        jmp     pm_add_patch
pair_stereo:
        cmp     word ptr ss:_mixJob+J_SIDE, 0
        jne     pair_right
        cmp     word ptr ss:_mixJob+J_STORE, 0
        je      psl_add_j
        jmp     psl_store_patch
psl_add_j:
        jmp     psl_add_patch
pair_right:
        cmp     word ptr ss:_mixJob+J_STORE, 0
        je      psr_add_j
        jmp     psr_store_patch
psr_add_j:
        jmp     psr_add_patch

pair_go:
        mov     ax, word ptr ss:_mixJob+J_COUNT
        mov     cx, ax
        and     ax, 7
        mov     ss:rest, ax
        shr     cx, 1
        shr     cx, 1
        shr     cx, 1
        mov     ss:blocks, cx

        xor     bx, bx
        mov     bp, word ptr ss:_mixJob+J_DST
        mov     es, word ptr ss:_mixJob+J_SEGA
        mov     si, word ptr ss:_mixJob+J_OFFA
        mov     dx, word ptr ss:_mixJob+J_FRACA
        mov     di, word ptr ss:_mixJob+J_OFFB
        mov     cx, word ptr ss:_mixJob+J_FRACB
        mov     ds, word ptr ss:_mixJob+J_SEGB
        jmp     word ptr ss:pairLoop

        PVARIANT pm_store,  1, 1
        PVARIANT pm_add,    1, 0
        PVARIANT psl_store, 2, 1
        PVARIANT psl_add,   2, 0
        PVARIANT psr_store, 2, 1
        PVARIANT psr_add,   2, 0

pair_end:
        mov     word ptr ss:_mixJob+J_OFFA, si
        mov     word ptr ss:_mixJob+J_FRACA, dx
        mov     word ptr ss:_mixJob+J_OFFB, di
        mov     word ptr ss:_mixJob+J_FRACB, cx
        pop     cx
        pop     bx
        pop     es
        pop     ds
        pop     di
        pop     si
        pop     bp
        retf
_mixPair endp

; ---------------------------------------------------------------------------
; One channel: BX = volume row, CX/DI = step, DX = fraction.

OBODY   macro   disp, store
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
v:
        cmp     word ptr ss:blocks, 0
        je      v&_rest
v&_blk:
        n = 0
        rept    8
        OBODY   %(n*stride), store
        n = n + 1
        endm
        add     bp, 8*stride
        dec     word ptr ss:blocks
        jz      v&_rest
        jmp     v&_blk
v&_rest:
        cmp     word ptr ss:rest, 0
        je      v&_done
v&_one:
        OBODY   0, store
        add     bp, stride
        dec     word ptr ss:rest
        jnz     v&_one
v&_done:
        jmp     one_end
        endm

        public  _mixOne
_mixOne proc    far
        push    bp
        push    si
        push    di
        push    ds
        push    es
        push    bx
        push    cx

        mov     ax, word ptr ss:_mixJob+J_COUNT
        mov     cx, ax
        and     ax, 7
        mov     ss:rest, ax
        shr     cx, 1
        shr     cx, 1
        shr     cx, 1
        mov     ss:blocks, cx

        mov     bp, word ptr ss:_mixJob+J_DST
        mov     es, word ptr ss:_mixJob+J_SEGA
        mov     si, word ptr ss:_mixJob+J_OFFA
        mov     dx, word ptr ss:_mixJob+J_FRACA
        mov     cx, word ptr ss:_mixJob+J_STFA
        mov     di, word ptr ss:_mixJob+J_STIA
        mov     bx, word ptr ss:_mixJob+J_ROWA

        cmp     word ptr ss:_mixJob+J_STRIDE, 2
        je      one_stereo
        cmp     word ptr ss:_mixJob+J_STORE, 0
        je      om_add_j
        jmp     om_store
om_add_j:
        jmp     om_add
one_stereo:
        cmp     word ptr ss:_mixJob+J_STORE, 0
        je      os_add_j
        jmp     os_store
os_add_j:
        jmp     os_add

        OVARIANT om_store, 1, 1
        OVARIANT om_add,   1, 0
        OVARIANT os_store, 2, 1
        OVARIANT os_add,   2, 0

one_end:
        mov     word ptr ss:_mixJob+J_OFFA, si
        mov     word ptr ss:_mixJob+J_FRACA, dx
        pop     cx
        pop     bx
        pop     es
        pop     ds
        pop     di
        pop     si
        pop     bp
        retf
_mixOne endp

MIXFAST_TEXT ends
        end
