# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
# L2 TLB (tetrium_mmu: 256 sets x 4 ways, block RAM, cleared set by set after a CR3 write) under
# the I-TLB and the D-TLB, with paging on.  2048 linear pages (8 per set) on 256 frames:
#   1 a PTE changed, CR3 written, the page read 0 - 300 cycles later: the new frame, also while
#     its set is not cleared yet
#   2 random loads, stores, read-modify-writes, page-crossing accesses, MOVS between pages and
#     calls into them, PTEs changed (frame, accessed and dirty bits clear) + INVLPG or CR3
#     write, half of the accesses in 4 sets (replacement)
#   3 TR6 / TR7 with paging on: a walked page is found (frame, D, U, W), its D set by a write,
#     the fifth page of a set replaces the first, INVLPG drops one of them, CR3 all, and an
#     entry written through TR6 translates.  The model does not know walked pages: these checks
#     are the test's own (LOCKTRPG: it takes the core's TR6 / TR7 and GS: loads); a wrong value
#     ends in an endless loop.
# lockenv: LOCKTRPG=1 LOCKMAXCYC=2000000
.intel_syntax noprefix
PD   = 0x20000                      # page directory
PT0  = 0x21000                      # 000000-3FFFFF, identity
PT1  = 0x22000                      # 400000-7FFFFF, identity
PTW  = 0x23000                      # 800000-FFFFFF: the window (two tables)
FR   = 0x400000                     # 256 frames
WIN  = 0x800000                     # 2048 pages
V = 0x800
D = 0x400
DN = 0x200
U = 0x100
UN = 0x80
W = 0x40
WN = 0x20
ALL = D | DN | U | UN | W | WN
.macro rnd                          # EBP: the generator, EDX: 24 bits of it
    imul ebp, ebp, 1103515245
    add  ebp, 12345
    mov  edx, ebp
    shr  edx, 8
.endm
.macro page r                       # \r = a window page number from EDX (uses EAX): bit 23: any set, else one of 4
    mov  \r, edx
    and  \r, 0x7FF
    test edx, 0x800000
    jnz  77f
    mov  eax, edx
    shr  eax, 12
    and  eax, 3
    movzx eax, byte ptr cs:[sets + eax]
    and  \r, 0x700
    or   \r, eax
77:
.endm
.macro tlook lin, pl, way           # TR6 lookup of the valid entry of \lin: hit or miss
    mov  eax, (\lin) | ALL | V | 1
    mov  tr6, eax
    mov  ebx, tr7
    mov  ecx, tr6
    mov  eax, ebx
    and  eax, 0x10
    cmp  eax, (\pl) << 4
    jne  bad
.endm
.macro want r, msk, val
    mov  eax, \r
    and  eax, \msk
    cmp  eax, \val
    jne  bad
.endm
.code16
.org 0x100
start:
    cli
    lgdt [gdtr]
    lidt [idtr]
    mov  eax, cr0
    or   al, 1
    mov  cr0, eax
    .byte 0x66, 0xEA
    .long pm32
    .word 0x08
.code32
pm32:
    mov  ax, 0x10
    mov  ds, ax
    mov  es, ax
    mov  ss, ax
    mov  gs, ax
    mov  esp, 0x1F000
    cld
    # page directory, identity tables, the window: page i on frame (i * 37) & 255
    mov  edi, PD
    xor  eax, eax
    mov  ecx, 1024
    rep  stosd
    mov  dword ptr [PD], PT0 + 7
    mov  dword ptr [PD + 4], PT1 + 7
    mov  dword ptr [PD + 8], PTW + 7
    mov  dword ptr [PD + 12], PTW + 0x1000 + 7
    mov  edi, PT0
    mov  eax, 7
    mov  ecx, 2048
1:  stosd
    add  eax, 0x1000
    loop 1b
    xor  ecx, ecx
1:  imul eax, ecx, 37
    and  eax, 255
    shl  eax, 12
    add  eax, FR + 7
    mov  [PTW + ecx*4], eax
    inc  ecx
    cmp  ecx, 2048
    jb   1b
    # frame f: f at 0 and at its end, at 800 MOV EAX, f / RET
    xor  ecx, ecx
1:  mov  edi, ecx
    shl  edi, 12
    add  edi, FR
    mov  [edi], ecx
    mov  [edi + 0xFFC], ecx
    mov  byte ptr [edi + 0x800], 0xB8
    mov  [edi + 0x801], ecx
    mov  byte ptr [edi + 0x805], 0xC3
    inc  ecx
    cmp  ecx, 256
    jb   1b
    mov  eax, PD
    mov  cr3, eax
    mov  eax, cr0
    or   eax, 0x80010000            # PG, WP
    mov  cr0, eax
    jmp  1f
1:
    # ---- 1 stale sets: ESI the page, EDI the delay
    mov  ebp, 0x2468ACE
    mov  esi, 400
10: rnd
    page edi
    mov  ebx, edi
    shl  ebx, 12
    mov  eax, [WIN + ebx]           # (walked: in the L2 TLB and the D-TLB)
    lea  ecx, [ebx + WIN + 0x800 - 0x10000]
    test edx, 1
    jz   1f
    call ecx                        # (the I-TLB)
1:  movzx eax, byte ptr [PTW + edi*4 + 1]
    xor  eax, 0x50                  # another frame
    mov  [PTW + edi*4 + 1], al
    mov  ecx, edx
    shr  ecx, 15
    and  ecx, 127
    mov  eax, cr3
    mov  cr3, eax
    jecxz 3f
2:  dec  ecx
    jnz  2b
3:  test edx, 2
    jz   1f
    lea  ecx, [ebx + WIN + 0x800 - 0x10000]
    call ecx
    add  eax, [WIN + ebx]
    jmp  2f
1:  mov  eax, [WIN + ebx]
    inc  dword ptr [WIN + ebx + 0x100]
2:  dec  esi
    jnz  10b
    # ---- 2 random accesses, PTE changes
    mov  esi, 6000
20: rnd
    page edi
    mov  ebx, edi
    shl  ebx, 12
    add  ebx, WIN
    rnd
    mov  eax, edx
    shr  eax, 4
    and  eax, 31
    jmp  dword ptr cs:[optab + eax*4]
op_ld:
    mov  eax, [ebx]
    jmp  29f
op_st:
    mov  [ebx + 0x104], edx
    jmp  29f
op_rmw:
    add  [ebx + 0x108], edx
    jmp  29f
op_call:
    lea  ecx, [ebx + 0x800 - 0x10000]
    call ecx
    jmp  29f
op_x:                               # crosses into the next page (the last page: not)
    cmp  edi, 2047
    je   29f
    mov  eax, [ebx + 0xFFE]
    jmp  29f
op_xst:
    cmp  edi, 2047
    je   29f
    mov  word ptr [ebx + 0xFFE], 0x5A5A     # (not over the end)
    mov  [ebx + 0x1101], dx
    jmp  29f
op_movs:                            # primary and secondary address
    push esi
    push edi
    mov  ecx, edi
    rnd
    page edi
    shl  edi, 12
    lea  edi, [edi + WIN + 0x200]
    lea  esi, [ebx + 0x100]
    mov  ecx, 3
    rep  movsd
    push dword ptr [ebx + 0x10C]
    pop  dword ptr [edi + 0x10]
    pop  edi
    pop  esi
    jmp  29f
op_inv:                             # another frame, A = D = 0 + INVLPG, then a read or a write
    mov  eax, edx
    and  eax, 0xFF000
    add  eax, FR + 7
    mov  [PTW + edi*4], eax
    invlpg [ebx + 5]
    test edx, 0x200000
    jz   op_ld
    jmp  op_rmw
op_ad:                              # A = D = 0 + INVLPG, a read, then a write (D in the PTE)
    and  byte ptr [PTW + edi*4], 0x9F
    invlpg [ebx]
    mov  eax, [ebx]
    mov  ecx, [PTW + edi*4]
    mov  [ebx + 0x10C], eax
    mov  ecx, [PTW + edi*4]
    jmp  29f
op_cr3:                             # 1 in 4 of these: another frame + CR3 write
    test edx, 0x600000
    jnz  op_ld
    mov  eax, edx
    and  eax, 0xFF000
    add  eax, FR + 7
    mov  [PTW + edi*4], eax
    mov  eax, cr3
    mov  cr3, eax
    test edx, 0x100000
    jz   op_ld
    jmp  op_call
29: dec  esi
    jnz  20b
    # ---- 3 TR6 / TR7 with paging on: set 55 of the window (pages 055, 155 ...)
P0 = WIN + 0x055000
    mov  ecx, 0
1:  mov  eax, ecx                   # pages 055, 155, ... 755 on frames 10-17, A D clear, user, writable
    shl  eax, 12
    add  eax, FR + 0x10000 + 7
    mov  edx, ecx
    shl  edx, 8
    mov  [PTW + 0x55*4 + edx*4], eax
    inc  ecx
    cmp  ecx, 8
    jb   1b
    and  dword ptr [PTW + 0x155*4], ~4      # 155: supervisor
    and  dword ptr [PTW + 0x255*4], ~2      # 255: read-only
    or   dword ptr [PTW + 0x655*4], 0x20    # 655: A set (the model walks, the core does not)
    mov  eax, cr3
    mov  cr3, eax
    tlook P0, 0                             # (right after the CR3 write: waits for the clear)
    mov  eax, [P0]
    tlook P0, 1
    want ebx, 0xFFFFF000, FR + 0x10000      # the frame
    want ecx, 0xFE0, V | DN | U | W
    mov  [P0 + 0x100], eax                  # D: by a walk, in the same way
    tlook P0, 1
    want ebx, 0xFFFFF39C, FR + 0x10000 + 0x10 + 0x180   # way 0, LRU 011 (one way touched)
    want ecx, 0xFE0, V | D | U | W
    mov  eax, [P0 + 0x100000]
    mov  eax, [P0 + 0x200000]
    mov  eax, [P0 + 0x300000]
    tlook P0 + 0x100000, 1
    want ebx, 0xFFFFF01C, FR + 0x11000 + 0x10 + 4
    want ecx, 0xFE0, V | DN | UN | W
    tlook P0 + 0x200000, 1
    want ebx, 0xFFFFF01C, FR + 0x12000 + 0x10 + 8
    want ecx, 0xFE0, V | DN | U | WN
    tlook P0 + 0x300000, 1
    want ebx, 0xFFFFF01C, FR + 0x13000 + 0x10 + 12
    mov  eax, [P0 + 0x400000]               # touched last: 0, 1, 2, 3: replaces way 0
    tlook P0, 0
    tlook P0 + 0x400000, 1
    want ebx, 0xFFFFF01C, FR + 0x14000 + 0x10
    invlpg [P0 + 0x200123]                  # way 2 only
    tlook P0 + 0x200000, 0
    tlook P0 + 0x100000, 1
    tlook P0 + 0x300000, 1
    tlook P0 + 0x400000, 1
    mov  eax, [P0 + 0x500000]               # the invalid way
    tlook P0 + 0x500000, 1
    want ebx, 0xFFFFF01C, FR + 0x15000 + 0x10 + 8
    # an entry written through TR6: page 655 on frame 20 (its PTE: 16)
    mov  eax, FR + 0x20000
    mov  tr7, eax
    mov  eax, (P0 + 0x600000) | V | D | U | W
    mov  tr6, eax
    mov  eax, gs:[P0 + 0x600000]            # (D-TLB miss: the replay finds it)
    want eax, 0xFFFFFFFF, 0x20
    mov  eax, gs:[P0 + 0x600000 + 0x801]
    want eax, 0xFFFFFFFF, 0x20
    invlpg [P0 + 0x600000]
    mov  eax, gs:[P0 + 0x600000]
    want eax, 0xFFFFFFFF, 0x16
    mov  eax, cr3
    mov  cr3, eax
    tlook P0 + 0x600000, 0
    tlook P0 + 0x300000, 0
    tlook P0 + 0x400000, 0
    hlt
bad:
    jmp  bad

.align 4
optab:  .rept 5
        .long op_ld
        .endr
        .rept 4
        .long op_st
        .endr
        .rept 4
        .long op_rmw
        .endr
        .rept 5
        .long op_call
        .endr
        .long op_x, op_x, op_xst
        .rept 4
        .long op_movs
        .endr
        .rept 3
        .long op_inv
        .endr
        .long op_ad, op_ad, op_cr3, op_cr3
sets:   .byte 0x00, 0x01, 0x7F, 0xFF
gdtr:   .word 0x17
        .long 0x10000 + gdt
idtr:   .word 0x0F * 8 - 1
        .long 0x10000 + idt
.align 8
idt:
    .fill 13, 8, 0
    .word bad, 0x08, 0x8E00, 0              # 13 #GP, 14 #PF (not expected)
    .word bad, 0x08, 0x8E00, 0
.align 8
gdt:
    .quad 0
    .word 0xFFFF, 0x0000                    # 08 code32, base 10000, 4 GB
    .byte 0x01, 0x9A, 0xCF, 0x00
    .word 0xFFFF, 0x0000                    # 10 flat data 4 GB
    .byte 0x00, 0x92, 0xCF, 0x00
