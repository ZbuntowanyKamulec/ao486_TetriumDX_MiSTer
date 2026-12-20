# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
# TLB test registers TR6 / TR7 (i486 manual 10.6), paging off: TLB writes into a given
# way (TR7.PL / REP) and into the replacement way (pseudo-LRU, an invalid way first),
# lookups (hit / miss, V, the D / U / W bit pairs), TR7's LRU bits before the lookup and
# the way, TR6's attribute pairs set from the hit, CR3 write (flush), INVLPG, MOV TR0
# (#UD).  Every TR6 / TR7 value read is logged.  Tetrium's TLB has 256 sets (linear[19:12])
# where the i486's has 8, else the same: entries that differ in bits 15-19 only, operations
# right after a CR3 write (the TLB is cleared set by set), and random operations on 32 pages
# of 4 sets.
.intel_syntax noprefix
.macro desc base, limit, acc, fl
    .word (\limit) & 0xFFFF
    .word (\base) & 0xFFFF
    .byte ((\base) >> 16) & 0xFF
    .byte \acc
    .byte (((\limit) >> 16) & 0x0F) | ((\fl) << 4)
    .byte ((\base) >> 24) & 0xFF
.endm
.macro gate off, sel, acc
    .word \off
    .word \sel
    .byte 0, \acc
    .word 0
.endm
.macro logr r
    mov  ebx, [logp]
    mov  [ebx], \r
    add  dword ptr [logp], 4
.endm
.macro tw lin, attr, pa, ctl       # TLB write: TR7 = pa | ctl, TR6 = lin | attr (C = 0)
    mov  eax, (\pa) | (\ctl)
    mov  tr7, eax
    mov  eax, (\lin) | (\attr)
    mov  tr6, eax
.endm
.macro tl lin, attr                # TLB lookup: TR6 = lin | attr | C, log TR7, TR6
    mov  eax, (\lin) | (\attr) | 1
    mov  tr6, eax
    mov  eax, tr7
    logr eax
    mov  eax, tr6
    logr eax
.endm
V = 0x800
D = 0x400
DN = 0x200
U = 0x100
UN = 0x80
W = 0x40
WN = 0x20
ALL = D | DN | U | UN | W | WN     # lookup: match the bit set or clear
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
    mov  esp, 0xF000
    mov  dword ptr [logp], offset log
    mov  eax, cr3                   # empty TLB
    mov  cr3, eax
    # set 1 (linear bits 14:12 = 1): four entries in given ways, then lookups
    tw   0x00401000, V | D | U | W,       0x12345000, 0x10 | (0 << 2)
    tw   0x00809000, V | U | W,           0x23456800, 0x10 | (2 << 2)    # (PCD)
    tw   0x00C01000, V | D,               0x34567400, 0x10 | (1 << 2)    # (PWT)
    tw   0x01009000, V | W,               0x45678C00, 0x10 | (3 << 2)
    tl   0x00401000, V | ALL
    tl   0x00809000, V | ALL
    tl   0x00C01000, V | ALL
    tl   0x01009000, V | ALL
    tl   0x00401000, V | DN | ALL & ~D  # D must be clear: miss
    tl   0x00C01000, V | D | U | W | WN # U clear required? (U set only): miss
    tl   0x00809000, V | UN | U | W | DN # hit
    tl   0x00401000, ALL                # V clear: miss
    tl   0x00405000, V | ALL            # other set: miss
    # replacement: set 2 empty -> ways 0, 1, 2, 3 in order, then by the LRU bits
    tw   0x00002000, V | D | U | W,       0x00102000, 0
    tw   0x00402000, V | D | U | W,       0x00202000, 0
    tw   0x00802000, V | D | U | W,       0x00302000, 0
    tw   0x00C02000, V | D | U | W,       0x00402000, 0
    tl   0x00402000, V | ALL            # touch way 1
    tw   0x01002000, V | D | U | W,       0x00502000, 0     # victim by LRU
    tl   0x00002000, V | ALL
    tl   0x00402000, V | ALL
    tl   0x00802000, V | ALL
    tl   0x00C02000, V | ALL
    tl   0x01002000, V | ALL
    tw   0x01402000, V | D | U | W,       0x00602000, 0
    tl   0x01402000, V | ALL
    tl   0x00802000, V | ALL
    # an invalid entry written (V = 0) is matched by a V = 0 lookup only
    tw   0x00003000, D | U | W,           0x00703000, 0x10 | (2 << 2)
    tl   0x00003000, V | ALL
    tl   0x00003000, ALL
    # INVLPG drops the entry of its page, CR3 drops all
    mov  eax, 0x00401000
    invlpg [eax]
    tl   0x00401000, V | ALL
    tl   0x00809000, V | ALL
    mov  eax, cr3
    mov  cr3, eax
    tl   0x00809000, V | ALL
    tl   0x01402000, V | ALL
    # bits 15-19 select the set too: no replacement, no match of each other
    .irp b, 0x00001000, 0x00009000, 0x00011000, 0x00021000, 0x00041000, 0x00081000
    tw   \b, V | D | U | W,              0x00800000 + \b, 0
    .endr
    .irp b, 0x00001000, 0x00009000, 0x00011000, 0x00021000, 0x00041000, 0x00081000, 0x00019000
    tl   \b, V | ALL
    .endr
    # INVLPG drops one way of a full set, the next write takes it
    .irp b, 0x00140000, 0x00240000, 0x00340000, 0x00440000
    tw   \b, V | U | W,                  0x00900000 + \b, 0
    .endr
    mov  eax, 0x00240FFF
    invlpg [eax]
    .irp b, 0x00140000, 0x00240000, 0x00340000, 0x00440000
    tl   \b, V | ALL
    .endr
    tw   0x00540000, V | D | W,         0x00A00000, 0
    tl   0x00540000, V | ALL
    tl   0x00240000, ALL                # (the way is taken: not even as an invalid entry)
    # a CR3 write, then at once: lookups of the first and the last set (empty), a write
    .irp b, 0x00100000, 0x001FF000
    tw   \b, V | D | U | W,              0x00B00000, 0
    tl   \b, V | ALL
    .endr
    mov  eax, cr3
    mov  cr3, eax
    tl   0x001FF000, V | ALL
    mov  eax, cr3
    mov  cr3, eax
    tw   0x001FF000, V | W,             0x00C00000, 0
    tl   0x001FF000, V | ALL
    tl   0x00100000, V | ALL
    # random operations: ESI left, EBP the generator, pages (tag 0-7) x (sets 00, 01, 7F, FF)
    mov  esi, 4000
    mov  ebp, 0x1234567
5:  imul ebp, ebp, 1103515245
    add  ebp, 12345
    mov  edx, ebp
    shr  edx, 8
    mov  ecx, edx
    and  ecx, 3
    movzx ebx, byte ptr [sets + ecx]
    shl  ebx, 12
    mov  ecx, edx
    shl  ecx, 18
    and  ecx, 7 << 20
    or   ebx, ecx                   # EBX: the page
    mov  eax, edx
    shr  eax, 5
    and  eax, 15
    cmp  eax, 6
    jb   6f
    cmp  eax, 13
    jb   7f
    je   8f
    cmp  eax, 14
    je   8f
    test edx, 0x600                 # a CR3 write, one in 64
    jnz  9f
    mov  eax, cr3
    mov  cr3, eax
    jmp  9f
8:  invlpg [ebx]
    jmp  9f
6:  imul eax, edx, 0x9E3779B1       # write: random frame, PCD, PWT, way (PL: 1 in 4), D U W
    mov  ecx, edx
    and  ecx, 0x60000
    jz   1f
    and  eax, ~0x10
1:  mov  tr7, eax
    mov  eax, edx
    shr  eax, 4
    and  eax, D | U | W
    or   eax, ebx
    test edx, 0x380000
    jz   1f                         # (V = 0: 1 in 8)
    or   eax, V
1:  mov  tr6, eax
    mov  ecx, tr7
    mov  ecx, tr6
    jmp  9f
7:  lea  eax, [ebx + ALL + V + 1]   # lookup; 3 of 7: of random attributes and V
    test edx, 0x20
    jz   1f
    mov  eax, edx
    shr  eax, 7
    and  eax, ALL | V
    or   eax, ebx
    or   eax, 1
1:  mov  tr6, eax
    mov  ecx, tr7
    mov  eax, tr6
9:  dec  esi
    jnz  5b
    # TR0 does not exist: #UD
    mov  dword ptr [resume], offset 1f
    .byte 0x0F, 0x24, 0xC0          # mov eax, tr0
1:  mov  eax, [logp]
    hlt

hud:
    push eax
    mov  eax, 0x060000
    logr eax
    mov  eax, [resume]
    mov  [esp+4], eax
    pop  eax
    iretd

.align 4
resume: .long 0
logp:   .long 0
sets:   .byte 0x00, 0x01, 0x7F, 0xFF
gdtr:   .word 0x17
        .long 0x10000 + gdt
idtr:   .word 7 * 8 - 1
        .long 0x10000 + idt
.align 8
idt:
    .fill 6, 8, 0
    gate hud, 0x08, 0x8E                   # 6 #UD
.align 8
gdt:
    .quad 0
    desc 0x10000, 0xFFFF, 0x9A, 4          # 08 code32
    desc 0x10000, 0xFFFFF, 0x92, 0xC       # 10 data32
.align 4
log:    .fill 256, 4, 0
