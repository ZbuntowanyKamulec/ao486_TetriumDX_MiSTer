# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
# extended memory, lines that share a partial tag in the caches: both L1 caches select the data
# way from 8 hashed tag bits (address 19:12 ^ 27:20), which the ways of a set keep distinct, so such lines
# replace each other.  42 pages of 1-15 MB with 3 hash values: random loads, stores, read-modify-writes,
# loads at a line's end and over it and calls to code in them (rewritten at times), without paging, then with
# paging and two linear addresses per page.
.intel_syntax noprefix
.macro desc base, limit, acc, fl
    .word (\limit) & 0xFFFF
    .word (\base) & 0xFFFF
    .byte ((\base) >> 16) & 0xFF
    .byte \acc
    .byte (((\limit) >> 16) & 0x0F) | ((\fl) << 4)
    .byte ((\base) >> 24) & 0xFF
.endm
.code16
.org 0x100
start:
    cli
    lgdt [gdtr]
    mov  eax, cr0
    or   al, 1
    mov  cr0, eax
    .byte 0x66, 0xEA
    .long pm32 + 0x10000
    .word 0x18
.code32
pm32:                               # flat code (base 0)
    mov  ax, 0x10
    mov  ds, ax
    mov  ss, ax
    mov  esp, 0xF000
    mov  ax, 0x20
    mov  es, ax
    cld
    # the pages: dwords at 0-FF, code at 800, 880, 8FD (over the line end at 900)
    xor  ebx, ebx
1:  call page
    mov  edi, edx
    mov  ecx, 64
2:  lea  eax, [edi + edi * 2 + 0x1234567]
    stosd
    loop 2b
    mov  byte ptr es:[edx + 0x800], 0xB8          # mov eax, imm32; ret
    lea  eax, [edx + 0x5A000001]
    mov  es:[edx + 0x801], eax
    mov  byte ptr es:[edx + 0x805], 0xC3
    mov  byte ptr es:[edx + 0x880], 0x05          # add eax, imm32; ret
    lea  eax, [edx + 0x33000002]
    mov  es:[edx + 0x881], eax
    mov  byte ptr es:[edx + 0x885], 0xC3
    mov  byte ptr es:[edx + 0x8FD], 0x35          # xor eax, imm32; ret
    lea  eax, [edx + 0x17000003]
    mov  es:[edx + 0x8FE], eax
    mov  byte ptr es:[edx + 0x902], 0xC3
    inc  ebx
    cmp  ebx, 42
    jb   1b
    mov  ebp, 0x2545F491
    xor  esi, esi
    mov  dword ptr [alias], 0
    call run
    # paging: page directory 20000, tables 21000-24FFF (0-16 MB), also at 16-32 MB
    mov  edi, 0x20000
    mov  ecx, 1024
    xor  eax, eax
    rep  stosd
    mov  eax, 0x21007
    xor  ecx, ecx
3:  mov  es:[0x20000 + ecx * 4], eax
    mov  es:[0x20010 + ecx * 4], eax
    add  eax, 0x1000
    inc  ecx
    cmp  ecx, 4
    jb   3b
    mov  edi, 0x21000
    mov  eax, 7
    mov  ecx, 4096
4:  stosd
    add  eax, 0x1000
    loop 4b
    mov  eax, 0x20000
    mov  cr3, eax
    mov  eax, cr0
    or   eax, 0x80000000
    mov  cr0, eax
    jmp  5f
5:  mov  dword ptr [alias], 0x1000000
    call run
    hlt

# edx = the address of page ebx (0-41): MB h = 1 + ebx mod 14, page number (h ^ hash[ebx / 14]) within it
page:
    push eax
    push ecx
    mov  eax, ebx
    xor  edx, edx
    mov  ecx, 14
    div  ecx
    inc  edx
    movzx eax, byte ptr [hash + eax]
    xor  eax, edx
    shl  edx, 20
    shl  eax, 12
    or   edx, eax
    pop  ecx
    pop  eax
    ret

run:
    mov  ecx, 4000
1:  push ecx
    imul ebp, ebp, 1103515245
    add  ebp, 12345
    mov  eax, ebp
    shr  eax, 16
    and  eax, 0x3FF
    xor  edx, edx
    mov  ecx, 42
    div  ecx
    mov  ebx, edx
    call page
    test ebp, 0x4000000
    jz   2f
    or   edx, [alias]
2:  mov  ecx, ebp
    shr  ecx, 8
    and  ecx, 0xFC
    mov  eax, ebp
    shr  eax, 28
    jmp  cs:[eax * 4 + tab + 0x10000]
o0: add  esi, es:[edx + ecx]
    jmp  9f
o1: mov  es:[edx + ecx], esi
    jmp  9f
o2: add  es:[edx + ecx], ebp
    xor  esi, es:[edx + ecx]
    jmp  9f
o3: add  esi, es:[edx + 0x7E]
    jmp  9f
o4: mov  al, es:[edx + ecx + 1]
    mov  es:[edx + 0x81], al
    add  esi, es:[edx + 0x80]
    jmp  9f
o5: lea  ecx, [edx + 0x800]
    call ecx
    add  esi, eax
    jmp  9f
o6: lea  ecx, [edx + 0x880]
    call ecx
    add  esi, eax
    jmp  9f
o7: lea  ecx, [edx + 0x8FD]
    call ecx
    add  esi, eax
    jmp  9f
o8: mov  es:[edx + 0x801], esi
    lea  ecx, [edx + 0x800]
    call ecx
    xor  esi, eax
    rol  esi, 3
    jmp  9f
o9: mov  es:[edx + 0x881], bp
    add  esi, es:[edx + 0x880]
    jmp  9f
oA: mov  eax, ebp                   # word and byte loads at the end of a line: the bytes past them
    mov  ax, es:[edx + 0x7E]        # are in the next one, which need not be in the cache
    add  esi, eax
    movzx eax, word ptr es:[edx + 0x7E]
    xor  esi, es:[edx + eax]
    jmp  9f
oB: movzx eax, byte ptr es:[edx + 0x7D]
    add  esi, es:[edx + eax]
    add  si, es:[edx + 0x7E]
    ror  esi, 5
    sub  bp, es:[edx + 0x7E]
    adc  esi, ebp
9:  pop  ecx
    dec  ecx
    jnz  1b
    ret

.align 4
tab:    .long o0 + 0x10000, o1 + 0x10000, o2 + 0x10000, o3 + 0x10000
        .long o4 + 0x10000, o5 + 0x10000, o6 + 0x10000, o7 + 0x10000
        .long o8 + 0x10000, o9 + 0x10000, o0 + 0x10000, oA + 0x10000
        .long oB + 0x10000, o7 + 0x10000, oA + 0x10000, oB + 0x10000
alias:  .long 0
hash:   .byte 0x40, 0x41, 0x9A
.align 4
gdtr:   .word 0x27
        .long gdt + 0x10000
.align 8
gdt:
    .quad 0
    desc 0x10000, 0xFFFF, 0x9A, 4          # 08 code32
    desc 0x10000, 0xFFFFF, 0x92, 0xC       # 10 data32
    desc 0, 0xFFFFF, 0x9A, 0xC             # 18 flat code32
    desc 0, 0xFFFFF, 0x92, 0xC             # 20 flat data
