#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
"""Random self-modifying programs for tests/smc.sh (GNU as source on stdout).
usage: smcgen.py fill|x87|line <seed>
  fill  stores into the next code line while it is being filled, then that line runs (x87: also
        with x87 stores)
  line  several stores into different 8-byte blocks of a line that is fetched already (the jump to it
        is predicted: the programs loop, with the D-cache emptied and other values in each pass)"""
import random, sys


def gen_fill(r, fpu):
    o=['.intel_syntax noprefix','.code16','.org 0x100','start: xor si,si','fninit' if fpu else 'nop','jmp blk0','.balign 128']
    N=200
    delays=['nop','inc di','imul bx,bx,3','mov bp,[sc]','add word ptr [sc],1','xchg dx,[sc+2]','cwd','lea bx,[bx+di]']
    for i in range(N):
        o.append(f'.balign 128'); o.append(f'blk{i}:')
        o.append(f'mov bx,{r.randrange(65536)}'); o.append(f'mov eax,{r.randrange(1<<32)}')
        for _ in range(r.choice([0,0,2,5,9,14,20])): o.append(r.choice(delays) if r.random()<.5 else 'nop')
        k=r.random(); t=f'tgt{i}'; p=r.choice([0,0,1,2,3])
        for _ in range(r.choice([1,1,2])):
            c=r.randrange(7 if fpu else 6)
            o.append([f'mov [{t}_i],ax',f'mov byte ptr [{t}_i+1],bl',f'mov [{t}_j],eax',f'mov [{t}_j+1],bx',f'add [{t}_i],bx',f'mov dword ptr [{t}_e-2],0x{r.choice([0x9047,0x4790,0x4f4f,0xc78b,0x4747,0x904f]):04x}9090',
                      f'fild word ptr [sc]\n fistp word ptr [{t}_i]'][c])
            for _ in range(r.choice([0,0,1,3])): o.append(r.choice(delays))
        if r.random()<.5:
            o.append(f'jmp short {t}' if r.random()<.5 else f'jmp {t}'); o.append('nop\n nop\n .balign 128,0x90')
        else:
            for _ in range(r.choice([0,3,10,25])): o.append('nop')
            o.append(f'nop\n nop\n .balign 128,0x90')        # falls through into the line being patched
        o.append(f'{t}_e:');
        for _ in range(r.choice([2,2,4,30])): o.append('nop')
        # (tgt = the line's start: {t}_e - 2 crosses into it)
        o.append(f'.set {t},{t}_e')
        o+= ['.byte 0xB9',f'{t}_i: .word {r.randrange(65536)}','add si,cx','.byte 0x66,0xBA',f'{t}_j: .long {r.randrange(1<<32)}','add si,dx',f'jmp blk{i+1}']
    o+=['.balign 128',f'blk{N}:','mov [res],si','hlt','res: .word 0','.balign 16','sc: .word 5,7,9,11']
    return o


def gen_line(r, N=100):
    o=['.intel_syntax noprefix','.code16','.org 0x100','start: xor si,si','top: jmp blk0']
    delays=['nop','inc di','imul bx,bx,3','mov bp,[sc]','add word ptr [sc],1','xchg dx,[sc+2]','cwd','lea bx,[bx+di]','mul dx']
    for i in range(N):
        t=f'tgt{i}'
        o+=['.balign 128',f'blk{i}:',f'mov bx,{r.randrange(65536)}',f'mov eax,{r.randrange(1<<32)}',f'mov dx,{r.randrange(65536)}','add bx,[cnt]','add ax,[cnt]','sub dx,[cnt]']   # (other values each pass)
        for _ in range(r.choice([0,0,3,8,12])): o.append(r.choice(delays) if r.random()<.4 else 'nop')
        for _ in range(r.choice([2,3,3,4,5])):
            k=r.choice([0,0,1,1,2,3]); o.append(r.choice([f'mov [{t}_{k}],ax',f'mov [{t}_{k}],bx',f'add [{t}_{k}],bx',f'mov byte ptr [{t}_{k}+1],dl',f'xor [{t}_{k}],dx']))
            for _ in range(r.choice([0,0,0,1,2,5])): o.append(r.choice(delays))
        o.append(f'jmp short {t}' if r.random()<.6 else f'jmp {t}')
        o.append('.balign 128,0x90'); o.append(f'{t}:')
        for k in range(4):            # one patched immediate per 8-byte block (4 blocks in order)
            o+=['.balign 8,0x90']+['.byte 0xB9',f'{t}_{k}: .word {r.randrange(65536)}','add si,cx']
        o.append(f'jmp blk{i+1}')
    o+=['.balign 128',f'blk{N}:','mov [res],si','push ds','push si','mov ax,0x3000','mov ds,ax','xor si,si','mov cx,0x3fff','rep lodsd','pop si','pop ds','dec word ptr [cnt]','jnz top','hlt','res: .word 0','cnt: .word 4','.balign 16','sc: .word 5,7,9,11']
    return o


kind, r = sys.argv[1], random.Random(int(sys.argv[2]))
print('\n'.join(gen_line(r) if kind == 'line' else gen_fill(r, kind == 'x87')))
