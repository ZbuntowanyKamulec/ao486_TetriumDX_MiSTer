// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 ZbuntowanyKamulec
// Tetrium decode stage (D)
//  * 4-entry shift-register queue of 8-byte fetch blocks: the head blocks are
//    always registers q[0], q[1], ... (no read-pointer mux)
//  * instruction length from the per-byte predecode stored in the I-cache
//    (tetrium_pdec.svh: mode independent; the operand / address size selects),
//    everything else in the BRAM microcode ROM indexed by page / opcode
//    (+mod3, +reg for group opcodes; protected mode and I/O with the permission check
//    have sequences of their own: pm_ent / io_ent)
//  * the instruction pointer is not tracked here: every block carries the IP of its
//    first byte, so the IP of the current byte is block_ip + offset (the code segment
//    base need not be a multiple of 8)
//  * prefixes (segment, 66, 67, LOCK, REP) and the 0F escape are consumed one
//    per cycle; a prefix / escape right after an instruction is consumed together
//    with it (skip: caught with the instruction in front, its state kept in sk_*);
//    the instruction proper is opcode, modrm, SIB, displacement, immediate: 1 to
//    11 bytes, over up to three blocks
//  * microsequencer: multi-uop instructions loop on the ROM 'next' field
//  * two stages: D1 finds instruction boundaries (queue, prefixes, length,
//    prediction checks) and catches the instruction in the instruction register
//    (IR: byte window, length fields, prefix state, IPs); D2 decodes the fields,
//    the A-stage selects and the dispatch address from IR and issues to A1.
//    D1 keeps going while A1 sequences a multi-uop instruction.
`ifndef UCODE_FILE
`define UCODE_FILE "ucode_rom.hex"
`endif
import tetrium_pkg::*;
module tetrium_decode #(
    parameter bit HAS_FPU = 1'b0       // x87: ESC dispatches to the FPU sequences (see below)
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        cs_d,          // default operand / address size of the code segment (1 = 32 bit)
    input  logic        pm,            // protected mode (CR0.PE, not V86): protected-mode dispatch (pm_ent)
    input  logic        fpnm,          // CR0.EM or TS: ESC takes the #NM entry (D8-DF) even with an FPU
    input  logic        iochk,         // I/O instructions check the permission bitmap (CPL > IOPL, V86)
    // block queue from fetch
    input  logic        q_push,
    input  logic [63:0] q_data,
    input  logic [95:0] q_pd,      // per-byte predecode from the I-cache (pdec), 12 bits / byte
    input  logic [2:0]  q_s,
    input  logic [2:0]  q_e,
    input  logic        q_pt,
    input  logic [31:0] q_ptgt,
    input  logic [31:0] q_ip,
    input  logic [3:0]  q_bid,
    output logic        q_full,
    // front-end flush (registered by the core)
    input  logic        flush_front,   // clear queue
    input  logic        kill_a,        // uop in A (and sequence) is killed
    // inject a microcode sequence (interrupt / exception entry, E micro-jump): entry id,
    // instruction context (immediate: the vector; restart IP, next IP, operand size)
    input  logic        inject,
    input  logic [4:0]  inject_id,
    input  logic [31:0] inject_imm,
    input  logic [31:0] inject_ips,
    input  logic [31:0] inject_ipn,
    input  logic        inject_os32,
    input  logic [7:0]  inject_op,
    input  logic        inject_int,    // interrupt / exception delivery (not an instruction)
    input  logic        inject_ecv,    // the delivery pushes an error code
    input  logic [4:0]  inject_cnt,    // micro-loop count
    output logic        c_ecv,
    // A stage handshake
    input  logic        hold_a,        // (agu's copy for the A registers / ROM)
    input  logic        hold_a_l,      // (agu's copy for D1: IR capture, position / prefix state)
    input  logic        a_repkill,     // A kills a REP iteration (CX==0)
    output logic        a_valid,
    output logic        a_vld_eff,
    output logic        a_last,        // uop in A ends the instruction
    output logic [AF_BITS-1:0] a_af,
    output logic [45:0] a_sel,         // predecoded A-stage operand selects (tetrium_asel.svh)
    output logic [UW_BITS-1:0] a_uw,
`ifdef UCOV
    output logic [ROM_AW-1:0] a_upc,  // ROM address of a_uw (microcode coverage, testbench)
`endif
    // instruction context for A
    output logic [7:0]  c_op,
    output logic        c_pg,          // 0F page opcode
    output logic [7:0]  c_modrm,
    output logic [31:0] c_disp,
    output logic [31:0] c_imm_o,
    output logic [31:0] c_ip_start,    // first prefix
    output logic [31:0] c_ip_nx,       // IP of the next instruction
    output logic [1:0]  c_rep,         // [1]=present [0]=F3
    output logic        c_os32,        // operand size 32
    output logic        c_as32,        // address size 32
    output logic        c_lock,
    output logic        c_ud,          // invalid form (bad LOCK, reserved modrm.reg): raises #UD
    output logic [2:0]  c_sreg,
    output logic        c_pt,
    output logic [31:0] c_ptgt,
    output logic [3:0]  c_bid,         // predictor snapshot id of the block holding the last byte
    output logic        c_inj,
    output logic [5:0]  c_srdm,        // segment registers read as E operands (interlocked in A)
    // a bad prediction (a predicted-taken end inside the instruction or on a prefix): no uop, A
    // refetches from c_ip_start and drops the BTB entry of the byte before c_ip_nx (block c_bid)
    output logic        a_bad,
    output logic        q_empty,
    output logic        d_starve       // nothing to issue: no instruction caught or complete in the queue
);
  // effective-address selects and segment of the instruction in progress (the A selects of
  // its later uops are decoded from them)
  logic        c_sovr_v;
  logic [2:0]  c_sovr;
  logic [3:0]  c_eab;          // base register {valid, number}
  logic [4:0]  c_eai;          // index register {AL, valid, number}
  logic [1:0]  c_eas;          // index scale
  logic        c_dss;          // default segment SS (else DS)
`include "ucode_class.svh"
`include "ucode_disp.svh"
`include "tetrium_asel.svh"
`include "tetrium_pdec.svh"


  // ------------------------------------------------------------ block queue (shift register)
  logic [63:0] qd   [4];
  logic [2:0]  qs   [4];
  logic [2:0]  qe   [4];
  logic        qpt  [4];
  logic [3:0]  hbid;         // predictor snapshot id of q[0] (fetch numbers the blocks in sequence)
  logic [8*PDW-1:0] qpd [4]; // per-byte predecode
  logic [2:0]  cnt;
  assign q_full  = (cnt == 3'd4);
  assign q_empty = (cnt == 3'd0);

  // eoff: position of the next byte to decode, relative to q[0]: {block, offset}.
  // Block 1: q[0] is consumed: it is shifted out this cycle (pop comes straight from the
  // register) while decoding continues in q[1].  Block 2 (big): pop only.
  // As long as the block is not there yet, the offset follows q_s, the start offset of the
  // block fetch pushes next (0, or where a predicted / redirected branch lands); so a flush
  // only has to empty the queue.
  (* max_fanout = 24 *) logic [4:0]  eoff;
  wire         big   = eoff[4];
  wire         cb    = eoff[3];                 // current block 0/1
  wire  [2:0]  off   = eoff[2:0];
  wire         pop   = (cb || big) && (cnt != 3'd0);
  wire         blkv  = cb ? (cnt >= 3'd2) : (cnt != 3'd0);   // block cb present
  wire         hv    = blkv && !big;
  wire         nbv   = cb ? (cnt >= 3'd3) : (cnt >= 3'd2);   // next block present
  wire         n2v   = cb ? (cnt == 3'd4) : (cnt >= 3'd3);   // the one after it
  wire  [2:0]  cb_e  = cb ? qe[1]  : qe[0];
  wire         cb_pt = cb ? qpt[1] : qpt[0];
  // after a predicted-taken branch: the start of the block after the one it ends in
  wire  [2:0]  nb_s  = !nbv ? q_s : cb ? qs[2] : qs[1];
  wire  [2:0]  n2_s  = !n2v ? q_s : cb ? qs[3] : qs[2];
  wire  [4:0]  n_eoff_t = cb_pt ? {2'b01, nb_s} : {2'b10, n2_s};
  // nothing consumed
  wire         posv  = big ? (cnt >= 3'd3) : blkv;
  wire  [4:0]  n_eoff_p = {1'b0, big && (cnt != 3'd0), posv ? off : q_s};

  // D1: 12-byte window starting at eoff (11 caught in IR; byte 11: a skipped prefix)
  // (a two-stage shifter: 4-byte steps, then bytes; one 4:1 multiplexer = one 6-input LUT each)
  logic [7:0] fw [12];
  always_comb begin
    logic [255:0] four;
    logic [119:0] fwa;
    four = {qd[3], qd[2], qd[1], qd[0]};
    case (eoff[3:2])
      2'd0:    fwa = four[0   +: 120];
      2'd1:    fwa = four[32  +: 120];
      2'd2:    fwa = four[64  +: 120];
      default: fwa = four[96  +: 120];
    endcase
    for (int k = 0; k < 12; k++)
      case (eoff[1:0])
        2'd0:    fw[k] = fwa[k*8      +: 8];
        2'd1:    fw[k] = fwa[k*8 + 8  +: 8];
        2'd2:    fw[k] = fwa[k*8 + 16 +: 8];
        default: fw[k] = fwa[k*8 + 24 +: 8];
      endcase
  end
  wire [7:0] f0 = fw[0];

  // ------------------------------------------------------------ prefix state
  // pr_*: registers; the prefixes of an instruction issued in the previous cycle (iss_q, also
  // set by a flush) are dropped one cycle late, so the issue decision does not reach the prefix
  // registers.  pfx_*: the effective prefix state.
  // skq / sk_b: a prefix byte consumed in the previous cycle together with the
  // instruction (or prefix) in front of it (younger than the pr_* state)
  // Prefix / escape bytes are kept as 5 of their bits {6, 4, 3, 1, 0}, which tell them apart:
  //   26 2E 36 3E = 0ss10, 64 / 65 = 1000g, 66 = 10010, 67 = 10011, F0 = 11000, F2 / F3 = 1101r, 0F = 00111
  function automatic logic [4:0] pcode(input logic [7:0] b); pcode = {b[6], b[4], b[3], b[1], b[0]}; endfunction
  function automatic logic pc66(input logic [4:0] c); pc66 = c[4] && !c[3] && c[1] && !c[0]; endfunction
  function automatic logic pc67(input logic [4:0] c); pc67 = c[4] && !c[3] && c[1] &&  c[0]; endfunction
  function automatic logic pc0f(input logic [4:0] c); pc0f = !c[4] && c[0];                   endfunction
  function automatic logic pcsg(input logic [4:0] c); pcsg = c[4] ? (!c[3] && !c[1]) : !c[0]; endfunction
  function automatic logic [2:0] pcsr(input logic [4:0] c); pcsr = c[4] ? {2'b10, c[0]} : {1'b0, c[3:2]}; endfunction
  function automatic logic pclk(input logic [4:0] c); pclk = c[4] && c[3] && !c[1];           endfunction
  function automatic logic pcrp(input logic [4:0] c); pcrp = c[4] && c[3] &&  c[1];           endfunction
  logic        pr_sv, pr_os, pr_as, pr_lock, pr_0f, iss_q, fl_q, skq;
  logic [1:0]  pr_rep;
  logic [2:0]  pr_s;
  logic [4:0]  sk_b;
  logic [4:0]  pr_n;                                 // prefix / escape bytes consumed so far
  wire         pfx_sv   = (pr_sv   && !iss_q) || (skq && pcsg(sk_b));
  wire         pfx_os   = (pr_os   && !iss_q) || (skq && pc66(sk_b));
  wire         pfx_as   = (pr_as   && !iss_q) || (skq && pc67(sk_b));
  wire         pfx_lock = (pr_lock && !iss_q) || (skq && pclk(sk_b));
  wire [1:0]   pfx_rep  = (skq && pcrp(sk_b)) ? {1'b1, sk_b[0]} : pr_rep & {2{!iss_q}};
  wire [2:0]   pfx_s    = (skq && pcsg(sk_b)) ? pcsr(sk_b) : pr_s;
  wire [4:0]   pfx_n    = (pr_n & {5{!iss_q}}) + 5'(skq);
  wire         pg1  = pr_0f;                   // the byte at eoff is the second byte of a 0F opcode
  // effective sizes: eo_* = CS.D ^ pfx_* kept in registers (CS.D changes only with a flush;
  // the idle cycles after it reload them)
  (* max_fanout = 12 *) logic eo_os, eo_as;
  wire         os1  = eo_os;
  wire         as1  = eo_as;

  // ------------------------------------------------------------ length
  // The length of an instruction starting at each of the 16 positions of q[0..1] is prepared
  // in parallel from the stored predecode of its bytes p, p + 1, p + 2 (registers and the
  // prefix state only); eoff just selects one.  It is kept as
  //   len = 1 + la + lb + 4 * (l4d + l4i)
  // la: modrm + SIB + displacement mod 4 (0..3: 16-bit addressing has no SIB, 32-bit addressing no
  // 2-byte displacement; 0 without a modrm byte), l4d: a 4-byte displacement, lb + 4 * l4i: the
  // immediate.  So nothing is added here, and a table is selected by three 4:1 shifts (lsel).
  typedef struct packed {
    logic       praw;     // prefix / escape byte (any page)
    logic [1:0] la, lb;
    logic       l4d, l4i;
    logic [2:0] immc;
  } lf_t;
  lf_t lfp [16];
  always_comb begin
    logic [24*PDW-1:0] three;
    logic [191:0]      thrd;
    three = {qpd[2], qpd[1], qpd[0]};
    thrd  = {qd[2], qd[1], qd[0]};
    for (int p = 0; p < 16; p++) begin
      logic [PDW-1:0] a0, a1;
      logic [7:0] b1, b2;                           // modrm and SIB candidates
      logic       m, ob, d5;
      logic [2:0] ic, im;
      a0 = three[p*PDW +: PDW];
      a1 = three[(p+1)*PDW +: PDW];
      ob = thrd[p*8];                               // opcode bit 0 (group 3: ib / iz)
      b1 = thrd[(p+1)*8 +: 8];
      b2 = thrd[(p+2)*8 +: 8];
      m  = pg1 ? a0[6] : a0[2];
      ic = pg1 ? ((a0[8:7] == 2'd1) ? 3'd1 : (a0[8:7] == 2'd2) ? 3'd3 : 3'd0) : a0[5:3];
      d5 = (b1[7:6] == 2'd0) && a1[9] && (b2[2:0] == 3'd5);       // SIB base 5 with mod 0
      case (ic)
        3'd1: im = 3'd1;
        3'd2: im = 3'd2;
        3'd3: im = os1 ? 3'd4 : 3'd2;
        3'd4: im = os1 ? 3'd6 : 3'd4;
        3'd5: im = as1 ? 3'd4 : 3'd2;
        3'd6: im = 3'd3;
        3'd7: im = (b1[5:4] != 2'b00) ? 3'd0 : !ob ? 3'd1 : os1 ? 3'd4 : 3'd2;
        default: im = 3'd0;
      endcase
      lfp[p].praw = a0[0] || a0[1];
      lfp[p].la   = !m ? 2'd0 : as1 ? 2'd1 + 2'(a1[9]) + 2'(b1[7:6] == 2'd1)
                              : (b1[7:6] == 2'd1) ? 2'd2 : a1[10] ? 2'd3 : 2'd1;
      lfp[p].l4d  = m && as1 && (a1[11] || d5);
      lfp[p].lb   = im[1:0];
      lfp[p].l4i  = im[2];
      lfp[p].immc = ic;
    end
  end
  lf_t       lf;
  assign     lf      = lfp[eoff[3:0]];
  wire       f1s     = (fw[1][7:6] != 2'd3) && (fw[1][2:0] == 3'd4);   // a modrm byte with a SIB byte (32-bit addressing)
  wire       l_pfx   = lf.praw && !pg1;          // prefix or escape: consumed alone
  wire       l_esc   = l_pfx && pc0f(pcode(f0));
  // one past the last byte, relative to block cb, without / with a skipped prefix
  wire [3:0] en_a    = {1'b0, off} + {2'd0, lf.la};
  wire [3:0] en_b    = en_a + {2'd0, lf.lb} + 4'd1, en_b1 = en_a + {2'd0, lf.lb} + 4'd2;     // (at most 14 / 15)
  wire [1:0] l4      = {lf.l4d && lf.l4i, lf.l4d ^ lf.l4i};
  wire [4:0] iend    = {{1'b0, en_b[3:2]}  + {1'b0, l4}, en_b[1:0]};
  wire [4:0] iend1   = {{1'b0, en_b1[3:2]} + {1'b0, l4}, en_b1[1:0]};

  // ------------------------------------------------------------ instruction register (D1 -> D2)
  logic        ir_v;
  logic [7:0]  wb [11];
  logic        ir_m, ir_d4, ir_sibp;
  logic [2:0]  ir_immc, ir_ipos;
  logic        pg, os32, as32, i_sv, i_lock;
  logic [2:0]  i_s;
  logic [1:0]  i_rep;
  logic [3:0]  ir_b0;          // its first byte's block (the opcode's, not a prefix's)
  logic [5:0]  ir_soff;        // first prefix / opcode byte relative to that block (signed)
  logic [4:0]  ir_iend;        // one past the last byte, relative to that block
  logic        ir_bad;         // not an instruction: a bad prediction (see a_bad)
  logic        ir_pt;
  wire [7:0] w0 = wb[0], w1 = wb[1], w2 = wb[2];

  // ------------------------------------------------------------ D2: fields of the instruction in IR
  wire [1:0] mod  = w1[7:6];
  wire [2:0] rm   = w1[2:0];
  wire       mod3 = (mod == 2'd3);
  // (computed from the bytes; only the registered copies are used downstream)
  // (modrm / immediate class / SIB / displacement size from the stored predecode)
  wire        has_modrm = ir_m;
  wire [2:0]  immc      = ir_immc;
  logic       imm_sext, imm_rel;
  always_comb begin
    imm_sext  = 1'b0; imm_rel = 1'b0;
    if (!pg)
      casez (w0)
        8'h6A, 8'h6B, 8'h83, 8'hEB, 8'b0111_????, 8'b1110_00??: imm_sext = 1'b1;
        8'hE8, 8'hE9: imm_rel = 1'b1;
        default: ;
      endcase
    else imm_rel = (w0[7:4] == 4'h8);
  end
  wire        sibp   = ir_sibp;
  // The displacement field starts behind the modrm / SIB byte; without a modrm byte it is a far
  // pointer's offset or a moffs (byte 1) or ENTER's level (byte 3).  The immediate starts at
  // ir_ipos (a far pointer's selector: behind its offset; ENTER's frame size: byte 1).
  wire [1:0] dpos = ir_m ? {1'b1, ir_sibp} : (immc == 3'd6) ? 2'd3 : 2'd1;
  wire [2:0] ipos = ir_ipos;
  logic [31:0] dw, iw;       // 4 bytes at the displacement / immediate position
  always_comb begin
    for (int k = 0; k < 4; k++) begin
      dw[k*8 +: 8] = (dpos == 2'd1) ? wb[1 + k] : (dpos == 2'd2) ? wb[2 + k] : wb[3 + k];
      iw[k*8 +: 8] = wb[4'({1'b0, ipos} + 4'(k))];             // (ipos + k <= 10)
    end
  end
  logic [31:0] disp, imm;
  // the immediate register: data input only (a sign-extension set / zero reset
  // inferred on the late immediate-select path costs the S/R pin setup)
  (* extract_reset = "no" *) logic [31:0] c_imm;
  assign c_imm_o = c_imm;
  // displacement field: size 4 / 2 bytes, 1 (sign-extended disp8, or ENTER's level), 0
  logic dz4, dz2, dzs, dz1;
  always_comb begin
    dz4 = ir_m ? ir_d4 : (immc == 3'd4) ? os32 : (immc == 3'd5) ? as32 : 1'b0;
    dz2 = dz4 || (ir_m ? (!as32 && mod != 2'd1 && ir_ipos == 3'd4) : (immc == 3'd4 || immc == 3'd5));
    dzs = ir_m && (mod == 2'd1);
    dz1 = dz2 || dzs || (!ir_m && immc == 3'd6);
    disp[7:0]   = dw[7:0] & {8{dz1}};
    disp[15:8]  = dz2 ? dw[15:8]  : {8{dzs && dw[7]}};
    disp[31:16] = dz4 ? dw[31:16] : {16{dzs && as32 && dw[7]}};
  end
  // immediate field: immediate, far pointer selector, ENTER frame size
  logic iz4, iz2, iss, iz1;
  always_comb begin
    iz4 = os32 && ((immc == 3'd3) || (immc == 3'd7 && w0[0]));
    iz2 = (immc == 3'd2) || (immc == 3'd3) || (immc == 3'd4) || (immc == 3'd6) || (immc == 3'd7 && w0[0]);
    iz1 = iz2 || (immc == 3'd1) || (immc == 3'd7);
    iss = (immc == 3'd1) ? (imm_sext && iw[7]) : (immc == 3'd3) && imm_rel && iw[15];
    imm[7:0]   = iw[7:0] & {8{iz1}};
    imm[15:8]  = iz2 ? iw[15:8]  : {8{iss}};
    imm[31:16] = iz4 ? iw[31:16] : {16{iss}};
  end
  // EA base / index / scale / default segment (register numbers; a_sel decodes them last)
  logic [3:0] eab;                             // {valid, number}
  logic [4:0] eai;                             // {AL (XLAT), valid, number}
  logic [1:0] eas;
  logic       dss;
  always_comb begin
    logic ea, b5;
    ea  = has_modrm && !mod3;
    eas = (ea && sibp) ? w2[7:6] : 2'd0;
    b5  = sibp ? (w2[2:0] == 3'd5) : (rm == 3'd5);              // base 5: none with mod 0
    if (!has_modrm)          begin eab = {w0[6], 3'd3}; eai = {w0[6], 4'd0}; end   // XLAT (D7); none for a moffs (A0-A3)
    else if (mod3)           begin eab = {1'b1, rm};   eai = 5'd0; end   // the r/m register (selector of a DSCR uop)
    else if (!as32) begin
      eab = {!(rm == 3'd4 || rm == 3'd5 || (rm == 3'd6 && mod == 2'd0)), (rm == 3'd2 || rm == 3'd3 || rm == 3'd6) ? 3'd5 : 3'd3};
      eai = {1'b0, !(rm == 3'd6 || rm == 3'd7), 2'b11, rm[0]};
    end else begin
      eab = {!(b5 && mod == 2'd0), sibp ? w2[2:0] : rm};
      eai = {1'b0, sibp && (w2[5:3] != 3'd4), w2[5:3]};
    end
    dss = ea && (!as32 ? (rm == 3'd2 || rm == 3'd3 || (rm == 3'd6 && mod != 2'd0))
                       : ((sibp && w2[2:0] == 3'd4) || (b5 && mod != 2'd0)));
  end
  // invalid forms that the microcode dispatch does not see
  logic lock_ok, ud;
  always_comb begin
    logic [2:0] rg;
    rg = w1[5:3];
    // LOCK: only on the memory-destination forms of these
    lock_ok = 1'b0;
    if (has_modrm && !mod3) begin
      if (!pg)
        casez (w0)
          8'b00??_?00?: lock_ok = (w0[5:3] != 3'd7);                     // ADD OR ADC SBB AND SUB XOR r/m,r
          8'h80, 8'h81, 8'h82, 8'h83: lock_ok = (rg != 3'd7);
          8'h86, 8'h87: lock_ok = 1'b1;                                  // XCHG
          8'hF6, 8'hF7: lock_ok = (rg == 3'd2) || (rg == 3'd3);          // NOT NEG
          8'hFE, 8'hFF: lock_ok = (rg == 3'd0) || (rg == 3'd1);          // INC DEC
          default: ;
        endcase
      else
        case (w0)
          8'hAB, 8'hB3, 8'hBB, 8'hB0, 8'hB1, 8'hC0, 8'hC1: lock_ok = 1'b1;   // BTS BTR BTC CMPXCHG XADD
          8'hBA: lock_ok = (rg >= 3'd5);
          default: ;
        endcase
    end
    ud = i_lock && !lock_ok;
    // MOV to / from CR1, CR4-CR7
    if (pg && (w0 == 8'h20 || w0 == 8'h22) && !(rg == 3'd0 || rg == 3'd2 || rg == 3'd3)) ud = 1'b1;
    if (!pg)
      case (w0)
        8'h8C: ud = ud || (rg > 3'd5);
        8'h8E: ud = ud || (rg > 3'd5) || (rg == 3'd1);                   // no MOV CS
        8'h8F, 8'hC6, 8'hC7: ud = ud || (rg != 3'd0);
        default: ;
      endcase
  end
  logic [2:0] sreg;
  always_comb begin
    if (!pg) begin
      case (w0)
        8'h8C, 8'h8E: sreg = w1[5:3];
        8'hC4:        sreg = 3'd0;
        8'hC5:        sreg = 3'd3;
        default:      sreg = {1'b0, w0[4:3]};
      endcase
      // (x87 ESC: the memory operand's segment, kept as FDS)
      if (HAS_FPU && (w0[7:3] == 5'b11011)) sreg = i_sv ? i_s : dss ? 3'd2 : 3'd3;
    end else
      case (w0)
        8'hB2:        sreg = 3'd2;
        8'hA8, 8'hA9, 8'hB5: sreg = 3'd5;
        default:      sreg = 3'd4;                       // A0 A1 B4
      endcase
  end
  // dispatch: ROM address and first-uop A fields from the dispatch table (M10K), read at the
  // IR capture by {pm, page, opcode, mod3}; group opcodes by {1, 01, group, reg, mod3} in the
  // undefined 0F 40-7F range (a real 0F 40-7F reads 0F 3F: the same #UD entry)
  // (cs_d and pm change only through serializing instructions: a refetch follows)
  logic [DISP_W-1:0] dtab;
  // (I/O instructions at CPL > IOPL / in V86: the sequence with the bitmap check)
  wire [ROM_AW+AF_BITS:0] ioe = io_ent(w0);
  wire              iov   = iochk && !pg && ioe[ROM_AW+AF_BITS];
  wire [ROM_AW-1:0] didx  = iov ? ioe[ROM_AW+AF_BITS-1:AF_BITS] : dtab[DISP_W-1 -: ROM_AW];
  wire [AF_BITS-1:0] af1  = iov ? ioe[AF_BITS-1:0] : disp_af(dtab);
  wire ir_issue;
`ifdef SIM
  // reference: the opcode-class / group / protected-mode tables
  wire        grp  = pg ? (w0 == 8'h00 || w0 == 8'h01 || w0 == 8'hBA) : (w0[7:4] == 4'hF && w0[2:1] == 2'b11);
  wire [2:0]  gsel = pg ? ((w0 == 8'h00) ? 3'd4 : (w0 == 8'h01) ? 3'd5 : 3'd6) : {1'b0, w0[3], w0[0]};
  // (x87: the page-1 opcode and mod3 bit the decoder dispatches an ESC at, see esc1)
  wire        esc  = HAS_FPU && !pg && (w0[7:3] == 5'b11011) && !fpnm;
  wire        pgx  = pg || esc;
  // (a real 0F 38 / 40-7F / E0-FF dispatches to 0F 3F)
  wire        ud4x = pg && (w0[7:6] == 2'b01 || w0[7:5] == 3'b111 || w0 == 8'h38);
  wire [7:0]  w0x  = esc ? (mod3 ? 8'h38 : {3'b111, w0[2:0], w1[5:4]}) : ud4x ? 8'h3F : w0;
  wire        m3x  = !esc ? mod3 : mod3 ? ((w0[2:0] == 3'd7) && (w1 == 8'hE0)) : w1[3];
  wire [10:0] didx0 = grp ? 11'(GROUP_BASE) | 11'({gsel, w1[5:3], mod3}) : {1'b0, pgx, w0x, m3x};
  wire [ROM_AW+AF_BITS:0] pme = grp ? pm_ent_g({gsel, w1[5:3], mod3}) : pm_ent_n({pgx, w0x, m3x});
  wire              pmv   = pm && pme[ROM_AW+AF_BITS];
  wire [ROM_AW-1:0] didx_r = iov ? ioe[ROM_AW+AF_BITS-1:AF_BITS] : pmv ? pme[ROM_AW+AF_BITS-1:AF_BITS] : ROM_AW'(didx0);
  wire [AF_BITS-1:0] af1r = grp ? grp_af({gsel, w1[5:3], mod3}) :
                            pgx ? class0f_af(opclass0f(w0x), m3x) : class_af(opclass(w0), mod3);
  wire [AF_BITS-1:0] af1_r = iov ? ioe[AF_BITS-1:0] : pmv ? pme[AF_BITS-1:0] : af1r;
  always_ff @(posedge clk)
    if (!rst && ir_issue && !ir_bad && !kill_a && ((didx != didx_r && !(ud4x && didx == ROM_AW'({1'b0, 1'b1, 8'h3F, mod3}))) || af1 != af1_r))
      $fatal(1, "decode: dispatch table %h %h differs from the tables %h %h (op %h %h pg %0d pm %0d)",
             didx, af1, didx_r, af1_r, w0, w1, pg, pm);
`endif


  // ------------------------------------------------------------ block data by id
  // The IP and the predicted target of each block are kept by its id (fetch's 16-entry snapshot
  // ring: an id is not reused while its block is in the queue or IR) and read for IR in D2
  wire  [4:0]  ir_last = ir_iend - 5'd1;
  wire  [3:0]  ir_bid  = ir_b0 + {2'd0, ir_last[4:3]};       // block of the last byte
  logic [31:0] ir_bip, bpt_rd;
  tetrium_lutram #(.AW(4), .DW(32), .NR(1)) u_bip (.clk(clk), .clr(1'b0), .we(q_push),
      .waddr(q_bid), .wdata(q_ip), .raddr(ir_b0), .rdata(ir_bip));
  tetrium_lutram #(.AW(4), .DW(32), .NR(1)) u_bpt (.clk(clk), .clr(1'b0), .we(q_push),
      .waddr(q_bid), .wdata(q_ptgt), .raddr(ir_bid), .rdata(bpt_rd));
  wire  [31:0] st_ip = ir_bip + {{26{ir_soff[5]}}, ir_soff};
  wire  [31:0] nx_ip = ir_bip + {27'd0, ir_iend};

  // ------------------------------------------------------------ issue logic
  // Flags of every byte r (0..18, relative to the current block c = eoff[3]), from registers:
  // g_ok the bytes up to it are there and in sequence, with no predicted-taken end before it (the
  // third block: none up to it, no branch is that long); g_pt it is a predicted-taken end;
  // g_sk it is a prefix / escape that can be consumed with the instruction in front of it.
  // eoff selects one per length k = 1..11 (the instruction's last byte, the byte after it), the
  // length fields then select the instruction's.
  logic [11:1] k_ok, k_pt, k_sk;
  always_comb begin
    logic [18:0] g_ok [2], g_pt [2], g_sk [2];
    logic [8:1]  g_s1 [2];
    for (int c = 0; c < 2; c++) begin
      logic a1v, a2v;
      a1v = !qpt[c] && ((c == 0) ? (cnt >= 3'd2) : (cnt >= 3'd3));
      a2v = a1v && !qpt[c+1] && ((c == 0) ? (cnt >= 3'd3) : (cnt == 3'd4));
      for (int r = 0; r <= 18; r++) begin
        logic le, eq, lt, px;
        le = 3'(r) <= qe[c + r/8];
        eq = qpt[c + r/8] && (3'(r) == qe[c + r/8]);
        lt = !qpt[c + r/8] || (3'(r) < qe[c + r/8]);
        px = qpd[c + r/8][(r%8)*PDW] || qpd[c + r/8][(r%8)*PDW + 1];
        g_ok[c][r] = (r < 8) ? le : (r < 16) ? (a1v && le) : (a2v && lt);
        g_pt[c][r] = (r < 8) ? eq : (r < 16) ? (a1v && eq) : 1'b0;
        g_sk[c][r] = px && ((r < 8) ? (le && !eq) : (r < 16) ? (a1v && le && !eq) : (a2v && lt));
      end
    end
    // g_s1: the same for an instruction of length 1, i.e. behind byte r - 1: not behind an escape (consumed
    // alone, the byte after it is the opcode)
    for (int c = 0; c < 2; c++)
      for (int r = 1; r <= 8; r++)
        g_s1[c][r] = g_sk[c][r] && !qpd[c][(r-1)*PDW + 1];
    // (shifted like the window bytes: {c, off[2]}, then off[1:0])
    begin
      logic [14:0] ao, ap, as;
      logic [3:0]  a1;
      for (int j = 0; j < 4; j++)
        case (eoff[3:2])
          2'd0:    a1[j] = g_s1[0][1 + j];
          2'd1:    a1[j] = g_s1[0][5 + j];
          2'd2:    a1[j] = g_s1[1][1 + j];
          default: a1[j] = g_s1[1][5 + j];
        endcase
      for (int j = 0; j < 15; j++) begin
        logic [4:0] j4;
        j4 = 5'(j) + 5'd4;
        case (eoff[3:2])
          2'd0:    begin ao[j] = g_ok[0][j]; ap[j] = g_pt[0][j]; as[j] = g_sk[0][j]; end
          2'd1:    begin ao[j] = g_ok[0][j4]; ap[j] = g_pt[0][j4]; as[j] = g_sk[0][j4]; end
          2'd2:    begin ao[j] = g_ok[1][j]; ap[j] = g_pt[1][j]; as[j] = g_sk[1][j]; end
          default: begin ao[j] = g_ok[1][j4]; ap[j] = g_pt[1][j4]; as[j] = g_sk[1][j4]; end
        endcase
      end
      for (int k = 1; k <= 11; k++) begin
        k_ok[k] = ao[4'(k - 1) + {2'd0, eoff[1:0]}];
        k_pt[k] = ap[4'(k - 1) + {2'd0, eoff[1:0]}];
        k_sk[k] = as[4'(k)     + {2'd0, eoff[1:0]}];
      end
      k_sk[1] = a1[eoff[1:0]];
    end
  end
  wire       l_ok, pt_end, l_sk;      // all its bytes are there, no bad prediction; it ends at a predicted-taken
                                      // branch; the byte after it goes with it
  wire [4:0] n_skb;                   // that byte
  logic [14:0] k_pc [5];
  always_comb
    for (int j = 0; j < 5; j++) begin
      logic [4:0] pc;
      k_pc[j] = '0;
      for (int k = 1; k <= 11; k++) begin pc = pcode(fw[k]); k_pc[j][k-1] = pc[j]; end
    end
  tetrium_lsel u_lok (.v({4'd0, k_ok}), .d4(lf.l4d), .i4(lf.l4i), .la(lf.la), .lb(lf.lb), .y(l_ok));
  tetrium_lsel u_lpt (.v({4'd0, k_pt}), .d4(lf.l4d), .i4(lf.l4i), .la(lf.la), .lb(lf.lb), .y(pt_end));
  tetrium_lsel u_lsk (.v({4'd0, k_sk}), .d4(lf.l4d), .i4(lf.l4i), .la(lf.la), .lb(lf.lb), .y(l_sk));
  genvar gp;
  generate
  for (gp = 0; gp < 5; gp = gp + 1) begin : g_pc
    tetrium_lsel u_l (.v(k_pc[gp]), .d4(lf.l4d), .i4(lf.l4i), .la(lf.la), .lb(lf.lb), .y(n_skb[gp]));
  end
  endgenerate
  // a predicted-taken end inside the instruction (its bytes after it never come), or on a
  // prefix / escape byte (consumed on their own, so it can't be a branch).  Nothing is consumed,
  // the state stays: bad_q puts a marker into IR
  wire       bpfx   = cb_pt && (off == cb_e) && lf.praw;
  wire       nb_pt  = cb ? qpt[2] : qpt[1];
  wire       n2_pt  = cb ? qpt[3] : qpt[2];
  wire       bad    = hv && (cb_pt || (nbv && (nb_pt || (n2v && n2_pt)))) && (!l_ok || bpfx);
  logic      bad_q;
  wire [4:0] badpos = cb_pt ? {2'd0, cb_e} : nb_pt ? {2'd1, cb ? qe[2] : qe[1]} : {2'd2, cb ? qe[3] : qe[2]};

  // sequencer state from the uop currently in A
  // micro-loop (ENTER level): a uop with 'lp' continues at next + 1 (a uop without
  // A-stage fields) when the count register is zero, else the count is decremented
  logic [4:0] ucnt;
  wire        lpx  = a_uw[UW_LP_L] && (ucnt == 5'd0);
  wire [ROM_AW-1:0] uw_next = {a_uw[UW_NEXT_L+1 +: UW_NEXT_W-1], a_uw[UW_NEXT_L] | lpx};
  wire [AF_BITS-1:0] uw_na = lpx ? '0 : a_uw[AF_BITS-1:0];   // na_* fields are the low bits
  logic  a_bad_r;
  assign a_bad     = a_bad_r && !kill_a;
  assign a_vld_eff = a_valid && !kill_a;
  // (a REP whose count ran out ends the sequence early (a_repkill, late): the next uop is still
  // selected, without its valid bit, so the instruction behind it comes one cycle later)
  wire   seq_more  = a_valid && !a_af[AF_ISLAST_L] && !(a_af[AF_ENDNR_L] && !c_rep[1]);
  assign a_last    = !(seq_more && !a_repkill && !kill_a);

  // D2 issues IR to A1 when A does not hold; D1 catches the next instruction in
  // IR when IR is free or issuing (both outcomes of hold_a formed, hold_a selects).
  // (a flush empties the queue and IR whatever D1 does in its cycle)
  wire ir_go_nh = ir_v && !seq_more;
  assign ir_issue = ir_go_nh && !hold_a_l;
  wire use_pfx  = hv && l_pfx && !bpfx;
  wire capok    = hv && !l_pfx && !bpfx && l_ok;
  wire cap_nh   = capok && (!ir_v || ir_go_nh);
  wire cap_h    = capok && !ir_v;
  wire cap      = hold_a_l ? cap_h : cap_nh;
  wire ir_den   = hold_a_l ? !ir_v : (!ir_v || ir_go_nh);   // IR may take a new instruction
  // (registered: nothing could be consumed last cycle and nothing could change since:
  // no push, no queue / position movement of its own; the core's drain detection only)
  logic d_stq;
  always_ff @(posedge clk)
    d_stq <= !rst && !flush_front && !use_pfx && !q_push && !big;
  // (!capok of last cycle = !iss_q (= cap registered) whenever IR is empty now: with IR
  //  empty or issuing last cycle cap was capok; capok, the deepest D1 term, stays out)
  assign d_starve = d_stq && !iss_q && !bad_q && !ir_v && !a_valid && !a_bad;
`ifdef SIM
  always_ff @(posedge clk) if (!rst) begin
    if (inject && !(flush_front && kill_a)) $fatal(1, "decode: inject without a flush");
    if (flush_front != kill_a) $fatal(1, "decode: flush without a kill");
    // the flags against the direct form: length, end of the sequence, predicted ends
    if (hv) begin
      logic [4:0] lim; logic [4:0] lst; logic w_ok, w_pt, w_bad;
      lst = iend - 5'd1;
      lim = !((cb_pt) || (cb ? qe[1] : qe[0]) != 3'd7) && nbv ? (!nb_pt && n2v ? {2'd2, n2_pt ? (cb ? qe[3] : qe[2]) : 3'd7} : {2'd1, cb ? qe[2] : qe[1]}) : {2'd0, cb_e};
      w_pt  = (cb_pt && lst == {2'd0, cb_e}) || (!cb_pt && nbv && nb_pt && lst == lim);
      w_bad = (cb_pt && lst > lim) || (!cb_pt && nbv && nb_pt && lst > lim) || (!cb_pt && nbv && !nb_pt && n2v && n2_pt && lst >= lim);
      w_ok  = (lst <= lim) && !w_bad;
      if (l_ok != w_ok || pt_end != w_pt || (bad != (w_bad || bpfx)))
        $fatal(1, "decode: flags differ ok %b/%b pt %b/%b bad %b/%b (eoff %0d iend %0d cnt %0d)", l_ok, w_ok, pt_end, w_pt, bad, w_bad || bpfx, eoff, iend, cnt);
      if (lf.praw != (f0 == 8'h26 || f0 == 8'h2E || f0 == 8'h36 || f0 == 8'h3E || f0 == 8'h64 || f0 == 8'h65 ||
                      f0 == 8'h66 || f0 == 8'h67 || f0 == 8'hF0 || f0 == 8'hF2 || f0 == 8'hF3 || f0 == 8'h0F))
        $fatal(1, "decode: predecode prefix flag differs (%02x)", f0);
    end
    if (eoff[4:3] == 2'd3 && cnt != 0) $fatal(1, "decode: position %0d", eoff);
  end
`endif

  // ROM
  logic [ROM_AW-1:0] rom_addr;
  logic       rom_en;
  wire [ROM_AW+AF_BITS-1:0] ient = inj_ent(inject_id);
  wire [AF_BITS-1:0] inj_af = ient[AF_BITS-1:0];
  always_comb begin
    if (inject)        rom_addr = ient[ROM_AW+AF_BITS-1:AF_BITS];
    else if (seq_more) rom_addr = uw_next;
    else               rom_addr = didx;
  end
  assign rom_en = inject || !hold_a;
  tetrium_rom #(.AW(ROM_AW), .DW(UW_BITS), .FILE(`UCODE_FILE)) u_rom (
      .clk(clk), .re(rom_en), .addr(rom_addr), .q(a_uw));
`ifdef UCOV
  always_ff @(posedge clk) if (rom_en) a_upc <= rom_addr;
`endif

  // ------------------------------------------------------------ queue
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && (cnt > 3'd4 || (pop && cnt == 3'd0) || (q_push && cnt == 3'd4 && !pop && !flush_front)))
      $fatal(1, "decode: block queue count %0d (push %0d pop %0d)", cnt, q_push, pop);
`endif
  wire [2:0] wpos = cnt - {2'd0, pop};
  always_ff @(posedge clk) begin
    if (rst || flush_front) cnt <= '0;
    else                    cnt <= cnt + {2'd0, q_push} - {2'd0, pop};
    if (wpos == 3'd0) hbid <= q_bid;
    else if (pop)     hbid <= hbid + 4'd1;
    for (int i = 0; i < 4; i++) begin
      if (wpos == 3'(i)) begin      // first free slot: written every cycle, counted only on push
        qd[i] <= q_data; qs[i] <= q_s; qe[i] <= q_e; qpt[i] <= q_pt; qpd[i] <= q_pd;
      end else if (pop && i < 3) begin
        qd[i] <= qd[i+1]; qs[i] <= qs[i+1]; qe[i] <= qe[i+1]; qpt[i] <= qpt[i+1]; qpd[i] <= qpd[i+1];
      end
    end
  end

`ifdef SIM
  // the blocks' ids are consecutive
  logic [3:0] qbid_c [4];
  always_ff @(posedge clk) begin
    for (int i = 0; i < 4; i++)
      if (wpos == 3'(i)) qbid_c[i] <= q_bid; else if (pop && i < 3) qbid_c[i] <= qbid_c[i+1];
    if (!rst) for (int i = 0; i < 4; i++)
      if (3'(i) < cnt && qbid_c[i] != hbid + 4'(i)) $fatal(1, "decode: block ids are not consecutive");
  end
`endif
  // ------------------------------------------------------------ A-stage selects, encoded
  // tetrium_asel.svh's asel / aexsel with register and segment numbers in place of one-hot
  // vectors: the sources are selected first, one decoder at the end (asel1)
  typedef struct packed {
    logic dm; logic [1:0] sc; logic [2:0] areg; logic asub, aex;
    logic sv; logic [3:0] s;                       // segment select 0-8
    logic [AS_DW-1:0] d;
    logic il, iv; logic [2:0] i;                   // index: AL, register
    logic bv; logic [2:0] b;                       // base
  } ase_t;
  function automatic ase_t asele(input logic [AF_BITS-1:0] af, input logic [3:0] ea_b, input logic [4:0] ea_i,
                                 input logic [1:0] ea_s, input logic sovr_v, input logic [2:0] sovr, input logic dsv);
    ase_t r;
    logic [4:0] am;
    logic ea;
    am = af[AF_AMODE_L +: AF_AMODE_W];
    r = '0;
    ea = (am == AM_EA) || (am == AM_EA2) || (am == AM_EA3) || (am == AM_EAC);
    r.sc = ea ? ea_s : 2'd0;
    r.bv = (ea || am == AM_DSCR) ? ea_b[3] : (am == AM_POP || am == AM_POPN || am == AM_SI || am == AM_DI);
    r.b  = (am == AM_POP || am == AM_POPN) ? 3'd4 : (am == AM_SI) ? 3'd6 : (am == AM_DI) ? 3'd7 : ea_b[2:0];
    r.iv = ea && ea_i[3]; r.il = ea && ea_i[4]; r.i = ea_i[2:0];
    r.d[0]  = (am == AM_EA) || (am == AM_EAC);
    r.d[1]  = (am == AM_EA2); r.d[11] = (am == AM_EA3);
    r.d[2]  = (am == AM_VEC); r.d[3]  = (am == AM_VEC2);
    r.d[8]  = (am == AM_TA) || (am == AM_TAH) || (am == AM_DSCR) || (am == AM_DSCT) || (am == AM_TSS) || (am == AM_LIN) || (am == AM_TSSA);
    r.d[9]  = (am == AM_DSCI); r.d[10] = (am == AM_IDT);
    r.dm = (am == AM_DSCR) || (am == AM_DSCT);
    r.sv = (am != AM_NONE) && (am != AM_LIN);
    case (am)
      AM_TAS, AM_POP, AM_POPN:      r.s = 4'd2;
      AM_DI:                        r.s = 4'd0;
      AM_DSCR, AM_DSCT, AM_DSCI:    r.s = 4'd6;
      AM_VEC, AM_VEC2, AM_IDT:      r.s = 4'd7;
      AM_TSS, AM_TSSA:              r.s = 4'd8;
      default:                      r.s = sovr_v ? {1'b0, sovr} : (dsv && am != AM_SI) ? 4'd2 : 4'd3;
    endcase
    return r;
  endfunction
  function automatic ase_t aexsele(input logic pgi, input logic [7:0] op, input logic [7:0] mrm, input logic [7:0] ib, input ase_t df);
    ase_t r;
    logic m3, x_mov, x_rm, x_add, x_imm, x_inc, x_ari, x_sub, x_d1, x_c1, x_lea, ax;
    logic [2:0] rg, rmv;
    m3 = (mrm[7:6] == 2'd3); rg = mrm[5:3]; rmv = mrm[2:0];
    x_mov = m3 && (op == 8'h8B || op == 8'h89);
    x_add = m3 && (op == 8'h01 || op == 8'h03);
    x_rm  = op[1];                                       // 8B / 03: the source is r/m, the destination reg
    x_imm = (op[7:3] == 5'b10111);
    x_inc = (op[7:4] == 4'h4);
    x_ari = m3 && (op == 8'h81 || op == 8'h83) && (rg == 3'd0 || rg == 3'd5);
    x_sub = x_ari && rg[0];
    x_d1  = m3 && (op == 8'hD1) && (rg == 3'd4);
    x_c1  = m3 && (op == 8'hC1) && (rg == 3'd4) && ib[4:2] == 3'd0 && ib[1:0] != 2'd0;
    x_lea = !m3 && (op == 8'h8D);
    ax = !pgi && (x_mov || x_add || x_imm || x_inc || x_ari || x_d1 || x_c1);
    r = df;
    r.aex  = ax || (x_lea && !pgi);
    r.asub = x_sub && !pgi;
    r.sv   = df.sv && !r.aex;
    if (ax) begin
      r.dm = 1'b0; r.il = 1'b0;
      r.sc = x_c1 ? ib[1:0] : 2'd0;
      r.bv = !(x_imm || x_c1);
      r.iv = x_add || x_d1 || x_c1;
      r.d  = '0;
      r.d[4] = x_imm || (x_ari && !rg[0]); r.d[5] = x_sub; r.d[6] = x_inc && !op[3]; r.d[7] = x_inc && op[3];
    end
    // (the numbers count only with their valid bits)
    if (!pgi && (op[7:4] == 4'h4))                                       r.b = op[2:0];
    else if (!pgi && m3 && (op == 8'h89 || op == 8'h03))                 r.b = rg;
    else if (!pgi && m3 && (op == 8'h8B || op == 8'h01 || x_ari || x_d1)) r.b = rmv;
    if (m3) r.i = (op == 8'h01) ? rg : rmv;             // (a register form has no EA index)
    r.areg = (op[7:3] == 5'b10111 || op[7:4] == 4'h4) ? op[2:0] : (op == 8'h8B || op == 8'h03 || op == 8'h8D) ? rg : rmv;
    return r;
  endfunction
  function automatic logic [ASEL_W-1:0] asel1(input ase_t e);
    logic [7:0] bb, ii;
    logic [AS_SW-1:0] ss;
    for (int k = 0; k < 8; k++) begin bb[k] = e.bv && (e.b == 3'(k)); ii[k] = e.iv && (e.i == 3'(k)); end
    for (int k = 0; k < AS_SW; k++) ss[k] = e.sv && (e.s == 4'(k));
    return {e.dm, e.sc, e.areg, e.asub, e.aex, ss, e.d, e.il, ii, bb};
  endfunction
`ifdef SIM
  // reference: the one-hot functions
  function automatic logic [7:0] oh8(input logic v, input logic [2:0] n); oh8 = v ? 8'(1) << n : 8'd0; endfunction
  wire [ASEL_W-1:0] as_ref1 = aexsel(pg, w0, w1, w2, asel(af1, oh8(eab[3] && (has_modrm || (!pg && w0 == 8'hD7)), eab[2:0]),
                                     {eai[4] && !pg && w0 == 8'hD7, oh8(eai[3], eai[2:0])}, eas, i_sv, i_s, dss));
  wire [ASEL_W-1:0] as_new1 = asel1(aexsele(pg, w0, w1, w2, asele(af1, eab, eai, eas, i_sv, i_s, dss)));
  localparam logic [ASEL_W-1:0] AS_AR = ASEL_W'(7) << AS_AREG;
  always_ff @(posedge clk)
    if (!rst && ir_issue && !ir_bad && ((as_ref1 ^ as_new1) & ~(as_ref1[AS_AEX] ? '0 : AS_AR)) != '0)
      $fatal(1, "decode: A selects %h differ from %h (op %h %h %h)", as_new1, as_ref1, w0, w1, w2);
`endif

  // ------------------------------------------------------------ A-stage selects
  always_ff @(posedge clk) begin
    if (inject)
      a_sel <= asel1(asele(inj_af, 4'd0, 5'd0, 2'd0, 1'b0, 3'd0, 1'b0));
    else if (!hold_a)
      a_sel <= asel1(seq_more ? asele(uw_na, c_eab, c_eai, c_eas, c_sovr_v, c_sovr, c_dss)
                              : aexsele(pg, w0, w1, w2, asele(af1, eab, eai, eas, i_sv, i_s, dss)));
  end


  // ------------------------------------------------------------ registers
  wire [4:0] n_eoff_c = pt_end ? n_eoff_t : l_sk ? iend1 : iend;
  wire       cons_n   = use_pfx || cap_nh;
  wire       cons_h   = use_pfx || cap_h;
  // prefix state after a capture (only a skipped prefix) / otherwise
  wire       sk66 = l_sk && pc66(n_skb), sk67 = l_sk && pc67(n_skb), sk0f = l_sk && pc0f(n_skb);
  wire [4:0] pc0  = pcode(f0);
  wire       eos_p = pfx_os || (use_pfx && (pc66(pc0) || sk66));
  wire       eas_p = pfx_as || (use_pfx && (pc67(pc0) || sk67));
  // (pr_0f already belongs to the next instruction after an issue; only a flush voids it)
  wire       p0f_p = (pr_0f && !fl_q) || (use_pfx && (l_esc || sk0f));
  always_ff @(posedge clk) begin
    // position, skipped prefix (both outcomes of hold_a are formed first; hold_a, the latest, selects last)
    eoff   <= hold_a_l ? (cons_h ? n_eoff_c : n_eoff_p) : (cons_n ? n_eoff_c : n_eoff_p);
    eo_os  <= cs_d ^ (hold_a_l ? (cap_h ? sk66 : eos_p) : (cap_nh ? sk66 : eos_p));
    eo_as  <= cs_d ^ (hold_a_l ? (cap_h ? sk67 : eas_p) : (cap_nh ? sk67 : eas_p));
    pr_0f  <= hold_a_l ? (cap_h ? sk0f : p0f_p) : (cap_nh ? sk0f : p0f_p);
    sk_b   <= n_skb;
    pr_n   <= pfx_n + 5'(use_pfx);
    pr_sv  <= pfx_sv   || (use_pfx && pcsg(pc0));
    pr_s   <= (use_pfx && pcsg(pc0)) ? pcsr(pc0) : pfx_s;
    pr_os  <= pfx_os   || (use_pfx && pc66(pc0));
    pr_as  <= pfx_as   || (use_pfx && pc67(pc0));
    pr_lock <= pfx_lock || (use_pfx && pclk(pc0));
    pr_rep <= (use_pfx && pcrp(pc0)) ? {1'b1, pc0[0]} : pfx_rep;
    if (rst || flush_front) begin
      iss_q <= 1'b1; skq <= 1'b0; bad_q <= 1'b0; fl_q <= 1'b1;
    end else begin
      fl_q  <= 1'b0;
      iss_q <= cap;
      skq   <= l_sk && (hold_a_l ? cons_h : cons_n);
      bad_q <= bad;
    end
  end
  always_ff @(posedge clk) begin
    if (rst) begin
      a_valid <= 1'b0; a_bad_r <= 1'b0;
      a_af <= '0;
      c_inj <= 1'b0;
    end else begin
      // A-stage uop register
      if (inject) begin
        a_valid    <= 1'b1;
        a_bad_r    <= 1'b0;
        a_af       <= inj_af;
        c_op       <= inject_op;
        c_pg       <= 1'b0;
        c_modrm    <= 8'h00;
        // (no constants here, so c_imm / c_disp need no synchronous reset: the stall
        // reaches their enables late)
        c_imm      <= inject_imm;
        c_ip_start <= inject_ips;
        c_ip_nx    <= inject_ipn;
        c_sovr_v   <= 1'b0;
        c_rep      <= 2'b00;
        c_os32     <= inject_os32;
        c_as32     <= 1'b0;
        c_lock     <= 1'b0;
        c_ud       <= 1'b0;
        c_eab      <= 4'd0;
        c_eai      <= 5'd0;
        c_eas      <= 2'd0;
        c_pt       <= 1'b0;
        c_inj      <= inject_int;
        c_ecv      <= inject_ecv;
        ucnt       <= inject_cnt;
        c_srdm     <= 6'b000010;
      end else if (!hold_a) begin        // (a kill: just no valid uop, see below)
        if (seq_more) begin
          a_valid <= !a_repkill;
          a_af    <= uw_na;
          if (a_uw[UW_LP_L] && !lpx) ucnt <= ucnt - 5'd1;
        end else begin
          a_valid <= ir_issue && !ir_bad;
          a_bad_r <= ir_issue && ir_bad;
          a_af    <= af1;
          begin   // captured whenever decode may advance; a_valid qualifies
            c_op       <= w0;
            c_pg       <= pg;
            c_modrm    <= w1;
            c_disp     <= disp;
            c_imm      <= imm;
            ucnt       <= wb[3][4:0];              // ENTER nesting level
            c_ip_start <= st_ip;
            c_ip_nx    <= nx_ip;
            c_sovr_v   <= i_sv;
            c_sovr     <= i_s;
            c_rep      <= i_rep;
            c_os32     <= os32;
            c_as32     <= as32;
            c_lock     <= i_lock;
            c_ud       <= ud;
            c_eab      <= eab;
            c_eai      <= eai;
            c_eas      <= eas;
            c_dss      <= dss;
            c_sreg     <= sreg;
            c_pt       <= ir_pt;
            c_ptgt     <= bpt_rd;              // (the block of the last byte: the predicted one when ir_pt)
            c_bid      <= ir_bid;
            c_inj      <= 1'b0;
            c_srdm     <= 6'b000000;
            if (!pg)
              casez (w0)
                8'b000?_?110: c_srdm <= 6'(1) << w0[4:3];                 // PUSH seg
                8'h8C:        c_srdm <= 6'(1) << w1[5:3];                 // MOV r/m, sreg
                8'h9A:        c_srdm <= 6'b000010;                        // CALL far: push CS
                8'hFF:        c_srdm <= (w1[5:3] == 3'd3) ? 6'b000010 : 6'b000000;
                default: ;
              endcase
            else
              case (w0)
                8'hA0: c_srdm <= 6'b010000;                               // PUSH FS
                8'hA8: c_srdm <= 6'b100000;                               // PUSH GS
                default: ;
              endcase
          end
        end
      end
      if (kill_a && !inject) begin a_valid <= 1'b0; a_bad_r <= 1'b0; end
    end
  end
  // ------------------------------------------------------------ dispatch table read (D1)
  wire [7:0] f1    = fw[1];
  wire       grp1  = pg1 ? (f0 == 8'h00 || f0 == 8'h01 || f0 == 8'hBA) : (f0[7:4] == 4'hF && f0[2:1] == 2'b11);
  wire [2:0] gsel1 = pg1 ? ((f0 == 8'h00) ? 3'd4 : (f0 == 8'h01) ? 3'd5 : 3'd6) : {1'b0, f0[3], f0[0]};
  wire       m3_1  = (f1[7:6] == 2'd3);
  // x87 (HAS_FPU, CR0.EM = TS = 0): a memory form {op[2:0], reg} at 0F (E0 + op[2:0] * 4 + reg / 2)
  // with mod3 = reg[0]; the register forms at 0F 38, FNSTSW AX (DF E0) at 0F 38 mod3; a real
  // 0F 38 / E0-FF reads 0F 3F (#UD), as 0F 40-7F does
  wire       esc1  = HAS_FPU && !pg1 && (f0[7:3] == 5'b11011) && !fpnm;
  wire       ud1   = pg1 && (f0[7:6] == 2'b01 || f0[7:5] == 3'b111 || f0 == 8'h38);
  wire [9:0] da10  = grp1 ? {3'b101, gsel1, f1[5:3], m3_1} :
                     esc1 ? (m3_1 ? {1'b1, 8'h38, (f0[2:0] == 3'd7) && (f1 == 8'hE0)} : {1'b1, 3'b111, f0[2:0], f1[5:3]}) :
                     ud1 ? {1'b1, 8'h3F, m3_1} : {pg1, f0, m3_1};
  always_ff @(posedge clk) if (ir_den) dtab <= disp_tab({pm, da10});
  // ------------------------------------------------------------ IR (D1 -> D2)
  always_ff @(posedge clk) begin
    if (rst || kill_a)                  ir_v <= 1'b0;
    else if (cap || (bad_q && ir_den))  ir_v <= 1'b1;
    else if (ir_issue)                  ir_v <= 1'b0;
    // (the data registers load whenever IR is free or issuing; ir_v alone waits for cap,
    //  the deepest decision in D1: its fan-out to every IR enable was the slow part.  IR
    //  contents without ir_v are never used)
    if (ir_den) begin
      for (int k = 0; k < 11; k++) wb[k] <= fw[k];
      ir_m <= (lf.la != 2'd0); ir_sibp <= as1 && (lf.la != 2'd0) && f1s; ir_d4 <= lf.l4d; ir_immc <= lf.immc; ir_ipos <= (lf.immc == 3'd4) ? {os1, 2'b01} | {1'b0, !os1, 1'b0} : {lf.l4d, 2'd1} + {1'b0, lf.la};
      pg         <= pg1;
      os32       <= os1;
      as32       <= as1;
      i_sv       <= pfx_sv;
      i_s        <= pfx_s;
      i_rep      <= pfx_rep;
      i_lock     <= pfx_lock;
      ir_b0      <= hbid + {3'd0, cb};
      ir_soff    <= {3'd0, off} - {1'b0, pfx_n};
      ir_iend    <= bad_q ? badpos + 5'd1 : iend;
      ir_pt      <= pt_end;
      ir_bad     <= bad_q;
    end
  end
endmodule

// Entry [len - 1] of a table with an entry per length, len = 1 + la + lb + 4 * (d4 + i4): three
// levels of 4:1 multiplexers, one 6-input LUT each (kept apart, else Quartus 17 makes four)
module tetrium_lsel (
    input  logic [14:0] v,
    input  logic        d4, i4,
    input  logic [1:0]  la, lb,
    output logic        y
);
  (* keep = "true" *) wire [6:0] s4;
  (* keep = "true" *) wire [3:0] sa;
  genvar j;
  generate
  for (j = 0; j < 7; j = j + 1) begin : g_4
    assign s4[j] = (d4 && i4) ? v[j + 8] : (d4 || i4) ? v[j + 4] : v[j];
  end
  for (j = 0; j < 4; j = j + 1) begin : g_a
    assign sa[j] = la[1] ? (la[0] ? s4[j + 3] : s4[j + 2]) : (la[0] ? s4[j + 1] : s4[j]);
  end
  endgenerate
  assign y = lb[1] ? (lb[0] ? sa[3] : sa[2]) : (lb[0] ? sa[1] : sa[0]);
endmodule
