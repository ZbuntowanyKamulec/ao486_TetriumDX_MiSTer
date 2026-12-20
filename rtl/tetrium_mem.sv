// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 ZbuntowanyKamulec
// Tetrium memory stage (M) + L1 data cache
//  * DC_KB, DC_WAYS-way set associative (tree PLRU), LINE_B lines (tetrium_cfg.svh),
//    write-through / no-write-allocate; all ways are read in parallel and the
//    hit way is selected after the byte select
//  * data array = 2 banks (even / odd 32-bit word) x 4 byte lanes; any
//    access of 1, 2 or 4 contiguous bytes (unaligned, across lines) is one read
//  * separate write port (W stage) => loads in M and stores in W proceed
//    in the same cycle (1-cycle RMW)
//  * M never stalls the pipeline by itself: a load that misses, conflicts
//    with an older in-flight store or is uncacheable is passed to E with
//    'ldwait' set; E then re-reads through the late port (x_*) and requests
//    line fills / uncached reads itself.  This keeps the stall network short.
//  * the store hit check is done here for the store in E (its own tag ports); W writes
//    the words that hit.
import tetrium_pkg::*;
`include "tetrium_cfg.svh"
module tetrium_mem #(
    parameter logic [63:0] CACHEABLE = 64'hFFFF_00FF_FFFF_FFFF,   // per 16 KB region below 1 MB
    parameter logic [63:0] WCOMB     = 64'h0000_FF00_0000_0000,
    // memory types above 1 MB: up to 4 ranges {base, mask} of address bits [31:12]
    // (20 bits each, range 0 in the low bits), type {wcomb, cacheable} per range
    parameter int          MT_N    = 0,
    parameter logic [79:0] MT_BASE = '0,
    parameter logic [79:0] MT_MASK = '0,
    parameter logic [7:0]  MT_TYPE = '0
) (
    input  logic        clk,
    input  logic        rst,
    // from A
    input  logic [9:0]  ac_row,       // odd-word bank row  (row of lin)
    input  logic [9:0]  ac_row1,      // even-word bank row (row of lin + 4)
    input  logic [1:0]  ac_w2,        // word bit 2 of lin + 4 / lin (page offsets: {row[8:0], bit 2})
    input  logic        hold_w,       // W holds its store this cycle
    input  logic        m_valid,
    input  logic [UW_BITS-1:0] m_uw,
    input  logic [1:0]  m_sz,         // 0: 1 byte, 1: 2 bytes, 2: 4 bytes
    input  logic [31:0] m_lin,        // linear address of the first byte
    input  logic [31:2] m_lin4,       // word address of the next word
    input  logic [$clog2(`DC_KB * 1024 / `DC_WAYS) - $clog2(`LINE_B) - 1:0] m_tset0, m_tset1,   // tag set of lin (two copies: ways 0-3 / 4-7)
    // paging: physical page of the access (A2 D-TLB check / M replay), usable for the
    // uop's access (rights, D), PCD; M replays a D-TLB miss (holds, re-reads its rows)
    input  logic [31:12] m_ppn,
    input  logic        m_pok,
    input  logic        m_pcd,
    input  logic        m_rp,
    input  logic        pg,           // paging on (else the next word's page is its own)
    input  logic        e_st_xp,      // the store in E is not translated yet: loads wait
    input  logic        e_st_fx,      // of e_st_xp: translated, waiting for x87 data only (0 without FPU)
    input  logic        m_noacc,      // the load is beyond its table: not done
    // pipeline control
    input  logic        hold_e,
    input  logic        hold_e_d,     // its copy for hold_m_d
    input  logic        flush_e,
    output logic        hold_m,
    output logic        hold_m_d,     // copy of hold_m for decode's hold (agu hold_a_d / hold_a_l)
    output logic        m_adv,
    // store completing in E (forwarded by E one cycle later, from W)
    input  logic        e_st_v,
    input  logic [31:2] e_st_a0,
    input  logic [31:2] e_st_a1,
    input  logic [3:0]  e_st_be0,
    input  logic [3:0]  e_st_be1,
    // W stage store (cache write port, forwarding), aligned word entries
    input  logic        w_v,
    input  logic [31:2] w_a0,
    input  logic [31:2] w_a1,
    input  logic [3:0]  w_be0,
    input  logic [3:0]  w_be1,
    input  logic [31:0] w_d,          // data in its byte lanes (the same for both words)
    input  logic        w_hlo,        // store hit (checked in E): first word's line
    input  logic        w_hhi,        //                           second word's line
    input  logic [7:0]  w_wlo,        // ... and its way (one-hot)
    input  logic [7:0]  w_whi,
    // the store that was in W last cycle (forwarding: its cache write is not readable yet)
    input  logic        l_st_v,
    input  logic [31:2] l_a0,
    input  logic [31:2] l_a1,
    input  logic [3:0]  l_be0,
    input  logic [3:0]  l_be1,
    input  logic [31:0] l_d,
    // E-stage store address (hit check)
    input  logic [31:0] e_st_lin,
    input  logic [31:2] e_st_lin4,
    input  logic [4*($clog2(`DC_KB * 1024 / `DC_WAYS) - $clog2(`LINE_B))-1:0] e_st_rc,   // copies of the E port's tag row (exec, registered: x_tb's or the store's)
    input  logic        e_thi,        // the E port checks the second line (lin + 4's) of the store / late load (exec, registered)
    output logic        e_st_hlo,
    output logic        e_st_hhi,
    output logic [7:0]  e_st_wlo,     // D-cache way of the store's words (one-hot: the hit vector)
    output logic [7:0]  e_st_whi,
    // E late port: re-read for a waiting load, line fill
    input  logic        x_act,        // E owns the read port this cycle (registered in E; 2 cycles per read)
    input  logic [31:0] x_lin,
    input  logic [31:2] x_lin4,
    input  logic [1:0]  x_sz,
    input  logic        x_pcd,
    output logic [31:0] x_data,       // data for x address (the cycle after the tag check, x_tb)
    output logic        x_hit,        // all needed bytes present
    output logic [3:0]  x_hb,         // per byte of x_data: its line hit
    output logic        x_cached,
    input  logic        x_fill,       // request a line fill of x address' missing line
    output logic        x_fill_done,
    // early restart (DC_ER): a fill is running (or its tag not written yet); the bytes of
    // the x access in the missing line that the fill writes this cycle, and their data
    output logic        x_fbg,
    output logic        x_fsame,      // ... and the store in E may touch its line (it waits)
    output logic        x_fvi,        // x_fsame's term without the line compare (exec registers the compare)
    output logic        w_fhold,      // hold W: its store hits the way being filled (another set)
    // prefetch (DC_PF): E uses the late port's tags this cycle; CR0.CD (no fills)
    input  logic        x_tb,         // (also: the E tag port reads the late port's addresses)
    input  logic        x_cd,
    output logic [3:0]  x_fcov,
    output logic [31:0] x_fdat,
    // M3: the load that moved to E was a clean miss in M (still valid: no tag write since) and its per-byte line hits; E
    // skipping its re-read (x_skip); the running fill is of the late load's missing line and has written its words (x_frdy)
    output logic        x_mcl,
    output logic [3:0]  x_mhb,
    input  logic        x_skip,
    output logic        x_frdy,
    // BIU: line fill
    output logic        fill_req,
    output logic [31:4] fill_line,
    output logic [6:2]  fill_cw,      // word needed first (DC_CWF)
    input  logic        fill_we,      // row write: fill_hm words of row fill_row
    input  logic [3:0]  fill_row,
    input  logic [1:0]  fill_hm,
    input  logic [63:0] fill_data,
    input  logic        fill_done,
    // snoop invalidate (DMA, page walker A / D writes)
    input  logic        inv_all,      // invalidate every line (INVD / WBINVD / FLUSH): the tag sweep
    output logic        inv_busy,     // ... requested or running
    input  logic        snp_v,
    input  logic [31:4] snp_line,
    // results to E
    output logic [31:0] m_data,
    output logic        m_ldwait,
    output logic [15:0] m_fwd         // per load byte {valid, entry, lane[1:0]} of the store in E
);
  genvar w;
`include "tetrium_mtype.svh"
  wire mrd = m_uw[UW_MRD_L] && !m_noacc;

  // geometry
  localparam int NW    = `DC_WAYS;
  localparam int LB    = $clog2(`LINE_B);            // line offset bits
  localparam int WAYB  = $clog2(`DC_KB * 1024 / NW);  // bytes per way (log2)
  localparam int ROWB  = WAYB - 3;                    // 8-byte rows per way
  localparam int SETB  = WAYB - LB;
  localparam int TAGB  = 32 - WAYB;
  localparam int TE    = TAGB + 1;                    // tag entry {valid, tag}
  // virtually indexed, physically tagged: the index must lie within the 4 KB page
  initial assert (WAYB <= 12) else $error("D-cache way larger than 4 KB (DC_KB / DC_WAYS)");
  // physical word addresses of the access (page from the D-TLB or the replay)
  wire [31:2] p_a0 = {m_ppn, m_lin[11:2]};
  wire [31:2] p_a4 = {pg ? m_ppn : m_lin4[31:12], m_lin4[11:2]};

  typedef enum logic [1:0] {S_INIT, S_RUN, S_FILL, S_FILLTAG} st_t;
  st_t st;
  // prefetch on miss (DC_PF): line N+1 of the last demand fill, looked up through the late
  // port's tags in a cycle E does not use them (pfl), then filled like a demand miss
  localparam bit PF = `DC_PF;
  initial assert (!PF || `DC_ER) else $error("DC_PF needs DC_ER");
  logic        pf_pend, pf_fill;
  logic [31:2] pf_wa;               // first word of line N+1
  // (a store in E uses the tags: the lookup waits)
  wire         pfl     = PF && pf_pend && (st == S_RUN) && !x_tb && !e_st_v && !e_st_xp;
  // E's store hit check and its late port share one tag read port: a uop whose load waits
  // (the late port's cycles, x_tb) does not complete, so its store is not checked then
  wire         tsel    = x_tb || pfl;
  logic [SETB-1:0] init_cnt;

  function automatic logic [3:0] szm(input logic [1:0] sz);     // byte mask of an access size
    return (sz == 2'd0) ? 4'b0001 : (sz == 2'd1) ? 4'b0011 : 4'b1111;
  endfunction
  // number of bytes - 1
  function automatic logic [2:0] szl(input logic [1:0] sz);
    return (sz == 2'd0) ? 3'd0 : (sz == 2'd1) ? 3'd1 : 3'd3;
  endfunction

  // ---------------------------------------------------------------- data array
  // per way: even / odd 32-bit word bank, byte write enables.  An access of up
  // to 4 bytes touches the word holding its first byte and at most the next
  // word: one of them is in each bank.
  // (a replaying uop re-reads its own rows for the cycle after the replay)
  wire [ROWB-1:0] rrow_o = x_act ? x_lin[WAYB-1:3]  : m_rp ? m_lin[WAYB-1:3]  : ac_row[ROWB-1:0];
  wire [ROWB-1:0] rrow_e = x_act ? x_lin4[WAYB-1:3] : m_rp ? m_lin4[WAYB-1:3] : ac_row1[ROWB-1:0];
  logic [31:0] rd_e [NW], rd_o [NW];
  wire         filling = (st == S_FILL);
  logic [2:0]  fw;                 // way being filled
  // DC_ER: stores in W go on during a fill. The fill writes its own way only (its tag was
  // invalidated first, so no store hits it), the other ways take the store: per way its own
  // write address / data select. Without early restart one select for all ways.
  logic [NW-1:0] fown;             // way written by the fill
  always_comb
    for (int w = 0; w < NW; w++) fown[w] = filling && (!(`DC_ER && `DC_STF) || fw == 3'(w));
  // (a store hitting the fill's way in another set waits for the end of the fill's writes)
  // (the hit vectors are one-hot, w_hlo / w_hhi their ORs; fw one-hot as fw1h: an AND-OR, no 8:1 muxes,
  //  fw -> w_fhold -> hold_w -> hold_e -> decode was a worst path)
  logic [NW-1:0] fw1h;
  assign w_fhold = `DC_ER && `DC_STF && filling && w_v && |((w_wlo | w_whi) & fw1h);
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && (w_fhold != (`DC_ER && `DC_STF && filling && w_v && ((w_hlo && w_wlo[fw]) || (w_hhi && w_whi[fw])))))
      $fatal(1, "mem: one-hot fill way hold differs");
  always_ff @(posedge clk)
    if (!rst && filling && fw1h != NW'(1) << fw) $fatal(1, "mem: fw1h differs from fw");
`endif
  logic [3:0]  wbe_e [NW], wbe_o [NW];
  always_comb begin
    for (int w = 0; w < NW; w++) begin wbe_e[w] = '0; wbe_o[w] = '0; end
    for (int w = 0; w < NW; w++) begin
      if (w_v && w_hlo && w_wlo[w]) begin
        if (w_a0[2]) wbe_o[w] = w_be0;
        else         wbe_e[w] = w_be0;
      end
      if (w_v && w_hhi && w_whi[w]) begin
        if (w_a1[2]) wbe_o[w] = wbe_o[w] | w_be1;
        else         wbe_e[w] = wbe_e[w] | w_be1;
      end
    end
    for (int w = 0; w < NW; w++)
      if (fown[w]) begin
        wbe_e[w] = {4{fill_we && fill_hm[0] && fw == 3'(w)}};
        wbe_o[w] = {4{fill_we && fill_hm[1] && fw == 3'(w)}};
      end
  end
  logic [31:4] fl;
  wire [ROWB-1:0] frow   = {fl[WAYB-1:LB], fill_row[LB-4:0]};
  // the two words of a store are in different banks
  wire [ROWB-1:0] srow_e = w_a0[2] ? w_a1[WAYB-1:3] : w_a0[WAYB-1:3];
  wire [ROWB-1:0] srow_o = w_a0[2] ? w_a0[WAYB-1:3] : w_a1[WAYB-1:3];
  generate
  for (w = 0; w < NW; w = w + 1) begin : g_way
    tetrium_bram_be #(.AW(ROWB), .NB(4)) u_e (
        .clk(clk), .re(1'b1), .raddr(rrow_e), .rdata(rd_e[w]),
        .we(wbe_e[w]), .waddr(fown[w] ? frow : srow_e), .wdata(fown[w] ? fill_data[31:0] : w_d));
    tetrium_bram_be #(.AW(ROWB), .NB(4)) u_o (
        .clk(clk), .re(1'b1), .raddr(rrow_o), .rdata(rd_o[w]),
        .we(wbe_o[w]), .waddr(fown[w] ? frow : srow_o), .wdata(fown[w] ? fill_data[63:32] : w_d));
  end
  endgenerate
  // the address the BRAM output belongs to (M's or E's)
  logic        rx;                 // last read was for E
  always_ff @(posedge clk) rx <= x_act;

  // ---------------------------------------------------------------- tags
  // One bank of 2^SETB sets (was two line-parity banks, read for both lines of an access at once).  Each
  // port checks one line a cycle: M the line of lin (a load whose bytes cross into the next line is not done in M but in
  // E's late path, 0.07-0.47 % of the loads), E the line exec asks for (e_thi: the second one, lin + 4's): a line-crossing
  // store checks its two lines in two cycles, a line-crossing late load takes a second tag pass (L_CHK2), and while E waits
  // for a fill (L_FW) the E port reads the missing line's set (the victim's valid / partial-tag ways).
  // ports: [0] M, [1] E (store check / late load).  Tags alone (20-bit entries fill an MLAB / LUT RAM width); the valid
  // bits of a set's ways are one RAM with the same read ports, written read-modify-write through a third port at the
  // write address.
  function automatic logic [SETB-1:0] lset(input logic [31:2] a);
    return a[WAYB-1:LB];
  endfunction
  // the line the E port checks (registers): the store's / the late load's first or second one, DC_PF's next line; its tag
  // is the compare
  wire [31:2] te_ls = e_thi ? e_st_lin4 : e_st_lin[31:2];
  wire [31:2] te_lx = e_thi ? x_lin4 : x_lin[31:2];
  wire [31:2] te_l  = !tsel ? te_ls : pfl ? pf_wa : te_lx;
  wire [TAGB-1:0] te_tg = te_l[31:WAYB];
  // the E port row once per pair of ways (one row drove all 8 ways' tag RAMs, fanout 168, a 2.4 ns first hop on the
  // store-port / late-load paths): exec registers the row already selected (M2: the late load's (x_tb next) or the
  // store's, e_st_rc, 4 copies); DC_PF's lookup (pfl, decided here) keeps the select
  localparam int TRG = (NW + 1) / 2;
  logic [TRG*SETB-1:0] te_rak;
  generate
    for (w = 0; w < TRG; w = w + 1) begin : g_trak
      if (PF) begin : g_pf
        assign te_rak[w*SETB +: SETB] = lset(te_l);
      end else begin : g_q
        assign te_rak[w*SETB +: SETB] = e_st_rc[w*SETB +: SETB];
      end
    end
  endgenerate
  wire [SETB-1:0] te_rv = te_rak[SETB-1:0];   // the valid bits' E read row
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && te_rak != {TRG{lset(te_l)}}) $fatal(1, "mem: E-port row copy differs");
`endif
  // M's data way comes from a partial tag alone, PTB = 8 bits: tag[7:0] ^ tag[15:8] (tag bit 0 = address
  // bit WAYB); the M port's RAMs hold it in place of tag[7:0] (with the other bits the tag is
  // still unique), the E port's hold the plain tags.  The valid ways of a set have distinct partial
  // tags: a fill goes to the valid way with the line's partial tag, if any (vict).  The full
  // compare only decides the hit.  (Lines whose pages are 0x101000 apart cannot both be in a
  // set; the hash keeps 1 MB strides apart.)
  localparam int   PTB = 8;
  function automatic logic [PTB-1:0] pth(input logic [31:WAYB] t);
    return t[WAYB +: PTB] ^ t[WAYB + PTB +: PTB];
  endfunction
  logic [TAGB-1:0] tgm [NW];       // port M: {tag[TAGB-1:PTB], partial tag}
  logic [TAGB-1:0] tge [NW];       // port E: tag
  logic [2*NW-1:0] vb;             // [p*NW + w]
  logic [NW-1:0]   vb_cur;
  logic            tag_we;         // write the ways tag_wv
  logic [NW-1:0]   tag_wv;
  logic [SETB-1:0] tag_wa;
  logic [TE-1:0]   tag_wd;         // {valid, tag}
  generate
    // (M's row: two copies of lin's set from A, one per half of the ways)
    for (w = 0; w < NW; w = w + 1) begin : g_tway
      tetrium_lutram #(.AW(SETB), .DW(TAGB), .NR(1)) u_tagm (
          .clk(clk), .clr(rst), .we(tag_we && tag_wv[w]), .waddr(tag_wa), .wdata({tag_wd[TAGB-1:PTB], pth(tag_wd[TAGB-1:0])}),
          .raddr((w < NW / 2) ? m_tset0 : m_tset1), .rdata(tgm[w]));
      tetrium_lutram #(.AW(SETB), .DW(TAGB), .NR(1)) u_tage (
          .clk(clk), .clr(rst), .we(tag_we && tag_wv[w]), .waddr(tag_wa), .wdata(tag_wd[TAGB-1:0]),
          .raddr(te_rak[(w/2)*SETB +: SETB]), .rdata(tge[w]));
    end
  endgenerate
  logic [NW-1:0] vwd;
  always_comb
    for (int i = 0; i < NW; i++) vwd[i] = tag_wv[i] ? tag_wd[TAGB] : vb_cur[i];
  tetrium_lutram #(.AW(SETB), .DW(NW), .NR(3)) u_vb (
      .clk(clk), .clr(rst), .we(tag_we), .waddr(tag_wa), .wdata(vwd),
      .raddr({tag_wa, te_rv, m_tset0}),
      .rdata({vb_cur, vb}));
`ifdef SIM
  // hit vector of the line of word address a on the E port (the port must read a's set)
  function automatic logic [NW-1:0] hv(input logic [31:2] a);
    logic [NW-1:0] r;
    for (int w = 0; w < NW; w++) r[w] = vb[NW + w] && (tge[w] == a[31:WAYB]);
    return r;
  endfunction
`endif
  function automatic logic [2:0] wenc(input logic [NW-1:0] v);
    logic [2:0] r;
    r = '0;
    for (int w = 0; w < NW; w++) if (v[w]) r = r | 3'(w);
    return r;
  endfunction
  // M: the partial tag compare selects the data way (mpv), the rest of the tag decides the hit (mhv).  Per bit pair
  // tag bit ^ page bit i ^ page bit i + 8: the hash folds into the compare LUTs, two levels from the tag RAM and the page
  // registers (keep: Quartus otherwise shares the hash between the compares and spreads them over more levels).
  // (paging off: m_ppn is lin's page)
  function automatic logic [PTB/2-1:0] pcmp(input logic [PTB-1:0] t, input logic [31:WAYB] pa);   // per bit pair: equal
    logic [PTB/2-1:0] r;
    for (int i = 0; i < PTB / 2; i++) r[i] = (t[2*i +: 2] ^ pa[WAYB + 2*i +: 2] ^ pa[WAYB + PTB + 2*i +: 2]) == 2'b00;
    return r;
  endfunction
  (* keep *) wire [NW-1:0] mpv;
  generate
    for (w = 0; w < NW; w = w + 1) begin : g_mpc
      (* keep *) wire [PTB/2-1:0] c = pcmp(tgm[w][PTB-1:0], p_a0[31:WAYB]);
      assign mpv[w] = vb[w] && (&c);
    end
  endgenerate
  logic [NW-1:0] mhv;
  always_comb
    for (int w = 0; w < NW; w++) mhv[w] = mpv[w] && (tgm[w][TAGB-1:PTB] == p_a0[31:WAYB+PTB]);
  wire h_m = |mhv;                  // the line of lin hits
  wire ok_now;
  logic        dsaved;
  wire [3:0] m_xl;
  wire [3:0]  fhit;
`ifdef SIM
  wire [3:0] ck_bm = szm(m_sz);
  always_ff @(posedge clk)
    if (!rst && m_valid && mrd) begin
      if (!$onehot0(mpv)) $fatal(1, "mem: two valid ways of a set share a partial tag (%08x: %b)", m_lin, mpv);
      if (ok_now && !rx && !dsaved && |((m_data ^ wsel(mhv, mhv, m_xl)) & ~{{8{fhit[3]}}, {8{fhit[2]}}, {8{fhit[1]}}, {8{fhit[0]}}} &
                                        {{8{ck_bm[3]}}, {8{ck_bm[2]}}, {8{ck_bm[1]}}, {8{ck_bm[0]}}}))
        $fatal(1, "mem: partial tag data select differs (%08x)", m_lin);
    end
`endif
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && m_valid && mrd && !pg && m_ppn != m_lin[31:12]) $fatal(1, "mem: paging off but the page of lin differs (%08x)", m_lin);
`endif
  // E port: the hit vector of the line it read; the store's (both lines' outputs: exec keeps the first line's over a
  // line-crossing store's second check cycle)
  logic [NW-1:0] ehv;
  always_comb
    for (int w = 0; w < NW; w++) ehv[w] = vb[NW + w] && (tge[w] == te_tg);
  // the valid ways with the partial tag of the line read (for a fill's victim): registered in the late port's cycles
  // (x_tb: the tag checks and the wait for the fill, L_FW reading the missing line) per line of the load (a fill in
  // between makes E check again, an invalidation leaves a way that may as well be taken)
  logic [NW-1:0] epv, epv_ql, epv_qh;
  always_comb
    for (int w = 0; w < NW; w++) epv[w] = vb[NW + w] && (pth(tge[w]) == pth(te_tg));
  always_ff @(posedge clk) if (x_tb) begin if (e_thi) epv_qh <= epv; else epv_ql <= epv; end
  // (M3b: a late load of the line being filled hits the fill's way once the words it needs are written (fj_*))
  logic fj_lo, fj_hi;
  logic xh_lo;      // first line hit of the last E re-read (registered); M's when the uop moved to E (M3: no re-read, a miss)
  wire [NW-1:0] xhv = ehv | ((e_thi ? fj_hi : fj_lo) ? fw1h : '0);   // (E samples it only when !pfl)
  wire xh0 = |xhv;
  assign e_st_hlo = |ehv;
  assign e_st_hhi = |ehv;
  // (the hit vector itself, one-hot: W decodes nothing, and the way encode is off the
  //  tag row -> tag RAM -> tag compare -> w_whi path, a worst path)
  assign e_st_wlo = 8'(ehv);
  assign e_st_whi = 8'(ehv);
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && (!$onehot0(ehv) || (w_v && w_hlo && !$onehot(w_wlo)) || (w_v && w_hhi && !$onehot(w_whi))))
      $fatal(1, "mem: store hit vector not one-hot (%b, W %b %b)", ehv, w_wlo, w_whi);
`endif

  // the access needs its second word / its bytes cross into the next line
  wire       m_two  = ({1'b0, m_lin[1:0]} + szl(m_sz)) > 3'd3;
  wire       x_two  = ({1'b0, x_lin[1:0]} + szl(x_sz)) > 3'd3;
  // per load byte k: it lies in the next line (line offset + k overflows)
  function automatic logic [3:0] xline(input logic [LB-1:0] o);
    logic [3:0] r;
    // (offset + k past the line's end: the last word of the line and o[1:0] + k > 3; as a sum Quartus built a carry chain,
    //  m_lin -> m_xl -> M1's bank selects)
    for (int k = 0; k < 4; k++) r[k] = (&o[LB-1:2]) && ({1'b0, o[1:0]} + 3'(k) > 3'd3);
    return r;
  endfunction
  assign m_xl = xline(m_lin[LB-1:0]);
  wire [3:0] x_xl = xline(x_lin[LB-1:0]);
  wire       m_xline = |(m_xl & szm(m_sz));
  wire       x_xline = |(x_xl & szm(x_sz));

  // Byte select per way, shared by M and the late port: in a late-port cycle
  // (rx) M cannot use the cache data (ok_now needs !rx), so the byte offset
  // follows the registered rx (a mux on registers, parallel to the BRAM read).
  // The hit-way selects stay separate (each port's own hit vectors).
  wire [2:0] so = rx ? x_lin[2:0] : m_lin[2:0];
  // (an 8:1 byte select per way and bit before: here a 2:1 bank select per byte lane, then a 4:1 lane rotate: the same two
  //  levels, about a third fewer LUTs.  Lane j of the access is in the word of lin (bank so[2]) when j >= so[1:0], else in
  //  the next word (the other bank); byte k is lane so[1:0] + k)
  logic [3:0] lsel;                 // per lane: 1 = the odd-word bank
  always_comb for (int j = 0; j < 4; j++) lsel[j] = so[2] ^ (2'(j) < so[1:0]);
  (* keep *) logic [31:0] wl [NW];  // the access's byte in each lane, per way
  (* keep *) logic [31:0] wd [NW];  // the 4 bytes at the access address, per way (keep: M1's AND-OR takes them as they are)
  always_comb
    for (int w = 0; w < NW; w++) begin
      for (int j = 0; j < 4; j++) wl[w][j*8 +: 8] = lsel[j] ? rd_o[w][j*8 +: 8] : rd_e[w][j*8 +: 8];
      wd[w] = 32'({wl[w], wl[w]} >> {so[1:0], 3'b000});
    end
`ifdef SIM
  always_ff @(posedge clk)
    for (int w = 0; w < NW; w++)
      if (!rst && wd[w] != 32'((so[2] ? {rd_e[w], rd_o[w]} : {rd_o[w], rd_e[w]}) >> {so[1:0], 3'b000})) $fatal(1, "mem: lane rotate differs");
`endif
  function automatic logic [31:0] wsel(input logic [NW-1:0] hlo, input logic [NW-1:0] hhi, input logic [3:0] xl);
    logic [31:0] r;
    r = '0;
    for (int k = 0; k < 4; k++)
      for (int w = 0; w < NW; w++)
        if (xl[k] ? hhi[w] : hlo[w]) r[k*8 +: 8] = r[k*8 +: 8] | wd[w][k*8 +: 8];
    return r;
  endfunction
`ifdef SIM
  // M path before M1 (partial tag ways: some other line's bytes when the load misses, which E re-reads then)
  logic [31:0] cdat;
  always_comb cdat = wsel(mpv, mpv, m_xl);
`endif
  // E late port: the rows are read twice (x_act two cycles), the hit ways of the tag check in the
  // second are registered and select the data read by it
  logic [NW-1:0] xq_lo, xq_hi;
  // (M4: the first line's ways from the first pass, held over a line-crossing load's second (e_thi); the second line's
  //  from the second, else the same line's)
  always_ff @(posedge clk) begin if (!e_thi) xq_lo <= xhv; xq_hi <= xhv; end    // (used in L_DEC alone)
  always_comb x_data    = wsel(xq_lo, xq_hi, x_xl);
`ifdef SIM
  // same data as with the select in the check's own cycle
  logic        xs_v, xs_h;
  logic [31:0] xs_d;
  logic  [31:0] xs_n;
  always_comb xs_n = wsel(e_thi ? xq_lo : xhv, xhv, x_xl);
  always_ff @(posedge clk) begin
    xs_v <= !rst && rx && x_act && x_tb && (e_thi || !x_xline);    // (the last tag pass)
    xs_d <= xs_n;
    xs_h <= x_hit && !fj_lo && !fj_hi;    // (M3b: a joined fill's word may be written at the first read's edge)
    if (!rst && xs_v && xs_h && (x_data !== xs_d || !rx)) $fatal(1, "mem: late load data differs from the single-cycle select (%08x)", x_lin);
  end
`endif

  // ---------------------------------------------------------------- store-to-load forwarding
  // Byte lanes of aligned words: the load's two words {m_lin[31:2], m_lin4}
  // against the word entries of the store in W and of the store that was in W
  // the cycle before (their data is in registers); the store in E is forwarded in
  // E (it is in W by then).  Youngest store first.
  // The data select uses the page offsets alone (word address bits 11:2), compared the cycle
  // before and registered: the load's (A's row sums, or its own while M holds) against the
  // stores that will be in W (E's, or W's while W holds) and the store W has now.  The pages
  // are compared here: a matching offset in another page makes the load wait (E re-reads it
  // once the stores are written).
  wire [9:0] fa_o0 = {ac_row[8:0], ac_w2[0]};       // A: lin, lin + 4
  wire [9:0] fa_o1 = {ac_row1[8:0], ac_w2[1]};
  logic [1:0] fq_w [2], fq_l [2];      // [load word][store word]: offset match, W / last W
  always_ff @(posedge clk)
    for (int k = 0; k < 2; k++) begin
      logic [9:0] lo;
      lo = hold_m ? (k ? m_lin4[11:2] : m_lin[11:2]) : (k ? fa_o1 : fa_o0);
      fq_w[k] <= hold_w ? {lo == w_a1[11:2], lo == w_a0[11:2]} : {lo == e_st_a1[11:2], lo == e_st_a0[11:2]};
      fq_l[k] <= {lo == w_a1[11:2], lo == w_a0[11:2]};
    end
  // forwarded lane bytes of load word k: {hit[3:0], data[31:0]}
  function automatic logic [35:0] fwdw(input int k);
    logic [3:0]  h;
    logic [31:0] d;
    logic m0, m1, m2, m3;
    m0 = w_v && fq_w[k][0];
    m1 = w_v && fq_w[k][1];
    m2 = l_st_v && fq_l[k][0];
    m3 = l_st_v && fq_l[k][1];
    h = '0; d = '0;
    for (int b = 0; b < 4; b++) begin
      if ((m0 && w_be0[b]) || (m1 && w_be1[b]))      begin h[b] = 1'b1; d[b*8 +: 8] = w_d[b*8 +: 8]; end
      else if ((m2 && l_be0[b]) || (m3 && l_be1[b])) begin h[b] = 1'b1; d[b*8 +: 8] = l_d[b*8 +: 8]; end
    end
    return {h, d};
  endfunction
  logic [35:0] fw0;
  always_comb fw0 = fwdw(0);
  logic [35:0] fw1;
  always_comb fw1 = fwdw(1);
  // an offset match in another page (the forwarded data is wrong): the load waits
  function automatic logic fpbad(input int k, input logic [31:12] pg_k);
    return (w_v    && fq_w[k][0] && |w_be0 && pg_k != w_a0[31:12]) ||
           (w_v    && fq_w[k][1] && |w_be1 && pg_k != w_a1[31:12]) ||
           (l_st_v && fq_l[k][0] && |l_be0 && pg_k != l_a0[31:12]) ||
           (l_st_v && fq_l[k][1] && |l_be1 && pg_k != l_a1[31:12]);
  endfunction
  logic fbad;
  always_comb fbad = fpbad(0, p_a0[31:12]) || (m_two && fpbad(1, p_a4[31:12]));
  // lanes -> load bytes (byte k of the load is lane m_lin[1:0] + k of the word pair)
  wire [7:0]  fh8 = {fw1[35:32], fw0[35:32]};
  wire [63:0] fd8 = {fw1[31:0], fw0[31:0]};
  assign fhit = 4'(fh8 >> m_lin[1:0]);
  wire [31:0] fdat = 32'(fd8 >> {m_lin[1:0], 3'b000});
`ifdef SIM
  // the full-address forwarding it replaces: same bytes wherever the load does not wait
  function automatic logic [35:0] fwdr(input logic [31:2] a);
    logic [3:0]  h;
    logic [31:0] d;
    h = '0; d = '0;
    for (int b = 0; b < 4; b++) begin
      if (w_v && a == w_a0 && w_be0[b])           begin h[b] = 1'b1; d[b*8 +: 8] = w_d[b*8 +: 8]; end
      else if (w_v && a == w_a1 && w_be1[b])      begin h[b] = 1'b1; d[b*8 +: 8] = w_d[b*8 +: 8]; end
      else if (l_st_v && a == l_a0 && l_be0[b])   begin h[b] = 1'b1; d[b*8 +: 8] = l_d[b*8 +: 8]; end
      else if (l_st_v && a == l_a1 && l_be1[b])   begin h[b] = 1'b1; d[b*8 +: 8] = l_d[b*8 +: 8]; end
    end
    return {h, d};
  endfunction
  wire [3:0]  fr_m = szm(m_sz);
  logic [35:0] fr0, fr1;
  always_comb begin fr0 = fwdr(p_a0); fr1 = fwdr(p_a4); end
  wire [3:0]  fr_h = 4'({fr1[35:32], fr0[35:32]} >> m_lin[1:0]);
  wire [31:0] fr_d = 32'({fr1[31:0], fr0[31:0]} >> {m_lin[1:0], 3'b000});
  always_ff @(posedge clk)
    if (!rst && m_valid && mrd && !fbad && !rx && !dsaved)
      for (int k = 0; k < 4; k++)
        if (fr_m[k] && (fr_h[k] != fhit[k] || (fr_h[k] && fr_d[k*8 +: 8] != fdat[k*8 +: 8])))
          $fatal(1, "mem: offset forwarding differs from the full compare (lin %08x byte %0d)", m_lin, k);
`endif
`ifdef SIM
  logic [31:0] mb;
  always_comb
    for (int k = 0; k < 4; k++) mb[k*8 +: 8] = fhit[k] ? fdat[k*8 +: 8] : cdat[k*8 +: 8];
`endif
  // store in E: which of its (future W) entry lanes each load byte takes
  function automatic logic [15:0] fwde();
    logic [15:0] r;
    logic e0a, e1a, e0b, e1b;
    logic [2:0] p;
    logic [3:0] bm;
    r = '0;
    bm = szm(m_sz);
    e0a = e_st_v && (p_a0 == e_st_a0);          // load word 0 = store entry 0
    e1a = e_st_v && (p_a0 == e_st_a1);          // load word 0 = store entry 1
    e0b = e_st_v && (p_a4 == e_st_a0);          // load word 1 = store entry 0
    e1b = e_st_v && (p_a4 == e_st_a1);
    for (int k = 0; k < 4; k++) begin
      p = {1'b0, m_lin[1:0]} + 3'(k);
      if (bm[k]) begin
        if (!p[2]) begin
          if (e0a && e_st_be0[p[1:0]])      r[k*4 +: 4] = {1'b1, 1'b0, p[1:0]};
          else if (e1a && e_st_be1[p[1:0]]) r[k*4 +: 4] = {1'b1, 1'b1, p[1:0]};
        end else begin
          if (e0b && e_st_be0[p[1:0]])      r[k*4 +: 4] = {1'b1, 1'b0, p[1:0]};
          else if (e1b && e_st_be1[p[1:0]]) r[k*4 +: 4] = {1'b1, 1'b1, p[1:0]};
        end
      end
    end
    return r;
  endfunction
  wire [1:0] mt_m0 = mtype(p_a0);
  wire [1:0] mt_x0 = mtype(x_lin[31:2]);
  wire [1:0] mt_x1 = mtype(x_lin4);
  // (M4: an access done in M is within one line: its memory type is that of lin)
  wire cached   = mt_m0[0] && !m_pcd;
  // (paging: the page usable, the access within it (a page crossing is a line crossing), no untranslated store in E)
  // (ok_nx: except an x87 store in E waiting for its data, e_st_fx: such a store holds E, so the load
  //  is held in M (dsaved, dsok by ok_nx), waits there and takes the store's bytes by m_fwd when E
  //  moves on, instead of E's late path; without an FPU e_st_fx is 0 and ok_nx = ok_now)
  wire ok_nx    = cached && h_m && !m_xline && !rx && m_pok &&
                  !(e_st_xp && !e_st_fx) && !fbad;
  assign ok_now   = ok_nx && !e_st_fx;

  logic        dsok;
  logic [31:0] dsave;
  logic        sinv_v;               // snoop invalidation pending (applied to the tags next)
  logic [31:4] sinv_l;
  // an empty M takes the next uop from A even while E is busy (absorbs decode bubbles),
  // except when E's late load uses the D-cache read port this cycle
  assign hold_m = (hold_e && (m_valid || x_act)) || m_rp;
  // (decode's copy, kept apart from hold_m's ~1,000 clock enables: hold_e -> decode's
  //  A registers / D1 state was hold_m (fo 1,025) -> hold_a2 (585) -> decode)
  (* keep = "true" *) wire hold_m_dk = (hold_e_d && (m_valid || x_act)) || m_rp;
  assign hold_m_d = hold_m_dk;
  assign m_adv  = m_valid && !hold_e && !m_rp;
  // (a line invalidation while the data is held, or still on its way to the tags, makes
  // it stale: the page walker's A / D writes are older than the load (in E, holding M);
  // DMA snoops: conservative.  E then reads it through the late port.)
  always_ff @(posedge clk) begin
    if (rst || flush_e || m_adv) dsaved <= 1'b0;
    else if (m_valid && mrd && hold_e && !dsaved && !rx && !m_rp) begin
      dsaved <= 1'b1;
      dsok   <= ok_nx && !snp_v && !sinv_v;
      dsave  <= m_data;           // (= the cache / forwarded bytes: dsaved is clear)
    end else if (snp_v) dsok <= 1'b0;
  end
  // M's load data in one AND-OR per byte: the ways' bytes (selected by the partial tag compare alone: M4, the access is
  // in lin's line, the select is per way), the forwarded bytes and the saved data (their selects are early).  Was:
  // bank select -> per-byte line select -> way AND-OR -> forwarding mux -> saved-data mux, the CPU's worst path (M1)
  // (levels: tag RAM -> bit-pair compare -> partial tag hit -> 3 partial ORs (ways 0-2, 3-5, 6-7) -> the forwarded /
  //  saved byte or the OR; keep: Quartus otherwise merges the selects into more levels)
  (* keep *) wire [3:0]  mxs = fhit | {4{dsaved}};
  (* keep *) wire [31:0] mx  = dsaved ? dsave : fdat;
  (* keep *) logic [31:0] mo0, mo1, mo2;
  always_comb begin
    mo0 = '0; mo1 = '0; mo2 = '0;
    for (int k = 0; k < 4; k++)
      for (int w = 0; w < NW; w++) begin
        if (w < 3)      mo0[k*8 +: 8] = mo0[k*8 +: 8] | ({8{mpv[w]}} & wd[w][k*8 +: 8]);
        else if (w < 6) mo1[k*8 +: 8] = mo1[k*8 +: 8] | ({8{mpv[w]}} & wd[w][k*8 +: 8]);
        else            mo2[k*8 +: 8] = mo2[k*8 +: 8] | ({8{mpv[w]}} & wd[w][k*8 +: 8]);
      end
  end
  always_comb
    for (int k = 0; k < 4; k++) m_data[k*8 +: 8] = mxs[k] ? mx[k*8 +: 8] : (mo0[k*8 +: 8] | mo1[k*8 +: 8] | mo2[k*8 +: 8]);
`ifdef SIM
  // the same data as the select chain it replaces, every cycle
  always_ff @(posedge clk)
    if (!rst && m_data != (dsaved ? dsave : mb)) $fatal(1, "mem: M1 load data differs (%08x)", m_lin);
`endif
  assign m_ldwait = mrd && (dsaved ? (!dsok || e_st_fx) : !ok_now);
  // (not gated by the hit check: a load that misses is re-read later anyway)
  always_comb m_fwd    = mrd ? fwde() : 16'h0;

  // ---------------------------------------------------------------- E late port results
  // (M4: a line-crossing load's second pass (e_thi) has the first line's hit from the first, xh_lo)
  wire   xl_h     = e_thi ? xh_lo : xh0;
  assign x_hit    = xl_h && (e_thi ? xh0 : !x_xline);
  always_comb for (int k = 0; k < 4; k++) x_hb[k] = x_xl[k] ? (e_thi && xh0) : xl_h;
  assign x_cached = mt_x0[0] && (mt_x1[0] || !x_two) && !x_pcd;

  // ---------------------------------------------------------------- replacement (tree PLRU)
  // The tree bits of a set in one RAM, written read-modify-write through a port at
  // the write address (only the bits on the access's path change); read when
  // choosing a victim.
  // Updated (one cycle late) on M load hits and on fills.
  localparam int PB = (NW > 1) ? NW - 1 : 1;
  localparam int PD = (NW > 1) ? $clog2(NW) : 1;   // tree levels
  logic          pu_v;
  logic [SETB-1:0] pu_set;
  logic [2:0]    pu_way;
  logic [PB-1:0] pl_rd;
  logic [SETB-1:0] pl_ra;
  logic [PB-1:0] pl_cur, pl_wd;
  // node n's children: 2n + 1 (way bit 0), 2n + 2 (way bit 1); level l decides way bit PD-1-l
  always_comb begin
    int n;
    pl_wd = pl_cur;
    n = 0;
    if (NW > 1)
      for (int l = 0; l < PD; l++) begin
        pl_wd[n] = !pu_way[PD-1-l];          // point away from the accessed way
        n = 2 * n + 1 + pu_way[PD-1-l];
      end
  end
  tetrium_lutram #(.AW(SETB), .DW(PB), .NR(2)) u_pl (
      .clk(clk), .clr(rst), .we(pu_v), .waddr(pu_set), .wdata(pl_wd),
      .raddr({pu_set, pl_ra}), .rdata({pl_cur, pl_rd}));
  function automatic logic [2:0] plru_victim(input logic [PB-1:0] b);
    logic [2:0] v;
    int n;
    v = '0; n = 0;
    if (NW > 1)
      for (int l = 0; l < PD; l++) begin
        v[PD-1-l] = b[n];
        n = 2 * n + 1 + b[n];
      end
    return v;
  endfunction

  // ---------------------------------------------------------------- fills
  // Early restart: E goes on once its bytes are in, M loads run while the rest of the line
  // comes in, so the victim's tag is written invalid first (in the first fill cycle; the
  // request waits while a snoop has the tag port), before any of its rows is overwritten.
  localparam bit ER = `DC_ER;
  logic        fvi;                  // victim tag invalidation pending
  logic [6:2]  fcw;
  assign fill_line   = fl;
  assign fill_cw     = fcw;
  assign fill_req    = (st == S_FILL) && !(fvi && sinv_v);
  assign x_fbg       = (st == S_FILL) || (st == S_FILLTAG);
  // (the line's offset in the page alone, from E registers: a store to that offset in another
  // page waits too; both words, a word in the next line included; and while the victim's tag
  // is not invalidated yet, any store)
  assign x_fsame     = !`DC_STF || fvi || (e_st_a0[11:LB] == fl[11:LB]) || (e_st_a1[11:LB] == fl[11:LB]);
  assign x_fvi       = !`DC_STF || fvi;
  // a snoop of the line being filled (its data may predate the DMA write): the fill's
  // tag is written invalid and the waiting load re-reads (misses, fills again)
  logic        fsn;
  wire         fsn_now = snp_v && (snp_line[31:LB] == fl[31:LB]);
  // the pending invalidation goes first; the fill's tag write waits for it
  wire         ftag = (st == S_FILLTAG) && !sinv_v;
  logic        ia_pend;
  assign inv_busy = ia_pend || (st == S_INIT);
  // the missing line of the waiting load and its set's valid ways
  always_ff @(posedge clk) if (rx && x_act && !e_thi) xh_lo <= xh0;    // (the first tag pass)
                           else if (m_adv) xh_lo <= 1'b0;
  wire [31:2]   mline = pfl ? pf_wa : xh_lo ? x_lin4 : x_lin[31:2];
  wire [NW-1:0] mval  = vb[NW +: NW];      // (the E port reads mline's set: L_FW, DC_PF's lookup)
  assign pl_ra = mline[WAYB-1:LB];
  always_comb begin
    for (int k = 0; k < 4; k++) begin
      logic [LB-1:0] o;               // byte k's offset in its line
      o = x_lin[LB-1:0] + LB'(k);
      // (the missing line: the second one if the first hit)
      x_fcov[k] = ER && filling && fill_we && (x_xl[k] == xh_lo) &&
                  (fill_row[LB-4:0] == o[LB-1:3]) && fill_hm[o[2]];
      x_fdat[k*8 +: 8] = fill_data[o[2:0]*8 +: 8];
    end
  end
  logic [2:0] vict;
  // (the valid way with the line's partial tag, ~3 % of the fills; DC_PF's lookup: in the same cycle)
  // (M3a: in the first cycle after E skipped its re-read, the ways M saw; then the late port's, read in every x_tb cycle)
  logic xs1;
  logic [NW-1:0] xm_pv;
  always_ff @(posedge clk) xs1 <= x_skip;
  wire [NW-1:0] mpv_f = pfl ? epv : xs1 ? xm_pv : xh_lo ? epv_qh : epv_ql;
  always_comb begin
    vict = plru_victim(pl_rd);
    for (int w = NW - 1; w >= 0; w--) if (!mval[w]) vict = 3'(w);    // an empty way first
    if (|mpv_f) vict = wenc(mpv_f);
  end
`ifdef SIM
  // (no valid way but the victim has the partial tag of the line to be filled)
  always_ff @(posedge clk)
    if (!rst && st == S_RUN && x_fill)
      for (int w = 0; w < NW; w++)
        if (vict != 3'(w) && mval[w] && epv[w])
          $fatal(1, "mem: the victim leaves another way with the line's partial tag (%08x)", {mline, 2'b00});
`endif
  always_comb begin
    tag_we = 1'b0;
    tag_wv = '0; tag_wa = fl[WAYB-1:LB]; tag_wd = {1'b1, fl[31:WAYB]};
    if (st == S_INIT) begin
      tag_we = 1'b1; tag_wv = '1; tag_wa = init_cnt; tag_wd = '0;
    end else if (sinv_v) begin
      tag_we = 1'b1; tag_wv = '1; tag_wa = sinv_l[WAYB-1:LB]; tag_wd = '0;
    end else if (st == S_FILLTAG) begin
      tag_we = 1'b1; tag_wv[fw] = 1'b1; tag_wd = {!(fsn || fsn_now), fl[31:WAYB]};
    end else if (fvi) begin
      tag_we = 1'b1; tag_wv[fw] = 1'b1; tag_wd = '0;
    end
  end
  assign x_fill_done = ftag;
  // ---------------------------------------------------------------- M3: M's clean miss, the running fill's words
  // (a) M's check of a load that misses cleanly (cacheable, page usable, no store conflict, M's own read cycle, no saved
  //     data) is registered when the uop moves to E with its per-byte line hits and the valid ways with its missing line's
  //     partial tag (the victim choice); any tag write after the check (fill tag, victim / snoop invalidation, INVD
  //     sweep) voids it.  E then requests the fill without re-reading (L_WAIT -> L_FW), 3 cycles per fill.
  wire tag_wr = tag_we;
  logic xm_v;
  always_ff @(posedge clk) begin
    if (rst || flush_e) xm_v <= 1'b0;
    // (M4: M checks lin's line alone: a load within it)
    else if (m_adv) xm_v <= mrd && !dsaved && !rx && cached && m_pok && !m_xline && !e_st_xp && !fbad && !h_m && !tag_wr;
    else if (tag_wr) xm_v <= 1'b0;
    if (m_adv) xm_pv <= mpv;
  end
  assign x_mcl = xm_v;
  assign x_mhb = 4'h0;              // (the load's line missed: no byte hit)
  // (b) the words of the line being filled written so far (registered: a word written in the read's own cycle is not
  //     counted, the RAM's mixed-port read-during-write).  A late load whose line is being filled hits the fill's way
  //     for the words it needs (fj_lo / fj_hi in the tag check, x_hit / x_hb / xq_*); in L_FW it re-reads as soon as
  //     they are written (x_frdy) instead of waiting for the end of the fill.  No store reaches the line during the fill
  //     (x_fsame), the older ones were drained before it was requested; a snoop of the line voids it.
  localparam int LW = `LINE_B / 4;
  logic [LW-1:0] fwr;
  always_ff @(posedge clk)
    if (!filling) fwr <= '0;
    else if (fill_we) begin
      fwr[{fill_row[LB-4:0], 1'b0}] <= fwr[{fill_row[LB-4:0], 1'b0}] || fill_hm[0];
      fwr[{fill_row[LB-4:0], 1'b1}] <= fwr[{fill_row[LB-4:0], 1'b1}] || fill_hm[1];
    end
  wire fj_ok = ER && filling && !fvi && !fsn && !fsn_now;
  wire fj_l0 = x_lin[31:LB] == fl[31:LB];
  wire fj_l1 = x_lin4[31:LB] == fl[31:LB];
  always_comb begin
    fj_lo = fj_ok && fj_l0 && fwr[x_lin[LB-1:2]] && (!x_two || !fj_l1 || fwr[x_lin4[LB-1:2]]);
    fj_hi = fj_ok && fj_l1 && fwr[x_lin4[LB-1:2]];
  end
  assign x_frdy = xh_lo ? fj_hi : fj_lo;
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && x_skip && !xm_v) $fatal(1, "mem: M3 skip without a valid M check");
  // the joined bytes (late port data the cycle after the tag check) are what the fill wrote
  logic [31:0] fsh [LW];
  logic        fj_q, fjl_q, fjh_q;
  wire  [3:0]  xs_bm = szm(x_sz);
  always_ff @(posedge clk) begin
    if (filling && fill_we) begin
      if (fill_hm[0]) fsh[{fill_row[LB-4:0], 1'b0}] <= fill_data[31:0];
      if (fill_hm[1]) fsh[{fill_row[LB-4:0], 1'b1}] <= fill_data[63:32];
    end
    fj_q <= !rst && rx && x_act && x_tb && (e_thi ? fj_hi : fj_lo); fjl_q <= fj_lo && !e_thi; fjh_q <= fj_hi && e_thi;
    if (fj_q)
      for (int k = 0; k < 4; k++) begin
        logic [LB-1:0] o;
        o = x_lin[LB-1:0] + LB'(k);
        if (xs_bm[k] && (x_xl[k] ? fjh_q : fjl_q) && x_data[k*8 +: 8] != fsh[o[LB-1:2]][o[1:0]*8 +: 8])
          $fatal(1, "mem: joined fill byte %0d differs (%08x)", k, x_lin);
      end
  end
`endif
`ifdef SIM
  // a line is never filled while present (two ways would hold it)
  always_ff @(posedge clk)
    if (!rst && st == S_RUN && x_fill && |hv(mline)) $fatal(1, "mem: fill of a line already present (%08x)", {mline, 2'b00});
  // (M4: the E port reads the missing line's set as E asks for the fill: its valid ways, the victim)
  always_ff @(posedge clk)
    if (!rst && st == S_RUN && x_fill && (te_rv != lset(mline) || e_thi != xh_lo)) $fatal(1, "mem: E port row is not the missing line's (%08x)", {mline, 2'b00});
  always_ff @(posedge clk)
    if (!rst && pfl && x_fill) $fatal(1, "mem: prefetch lookup while E requests a fill");
`endif

  always_ff @(posedge clk) begin
    // PLRU update: the filled way, else the way a load hit in M
    pu_v   <= !rst && (ftag || (m_valid && mrd && h_m && !rx && !m_rp));
    pu_set <= (st == S_FILLTAG) ? fl[WAYB-1:LB] : m_lin[WAYB-1:LB];
    pu_way <= (st == S_FILLTAG) ? fw : wenc(mhv);
    if (rst) begin
`ifdef SIM
      st <= S_RUN;
`else
      st <= S_INIT;
`endif
      init_cnt <= '0;
      sinv_v   <= 1'b0;
      ia_pend  <= 1'b0;
      fvi      <= 1'b0;
      pf_pend  <= 1'b0;
      pf_fill  <= 1'b0;
    end else begin
      if (fvi && !sinv_v) fvi <= 1'b0;
      if (inv_all) ia_pend <= 1'b1;
      // the next line after a demand fill (same page); a later demand fill replaces it
      if (ftag && PF && !pf_fill && fl[11:LB] != '1) begin
        pf_pend <= 1'b1;
        pf_wa   <= {fl[31:LB] + 1'b1, (LB-2)'(0)};
      end else if (pfl || ia_pend) pf_pend <= 1'b0;
      // snoop (DMA, walker write): invalidate all ways of the set (conservative), the cycle after it
      // (it has the tag port first: a new snoop never replaces one not yet applied)
      if (snp_v) begin sinv_v <= 1'b1; sinv_l <= snp_line; end
      else if (st != S_INIT) sinv_v <= 1'b0;
      if (st == S_RUN) fsn <= 1'b0;
      else if (fsn_now) fsn <= 1'b1;
      case (st)
        S_INIT: begin
          init_cnt <= init_cnt + 1'b1;
          if (&init_cnt) st <= S_RUN;
        end
        S_RUN: if (x_fill || (pfl && !ia_pend && !x_cd && !xh0)) begin
          st  <= S_FILL;
          fl  <= mline[31:4];
          fcw <= mline[6:2];
          fw  <= vict;
          fw1h <= NW'(1) << vict;
          fvi <= ER;
          pf_fill <= !x_fill;
        end else if (ia_pend) begin               // (a requested fill first: E waits for it)
          st       <= S_INIT;
          init_cnt <= '0;
          ia_pend  <= inv_all;
        end
        S_FILL: if (fill_done) st <= S_FILLTAG;
        default: if (!sinv_v) st <= S_RUN;      // S_FILLTAG: tag written this cycle
      endcase
    end
  end
endmodule
