// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 ZbuntowanyKamulec
// Tetrium paging unit: L2 TLB, D-TLB, page walker, TLB test registers TR6 / TR7
//  * L2 TLB: 2^L2TLB_AB entries in 4 ways (default 256 sets x 4), set = linear[12 +: L2S],
//    tag = the bits above, one block RAM per way: {A, B, V, tag, ppn, U, W, D, PCD, PWT}.
//    U / W are the combined (most restrictive) PDE and PTE bits.  It holds code and data
//    pages; the D-TLB (here) and the I-TLB (tetrium_fetch) are in front of it and need not
//    be subsets of it.
//  * pseudo-LRU replacement (3 bits per set, an invalid way first) as on the i486, kept in
//    the ways' A / B bits so that a touch rewrites only the touched way's word:
//      B0 = A0 ^ A1 ^ A2 ^ A3, B1 = B(way 0) ^ B(way 1), B2 = B(way 2) ^ B(way 3).
//    Touched by walker fills, TR6 writes and TR6 lookup hits (not by translations).
//  * one read port, the address one cycle and the compare in the next: K (walker, TR6,
//    INVLPG) before D (M-stage replay of a D-TLB miss; it waits while K is active)
//  * reset and a CR3 write clear it, one set per cycle.  Sets not cleared yet hold stale
//    entries: a lookup there is a miss, a walk's entry is lost with them (the D-TLB / I-TLB
//    get it), MOV TRn waits for the end (agu).
//  * a read of the address written in the same cycle is undefined (block RAM without a
//    bypass): none is used (D waits for a write; the set being cleared counts as not cleared)
//  * D-TLB (checked in A2 for the primary and secondary address): 2^DTLB_SB sets x
//    DTLB_WAYS ways (default 16 x 2), set = linear[12 +: DTLB_SB].  Loaded by M replay hits
//    and E's walks; INVLPG, a CR3 write, a TR6 write, a CR0 write or a change of A20M# drop
//    all of it.
//  * walker: one request at a time (E before F): L2 TLB lookup; if it misses, lacks the
//    rights or a write needs D, the page tables are read and updated over the bus
//    (uncached, locked, after the store buffer has drained), the entry is written and
//    the checks are redone on the walked bits.  Accessed / dirty bits are written
//    only when they change; the written word's line is invalidated in both caches.
//    (Not through the D-cache: with CR0.CD = NW = 1 a page-table write that only hit the
//    cache is not seen by a walk, where a 486 reads the cached entry; README.)
//  * TR6 / TR7: write (C = 0) and lookup (C = 1) of the L2 TLB as in the i486 manual (10.6),
//    whose TLB has 8 sets (here linear[19:12] selects one of 256): a write places the entry
//    in the way TR7.REP (TR7.PL set) or the replacement way; a lookup matches the tag, V
//    and the attribute bit pairs and reports PA, PCD, PWT, the LRU bits before the lookup
//    (TR7[9:7] = B2 B1 B0), PL (hit) and REP (way).
`include "tetrium_cfg.svh"
module tetrium_mmu (
    input  logic        clk,
    input  logic        rst,
    input  logic        wp,              // CR0.WP
    input  logic        a20m,            // A20M#: physical address bit 20 forced to 0
    input  logic [31:12] cr3,
    // TLB management (from E, serializing instructions)
    input  logic        flush_all,       // CR3 write (MOV, task switch)
    input  logic        invlpg_v,
    input  logic [31:12] invlpg_a,
    input  logic        lp_kill,         // CR0 write: drop the I-TLB and the D-TLB
    // test registers
    input  logic        tr_we,           // MOV TRn, r (n = 6, 7)
    input  logic        tr_sel7,         //   TR7 (else TR6)
    input  logic [31:0] tr_d,
    output logic [31:0] tr6,
    output logic [31:0] tr7,
    // D port (M-stage replay lookup)
    input  logic [31:12] dl_a,
    input  logic        dl_req,          // lookup of dl_a wanted (held until dl_gnt)
    output logic        dl_gnt,          // its result is valid this cycle (else the replay waits)
    output logic        dl_hit,
    output logic [24:0] dl_e,
    input  logic        dl_user,         // rights of the replayed access (computed per way)
    input  logic        dl_wr,
    output logic        dl_okp,          //   hit with the rights (and D) of that access
    output logic        dl_okw,          //   hit with write rights and D (its secondary store)
    output logic        l2_clr,          // the L2 TLB is being cleared (reset, CR3 write): MOV TRn waits in M
    // D-TLB (checked in A2): 2^DTLB_SB sets x DTLB_WAYS ways, flattened
    // [set * DTLB_WAYS + way]: {valid, entry, linear[14:12]}
    output logic [(1<<`DTLB_SB)*`DTLB_WAYS-1:0]    dt_v,
    output logic [(1<<`DTLB_SB)*`DTLB_WAYS*42-1:0] dt_e,
    output logic [(1<<`DTLB_SB)*`DTLB_WAYS*3-1:0]  dt_lo,
    output logic        dt_we,           // entry write (A keeps LUT RAM copies of the entries)
    output logic [4:0]  dt_wa,           //   entry index [set * DTLB_WAYS + way]
    output logic [41:0] dt_wd,
    input  logic [1:0]    dt_tv,           // D-TLB hits used (uop leaving M): {secondary, primary}
    input  logic [9:0]    dt_tsw,          //   entry index each
    input  logic        lpp_ld,          // load the D-TLB from {lp_vpn, lp_e}
    input  logic        lps_ld,
    input  logic [31:12] lp_vpn,
    input  logic [24:0] lp_e,
    output logic        lpf_kill,        // drop the I-TLB: flush / INVLPG / TR6 write / CR0 write / A20M# change
    // walker requests: E (data) and F (code)
    input  logic        e_req,
    input  logic [31:12] e_a,
    input  logic        e_wr,
    input  logic        e_user,          // CPL 3 and not an implicit supervisor access
    input  logic        e_cpl3,          // error code U/S
    output logic        e_done,          // one cycle: the walk for E is done (w_ok / w_err / w_e)
    input  logic        f_req,
    input  logic [31:12] f_a,
    input  logic        f_user,
    output logic        f_acc,           // the F request is taken this cycle
    output logic        f_done,
    output logic        w_ok,
    output logic [2:0]  w_err,           // #PF error code {U/S, W/R, P}
    output logic [24:0] w_e,
    // bus (BIU single 32-bit access)
    input  logic        io_ok,           // W and the store buffer are empty
    input  logic        psn_blk,         // the last write's line has not reached the caches yet (an external snoop went first)
    output logic        pw_req,
    output logic        pw_we,
    output logic        pw_lock,
    output logic [31:2] pw_adr,
    output logic [31:0] pw_wdat,
    input  logic        pw_done,
    input  logic [31:0] pw_rdata,
    output logic        snp_v,           // invalidate the written line in both caches
    output logic [31:4] snp_line
);
  // entry without its page: {ppn, U, W, D, PCD, PWT}; the D-TLB's have linear[31:15] on top
  localparam int E_PPN = 5, E_U = 4, E_W = 3, E_D = 2, E_PCD = 1, E_PWT = 0;
  function automatic logic [16:0] etag(input logic [41:0] e); return e[41:25]; endfunction

  // ---------------------------------------------------------------- L2 TLB arrays
  localparam int L2S = `L2TLB_AB - 2;                  // set index bits (4 ways)
  localparam int L2T = 20 - L2S;                       // tag bits
  localparam int L2D = L2T + 28;                       // word: {A, B, V, tag, 25 entry bits}
  initial assert (`L2TLB_AB >= 3) else $error("L2TLB_AB must be at least 3 (4 ways)");
  // K port address, one register: TR6's / INVLPG's page (the operation takes the three cycles
  // after the input), the page of the walk until its end
  logic [31:12] kaq;
  logic        k_use;                                  // K's address cycle (registered)
  logic        k_dat;                                  //   its data cycle
  logic [31:12] t_a;                                   // the page looked up: K's (k_use), else D's
  assign t_a = k_use ? kaq : dl_a;
  logic [3:0][L2D-1:0] rd;                             // [way]: the words of the set read
  logic [3:0]  t_we;                                   // write port: ways
  logic [L2S-1:0] t_wa;
  logic [3:0][L2D-1:0] t_wd;
  genvar gw;
  generate
  for (gw = 0; gw < 4; gw = gw + 1) begin : g_way
    logic [L2D-1:0] r1;
    tetrium_bram #(.AW(L2S), .DW(L2D)) u_t (
        .clk(clk), .re(1'b1), .raddr(t_a[12 +: L2S]), .rdata(r1), .we(t_we[gw]), .waddr(t_wa), .wdata(t_wd[gw]));
    assign rd[gw] = r1;
  end
  endgenerate

  // ---------------------------------------------------------------- clear
  // A set is cleared when its number is below l2_cnt; the one written in the read's cycle and
  // those after it are not used (t_ok, registered with the read address)
  logic [L2S-1:0] l2_cnt;
  logic        clr_w;                                  // the write port clears set l2_cnt this cycle
  logic        t_ok;                                   // the words read are the L2 TLB's entries
  always_ff @(posedge clk) begin
    if (rst || flush_all) begin l2_clr <= 1'b1; l2_cnt <= '0; end
    else if (clr_w) begin l2_cnt <= l2_cnt + 1'b1; if (&l2_cnt) l2_clr <= 1'b0; end
    t_ok <= !flush_all && (!l2_clr || (t_a[12 +: L2S] < l2_cnt));
  end

  // ---------------------------------------------------------------- lookup (data cycle)
  function automatic logic perm_ok(input logic [4:0] a, input logic user, input logic wr);
    return !(user && !a[E_U]) && !(wr && !a[E_W] && (user || wp));
  endfunction
  // attribute pair match (Table 10-4): 00 never, 01 bit clear, 10 bit set, 11 either
  function automatic logic pmatch(input logic [1:0] pr, input logic b);
    return pr[1] && b || pr[0] && !b;
  endfunction
  logic [31:0] tr6_q, tr7_q;
  assign tr6 = tr6_q;
  assign tr7 = tr7_q;
  logic [31:12] t_aq;                                  // the page looked up (t_a a cycle later)
  logic        kd_tlk, kd_twr, kd_inv;                 // data cycle of a TR6 lookup / TR6 write / INVLPG
  logic        rq_wr, rq_user;                         // the walk's access
  logic [3:0]  th;                                     // per way: holds the page (a TR6 lookup: matches)
  logic        t_hit, t_okp, t_okw;                    //   with the rights (and D) of the access / of a write
  logic [1:0]  t_way;
  logic [24:0] t_e;                                    // its entry without the tag
  logic [7:0]  t_ab;                                   // {A, B} per way (a set not cleared yet: 0)
  wire         t_user = k_dat ? rq_user : dl_user;
  wire         t_wr   = k_dat ? rq_wr : dl_wr;
  // (registered: D holds its address from the address cycle until dl_gnt, so t_a of the cycle before is dl_a; the compare
  //  does not wait for the agu's select of it)
  // (K's data cycle: t_ar is kaq, which holds from its input until its write)
  logic [31:12] t_ar;
  always_ff @(posedge clk) t_ar <= t_a;
  assign t_aq = t_ar;
`ifdef SIM
  always_ff @(posedge clk) if (!rst && dl_gnt && dl_req && !k_dat && t_ar != dl_a) $fatal(1, "mmu: D page changed before its data cycle");
  always_ff @(posedge clk) if (!rst && k_dat && t_ar != kaq) $fatal(1, "mmu: K page changed before its data cycle");
`endif
  always_comb begin
    t_okp = 1'b0; t_okw = 1'b0;
    for (int i = 0; i < 4; i++) begin
      th[i] = (rd[i][25 +: L2T] == t_aq[31 -: L2T]) &&
              (kd_tlk ? (rd[i][L2D-3] == tr6_q[11]) && pmatch(tr6_q[10:9], rd[i][E_D]) &&
                        pmatch(tr6_q[8:7], rd[i][E_U]) && pmatch(tr6_q[6:5], rd[i][E_W])
                      : (rd[i][L2D-3] && t_ok));
      t_okp |= th[i] && perm_ok(rd[i][4:0], t_user, t_wr) && (!t_wr || rd[i][E_D]);
      t_okw |= th[i] && perm_ok(rd[i][4:0], t_user, 1'b1) && rd[i][E_D];
      t_ab[2*i +: 2] = rd[i][L2D-1 -: 2] & {2{t_ok}};
    end
    t_hit = |th;
    t_way = th[0] ? 2'd0 : th[1] ? 2'd1 : th[2] ? 2'd2 : 2'd3;
    t_e   = rd[t_way][24:0];
  end
  // physical page as used (A20M#: bit 20 masked; the L2 TLB keeps the entry as written)
  function automatic logic [24:0] am(input logic [24:0] e);
    logic [24:0] r;
    r = e;
    r[E_PPN + 8] = e[E_PPN + 8] && !a20m;
    return r;
  endfunction

  // pseudo-LRU: touching way w points away from it; victim: an invalid way first
  function automatic logic [2:0] lru_of(input logic [7:0] ab);     // {B2, B1, B0}
    return {ab[4] ^ ab[6], ab[0] ^ ab[2], ab[1] ^ ab[3] ^ ab[5] ^ ab[7]};
  endfunction
  function automatic logic [2:0] touch(input logic [2:0] b, input logic [1:0] w);
    logic [2:0] r;
    r = b;
    r[0] = !w[1];
    if (!w[1]) r[1] = !w[0]; else r[2] = !w[0];
    return r;
  endfunction
  logic [2:0]  t_lru;
  logic [1:0]  t_vic;
  always_comb begin
    t_lru = lru_of(t_ab);
    t_vic = t_lru[0] ? {1'b1, t_lru[2]} : {1'b0, t_lru[1]};
    for (int i = 3; i >= 0; i--) if (!(rd[i][L2D-3] && t_ok)) t_vic = 2'(i);
  end

  // D port: a lookup's address cycle is one without K activity; its data cycle is dl_gnt
  logic        ka_wr;                                  // K writes an entry this cycle (after its data cycle / W_FIN)
  always_ff @(posedge clk) dl_gnt <= !rst && dl_req && !dl_gnt && !k_use && !k_dat && !ka_wr;
  assign dl_hit = t_hit;
  assign dl_okp = t_okp;
  assign dl_okw = t_okw;
  always_comb dl_e   = am(t_e);

  // ---------------------------------------------------------------- K: walker, TR6, INVLPG
  typedef enum logic [3:0] {W_IDLE, W_LK, W_LK2, W_DR, W_PDE, W_PTE, W_WPDE, W_WPTE, W_FIN, W_DONE} ws_t;
  ws_t ws;
  logic        rq_f;               // request from F
  logic        rq_cpl3;
  logic [31:0] pde, pte;
  logic        r_ok;
  logic [2:0]  r_err;
  // TR6 write / lookup and INVLPG (both serializing): input - address cycle - data cycle -
  // write; a TR6 lookup's results are in TR6 / TR7 from the fourth cycle after the input
  logic        ka_tlk, ka_twr, ka_inv;                 // address cycle of a TR6 lookup / TR6 write / INVLPG
  logic        kr_tlk, kr_inv;                         // write cycle of ...
  logic        kr_hit;                                 //   the lookup matched
  logic [1:0]  kw;                                     // way: the hit's, TR7.REP, else the victim
  logic [3:0]  k_wen;                                  // ways written this cycle
  logic        k_wv;                                   //   with this valid bit
  logic [7:0]  ab_q;                                   // the set's A / B bits
  // the entry of the walk / to write: valid for the cycle after its load, else 0 (so a clear writes 0)
  logic [24:0] r_e;
  logic        r_ld;                                   // r_e was loaded last cycle
  logic        l2_nof;                                 // no fill for the walk in progress: flushed meanwhile
  wire         kblk  = tr_we || invlpg_v || k_use || k_dat;    // (no walk accepted meanwhile)
  wire         w_acc = (ws == W_IDLE) && (e_req || f_req) && !kblk;
  wire [24:0]  wk_e  = {pte[31:12], pde[2] & pte[2], pde[1] & pte[1], pte[6] | rq_wr, pte[4], pte[3]};
  always_ff @(posedge clk) begin
    if (tr_we) kaq <= tr_d[31:12];
    else if (invlpg_v) kaq <= invlpg_a;
    else if (w_acc) kaq <= e_req ? e_a : f_a;
    ka_tlk <= !rst && tr_we && !tr_sel7 && tr_d[0];
    ka_twr <= !rst && tr_we && !tr_sel7 && !tr_d[0];
    ka_inv <= !rst && invlpg_v;
    k_use  <= !rst && (tr_we || invlpg_v || w_acc);
    k_dat  <= !rst && k_use;
    kd_tlk <= !rst && ka_tlk; kd_twr <= !rst && ka_twr; kd_inv <= !rst && ka_inv;
    kr_tlk <= !rst && kd_tlk; kr_inv <= kd_inv;
    if (k_dat) begin
      kw     <= (kd_twr && tr7_q[4]) ? tr7_q[3:2] : (t_hit && !kd_twr) ? t_way : t_vic;
      kr_hit <= t_hit;
      ab_q   <= t_ab;
    end
    // (a walk's entry: after W_FIN, in the way that held the page with too few rights or the victim)
    for (int i = 0; i < 4; i++)
      k_wen[i] <= !rst && (kd_inv ? th[i] :
                           kd_tlk ? (t_hit && t_way == 2'(i)) :
                           kd_twr ? ((tr7_q[4] ? tr7_q[3:2] : t_vic) == 2'(i)) :
                           (ws == W_FIN) && !l2_nof && kw == 2'(i));
    k_wv  <= (ws == W_FIN) || ((kd_tlk || kd_twr) && tr6_q[11]);
    r_ld  <= k_dat || (ws == W_FIN);
    if (!(k_dat || (ws == W_FIN))) r_e <= '0;
    else r_e <= (ws == W_FIN) ? wk_e :
                kd_twr ? {tr7_q[31:12], tr6_q[8], tr6_q[6], tr6_q[10], tr7_q[11:10]} : t_e;
    // (a set not cleared yet takes the entry too: its clear, still to come, drops it)
    if (ws == W_IDLE) l2_nof <= 1'b0;
    else if (flush_all) l2_nof <= 1'b1;
  end
  // write port: K's entry, else the clear
  assign ka_wr = |k_wen;
  assign clr_w = l2_clr && !r_ld;
  always_comb begin
    t_wa = clr_w ? l2_cnt : kaq[12 +: L2S];
    for (int i = 0; i < 4; i++) begin
      logic a, b;
      // INVLPG: the way's A / B bits as they are; else the way is touched
      a = kr_inv ? ab_q[2*i+1] : ((i < 2) ^ ab_q[2*((i+1)&3)+1] ^ ab_q[2*((i+2)&3)+1] ^ ab_q[2*((i+3)&3)+1]);
      b = kr_inv ? ab_q[2*i]   : (((i & 1) == 0) ^ ab_q[2*(i^1)]);
      t_we[i] = clr_w || k_wen[i];
      t_wd[i] = {{a, b} & {2{!clr_w}}, k_wv, kaq[31 -: L2T] & {L2T{!clr_w}}, r_e};
    end
  end

  // ---------------------------------------------------------------- walker outputs, bus
  assign f_acc    = w_acc && !e_req;
  assign e_done   = (ws == W_DONE) && !rq_f;
  assign f_done   = (ws == W_DONE) && rq_f;
  assign w_ok     = r_ok;
  assign w_err    = r_err;
  always_comb w_e      = am(r_e);
  // (psn_blk is 0 before the walk's first write: W_FIN of the walk before waited for it)
  assign pw_req   = pw_lock && !psn_blk;
  assign pw_we    = (ws == W_WPDE) || (ws == W_WPTE);
  wire [31:2] pw_a = (ws == W_PDE || ws == W_WPDE) ? {cr3, kaq[31:22]} : {pde[31:12], kaq[21:12]};
  assign pw_adr   = {pw_a[31:21], pw_a[20] && !a20m, pw_a[19:2]};
  assign pw_wdat  = (ws == W_WPDE) ? (pde | 32'h20) : (pte | 32'h20 | (rq_wr ? 32'h40 : 32'h0));
  // locked from the PDE read to the last page-table write (the BIU runs nothing else)
  // (the whole sequence, a held write too; a register: from W_DR's exit to the entry of W_FIN / W_DONE)
  logic lk_q;
  assign pw_lock  = lk_q;
`ifdef SIM
  always_ff @(posedge clk) if (!rst && lk_q != ((ws == W_PDE) || (ws == W_PTE) || (ws == W_WPDE) || (ws == W_WPTE)))
    $fatal(1, "mmu: lock register wrong");
  always_ff @(posedge clk) if (!rst && psn_blk && ((ws == W_PDE) || (ws == W_PTE) || (ws == W_WPDE)))
    $fatal(1, "mmu: snoop block before the walk's first write");
`endif
  // walked checks on the arriving PTE
  logic        pt_bad_n;
  always_comb pt_bad_n = !pw_rdata[0] || !perm_ok({pde[2] & pw_rdata[2], pde[1] & pw_rdata[1], 3'b0}, rq_user, rq_wr);
  assign snp_v    = pw_done && pw_we;
  assign snp_line = pw_adr[31:4];
  // drop the I-TLB and the D-TLB: CR3 / CR0 write, INVLPG and MOV TRn as they arrive (nothing is
  // translated until the operation is done), A20M# change (they hold masked pages)
  logic a20_q, a20_c;
  always_ff @(posedge clk) begin a20_q <= a20m; a20_c <= (a20m != a20_q); end
  wire drop_all = flush_all || invlpg_v || tr_we || lp_kill || a20_c;
  assign lpf_kill = drop_all;

  // ---------------------------------------------------------------- D-TLB
  // 2^DTLB_SB sets (linear[12 +: DTLB_SB]) x DTLB_WAYS ways.  Loaded by M replay hits and E walks
  // (into the way already holding the page, else an invalid way, else the set's replacement
  // way).  An entry written over or evicted in the L2 TLB stays here: a page keeps its
  // translation until INVLPG or a CR3 write, as the i486 allows; an access it lacks the
  // rights (or D) for is replayed / walked, which loads the page anew.
  // Replacement: pseudo-LRU over the ways (hits of uops leaving M, loads).
  localparam int USB = `DTLB_SB, UWY = `DTLB_WAYS, UNS = 1 << USB, UN = UNS * UWY;
  // (the entries are kept in the flat output vectors: unpacked arrays here crashed Quartus 17
  //  synthesis, SGN 'Cannot get member name')
  logic [2:0]  dt_lru [UNS];
  // An entry's page lies in its set: linear[12 +: USB] is the set number.  So linear[14:12]
  // (dt_lo) is a constant with USB >= 3, and tag bit linear[15] (entry bit 25) one with
  // USB == 4: not stored (the registers dt_lo_q / that bit of dt_e_q are left unused)
  logic [UN*42-1:0] dt_e_q;
  logic [UN*3-1:0]  dt_lo_q;
  genvar gq;
  generate
  for (gq = 0; gq < UN; gq = gq + 1) begin : g_ute
    localparam logic [3:0] ST = 4'(gq / UWY);
    assign dt_lo[gq * 3 +: 3] = (USB >= 3) ? ST[2:0] : dt_lo_q[gq * 3 +: 3];
    assign dt_e[gq * 42 +: 42] = {dt_e_q[gq * 42 + 26 +: 16], (USB == 4) ? ST[3] : dt_e_q[gq * 42 + 25],
                                  dt_e_q[gq * 42 +: 25]};
  end
  endgenerate
  function automatic int uset(input logic [31:12] a); return (USB == 0) ? 0 : (int'(a[15:12]) & (UNS - 1)); endfunction
  function automatic logic [1:0] uvict(input logic [2:0] b);
    return (UWY == 1) ? 2'd0 : (UWY == 2) ? {1'b0, b[0]} : (b[0] ? {1'b1, b[2]} : {1'b0, b[1]});
  endfunction
  function automatic logic [2:0] utouch(input logic [2:0] b, input logic [1:0] w);
    return (UWY == 1) ? b : (UWY == 2) ? {2'b00, !w[0]} : touch(b, w);
  endfunction
  // (loads are registered: they come from the L2 TLB lookup / walk result paths)
  logic        ld_q, ld_sec;
  logic [31:12] ld_vpn;
  logic [24:0] ld_e;
  always_ff @(posedge clk) begin
    ld_q <= (lpp_ld || lps_ld) && !(rst || drop_all);
    ld_vpn <= lp_vpn; ld_e <= lp_e;
    ld_sec <= lps_ld && !lpp_ld;
  end
  // the entry a load writes: one select bit per entry, from compares with constants (a
  // computed index times the entry width became a DSP multiplier in Quartus, 7 ns)
  int          ld_s;
  logic [1:0]  ld_w;
  logic [UN-1:0] ld_sel;
  // (A's LUT RAM copies of the entries: the same writes)
  assign dt_we = ld_q;
  assign dt_wa = (UWY == 2) ? {4'(ld_s), ld_w[0]} : (UWY == 4) ? {3'(ld_s), ld_w} : 5'(ld_s);
  assign dt_wd = {ld_vpn[31:15], ld_e};
  // 16 x 2 (agu: the data is selected by a micro-tag, linear[19:16], before the full tag compare):
  // the valid ways of a set never share a micro-tag.  A load goes to the way whose micro-tag is
  // the page's (the page itself with other rights, or a page to replace), else an invalid way,
  // else the replacement way; DTLB_SEC0 (the secondary address reads way 0 only): a secondary load
  // goes to way 0 and drops way 1 if its micro-tag is the page's.  The micro-tags: LUT RAM, one
  // per way (no copy of the tags here).
  localparam bit U2M = (UWY == 2) && (USB == 4);
  localparam bit US0 = U2M && (`DTLB_SEC0 != 0);
  logic [3:0]  ld_mt0, ld_mt1;
  logic        ld_v0, ld_v1, ld_m0, ld_m1;
  // (one LUT RAM for both ways, 16 x 8: a load rewrites the set's word, the other way's micro-tag as read)
  generate if (U2M) begin : g_umt
    tetrium_lutram #(.AW(4), .DW(8), .NR(1)) u_mt (.clk(clk), .clr(1'b0), .we(ld_q),
        .waddr(ld_vpn[15:12]), .wdata({ld_w[0] ? ld_vpn[19:16] : ld_mt1, ld_w[0] ? ld_mt0 : ld_vpn[19:16]}),
        .raddr(ld_vpn[15:12]), .rdata({ld_mt1, ld_mt0}));
  end else begin : g_nomt
    assign ld_mt0 = '0; assign ld_mt1 = '0;
  end endgenerate
  always_comb begin
    ld_s = uset(ld_vpn);
    ld_w = uvict(dt_lru[ld_s]);
    ld_v0 = 1'b0; ld_v1 = 1'b0;
    for (int q = 0; q < UN; q++)
      if ((q / UWY) == ld_s) begin
        if ((q % UWY) == 0) ld_v0 = dt_v[q];
        if ((q % UWY) == 1) ld_v1 = dt_v[q];
      end
    ld_m0 = ld_v0 && ld_mt0 == ld_vpn[19:16];
    ld_m1 = ld_v1 && ld_mt1 == ld_vpn[19:16];
    if (U2M) begin
      if (!ld_v1) ld_w = 2'd1;
      if (!ld_v0) ld_w = 2'd0;
      if (ld_m1) ld_w = 2'd1;
      if (ld_m0) ld_w = 2'd0;
      if (US0 && ld_sec) ld_w = 2'd0;
    end else begin
      // (descending: the lowest invalid way, then the lowest way already holding the page)
      for (int q = UN - 1; q >= 0; q--) if ((q / UWY) == ld_s && !dt_v[q]) ld_w = 2'(q % UWY);
      for (int q = UN - 1; q >= 0; q--)
        if ((q / UWY) == ld_s && dt_v[q] && etag(dt_e[q * 42 +: 42]) == ld_vpn[31:15] && dt_lo[q * 3 +: 3] == ld_vpn[14:12])
          ld_w = 2'(q % UWY);
    end
    for (int q = 0; q < UN; q++) ld_sel[q] = ((q / UWY) == ld_s) && ((q % UWY) == int'(ld_w));
  end
  always_ff @(posedge clk) begin
    if (rst || drop_all) begin
      for (int i = 0; i < UN; i++) dt_v[i] <= 1'b0;
    end else begin
      for (int q = 0; q < UN; q++)
        if (ld_q && ld_sel[q]) dt_v[q] <= 1'b1;
      // (DTLB_SEC0: a secondary load into way 0 drops way 1 holding its micro-tag)
      for (int q = 0; q < UN; q++)
        if (US0 && ld_q && ld_sec && ld_m1 && (q / UWY) == ld_s && (q % UWY) == 1) dt_v[q] <= 1'b0;
    end
    for (int q = 0; q < UN; q++)
      if (ld_q && ld_sel[q]) begin dt_e_q[q * 42 +: 42] <= dt_wd; dt_lo_q[q * 3 +: 3] <= ld_vpn[14:12]; end
    for (int t = 0; t < 2; t++)
      if (dt_tv[t]) dt_lru[int'(dt_tsw[t*5 +: 5]) / UWY] <= utouch(dt_lru[int'(dt_tsw[t*5 +: 5]) / UWY], 2'(int'(dt_tsw[t*5 +: 5]) % UWY));
    if (ld_q) dt_lru[ld_s] <= utouch(dt_lru[ld_s], ld_w);
  end

  // ---------------------------------------------------------------- state
  always_ff @(posedge clk) begin
    if (rst) begin
      ws <= W_IDLE; lk_q <= 1'b0;
      tr6_q <= '0; tr7_q <= '0;
    end else begin
      // test registers: MOV TRn, r, then a lookup's results
      if (tr_we) begin
        if (tr_sel7) tr7_q <= tr_d; else tr6_q <= tr_d;
      end
      if (kr_tlk) begin
        tr7_q[9:7] <= lru_of(ab_q);
        tr7_q[4]   <= kr_hit;
        if (kr_hit) begin
          tr7_q[31:12] <= r_e[E_PPN +: 20];
          tr7_q[11]    <= r_e[E_PCD];
          tr7_q[10]    <= r_e[E_PWT];
          tr7_q[3:2]   <= kw;
          tr6_q[11:5]  <= {1'b1, r_e[E_D], !r_e[E_D], r_e[E_U], !r_e[E_U], r_e[E_W], !r_e[E_W]};
        end
      end
      // walker
      case (ws)
        W_IDLE: if (w_acc) begin
          rq_f <= !e_req;
          rq_wr <= e_req && e_wr;
          rq_user <= e_req ? e_user : f_user;
          rq_cpl3 <= e_req ? e_cpl3 : f_user;
          ws <= W_LK;
        end
        // L2 TLB lookup: address, then compare and rights
        W_LK: ws <= W_LK2;
        W_LK2: begin
          r_ok <= 1'b1;
          ws <= t_okp ? W_DONE : W_DR;
        end
        W_DR: if (io_ok) begin ws <= W_PDE; lk_q <= 1'b1; end
        W_PDE: if (pw_done) begin
          pde <= pw_rdata;
          if (!pw_rdata[0]) begin
            r_ok <= 1'b0; r_err <= {rq_cpl3, rq_wr, 1'b0}; ws <= W_DONE; lk_q <= 1'b0;
          end else ws <= W_PTE;
        end
        W_PTE: if (pw_done) begin
          pte <= pw_rdata;
          if (pt_bad_n) begin
            r_ok <= 1'b0; r_err <= {rq_cpl3, rq_wr, pw_rdata[0]}; ws <= W_DONE; lk_q <= 1'b0;
          end else begin
            ws <= !pde[5] ? W_WPDE : (!pw_rdata[5] || (rq_wr && !pw_rdata[6])) ? W_WPTE : W_FIN;
            if (pde[5] && pw_rdata[5] && !(rq_wr && !pw_rdata[6])) lk_q <= 1'b0;
          end
        end
        W_WPDE: if (pw_done) begin
          ws <= (!pte[5] || (rq_wr && !pte[6])) ? W_WPTE : W_FIN;
          if (pte[5] && !(rq_wr && !pte[6])) lk_q <= 1'b0;
        end
        W_WPTE: if (pw_done) begin ws <= W_FIN; lk_q <= 1'b0; end
        W_FIN: if (!psn_blk) ws <= W_DONE;   // (the entry: r_e, the L2 TLB; the last write's invalidation out: G1b)
        default: ws <= W_IDLE;           // W_DONE: result valid this cycle
      endcase
    end
  end

`ifdef SIM
  // ---------------------------------------------------------------- checks (simulation)
  int pcyc = 0;
  always_ff @(posedge clk) pcyc <= pcyc + 1;
  // --- timing of the K port: TR6 / INVLPG neither meet a walk nor each other, and no uop
  // looks anything up until they are done
  always @(posedge clk) if (!rst) begin
    if ((tr_we || invlpg_v) && ws != W_IDLE) $fatal(1, "mmu: TR6 / TR7 / INVLPG during a walk");
    if ((tr_we || invlpg_v) && (k_use || k_dat || ka_wr || kr_tlk)) $fatal(1, "mmu: TR6 / TR7 / INVLPG before another is done");
    if (tr_we && l2_clr) $fatal(1, "mmu: MOV TRn while the L2 TLB is being cleared");
    if (dl_gnt && dl_req && (ka_twr || ka_inv || kd_twr || kd_inv || kr_inv)) $fatal(1, "mmu: a D lookup used during INVLPG / a TR6 write");
  end
  logic kr_twr;
  always_ff @(posedge clk) kr_twr <= !rst && kd_twr;
  // --- block RAM: the words of the data cycle are of the page that uses them, and were not
  // written in the cycle they were read (undefined in hardware)
  logic [31:12] c_ra;
  logic        c_col;
  always_ff @(posedge clk) begin
    c_ra  <= t_a;
    c_col <= |t_we && (t_wa == t_a[12 +: L2S]);
  end
  wire c_use = (dl_gnt && dl_req) || k_dat;
  always @(posedge clk) if (!rst && c_use) begin
    if (c_ra[12 +: L2S] != t_aq[12 +: L2S]) $fatal(1, "mmu: L2 TLB read of set %0x used for page %05x", c_ra[12 +: L2S], t_aq);
    if (c_col && (t_ok || kd_tlk || kd_twr)) $fatal(1, "mmu: L2 TLB set %0x read in the cycle it was written", c_ra[12 +: L2S]);
  end
  // --- the contents: c_v / c_e / c_lru, the 4-way TLB they stand for with a flash clear and
  // plain LRU bits
  localparam int CS = 1 << L2S;
  logic [3:0]  c_v [CS];
  logic [19:0] c_p [CS][4];
  logic [24:0] c_e [CS][4];
  logic [2:0]  c_lru [CS];
  wire [L2S-1:0] c_s = t_aq[12 +: L2S], c_ws = kaq[12 +: L2S];
  always @(posedge clk) begin
    if (!rst && c_use && t_ok) begin
      for (int i = 0; i < 4; i++) begin
        if (rd[i][0 +: L2D-2] != {c_v[c_s][i], c_p[c_s][i][19 -: L2T], c_e[c_s][i]})
          $fatal(1, "mmu: L2 TLB set %0x way %0d: %0x, should be v=%0d page %05x entry %07x", c_s, i, rd[i], c_v[c_s][i], c_p[c_s][i], c_e[c_s][i]);
      end
      if (t_lru != c_lru[c_s]) $fatal(1, "mmu: L2 TLB set %0x: LRU bits %b, should be %b", c_s, t_lru, c_lru[c_s]);
    end
    // (a set not cleared yet is a miss and takes no entry)
    if (!rst && c_use && !t_ok && (c_v[c_s] != 4'h0)) $fatal(1, "mmu: L2 TLB set %0x has entries before its clear", c_s);
    if (rst || flush_all)
      for (int i = 0; i < CS; i++) begin
        c_v[i] = 4'h0; c_lru[i] = 3'h0;
        for (int w = 0; w < 4; w++) begin c_p[i][w] = '0; c_e[i][w] = '0; end
      end
    else if (!(l2_clr && (c_ws >= l2_cnt))) begin        // (a fill in the cycle after a flush: cleared later)
      // a walker fill never makes a second valid entry of its page (TR6 writes may, as on the i486)
      if (ka_wr && !kr_inv && !kr_tlk && !kr_twr)
        for (int i = 0; i < 4; i++)
          if (!k_wen[i] && c_v[c_ws][i] && c_p[c_ws][i] == kaq)
            $fatal(1, "mmu: fill of page %05x: way %0d holds it already", kaq, i);
      for (int i = 0; i < 4; i++)
        if (k_wen[i]) begin
          c_v[c_ws][i] = k_wv; c_p[c_ws][i] = kaq; c_e[c_ws][i] = r_e;
          if (!kr_inv) c_lru[c_ws] = touch(c_lru[c_ws], 2'(i));
        end
    end
  end
  // --- translations: c_map holds the last entry walked (or written by TR6) per page since the
  // last flush / INVLPG of it; every one used (here; M's and fetch's: tetrium_core) must be
  // that one, except that D may still be clear
  logic [24:0] c_map [int];
  // (entry bits to compare for a translation with A20M# applied)
  logic [24:0] c_am;
  always_comb begin c_am = '1; c_am[E_PPN + 8] = !(a20m || a20_q || a20_c); end
  function automatic void c_chk(input logic [19:0] pgn, input logic [24:0] e, input logic [24:0] msk, input string who);
    logic [24:0] r;
    if (!c_map.exists(int'(pgn))) $fatal(1, "mmu: cycle %0d: %s uses page %05x, entry %07x: dropped or never walked", pcyc, who, pgn, e);
    r = c_map[int'(pgn)];
    if (((r ^ e) & msk & ~(25'h1 << E_D)) != 0 || (e[E_D] && msk[E_D] && !r[E_D]))
      $fatal(1, "mmu: cycle %0d: %s uses page %05x with entry %07x, the last walk gave %07x", pcyc, who, pgn, e, r);
  endfunction
  always @(posedge clk) begin
    if (!rst && !flush_all) begin
      if (dl_gnt && dl_req && t_hit) c_chk(t_aq, t_e, '1, "the L2 TLB (D)");
      if (ws == W_LK2 && t_hit) c_chk(t_aq, t_e, '1, "the L2 TLB (walker)");
    end
    if (rst || flush_all) c_map.delete();
    else if (kr_inv) c_map.delete(int'(kaq));
    else if (ws == W_FIN) c_map[int'(kaq)] = wk_e;
    else if (kr_twr) begin
      if (k_wv) c_map[int'(kaq)] = r_e; else c_map.delete(int'(kaq));
    end
  end
  // --- 16 x 2: the valid ways of a set have different micro-tags; the fill rule's copies agree
  always @(posedge clk) if (!rst && U2M) begin
    for (int q = 0; q < UN; q += 2)
      if (dt_v[q] && dt_v[q + 1] && dt_e[q * 42 + 26 +: 4] == dt_e[(q + 1) * 42 + 26 +: 4])
        $fatal(1, "mmu: cycle %0d: D-TLB set %0d: both ways have micro-tag %x (pages %05x %05x)",
               pcyc, q / 2, dt_e[q * 42 + 26 +: 4], {etag(dt_e[q * 42 +: 42]), dt_lo[q * 3 +: 3]},
               {etag(dt_e[(q + 1) * 42 +: 42]), dt_lo[(q + 1) * 3 +: 3]});
    if ((ld_v0 && ld_mt0 != dt_e[(ld_s * 2) * 42 + 26 +: 4]) ||
        (ld_v1 && ld_mt1 != dt_e[(ld_s * 2 + 1) * 42 + 26 +: 4]))
      $fatal(1, "mmu: cycle %0d: D-TLB set %0d: micro-tag copy differs", pcyc, ld_s);
  end
  logic ptr;
  initial ptr = $test$plusargs("ptrace");
  always_ff @(posedge clk) if (ptr) begin
    if (ws == W_IDLE && (e_req || f_req)) $display("W req %s a=%05x wr=%0d user=%0d", e_req ? "E" : "F", e_req ? e_a : f_a, e_wr, e_req ? e_user : f_user);
    if (ws == W_DONE) $display("W done ok=%0d err=%0d e=%07x pde=%08x pte=%08x", r_ok, r_err, r_e, pde, pte);
    if (dl_gnt && dl_req) $display("%0d D lookup page %05x hit=%0d way=%0d e=%07x ok=%0d", pcyc, dl_a, t_hit, t_way, t_e, t_ok);
    if (ld_q) $display("%0d U load page %05x e=%07x -> entry sel %b", pcyc, ld_vpn, ld_e, ld_sel);
    if (ka_wr) $display("%0d L2 write set %0x ways %b page %05x e=%07x v=%0d", pcyc, c_ws, k_wen, kaq, r_e, k_wv);
  end
`endif
endmodule
