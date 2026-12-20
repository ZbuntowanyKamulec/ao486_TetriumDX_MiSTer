// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 ZbuntowanyKamulec
// Tetrium fetch stage (F)
//  * IC_KB, IC_WAYS-way set associative I-cache (tree PLRU), LINE_B lines
//    (tetrium_cfg.svh), 8 bytes read per cycle from every way, hit way selected
//  * BRAM BTB (two ways: two branches per 8-byte block) read with the I-cache; a
//    predicted taken block costs one bubble (the target is read in the next cycle);
//    an indirect target cache for indirect near JMP / CALL
//  * direction: gselect counters in BRAM indexed by {folded global history,
//    block address}, read with the BTB (see "direction predictor")
//  * 8-entry return address stack
//  * pushes 8-byte fetch blocks into the decoder's block queue
`include "tetrium_cfg.svh"
module tetrium_fetch #(
    parameter bit FILL64 = 1'b0     // fills deliver full 8-byte rows (bus >= 64 bit)
) (
    input  logic        clk,
    input  logic        rst,
    // redirect (registered by the core)
    input  logic        redir_v,
    input  logic [31:0] redir_csb,     // code segment base of the redirect target
    input  logic        rm,            // real mode or V86 (registered copy): far predictions
    input  logic [31:0] redir_ip,
    input  logic        redir_rpush,   // return stack: push redir_rip (unpredicted CALL)
    input  logic        redir_rpop,    //               pop (unpredicted RET)
    input  logic [31:0] redir_rip,
    // predictor snapshot of the redirecting uop's block, per redirect source
    // (the one read is selected by redir_a: 0 E / other, 1 A)
    input  logic [3:0]  rid_e, rid_a,
    input  logic        redir_a,
    input  logic        boot,          // the first redirect after reset (the ring holds no snapshot yet)
    input  logic        ce_push,       // near CALL / RET completed in E (committed return stack)
    input  logic        ce_pop,
    input  logic [31:0] ce_rip,
    input  logic [2:0]  rlin_e, rlin_a,  // end offset of the redirecting branch (E / A)
    input  logic        redir_br,      // redirect from a resolved branch (direction redir_tk)
    input  logic        redir_tk,
    input  logic        stop,          // stop fetching until next redirect
    input  logic        a20m,          // force linear address bit 20 to 0
    // block queue
    input  logic        q_full,
    output logic        q_push,
    output logic [63:0] q_data,
    output logic [95:0] q_pd,         // per-byte predecode (tetrium_pdec.svh, 12 bits / byte)
    output logic [2:0]  q_s,
    output logic [2:0]  q_e,
    output logic        q_pt,
    output logic [31:0] q_ptgt,
    output logic [31:3] q_lin,
    output logic [31:0] q_ip,          // IP of the block's first byte
    output logic [3:0]  q_bid,         // predictor snapshot id of the block
    // BTB training
    input  logic [3:0]  btb_bid,
    input  logic        btb_we,
    input  logic [31:0] btb_lin,       // linear address of last byte of branch
    input  logic        btb_taken,
    input  logic        btb_inval,     // drop the entry (not a branch)
    input  logic [31:0] btb_tgt,
    input  logic [1:0]  btb_kind,      // 0 jump / jcc, 1 call, 2 ret
    input  logic        btb_ind,       // an indirect near JMP / CALL (target cache)
    input  logic        btb_tcw,       //   ... that was mispredicted: write the target cache
    // line fill (to BIU)
    output logic        fill_req,
    output logic [31:4] fill_line,
    input  logic        fill_we,       // row write: fill_hm words of row fill_row
    input  logic [3:0]  fill_row,
    input  logic [1:0]  fill_hm,
    input  logic [63:0] fill_data,
    input  logic        fill_done,
    // snoop invalidate: external writes (DMA) and this CPU's stores in W
    input  logic        snp_v,
    input  logic [31:4] snp_line,
    input  logic        wsn_v,         // a store is accepted from W this cycle
    input  logic        w_occ,         // W holds a store
    input  logic [31:3] wsn_l0,        // 8-byte block of its first byte
    input  logic        wsn_nb,        // it reaches into the next block (w_lin4)
    input  logic        w_two,         // it touches a second word, w_lin4
    input  logic [31:3] w_lin4,
    input  logic        est_v,         // the uop in E stores to block est_l0 (and the next: est_nb)
    input  logic [31:3] est_l0,        // (looked up one cycle ahead of W)
    input  logic        est_nb,
    input  logic        hold_w,
    input  logic [31:0] w_d,           // the store in W: its data on the byte lanes, the byte enables of its
    input  logic [3:0]  w_be0, w_be1,  //   two words, address bit 2 of the first one
    input  logic        w_a2,
    output logic        smc_hit,       // the store hit a valid I-cache line (self-modifying code)
    output logic        snp_hit,       // an external snoop hit a valid I-cache line
    output logic        smc_hold,      // hold W (an update of a line is pending)
    // paging: the I-TLB, walker (non-speculative: only once the pipeline has
    // drained and decode waits for these bytes; it looks the L2 TLB up first), page fault
    input  logic        pg,
    input  logic        cpl3,
    output logic [31:12] fl_a,
    input  logic        lpf_kill,
    input  logic        fe_drained,
    output logic        f_req,
    input  logic        f_acc,         // the walker took the request
    input  logic        f_done,
    input  logic        w_ok,
    input  logic [2:0]  w_err,
    input  logic [24:0] w_e,
    output logic        ff_flt,        // fetch stopped at a page fault (error code, address)
    output logic [2:0]  ff_err,
    output logic [31:0] ff_lin,
    output logic [31:0] fw_lin,        // the block a walk would be for, and
    input  logic        f_past,        //   it lies wholly beyond the CS limit (registered, exec)
    // status
    input  logic        inv_all,      // invalidate every line (INVD / WBINVD / FLUSH): the tag sweep
    output logic        inv_busy,     // ... requested or running
    output logic [31:0] cs_o
);
  genvar w, h;
`include "tetrium_pdec.svh"
  // ---------------------------------------------------------------- state
  typedef enum logic [2:0] {S_INIT, S_RUN, S_FILL, S_FILLTAG, S_RETRY, S_FW, S_FAULT} st_t;
  st_t st;
  logic        f_valid;     // fetching
  logic [31:0] f_lin;       // current fetch address (byte granular start)
  logic [31:0] f_bip;       // IP of the block's first byte (linear {f_lin[31:3], 000}; any
                            // value: the code segment base need not be a multiple of 8)
  logic [31:0] f_cs;               // code segment base
  logic        dv;          // BRAM output corresponds to f_lin
  // I-cache geometry
  localparam int INW    = `IC_WAYS;
  localparam int LB     = $clog2(`LINE_B);
  localparam int IWB    = $clog2(`IC_KB * 1024 / INW);   // bytes per way (log2)
  localparam int IROWB  = IWB - 3;
  localparam int ISETB  = IWB - LB;
  localparam int ITAGB  = 32 - IWB;
  initial assert (IWB <= 12) else $error("I-cache way larger than 4 KB (IC_KB / IC_WAYS)");
  logic [ISETB-1:0] init_cnt;

  // ---------------------------------------------------------------- I-TLB (paging)
  // the translation of the page being fetched (tags are physical) from an I-TLB of
  // 2^ITLB_SB entries, direct-mapped by linear[12 +: ITLB_SB], LUT RAM {vpn, ppn, U, PCD}
  // read at the read address rd_addr into registers (fq_*), as the I-tags: valid with dv (the
  // LUT RAM read ahead of the tag compare and the way select was a worst path); valid bits in
  // registers.  A fetch from a page it does not hold waits for a walk (S_FW: the walker's
  // L2 TLB lookup, else the page tables), then fills it.
  localparam int FSB = `ITLB_SB;
  localparam int FUN = 1 << FSB;
  initial assert (FSB >= 1) else $error("ITLB_SB must be at least 1");
  logic [FUN-1:0] it_v;
  logic [31:0]    rd_addr;               // speculative BRAM read address (next PC section)
  wire  [FSB-1:0] it_i = rd_addr[12 +: FSB];
  logic           it_we;
  logic [FSB-1:0] it_wa;
  logic [41:0]    it_wd, it_r;
  tetrium_lutram #(.AW(FSB), .DW(42), .NR(1)) u_itlb (
      .clk, .clr(1'b0), .we(it_we), .waddr(it_wa), .wdata(it_wd), .raddr(it_i), .rdata(it_r));
  // the entry read, for f_lin when dv (dv lasts one cycle per read; a walk's write of the
  // entries clears it).  Paging off: the page of rd_addr itself, so the physical page has no
  // select after the register.  Invalidations in the read's cycle apply to the copy too
  logic           fq_np, fq_v, fq_u, fq_pcd;
  logic [31:12]   fq_vpn, fq_ppn;
  localparam int  PTB = 8;               // partial tag bits (the tags section)
  logic [PTB-1:0] fq_pt;                 // f_lin's partial tag
  // (a way smaller than 4 KB: the tag's low bits are page offset bits)
  wire  [31:0]    it_pa = {it_r[21:2], rd_addr[11:0]};
  always_ff @(posedge clk) begin
    fq_np  <= !pg;
    fq_v   <= it_v[it_i] && !lpf_kill;
    fq_vpn <= it_r[41:22];
    fq_ppn <= pg ? it_r[21:2] : rd_addr[31:12];
    fq_pt  <= pg ? (it_pa[IWB +: PTB] ^ it_pa[IWB + PTB +: PTB]) : (rd_addr[IWB +: PTB] ^ rd_addr[IWB + PTB +: PTB]);
    fq_u   <= it_r[1];
    fq_pcd <= it_r[0];
  end
  // (paging as of the read: a change of CR0.PG / PE refetches)
  wire         lp_ok = fq_np || (fq_v && (f_lin[31:12] == fq_vpn) && (fq_u || !cpl3));
  wire [31:12] fppn  = fq_ppn;
  wire [31:0]  f_phy = {fppn, f_lin[11:0]};
`ifdef SIM
  // the same as a lookup with f_lin in this cycle (an invalidation in the cycle before included)
  logic [41:0] ck_it [FUN];
  logic        ck_pg;
  wire  [41:0] ck_fr = ck_it[f_lin[12 +: FSB]];
  wire         ck_ok = !pg || (it_v[f_lin[12 +: FSB]] && (f_lin[31:12] == ck_fr[41:22]) && (ck_fr[1] || !cpl3));
  always_ff @(posedge clk) begin
    ck_pg <= pg;
    if (it_we) ck_it[it_wa] <= it_wd;
    if (!rst && dv && f_valid && st == S_RUN && pg == ck_pg) begin
      if (lp_ok != ck_ok) $fatal(1, "fetch: registered I-TLB hit differs (%08x: %0d / %0d)", f_lin, lp_ok, ck_ok);
      if (lp_ok && (fppn != (pg ? ck_fr[21:2] : f_lin[31:12]) || (pg && fq_pcd != ck_fr[0])))
        $fatal(1, "fetch: registered I-TLB entry differs (%08x)", f_lin);
      if (fq_pt != (f_phy[IWB +: PTB] ^ f_phy[IWB + PTB +: PTB])) $fatal(1, "fetch: partial tag of the address differs (%08x)", f_lin);
    end
  end
`endif

  // ---------------------------------------------------------------- tags
  // per way: the tag; read ports: external snoop, store line (E; the second line of a store
  // that spans two lines is looked up in W, which holds one cycle for it), and the fetch
  // port (the pair of half RAMs below).  No valid bit (20-bit entries fill an MLAB / LUT
  // RAM width exactly): validity comes from the valid bits (u_lv).  The tags of a set's ways are always distinct, so a
  // tag match is one-hot without validity: the cache sweep writes distinct tags per way,
  // invalidations leave the tag, and a fill goes to the way whose tag matches, if any.
  // The fetch port's data way comes from a partial tag alone, PTB = 8 bits: tag[7:0] ^ tag[15:8]
  // (tag bit 0 = address bit 12).  The fetch RAM holds it in place of tag[7:0] (with the
  // other bits the tag is still unique).  The ways of a set keep distinct partial tags: the sweep's
  // differ in them, and a fill goes to the way whose partial tag matches, if any (lines whose
  // pages are 0x101000 apart cannot both be in a set; the hash keeps 1 MB strides apart).
  // The full tag match only decides the hit.
  logic [INW-1:0]   tag_we;
  logic [ISETB-1:0] tag_waddr;
  logic [ITAGB-1:0] tag_wdata;
  logic [2*ITAGB-1:0] tag_rd [INW];
  logic [31:3]      lk_a;                  // store block looked up: E's first, or W's second line
  logic [ITAGB-1:0] tag_fq [INW];          // fetch port (block RAM, read at rd_addr with the data): {tag[ITAGB-1:PTB], partial tag}
  wire  [ITAGB-1:0] tag_wdf = {tag_wdata[ITAGB-1:PTB], tag_wdata[PTB-1:0] ^ tag_wdata[PTB +: PTB]};
  generate
  for (w = 0; w < INW; w = w + 1) begin : g_itag
    // (the sweep: tag 3FFFF:w in way w)
    wire [ITAGB-1:0] twd  = (st == S_INIT) ? {{(ITAGB-2){1'b1}}, 2'(w)} : tag_wdata;
    wire [ITAGB-1:0] twdf = (st == S_INIT) ? {{(ITAGB-2){1'b1}}, 2'(w)} : tag_wdf;    // (distinct partial tags)
    tetrium_lutram #(.AW(ISETB), .DW(ITAGB), .NR(2)) u_tag (
        .clk(clk), .clr(rst), .we(tag_we[w]), .waddr(tag_waddr), .wdata(twd),
        .raddr({lk_a[IWB-1:LB], snp_line[IWB-1:LB]}),
        .rdata(tag_rd[w]));
    // fetch hit path: block RAM read with the data (valid with dv: a tag write clears dv,
    // as the RAM returns old data for a read of the address being written); two ways
    // per RAM (10-bit byte lanes) when the tag has 20 bits
    if (ITAGB == 20 && INW >= 2) begin : g_tp
      if (w % 2 == 1) begin : g_odd
        wire [19:0] twd0 = (st == S_INIT) ? {18'h3FFFF, 2'(w - 1)} : tag_wdf;
        logic [39:0] tq;
        tetrium_bram_t2 #(.AW(ISETB)) u_tf (
            .clk(clk), .raddr(rd_addr[IWB-1:LB]), .rdata(tq),
            .we(tag_we[w -: 2]), .waddr(tag_waddr), .wdata({twdf, twd0}));
        assign tag_fq[w - 1] = tq[19:0];
        assign tag_fq[w]     = tq[39:20];
      end
    end else begin : g_t1
      tetrium_bram #(.AW(ISETB), .DW(ITAGB)) u_tf (
          .clk(clk), .re(1'b1), .raddr(rd_addr[IWB-1:LB]), .rdata(tag_fq[w]),
          .we(tag_we[w]), .waddr(tag_waddr), .wdata(twdf));
    end
  end
  endgenerate
  // per way tag match of port p for line address a
  function automatic logic [INW-1:0] ihv(input int p, input logic [31:4] a);
    logic [INW-1:0] r;
    for (int w = 0; w < INW; w++)
      r[w] = (tag_rd[w][p*ITAGB +: ITAGB] == a[31:IWB]);
    return r;
  endfunction
  // Valid bit per way.  (A store that hits a line writes its bytes into it: see "store updates".)  One RAM
  // for all ways, written read-modify-write through a port at the write address.  Ports: fetch, store line
  // (lk_a), write address.
  logic [INW-1:0]   lv_f, lv_e, lv_cur, lv_wd;
  logic             lv_we;
  logic [ISETB-1:0] lv_wa;
  tetrium_lutram #(.AW(ISETB), .DW(INW), .NR(3)) u_lv (
      .clk(clk), .clr(rst), .we(lv_we), .waddr(lv_wa), .wdata(lv_wd),
      .raddr({lv_wa, lk_a[IWB-1:LB], f_lin[IWB-1:LB]}),
      .rdata({lv_cur, lv_e, lv_f}));
  logic [INW-1:0] hvf, hw0;
  wire            est_x = est_nb && (&est_l0[LB-1:3]);      // the store's bytes span two lines
  logic [INW-1:0] tpf;                            // fetch partial tag match (one-hot or none: the data way)
  logic  [INW-1:0] hvs;
  always_comb hvs = ihv(0, snp_line);         // external snoop (whole line)
  always_comb begin
    logic [INW-1:0] t0, t1;
    for (int w = 0; w < INW; w++) begin
      tpf[w] = (tag_fq[w][PTB-1:0] == fq_pt);
      t0[w]  = tpf[w] && (tag_fq[w][ITAGB-1:PTB] == f_phy[31:IWB+PTB]);
    end
    t1 = ihv(1, lk_a[31:4]);
    for (int w = 0; w < INW; w++) begin
      hvf[w] = t0[w] && lv_f[w];
      hw0[w] = t1[w] && lv_e[w];
    end
  end
  wire  [INW-1:0] vf = lv_f;                      // valid ways of f_lin's set

  // ---------------------------------------------------------------- data
  logic [31:0] f_lin_next;
  // A20 gate on every fetch address formed here
  // (paging: A20M# masks the physical address, after translation: tetrium_mmu)
  function automatic logic [31:0] a20(input logic [31:0] x);
    return {x[31:21], x[20] && !(a20m && !pg), x[19:0]};
  endfunction
  logic [31:0] bram_lo, bram_hi;
  logic [4*PDW-1:0] bpd_lo, bpd_hi;
  // Fill beats are predecoded (PDW bits per byte, see tetrium_pdec.svh) in a register
  // stage and written one cycle later; the line is re-read only in S_RETRY.
  logic [IROWB-1:0] pd_wa;
  logic [1:0]  fill_way;
  logic        fill_way0;                 // first fill cycle: choose the victim
  logic [1:0]  ivict;
  wire  [1:0]  vway = fill_way0 ? ivict : fill_way;
  logic [7:0]     pd_we;                  // byte enables
  logic [INW-1:0] pd_wv;                  // ways written
  logic [31:0] pd_dl, pd_dh;
  logic [4*PDW-1:0] pd_pl, pd_ph;
  // Store updates: a store accepted from W that hit a line writes its bytes into it, as the i486's
  // cache does (the refetch smc_hit asks for reads the new code; a line invalidated instead was read
  // from memory again, 81 % of Doom's fills).  Its data take the fill beats' way: predecode ROMs, then
  // one write per word.  W is held and fetch stopped until it is done.  Not for a way being replaced.
  logic           u_v;                    // an update is pending
  logic           u_two, u_s2;            //   it has a second word; which is the one written now
  logic [31:0]    u_d;
  logic [3:0]     u_b0, u_b1;
  logic [INW-1:0] u_w0, u_w1;
  logic [IWB-1:2] u_a0, u_a1;
  logic           pd_upd;                 // the write stage holds an update
  wire            u_fb  = (st == S_FILL) && fill_we;                    // (a fill beat goes first)
  wire            u_go  = u_v && !u_fb;
  wire            u_end = u_go && (u_s2 || !u_two);
  wire [63:0]     pd_in = u_fb ? fill_data : {u_d, u_d};
  wire [IWB-1:2]  u_as  = u_s2 ? u_a1 : u_a0;
  wire [3:0]      u_bs  = u_s2 ? u_b1 : u_b0;
  wire            f_rep = (st == S_FILL) || (st == S_FILLTAG) || (st == S_RETRY);   // fill_line replaces way vway
  always_ff @(posedge clk) begin
    pd_wv  <= rst ? '0 : u_fb ? (INW'(1) << fill_way) :
              u_v ? ((u_s2 ? u_w1 : u_w0) & ~((f_rep && u_as[IWB-1:LB] == fill_line[IWB-1:LB]) ? (INW'(1) << vway) : '0)) : '0;
    pd_we  <= u_fb ? {{4{fill_hm[1]}}, {4{fill_hm[0]}}} : u_as[2] ? {u_bs, 4'h0} : {4'h0, u_bs};
    pd_wa  <= u_fb ? {fill_line[IWB-1:LB], fill_row[LB-4:0]} : u_as[IWB-1:3];
    pd_dl  <= pd_in[31:0];
    pd_upd <= !rst && u_go;
  end
  // full-row fills (64-bit or wider bus): a second set of predecoders for the
  // high word; otherwise both halves come from the same 32-bit word
  generate
  if (FILL64) begin : g_pd64
    always_ff @(posedge clk) pd_dh <= pd_in[63:32];
    for (h = 0; h < 2; h = h + 1) begin : g_pdh
      tetrium_pdrom u_pdr (.clk, .a0(pd_in[32 + h*16 +: 8]), .a1(pd_in[40 + h*16 +: 8]),
          .q0(pd_ph[2*h*PDW +: PDW]), .q1(pd_ph[(2*h+1)*PDW +: PDW]));
    end
  end else begin : g_pd32
    assign pd_dh = pd_dl;
    assign pd_ph = pd_pl;
  end
  for (h = 0; h < 2; h = h + 1) begin : g_pdl
    tetrium_pdrom u_pdr (.clk, .a0(pd_in[h*16 +: 8]), .a1(pd_in[h*16 + 8 +: 8]),
        .q0(pd_pl[2*h*PDW +: PDW]), .q1(pd_pl[(2*h+1)*PDW +: PDW]));
  end
  endgenerate
  localparam int IDW = 4*PDW + 32;
  logic [IDW-1:0] dlo [INW], dhi [INW];
  generate
  // one 512 x 20 M10K per code byte {predecode, byte}: byte writes without byte enables
  for (w = 0; w < INW; w = w + 1) begin : g_idata
    for (h = 0; h < 4; h = h + 1) begin : g_b
      logic [PDW+7:0] ql, qh;
      tetrium_bram #(.AW(IROWB), .DW(PDW + 8)) u_dl (
          .clk(clk), .re(1'b1), .raddr(rd_addr[IWB-1:3]), .rdata(ql),
          .we(pd_we[h] && pd_wv[w]), .waddr(pd_wa), .wdata({pd_pl[h*PDW +: PDW], pd_dl[8*h +: 8]}));
      tetrium_bram #(.AW(IROWB), .DW(PDW + 8)) u_dh (
          .clk(clk), .re(1'b1), .raddr(rd_addr[IWB-1:3]), .rdata(qh),
          .we(pd_we[4 + h] && pd_wv[w]), .waddr(pd_wa), .wdata({pd_ph[h*PDW +: PDW], pd_dh[8*h +: 8]}));
      assign {dlo[w][32 + PDW*h +: PDW], dlo[w][8*h +: 8]} = ql;
      assign {dhi[w][32 + PDW*h +: PDW], dhi[w][8*h +: 8]} = qh;
    end
  end
  endgenerate
  // hit way select: binary-encoded way, plain mux (1 LUT per bit for 4 ways),
  // from the partial tag match alone (distinct in a set; the rest of the tag and the
  // valid bit only gate the hit), so the data select and the hit diverge early
  logic [1:0] fway;
  always_comb begin
    fway = '0;
    for (int w = 0; w < INW; w++) if (tpf[w]) fway = fway | 2'(w);
  end
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && dv && st == S_RUN) begin
      if (!$onehot0(tpf)) $fatal(1, "fetch: two ways of a set share a partial tag (%08x: %b)", f_lin, tpf);
      for (int w = 0; w < INW; w++)
        if (hvf[w] && fway != 2'(w)) $fatal(1, "fetch: partial tag way differs from the hit way (%08x)", f_lin);
    end
`endif
  assign {bpd_lo, bram_lo} = dlo[fway];
  assign {bpd_hi, bram_hi} = dhi[fway];

  // ---------------------------------------------------------------- BTB
  // Branch target buffer in block RAM, read with the same address as the
  // I-cache: the prediction for block f_lin arrives together with its data.
  // Two ways (two branches per 8-byte block), one BRAM each so either can be
  // written without reading the other.  The first way predicted taken (lowest
  // end offset) is followed; a predicted-taken block is pushed normally and
  // its target is read in the next cycle (one bubble).
  //   way entry: {kind[1:0], valid, ind, tag = lin[19:BA+3], end[2:0], tgt[31:0]}
  //   (ind: indirect near JMP / CALL, whose target the target cache may predict)
  //   (partial tag: an alias above 1 MB is a wrong prediction like a stale entry,
  //   caught in decode / A / E)
  logic        t_we, t_taken, t_inval;
  logic [31:0] t_lin;
  logic [31:0] t_tgt;
  logic [1:0]  t_kind;
  logic        t_ind, t_tcw;
`ifndef BTB_AW
`define BTB_AW 10
`endif
  localparam int BA = `BTB_AW;            // blocks = 2**BA (x2 ways), index lin[BA+2:3]
  localparam int TW = 17 - BA;            // tag bits lin[19:BA+3]
  localparam int BW = 2 + 1 + 1 + TW + 3 + 32;
  logic [1:0]    btb_wr;
  logic [BW-1:0] btb_wdata;
  logic [BW-1:0] bw [2];
  generate
  for (w = 0; w < 2; w = w + 1) begin : g_btb
    tetrium_bram #(.AW(BA), .DW(BW)) u_btb (
        .clk(clk), .re(1'b1), .raddr(rd_addr[BA+2:3]), .rdata(bw[w]),
        .we(btb_wr[w]), .waddr(t_lin[BA+2:3]), .wdata(btb_wdata));
  end
  endgenerate
  logic [1:0] w_vt, w_hit;                // way valid for this block / hit at or after f_lin
  logic [2:0] w_end [2];
  always_comb
    for (int w = 0; w < 2; w++) begin
      w_end[w] = bw[w][34:32];
      w_vt[w]  = bw[w][BW-3] && (bw[w][BW-5 -: TW] == f_lin[19:BA+3]);
`ifdef NOPRED
      w_hit[w] = 1'b0;
`else
      w_hit[w] = dv && w_vt[w] && (w_end[w] >= f_lin[2:0]);
`endif
    end

  // return address stack state (used below, snapshot in the ring)
`ifndef BP_RAS
`define BP_RAS 8
`endif
  localparam int RSD = `BP_RAS;           // return stack depth (power of 2)
  localparam int RSB = $clog2(RSD);
  logic [RSB-1:0] rsp;
  logic [31:0] ras_top;

  // ---------------------------------------------------------------- direction predictor
  // 2-bit counters in BRAM (one per way), index {fold(history), block address},
  // read with the BTB.  The address part comes straight from rd_addr; the
  // history part only from registers, so nothing is added to the fetch address
  // path.
  // History: one bit per pushed block that hits in the BTB: the predicted
  // direction of its first (lowest end offset) branch, newest at [0].  The block being pushed while its successor is
  // read is not in the history yet, so the index always leaves out the
  // predecessor's bit (history up to the block before it).
  // Each pushed block stores a snapshot {counters read, ways (valid, end),
  // index history, history before its own bit} in a 16-entry ring; its id
  // travels with the uops for training (way, index, counters) and redirect
  // repair (history).
  localparam int GA = 7;                  // block address bits in the index
  localparam int GK = 7;                  // folded history bits in the index
  // history bits folded into the index; GH must not be a multiple of GK, so
  // that some index bit takes an odd number of history bits (otherwise
  // periodic histories such as all-taken / all-not-taken fold to one index)
`ifndef BP_GH
`define BP_GH 15
`endif
  localparam int GH = `BP_GH;
  localparam int GHW = GH + 1;            // global history register (GH + lag)
  localparam int RB = 4 + 8 + GK + GHW;      // predictor part of the snapshot
  localparam int RW = RB + RSB + 32 + 8;      // + return stack {rsp, top}, target-cache history
  logic [GHW-1:0] ghist;
  logic          lsh;                     // the last pushed block added a history bit
  logic [GK-1:0] ih_rd, ih_q;
  logic [3:0]    gctr;                    // {way 1, way 0}
  logic [3:0]    bwp;
  logic [2*RW-1:0] ring_rd;
  wire [3:0]    rr_id  = redir_a ? rid_a : rid_e;
  logic [3:0]    t_bid;
  function automatic logic [GK-1:0] fold(input logic [GH-1:0] h);
    logic [GK-1:0] r;
    r = '0;
    for (int i = 0; i < GH; i++) r[i % GK] = r[i % GK] ^ h[i];
    return r;
  endfunction
  wire [RW-1:0] rt    = ring_rd[RW-1:0];          // training: snapshot of t_bid
  wire [GK-1:0] rt_ih = rt[GHW +: GK];
  wire [3:0]    rt_wv = rt[GHW+GK +: 4];          // {valid, end} of way 1 at fetch
  wire [3:0]    rt_w0 = rt[GHW+GK+4 +: 4];        // way 0
  wire [3:0]    rt_ct = rt[RB-1 -: 4];
  // redirect: the snapshot of the redirecting source's block (read port address
  // selected from registers)
  logic [GHW-1:0] rr_gh;
  logic          rbit;
  logic [RSB-1:0] rs_rsp;
  logic [31:0]   rs_top;
  always_comb begin
    logic [RW-1:0] r;
    logic [3:0] w0, w1;
    logic [2:0] fe, e;
    r  = ring_rd[RW +: RW];
    w1 = r[GHW+GK +: 4];
    w0 = r[GHW+GK+4 +: 4];
    fe = (w0[3] && (!w1[3] || w0[2:0] <= w1[2:0])) ? w0[2:0] : w1[2:0];
    e  = redir_a ? rlin_a : rlin_e;
    rr_gh  = r[GHW-1:0];
    // the block's history bit: the branch's direction if it is the block's
    // first known branch, else 0 (the first branch was not taken)
    rbit   = (!(w0[3] || w1[3]) || (e <= fe)) ? redir_tk : 1'b0;
    rs_rsp = r[RW-9 -: RSB];
    rs_top = r[RW-9-RSB -: 32];
  end
  // Committed return stack (CALL / RET as they complete in E).  An E redirect
  // restores the whole speculative stack from it: everything older has
  // completed, nothing younger is valid.  (The ring snapshot holds only {rsp,
  // top}; wrong-path pops followed by pushes overwrite entries below the top,
  // and the E mispredict shadow is long.)  A / D redirects use the snapshot.
  logic [RSB-1:0] crsp;
  always_ff @(posedge clk) begin
    if (rst)          crsp <= '0;
    else if (ce_push) crsp <= crsp + 1'b1;
    else if (ce_pop)  crsp <= crsp - 1'b1;
  end
  wire          rs_e   = !redir_a;
  // (an E redirect restores from the committed stack: snapshots of A / D only)
  wire [RSB-1:0] rr_rsp = rs_e ? crsp : rs_rsp;
  // Both stacks in LUT RAM.  An E redirect does not copy the committed stack into the
  // speculative one: it marks every speculative entry as "committed" (ovl), and a
  // speculative entry reads the committed stack until a push writes it.  (Committed
  // pushes after the redirect write entries the speculative stack has already pushed.)
  wire [RSB-1:0] crsp_m1 = crsp - 1'b1;
  wire [RSB-1:0] rsp_m1  = rsp - 1'b1;
  // One read port of the committed stack: an E redirect reads its top, or the entry below for
  // the redirecting RET's pop; otherwise the entry a speculative pop exposes.
  logic [31:0]  cr_rd, sp_rd;
  wire  [RSB-1:0] cr_a = redir_v ? ((redir_rpop && !redir_rpush) ? crsp_m1 : crsp) : rsp_m1;
  logic [RSD-1:0] ovl;
  tetrium_lutram #(.AW(RSB), .DW(32), .NR(1)) u_cras (
      .clk, .clr(rst), .we(ce_push), .waddr(crsp + 1'b1), .wdata(ce_rip), .raddr(cr_a), .rdata(cr_rd));
  // history seen by the lookup issued this cycle (leaving out the predecessor's bit)
  logic [GHW-2:0] hview;
  logic        tk;
  always_comb begin
    if (redir_v)                       hview = rr_gh[GHW-2:0];    // predecessor = redirecting block
    else if (tk || (!dv && lsh))       hview = ghist[GHW-1:1];    // predecessor already shifted in
    else                               hview = ghist[GHW-2:0];
  end
  assign ih_rd = fold(hview[GH-1:0]);
  always_ff @(posedge clk) ih_q <= ih_rd;
  logic [1:0]    gp_we;                   // per way: a way's counter is written alone
  logic [3:0]    gp_wd;
  generate
  for (w = 0; w < 2; w = w + 1) begin : g_gp
    tetrium_bram #(.AW(GK + GA), .DW(2), .INIT(2'd2)) u_gp (
        .clk(clk), .re(1'b1), .raddr({ih_rd, rd_addr[GA+2:3]}), .rdata(gctr[2*w +: 2]),
        .we(gp_we[w]), .waddr({rt_ih, t_lin[GA+2:3]}), .wdata(gp_wd[2*w +: 2]));
  end
  endgenerate
  // the snapshot is written one cycle after the push (keeps the many ring
  // write enables off q_push); it is read at the earliest two cycles later
  logic          rg_we;
  logic [3:0]    rg_wa;
  logic [RW-1:0] rg_wd;
  logic [7:0]  tch_q;
  always_ff @(posedge clk) begin
    rg_we <= q_push && !rst;
    rg_wa <= bwp;
    rg_wd <= {tch_q, rsp, ras_top, gctr, w_vt[0], w_end[0], w_vt[1], w_end[1], ih_q, ghist};
  end
  tetrium_lutram #(.AW(4), .DW(RW), .NR(2)) u_ring (
      .clk(clk), .clr(rst), .we(rg_we), .waddr(rg_wa), .wdata(rg_wd),
      .raddr({rr_id, t_bid}), .rdata(ring_rd));
  assign q_bid = bwp;

  // ---------------------------------------------------------------- indirect target cache
  // 256 entries {tag = lin[14:11], target}, direct-mapped, index = block address ^ folded
  // direction history ^ hash of the last two indirect targets (updated as E trains them, in
  // program order: the jumps still in flight are not in it).  Read with the BTB; a hit for
  // a BTB way marked indirect predicts its target (else the BTB's last target).  The hash
  // used by a block's lookup is kept in the ring for its training.  Written only when such
  // a jump was mispredicted: jumps with a stable target stay out of it (no extra bubble).
  logic [7:0]  tp1, tp2;                  // folded last / previous indirect target
  wire  [7:0]  tch   = tp1 ^ {tp2[3:0], tp2[7:4]};
  wire  [7:0]  tc_ra = rd_addr[10:3] ^ {1'b0, ih_rd} ^ tch;
  always_ff @(posedge clk) tch_q <= tch;
  wire  [7:0]  rt_tch = rt[RW-1 -: 8];
  wire         tc_we  = t_we && t_tcw && t_taken && !t_inval;
  logic [35:0] tcr;
  tetrium_bram #(.AW(8), .DW(36)) u_tc (
      .clk(clk), .re(1'b1), .raddr(tc_ra), .rdata(tcr),
      .we(tc_we), .waddr(t_lin[10:3] ^ {1'b0, rt_ih} ^ rt_tch), .wdata({t_lin[14:11], t_tgt}));
  always_ff @(posedge clk)
    if (rst) begin tp1 <= '0; tp2 <= '0; end
    else if (t_we && t_ind && t_taken && !t_inval) begin tp2 <= tp1; tp1 <= t_tgt[8:1] ^ t_tgt[16:9]; end

  // prediction: first way predicted taken
  wire [1:0] w_tk = w_hit & {gctr[3], gctr[1]};     // base (fast) prediction
  wire       sel1 = w_tk[1] && (!w_tk[0] || (w_end[1] < w_end[0]));
  wire       bhit       = |w_hit;
  wire       first1     = w_hit[1] && (!w_hit[0] || (w_end[1] < w_end[0]));
  wire       hbit       = first1 ? w_tk[1] : w_tk[0];      // first branch's direction
  wire       pred_taken = |w_tk;
  wire [BW-1:0] be      = sel1 ? bw[1] : bw[0];
  wire [1:0]    be_kind = be[BW-1 -: 2];
  wire [2:0]    be_end  = be[34:32];
  // the target cache overrides the BTB's last target
  wire          wind0   = bw[0][BW-4] && (bw[0][BW-1 -: 2] != 2'd2);
  wire          wind1   = bw[1][BW-4] && (bw[1][BW-1 -: 2] != 2'd2);
  wire          tc_use  = (sel1 ? wind1 : wind0) && (tcr[35:32] == f_lin[14:11]);
`ifdef BPDBG
  always_ff @(posedge clk) begin
    if (q_push) $display("F push lin=%05x ip=%04x hit=%b pt=%0d end=%0d kind=%0d tgt=%04x bid=%0d ctr=%h",
                         f_lin, f_bip, w_hit, pred_taken, be_end, be_kind, tgt_ip, bwp, gctr);
    if (redir_v) $display("F redir csb:ip=%08x:%08x a=%0d br=%0d tk=%0d", redir_csb, redir_ip, redir_a, redir_br, redir_tk);
    if (t_we) $display("F train lin=%05x tk=%0d inval=%0d kind=%0d tgt=%04x way=%b", t_lin, t_taken, t_inval, t_kind, t_tgt, t_way);
  end
`endif

  // training: registered, write-only.  The snapshot of the branch's fetch block
  // gives the way that holds it (by end offset) or the way to replace, and the
  // counters read at prediction time (2-bit saturating update).
  always_ff @(posedge clk) begin
    t_we <= !rst && btb_we;
    t_taken <= btb_taken; t_inval <= btb_inval; t_lin <= btb_lin; t_tgt <= btb_tgt;
    t_kind <= btb_kind; t_bid <= btb_bid; t_ind <= btb_ind; t_tcw <= btb_tcw;
  end
  logic       rr_bit;                     // alternating victim when both ways are in use
  always_ff @(posedge clk)
    if (rst) rr_bit <= 1'b0;
    else if (t_we && t_taken) rr_bit <= !rr_bit;
  wire  m0 = rt_w0[3] && (rt_w0[2:0] == t_lin[2:0]);
  wire  m1 = rt_wv[3] && (rt_wv[2:0] == t_lin[2:0]) && !m0;
  wire  vict1 = rt_w0[3] && (!rt_wv[3] || rr_bit);
  logic [1:0] t_way;                      // one-hot way trained
  always_comb begin
    logic [1:0] c;
    c = 2'd0;
    t_way = m0 ? 2'b01 : m1 ? 2'b10 : (vict1 ? 2'b10 : 2'b01);
    btb_wr = 2'b00; btb_wdata = {t_kind, 1'b1, t_ind, t_lin[19:BA+3], t_lin[2:0], t_tgt};
    gp_wd  = rt_ct;
    gp_we  = 2'b00;
    if (t_we) begin
      if (t_inval) begin
        btb_wr = {m1, m0}; btb_wdata[BW-3] = 1'b0;          // drop the entry (valid = 0)
      end else if (m0 || m1 || t_taken) begin
        if (t_taken) btb_wr = t_way;                        // (re)write the entry
        gp_we = t_way;
        for (int w = 0; w < 2; w++)
          if (t_way[w]) begin
            c = rt_ct[2*w +: 2];
            if (!(m0 || m1)) gp_wd[2*w +: 2] = 2'd2;        // new entry: weakly taken
            else gp_wd[2*w +: 2] = t_taken ? ((c == 2'd3) ? 2'd3 : c + 2'd1)
                                           : ((c == 2'd0) ? 2'd0 : c - 2'd1);
          end
      end
    end
  end

  // ---------------------------------------------------------------- next PC
  wire        hit   = dv && |hvf && lp_ok;
  // (no pushes while a store's update is on its way into the line)
  wire        run   = (st == S_RUN) && f_valid && !redir_v && !stop && !u_v && !pd_upd;
  // bubble cycle: read the predicted target
  logic [31:0] tk_lin;
  logic [31:0] tk_ip;
  assign      q_push = run && hit && !q_full && !tk;
  // (no wrap at 64 KB: bytes beyond the code segment limit fault in A)
  wire [31:0] blk_ip = f_bip;
  logic [31:0] seq_lin;
  always_comb seq_lin = a20({f_lin[31:3], 3'b000} + 32'd8);
  wire [31:0] seq_ip  = blk_ip + 32'd8;

  // ---------------------------------------------------------------- return address stack
  wire         p_ret    = pred_taken && (be_kind == 2'd2);
  wire         p_call   = pred_taken && (be_kind == 2'd1);
  (* keep = "true" *) wire [31:0] cret0 = blk_ip + {28'd0, {1'b0, w_end[0]} + 4'd1};  // IP after the predicted CALL
  (* keep = "true" *) wire [31:0] cret1 = blk_ip + {28'd0, {1'b0, w_end[1]} + 4'd1};
  wire  [31:0] call_ret = sel1 ? cret1 : cret0;
  // per-way final target (RAS for a return), then the way select
  wire  [31:0] wti0 = (bw[0][BW-1 -: 2] == 2'd2) ? ras_top : bw[0][31:0];
  wire  [31:0] wti1 = (bw[1][BW-1 -: 2] == 2'd2) ? ras_top : bw[1][31:0];
  wire  [31:0] tgt_ip   = sel1 ? wti1 : wti0;
  // Far predictions (real mode / V86, where an offset fits 16 bits): a target or return
  // address with nonzero upper half is {selector, offset} of a far transfer that changes
  // CS.  The bubble cycle adds the registered target (offset) to its code segment base
  // (f_cs, or the far selector's) for the read address.
  wire         far_sel  = rm && (tgt_ip[31:16] != 16'h0) && !tc_use;
  logic        tk_fcs;                 // a far prediction: tk_ip = {selector, offset}
  wire  [31:0] tk_base  = tk_fcs ? {12'h0, tk_ip[31:16], 4'h0} : f_cs;
  wire  [31:0] tk_off   = tk_fcs ? {16'h0, tk_ip[15:0]} : tk_ip;
  always_comb       tk_lin   = a20(tk_base + tk_off);
  // The array write is registered (one cycle late, off the hit -> q_push path).
  // A pop never reads the slot still pending: that slot is the new top, whose
  // value is in ras_top, and a pop reads the one below it.
  logic        rw_v;
  logic [RSB-1:0] rw_a;
  logic [31:0] rw_d;
  // On a redirect the stack is restored to its state before the redirecting
  // uop's block (snapshot), then that uop's own CALL / RET is applied.  Only an E
  // redirect pops (A redirects push, D redirects neither: tetrium_core), so the entry
  // below the restored top comes from the committed stack alone.
`ifdef SIM
  always_ff @(posedge clk)
    if (!rst && redir_v && redir_rpop && !redir_rpush && !rs_e) $error("return stack pop on an A / D redirect");
`endif
  // The pending array write's address / data are loaded every cycle (selected
  // by the registered redirect / override state only); just rw_v, rsp and
  // ras_top depend on the late push decision (BTB hit -> way -> call / ret).
  wire  [RSB-1:0] base_sp = redir_v ? rr_rsp : rsp;           // stack before this cycle's op
  logic [31:0] pq_d;
  wire  [31:0] push_d  = redir_v ? redir_rip : pq_d;
  // A predicted CALL / RET (always a taken block, so the next cycle is the
  // bubble) is applied one cycle later: the next block that can read the stack
  // is pushed two cycles after it.  A redirect / override in the bubble cycle
  // replaces it.
  logic        pq_push, pq_pop;
  always_ff @(posedge clk) begin
    pq_push <= !rst && !redir_v && q_push && p_call;
    pq_pop  <= !rst && !redir_v && q_push && p_ret;
    // (a far CALL that changes CS pushes {its selector, return offset})
    pq_d    <= (rm && (tgt_ip[31:16] != 16'h0)) ? {f_cs[19:4], call_ret[15:0]} : call_ret;
  end
  logic        do_push, do_pop;
  always_comb begin
    if (redir_v)    begin do_push = redir_rpush; do_pop = !redir_rpush && redir_rpop; end
    else            begin do_push = pq_push; do_pop = pq_pop; end
  end
  always_ff @(posedge clk) begin
    rw_v <= !rst && do_push;
    rw_a <= base_sp + 1'b1;
    rw_d <= push_d;
    if (rst) begin
      rsp <= '0; ras_top <= '0;
    end else begin
      rsp     <= do_push ? base_sp + 1'b1 : do_pop ? base_sp - 1'b1 : base_sp;
      ras_top <= do_push ? push_d : redir_v ? (rs_e ? cr_rd : rs_top) : do_pop ? (ovl[rsp_m1] ? cr_rd : sp_rd) : ras_top;
    end
    if (rst || (redir_v && rs_e)) ovl <= '1;
    else if (rw_v) ovl[rw_a] <= 1'b0;
  end
  tetrium_lutram #(.AW(RSB), .DW(32), .NR(1)) u_ras (
      .clk, .clr(rst), .we(rw_v), .waddr(rw_a), .wdata(rw_d), .raddr(rsp_m1), .rdata(sp_rd));
  logic [31:0] redir_lin;
  always_comb redir_lin = a20(redir_csb + redir_ip);
  // block IP of a redirect / predicted target: one subtractor, its inputs selected by the
  // registered redirect (the 2:1 select fits the adder's input LUTs)
  wire [31:0] bip_rt = (redir_v ? redir_ip : tk_off) - {29'd0, redir_v ? redir_lin[2:0] : tk_lin[2:0]};

  // The BRAM always reads the next sequential block when the current data is
  // valid; if that block is not consumed (miss / queue full) dv drops and the
  // current address is re-read.  After a predicted-taken push the target is
  // read in the bubble cycle.  The read address comes only from registers.
  assign rd_addr = redir_v ? redir_lin : tk ? tk_lin : dv ? seq_lin : f_lin;
  always_comb begin
    if (redir_v)     f_lin_next = redir_lin;
    else if (tk)     f_lin_next = tk_lin;
    else if (q_push) f_lin_next = seq_lin;
    else             f_lin_next = f_lin;
  end

  assign q_data = {bram_hi, bram_lo};
  assign q_pd   = {bpd_hi, bpd_lo};
  assign q_s    = f_lin[2:0];
  assign q_e    = pred_taken ? be_end : 3'd7;
  assign q_pt   = pred_taken;
  assign q_ptgt = tc_use ? tcr[31:0] : tgt_ip;
  assign q_lin  = f_lin[31:3];
  assign q_ip   = f_bip;

  // ---------------------------------------------------------------- uncacheable code (PCD)
  // A line filled from a page with PCD set is used once: it becomes valid as any fill,
  // and is invalidated as soon as fetch pushes a block of another line, is redirected or
  // starts another fill (the next entry into it reads memory again).
  logic             fill_nc;               // the fill in progress is from a PCD page
  logic             nc_v;                  // such a line is valid: {set, way}
  logic [ISETB-1:0] nc_set;
  logic [1:0]       nc_way;
  logic             nc_inv;                // its invalidation is pending (tag port)
  logic [ISETB-1:0] nc_iset;
  logic [1:0]       nc_iway;
  logic           inv_pend;
  wire              nc_wr = nc_inv && (st != S_INIT) && !inv_pend;
  always_ff @(posedge clk) begin
    if (rst) begin nc_v <= 1'b0; nc_inv <= 1'b0; end
    else begin
      if (nc_wr) nc_inv <= 1'b0;
      if (st == S_FILLTAG && fill_nc && !nc_inv && !inv_pend) begin
        nc_v <= 1'b1; nc_set <= fill_line[IWB-1:LB]; nc_way <= fill_way;
      // (a pushed block hit: its line is the one in set f_lin, way fway)
      end else if (nc_v && ((q_push && (f_lin[IWB-1:LB] != nc_set || fway != nc_way)) || redir_v || st == S_FILL)) begin
        nc_v <= 1'b0; nc_inv <= 1'b1; nc_iset <= nc_set; nc_iway <= nc_way;
      end
    end
  end

  // ---------------------------------------------------------------- snoop
  // External writes and this CPU's stores invalidate matching I-cache lines.
  // A store that hits a valid line is self-modifying code: smc_hit makes E
  // refetch after its instruction boundary, so instructions fetched before the
  // store are not executed; fills wait for the store buffer.
  logic [INW-1:0] inv_wv;
  logic [ISETB-1:0] inv_idx;
  logic [ITAGB-1:0] fill_tag;
  // the store's lines are looked up while it is in E (registered with the W
  // address registers, same enable), and used when W hands it to the buffer
  // A store whose bytes span two lines (eh_x) holds W for one cycle, in which the port looks up
  // its second line (no store moves into W meanwhile, the one in E repeats its lookup)
  // (eh1: the second line's hits, none for a store within one line)
  logic [INW-1:0] eh0_q, eh1_q;
  logic           eh_x;
  wire            lk_w = eh_x && w_occ;
  wire [31:3]     wsn_l1 = w_lin4;         // (its second block: only used with wsn_nb)
  assign lk_a = lk_w ? wsn_l1 : est_l0;
  always_ff @(posedge clk)
    if (rst) eh_x <= 1'b0;
    else if (!hold_w) begin eh0_q <= hw0; eh1_q <= '0; eh_x <= est_v && est_x; end
    else if (lk_w) begin eh1_q <= hw0; eh_x <= 1'b0; end
  wire  ws_h0 = wsn_v && |eh0_q;
  wire  ws_h1 = wsn_v && |eh1_q;
  // The ways to update: the same hits, less a way whose line was replaced since the lookup (a store
  // can wait in W while a fill ends; the refetch is still asked for).  A lookup in the tag write's
  // cycle sees the old tag: the store is in W in the next cycle, S_RETRY.
  logic [INW-1:0] uh0_q, uh1_q, uh0_n, uh1_n;
  wire            u_rep = (st == S_FILLTAG) || (st == S_RETRY);
  always_comb begin
    uh0_n = uh0_q; uh1_n = uh1_q;
    if (u_rep && wsn_l0[IWB-1:LB] == fill_line[IWB-1:LB]) uh0_n[fill_way] = 1'b0;
    if (u_rep && wsn_l1[IWB-1:LB] == fill_line[IWB-1:LB]) uh1_n[fill_way] = 1'b0;
  end
  wire            w_x = wsn_nb && (&wsn_l0[LB-1:3]);
  always_ff @(posedge clk) begin
    if (!hold_w) begin uh0_q <= hw0; uh1_q <= '0; end
    else begin uh0_q <= uh0_n; uh1_q <= lk_w ? hw0 : uh1_n; end
    if (rst) u_v <= 1'b0;
    else if (u_v) begin
      if (u_go) u_s2 <= 1'b1;
      if (u_end) u_v <= 1'b0;
    end else if (ws_h0 || ws_h1) begin
      u_v <= 1'b1; u_s2 <= 1'b0;
    end
    if (!u_v) begin
      u_d  <= w_d; u_b0 <= w_be0; u_b1 <= w_be1; u_two <= w_be1 != 4'h0;
      u_a0 <= {wsn_l0[IWB-1:3], w_a2}; u_a1 <= {w_lin4[IWB-1:3], !w_a2};
      u_w0 <= uh0_n; u_w1 <= w_x ? uh1_n : uh0_n;
    end
  end
  // A line must not become valid if a store to it passed W during its fill (the store may not have
  // reached memory before the fill read it): pois.  (A line that is present never misses, so none of
  // its blocks are in the pipeline while it is filled.)
  // Only W is checked (registers; the store in E was a worst path): a store in E in the cycle
  // the tag is written (S_FILLTAG) looks the I-cache up before the line is valid, and is in W
  // in the next cycle, S_RETRY, where the valid bit is written once more with that store
  // checked.  (A store that is still in E then finds the line valid.)
  // An external snoop of the line during the fill poisons it too.  One in S_FILLTAG shows in S_RETRY.
  function automatic logic sl(input logic [31:4] a, input logic [31:4] b);
    return a[31:LB] == b[31:LB];
  endfunction
  logic pois;
  wire  w_fl0 = w_occ && sl(wsn_l0[31:4], fill_line);
  wire  w_fl1 = w_occ && w_two && sl(w_lin4[31:4], fill_line);
  wire  pois_n = pois || w_fl0 || w_fl1;
  wire  fill_hit_sn = snp_v && (snp_line[31:LB] == fill_line[31:LB]);
  assign smc_hit  = ws_h0 || ws_h1;
  // (blocks of that line fetched along a predicted path before the snoop may already
  // be in the pipeline: E refetches at the next instruction boundary, as for a store.
  // A real 486 fetches past a jump only once it executes, so DMA'd code is always seen)
  // (the snoop port has no validity: a match of an invalid line is no hit)
  assign snp_hit = inv_pend && ((st == S_INIT) || |(lv_cur & inv_wv));
  // smc_hold = u_v || eh_x, the first registered from its next value (W hold path)
  logic smc_hold_q;
  assign smc_hold = smc_hold_q || eh_x;
`ifdef SIM
  // (statistics: stores accepted from W, and those that spanned two lines: one W cycle each)
  longint st_n = 0, st_x = 0;
  always_ff @(posedge clk) begin
    if (wsn_v) st_n <= st_n + 1;
    if (lk_w) st_x <= st_x + 1;
  end
  final if (st_n != 0) $display("fetch: %0d stores, %0d spanning two lines (one W cycle each)", st_n, st_x);
`endif
  always_ff @(posedge clk) begin
    if (rst) begin
      inv_pend <= 1'b0;
      inv_idx  <= '0;
      smc_hold_q <= 1'b0;
    end else begin
      inv_pend <= snp_v && |hvs;
      inv_wv   <= hvs;
      inv_idx  <= snp_line[IWB-1:LB];
      smc_hold_q <= u_v ? !u_end : (ws_h0 || ws_h1);
    end
  end

`ifdef SIM
  // a store that passed W without an I-cache hit leaves no valid copy of its blocks behind
  // (fills that overlap it: pois)
  logic [ITAGB-1:0] ck_tag [1 << ISETB][INW];
  logic [INW-1:0]   ck_lv [1 << ISETB];
  // the content every line must have: fill beats and the stores accepted while it was valid, against
  // each block (and its predecode) fetched
  logic [63:0]      ck_d [INW][1 << IROWB];
  wire              ck_rep = (st == S_FILL) || (st == S_FILLTAG);
  always_ff @(posedge clk) if (!rst) begin
    for (int w = 0; w < INW; w++) begin
      if (wsn_v) for (int k = 0; k < 4; k++) begin
        if (w_be0[k] && ck_lv[wsn_l0[IWB-1:LB]][w] && ck_tag[wsn_l0[IWB-1:LB]][w] == wsn_l0[31:IWB] &&
            !(ck_rep && wsn_l0[IWB-1:LB] == fill_line[IWB-1:LB] && 2'(w) == vway))
          ck_d[w][wsn_l0[IWB-1:3]][32*w_a2 + 8*k +: 8] <= w_d[8*k +: 8];
        if (w_be1[k] && ck_lv[w_lin4[IWB-1:LB]][w] && ck_tag[w_lin4[IWB-1:LB]][w] == w_lin4[31:IWB] &&
            !(ck_rep && w_lin4[IWB-1:LB] == fill_line[IWB-1:LB] && 2'(w) == vway))
          ck_d[w][w_lin4[IWB-1:3]][32*(!w_a2) + 8*k +: 8] <= w_d[8*k +: 8];
      end
    end
    if (st == S_FILL && fill_we) for (int k = 0; k < 2; k++)
      if (fill_hm[k]) ck_d[fill_way][{fill_line[IWB-1:LB], fill_row[LB-4:0]}][32*k +: 32] <= fill_data[32*k +: 32];
    if (q_push) begin
      if (q_data != ck_d[fway][f_lin[IWB-1:3]]) $fatal(1, "fetch: wrong I-cache data (%08x: %016x, expected %016x)", f_lin, q_data, ck_d[fway][f_lin[IWB-1:3]]);
      for (int k = 0; k < 8; k++) if (q_pd[PDW*k +: PDW] != pdec(q_data[8*k +: 8])) $fatal(1, "fetch: wrong predecode (%08x byte %0d)", f_lin, k);
    end
    if (u_v && wsn_v) $fatal(1, "fetch: a store accepted during an update");
  end
  logic             ck_v, ck_p;
  logic [31:3]      ck_l0, ck_l1;
  logic [INW-1:0]   ck_h0, ck_h1;
  always_ff @(posedge clk) begin
    for (int w = 0; w < INW; w++)
      if (tag_we[w]) ck_tag[tag_waddr][w] <= (st == S_INIT) ? {{(ITAGB-2){1'b1}}, 2'(w)} : tag_wdata;
    if (lv_we) ck_lv[lv_wa] <= lv_wd;
    ck_v <= !rst && wsn_v; ck_l0 <= wsn_l0; ck_l1 <= wsn_nb ? wsn_l1 : wsn_l0; ck_h0 <= eh0_q; ck_h1 <= w_x ? eh1_q : eh0_q;
    ck_p <= !rst && st == S_RETRY;
    if (!rst && ck_v && st != S_RETRY && st != S_INIT)
      for (int w = 0; w < INW; w++) begin
        if (ck_tag[ck_l0[IWB-1:LB]][w] == ck_l0[31:IWB] && ck_lv[ck_l0[IWB-1:LB]][w] && !ck_h0[w])
          $fatal(1, "fetch: a stored block is valid in the I-cache (%08x)", {ck_l0, 3'b000});
        if (ck_l1 != ck_l0 && ck_tag[ck_l1[IWB-1:LB]][w] == ck_l1[31:IWB] &&
            ck_lv[ck_l1[IWB-1:LB]][w] && !ck_h1[w])
          $fatal(1, "fetch: a stored block is valid in the I-cache (%08x, second)", {ck_l1, 3'b000});
      end
    // (a snoop in the last S_RETRY cycle: its invalidation comes now)
    if (!rst && ck_p && st == S_RUN && !inv_pend && pois && ck_lv[fill_line[IWB-1:LB]][fill_way])
      $fatal(1, "fetch: a poisoned fill is valid (%08x)", {fill_line, 4'h0});
  end
`endif

  // valid bit write: a sweep, an external snoop, a PCD line left by fetch, a fill (valid unless poisoned)
  always_comb begin
    tag_we    = '0;
    tag_waddr = fill_line[IWB-1:LB];
    tag_wdata = fill_tag;
    lv_we     = 1'b1;
    lv_wa     = fill_line[IWB-1:LB];
    lv_wd     = lv_cur;
    if (st == S_INIT) begin
      tag_we    = '1;
      tag_waddr = init_cnt;
      lv_wa     = init_cnt;
      lv_wd     = '0;
    end else if (inv_pend) begin
      lv_wa     = inv_idx;
      lv_wd     = lv_cur & ~inv_wv;
    end else if (nc_inv) begin
      lv_wa     = nc_iset;
      lv_wd     = lv_cur & ~(INW'(1) << nc_iway);
    end else if (st == S_FILLTAG || st == S_RETRY) begin
      tag_we[fill_way] = (st == S_FILLTAG);
      lv_wd[fill_way]  = !pois_n;                  // (S_RETRY: again, see pois)
    end else lv_we = 1'b0;
  end

  // ---------------------------------------------------------------- replacement (tree PLRU)
  // written (one cycle late) on fetch hits (pushed blocks) and fills
  localparam int IPB = (INW > 1) ? INW - 1 : 1;
  logic             ipu_v;
  logic [ISETB-1:0] ipu_set;
  logic [1:0]       ipu_way;
  logic [IPB-1:0]   ipl;
  // (the tree bits of a set in one RAM, written read-modify-write through a port at
  // the write address: only the bits on the accessed way's path change)
  logic [IPB-1:0]   ipl_cur, ipl_wd;
  always_comb begin
    ipl_wd = ipl_cur;
    for (int k = 0; k < IPB; k++)
      if ((k == 0) || (INW == 4 && ((k == 1) == (ipu_way[1] == 1'b0))))
        ipl_wd[k] = (k == 0) ? ((INW == 4) ? !ipu_way[1] : !ipu_way[0]) : !ipu_way[0];
  end
  tetrium_lutram #(.AW(ISETB), .DW(IPB), .NR(2)) u_pl (
      .clk(clk), .clr(rst), .we(ipu_v), .waddr(ipu_set), .wdata(ipl_wd),
      .raddr({ipu_set, f_lin[IWB-1:LB]}), .rdata({ipl_cur, ipl}));
  // victim: chosen in the first fill cycle from the vectors registered at the
  // miss (the first beat is written two cycles later at the earliest)
  logic [INW-1:0] mv_tp, mv_v;
  logic [IPB-1:0] mv_pl;
  always_ff @(posedge clk) begin mv_tp <= tpf; mv_v <= vf; mv_pl <= ipl; end
  always_comb begin
    if (INW == 4)      ivict = mv_pl[0] ? {1'b1, mv_pl[IPB-1]} : {1'b0, mv_pl[INW > 2 ? 1 : 0]};
    else if (INW == 2) ivict = {1'b0, mv_pl[0]};
    else               ivict = 2'd0;
    for (int w = INW - 1; w >= 0; w--) if (!mv_v[w]) ivict = 2'(w);   // an empty way first
    // a way has the line's partial tag: that way, so the partial tags of a set stay distinct
    // (the line itself, invalid; or another line,
    // ~1 % of the fills)
    for (int w = 0; w < INW; w++) if (mv_tp[w]) ivict = 2'(w);
  end
  function automatic logic [1:0] ienc(input logic [INW-1:0] v);
    logic [1:0] r;
    r = '0;
    for (int w = 0; w < INW; w++) if (v[w]) r = r | 2'(w);
    return r;
  endfunction
  always_ff @(posedge clk) begin
    ipu_v   <= !rst && (q_push || st == S_FILLTAG);
    ipu_set <= (st == S_FILLTAG) ? fill_line[IWB-1:LB] : f_lin[IWB-1:LB];
    ipu_way <= (st == S_FILLTAG) ? fill_way : fway;
  end

  assign fill_req  = (st == S_FILL);
  assign cs_o      = f_cs;
  logic  ia_pend;
  assign inv_busy  = ia_pend || (st == S_INIT);

  // ---------------------------------------------------------------- paging state
  logic fw_out, fw_stale;          // walk requested / redirected meanwhile (result unused)
  logic [31:12] fw_a;              // its page
  assign fl_a     = f_lin[31:12];
  // (a block wholly beyond the CS limit is not translated: the 486 prefetcher stops at the
  //  limit, no walk sets an accessed bit; exec raises its #GP(0) (ffgp) at the fault state)
  assign fw_lin   = f_lin;
  wire   fw_past  = (st == S_FW) && !fw_out && !fw_stale && fe_drained && f_past;
  assign f_req    = (st == S_FW) && !fw_out && !fw_stale && fe_drained && !f_past;
  assign ff_flt   = (st == S_FAULT);
  // fills: a fetch walk
  always_comb begin
    it_we = (st == S_FW) && f_done && w_ok; it_wa = fw_a[12 +: FSB];
    it_wd = {fw_a, w_e[24:5], w_e[4], w_e[1]};
  end
  always_ff @(posedge clk) begin
    if (rst || lpf_kill) it_v <= '0;
    else if (it_we) it_v[it_wa] <= 1'b1;
    if (rst) begin fw_out <= 1'b0; fw_stale <= 1'b0; end
    else begin
      if (f_req && f_acc) begin fw_out <= 1'b1; fw_a <= f_lin[31:12]; end
      else if (f_done) fw_out <= 1'b0;
      if (st != S_FW || f_done) fw_stale <= 1'b0;
      else if (redir_v || stop) fw_stale <= 1'b1;
    end
    if (st == S_FW && f_done) begin ff_err <= w_err; ff_lin <= f_lin; end
    else if (fw_past) begin ff_err <= 3'd0; ff_lin <= f_lin; end
  end

`ifdef SIM
  logic ptr;
  initial ptr = $test$plusargs("ptrace");
  st_t st_q;
  always_ff @(posedge clk) begin
    st_q <= st;
    if (ptr && (f_req && f_acc || f_done)) $display("F walk acc=%0d done=%0d fw_out=%0d st=%0d", f_req && f_acc, f_done, fw_out, st);
    if (ptr && st != st_q)
      $display("F st %0d -> %0d f_lin=%08x lp_ok=%0d lpf=%0d:%05x ppn=%05x dr=%0d req=%0d", st_q, st, f_lin, lp_ok, fq_v, fq_vpn, fppn, fe_drained, f_req);
  end
`endif
  // ---------------------------------------------------------------- FSM
  always_ff @(posedge clk) begin
    if (rst) begin             // (no reset of fill_line / fill_tag, only used in a fill: it was a gate in a worst path)
      st       <= S_INIT;     // (also in simulation: distinct tags per way)
      init_cnt <= '0;
      f_valid  <= 1'b0;
      f_lin    <= '0;
      f_bip    <= '0;
      f_cs     <= '0;
      dv       <= 1'b0;
      tk       <= 1'b0;
      pois     <= 1'b0;
      ghist    <= '0;
      lsh      <= 1'b0;
      bwp      <= '0;
      ia_pend  <= 1'b0;
    end else begin
      if (inv_all) ia_pend <= 1'b1;
      f_lin <= f_lin_next;
      dv    <= redir_v || tk || (dv && q_push) || !dv;
      tk    <= !redir_v && !stop && q_push && pred_taken;
      tk_fcs <= far_sel;
      tk_ip  <= tc_use ? tcr[31:0] : tgt_ip;
      // global history: repaired from the redirecting block's snapshot
      if (redir_v) begin
        // the block's bit: the branch's direction if it is the block's first
        // known branch, else 0 (the first branch was not taken)
        ghist <= redir_br ? {rr_gh[GHW-2:0], rbit} : rr_gh;
        lsh   <= redir_br;
      end else if (q_push) begin
        bwp <= bwp + 1'b1;
        lsh <= bhit;
        if (bhit) ghist <= {ghist[GHW-2:0], hbit};
      end
      // the boot redirect reads the ring slot of an id no block has written: the history
      // starts empty instead (else X in a 4-state simulation, from the first branch on)
      if (boot) ghist <= '0;
      if (redir_v) begin
        f_valid  <= 1'b1;
        f_bip    <= bip_rt;
        f_cs     <= redir_csb;
      end else if (stop) begin
        f_valid  <= 1'b0;
      end else if (tk) begin
        f_bip    <= bip_rt;
        if (tk_fcs) f_cs <= tk_base;
      end else if (q_push) begin
        f_bip    <= seq_ip;
      end
      case (st)
        S_INIT: begin
          init_cnt <= init_cnt + 1'b1;
          if (&init_cnt) st <= S_RUN;
        end
        S_RUN: begin
          if (ia_pend) begin
            st       <= S_INIT;
            init_cnt <= '0;
            ia_pend  <= inv_all;
          end else if (run && dv && !tk && !lp_ok) st <= S_FW;
          else if (run && dv && !hit && !tk) begin
            st        <= S_FILL;
            fill_line <= f_phy[31:4];
            fill_tag  <= f_phy[31:IWB];
            fill_way0 <= 1'b1;
            pois      <= 1'b0;
            fill_nc   <= !fq_np && fq_pcd;
          end
        end
        S_FILL: begin
          if (fill_way0) begin fill_way <= ivict; fill_way0 <= 1'b0; end
          pois <= fill_hit_sn || pois_n;
          if (fill_done) st <= S_FILLTAG;
        end
        S_FILLTAG: begin
          pois <= fill_hit_sn || pois_n;
          if (!inv_pend && !nc_inv) st <= S_RETRY;
        end
        S_RETRY: begin       // BRAM re-read of f_lin happens in this cycle
          // (the valid bits' write port: an invalidation goes first; a PCD line already left
          // by fetch stays invalid)
          pois <= fill_hit_sn || nc_inv || pois_n;
          if (!inv_pend && !nc_inv) st <= S_RUN;
        end
        // walk, once nothing older is left; a redirect meanwhile only waits for it
        S_FW: if (f_done) st <= (w_ok || fw_stale) ? S_RUN : S_FAULT;
              else if (fw_past) st <= S_FAULT;
        S_FAULT: ;
        default: st <= S_RUN;
      endcase
      // data of the BRAM is not valid for f_lin while filling / right after
      // (nor the I-TLB entry read in the cycle a walk writes it)
      // (nor a row read in the cycle an update writes it)
      if (st == S_FILL || st == S_FILLTAG || st == S_INIT || it_we || pd_upd) dv <= 1'b0;
      if ((redir_v || stop) && (st == S_FAULT || (st == S_FW && !fw_out && !(f_req && f_acc))))
        st <= S_RUN;
      // a cache sweep (INVD / WBINVD in E) does not wait for a fetch translation: the walk is
      // only requested once E has drained, and E waits for the sweep (deadlock).  The
      // translation is dropped and redone after the sweep (the flush redirects fetch anyway).
      if (ia_pend && (st == S_FAULT || (st == S_FW && !fw_out && !(f_req && f_acc)))) begin
        st       <= S_INIT;
        init_cnt <= '0;
        ia_pend  <= inv_all;
      end
    end
  end
endmodule

// predecode ROM (tetrium_pdec.svh) for two bytes: a dual-port block RAM ROM, registered
module tetrium_pdrom (
    input  logic        clk,
    input  logic [7:0]  a0, a1,
    output logic [11:0] q0, q1
);
`include "tetrium_pdec.svh"
  (* romstyle = "M10K" *) logic [PDW-1:0] rom [0:255];
  initial for (int i = 0; i < 256; i++) rom[i] = pdec(8'(i));
  always_ff @(posedge clk) begin
    q0 <= rom[a0];
    q1 <= rom[a1];
  end
endmodule

// block RAM of two 20-bit words per address, each written alone (10-bit byte lanes)
module tetrium_bram_t2 #(
    parameter int AW = 5
) (
    input  logic          clk,
    input  logic [AW-1:0] raddr,
    output logic [39:0]   rdata,
    input  logic [1:0]    we,
    input  logic [AW-1:0] waddr,
    input  logic [39:0]   wdata
);
`ifdef ALTERA
  (* ramstyle = "M10K, no_rw_check" *) logic [3:0][9:0] mem [0:(1<<AW)-1];
  always_ff @(posedge clk) begin
    if (we[0]) mem[waddr][0] <= wdata[9:0];
    if (we[0]) mem[waddr][1] <= wdata[19:10];
    if (we[1]) mem[waddr][2] <= wdata[29:20];
    if (we[1]) mem[waddr][3] <= wdata[39:30];
    rdata <= mem[raddr];
  end
`else
  (* ram_style = "block" *) logic [39:0] mem [0:(1<<AW)-1];
  initial for (int i = 0; i < (1 << AW); i++) mem[i] = '0;
  always_ff @(posedge clk) begin
    if (we[0]) mem[waddr][19:0]  <= wdata[19:0];
    if (we[1]) mem[waddr][39:20] <= wdata[39:20];
    rdata <= mem[raddr];
  end
`endif
endmodule
