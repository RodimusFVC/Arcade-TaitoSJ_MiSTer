//============================================================================
//  roundup_board - Round-Up / The Pit board family (every set and machine config of roundup.cpp): Round-Up /
//  Fitter, The Pit, Dock Man / Port Man / The Porter, Super Mouse / Funny Mouse / Macho Mouse, Desert Dan, Intrepid,
//  Zarya Vostoka, Romar Triv. Machine config = game_flags2 [2:0].
//  Copyright (C) 2026 Rodimus
//  Based on MAME roundup.cpp (Zsolt Vasvari, BSD-3-Clause)
//
//  Clocks from the 48 MHz core clock (exact average rates, fractional enables): pixel 6.144 MHz (18.432 MHz / 3),
//  main Z80 3.072 MHz (every second pixel enable, p / n phases), AY 1.536 MHz (every fourth), sound Z80 2.5 MHz
//  (10 MHz / 4).
//  Pools: z80pa_0 main Z80, z80pa_1 sound Z80, ay_0 AY #1 (port A = sound command), ay_1 AY #2. RAM pool: 0 work RAM
//  (B: hiscore), 1 video RAM 000-3FF + colour RAM 400-7FF (A: CPU / hiscore while paused, B: video), 2 9800-98FF
//  (column scroll, sprites; B: video), 6 sound RAM, 7 pixel line buffer, 8 sprite line buffer. ROM: rom0 / rom1
//  packed store (main / sound program windows 0 / 1), rom2 colour PROM, rom3 graphics ROM, DDR3 byte port = Romar
//  Triv question ROMs.
//============================================================================

module roundup_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    output logic        ce_pix,

    input  logic  [7:0] core_byte,
    input  logic  [7:0] game_flags2,
    input  logic [127:0] game_cfg,

    input  logic [63:0] in_ports,

    output chip_pool_pkg::z80pa_i_t     z80pa_0_i,
    input  chip_pool_pkg::z80pa_o_t     z80pa_0_o,
    output chip_pool_pkg::z80pa_i_t     z80pa_1_i,
    input  chip_pool_pkg::z80pa_o_t     z80pa_1_o,
    output chip_pool_pkg::ay8910_i_t    ay_0_i,
    input  chip_pool_pkg::ay8910_o_t    ay_0_o,
    output chip_pool_pkg::ay8910_i_t    ay_1_i,
    input  chip_pool_pkg::ay8910_o_t    ay_1_o,

    output logic [16:0] rom0_a,
    input  logic  [7:0] rom0_d,
    output logic [16:0] rom1_a,
    input  logic  [7:0] rom1_d,
    output logic  [7:0] rom2_a,
    input  logic  [7:0] rom2_d,
    output logic [13:0] rom3_a,
    input  logic  [7:0] rom3_d,

    output logic        ddr_byte_en,
    output logic [24:0] ddr_byte_addr,
    input  logic  [7:0] ddr_byte_q,
    input  logic        ddr_byte_rdy,

    input  logic        crt_flip,
    input  logic  [3:0] h_adj,
    input  logic  [3:0] v_adj,

    output logic  [7:0] video_r,
    output logic  [7:0] video_g,
    output logic  [7:0] video_b,
    output logic        video_hs,
    output logic        video_vs,
    output logic        video_hblank,
    output logic        video_vblank,

    output logic signed [15:0] audio,

    input  logic [15:0] hs_address,
    input  logic  [7:0] hs_data_in,
    output logic  [7:0] hs_data_out,
    input  logic        hs_write,

    output ram_pool_pkg::pram_i_t [8:0] pr_i,
    input  ram_pool_pkg::pram_o_t [8:0] pr_o
);

wire [2:0] cfg = game_flags2[2:0];

/////////////////////////////  Clock enables, reset  /////////////////////////////

logic [6:0]  pacc;                  // pixel: +16 / 125 of 48 MHz
logic [5:0]  sacc;                  // sound Z80 phases: +5 / 48 of 48 MHz
logic [1:0]  pdiv;
logic        sph;
logic [1:0]  pz;
logic [3:0]  wd_hold;
logic        wd_fire;
logic [13:0] vhold;                 // video start: 24 lines (9216 pixels) after the core reset, less 3 (below)
logic        pix_ce, snd_ce;

wire run  = ~(pause | pz[0] | pz[1]);
wire brst = reset | (wd_hold != 4'd0);

always_ff @(posedge clk) begin
    pz <= {pz[0], pause};
    if (reset) begin
        pacc    <= 7'd0;
        sacc    <= 6'd0;
        pdiv    <= 2'd0;
        sph     <= 1'b0;
        pix_ce  <= 1'b0;
        snd_ce  <= 1'b0;
        wd_hold <= 4'd0;
        vhold   <= 14'd9213;    // 24 lines less 3 pixels: the T80's first fetch comes ~0.5 us after its reset
    end else begin
        pix_ce <= pacc >= 7'd109;
        pacc   <= (pacc >= 7'd109) ? pacc - 7'd109 : pacc + 7'd16;
        snd_ce <= sacc >= 6'd43;
        sacc   <= (sacc >= 6'd43) ? sacc - 6'd43 : sacc + 6'd5;
        if (pix_ce) begin
            pdiv <= pdiv + 2'd1;
            if (vhold != 14'd0) vhold <= vhold - 14'd1;
        end
        if (snd_ce) sph <= ~sph;
        if (wd_fire) wd_hold <= 4'd15;
        else if (wd_hold != 4'd0) wd_hold <= wd_hold - 4'd1;
    end
end

wire main_p = run && pix_ce && !pdiv[0];
wire main_n = run && pix_ce &&  pdiv[0];
wire ay_ce  = run && pix_ce && pdiv == 2'd3;
wire snd_p  = run && snd_ce && !sph;
wire snd_n  = run && snd_ce &&  sph;

assign ce_pix = pix_ce;

/////////////////////////////  Main board  /////////////////////////////

logic [10:0]     m_ram_a;
logic  [7:0]     m_ram_wd;
logic  [2:0]     m_ram_we;
logic [2:0][7:0] m_ram_q;
logic            vbl_start, snd_irq;
logic  [7:0]     latch;
logic            snd_wr;
logic  [7:0]     snd_wd;

roundup_main main
(
    .clk(clk), .rst(brst), .cen_p(main_p), .cen_n(main_n), .frz(~run),
    .cfg(cfg), .game_cfg(game_cfg), .in_ports(in_ports),
    .z_i(z80pa_0_i), .z_o(z80pa_0_o),
    .rom_a(rom0_a), .rom_d(rom0_d),
    .ram_a(m_ram_a), .ram_wd(m_ram_wd), .ram_we(m_ram_we), .ram_q(m_ram_q),
    .q_addr(ddr_byte_addr), .q_en(ddr_byte_en), .q_d(ddr_byte_q), .q_rdy(ddr_byte_rdy),
    .vbl_start(vbl_start), .latch(latch), .snd_wr(snd_wr), .snd_wd(snd_wd), .wd_fire(wd_fire)
);

/////////////////////////////  Sound board  /////////////////////////////

logic  [9:0] s_ram_a;
logic  [7:0] s_ram_wd;
logic        s_ram_we;
logic  [1:0] s_bdir, s_bc1;
logic  [7:0] s_din;
logic  [7:0] snd_latch;

roundup_sound sound
(
    .clk(clk), .rst(brst), .cen_p(snd_p), .cen_n(snd_n), .irq_set(snd_irq),
    .z_i(z80pa_1_i), .z_o(z80pa_1_o),
    .win_base(game_cfg[2*8 +: 8]), .win_size(game_cfg[3*8 +: 8]), .rom_a(rom1_a), .rom_d(rom1_d),
    .ram_a(s_ram_a), .ram_wd(s_ram_wd), .ram_we(s_ram_we), .ram_q(pr_o[6].a_q),
    .ay_bdir(s_bdir), .ay_bc1(s_bc1), .ay_din(s_din), .ay_dout({ay_1_o.dout, ay_0_o.dout}),
    .latch_wr(snd_wr), .main_wd(snd_wd), .latch_q(snd_latch)
);

logic [7:0] ay0_iob_q;
always_ff @(posedge clk) ay0_iob_q <= ay_0_o.iob_out;

// AY #1: port A = sound command (read callback), port B has none (register read-back is approximated by the last
// value sent); AY #2: register read-back (slot without pin read-back)
always_comb begin
    ay_0_i        = '0;
    ay_0_i.rst    = brst;
    ay_0_i.ce     = ay_ce;
    ay_0_i.sel    = 1'b1;
    ay_0_i.bdir   = s_bdir[0];
    ay_0_i.bc2    = 1'b1;
    ay_0_i.bc1    = s_bc1[0];
    ay_0_i.din    = s_din;
    ay_0_i.ioa_in = snd_latch;
    ay_0_i.iob_in = ay0_iob_q;
    ay_1_i        = ay_0_i;
    ay_1_i.bdir   = s_bdir[1];
    ay_1_i.bc1    = s_bc1[1];
    ay_1_i.ioa_in = 8'hFF;
    ay_1_i.iob_in = 8'hFF;
end

// both AYs: default flags (legacy output, 1K), every channel x 0.25; LS259 Q3 = sound enable (whole output muted)
wire signed [15:0] a0c0 = ay_0_o.ch_val[15:0],  a0c1 = ay_0_o.ch_val[31:16], a0c2 = ay_0_o.ch_val[47:32];
wire signed [15:0] a1c0 = ay_1_o.ch_val[15:0],  a1c1 = ay_1_o.ch_val[31:16], a1c2 = ay_1_o.ch_val[47:32];
wire signed [18:0] mix6 = 19'(a0c0) + 19'(a0c1) + 19'(a0c2) + 19'(a1c0) + 19'(a1c1) + 19'(a1c2);

always_ff @(posedge clk) audio <= latch[3] ? mix6[17:2] : 16'sd0;

/////////////////////////////  Video  /////////////////////////////

logic [10:0] vr_a;
logic  [7:0] at_a, sb_wa, sb_wd, sb_ra;
logic        sb_we, lb_we;
logic  [8:0] lb_wa, lb_ra;
logic  [7:0] lb_wd;

roundup_video video
(
    .clk(clk), .reset(reset || vhold != 14'd0), .pix_ce(pix_ce),
    .cfg(cfg), .gbank(latch[5]), .flip_x(latch[6]), .flip_y(latch[7]), .out_flip(crt_flip),
    .h_adj(h_adj), .v_adj(v_adj),
    .vbl_start(vbl_start), .snd_irq(snd_irq),
    .video_r(video_r), .video_g(video_g), .video_b(video_b), .video_hs(video_hs), .video_vs(video_vs),
    .video_hblank(video_hblank), .video_vblank(video_vblank),
    .vr_a(vr_a), .vr_q(pr_o[1].b_q), .at_a(at_a), .at_q(pr_o[2].b_q),
    .sb_wa(sb_wa), .sb_wd(sb_wd), .sb_we(sb_we), .sb_ra(sb_ra), .sb_q(pr_o[8].b_q),
    .lb_wa(lb_wa), .lb_wd(lb_wd), .lb_we(lb_we), .lb_ra(lb_ra), .lb_q(pr_o[7].b_q),
    .gfx_a(rom3_a), .gfx_d(rom3_d), .prom_a(rom2_a), .prom_d(rom2_d)
);

/////////////////////////////  RAM pool, hiscore  /////////////////////////////

// hiscore.dat addresses: work RAM (8000-87FF; theportr 4000-47FF) and video RAM 9000-93FF (thepit map: also the
// 9400-97FF mirror; intrepid map: 9400-97FF colour RAM)
wire       m_thepit = cfg <= 3'd2;
wire       m_dmb    = cfg == 3'd4 || cfg == 3'd5;
wire       hs_wram  = (cfg == 3'd5) ? hs_address[15:11] == 5'b01000 : hs_address[15:11] == 5'b10000;
wire       hs_vid   = hs_address[15:11] == 5'b10010 && (m_thepit || !hs_address[10] || !m_dmb);
wire       hs_col   = !m_thepit && hs_address[10];
logic      hs_sel_v;

always_comb begin
    pr_i = '0;
    for (int n = 0; n < 3; n++) begin
        pr_i[n].a_addr = {5'd0, m_ram_a};
        pr_i[n].a_d    = m_ram_wd;
        pr_i[n].a_we   = m_ram_we[n];
    end
    pr_i[0].b_addr = {5'd0, hs_address[10:0]};
    pr_i[0].b_d    = hs_data_in;
    pr_i[0].b_we   = hs_write && hs_wram;
    if (pause) begin
        pr_i[1].a_addr = {5'd0, hs_col, hs_address[9:0]};
        pr_i[1].a_d    = hs_data_in;
        pr_i[1].a_we   = hs_write && hs_vid;
    end
    pr_i[1].b_addr = {5'd0, vr_a};
    pr_i[2].b_addr = {8'd0, at_a};
    pr_i[6].a_addr = {6'd0, s_ram_a};
    pr_i[6].a_d    = s_ram_wd;
    pr_i[6].a_we   = s_ram_we;
    pr_i[7].a_addr = {7'd0, lb_wa};
    pr_i[7].a_d    = lb_wd;
    pr_i[7].a_we   = lb_we;
    pr_i[7].b_addr = {7'd0, lb_ra};
    pr_i[8].a_addr = {8'd0, sb_wa};
    pr_i[8].a_d    = sb_wd;
    pr_i[8].a_we   = sb_we;
    pr_i[8].b_addr = {8'd0, sb_ra};
end

always_comb for (int n = 0; n < 3; n++) m_ram_q[n] = pr_o[n].a_q;

always_ff @(posedge clk) hs_sel_v <= hs_vid;
assign hs_data_out = hs_sel_v ? pr_o[1].a_q : pr_o[0].b_q;

wire unused_board = &{1'b0, core_byte, game_flags2[7:3], game_cfg[127:32], pr_o[0].a_q & 8'd0, pr_o[2].a_q & 8'd0,
                      pr_o[3], pr_o[4], pr_o[5], pr_o[6].b_q, pr_o[7].a_q, pr_o[8].a_q, pr_o[1].b_q & 8'd0,
                      ay_0_o.ioa_out, ay_0_o.ioa_wr, ay_0_o.iob_wr, ay_0_o.ioa_oe, ay_0_o.iob_oe, ay_0_o.ch_idx,
                      ay_0_o.ch_env, ay_0_o.mix, ay_0_o.sample, ay_1_o.ioa_out, ay_1_o.iob_out, ay_1_o.ioa_wr,
                      ay_1_o.iob_wr, ay_1_o.ioa_oe, ay_1_o.iob_oe, ay_1_o.ch_idx, ay_1_o.ch_env, ay_1_o.mix,
                      ay_1_o.sample, mix6[18], mix6[1:0], latch[4], latch[2:0]};

endmodule
