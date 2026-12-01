//============================================================================
//  taitosj_board - Taito SJ system (all sets of the taitosj driver): CPU board, game board sound, 68705 security MCU
//  interface, video. One board; nomcu / mcu / kikstart are runtime configurations (game_flags2).
//  Copyright (C) 2026 Rodimus
//  Based on MAME taitosj.cpp (Nicola Salmoria, BSD-3-Clause)
//
//  Clocks from the 48 MHz core clock: main Z80 4 MHz (8 MHz XTAL / 2), sound Z80 3 MHz (12 MHz / 4), AY 1.5 MHz
//  (12 MHz / 8), pixel 6 MHz (12 MHz / 2), 68705 3 MHz XTAL, sound IRQ 12 MHz / 327680.
//  Pools: z80pa_0 main Z80, z80pa_1 sound Z80, mc68705p3_0, ay_0 IC53, ay_1 IC51, ay_2 IC49, ay_3 IC50.
//  RAM pool: 0 work RAM (B: hiscore), 1 character + tilemap RAM (A: CPU / hiscore, B: video), 2 column scroll,
//  3 sprite RAM, 4 palette RAM, 5 Kick Start line scroll (B: video), 6 sound RAM, 7 / 8 sprite line buffers (video).
//============================================================================

module taitosj_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    output logic        ce_pix,

    input  logic  [7:0] core_byte,
    input  logic  [7:0] game_flags2,
    input  logic [127:0] game_cfg,

    input  logic [63:0] in_ports,
    input  logic  [5:0] gear_btn,

    output chip_pool_pkg::z80pa_i_t     z80pa_0_i,
    input  chip_pool_pkg::z80pa_o_t     z80pa_0_o,
    output chip_pool_pkg::z80pa_i_t     z80pa_1_i,
    input  chip_pool_pkg::z80pa_o_t     z80pa_1_o,
    output chip_pool_pkg::mc68705p3_i_t mc68705p3_0_i,
    input  chip_pool_pkg::mc68705p3_o_t mc68705p3_0_o,
    output chip_pool_pkg::ay8910_i_t    ay_0_i,
    input  chip_pool_pkg::ay8910_o_t    ay_0_o,
    output chip_pool_pkg::ay8910_i_t    ay_1_i,
    input  chip_pool_pkg::ay8910_o_t    ay_1_o,
    output chip_pool_pkg::ay8910_i_t    ay_2_i,
    input  chip_pool_pkg::ay8910_o_t    ay_2_o,
    output chip_pool_pkg::ay8910_i_t    ay_3_i,
    input  chip_pool_pkg::ay8910_o_t    ay_3_o,

    output logic [16:0] rom0_a,
    input  logic  [7:0] rom0_d,
    output logic [16:0] rom1_a,
    input  logic  [7:0] rom1_d,
    output logic  [7:0] rom2_a,
    input  logic  [7:0] rom2_d,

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
    output logic        coin_lock,

    input  logic [15:0] hs_address,
    input  logic  [7:0] hs_data_in,
    output logic  [7:0] hs_data_out,
    input  logic        hs_write,

    output ram_pool_pkg::pram_i_t [8:0] pr_i,
    input  ram_pool_pkg::pram_o_t [8:0] pr_o
);

/////////////////////////////  Clock enables, reset  /////////////////////////////

logic [3:0]  c12, c16;
logic        c32;
logic [7:0]  c256;
logic [20:0] sirq_cnt;
logic [1:0]  pz;
logic [3:0]  wd_hold;
logic        wd_fire;
logic [16:0] vhold;

wire run  = ~(pause | pz[0] | pz[1]);
wire brst = reset | (wd_hold != 4'd0);

always_ff @(posedge clk) begin
    pz <= {pz[0], pause};
    if (reset) begin
        c12      <= 4'd0;
        c16      <= 4'd0;
        c32      <= 1'b0;
        c256     <= 8'd0;
        sirq_cnt <= 21'd0;
        wd_hold  <= 4'd0;
        vhold    <= 17'd73727;
    end else begin
        if (vhold != 17'd0) vhold <= vhold - 17'd1;
        c12  <= (c12 == 4'd11) ? 4'd0 : c12 + 4'd1;
        c16  <= c16 + 4'd1;
        if (c16 == 4'd15) c32 <= ~c32;
        c256 <= c256 + 8'd1;
        if (run) sirq_cnt <= (sirq_cnt == 21'd1310719) ? 21'd0 : sirq_cnt + 21'd1;
        if (wd_fire) wd_hold <= 4'd15;
        else if (wd_hold != 4'd0) wd_hold <= wd_hold - 4'd1;
    end
end

wire main_p  = run && c12 == 4'd0;
wire main_n  = run && c12 == 4'd6;
wire snd_p   = run && c16 == 4'd0;
wire snd_n   = run && c16 == 4'd8;
wire mcu_ce  = run && c16 == 4'd4;
wire ay_ce   = run && c16 == 4'd12 && c32;
wire sirq_tk = run && sirq_cnt == 21'd1310719;

/////////////////////////////  Main board  /////////////////////////////

logic [13:0]      m_ram_a;
logic  [7:0]      m_ram_wd;
logic  [5:0]      m_ram_we;
logic [5:0][7:0]  m_ram_q;
logic             vbl_start, coll_clr;
logic [3:0][7:0]  coll;
logic  [7:0]      video_mode;
logic  [4:0]      video_pri;
logic [5:0][7:0]  scroll;
logic [1:0][7:0]  colorbank;
logic             snd_latch_wr, snd_sem_wr, snd_on;
logic  [7:0]      snd_wd;
logic  [3:0]      in4_hi;
logic             ay0_bdir, ay0_bc1;
logic  [7:0]      ay0_din;

taitosj_main main
(
    .clk(clk), .rst(brst), .por(reset), .cen_p(main_p), .cen_n(main_n), .mcu_ce(mcu_ce), .frz(~run),
    .core_byte(core_byte), .game_flags2(game_flags2), .game_cfg(game_cfg), .in_ports(in_ports), .gear_btn(gear_btn),
    .z_i(z80pa_0_i), .z_o(z80pa_0_o), .m_i(mc68705p3_0_i), .m_o(mc68705p3_0_o),
    .ay_bdir(ay0_bdir), .ay_bc1(ay0_bc1), .ay_din(ay0_din), .ay_dout(ay_0_o.dout),
    .rom_a(rom0_a), .rom_d(rom0_d),
    .ram_a(m_ram_a), .ram_wd(m_ram_wd), .ram_we(m_ram_we), .ram_q(m_ram_q),
    .vbl_start(vbl_start), .coll(coll), .coll_clr(coll_clr), .video_mode(video_mode), .video_pri(video_pri),
    .scroll(scroll), .colorbank(colorbank),
    .snd_latch_wr(snd_latch_wr), .snd_sem_wr(snd_sem_wr), .snd_wd(snd_wd), .in4_hi(in4_hi), .snd_on(snd_on), .coin_lock(coin_lock),
    .wd_fire(wd_fire)
);

always_comb begin
    ay_0_i        = '0;
    ay_0_i.rst    = brst;
    ay_0_i.ce     = ay_ce;
    ay_0_i.sel    = 1'b1;
    ay_0_i.bdir   = ay0_bdir;
    ay_0_i.bc2    = 1'b1;
    ay_0_i.bc1    = ay0_bc1;
    ay_0_i.din    = ay0_din;
    ay_0_i.ioa_in = in_ports[55:48];
    ay_0_i.iob_in = in_ports[63:56];
end

/////////////////////////////  Sound board  /////////////////////////////

logic  [9:0]      s_ram_a;
logic  [7:0]      s_ram_wd;
logic             s_ram_we;
logic  [2:0]      s_bdir, s_bc1;
logic  [7:0]      s_din;

taitosj_sound sound
(
    .clk(clk), .rst(brst), .cen_p(snd_p), .cen_n(snd_n), .irq_tick(sirq_tk),
    .z_i(z80pa_1_i), .z_o(z80pa_1_o),
    .win_base(game_cfg[6*8 +: 8]), .win_size(game_cfg[7*8 +: 8]), .rom_a(rom1_a), .rom_d(rom1_d),
    .ram_a(s_ram_a), .ram_wd(s_ram_wd), .ram_we(s_ram_we), .ram_q(pr_o[6].a_q),
    .ay_bdir(s_bdir), .ay_bc1(s_bc1), .ay_din(s_din), .ay_dout({ay_3_o.dout, ay_2_o.dout, ay_1_o.dout}),
    .latch_wr(snd_latch_wr), .sem_wr(snd_sem_wr), .main_wd(snd_wd),
    .in4_wr(ay_2_o.ioa_wr), .in4_v(ay_2_o.ioa_out[7:4]), .nmi_mask(ay_3_o.iob_out[0]), .in4_hi(in4_hi)
);

always_comb begin
    ay_1_i      = '0;
    ay_1_i.rst  = brst;
    ay_1_i.ce   = ay_ce;
    ay_1_i.sel  = 1'b1;
    ay_1_i.bdir = s_bdir[0];
    ay_1_i.bc2  = 1'b1;
    ay_1_i.bc1  = s_bc1[0];
    ay_1_i.din  = s_din;
    ay_2_i      = ay_1_i;
    ay_2_i.bdir = s_bdir[1];
    ay_2_i.bc1  = s_bc1[1];
    ay_3_i      = ay_1_i;
    ay_3_i.bdir = s_bdir[2];
    ay_3_i.bc1  = s_bc1[2];
end

// AY output values (1.0 = 32768): IC53 per channel, IC51 / IC49 / IC50 tied; DAC = IC51 port A, volume = port B
taitosj_mix mix
(
    .clk(clk), .rst(brst), .snd_on(snd_on),
    .ch53(ay_0_o.ch_val), .mix51(ay_1_o.mix), .mix49(ay_2_o.mix), .mix50(ay_3_o.mix),
    .dac_data(ay_1_o.ioa_out), .dac_vol(ay_1_o.iob_out), .audio(audio)
);

/////////////////////////////  Video  /////////////////////////////

// The raster starts 24 lines after the core reset (at line 240 of a frame that began then) and runs through the
// watchdog reset: the first vblank interrupt comes one frame after the reset.
ram_pool_pkg::pram_i_t chr_i, csc_i, spr_i, pal_i, lsc_i, lb0_i, lb1_i;

taitosj_video video
(
    .clk(clk), .reset(reset || vhold != 17'd0), .ce_pix(ce_pix),
    .scroll(scroll), .colorbank(colorbank), .video_mode(video_mode), .video_pri(video_pri), .kikstart(game_flags2[1]),
    .coll(coll), .coll_clr(coll_clr), .vblank_irq(vbl_start),
    .out_flip(game_flags2[2] ^ crt_flip), .h_adj(h_adj), .v_adj(v_adj),
    .video_r(video_r), .video_g(video_g), .video_b(video_b), .video_hs(video_hs), .video_vs(video_vs),
    .video_hblank(video_hblank), .video_vblank(video_vblank),
    .chr_i(chr_i), .chr_o(pr_o[1]), .csc_i(csc_i), .csc_o(pr_o[2]), .spr_i(spr_i), .spr_o(pr_o[3]),
    .pal_i(pal_i), .pal_o(pr_o[4]), .lsc_i(lsc_i), .lsc_o(pr_o[5]), .lb0_i(lb0_i), .lb0_o(pr_o[7]),
    .lb1_i(lb1_i), .lb1_o(pr_o[8]),
    .prom_a(rom2_a), .prom_d(rom2_d)
);

/////////////////////////////  RAM pool, hiscore  /////////////////////////////

wire        hs_wram = hs_address[15:11] == 5'b10000;
wire        hs_tile = hs_address[15:12] == 4'hC;
wire [15:0] hs_toff = hs_address - 16'h9000;
logic       hs_sel_tile;

always_comb begin
    pr_i = '0;
    for (int n = 0; n < 6; n++) begin
        pr_i[n].a_addr = {2'd0, m_ram_a};
        pr_i[n].a_d    = m_ram_wd;
        pr_i[n].a_we   = m_ram_we[n];
    end
    pr_i[0].b_addr = {5'd0, hs_address[10:0]};
    pr_i[0].b_d    = hs_data_in;
    pr_i[0].b_we   = hs_write && hs_wram;
    if (pause) begin
        pr_i[1].a_addr = {2'd0, hs_toff[13:0]};
        pr_i[1].a_d    = hs_data_in;
        pr_i[1].a_we   = hs_write && hs_tile;
    end
    pr_i[6].a_addr = {6'd0, s_ram_a};
    pr_i[6].a_d    = s_ram_wd;
    pr_i[6].a_we   = s_ram_we;
    pr_i[1].b_addr = chr_i.b_addr;
    pr_i[2].b_addr = csc_i.b_addr;
    pr_i[3].b_addr = spr_i.b_addr;
    pr_i[4].b_addr = pal_i.b_addr;
    pr_i[5].b_addr = lsc_i.b_addr;
    pr_i[7]        = lb0_i;
    pr_i[8]        = lb1_i;
end

always_comb for (int n = 0; n < 6; n++) m_ram_q[n] = pr_o[n].a_q;

always_ff @(posedge clk) hs_sel_tile <= hs_tile;
assign hs_data_out = hs_sel_tile ? pr_o[1].a_q : pr_o[0].b_q;

wire unused_board = &{1'b0, pr_o[6].b_q, ay_0_o.ioa_out, ay_0_o.iob_out, ay_0_o.ioa_wr, ay_0_o.iob_wr, ay_0_o.ioa_oe,
                      ay_0_o.iob_oe, ay_0_o.ch_idx, ay_0_o.ch_env, ay_0_o.mix, ay_0_o.sample, ay_1_o.ioa_wr, ay_1_o.iob_wr,
                      ay_1_o.ioa_oe, ay_1_o.iob_oe, ay_1_o.ch_idx, ay_1_o.ch_env, ay_1_o.ch_val, ay_1_o.sample,
                      ay_2_o.ioa_out[3:0], ay_2_o.iob_out, ay_2_o.iob_wr, ay_2_o.ioa_oe, ay_2_o.iob_oe, ay_2_o.ch_idx,
                      ay_2_o.ch_env, ay_2_o.ch_val, ay_2_o.sample, ay_3_o.ioa_out, ay_3_o.iob_out[7:1], ay_3_o.ioa_wr,
                      ay_3_o.iob_wr, ay_3_o.ioa_oe, ay_3_o.iob_oe, ay_3_o.ch_idx, ay_3_o.ch_env, ay_3_o.ch_val,
                      ay_3_o.sample, c256, hs_toff[15:14], chr_i.a_addr, chr_i.a_d, chr_i.a_we, chr_i.b_d, chr_i.b_we,
                      csc_i.a_addr, csc_i.a_d, csc_i.a_we, csc_i.b_d, csc_i.b_we, spr_i.a_addr, spr_i.a_d, spr_i.a_we,
                      spr_i.b_d, spr_i.b_we, pal_i.a_addr, pal_i.a_d, pal_i.a_we, pal_i.b_d, pal_i.b_we, lsc_i.a_addr,
                      lsc_i.a_d, lsc_i.a_we, lsc_i.b_d, lsc_i.b_we};

endmodule
