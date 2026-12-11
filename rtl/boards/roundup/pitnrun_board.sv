//============================================================================
//  pitnrun_board - Pit & Run / Jump Kun board (pitnrun.cpp, every set): the Round-Up board's CPUs, clocks, raster and
//  sound section (roundup_sound) with its own map, a 68705P5 with access to the main Z80's memory (mcu sets), the
//  pitnrun_video layers. Machine config = game_flags2 [0]: 68705 fitted.
//  Copyright (C) 2026 Rodimus
//  Based on MAME pitnrun.cpp (Tomasz Slanina, Pierpaolo Prazzoli, BSD-3-Clause)
//
//  Clocks from the 48 MHz core clock (fractional enables): pixel 6.144 MHz (18.432 MHz / 3), main Z80 3.072 MHz (every
//  second pixel enable), 68705 3.072 MHz, AY 1.536 MHz (every fourth), sound Z80 2.5 MHz (5 MHz / 2).
//  Main map: 0000-7FFF ROM, 8000-87FF RAM, 8800-8FFF text tiles, 9000-9FFF background tiles, A000-A0FF sprites, A800 read
//  SYSTEM / write A800-A807 analog sound latch (not modelled: silent), B000 read DSW / write B000-B007 LS259 (Q0 NMI
//  enable, Q1 colour select, Q5 character bank, Q6 flip x + input select, Q7 flip y), B800 read inputs (P1 / P2 by Q6,
//  inverted; nomcu: watchdog) / write sound command, C800-C801 scroll x, C802 scroll y, C805 / C806 / C807 spotlight
//  h / v position and control; mcu sets: C804 MCU write, D000 MCU read, D800 MCU status, F000 read watchdog.
//  NMI at line 240 while Q0 is set (held until Q0 clears). Watchdog: 16 vblanks; tilt: reset of every device.
//  68705: port A data, port B strobes (bit 1 latch read, 2 latch write, 3 main Z80 BUSRQ, 4 / 5 write / read main memory
//  at the address latch, 6 / 7 load address low / high), port C = {Z80 has read, Z80 has written}.
//  Pools: z80pa_0 main, z80pa_1 sound, mc68705p3_0, ay_0 AY 1 (port A / B read = sound command), ay_1 AY 2. RAM pool: 0
//  work RAM (B: hiscore), 1 background tiles, 2 sprites, 3 sprite line buffer, 5 text tiles (A: CPU / hiscore while
//  paused), 6 sound RAM, 7 pixel line buffer, 8 background row buffer. ROM: rom0 / rom1 packed store windows 0 / 1, rom2
//  palette PROMs, video ROM store ports 0 / 1. in_ports slots: SYSTEM, INPUTS, COCKTAIL, DSW, TILT.
//============================================================================

module pitnrun_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    output logic        ce_pix,

    input  logic  [7:0] game_flags2,
    input  logic [127:0] game_cfg,
    input  logic [63:0] in_ports,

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

    output logic [16:0] rom0_a,
    input  logic  [7:0] rom0_d,
    output logic [16:0] rom1_a,
    input  logic  [7:0] rom1_d,
    output logic  [6:0] rom2_a,
    input  logic  [7:0] rom2_d,
    output logic [16:0] vs0_a,
    input  logic  [7:0] vs0_d,
    output logic [16:0] vs1_a,
    input  logic  [7:0] vs1_d,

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

wire has_mcu = game_flags2[0];

/////////////////////////////  Clock enables, reset  /////////////////////////////

logic [6:0]  pacc;                  // pixel: +16 / 125 of 48 MHz
logic [5:0]  sacc;                  // sound Z80 phases: +5 / 48 of 48 MHz
logic [1:0]  pdiv;
logic        sph;
logic [1:0]  pz;
logic [3:0]  rst_hold;
logic        wd_fire, tilt_rst;
logic [13:0] vhold;                 // video start: 24 lines after the core reset, less 3 (the Round-Up board's phase)
logic        pix_ce, snd_ce;

wire run  = ~(pause | pz[0] | pz[1]);
wire brst = reset | (rst_hold != 4'd0);

always_ff @(posedge clk) begin
    pz <= {pz[0], pause};
    if (reset) begin
        pacc     <= 7'd0;
        sacc     <= 6'd0;
        pdiv     <= 2'd0;
        sph      <= 1'b0;
        pix_ce   <= 1'b0;
        snd_ce   <= 1'b0;
        rst_hold <= 4'd0;
        vhold    <= 14'd9213;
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
        if (wd_fire || tilt_rst) rst_hold <= 4'd15;
        else if (rst_hold != 4'd0) rst_hold <= rst_hold - 4'd1;
    end
end

wire main_p = run && pix_ce && !pdiv[0];
wire main_n = run && pix_ce &&  pdiv[0];
wire ay_ce  = run && pix_ce && pdiv == 2'd3;
wire snd_p  = run && snd_ce && !sph;
wire snd_n  = run && snd_ce &&  sph;
assign ce_pix = pix_ce;

/////////////////////////////  Raster  /////////////////////////////

wire        vrst = reset || vhold != 14'd0;
logic [8:0] hcnt, vcnt;
logic       sol;

always_ff @(posedge clk) begin
    sol <= 1'b0;
    if (vrst) begin
        hcnt <= 9'd0;
        vcnt <= 9'd0;
    end else if (pix_ce) begin
        if (hcnt == 9'd383) begin
            hcnt <= 9'd0;
            vcnt <= (vcnt == 9'd263) ? 9'd0 : vcnt + 9'd1;
            sol  <= 1'b1;
        end else begin
            hcnt <= hcnt + 9'd1;
        end
    end
end

wire vbl_start = sol && vcnt == 9'd240;

/////////////////////////////  Main Z80  /////////////////////////////

chip_pool_pkg::z80pa_o_t z_o;
assign z_o = z80pa_0_o;

wire        z_busak = ~z_o.busak_n;
wire        z_mem   = ~z_o.mreq_n & z_o.busak_n;
wire        z_rdc   = z_mem & ~z_o.rd_n;
wire        z_wrc   = z_mem & ~z_o.wr_n;
wire        z_ior   = z_o.m1_n & ~z_o.iorq_n & ~z_o.rd_n;
logic       nmi, z_wrc_q, z_rdc_q;
wire        z_wstb  = z_wrc && !z_wrc_q;
wire        z_rstb  = z_rdc && !z_rdc_q;
wire [15:0] a       = z_o.a;
wire  [7:0] wd      = z_o.dout;

// RAM regions (main Z80 and the 68705's bus access)
function automatic [2:0] ram_blk(input [15:0] ad);       // 1 work, 2 text, 3 background, 4 sprites, 0 none
    ram_blk = (ad[15:11] == 5'b10000) ? 3'd1 : (ad[15:11] == 5'b10001) ? 3'd2 : (ad[15:12] == 4'h9) ? 3'd3 :
              (ad[15:8] == 8'hA0) ? 3'd4 : 3'd0;
endfunction

logic [7:0] q259, snd_cmd_d;
logic [15:0] scroll;
logic [7:0] scry, h_heed, v_heed, ha;
logic       snd_wr;

// 68705 interface
logic [7:0] fromz80, toz80, porta_in;
logic       zready, zaccept, mcu_irq;
logic [15:0] m_addr;
logic       mb_pend, mb_wr, mb_own, mb_ph;
logic [15:0] mb_a;
logic [7:0]  mb_d;

wire [2:0]  zb   = ram_blk(a);
wire [15:0] ra   = mb_own ? mb_a : a;
wire [2:0]  rb   = ram_blk(ra);

assign rom0_a = {game_cfg[4:0], 12'd0} + {2'd0, a[14:0]};
wire  [7:0] inp = ~(q259[6] ? in_ports[23:16] : in_ports[15:8]);

logic [2:0] rsel;
logic [7:0] rconst, rdata_q;
logic       rrom_ok;

always_ff @(posedge clk) begin
    rsel    <= 3'd0;
    rconst  <= 8'h00;
    rrom_ok <= {5'd0, a[14:12]} < game_cfg[15:8];
    if (!a[15]) rsel <= 3'd1;
    else if (zb != 3'd0) rsel <= {1'b1, zb == 3'd1 ? 2'd0 : zb == 3'd2 ? 2'd1 : zb == 3'd3 ? 2'd2 : 2'd3};
    else if (a == 16'hA800) rconst <= in_ports[7:0];
    else if (a == 16'hB000) rconst <= in_ports[31:24];
    else if (a == 16'hB800) rconst <= inp;
    else if (a == 16'hD000 && has_mcu) rconst <= toz80;
    else if (a == 16'hD800 && has_mcu) rconst <= {6'h3F, ~zready, ~zaccept};
end

always_ff @(posedge clk) begin
    case (rsel)
        3'd1:    rdata_q <= rrom_ok ? rom0_d : 8'h00;
        3'd4:    rdata_q <= pr_o[0].a_q;
        3'd5:    rdata_q <= pr_o[5].a_q;
        3'd6:    rdata_q <= pr_o[1].a_q;
        3'd7:    rdata_q <= pr_o[2].a_q;
        default: rdata_q <= rconst;
    endcase
end

// LS259, registers, sound command, NMI, watchdog (16 vblanks), tilt
logic [4:0] wd_cnt;
logic       tilt_q;
wire        wd_kick = z_rstb && (has_mcu ? a == 16'hF000 : a == 16'hB800);

always_ff @(posedge clk) begin
    wd_fire  <= 1'b0;
    tilt_rst <= 1'b0;
    tilt_q   <= in_ports[32];
    if (!reset && in_ports[32] && !tilt_q) tilt_rst <= 1'b1;
    if (brst) begin
        q259    <= 8'h00;
        scroll  <= 16'h0000;
        scry    <= 8'h00;
        h_heed  <= 8'h00;
        v_heed  <= 8'h00;
        ha      <= 8'h00;
        nmi     <= 1'b0;
        z_wrc_q <= 1'b0;
        z_rdc_q <= 1'b0;
        snd_wr  <= 1'b0;
        wd_cnt  <= 5'd16;
    end else begin
        z_wrc_q <= z_wrc;
        z_rdc_q <= z_rdc;
        snd_wr  <= 1'b0;
        if (z_wstb) begin
            if (a[15:3] == 13'h1600) q259[a[2:0]] <= wd[0];
            if (a == 16'hB800) begin
                snd_wr    <= 1'b1;
                snd_cmd_d <= wd;
            end
            if (a == 16'hC800) scroll[7:0]  <= wd;
            if (a == 16'hC801) scroll[15:8] <= wd;
            if (a == 16'hC802) scry   <= wd;
            if (a == 16'hC805) h_heed <= wd;
            if (a == 16'hC806) v_heed <= wd;
            if (a == 16'hC807) ha     <= wd;
        end
        if (vbl_start && q259[0]) nmi <= 1'b1;
        if (!q259[0]) nmi <= 1'b0;
        if (wd_kick) wd_cnt <= 5'd16;
        else if (vbl_start && run && wd_cnt != 5'd0) begin
            wd_cnt <= wd_cnt - 5'd1;
            if (wd_cnt == 5'd1) wd_fire <= 1'b1;
        end
    end
end

// 68705: port B write callback (on a change of an output bit or the DDR), undriven pins high
wire        mcu_rst = brst | ~has_mcu;
wire  [7:0] pbv     = mc68705p3_0_o.pb_out | ~mc68705p3_0_o.pb_ddr;
wire  [7:0] pao     = mc68705p3_0_o.pa_out;
logic [7:0] pbl_prev, pbd_prev;
wire        pb_ev   = !mcu_rst && (((mc68705p3_0_o.pb_out ^ pbl_prev) & mc68705p3_0_o.pb_ddr) != 8'd0 ||
                                   mc68705p3_0_o.pb_ddr != pbd_prev);
// a bus access takes the RAM port for two clocks while the main Z80 is off the bus (BUSAK) or between its memory cycles
wire        mb_go   = mb_pend && !mb_own && (z_busak || z_o.mreq_n);

always_ff @(posedge clk) begin
    pbl_prev <= mc68705p3_0_o.pb_out;
    pbd_prev <= mc68705p3_0_o.pb_ddr;
    if (mcu_rst) begin
        fromz80  <= 8'h00;
        toz80    <= 8'h00;
        porta_in <= 8'h00;
        zready   <= 1'b0;
        zaccept  <= 1'b1;
        mcu_irq  <= 1'b0;
        m_addr   <= 16'h0000;
        mb_pend  <= 1'b0;
        mb_own   <= 1'b0;
        mb_ph    <= 1'b0;
    end else begin
        if (z_wstb && a == 16'hC804) begin
            fromz80 <= wd;
            zready  <= 1'b1;
            mcu_irq <= 1'b1;
        end
        if (z_rstb && a == 16'hD000) zaccept <= 1'b1;
        if (pb_ev) begin
            if (!pbv[1]) begin
                zready   <= 1'b0;
                mcu_irq  <= 1'b0;
                porta_in <= fromz80;
            end
            if (!pbv[2]) begin
                toz80   <= pao;
                zaccept <= 1'b0;
            end
            if (!pbv[4] || !pbv[5]) begin
                mb_pend <= 1'b1;
                mb_wr   <= !pbv[4];
                mb_a    <= m_addr;
                mb_d    <= pao;
            end
            if (!pbv[6]) m_addr[7:0]  <= pao;
            if (!pbv[7]) m_addr[15:8] <= pao;
        end
        if (mb_go) begin
            mb_own <= 1'b1;
            mb_ph  <= 1'b0;
        end else if (mb_own) begin
            mb_ph <= 1'b1;
            if (mb_ph) begin
                mb_own  <= 1'b0;
                mb_pend <= 1'b0;
                if (!mb_wr) porta_in <= (rb == 3'd1) ? pr_o[0].a_q : (rb == 3'd2) ? pr_o[5].a_q :
                                        (rb == 3'd3) ? pr_o[1].a_q : (rb == 3'd4) ? pr_o[2].a_q : 8'hFF;
            end
        end
    end
end

always_comb begin
    z80pa_0_i         = '0;
    z80pa_0_i.reset_n = ~brst;
    z80pa_0_i.cen_p   = main_p;
    z80pa_0_i.cen_n   = main_n;
    z80pa_0_i.wait_n  = 1'b1;
    z80pa_0_i.int_n   = 1'b1;
    z80pa_0_i.nmi_n   = ~nmi;
    z80pa_0_i.busrq_n = !has_mcu || mcu_rst || pbv[3];
    z80pa_0_i.di      = z_ior ? 8'h00 : rdata_q;
end

always_comb begin
    mc68705p3_0_i        = '0;
    mc68705p3_0_i.reset  = mcu_rst;
    mc68705p3_0_i.ce_4m  = main_n;                     // 3.072 MHz oscillator
    mc68705p3_0_i.irq_n  = ~mcu_irq;
    mc68705p3_0_i.pa_in  = porta_in;
    mc68705p3_0_i.pb_in  = 8'hFF;
    mc68705p3_0_i.pc_in  = {2'b00, zaccept, zready};
end

/////////////////////////////  Sound board (Round-Up sound section)  /////////////////////////////

logic  [9:0] s_ram_a;
logic  [7:0] s_ram_wd;
logic        s_ram_we;
logic  [1:0] s_bdir, s_bc1;
logic  [7:0] s_din;
logic  [7:0] snd_latch;

roundup_sound sound
(
    .clk(clk), .rst(brst), .cen_p(snd_p), .cen_n(snd_n), .irq_set(vbl_start),
    .z_i(z80pa_1_i), .z_o(z80pa_1_o),
    .win_base(game_cfg[2*8 +: 8]), .win_size(game_cfg[3*8 +: 8]), .rom_a(rom1_a), .rom_d(rom1_d),
    .ram_a(s_ram_a), .ram_wd(s_ram_wd), .ram_we(s_ram_we), .ram_q(pr_o[6].a_q),
    .ay_bdir(s_bdir), .ay_bc1(s_bc1), .ay_din(s_din), .ay_dout({ay_1_o.dout, ay_0_o.dout}),
    .latch_wr(snd_wr), .main_wd(snd_cmd_d), .latch_q(snd_latch)
);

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
    ay_0_i.iob_in = snd_latch;
    ay_1_i        = ay_0_i;
    ay_1_i.bdir   = s_bdir[1];
    ay_1_i.bc1    = s_bc1[1];
    ay_1_i.ioa_in = 8'hFF;
    ay_1_i.iob_in = 8'hFF;
end

// both AYs: every channel x 0.50; the analog sound latch (A800-A807) is not modelled
wire signed [15:0] a0c0 = ay_0_o.ch_val[15:0],  a0c1 = ay_0_o.ch_val[31:16], a0c2 = ay_0_o.ch_val[47:32];
wire signed [15:0] a1c0 = ay_1_o.ch_val[15:0],  a1c1 = ay_1_o.ch_val[31:16], a1c2 = ay_1_o.ch_val[47:32];
wire signed [18:0] mix6 = 19'(a0c0) + 19'(a0c1) + 19'(a0c2) + 19'(a1c0) + 19'(a1c1) + 19'(a1c2);

always_ff @(posedge clk)
    audio <= ($signed(mix6[18:1]) > 18'sd32767) ? 16'sd32767 : ($signed(mix6[18:1]) < -18'sd32768) ? -16'sd32768 :
             mix6[16:1];

/////////////////////////////  Video  /////////////////////////////

logic  [8:0] hs_start, vs_start;
assign hs_start = 9'd296 + {{5{h_adj[3]}}, h_adj};
assign vs_start = 9'd244 + {{5{v_adj[3]}}, v_adj};

logic [11:0] pv_bgv_a;
logic  [9:0] pv_fgv_a;
logic  [7:0] pv_spr_a, pv_rb_wa, pv_rb_wd, pv_rb_ra, pv_sb_wa, pv_sb_wd, pv_sb_ra, pv_pb_wd;
logic  [8:0] pv_pb_wa, pv_pb_ra;
logic        pv_rb_we, pv_sb_we, pv_pb_we;

pitnrun_video video
(
    .clk(clk), .rst(vrst), .pix_ce(pix_ce), .sol(sol), .hcnt(hcnt), .vcnt(vcnt), .crt_flip(crt_flip),
    .hs_start(hs_start), .vs_start(vs_start),
    .scroll(scroll), .scry(scry), .h_heed(h_heed), .v_heed(v_heed), .ha(ha), .char_bank(q259[5]),
    .color_sel(q259[1]), .flip_x(q259[6]), .flip_y(q259[7]),
    .bgv_a(pv_bgv_a), .bgv_q(pr_o[1].b_q), .fgv_a(pv_fgv_a), .fgv_q(pr_o[5].b_q), .spr_a(pv_spr_a), .spr_q(pr_o[2].b_q),
    .rb_wa(pv_rb_wa), .rb_wd(pv_rb_wd), .rb_we(pv_rb_we), .rb_ra(pv_rb_ra), .rb_q(pr_o[8].b_q),
    .sb_wa(pv_sb_wa), .sb_wd(pv_sb_wd), .sb_we(pv_sb_we), .sb_ra(pv_sb_ra), .sb_q(pr_o[3].b_q),
    .pb_wa(pv_pb_wa), .pb_wd(pv_pb_wd), .pb_we(pv_pb_we), .pb_ra(pv_pb_ra), .pb_q(pr_o[7].b_q),
    .vs0_a(vs0_a), .vs0_d(vs0_d), .vs1_a(vs1_a), .vs1_d(vs1_d), .prom_a(rom2_a), .prom_d(rom2_d),
    .video_r(video_r), .video_g(video_g), .video_b(video_b), .video_hs(video_hs), .video_vs(video_vs),
    .video_hblank(video_hblank), .video_vblank(video_vblank)
);

/////////////////////////////  RAM pool, hiscore  /////////////////////////////

// hiscore.dat: work RAM 8000-87FF (block 0 port B) and text tiles 8800-8FFF (block 5 port A while paused)
wire  hs_wram = hs_address[15:11] == 5'b10000;
wire  hs_text = hs_address[15:11] == 5'b10001;
logic hs_sel_t;
wire  [7:0] rwd = mb_own ? mb_d : wd;
wire        rwe = mb_own ? (mb_wr && !mb_ph) : z_wstb;

always_comb begin
    pr_i           = '0;
    pr_i[0].a_addr = {5'd0, ra[10:0]};
    pr_i[0].a_d    = rwd;
    pr_i[0].a_we   = rwe && rb == 3'd1;
    pr_i[0].b_addr = {5'd0, hs_address[10:0]};
    pr_i[0].b_d    = hs_data_in;
    pr_i[0].b_we   = hs_write && hs_wram;
    pr_i[5].a_addr = {5'd0, ra[10:0]};
    pr_i[5].a_d    = rwd;
    pr_i[5].a_we   = rwe && rb == 3'd2;
    if (pause) begin
        pr_i[5].a_addr = {5'd0, hs_address[10:0]};
        pr_i[5].a_d    = hs_data_in;
        pr_i[5].a_we   = hs_write && hs_text;
    end
    pr_i[5].b_addr = {6'd0, pv_fgv_a};
    pr_i[1].a_addr = {4'd0, ra[11:0]};
    pr_i[1].a_d    = rwd;
    pr_i[1].a_we   = rwe && rb == 3'd3;
    pr_i[1].b_addr = {4'd0, pv_bgv_a};
    pr_i[2].a_addr = {8'd0, ra[7:0]};
    pr_i[2].a_d    = rwd;
    pr_i[2].a_we   = rwe && rb == 3'd4;
    pr_i[2].b_addr = {8'd0, pv_spr_a};
    pr_i[3].a_addr = {8'd0, pv_sb_wa};
    pr_i[3].a_d    = pv_sb_wd;
    pr_i[3].a_we   = pv_sb_we;
    pr_i[3].b_addr = {8'd0, pv_sb_ra};
    pr_i[6].a_addr = {6'd0, s_ram_a};
    pr_i[6].a_d    = s_ram_wd;
    pr_i[6].a_we   = s_ram_we;
    pr_i[7].a_addr = {7'd0, pv_pb_wa};
    pr_i[7].a_d    = pv_pb_wd;
    pr_i[7].a_we   = pv_pb_we;
    pr_i[7].b_addr = {7'd0, pv_pb_ra};
    pr_i[8].a_addr = {8'd0, pv_rb_wa};
    pr_i[8].a_d    = pv_rb_wd;
    pr_i[8].a_we   = pv_rb_we;
    pr_i[8].b_addr = {8'd0, pv_rb_ra};
end

always_ff @(posedge clk) hs_sel_t <= hs_text;
assign hs_data_out = hs_sel_t ? pr_o[5].a_q : pr_o[0].b_q;

wire unused_board = &{1'b0, game_flags2[7:1], game_cfg[127:32], in_ports[63:33], z_o.rfsh_n, z_o.inte, z_o.m1_n & 1'b0,
                      pr_o[0].b_q & 8'd0, pr_o[1].b_q & 8'd0, pr_o[2].b_q & 8'd0, pr_o[3].a_q, pr_o[4],
                      pr_o[5].b_q & 8'd0, pr_o[6].b_q, pr_o[7].a_q, pr_o[8].a_q, q259[4:2],
                      mc68705p3_0_o.pa_latch_out, mc68705p3_0_o.pa_wr_stb, mc68705p3_0_o.pc_out, mc68705p3_0_o.pc_ddr,
                      ay_0_o.ioa_out, ay_0_o.iob_out, ay_0_o.ioa_wr, ay_0_o.iob_wr, ay_0_o.ioa_oe, ay_0_o.iob_oe,
                      ay_0_o.ch_idx, ay_0_o.ch_env, ay_0_o.mix, ay_0_o.sample, ay_1_o.ioa_out, ay_1_o.iob_out,
                      ay_1_o.ioa_wr, ay_1_o.iob_wr, ay_1_o.ioa_oe, ay_1_o.iob_oe, ay_1_o.ch_idx, ay_1_o.ch_env,
                      ay_1_o.mix, ay_1_o.sample, mix6[0]};

endmodule
