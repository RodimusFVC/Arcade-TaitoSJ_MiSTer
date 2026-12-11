//============================================================================
//  chaknpop_board - Chack'n Pop (chaknpop.cpp) and Mini Vaders (minivadr.cpp) board: one Z80, bitmap video from RAM.
//  Machine config = game_flags2 [0]: 1 minivadr, 0 chaknpop.
//  Copyright (C) 2026 Rodimus
//  Based on MAME minivadr.cpp (Takahiro Nogi, BSD-3-Clause)
//  Based on MAME chaknpop.cpp (BUT, BSD-3-Clause)
//  Based on MAME taito68705.cpp (David Haywood, Vas Crabb, BSD-3-Clause)
//
//  minivadr: Z80 4 MHz (24 MHz / 6), 0000-1FFF ROM, A000-BFFF video RAM (1 bit per pixel, 32 bytes a line), E008 inputs,
//  IRQ at the start of line 240 (held until acknowledged). Screen: 256 x 256 lines at 60 Hz, visible lines 16-239,
//  generated as a 384 x 256 raster at 5.89824 MHz (pixel enable 384 / 3125 of 48 MHz). No sound hardware.
//  chaknpop: Z80 3 MHz (18 MHz / 6), 68705P5 3 MHz (Taito 68705 interface: 8800 data, 8801 status), AY 1 / AY 2 1.5 MHz
//  (8804 / 8806; AY 1 port A / B read = DSWA / DSWB), 8808-880B inputs, 880C gfxmode, 9000-93FF text RAM, 9800-98FF
//  attributes + sprites, C000-FFFF bitmap RAM bank (gfxmode [2]: planes 0-1 / 2-3), 0000-7FFF / A000-BFFF ROM.
//  Screen: 256 x 256 lines at 59.1828 Hz, visible lines 16-239, IRQ at line 240 (held until acknowledged); raster
//  384 x 256 at 5.818 MHz (pixel enable 1183656 / 9765625 of 48 MHz).
//  Pools: z80pa_0, mc68705p3_0, ay_0 (AY 1), ay_1 (AY 2). RAM pool: 0 work RAM 8000-87FF (B: hiscore), 1 video RAM
//  (minivadr A000-BFFF; chaknpop bitmap 32K), 2 9800-98FF, 6 text RAM, 7 pixel line buffer, 8 sprite line buffer.
//  ROM: rom0 = packed store windows (minivadr 0; chaknpop 0 = 0000-7FFF, 1 = A000-BFFF), rom2 PROM block, video ROM store.
//  in_ports (chaknpop): P1, P2, SYSTEM, DSWA, DSWB, DSWC.
//============================================================================

module chaknpop_board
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
    output chip_pool_pkg::mc68705p3_i_t mc68705p3_0_i,
    input  chip_pool_pkg::mc68705p3_o_t mc68705p3_0_o,
    output chip_pool_pkg::ay8910_i_t    ay_0_i,
    input  chip_pool_pkg::ay8910_o_t    ay_0_o,
    output chip_pool_pkg::ay8910_i_t    ay_1_i,
    input  chip_pool_pkg::ay8910_o_t    ay_1_o,

    output logic [16:0] rom0_a,
    input  logic  [7:0] rom0_d,
    output logic [10:0] rom2_a,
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

wire mv = game_flags2[0];

/////////////////////////////  Clock enables, reset  /////////////////////////////

logic [23:0] pacc;                  // pixel: minivadr +384 / 3125, chaknpop +1183656 / 9765625 of 48 MHz
logic  [4:0] cdiv;                  // Z80: minivadr 4 MHz (phases every 6 clocks), chaknpop 3 MHz (every 8)
logic  [1:0] pz;
logic [12:0] vhold;                 // video start: 16 lines (6144 pixels) after reset, less 3 (T80 first fetch)
logic        pix_ce, ay_ph;

wire        run    = ~(pause | pz[0] | pz[1]);
wire [23:0] p_inc  = mv ? 24'd384 : 24'd1183656;
wire [23:0] p_th   = mv ? 24'd2741 : 24'd8581969;
wire  [4:0] c_last = mv ? 5'd11 : 5'd15;
wire  [4:0] c_half = mv ? 5'd6 : 5'd8;

always_ff @(posedge clk) begin
    pz <= {pz[0], pause};
    if (reset) begin
        pacc   <= 24'd0;
        cdiv   <= 5'd0;
        pix_ce <= 1'b0;
        vhold  <= 13'd6141;
        ay_ph  <= 1'b0;
    end else begin
        pix_ce <= pacc >= p_th;
        pacc   <= (pacc >= p_th) ? pacc - p_th : pacc + p_inc;
        cdiv   <= (cdiv == c_last) ? 5'd0 : cdiv + 5'd1;
        if (cdiv == c_last && run) ay_ph <= ~ay_ph;
        if (pix_ce && vhold != 13'd0) vhold <= vhold - 13'd1;
    end
end

wire cen_p = run && cdiv == 5'd0;
wire cen_n = run && cdiv == c_half;
wire c3_ce = run && cdiv == 5'd0;                       // chaknpop: 68705 oscillator 3 MHz
wire ay_ce = run && cdiv == 5'd0 && ay_ph;              // chaknpop: AY 1.5 MHz
assign ce_pix = pix_ce;

/////////////////////////////  Raster  /////////////////////////////

wire        vrst = reset || vhold != 13'd0;
logic [8:0] hcnt;
logic [7:0] vcnt;
logic       sol;

always_ff @(posedge clk) begin
    sol <= 1'b0;
    if (vrst) begin
        hcnt <= 9'd0;
        vcnt <= 8'd0;
    end else if (pix_ce) begin
        if (hcnt == 9'd383) begin
            hcnt <= 9'd0;
            vcnt <= vcnt + 8'd1;
            sol  <= 1'b1;
        end else begin
            hcnt <= hcnt + 9'd1;
        end
    end
end

wire vbl_start = sol && vcnt == 8'd240;

/////////////////////////////  Main Z80  /////////////////////////////

chip_pool_pkg::z80pa_o_t z_o;
assign z_o = z80pa_0_o;

wire        z_mem  = ~z_o.mreq_n;
wire        z_rdc  = z_mem & ~z_o.rd_n;
wire        z_wrc  = z_mem & ~z_o.wr_n;
wire        z_ior  = z_o.m1_n & ~z_o.iorq_n & ~z_o.rd_n;
logic       irq, z_wrc_q, z_rdc_q;
wire        z_inta = ~z_o.m1_n & ~z_o.iorq_n & irq;
wire        z_wstb = z_wrc && !z_wrc_q;
wire        z_rstb = z_rdc && !z_rdc_q;
wire [15:0] a      = z_o.a;
wire  [7:0] wd     = z_o.dout;

// minivadr
wire a_rom = a[15:13] == 3'b000;            // 0000-1FFF
wire a_vid = a[15:13] == 3'b101;            // A000-BFFF
wire a_in  = a == 16'hE008;

// chaknpop
wire c_rom0 = !a[15];                       // 0000-7FFF
wire c_rom1 = a[15:13] == 3'b101;           // A000-BFFF
wire c_ram  = a[15:11] == 5'b10000;         // 8000-87FF
wire c_io   = a[15:4] == 12'h880;           // 8800-880F
wire c_tx   = a[15:10] == 6'b100100;        // 9000-93FF
wire c_spr  = a[15:8] == 8'h98;             // 9800-98FF
wire c_bm   = a[15:14] == 2'b11;            // C000-FFFF
wire c_ay1  = c_io && a[3:1] == 3'b010;     // 8804-8805
wire c_ay2  = c_io && a[3:1] == 3'b011;     // 8806-8807

logic [7:0] gfxmode;
logic       host_flag, mcu_flag, latch_drv;
logic [7:0] host_latch, mcu_latch, pb_last;

assign rom0_a = mv ? {game_cfg[4:0], 12'd0} + {4'd0, a[12:0]} :
                c_rom1 ? {game_cfg[20:16], 12'd0} + {4'd0, a[12:0]} : {game_cfg[4:0], 12'd0} + {2'd0, a[14:0]};

logic [2:0] rsel;
logic [7:0] rconst, rdata_q;
logic       rrom_ok;

always_ff @(posedge clk) begin
    rsel    <= 3'd0;
    rconst  <= 8'h00;
    if (mv) begin
        rrom_ok <= {7'd0, a[12]} < game_cfg[15:8];
        if (a_rom) rsel <= 3'd1;
        else if (a_vid) rsel <= 3'd2;
        else if (a_in) rconst <= in_ports[7:0];
    end else begin
        rrom_ok <= c_rom1 ? {7'd0, a[12]} < game_cfg[31:24] : {5'd0, a[14:12]} < game_cfg[15:8];
        if (c_rom0 || c_rom1) rsel <= 3'd1;
        else if (c_bm) rsel <= 3'd2;
        else if (c_ram) rsel <= 3'd3;
        else if (c_tx) rsel <= 3'd4;
        else if (c_spr) rsel <= 3'd5;
        else if (c_io) begin
            case (a[3:0])
                4'h0:    rconst <= mcu_latch;
                4'h1:    rconst <= {6'd0, mcu_flag, ~host_flag};
                4'h4, 4'h5: rconst <= ay_0_o.dout;
                4'h6, 4'h7: rconst <= ay_1_o.dout;
                4'h8:    rconst <= in_ports[47:40];
                4'h9:    rconst <= in_ports[7:0];
                4'hA:    rconst <= in_ports[23:16];
                4'hB:    rconst <= in_ports[15:8];
                4'hC:    rconst <= gfxmode;
                default: rconst <= 8'h00;
            endcase
        end
    end
end

always_ff @(posedge clk) begin
    case (rsel)
        3'd1:    rdata_q <= rrom_ok ? rom0_d : 8'h00;
        3'd2:    rdata_q <= pr_o[1].a_q;
        3'd3:    rdata_q <= pr_o[0].a_q;
        3'd4:    rdata_q <= pr_o[6].a_q;
        3'd5:    rdata_q <= pr_o[2].a_q;
        default: rdata_q <= rconst;
    endcase
end

always_ff @(posedge clk) begin
    if (reset) begin
        irq     <= 1'b0;
        z_wrc_q <= 1'b0;
        z_rdc_q <= 1'b0;
        gfxmode <= 8'h00;
    end else begin
        z_wrc_q <= z_wrc;
        z_rdc_q <= z_rdc;
        if (vbl_start) irq <= 1'b1;
        if (z_inta) irq <= 1'b0;
        if (!mv && z_wstb && c_io && a[3:0] == 4'hC) gfxmode <= wd;
    end
end

always_comb begin
    z80pa_0_i         = '0;
    z80pa_0_i.reset_n = ~reset;
    z80pa_0_i.cen_p   = cen_p;
    z80pa_0_i.cen_n   = cen_n;
    z80pa_0_i.wait_n  = 1'b1;
    z80pa_0_i.int_n   = ~irq;
    z80pa_0_i.nmi_n   = 1'b1;
    z80pa_0_i.busrq_n = 1'b1;
    z80pa_0_i.di      = z_inta ? 8'hFF : z_ior ? 8'h00 : rdata_q;
end

/////////////////////////////  Taito 68705 interface (chaknpop)  /////////////////////////////

wire        mcu_rst = reset | mv;
wire  [7:0] pb_now  = mc68705p3_0_o.pb_out;
wire  [7:0] pa_val  = mc68705p3_0_o.pa_out & (latch_drv ? host_latch : 8'hFF);
logic [7:0] pbl_prev, pbd_prev;

always_ff @(posedge clk) begin
    pbl_prev <= pb_now;
    pbd_prev <= mc68705p3_0_o.pb_ddr;
    if (mcu_rst) begin
        host_flag  <= 1'b0;
        mcu_flag   <= 1'b0;
        latch_drv  <= 1'b0;
        host_latch <= 8'hFF;
        mcu_latch  <= 8'hFF;
        pb_last    <= 8'hFF;
    end else begin
        if (z_wstb && c_io && a[3:0] == 4'h0) begin
            host_latch <= wd;
            host_flag  <= 1'b1;
        end
        if (z_rstb && c_io && a[3:0] == 4'h0) mcu_flag <= 1'b0;
        // port B write callback (latch value, whenever an output bit or the DDR changes): PB1 high = latch released,
        // rising edge clears the host flag; PB2 low sets the MCU flag, falling edge latches PA
        if (((pb_now ^ pbl_prev) & mc68705p3_0_o.pb_ddr) != 8'd0 || mc68705p3_0_o.pb_ddr != pbd_prev) begin
            if (pb_now[1]) begin
                latch_drv <= 1'b0;
                if (!pb_last[1]) host_flag <= 1'b0;
            end else begin
                latch_drv <= 1'b1;
            end
            if (!pb_now[2]) begin
                mcu_flag <= 1'b1;
                if (pb_last[2]) mcu_latch <= pa_val;
            end
            pb_last <= pb_now;
        end
    end
end

always_comb begin
    mc68705p3_0_i        = '0;
    mc68705p3_0_i.reset  = mcu_rst;
    mc68705p3_0_i.ce_4m  = c3_ce;
    mc68705p3_0_i.irq_n  = ~host_flag;
    mc68705p3_0_i.pa_in  = latch_drv ? host_latch : 8'hFF;
    mc68705p3_0_i.pb_in  = 8'hFF;
    mc68705p3_0_i.pc_in  = {2'b11, ~mcu_flag, host_flag};
end

/////////////////////////////  Sound: AY 1 x 0.15 + AY 2 x 0.10 (chaknpop)  /////////////////////////////

always_comb begin
    ay_0_i        = '0;
    ay_0_i.rst    = reset | mv;
    ay_0_i.ce     = ay_ce;
    ay_0_i.sel    = 1'b1;
    ay_0_i.bdir   = c_ay1 && z_wrc;
    ay_0_i.bc2    = 1'b1;
    ay_0_i.bc1    = c_ay1 && ((z_wrc && !a[0]) || z_rdc);
    ay_0_i.din    = wd;
    ay_0_i.ioa_in = in_ports[31:24];
    ay_0_i.iob_in = in_ports[39:32];
    ay_1_i        = ay_0_i;
    ay_1_i.bdir   = c_ay2 && z_wrc;
    ay_1_i.bc1    = c_ay2 && ((z_wrc && !a[0]) || z_rdc);
    ay_1_i.ioa_in = 8'hFF;
    ay_1_i.iob_in = 8'hFF;
end

wire signed [15:0] a0c0 = ay_0_o.ch_val[15:0],  a0c1 = ay_0_o.ch_val[31:16], a0c2 = ay_0_o.ch_val[47:32];
wire signed [15:0] a1c0 = ay_1_o.ch_val[15:0],  a1c1 = ay_1_o.ch_val[31:16], a1c2 = ay_1_o.ch_val[47:32];
wire signed [17:0] s1 = 18'(a0c0) + 18'(a0c1) + 18'(a0c2);
wire signed [17:0] s2 = 18'(a1c0) + 18'(a1c1) + 18'(a1c2);
wire signed [26:0] mixw = 27'(s1) * 27'sd77 + 27'(s2) * 27'sd51;   // 0.150 / 0.100 in 512ths
wire signed [17:0] mixs = mixw[26:9];

always_ff @(posedge clk)
    audio <= mv ? 16'sd0 : (mixs > 18'sd32767) ? 16'sd32767 : (mixs < -18'sd32768) ? -16'sd32768 : mixs[15:0];

/////////////////////////////  Video  /////////////////////////////

logic  [8:0] hs_start, vs_start;
assign hs_start = 9'd296 + {{5{h_adj[3]}}, h_adj};
assign vs_start = 9'd244 + {{5{v_adj[3]}}, v_adj};

// minivadr: screen pixel (x, y) = bit 7 - (x & 7) of byte y * 32 + x / 8; CRT flip shows (255 - x, 255 - y)
logic  [7:0] vbyte, vnext;
logic        vis_d, hs_d, vs_d, hb_d, vb_d, pix_d;
logic  [7:0] mv_r, mv_g, mv_b;
logic        mv_hs, mv_vs, mv_hb, mv_vb;
wire   [8:0] hn = hcnt + 9'd8;                              // the next 8 pixels (next line's first group at the end)
wire         hw = hn >= 9'd384;
wire   [7:0] ny = vcnt + {7'd0, hw};
wire   [4:0] nx = hw ? 5'd0 : hn[7:3];
wire   [7:0] fy = crt_flip ? ~ny : ny;
wire   [4:0] fx = crt_flip ? ~nx : nx;
wire   [2:0] bi = crt_flip ? hcnt[2:0] : ~hcnt[2:0];

always_ff @(posedge clk) begin
    vnext <= pr_o[1].b_q;
    if (pix_ce && hcnt[2:0] == 3'd7) vbyte <= vnext;
    if (vrst) begin
        mv_r  <= 8'd0;
        mv_g  <= 8'd0;
        mv_b  <= 8'd0;
        mv_hs <= 1'b0;
        mv_vs <= 1'b0;
        mv_hb <= 1'b1;
        mv_vb <= 1'b1;
        vis_d <= 1'b0;
        hb_d  <= 1'b1;
        vb_d  <= 1'b1;
        hs_d  <= 1'b0;
        vs_d  <= 1'b0;
        pix_d <= 1'b0;
    end else if (pix_ce) begin
        mv_r  <= (vis_d && pix_d) ? 8'hFF : 8'h00;
        mv_g  <= (vis_d && pix_d) ? 8'hFF : 8'h00;
        mv_b  <= (vis_d && pix_d) ? 8'hFF : 8'h00;
        mv_hs <= hs_d;
        mv_vs <= vs_d;
        mv_hb <= hb_d;
        mv_vb <= vb_d;
        pix_d <= vbyte[bi];
        vis_d <= (hcnt < 9'd256) && (vcnt >= 8'd16) && (vcnt < 8'd240);
        hb_d  <= hcnt >= 9'd256;
        vb_d  <= (vcnt < 8'd16) || (vcnt >= 8'd240);
        hs_d  <= (hcnt >= hs_start) && (hcnt < hs_start + 9'd32);
        vs_d  <= ({1'b0, vcnt} >= vs_start) && ({1'b0, vcnt} < vs_start + 9'd3);
    end
end

// chaknpop
logic  [7:0] cp_r, cp_g, cp_b;
logic        cp_hs, cp_vs, cp_hb, cp_vb;
logic [14:0] cv_vram_a;
logic  [9:0] cv_tx_a;
logic  [7:0] cv_spr_a, cv_sb_wa, cv_sb_wd, cv_sb_ra, cv_pb_wd;
logic  [8:0] cv_pb_wa, cv_pb_ra;
logic        cv_sb_we, cv_pb_we;

chaknpop_video video
(
    .clk(clk), .rst(vrst | mv), .pix_ce(pix_ce), .sol(sol), .hcnt(hcnt), .vcnt(vcnt), .crt_flip(crt_flip),
    .gfxmode(gfxmode), .hs_start(hs_start), .vs_start(vs_start),
    .vram_a(cv_vram_a), .vram_q(pr_o[1].b_q), .tx_a(cv_tx_a), .tx_q(pr_o[6].b_q), .spr_a(cv_spr_a), .spr_q(pr_o[2].b_q),
    .sb_wa(cv_sb_wa), .sb_wd(cv_sb_wd), .sb_we(cv_sb_we), .sb_ra(cv_sb_ra), .sb_q(pr_o[8].b_q),
    .pb_wa(cv_pb_wa), .pb_wd(cv_pb_wd), .pb_we(cv_pb_we), .pb_ra(cv_pb_ra), .pb_q(pr_o[7].b_q),
    .prom_a(rom2_a), .prom_d(rom2_d), .vs0_a(vs0_a), .vs0_d(vs0_d), .vs1_a(vs1_a), .vs1_d(vs1_d),
    .video_r(cp_r), .video_g(cp_g), .video_b(cp_b), .video_hs(cp_hs), .video_vs(cp_vs), .video_hblank(cp_hb),
    .video_vblank(cp_vb)
);

assign video_r      = mv ? mv_r  : cp_r;
assign video_g      = mv ? mv_g  : cp_g;
assign video_b      = mv ? mv_b  : cp_b;
assign video_hs     = mv ? mv_hs : cp_hs;
assign video_vs     = mv ? mv_vs : cp_vs;
assign video_hblank = mv ? mv_hb : cp_hb;
assign video_vblank = mv ? mv_vb : cp_vb;

/////////////////////////////  RAM pool, hiscore  /////////////////////////////

wire hs_wram = hs_address[15:11] == 5'b10000;
assign hs_data_out = pr_o[0].b_q;

always_comb begin
    pr_i           = '0;
    if (mv) begin
        pr_i[1].a_addr = {3'd0, a[12:0]};
        pr_i[1].a_d    = z_o.dout;
        pr_i[1].a_we   = z_wstb && a_vid;
        pr_i[1].b_addr = {3'd0, fy, fx};
    end else begin
        pr_i[0].a_addr = {5'd0, a[10:0]};
        pr_i[0].a_d    = wd;
        pr_i[0].a_we   = z_wstb && c_ram;
        pr_i[0].b_addr = {5'd0, hs_address[10:0]};
        pr_i[0].b_d    = hs_data_in;
        pr_i[0].b_we   = hs_write && hs_wram;
        pr_i[1].a_addr = {1'b0, gfxmode[2], a[13:0]};
        pr_i[1].a_d    = wd;
        pr_i[1].a_we   = z_wstb && c_bm;
        pr_i[1].b_addr = {1'b0, cv_vram_a};
        pr_i[2].a_addr = {8'd0, a[7:0]};
        pr_i[2].a_d    = wd;
        pr_i[2].a_we   = z_wstb && c_spr;
        pr_i[2].b_addr = {8'd0, cv_spr_a};
        pr_i[6].a_addr = {6'd0, a[9:0]};
        pr_i[6].a_d    = wd;
        pr_i[6].a_we   = z_wstb && c_tx;
        pr_i[6].b_addr = {6'd0, cv_tx_a};
        pr_i[7].a_addr = {7'd0, cv_pb_wa};
        pr_i[7].a_d    = cv_pb_wd;
        pr_i[7].a_we   = cv_pb_we;
        pr_i[7].b_addr = {7'd0, cv_pb_ra};
        pr_i[8].a_addr = {8'd0, cv_sb_wa};
        pr_i[8].a_d    = cv_sb_wd;
        pr_i[8].a_we   = cv_sb_we;
        pr_i[8].b_addr = {8'd0, cv_sb_ra};
    end
end

wire unused_board = &{1'b0, game_flags2[7:1], game_cfg[127:32], game_cfg[23:21], game_cfg[7:5], in_ports[63:48],
                      z_o.rfsh_n, z_o.busak_n, z_o.inte, pr_o[3], pr_o[4], pr_o[5], pr_o[0].a_q & 8'd0, hn[8],
                      mc68705p3_0_o.pa_latch_out, mc68705p3_0_o.pa_wr_stb, mc68705p3_0_o.pc_out, mc68705p3_0_o.pc_ddr,
                      ay_0_o.ioa_out, ay_0_o.iob_out, ay_0_o.ioa_wr, ay_0_o.iob_wr, ay_0_o.ioa_oe, ay_0_o.iob_oe,
                      ay_0_o.ch_idx, ay_0_o.ch_env, ay_0_o.mix, ay_0_o.sample, ay_1_o.ioa_out, ay_1_o.iob_out,
                      ay_1_o.ioa_wr, ay_1_o.iob_wr, ay_1_o.ioa_oe, ay_1_o.iob_oe, ay_1_o.ch_idx, ay_1_o.ch_env,
                      ay_1_o.mix, ay_1_o.sample, mixw[8:0]};

endmodule
