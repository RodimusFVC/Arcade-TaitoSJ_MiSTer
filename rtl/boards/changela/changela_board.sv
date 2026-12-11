//============================================================================
//  changela_board - Change Lanes (changela.cpp): main Z80, MC68705P3, two AY-3-8910, river / tree / sprite / text
//  video (changela_video).
//  Copyright (C) 2026 Rodimus
//  Based on MAME changela.cpp (Jarek Burczynski, Phil Stroffolino, Tomasz Slanina, Adam Bousley, GPL-2.0+)
//
//  Clocks from the 48 MHz core clock: one 10 MHz phase enable (20 MHz XTAL / 2, exact average, +5 / 24); main Z80
//  5 MHz (p / n on alternate phases), pixel 5 MHz (the p phase), 68705 oscillator 2.5 MHz (every 4th phase), AY 1.25 MHz
//  (every 8th phase).
//  Main Z80 map: 0000-7FFF / B000-BFFF ROM, 8000-83FF sprite RAM, 9000-97FF text RAM, A000-A07F colour RAM (write, A0 =
//  data bit 8), C000-C7FF memory device (C900 bits 2-0: 1 state RAM, 2 river RAM, 3 tree RAM, 4 tree ROM, 5 slope ROM),
//  C900 bits 5-4 tree enables, CA00 slope ROM bank, CB00 horizon, D000 / D010 AY 1 / 2, D020-D027 LS259, D024 / D025 /
//  D028 / D02C / D02D / D030 / D031 inputs and MCU latch, E000 watchdog, F000-F7FF work RAM. Interrupts (held until
//  acknowledged): vector CF at lines 0, 64, 128, 192, DF at line 256; 68705 /IRQ pulse at line 256.
//  Pools: z80pa_0, mc68705p3_0, ay_0 = AY 1 (port A / B read = DSWA / DSWB), ay_1 = AY 2 (port A / B read = DSWC / DSWD,
//  answered by the board: the slot has no pins). RAM pool: 0 work RAM, 1 river / tree / state RAM (A: CPU, B: video),
//  2 / 4 colour RAM bits 7-0 / 8, 3 sprite line buffer, 5 text RAM, 6 sprite RAM, 7 pen line buffer, 8 tree state RAM
//  2. ROM: rom0 packed store windows 0-3, rom2 state machine PROM, video ROM store ports 0 / 1.
//  Inputs: in_ports slots MCU, IN0, IN1, DSWA, DSWB, DSWC, DSWD. IN0 bit 1 = button 2 (gear shift toggle), bits 5 / 4
//  = left / right (joystick mode). Steering-wheel mode: wheel_in / gas_in from the top level's ctl_dial_mame / ctl_pedal.
//  Orientation: the pen leaves through fb_* to the dispatcher's DDR3 flip frame buffer (crt_flip_ddr; en = ROT180
//  flag ^ CRT flip) and returns before the colour RAM: the line-sequential river / tree generators stay in raster order.
//============================================================================

module changela_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    output logic        ce_pix,

    input  logic [127:0] game_cfg,
    input  logic [63:0] in_ports,
    input  logic  [7:0] wheel_in,           // WHEEL dial counter (top level ctl_dial_mame, starts at 00)
    input  logic  [1:0] gas_in,             // pedal 0-2 (top level ctl_pedal)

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
    output logic  [7:0] rom2_a,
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

    output logic  [7:0] fb_din,             // pen + blanking through the dispatcher's flip frame buffer
    output logic        fb_hbl,
    output logic        fb_vbl,
    input  logic  [7:0] fb_dout,
    input  logic        fb_ohbl,
    input  logic        fb_ovbl,

    output logic signed [15:0] audio,

    output ram_pool_pkg::pram_i_t [8:0] pr_i,
    input  ram_pool_pkg::pram_o_t [8:0] pr_o
);

/////////////////////////////  Clock enables, reset  /////////////////////////////

logic [4:0]  pacc;                  // 10 MHz phases: +5 / 24 of 48 MHz
logic [2:0]  ph;
logic        ph_ce;
logic [1:0]  pz;
logic [3:0]  wd_hold;
logic        wd_fire;

wire run  = ~(pause | pz[0] | pz[1]);
wire brst = reset | (wd_hold != 4'd0);

always_ff @(posedge clk) begin
    pz <= {pz[0], pause};
    if (reset) begin
        pacc    <= 5'd0;
        ph      <= 3'd0;
        ph_ce   <= 1'b0;
        wd_hold <= 4'd0;
    end else begin
        ph_ce <= pacc >= 5'd19;
        pacc  <= (pacc >= 5'd19) ? pacc - 5'd19 : pacc + 5'd5;
        if (ph_ce) ph <= ph + 3'd1;
        if (wd_fire) wd_hold <= 4'd15;
        else if (wd_hold != 4'd0) wd_hold <= wd_hold - 4'd1;
    end
end

wire pix_ce = ph_ce && !ph[0];
wire cen_p  = run && ph_ce && !ph[0];
wire cen_n  = run && ph_ce &&  ph[0];
wire mcu_ce = run && ph_ce && ph[1:0] == 2'd1;
wire ay_ce  = run && ph_ce && ph == 3'd3;

assign ce_pix     = pix_ce;

/////////////////////////////  Main Z80  /////////////////////////////

chip_pool_pkg::z80pa_o_t z_o;
assign z_o = z80pa_0_o;

wire        z_mem  = ~z_o.mreq_n;
wire        z_rdc  = z_mem & ~z_o.rd_n;
wire        z_wrc  = z_mem & ~z_o.wr_n;
wire        z_ior  = z_o.m1_n & ~z_o.iorq_n & ~z_o.rd_n;
logic       irq, z_wrc_q, z_rdc_q, inta_q;
logic [7:0] ivec;
wire        z_inta = ~z_o.m1_n & ~z_o.iorq_n & irq;
wire        z_wstb = z_wrc && !z_wrc_q;
wire        z_rstb = z_rdc && !z_rdc_q;
wire [15:0] a      = z_o.a;
wire  [7:0] wd     = z_o.dout;

wire a_rom0 = !a[15];                                   // 0000-7FFF
wire a_rom1 = a[15:12] == 4'hB;                         // B000-BFFF
wire a_spr  = a[15:10] == 6'b100000;                    // 8000-83FF
wire a_txt  = a[15:11] == 5'b10010;                     // 9000-97FF
wire a_col  = a[15:7] == 9'b1010_0000_0;                // A000-A07F
wire a_mdev = a[15:11] == 5'b11000;                     // C000-C7FF
wire a_wram = a[15:11] == 5'b11110;                     // F000-F7FF
wire a_ay1  = a[15:1] == 15'h6800;                      // D000-D001
wire a_ay2  = a[15:1] == 15'h6808;                      // D010-D011
wire a_lat  = a[15:3] == 13'h1A04;                      // D020-D027

logic [2:0] mdev;
logic [1:0] tree_en, bank;
logic [7:0] horizon, mcu_in, mcu_out, ay2_lat;
logic [7:0] q259;
logic [3:0] mcu_pc;                                     // port C as last sent by the 68705 (write callback)
logic [1:0] wcp;                                        // state RAM write: copies 1, 2 after copy 0
logic [5:0] wcp_a;
logic [3:0] wcp_d;

// ROM windows (game-ID core bytes: base / size in 4 KB pages): 0 = 0000-7FFF, 1 = B000-BFFF, 2 = slope, 3 = tree
logic [16:0] rwin;
logic        rok;
always_comb begin
    rwin = {game_cfg[4:0], 12'd0} + {2'd0, a[14:0]};
    rok  = {5'd0, a[14:12]} < game_cfg[15:8];
    if (a_rom1) begin
        rwin = {game_cfg[20:16], 12'd0} + {5'd0, a[11:0]};
        rok  = 1'b1;
    end else if (a_mdev) begin
        rwin = (mdev == 3'd5) ? {game_cfg[36:32], 12'd0} + {6'd0, a[10:0]} : {game_cfg[52:48], 12'd0} + {6'd0, a[10:0]};
        rok  = 1'b1;
    end
end
assign rom0_a = rwin;

// inputs
logic       gear, gear_btn_q;
logic [1:0] gas;
logic [7:0] wheel, wheel_prev;
logic       wdir;
logic [4:0] cflags;
logic [8:0] vpos;
logic       line_start;
wire        vbl_start  = line_start && vpos == 9'd256;
wire        wheel_mode = !in_ports[29];                 // DSWA bit 5 = 0: steering wheel
wire  [7:0] in0        = {gear, ~gear, wheel_mode ? 2'b11 : in_ports[13:12], 4'b0000};
wire  [1:0] gas_rd     = !wheel_mode ? 2'd1 : (gas == 2'd0) ? 2'd1 : (gas == 2'd1) ? 2'd0 : 2'd2;
wire  [7:0] w_rd       = wheel_mode ? wheel : 8'd0;
wire        dir_l      = (w_rd < wheel_prev && (wheel_prev - w_rd) < 8'h80) || (w_rd > wheel_prev && (w_rd - wheel_prev) > 8'h80);
wire        dir_r      = (wheel_prev < w_rd && (w_rd - wheel_prev) < 8'h80) || (wheel_prev > w_rd && (wheel_prev - w_rd) > 8'h80);
wire        wdir_n     = dir_r ? 1'b0 : dir_l ? 1'b1 : wdir;
wire  [7:0] mcu_rd     = mcu_out & (mcu_pc[2] ? 8'hFF : mcu_in);

logic [2:0] rsel;
logic [7:0] rconst, rdata_q;
logic       rrom_ok;

always_ff @(posedge clk) begin
    rsel    <= 3'd0;
    rconst  <= 8'h00;
    rrom_ok <= rok;
    if (a_rom0 || a_rom1) rsel <= 3'd1;
    else if (a_spr)  rsel <= 3'd2;
    else if (a_txt)  rsel <= 3'd3;
    else if (a_wram) rsel <= 3'd4;
    else if (a_mdev) begin
        if (mdev == 3'd1 || mdev == 3'd2 || mdev == 3'd3) rsel <= 3'd5;
        else if (mdev == 3'd4 || mdev == 3'd5) rsel <= 3'd1;
    end
    else if (a_ay1) rconst <= ay_0_o.dout;
    else if (a_ay2) rconst <= (ay2_lat == 8'h0E) ? in_ports[47:40] : (ay2_lat == 8'h0F) ? in_ports[55:48] : ay_1_o.dout;
    else case (a)
        16'hD024: rconst <= {4'd0, mcu_pc[1], 3'b111};
        16'hD025: rconst <= {4'd0, cflags[4:3], 2'b11};
        16'hD028: rconst <= mcu_rd;
        16'hD02C: rconst <= in0;
        16'hD02D: rconst <= {gas_rd, in_ports[21], vpos[8], 4'd0};
        16'hD030: rconst <= {4'd0, w_rd[3:0]};
        16'hD031: rconst <= {4'd0, wdir_n, cflags[2:0]};
        default: ;
    endcase
end

always_ff @(posedge clk) begin
    case (rsel)
        3'd1:    rdata_q <= rrom_ok ? rom0_d : 8'h00;
        3'd2:    rdata_q <= pr_o[6].a_q;
        3'd3:    rdata_q <= pr_o[5].a_q;
        3'd4:    rdata_q <= pr_o[0].a_q;
        3'd5:    rdata_q <= pr_o[1].a_q;
        default: rdata_q <= rconst;
    endcase
end

// writes, LS259, interrupts, watchdog
localparam logic [27:0] WD_CLKS = 28'd144_000_000;      // 3 s from the last E000 write, armed by the first
logic        wd_arm;
logic [27:0] wd_cnt;
logic        mcu_irq;

always_ff @(posedge clk) begin
    z_wrc_q <= z_wrc;
    z_rdc_q <= z_rdc;
    wd_fire <= 1'b0;
    mcu_irq <= 1'b0;
    if (wcp != 2'd0) wcp <= (wcp == 2'd2) ? 2'd0 : wcp + 2'd1;
    if (reset) mcu_in <= 8'hFF;
    if (brst) begin
        irq     <= 1'b0;
        ivec    <= 8'hFF;
        mdev    <= 3'd0;
        tree_en <= 2'd0;
        bank    <= 2'd0;
        horizon <= 8'd0;
        q259    <= 8'd0;
        wcp     <= 2'd0;
        ay2_lat <= 8'd0;
        wd_arm  <= 1'b0;
        wd_cnt  <= 28'd0;
        wheel_prev <= 8'd0;
        wdir    <= 1'b0;
    end else begin
        if (z_wstb) begin
            if (a == 16'hC900) begin
                mdev    <= wd[2:0];
                tree_en <= wd[5:4];
            end
            if (a == 16'hCA00) bank <= wd[1:0];
            if (a == 16'hCB00) horizon <= wd;
            if (a_lat) q259[a[2:0]] <= wd[0];
            if (a == 16'hD030) mcu_in <= wd;
            if (a_ay2 && !a[0]) ay2_lat <= wd;
            if (a_mdev && mdev == 3'd1) begin
                wcp   <= 2'd1;
                wcp_a <= a[5:0];
                wcp_d <= wd[3:0];
            end
            if (a == 16'hE000) begin
                wd_arm <= 1'b1;
                wd_cnt <= WD_CLKS;
            end
        end
        if (z_rstb && a == 16'hD031) begin
            wdir       <= wdir_n;
            wheel_prev <= w_rd;
        end
        if (wd_arm && run && !(z_wstb && a == 16'hE000)) begin
            if (wd_cnt == 28'd1) wd_fire <= 1'b1;
            wd_cnt <= wd_cnt - 28'd1;
        end
        if (line_start) begin
            if (vpos == 9'd256) begin
                irq     <= 1'b1;
                ivec    <= 8'hDF;
                mcu_irq <= 1'b1;
            end else if (vpos < 9'd256 && vpos[5:0] == 6'd0) begin
                irq  <= 1'b1;
                ivec <= 8'hCF;
            end
        end
        // the vector stays on the bus for the whole acknowledge cycle: the request clears when the cycle ends
        if (inta_q && !z_inta) irq <= 1'b0;
    end
end

always_ff @(posedge clk) inta_q <= z_inta;

always_comb begin
    z80pa_0_i         = '0;
    z80pa_0_i.reset_n = ~brst;
    z80pa_0_i.cen_p   = cen_p;
    z80pa_0_i.cen_n   = cen_n;
    z80pa_0_i.wait_n  = 1'b1;
    z80pa_0_i.int_n   = ~irq;
    z80pa_0_i.nmi_n   = 1'b1;
    z80pa_0_i.busrq_n = 1'b1;
    z80pa_0_i.di      = z_inta ? ivec : z_ior ? 8'h00 : rdata_q;
end

// steering wheel (WHEEL dial, starts at 00) and pedal (GAS 0-2) from the top level's ctl_dial_mame / ctl_pedal; gear
// shift toggle on button 2
assign wheel = wheel_in;
assign gas   = gas_in;

always_ff @(posedge clk) begin
    if (brst) begin
        gear       <= 1'b1;
        gear_btn_q <= 1'b1;
    end else begin
        gear_btn_q <= in_ports[9];
        if (gear_btn_q && !in_ports[9]) gear <= ~gear;
    end
end

/////////////////////////////  68705  /////////////////////////////

logic [3:0] pc_prev, pcddr_prev;
always_ff @(posedge clk) begin
    pc_prev    <= mc68705p3_0_o.pc_out;
    pcddr_prev <= mc68705p3_0_o.pc_ddr;
    if (reset) begin
        mcu_pc  <= 4'hF;
        mcu_out <= 8'hFF;
    end else if (((mc68705p3_0_o.pc_out ^ pc_prev) & mc68705p3_0_o.pc_ddr) != 4'd0 ||
                 mc68705p3_0_o.pc_ddr != pcddr_prev) begin
        // port C write callback value: the latch, whenever an output bit or the DDR changes
        mcu_pc <= mc68705p3_0_o.pc_out;
        if (mc68705p3_0_o.pc_out[3] && !mcu_pc[3]) mcu_out <= mc68705p3_0_o.pa_out;      // LS374 U40 clock
    end
end

always_comb begin
    mc68705p3_0_i        = '0;
    mc68705p3_0_i.reset  = brst;
    mc68705p3_0_i.ce_4m  = mcu_ce;
    mc68705p3_0_i.irq_n  = ~mcu_irq;
    mc68705p3_0_i.pa_in  = mcu_pc[2] ? 8'hFF : mcu_in;  // LS374 U39, /OE = PC2
    mc68705p3_0_i.pb_in  = in_ports[7:0];
    mc68705p3_0_i.pc_in  = {3'b111, q259[4]};
end

/////////////////////////////  AY-3-8910 x 2  /////////////////////////////

always_comb begin
    ay_0_i        = '0;
    ay_0_i.rst    = brst;
    ay_0_i.ce     = ay_ce;
    ay_0_i.sel    = 1'b1;
    ay_0_i.bdir   = a_ay1 && z_wrc;
    ay_0_i.bc2    = 1'b1;
    ay_0_i.bc1    = a_ay1 && ((z_wrc && !a[0]) || z_rdc);
    ay_0_i.din    = wd;
    ay_0_i.ioa_in = in_ports[31:24];
    ay_0_i.iob_in = in_ports[39:32];
    ay_1_i        = ay_0_i;
    ay_1_i.bdir   = a_ay2 && z_wrc;
    ay_1_i.bc1    = a_ay2 && ((z_wrc && !a[0]) || z_rdc);
    ay_1_i.ioa_in = 8'hFF;
    ay_1_i.iob_in = 8'hFF;
end

// both AYs: default flags (legacy output, 1K loads), every channel x 0.5, AY 2 unfiltered
wire signed [15:0] a0c0 = ay_0_o.ch_val[15:0],  a0c1 = ay_0_o.ch_val[31:16], a0c2 = ay_0_o.ch_val[47:32];
wire signed [15:0] a1c0 = ay_1_o.ch_val[15:0],  a1c1 = ay_1_o.ch_val[31:16], a1c2 = ay_1_o.ch_val[47:32];
wire signed [18:0] mix6 = 19'(a0c0) + 19'(a0c1) + 19'(a0c2) + 19'(a1c0) + 19'(a1c1) + 19'(a1c2);

always_ff @(posedge clk)
    audio <= ($signed(mix6[18:1]) > 18'sd32767) ? 16'sd32767 : ($signed(mix6[18:1]) < -18'sd32768) ? -16'sd32768 :
             mix6[16:1];

/////////////////////////////  Video  /////////////////////////////

logic [13:0] s1_a;
logic        s1_we;
logic  [7:0] s1_wd;
logic  [7:0] t2_a, t2_wd, oa_a, oa_wd, ob_a, ob_wd, ca_wd;
logic        t2_we, oa_we, ob_we, ca_we;
logic  [9:0] sp_a;
logic  [8:0] ca_a, cb_a;
logic [10:0] vr_a;
logic  [5:0] pal_a;

changela_video video
(
    .clk(clk), .reset(reset), .rst(brst), .pix_ce(pix_ce),
    .horizon(horizon), .slope_bank(bank), .tree_en(tree_en), .col_rst_n(q259[0]), .tcol_rst_n(q259[5]),
    .line_start(line_start), .vpos(vpos), .col_flags(cflags),
    .h_adj(h_adj), .v_adj(v_adj),
    .video_r(video_r), .video_g(video_g), .video_b(video_b), .video_hs(video_hs), .video_vs(video_vs),
    .video_hblank(video_hblank), .video_vblank(video_vblank),
    .fb_din(fb_din), .fb_hbl(fb_hbl), .fb_vbl(fb_vbl), .fb_dout(fb_dout), .fb_ohbl(fb_ohbl), .fb_ovbl(fb_ovbl),
    .s1_a(s1_a), .s1_we(s1_we), .s1_wd(s1_wd), .s1_q(pr_o[1].b_q),
    .t2_a(t2_a), .t2_we(t2_we), .t2_wd(t2_wd), .t2_q(pr_o[8].a_q),
    .sp_a(sp_a), .sp_q(pr_o[6].b_q),
    .oa_a(oa_a), .oa_we(oa_we), .oa_wd(oa_wd), .ob_a(ob_a), .ob_we(ob_we), .ob_wd(ob_wd), .ob_q(pr_o[3].b_q),
    .ca_a(ca_a), .ca_we(ca_we), .ca_wd(ca_wd), .cb_a(cb_a), .cb_q(pr_o[7].b_q),
    .vr_a(vr_a), .vr_q(pr_o[5].b_q),
    .pal_a(pal_a), .pal_lo(pr_o[2].b_q), .pal_hi(pr_o[4].b_q),
    .pr_a(rom2_a), .pr_q(rom2_d),
    .v0_a(vs0_a), .v0_q(vs0_d), .v1_a(vs1_a), .v1_q(vs1_d)
);

/////////////////////////////  RAM pool  /////////////////////////////

wire [5:0] pen_w = a[6:1] ^ 6'h30;                      // A4 / A5 of the colour index inverted

// REF-APPROX-20261203 begin: the reference model's palette starts every pen the game never writes at a 3-bit ramp
// (pen bit 0 = red, 1 = green, 2 = blue, full intensity); the game writes 10 of the 64 and the river / text colours it
// shows otherwise come from that start. The colour RAM is filled with it once after the core reset (64 clocks, before
// the CPU can write; not on a watchdog reset). The real 93419 RAM powers up undefined.
logic [6:0] pinit;
always_ff @(posedge clk) begin
    if (reset) pinit <= 7'd0;
    else if (!pinit[6]) pinit <= pinit + 7'd1;
end
wire       pi_on = !pinit[6];
wire [8:0] pi_c  = {{3{pinit[2]}}, {3{pinit[1]}}, {3{pinit[0]}}};
// REF-APPROX-20261203 end

always_comb begin
    pr_i = '0;
    // 0: work RAM F000-F7FF
    pr_i[0].a_addr = {5'd0, a[10:0]};
    pr_i[0].a_d    = wd;
    pr_i[0].a_we   = z_wstb && a_wram;
    // 1: river RAM 000-7FF, tree RAM 800-FFF, state RAM 1000 + 40 x copy (memory devices 2 / 3 / 1)
    pr_i[1].a_addr = (mdev == 3'd1) ? {10'b0001_0000_00, a[5:0]} : {4'd0, mdev == 3'd3, a[10:0]};
    pr_i[1].a_d    = wd;
    pr_i[1].a_we   = z_wstb && a_mdev && (mdev == 3'd2 || mdev == 3'd3);
    if (z_wstb && a_mdev && mdev == 3'd1) begin
        pr_i[1].a_d  = {4'd0, wd[3:0]};
        pr_i[1].a_we = 1'b1;
    end
    if (wcp != 2'd0) begin
        pr_i[1].a_addr = {8'b0001_0000, wcp, wcp_a};
        pr_i[1].a_d    = {4'd0, wcp_d};
        pr_i[1].a_we   = 1'b1;
    end
    pr_i[1].b_addr = {2'd0, s1_a};
    pr_i[1].b_d    = s1_wd;
    pr_i[1].b_we   = s1_we;
    // 2 / 4: colour RAM, index = (A6-A1) ^ 30, stored active high (bits 7-0 / bit 8 = A0)
    pr_i[2].a_addr = {10'd0, pen_w};
    pr_i[2].a_d    = ~wd;
    pr_i[2].a_we   = z_wstb && a_col;
    pr_i[2].b_addr = {10'd0, pal_a};
    pr_i[4].a_addr = {10'd0, pen_w};
    pr_i[4].a_d    = {7'd0, ~a[0]};
    pr_i[4].a_we   = z_wstb && a_col;
    pr_i[4].b_addr = {10'd0, pal_a};
    if (pi_on) begin
        pr_i[2].a_addr = {10'd0, pinit[5:0]};
        pr_i[2].a_d    = pi_c[7:0];
        pr_i[2].a_we   = 1'b1;
        pr_i[4].a_addr = {10'd0, pinit[5:0]};
        pr_i[4].a_d    = {7'd0, pi_c[8]};
        pr_i[4].a_we   = 1'b1;
    end
    // 3: sprite line buffer
    pr_i[3].a_addr = {8'd0, oa_a};
    pr_i[3].a_d    = oa_wd;
    pr_i[3].a_we   = oa_we;
    pr_i[3].b_addr = {8'd0, ob_a};
    pr_i[3].b_d    = ob_wd;
    pr_i[3].b_we   = ob_we;
    // 5: text RAM 9000-97FF
    pr_i[5].a_addr = {5'd0, a[10:0]};
    pr_i[5].a_d    = wd;
    pr_i[5].a_we   = z_wstb && a_txt;
    pr_i[5].b_addr = {5'd0, vr_a};
    // 6: sprite RAM 8000-83FF
    pr_i[6].a_addr = {6'd0, a[9:0]};
    pr_i[6].a_d    = wd;
    pr_i[6].a_we   = z_wstb && a_spr;
    pr_i[6].b_addr = {6'd0, sp_a};
    // 7: pen line buffer
    pr_i[7].a_addr = {7'd0, ca_a};
    pr_i[7].a_d    = ca_wd;
    pr_i[7].a_we   = ca_we;
    pr_i[7].b_addr = {7'd0, cb_a};
    // 8: tree state RAM 2
    pr_i[8].a_addr = {8'd0, t2_a};
    pr_i[8].a_d    = t2_wd;
    pr_i[8].a_we   = t2_we;
end

wire unused_board = &{1'b0, game_cfg[127:56], game_cfg[47:37], game_cfg[31:21], game_cfg[11:5], in_ports[63:56],
                      in_ports[23:22], in_ports[20:14], in_ports[11:10], in_ports[8], crt_flip, z_o.rfsh_n, z_o.busak_n, z_o.inte,
                      pr_o[0].b_q, pr_o[1].a_q & 8'd0, pr_o[2].a_q, pr_o[3].a_q, pr_o[4].a_q, pr_o[5].a_q & 8'd0,
                      pr_o[6].a_q & 8'd0, pr_o[7].a_q, pr_o[8].b_q, mc68705p3_0_o.pa_latch_out, mc68705p3_0_o.pa_wr_stb,
                      mc68705p3_0_o.pb_out, mc68705p3_0_o.pb_ddr, ay_0_o.ioa_out, ay_0_o.iob_out, ay_0_o.ioa_wr,
                      ay_0_o.iob_wr, ay_0_o.ioa_oe, ay_0_o.iob_oe, ay_0_o.ch_idx, ay_0_o.ch_env, ay_0_o.mix, ay_0_o.sample,
                      ay_1_o.ioa_out, ay_1_o.iob_out, ay_1_o.ioa_wr, ay_1_o.iob_wr, ay_1_o.ioa_oe, ay_1_o.iob_oe,
                      ay_1_o.ch_idx, ay_1_o.ch_env, ay_1_o.mix, ay_1_o.sample, mix6[0], q259[7:6], q259[3:1], z_rdc};

endmodule
