//============================================================================
//  ssrj_board - Super Speed Race Junior (ssrj.cpp): one Z80, one AY-3-8910, four tilemaps (ssrj_video).
//  Copyright (C) 2026 Rodimus
//  Based on MAME ssrj.cpp (Tomasz Slanina, BSD-3-Clause)
//
//  Z80 4 MHz (8 MHz / 2), AY 1.6 MHz (8 MHz / 5, port B read = IN3). Map: 0000-7FFF ROM, C000-DFFF video RAM, E000-E7FF
//  work RAM, E800-EFFF scroll RAM, F000 IN0 (bits 7-5 = pedal 0-7), F001 wheel (change of the dial since the previous
//  read), F002 IN2, F400 / F401 AY address / data (F401 read = AY data); F003 / F800 / FC00 writes not connected.
//  IRQ at line 248 (vblank start), held until acknowledged. Screen: 256 lines at 60 Hz, visible x 0-271, lines 8-247,
//  generated as a 384 x 256 raster at 5.89824 MHz (pixel enable 384 / 3125 of 48 MHz).
//  Pools: z80pa_0, ay_0. RAM pool: 0 work RAM (A: CPU), 1 video RAM (A: CPU, B: video), 2 scroll RAM copy, 5 scroll RAM
//  (A: CPU, B: video), 6 pixel line buffer, 7 object line buffer, 8 tilemap 0 row buffer. ROM: rom0 = packed store
//  window 0, video ROM store ports 0 / 1.
//  in_ports slots: IN0, IN2, IN3. wheel_in / gas_in from the top level's ctl_dial_mame / ctl_pedal; wheel_rev = the OSD
//  direction (the port is PORT_REVERSE: read = 255 - count unless the OSD reverses it again).
//============================================================================

module ssrj_board
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pause,
    output logic        ce_pix,

    input  logic [127:0] game_cfg,
    input  logic [63:0] in_ports,
    input  logic  [7:0] wheel_in,
    input  logic        wheel_rev,
    input  logic  [2:0] gas_in,

    output chip_pool_pkg::z80pa_i_t  z80pa_0_i,
    input  chip_pool_pkg::z80pa_o_t  z80pa_0_o,
    output chip_pool_pkg::ay8910_i_t ay_0_i,
    input  chip_pool_pkg::ay8910_o_t ay_0_o,

    output logic [16:0] rom0_a,
    input  logic  [7:0] rom0_d,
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

    output ram_pool_pkg::pram_i_t [8:0] pr_i,
    input  ram_pool_pkg::pram_o_t [8:0] pr_o
);

/////////////////////////////  Clock enables, reset  /////////////////////////////

logic [11:0] pacc;                  // pixel: +384 / 3125 of 48 MHz
logic  [3:0] cdiv;                  // Z80 4 MHz: phases every 6 clocks
logic  [4:0] adiv;                  // AY 1.6 MHz: every 30 clocks
logic  [1:0] pz;
logic [11:0] vhold;                 // video start: 8 lines (3072 pixels) after reset, less 3 (T80 first fetch)
logic        pix_ce;

// RASTER-DERIVED-20261203 begin: the reference model gives a 60 Hz screen of 256 lines with no blanking time; the
// board's raster is 384 x 256 at 5.89824 MHz, visible x 0-271 and lines 8-247, vblank interrupt at line 248. The
// reference frame starts at vblank (line 248), so line 0 comes 8 lines after the core reset (less 3 pixels).
localparam logic [11:0] VSTART = 12'd3069;
// RASTER-DERIVED-20261203 end

wire run = ~(pause | pz[0] | pz[1]);

always_ff @(posedge clk) begin
    pz <= {pz[0], pause};
    if (reset) begin
        pacc   <= 12'd0;
        cdiv   <= 4'd0;
        adiv   <= 5'd0;
        pix_ce <= 1'b0;
        vhold  <= VSTART;
    end else begin
        pix_ce <= pacc >= 12'd2741;
        pacc   <= (pacc >= 12'd2741) ? pacc - 12'd2741 : pacc + 12'd384;
        cdiv   <= (cdiv == 4'd11) ? 4'd0 : cdiv + 4'd1;
        if (run) adiv <= (adiv == 5'd29) ? 5'd0 : adiv + 5'd1;
        if (pix_ce && vhold != 12'd0) vhold <= vhold - 12'd1;
    end
end

wire cen_p = run && cdiv == 4'd0;
wire cen_n = run && cdiv == 4'd6;
wire ay_ce = run && adiv == 5'd0;
assign ce_pix = pix_ce;

/////////////////////////////  Raster  /////////////////////////////

wire        vrst = reset || vhold != 12'd0;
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

wire vbl_start = sol && vcnt == 8'd248;

/////////////////////////////  Main Z80  /////////////////////////////

chip_pool_pkg::z80pa_o_t z_o;
assign z_o = z80pa_0_o;

wire        z_mem  = ~z_o.mreq_n;
wire        z_rdc  = z_mem & ~z_o.rd_n;
wire        z_wrc  = z_mem & ~z_o.wr_n;
wire        z_ior  = z_o.m1_n & ~z_o.iorq_n & ~z_o.rd_n;
logic       irq, z_wrc_q, z_rdc_q, wrd;
wire        z_inta = ~z_o.m1_n & ~z_o.iorq_n & irq;
wire        z_wstb = z_wrc && !z_wrc_q;
wire        z_rstb = z_rdc && !z_rdc_q;
wire [15:0] a      = z_o.a;
wire  [7:0] wd     = z_o.dout;

wire a_rom = !a[15];                        // 0000-7FFF
wire a_vid = a[15:13] == 3'b110;            // C000-DFFF
wire a_ram = a[15:11] == 5'b11100;          // E000-E7FF
wire a_scr = a[15:11] == 5'b11101;          // E800-EFFF
wire a_ay  = a[15:1] == 15'h7A00;           // F400-F401

assign rom0_a = {game_cfg[4:0], 12'd0} + {2'd0, a[14:0]};

// wheel: the dial read as the reference port (PORT_REVERSE: 255 - count), F001 returns the change since the previous
// read (old value starts at 80 after reset)
wire  [7:0] in1   = wheel_rev ? wheel_in : ~wheel_in;
logic [7:0] wold;
wire  [7:0] wdelta = in1 - 8'h80 - wold;
// IN0: coins / tilt as the port, bits 1 and 4 (no reference field: read 0; the MRA's accelerator button lands on bit 4)
// cleared, bits 7-5 = pedal; IN2 bits 3-0: start buttons only with Controls type 2-4 (IN3 bits 5-4), else idle high;
// IN3 (AY port B) bit 7: no reference field, reads 0
wire  [7:0] in0   = {gas_in, 1'b0, in_ports[3:2], 1'b0, in_ports[0]};
wire  [7:0] in2   = {in_ports[15:12], (in_ports[21:20] == 2'd0) ? 4'hF : in_ports[11:8]};

logic [1:0] rsel;
logic [7:0] rconst, rdata_q;
logic       rrom_ok;

always_ff @(posedge clk) begin
    rsel    <= 2'd0;
    rconst  <= 8'h00;
    rrom_ok <= {5'd0, a[14:12]} < game_cfg[15:8];
    if (a_rom) rsel <= 2'd1;
    else if (a_vid) rsel <= 2'd2;
    else if (a_ram || a_scr) rsel <= 2'd3;
    else if (a == 16'hF000) rconst <= in0;
    else if (a == 16'hF001) rconst <= wdelta;
    else if (a == 16'hF002) rconst <= in2;
    else if (a == 16'hF401) rconst <= ay_0_o.dout;
end

logic sel_scr;
always_ff @(posedge clk) begin
    sel_scr <= a_scr;
    case (rsel)
        2'd1:    rdata_q <= rrom_ok ? rom0_d : 8'h00;
        2'd2:    rdata_q <= pr_o[1].a_q;
        2'd3:    rdata_q <= sel_scr ? pr_o[5].a_q : pr_o[0].a_q;
        default: rdata_q <= rconst;
    endcase
end

always_ff @(posedge clk) begin
    if (reset) begin
        irq     <= 1'b0;
        z_wrc_q <= 1'b0;
        z_rdc_q <= 1'b0;
        wold    <= 8'h80;
        wrd     <= 1'b0;
    end else begin
        z_wrc_q <= z_wrc;
        z_rdc_q <= z_rdc;
        if (vbl_start) irq <= 1'b1;
        if (z_inta) irq <= 1'b0;
        // the old value moves on when the read cycle ends (the Z80 takes the data late in the cycle)
        if (z_rstb && a == 16'hF001) wrd <= 1'b1;
        if (wrd && !z_rdc) begin
            wrd  <= 1'b0;
            wold <= in1 - 8'h80;
        end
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

/////////////////////////////  Sound: AY x 0.30  /////////////////////////////

always_comb begin
    ay_0_i        = '0;
    ay_0_i.rst    = reset;
    ay_0_i.ce     = ay_ce;
    ay_0_i.sel    = 1'b1;
    ay_0_i.bdir   = a_ay && z_wrc;
    ay_0_i.bc2    = 1'b1;
    ay_0_i.bc1    = a_ay && ((z_wrc && !a[0]) || (z_rdc && a[0]));
    ay_0_i.din    = wd;
    ay_0_i.ioa_in = 8'hFF;
    ay_0_i.iob_in = {1'b0, in_ports[22:16]};
end

wire signed [15:0] c0 = ay_0_o.ch_val[15:0], c1 = ay_0_o.ch_val[31:16], c2 = ay_0_o.ch_val[47:32];
wire signed [17:0] s3 = 18'(c0) + 18'(c1) + 18'(c2);
wire signed [26:0] mixw = 27'(s3) * 27'sd154;          // 0.30 in 512ths
wire signed [17:0] mixs = mixw[26:9];

always_ff @(posedge clk)
    audio <= (mixs > 18'sd32767) ? 16'sd32767 : (mixs < -18'sd32768) ? -16'sd32768 : mixs[15:0];

/////////////////////////////  Video  /////////////////////////////

logic  [8:0] hs_start, vs_start;
assign hs_start = 9'd304 + {{5{h_adj[3]}}, h_adj};
assign vs_start = 9'd250 + {{5{v_adj[3]}}, v_adj};

logic [12:0] sv_vram_a;
logic [10:0] sv_scr_a;
logic  [7:0] sv_ob_wa, sv_ob_wd, sv_ob_ra, sv_t0_wa, sv_t0_wd, sv_t0_ra, sv_ol_wd, sv_pb_wd;
logic  [8:0] sv_ol_wa, sv_ol_ra;
logic  [9:0] sv_pb_wa, sv_pb_ra;
logic        sv_ob_we, sv_t0_we, sv_ol_we, sv_pb_we;

ssrj_video video
(
    .clk(clk), .rst(vrst), .pix_ce(pix_ce), .sol(sol), .hcnt(hcnt), .vcnt(vcnt), .crt_flip(crt_flip),
    .hs_start(hs_start), .vs_start(vs_start),
    .vram_a(sv_vram_a), .vram_q(pr_o[1].b_q), .scr_a(sv_scr_a), .scr_q(pr_o[5].b_q),
    .ob_wa(sv_ob_wa), .ob_wd(sv_ob_wd), .ob_we(sv_ob_we), .ob_ra(sv_ob_ra), .ob_q(pr_o[2].b_q),
    .t0_wa(sv_t0_wa), .t0_wd(sv_t0_wd), .t0_we(sv_t0_we), .t0_ra(sv_t0_ra), .t0_q(pr_o[8].b_q),
    .ol_wa(sv_ol_wa), .ol_wd(sv_ol_wd), .ol_we(sv_ol_we), .ol_ra(sv_ol_ra), .ol_q(pr_o[7].b_q),
    .pb_wa(sv_pb_wa), .pb_wd(sv_pb_wd), .pb_we(sv_pb_we), .pb_ra(sv_pb_ra), .pb_q(pr_o[6].b_q),
    .vs0_a(vs0_a), .vs0_d(vs0_d), .vs1_a(vs1_a), .vs1_d(vs1_d),
    .video_r(video_r), .video_g(video_g), .video_b(video_b), .video_hs(video_hs), .video_vs(video_vs),
    .video_hblank(video_hblank), .video_vblank(video_vblank)
);

/////////////////////////////  RAM pool  /////////////////////////////

always_comb begin
    pr_i           = '0;
    pr_i[0].a_addr = {5'd0, a[10:0]};
    pr_i[0].a_d    = wd;
    pr_i[0].a_we   = z_wstb && a_ram;
    pr_i[1].a_addr = {3'd0, a[12:0]};
    pr_i[1].a_d    = wd;
    pr_i[1].a_we   = z_wstb && a_vid;
    pr_i[1].b_addr = {3'd0, sv_vram_a};
    pr_i[2].a_addr = {8'd0, sv_ob_wa};
    pr_i[2].a_d    = sv_ob_wd;
    pr_i[2].a_we   = sv_ob_we;
    pr_i[2].b_addr = {8'd0, sv_ob_ra};
    pr_i[5].a_addr = {5'd0, a[10:0]};
    pr_i[5].a_d    = wd;
    pr_i[5].a_we   = z_wstb && a_scr;
    pr_i[5].b_addr = {5'd0, sv_scr_a};
    pr_i[6].a_addr = {6'd0, sv_pb_wa};
    pr_i[6].a_d    = sv_pb_wd;
    pr_i[6].a_we   = sv_pb_we;
    pr_i[6].b_addr = {6'd0, sv_pb_ra};
    pr_i[7].a_addr = {7'd0, sv_ol_wa};
    pr_i[7].a_d    = sv_ol_wd;
    pr_i[7].a_we   = sv_ol_we;
    pr_i[7].b_addr = {7'd0, sv_ol_ra};
    pr_i[8].a_addr = {8'd0, sv_t0_wa};
    pr_i[8].a_d    = sv_t0_wd;
    pr_i[8].a_we   = sv_t0_we;
    pr_i[8].b_addr = {8'd0, sv_t0_ra};
end

wire unused_board = &{1'b0, game_cfg[127:16], game_cfg[7:5], in_ports[63:23], in_ports[7:4], in_ports[1], z_o.rfsh_n, z_o.busak_n,
                      z_o.inte, pr_o[3], pr_o[4], pr_o[0].b_q, pr_o[2].a_q, pr_o[5].a_q & 8'd0, pr_o[6].a_q, pr_o[7].a_q,
                      pr_o[8].a_q, ay_0_o.ioa_out, ay_0_o.iob_out, ay_0_o.ioa_wr, ay_0_o.iob_wr, ay_0_o.ioa_oe,
                      ay_0_o.iob_oe, ay_0_o.ch_idx, ay_0_o.ch_env, ay_0_o.mix, ay_0_o.sample, mixw[8:0]};

endmodule
