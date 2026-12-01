//============================================================================
//  taitosj_video.sv - Taito SJ video: timing, line scheduling, collision registers, palette output
//  Copyright (C) 2026 Rodimus
//  Based on MAME taitosj_v.cpp (Nicola Salmoria, BSD-3-Clause)
//
//  Raster: 6 MHz pixel (ce_pix = every 8th clock of the 48 MHz clk), 384 x 264, visible x 0-255, lines 16-239.
//  The picture is a 256 x 256 plane; each raster line one plane line is rendered (taitosj_video_line) into one half
//  of the pixel line buffer and shown on the next line. Lines 16-239 are rendered on raster lines 15-238; the plane
//  lines outside the screen, which the collision logic still needs, as late as possible: raster lines 247-262
//  (plane 240-255), 263 (plane 0) and 0-14 (plane 1-15). So every plane line of a frame is rendered between raster
//  line 247 of the previous frame and line 238, and the collisions found are latched at the start of line 240, the
//  vblank interrupt.
//
//  Control inputs (main board registers, sampled at the start of each plane line):
//    scroll[0-5]   D500-D505 (Kick Start D002-D007): H1 V1 H2 V2 H3 V3
//    colorbank[0]  D506 (Kick Start D000): 2-0 playfield 1 colour, 3 its char bank, 6-4 playfield 2 colour, 7 bank
//    colorbank[1]  D507 (Kick Start D001): 2-0 playfield 3 colour (also the background), 3 its bank, 5-4 sprite colour
//    video_mode    D600: 0 HINV, 1 VINV, 2 OBJEX sprite RAM half, 4-6 playfield 1-3 on, 7 sprites on
//    video_pri     D300: priority PROM A4-A7 (bits 3-0), D2-D3 / D0-D1 select (bit 4)
//    kikstart      Kick Start playfield scroll (line scroll RAM)
//    out_flip      picture turned 180 degrees (only the output; collisions unchanged)
//    h_adj, v_adj  signed sync shift, pixels / lines
//  Collision registers coll[0-3] = D400-D403: 0-2 sprite / sprite (sprites 00-07, 08-0F, 18-1F; the later sprite of
//  a pair, 1F counts as first), 3 bits 0-2 sprite / playfield 1-3. Bits are OR-ed in at the start of line 240
//  (vblank_irq) from the whole frame; coll_clr clears all four (a clear in the same clock as the latch leaves the
//  new bits). Playfield / playfield bits (3 bits 3-5) stay 0.
//  Pool RAM roles (port B read unless noted; a_* of the CPU-shared blocks are left 0 for the main board's port A):
//    chr  character RAM + tilemap, address - 9000 (16K)       csc  column scroll D000-D05F (Kick Start 8A00)
//    spr  sprite RAM D100-D1FF                                 pal  palette D200-D27F
//    lsc  Kick Start line scroll D800-D9FF (512 of the 2K)
//    lb0  pixel line buffer, 512 x 6 bits, both ports (A write, B read)
//    lb1  sprite line buffer, 256 x 8 bits, both ports (A read, B write)
//  prom_a / prom_d: priority PROM, data one clock after the address.
//============================================================================

module taitosj_video
(
    input  logic                    clk,
    input  logic                    reset,
    output logic                    ce_pix,

    input  logic [5:0][7:0]         scroll,
    input  logic [1:0][7:0]         colorbank,
    input  logic       [7:0]        video_mode,
    input  logic       [4:0]        video_pri,
    input  logic                    kikstart,

    output logic [3:0][7:0]         coll,
    input  logic                    coll_clr,
    output logic                    vblank_irq,

    input  logic                    out_flip,
    input  logic       [3:0]        h_adj,
    input  logic       [3:0]        v_adj,

    output logic       [7:0]        video_r,
    output logic       [7:0]        video_g,
    output logic       [7:0]        video_b,
    output logic                    video_hs,
    output logic                    video_vs,
    output logic                    video_hblank,
    output logic                    video_vblank,

    output ram_pool_pkg::pram_i_t   chr_i,
    input  ram_pool_pkg::pram_o_t   chr_o,
    output ram_pool_pkg::pram_i_t   csc_i,
    input  ram_pool_pkg::pram_o_t   csc_o,
    output ram_pool_pkg::pram_i_t   spr_i,
    input  ram_pool_pkg::pram_o_t   spr_o,
    output ram_pool_pkg::pram_i_t   pal_i,
    input  ram_pool_pkg::pram_o_t   pal_o,
    output ram_pool_pkg::pram_i_t   lsc_i,
    input  ram_pool_pkg::pram_o_t   lsc_o,
    output ram_pool_pkg::pram_i_t   lb0_i,
    input  ram_pool_pkg::pram_o_t   lb0_o,
    output ram_pool_pkg::pram_i_t   lb1_i,
    input  ram_pool_pkg::pram_o_t   lb1_o,

    output logic       [7:0]        prom_a,
    input  logic       [7:0]        prom_d
);

// timing
logic [2:0]  div;
logic [8:0]  hcnt, vcnt;
logic        slot_go, latch;

// line scheduling
logic        sch_ok, sch_disp;
logic [7:0]  sch_v;
logic        go, go_disp, go_half;
logic [7:0]  go_v;

// line engine
logic [13:0] chr_addr;
logic  [6:0] csc_addr;
logic  [7:0] spr_addr;
logic  [8:0] lsc_addr;
logic  [7:0] sb_ra, sb_wa, sb_wd;
logic        sb_we;
logic  [8:0] lb_wa;
logic  [5:0] lb_wd;
logic        lb_we;
logic  [2:0] sl_hit;
logic        rs_we, rs_act, rs_sy7, ss_go, eng_busy;
logic  [4:0] rs_idx;
logic [15:0] rs_mask;
logic  [7:0] rs_sx;
logic        ss_mark;
logic  [4:0] ss_idx;

// collisions
logic [23:0] ss_sh, ss_reg, ss_set;
logic  [2:0] sl_sh, sl_reg;

// output
logic  [8:0] rd_addr;
logic  [5:0] pen_r;
logic        pb0;
logic  [7:0] pb1;
logic        vis;
logic  [8:0] hs_start, vs_start;
logic  [2:0] r_idx, g_idx, b_idx;
logic        unused_ok;

// palette DAC: 1K / 470 / 270 ohm through inverters, scaled so all three on = 255
function automatic logic [7:0] rgb3(input logic [2:0] i);
    case (i)
        3'd0:    rgb3 = 8'd0;
        3'd1:    rgb3 = 8'd37;
        3'd2:    rgb3 = 8'd79;
        3'd3:    rgb3 = 8'd117;
        3'd4:    rgb3 = 8'd138;
        3'd5:    rgb3 = 8'd176;
        3'd6:    rgb3 = 8'd218;
        default: rgb3 = 8'd255;
    endcase
endfunction

assign ce_pix  = (div == 3'd7);
assign slot_go = (div == 3'd0) && (hcnt == 9'd0);
assign latch   = slot_go && (vcnt == 9'd240);

always_ff @(posedge clk) begin
    if (reset) begin
        div  <= 3'd0;
        hcnt <= 9'd0;
        vcnt <= 9'd0;
    end else begin
        div <= div + 3'd1;
        if (div == 3'd7) begin
            if (hcnt == 9'd383) begin
                hcnt <= 9'd0;
                vcnt <= (vcnt == 9'd263) ? 9'd0 : vcnt + 9'd1;
            end else begin
                hcnt <= hcnt + 9'd1;
            end
        end
    end
end

// plane line rendered on raster line vcnt, shown on vcnt + 1
always_comb begin
    sch_ok = 1'b1;
    sch_v  = 8'd0;
    if (vcnt >= 9'd15 && vcnt <= 9'd238)
        sch_v = out_flip ? (8'd254 - vcnt[7:0]) : (vcnt[7:0] + 8'd1);
    else if (vcnt >= 9'd247 && vcnt <= 9'd262)
        sch_v = vcnt[7:0] - 8'd7;
    else if (vcnt == 9'd263)
        sch_v = 8'd0;
    else if (vcnt <= 9'd14)
        sch_v = vcnt[7:0] + 8'd1;
    else
        sch_ok = 1'b0;
    sch_disp = (sch_v >= 8'd16) && (sch_v <= 8'd239);
end

always_ff @(posedge clk) begin
    if (reset) begin
        go      <= 1'b0;
        go_v    <= 8'd0;
        go_disp <= 1'b0;
        go_half <= 1'b0;
    end else begin
        go      <= slot_go && sch_ok;
        go_v    <= sch_v;
        go_disp <= sch_disp;
        go_half <= ~vcnt[0];
    end
end

taitosj_video_line line
(
    .clk(clk),
    .reset(reset),
    .go(go),
    .vline(go_v),
    .vdisp(go_disp),
    .half(go_half),
    .scroll(scroll),
    .colorbank(colorbank),
    .video_mode(video_mode),
    .video_pri(video_pri),
    .kikstart(kikstart),
    .chr_addr(chr_addr),
    .chr_q(chr_o.b_q),
    .csc_addr(csc_addr),
    .csc_q(csc_o.b_q),
    .spr_addr(spr_addr),
    .spr_q(spr_o.b_q),
    .lsc_addr(lsc_addr),
    .lsc_q(lsc_o.b_q),
    .prom_addr(prom_a),
    .prom_d(prom_d),
    .sb_ra(sb_ra),
    .sb_q(lb1_o.a_q),
    .sb_wa(sb_wa),
    .sb_wd(sb_wd),
    .sb_we(sb_we),
    .lb_wa(lb_wa),
    .lb_wd(lb_wd),
    .lb_we(lb_we),
    .sl_hit(sl_hit),
    .rs_we(rs_we),
    .rs_idx(rs_idx),
    .rs_act(rs_act),
    .rs_mask(rs_mask),
    .rs_sx(rs_sx),
    .rs_sy7(rs_sy7),
    .ss_go(ss_go),
    .busy(eng_busy)
);

taitosj_video_sscoll sscoll
(
    .clk(clk),
    .reset(reset),
    .rs_we(rs_we),
    .rs_idx(rs_idx),
    .rs_act(rs_act),
    .rs_mask(rs_mask),
    .rs_sx(rs_sx),
    .rs_sy7(rs_sy7),
    .go(ss_go),
    .mark(ss_mark),
    .mark_idx(ss_idx)
);

// collision registers: a frame's bits gather in ss_sh / sl_sh and move to the registers at the start of line 240
assign ss_set = ss_mark ? (24'd1 << ss_idx) : 24'd0;

always_ff @(posedge clk) begin
    if (reset) begin
        ss_sh      <= 24'd0;
        sl_sh      <= 3'd0;
        ss_reg     <= 24'd0;
        sl_reg     <= 3'd0;
        vblank_irq <= 1'b0;
    end else begin
        ss_sh      <= (latch ? 24'd0 : ss_sh) | ss_set;
        sl_sh      <= (latch ? 3'd0 : sl_sh) | sl_hit;
        ss_reg     <= (coll_clr ? 24'd0 : ss_reg) | (latch ? ss_sh : 24'd0);
        sl_reg     <= (coll_clr ? 3'd0 : sl_reg) | (latch ? sl_sh : 3'd0);
        vblank_irq <= latch;
    end
end

assign coll[0] = ss_reg[7:0];
assign coll[1] = ss_reg[15:8];
assign coll[2] = ss_reg[23:16];
assign coll[3] = {5'd0, sl_reg};

// output: pixel line buffer -> palette (two bytes) -> resistor DAC, one pixel per 8 clocks, shown one pixel late
assign rd_addr  = {vcnt[0], out_flip ? ~hcnt[7:0] : hcnt[7:0]};
assign vis      = (hcnt < 9'd256) && (vcnt >= 9'd16) && (vcnt < 9'd240);
assign hs_start = 9'd296 + {{5{h_adj[3]}}, h_adj};
assign vs_start = 9'd248 + {{5{v_adj[3]}}, v_adj};
assign r_idx    = {~pb0, ~pb1[7], ~pb1[6]};
assign g_idx    = {~pb1[5], ~pb1[4], ~pb1[3]};
assign b_idx    = {~pb1[2], ~pb1[1], ~pb1[0]};

always_ff @(posedge clk) begin
    if (div == 3'd1) pen_r <= lb0_o.b_q[5:0];
    if (div == 3'd3) pb0   <= pal_o.b_q[0];
    if (div == 3'd4) pb1   <= pal_o.b_q;
    if (reset) begin
        video_r      <= 8'd0;
        video_g      <= 8'd0;
        video_b      <= 8'd0;
        video_hs     <= 1'b0;
        video_vs     <= 1'b0;
        video_hblank <= 1'b1;
        video_vblank <= 1'b1;
    end else if (div == 3'd7) begin
        video_r      <= vis ? rgb3(r_idx) : 8'd0;
        video_g      <= vis ? rgb3(g_idx) : 8'd0;
        video_b      <= vis ? rgb3(b_idx) : 8'd0;
        video_hs     <= (hcnt >= hs_start) && (hcnt < hs_start + 9'd32);
        video_vs     <= (vcnt >= vs_start) && (vcnt < vs_start + 9'd3);
        video_hblank <= (hcnt >= 9'd256);
        video_vblank <= (vcnt < 9'd16) || (vcnt >= 9'd240);
    end
end

// pool ports
always_comb begin
    chr_i        = '0;
    chr_i.b_addr = {2'b00, chr_addr};
    csc_i        = '0;
    csc_i.b_addr = {9'd0, csc_addr};
    spr_i        = '0;
    spr_i.b_addr = {8'd0, spr_addr};
    pal_i        = '0;
    pal_i.b_addr = {9'd0, pen_r, div[0]};
    lsc_i        = '0;
    lsc_i.b_addr = {7'd0, lsc_addr};
    lb0_i        = '0;
    lb0_i.a_addr = {7'd0, lb_wa};
    lb0_i.a_d    = {2'b00, lb_wd};
    lb0_i.a_we   = lb_we;
    lb0_i.b_addr = {7'd0, rd_addr};
    lb1_i        = '0;
    lb1_i.a_addr = {8'd0, sb_ra};
    lb1_i.b_addr = {8'd0, sb_wa};
    lb1_i.b_d    = sb_wd;
    lb1_i.b_we   = sb_we;
end

assign unused_ok = ^{chr_o.a_q, csc_o.a_q, spr_o.a_q, pal_o.a_q, lsc_o.a_q, lb0_o.a_q, lb0_o.b_q[7:6], lb1_o.b_q,
                     eng_busy};

endmodule
