//============================================================================
//  roundup_video - Round-Up / The Pit board family video: raster, column-scrolled tilemap with solid background
//  colours and tile priority, 8 sprites through a line buffer, colour PROM palette
//  Copyright (C) 2026 Rodimus
//  Based on MAME roundup.cpp (Zsolt Vasvari, BSD-3-Clause)
//
//  Raster: 6.144 MHz pixel (pix_ce from the board), 384 x 264, visible x 0-255, lines 16-239.
//  Each visible line d is rendered during raster line d - 1 into one half of the pixel line buffer (6-bit pens) and
//  shown on line d. A line is rendered in two passes:
//    sprites  the 8 sprites in drawing order (low priority sprites 7..0, then high priority 7..0) into the sprite
//             line buffer ({1, priority, pen}); a later sprite overwrites an earlier one; clipped to the sprite window
//    tiles    per 8 pixels: column scroll, tile code, colour byte, 2 or 3 planes; each pixel composed with the sprite
//             entry (cleared after use): high sprite > priority tile (solid) > low sprite > tile pen > solid colour
//  Pens: 0-31 colour PROM, 32-39 the solid background colours (primary colours: i bit 2 R, 1 G, 0 B).
//  Configurations (cfg): 2 desertdn (sprites from the second gfx bank, own sprite clip), 6 suprmous (3 planes,
//  4 colours, sprites from 0800, two-PROM palette), 3 4 5 7 intrepid / dockmanb / theportr / rtriv (gfx bank = Q5).
//  Pool RAM roles: vr = block 1 (video RAM 000-3FF, colour RAM 400-7FF), at = block 2 (9800-98FF: column scroll 00-3E
//  even, sprites 40-5F), sb = block 8 sprite line buffer (A write, B read), lb = block 7 pixel line buffer (A write,
//  B read). gfx = the board's graphics ROM block, prom = colour PROM; data one clock after the address.
//============================================================================

module roundup_video
(
    input  logic        clk,
    input  logic        reset,
    input  logic        pix_ce,

    input  logic  [2:0] cfg,
    input  logic        gbank,              // LS259 Q5 (intrepid configs)
    input  logic        flip_x,             // LS259 Q6
    input  logic        flip_y,             // LS259 Q7
    input  logic        out_flip,           // CRT flip: picture turned 180 degrees
    input  logic  [3:0] h_adj,
    input  logic  [3:0] v_adj,

    output logic        vbl_start,          // one clock at the start of line 240
    output logic        snd_irq,            // one clock at the start of line 256

    output logic  [7:0] video_r,
    output logic  [7:0] video_g,
    output logic  [7:0] video_b,
    output logic        video_hs,
    output logic        video_vs,
    output logic        video_hblank,
    output logic        video_vblank,

    output logic [10:0] vr_a,
    input  logic  [7:0] vr_q,
    output logic  [7:0] at_a,
    input  logic  [7:0] at_q,
    output logic  [7:0] sb_wa,
    output logic  [7:0] sb_wd,
    output logic        sb_we,
    output logic  [7:0] sb_ra,
    input  logic  [7:0] sb_q,
    output logic  [8:0] lb_wa,
    output logic  [7:0] lb_wd,
    output logic        lb_we,
    output logic  [8:0] lb_ra,
    input  logic  [7:0] lb_q,
    output logic [13:0] gfx_a,
    input  logic  [7:0] gfx_d,
    output logic  [7:0] prom_a,
    input  logic  [7:0] prom_d
);

wire bpp3   = cfg == 3'd6;
wire desert = cfg == 3'd2;
wire banked = cfg == 3'd3 || cfg == 3'd4 || cfg == 3'd5 || cfg == 3'd7;
wire tbank  = banked & gbank;
wire sbank  = banked ? gbank : (desert | bpp3);

/////////////////////////////  Raster  /////////////////////////////

logic [8:0] hcnt, vcnt;
logic       sol;

always_ff @(posedge clk) begin
    sol <= 1'b0;
    if (reset) begin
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

assign vbl_start = sol && vcnt == 9'd240;
assign snd_irq   = sol && vcnt == 9'd256;

/////////////////////////////  Line engine  /////////////////////////////

typedef enum logic [2:0] { E_IDLE, E_CLR, E_SRD, E_SEV, E_SGF, E_SWR, E_TAT, E_TPX } est_t;
est_t        est;
logic  [4:0] step;
logic  [3:0] k;                     // sprite pass index: [3] priority pass, [2:0] = 7 - sprite
logic  [4:0] grp;                   // tile group (8 screen pixels)
logic  [7:0] ln;                    // screen line being rendered (unflipped by out_flip)
logic        half;
logic  [7:0] s0, s1, s2, s3;
logic  [7:0] sx0;                   // sprite x
logic  [3:0] srow;
logic        sfx;
logic [2:0][7:0] pl, pr;            // sprite gfx bytes, left / right half, planes 0-2
logic  [7:0] code, color;
logic  [2:0] ty;
logic [2:0][7:0] tp;                // tile planes
logic  [7:0] clr_a;

wire  [2:0] si    = ~k[2:0];
wire  [7:0] sbase = {3'b010, si, 2'b00};                    // 40 + 4 x sprite

// sprite evaluation
wire  [7:0] y_raw = 8'd240 - s0;
wire  [7:0] y_fl  = flip_y ? (8'd240 - y_raw) : y_raw;
wire  [7:0] y_spr = y_fl + {7'd0, si < 3'd4};               // sprites 0-3 one pixel down
wire  [7:0] x_raw = s3 + 8'd1;
wire  [7:0] x_spr = flip_x ? (8'd242 - x_raw) : x_raw;
wire  [8:0] dy    = {1'b0, ln} - {1'b0, y_spr};
wire        s_hit = !dy[8] && dy[7:4] == 4'd0 && s0 != 8'd0 && s3 != 8'd0 && s2[3] == k[3];
wire        s_fy  = s1[7] ^ flip_y;
wire        s_fx  = s1[6] ^ flip_x;

// sprite gfx fetch: step 0..2n-1 issue {half, plane}; data one clock later
wire  [1:0] np    = bpp3 ? 2'd3 : 2'd2;
wire  [2:0] nfetch = {np, 1'b0};
wire        f_hf  = step[2:0] >= {1'b0, np};
wire  [1:0] f_pl  = f_hf ? (step[1:0] - np) : step[1:0];
wire [13:0] s_gfx = {f_pl, 12'd0} + {2'd0, sbank, s1[5:0], srow[3], f_hf, srow[2:0]};
wire  [2:0] c_n   = step[2:0] - 3'd1;                       // byte captured this step (issued last step)
wire        c_hf  = c_n >= {1'b0, np};
wire  [1:0] c_pl  = c_hf ? (c_n[1:0] - np) : c_n[1:0];

// sprite pixel write
wire  [3:0] sc    = step[3:0];
wire  [3:0] scol  = sfx ? ~sc : sc;
wire  [2:0] sbit  = ~scol[2:0];
wire  [2:0] spix  = scol[3] ? {pr[2][sbit], pr[1][sbit], pr[0][sbit]} : {pl[2][sbit], pl[1][sbit], pl[0][sbit]};
wire  [2:0] spx   = bpp3 ? spix : {1'b0, spix[1:0]};
wire  [7:0] swx   = sx0 + {4'd0, sc};
wire        s_clip = desert ? (flip_y ? (swx >= 8'd64 && swx <= 8'd254) : (swx >= 8'd1 && swx <= 8'd191))
                            : (flip_x ? (swx <= 8'd238) : (swx >= 8'd17));
wire  [4:0] spen  = bpp3 ? {s2[1:0], spx} : {s2[2:0], spx[1:0]};

// tiles: logical (unflipped) coordinates
wire  [7:0] lnl   = flip_y ? ~ln : ln;
wire  [4:0] tcol  = flip_x ? ~grp : grp;
wire  [7:0] tyy   = lnl + at_q;                             // valid in E_TAT step 1 (column scroll on at_q)
wire [13:0] t_gfx = {step[1:0] - 2'd3, 12'd0} + {2'd0, tbank, code, ty};    // steps 3 / 4 / 5 = planes 0 / 1 / 2

// tile pixel compose (step 1..8 = pixel step - 1 of the group)
wire  [2:0] tpx   = step[2:0] - 3'd1;
wire  [2:0] tbit  = flip_x ? tpx : ~tpx;
wire  [2:0] tpix0 = {tp[2][tbit], tp[1][tbit], tp[0][tbit]};
wire  [2:0] tpix  = bpp3 ? tpix0 : {1'b0, tpix0[1:0]};
wire  [4:0] tpen  = bpp3 ? {color[1:0], tpix} : {color[2:0], tpix[1:0]};
wire  [2:0] back  = color[6:4];
wire        tprio = back != 3'd0 && !color[7];
wire  [7:0] cx    = {grp, tpx};
logic [5:0] pen;

always_comb begin
    if (sb_q[7] && sb_q[6]) pen = {1'b0, sb_q[4:0]};
    else if (tprio)          pen = {3'b100, back};
    else if (sb_q[7])        pen = {1'b0, sb_q[4:0]};
    else if (tpix != 3'd0)   pen = {1'b0, tpen};
    else                     pen = {3'b100, back};
end

wire [8:0] dl   = vcnt + 9'd1;                              // line shown next
wire       go   = sol && dl >= 9'd16 && dl <= 9'd239;
wire       clr  = sol && vcnt == 9'd250;
logic [4:0] trow;

// read addresses: combinational from the state (data on the RAM / ROM output in the next step)
always_comb begin
    at_a  = 8'd0;
    vr_a  = 11'd0;
    gfx_a = 14'd0;
    sb_ra = {grp, step[2:0]};
    case (est)
        E_SRD: at_a  = sbase + {6'd0, step[1:0]};
        E_SGF: gfx_a = s_gfx;
        E_TAT: begin
            at_a  = {2'b00, tcol, 1'b0};
            vr_a  = (step[2:0] == 3'd1) ? {1'b0, tyy[7:3], tcol} : {1'b1, trow, tcol};
            gfx_a = t_gfx;
        end
        default: ;
    endcase
end

always_ff @(posedge clk) begin
    sb_we <= 1'b0;
    lb_we <= 1'b0;
    if (reset) begin
        est   <= E_CLR;
        step  <= 5'd0;
        clr_a <= 8'd0;
    end else begin
        case (est)
            E_IDLE: begin
                if (go) begin
                    est  <= E_SRD;
                    step <= 5'd0;
                    k    <= 4'd0;
                    ln   <= out_flip ? ~dl[7:0] : dl[7:0];
                    half <= dl[0];
                end else if (clr) begin
                    est   <= E_CLR;
                    clr_a <= 8'd0;
                end
            end
            E_CLR: begin
                sb_wa <= clr_a;
                sb_wd <= 8'd0;
                sb_we <= 1'b1;
                clr_a <= clr_a + 8'd1;
                if (clr_a == 8'd255) est <= E_IDLE;
            end
            E_SRD: begin
                case (step[2:0])
                    3'd1: s0 <= at_q;
                    3'd2: s1 <= at_q;
                    3'd3: s2 <= at_q;
                    3'd4: s3 <= at_q;
                    default: ;
                endcase
                step <= step + 5'd1;
                if (step[2:0] == 3'd4) est <= E_SEV;
            end
            E_SEV: begin
                sx0  <= x_spr;
                srow <= s_fy ? ~dy[3:0] : dy[3:0];
                sfx  <= s_fx;
                step <= 5'd0;
                pl   <= '0;
                pr   <= '0;
                if (s_hit) est <= E_SGF;
                else if (k == 4'd15) begin
                    est <= E_TAT;
                    grp <= 5'd0;
                end else begin
                    est <= E_SRD;
                    k   <= k + 4'd1;
                end
            end
            E_SGF: begin
                if (step != 5'd0) begin
                    if (c_hf) pr[c_pl] <= gfx_d;
                    else      pl[c_pl] <= gfx_d;
                end
                step <= step + 5'd1;
                if (step[2:0] == nfetch) begin
                    est  <= E_SWR;
                    step <= 5'd0;
                end
            end
            E_SWR: begin
                sb_wa <= swx;
                sb_wd <= {1'b1, s2[3], 1'b0, spen};
                sb_we <= spx != 3'd0 && s_clip;
                step  <= step + 5'd1;
                if (step[3:0] == 4'd15) begin
                    step <= 5'd0;
                    if (k == 4'd15) begin
                        est <= E_TAT;
                        grp <= 5'd0;
                    end else begin
                        est <= E_SRD;
                        k   <= k + 4'd1;
                    end
                end
            end
            E_TAT: begin
                case (step[2:0])
                    3'd1: begin
                        ty   <= tyy[2:0];
                        trow <= tyy[7:3];
                    end
                    3'd2: code  <= vr_q;
                    3'd3: color <= vr_q;
                    3'd4: tp[0] <= gfx_d;
                    3'd5: tp[1] <= gfx_d;
                    3'd6: tp[2] <= bpp3 ? gfx_d : 8'd0;
                    default: ;
                endcase
                step <= step + 5'd1;
                if (step[2:0] == 3'd6) begin
                    est  <= E_TPX;
                    step <= 5'd0;
                end
            end
            E_TPX: begin
                if (step != 5'd0) begin
                    lb_wa <= {half, cx};
                    lb_wd <= {2'b00, pen};
                    lb_we <= 1'b1;
                    sb_wa <= cx;
                    sb_wd <= 8'd0;
                    sb_we <= 1'b1;
                end
                step <= step + 5'd1;
                if (step[3:0] == 4'd8) begin
                    step <= 5'd0;
                    if (grp == 5'd31) est <= E_IDLE;
                    else begin
                        grp <= grp + 5'd1;
                        est <= E_TAT;
                    end
                end
            end
            default: est <= E_IDLE;
        endcase
    end
end

/////////////////////////////  Output: pixel line buffer -> palette  /////////////////////////////

logic  [2:0] ph;
logic  [5:0] pen_o;
logic  [7:0] b0, b1;
logic        vis_d, hs_d, vs_d, hb_d, vb_d;
logic  [8:0] hs_start, vs_start;

assign hs_start = 9'd296 + {{5{h_adj[3]}}, h_adj};
assign vs_start = 9'd248 + {{5{v_adj[3]}}, v_adj};

always_ff @(posedge clk) begin
    if (pix_ce) begin
        lb_ra <= {vcnt[0], out_flip ? ~hcnt[7:0] : hcnt[7:0]};
        ph    <= 3'd0;
    end else if (ph != 3'd7) begin
        ph <= ph + 3'd1;
    end
    if (ph == 3'd1) pen_o <= lb_q[5:0];
    if (ph == 3'd2) b0    <= prom_d;
    if (ph == 3'd3) b1    <= prom_d;
end

// ph 1: PROM[pen] (pen on lb_q), ph 2: PROM[pen + 20h] (suprmous green / red bits)
assign prom_a = (ph == 3'd1) ? {3'b000, lb_q[4:0]} : {3'b001, pen_o[4:0]};

// colour: roundup_palette (3-3-2 through 1K / 470 / 220 ohm) or suprmous_palette (two PROMs, 5-5-4 bits)
logic [7:0] cr, cg, cb;
wire  [7:0] rv0 = {b0[0], b0[1], b0[2], b0[3], b0[4], b0[5], b0[6], b0[7]};   // suprmous: bitswap 0..7
wire  [7:0] rv1 = {b1[0], b1[1], b1[2], b1[3], b1[4], b1[5], b1[6], b1[7]};
wire  [4:0] sm_r = {rv0[7:5], rv1[7:6]};

function automatic logic [7:0] w3(input logic [2:0] b);
    w3 = (b[0] ? 8'h21 : 8'h00) + (b[1] ? 8'h47 : 8'h00) + (b[2] ? 8'h97 : 8'h00);
endfunction

always_comb begin
    if (pen_o[5]) begin
        cr = {8{pen_o[2]}};
        cg = {8{pen_o[1]}};
        cb = {8{pen_o[0]}};
    end else if (bpp3) begin
        cr = {sm_r, sm_r[4:2]};
        cg = {rv1[4:0], rv1[4:2]};
        cb = {rv0[3:0], rv0[3:0]};
    end else begin
        cr = w3(b0[2:0]);
        cg = w3(b0[5:3]);
        cb = w3({b0[7:6], 1'b0});
    end
end

always_ff @(posedge clk) begin
    if (reset) begin
        video_r      <= 8'd0;
        video_g      <= 8'd0;
        video_b      <= 8'd0;
        video_hs     <= 1'b0;
        video_vs     <= 1'b0;
        video_hblank <= 1'b1;
        video_vblank <= 1'b1;
        vis_d        <= 1'b0;
        hs_d         <= 1'b0;
        vs_d         <= 1'b0;
        hb_d         <= 1'b1;
        vb_d         <= 1'b1;
    end else if (pix_ce) begin
        video_r      <= vis_d ? cr : 8'd0;
        video_g      <= vis_d ? cg : 8'd0;
        video_b      <= vis_d ? cb : 8'd0;
        video_hs     <= hs_d;
        video_vs     <= vs_d;
        video_hblank <= hb_d;
        video_vblank <= vb_d;
        vis_d        <= (hcnt < 9'd256) && (vcnt >= 9'd16) && (vcnt < 9'd240);
        hs_d         <= (hcnt >= hs_start) && (hcnt < hs_start + 9'd32);
        vs_d         <= (vcnt >= vs_start) && (vcnt < vs_start + 9'd3);
        hb_d         <= (hcnt >= 9'd256);
        vb_d         <= (vcnt < 9'd16) || (vcnt >= 9'd240);
    end
end

wire unused_video = &{1'b0, lb_q[7:6], sb_q[5]};

endmodule
