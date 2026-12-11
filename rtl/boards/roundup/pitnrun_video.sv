//============================================================================
//  pitnrun_video - Pit & Run / Jump Kun video: 128 x 32 background tilemap (8 x 8, 4 bpp, scroll x / y, two colours),
//  32 x 32 text tilemap (4 bpp, pen 0 transparent), 64 sprites (16 x 16, 3 bpp), spotlight window with a 128 x 128
//  mask from ROM, palette from three 32 x 8 PROMs (BB GGG RRR).
//  Copyright (C) 2026 Rodimus
//  Based on MAME pitnrun.cpp (Tomasz Slanina, Pierpaolo Prazzoli, BSD-3-Clause)
//
//  Raster 384 x 264 (visible x 0-255, lines 16-239). Line engine: output line ny is rendered during line ny - 1
//  (source row y = ny, CRT flip: 255 - ny; source column x = ox, CRT flip: 255 - ox):
//    1. the background's 256 visible pixels of its row into the row buffer (block 8, slot = tilemap x & FF);
//    2. 64 sprites in RAM order (later over earlier) into the sprite line buffer (block 3, {colour, pen});
//    3. 32 groups of 8 pixels: text tile, then per pixel: pen 0, background and sprites inside the window, mask,
//       text over all; palette index into the pixel line buffer (block 7, two lines), shown during line ny.
//  Flip x / y (LS259 Q6 / Q7): tilemaps mirrored (255 - x, 255 - y), sprites at 241 - x / sprite y.
//  Pools: video ROM store vs0 / vs1 (sprites 00000 / 02000 / 04000, background 06000 (planes 2-3) / 08000 (planes
//  0-1), text 0A000 / 0B000, spotlight masks 0C000), PROM block (palette 00-5F), RAM blocks 1 (background tiles
//  000-FFF, port B), 2 (sprites, port B), 3, 5 (text tiles, port B), 7, 8.
//============================================================================

module pitnrun_video
(
    input  logic        clk,
    input  logic        rst,
    input  logic        pix_ce,
    input  logic        sol,
    input  logic  [8:0] hcnt,
    input  logic  [8:0] vcnt,
    input  logic        crt_flip,
    input  logic  [8:0] hs_start,
    input  logic  [8:0] vs_start,

    input  logic [15:0] scroll,
    input  logic  [7:0] scry,
    input  logic  [7:0] h_heed,
    input  logic  [7:0] v_heed,
    input  logic  [7:0] ha,
    input  logic        char_bank,
    input  logic        color_sel,
    input  logic        flip_x,
    input  logic        flip_y,

    output logic [11:0] bgv_a,
    input  logic  [7:0] bgv_q,
    output logic  [9:0] fgv_a,
    input  logic  [7:0] fgv_q,
    output logic  [7:0] spr_a,
    input  logic  [7:0] spr_q,
    output logic  [7:0] rb_wa,              // background row buffer (block 8)
    output logic  [7:0] rb_wd,
    output logic        rb_we,
    output logic  [7:0] rb_ra,
    input  logic  [7:0] rb_q,
    output logic  [7:0] sb_wa,              // sprite line buffer (block 3)
    output logic  [7:0] sb_wd,
    output logic        sb_we,
    output logic  [7:0] sb_ra,
    input  logic  [7:0] sb_q,
    output logic  [8:0] pb_wa,              // pixel line buffer (block 7)
    output logic  [7:0] pb_wd,
    output logic        pb_we,
    output logic  [8:0] pb_ra,
    input  logic  [7:0] pb_q,
    output logic [16:0] vs0_a,
    input  logic  [7:0] vs0_d,
    output logic [16:0] vs1_a,
    input  logic  [7:0] vs1_d,
    output logic  [6:0] prom_a,
    input  logic  [7:0] prom_d,

    output logic  [7:0] video_r,
    output logic  [7:0] video_g,
    output logic  [7:0] video_b,
    output logic        video_hs,
    output logic        video_vs,
    output logic        video_hblank,
    output logic        video_vblank
);

typedef enum logic [4:0] {
    S_IDLE, S_B0, S_B1, S_B2, S_B3, S_B4, S_BW,
    S_S0, S_S1, S_S2, S_S3, S_S4, S_R0, S_R1, S_R2, S_R3, S_SW,
    S_G0, S_G1, S_G2, S_G3, S_G4, S_P0, S_P1
} st_t;
st_t st;

logic  [7:0] ny, y, sy_r, h_r, v_r, ha_r;
logic  [9:0] s_r;                       // background scroll x (mod 1024)
logic        cf, fx, fy, cb, cs;
logic  [5:0] bt;                        // background tile 0-32
logic  [2:0] pi;
logic  [8:0] bcode;
logic  [7:0] ba, bb, bc, bd;            // planes 2-3 bytes (A, B), planes 0-1 bytes (C, D)
logic  [5:0] sn;
logic  [7:0] b0, b1, b2;
logic  [9:0] ssx;
logic        sflx;
logic  [3:0] srow;
logic  [7:0] scode;
logic  [1:0] spal;
logic  [7:0] p0l, p0r, p1l, p1r, p2l, p2r;
logic  [3:0] si;
logic  [4:0] g;
logic  [2:0] k;
logic  [7:0] fa, fb, fc, fd;

// 4 bpp tile pixel (column 0-7) from its four bytes
function automatic [3:0] cpix(input [7:0] a, input [7:0] b, input [7:0] c, input [7:0] d, input [2:0] col);
    reg [7:0] lo, hi;
    begin
        lo   = col[2] ? b : a;
        hi   = col[2] ? d : c;
        cpix = {hi[~{1'b0, col[1:0]}], hi[~{1'b1, col[1:0]}], lo[~{1'b0, col[1:0]}], lo[~{1'b1, col[1:0]}]};
    end
endfunction

wire [7:0] nyv = vcnt[7:0] + 8'd1;
wire       lin = vcnt + 9'd1 >= 9'd16 && vcnt + 9'd1 < 9'd240;

// background row: tilemap row (y' + scroll y), 33 tiles from column s / 8; pixels kept by slot (x & FF)
wire  [7:0] yb    = (fy ? ~y : y) + sy_r;
wire  [6:0] bcol  = s_r[9:3] + {1'b0, bt};
wire  [7:0] bslot = {bcol[4:0], pi};
wire        bkeep = (bt == 6'd0) ? pi >= s_r[2:0] : (bt == 6'd32) ? pi < s_r[2:0] : 1'b1;
wire [16:0] bg_a  = 17'h06000 + {4'd0, bcode, yb[2:0], 1'b0};          // code * 16 + row * 2 (plane 2-3 half)

// sprites: sprite under test (b3 = spr_q in S_S4)
wire  [9:0] sy_s  = fy ? {2'd0, b0} : 10'd240 - {2'd0, b0};
wire  [9:0] srw   = {2'd0, y} - sy_s;
wire        s_hit = srw[9:4] == 6'd0;
wire  [3:0] s_r4  = (b1[7] ^ fy) ? ~srw[3:0] : srw[3:0];
wire [12:0] s_ba  = {scode, srow[3], 1'b0, srow[2:0]};                  // code * 32 + row offset (left half)
wire  [3:0] s_c   = sflx ? ~si : si;
wire  [2:0] s_pen = s_c[3] ? {p0r[~s_c[2:0]], p1r[~s_c[2:0]], p2r[~s_c[2:0]]} :
                             {p0l[~s_c[2:0]], p1l[~s_c[2:0]], p2l[~s_c[2:0]]};
wire  [9:0] s_x   = ssx + {6'd0, si};

// compose
wire  [7:0] ox    = {g, k};
wire  [7:0] x     = cf ? ~ox : ox;
wire  [7:0] xm    = fx ? ~x : x;                                         // tilemap screen column
wire  [7:0] ym    = fy ? ~y : y;
wire  [7:0] gx    = cf ? ~{g, 3'b000} : {g, 3'b000};
wire  [4:0] fcol  = fx ? ~gx[7:3] : gx[7:3];
wire  [16:0] fg_a = 17'h0A000 + {5'd0, fgv_q, ym[2:0], 1'b0};

// REF-APPROX-20261203 begin: spotlight as the reference model draws it. With ha bit 2 the background and the sprites
// are clipped to a 128 x 128 window at dx = 128 - h_heed + (ha bit 3) * 256 + 3 (flip x: 144 - dx), dy = 128 - v_heed
// + (ha bit 4) * 256 (flip y: 128 - dy); inside it, mask ha 1-0 (pr-8, 1 bpp, 16 bytes a row, flipped with the
// screen) pen 0 = pen 0 written over them; outside it pen 0; the text layer is drawn over everything afterwards.
wire signed [10:0] dx0  = 11'sd131 - $signed({3'd0, h_r}) + (ha_r[3] ? 11'sd256 : 11'sd0);
wire signed [10:0] dy0  = 11'sd128 - $signed({3'd0, v_r}) + (ha_r[4] ? 11'sd256 : 11'sd0);
wire signed [10:0] wdx  = fx ? 11'sd144 - dx0 : dx0;
wire signed [10:0] wdy  = fy ? 11'sd128 - dy0 : dy0;
wire signed [10:0] wmx  = $signed({3'd0, x}) - wdx;
wire signed [10:0] wmy  = $signed({3'd0, y}) - wdy;
wire               spot = ha_r[2];
wire               win_y = !spot || (wmy >= 11'sd0 && wmy < 11'sd128);
wire               win   = win_y && (!spot || (wmx >= 11'sd0 && wmx < 11'sd128));
wire         [6:0] mx   = fx ? ~wmx[6:0] : wmx[6:0];
wire         [6:0] my   = fy ? ~wmy[6:0] : wmy[6:0];
wire        [16:0] spot_a = 17'h0C000 + {4'd0, ha_r[1:0], my, mx[6:3]};
wire               mask_dark = spot && !vs0_d[~mx[2:0]];
// REF-APPROX-20261203 end

wire  [3:0] bpen  = rb_q[3:0];
wire  [3:0] tpen  = cpix(fa, fb, fc, fd, xm[2:0]);
wire  [6:0] under = !win ? 7'd0 : mask_dark ? 7'd0 : (sb_q[2:0] != 3'd0) ? {2'b00, sb_q[4:0]} : {2'b01, cs, bpen};
wire  [6:0] pix   = (tpen != 4'd0) ? {3'b100, tpen} : under;

always_ff @(posedge clk) begin
    if (rst) begin
        st <= S_IDLE;
    end else begin
        case (st)
            S_IDLE: if (sol && lin) begin
                ny   <= nyv;
                y    <= crt_flip ? ~nyv : nyv;
                cf   <= crt_flip;
                fx   <= flip_x;
                fy   <= flip_y;
                cb   <= char_bank;
                cs   <= color_sel;
                s_r  <= scroll[9:0];
                sy_r <= scry;
                h_r  <= h_heed;
                v_r  <= v_heed;
                ha_r <= ha;
                bt   <= 6'd0;
                st   <= S_B0;
            end
            S_B0: st <= S_B1;
            S_B1: begin
                bcode <= {cb, bgv_q};
                st    <= S_B2;
            end
            S_B2: st <= S_B3;
            S_B3: begin
                ba <= vs0_d;
                bc <= vs1_d;
                st <= S_B4;
            end
            S_B4: begin
                bb <= vs0_d;
                bd <= vs1_d;
                pi <= 3'd0;
                st <= S_BW;
            end
            S_BW: begin
                pi <= pi + 3'd1;
                if (pi == 3'd7) begin
                    bt <= bt + 6'd1;
                    if (bt == 6'd32) begin
                        sn <= 6'd0;
                        st <= S_S0;
                    end else st <= S_B0;
                end
            end
            S_S0: st <= S_S1;
            S_S1: begin
                b0 <= spr_q;
                st <= S_S2;
            end
            S_S2: begin
                b1 <= spr_q;
                st <= S_S3;
            end
            S_S3: begin
                b2 <= spr_q;
                st <= S_S4;
            end
            S_S4: begin
                ssx   <= fx ? 10'd241 - {2'd0, spr_q} : {2'd0, spr_q} + 10'd1;
                sflx  <= b1[6] ^ fx;
                srow  <= s_r4;
                scode <= {b2[6], b2[7], b1[5:0]};
                spal  <= b2[1:0];
                if (s_hit && win_y) st <= S_R0;
                else begin
                    sn <= sn + 6'd1;
                    g  <= 5'd0;
                    st <= (sn == 6'd63) ? S_G0 : S_S0;
                end
            end
            S_R0: st <= S_R1;
            S_R1: begin
                p0l <= vs0_d;
                p1l <= vs1_d;
                st  <= S_R2;
            end
            S_R2: begin
                p0r <= vs0_d;
                p1r <= vs1_d;
                st  <= S_R3;
            end
            S_R3: begin
                p2l <= vs0_d;
                p2r <= vs1_d;
                si  <= 4'd0;
                st  <= S_SW;
            end
            S_SW: begin
                si <= si + 4'd1;
                if (si == 4'd15) begin
                    sn <= sn + 6'd1;
                    g  <= 5'd0;
                    st <= (sn == 6'd63) ? S_G0 : S_S0;
                end
            end
            S_G0: st <= S_G1;
            S_G1: st <= S_G2;
            S_G2: begin
                fa <= vs0_d;
                fc <= vs1_d;
                st <= S_G3;
            end
            S_G3: begin
                fb <= vs0_d;
                fd <= vs1_d;
                k  <= 3'd0;
                st <= S_P0;
            end
            S_P0: st <= S_P1;
            S_P1: begin
                k <= k + 3'd1;
                if (k == 3'd7) begin
                    g  <= g + 5'd1;
                    st <= (g == 5'd31) ? S_IDLE : S_G0;
                end else st <= S_P0;
            end
            default: st <= S_IDLE;
        endcase
    end
end

// sprite ROM: plane 0 at 0000 (MSB), plane 1 at 2000, plane 2 at 4000; right half + 8
// sprite x window: written only inside the clip (x and the window)
wire s_in = s_x[9:8] == 2'd0 && (!spot || (($signed({3'd0, s_x[7:0]}) - wdx) >= 11'sd0 &&
                                           ($signed({3'd0, s_x[7:0]}) - wdx) < 11'sd128));

always_comb begin
    bgv_a  = {yb[7:3], bcol};
    fgv_a  = {ym[7:3], fcol};
    spr_a  = {sn, 2'd0};
    rb_wa  = bslot;
    rb_wd  = {4'd0, cpix(ba, bb, bc, bd, pi)};
    rb_we  = 1'b0;
    rb_ra  = xm + s_r[7:0];
    sb_wa  = s_x[7:0];
    sb_wd  = {3'd0, spal, s_pen};
    sb_we  = 1'b0;
    sb_ra  = x;
    pb_wa  = {ny[0], ox};
    pb_wd  = {1'b0, pix};
    pb_we  = 1'b0;
    vs0_a  = bg_a;
    vs1_a  = bg_a + 17'h02000;
    case (st)
        S_S1:   spr_a = {sn, 2'd1};
        S_S2:   spr_a = {sn, 2'd2};
        S_S3:   spr_a = {sn, 2'd3};
        S_B3: begin
            vs0_a = bg_a + 17'd1;
            vs1_a = bg_a + 17'h02001;
        end
        S_BW:   rb_we = bkeep;
        S_R0: begin
            vs0_a = {4'd0, s_ba};
            vs1_a = {4'd0, s_ba} + 17'h02000;
        end
        S_R1: begin
            vs0_a = {4'd0, s_ba} + 17'h00008;
            vs1_a = {4'd0, s_ba} + 17'h02008;
        end
        S_R2: begin
            vs0_a = {4'd0, s_ba} + 17'h04000;
            vs1_a = {4'd0, s_ba} + 17'h04008;
        end
        S_SW:   sb_we = s_in && s_pen != 3'd0;
        S_G1: begin
            vs0_a = fg_a;
            vs1_a = fg_a + 17'h01000;
        end
        S_G2: begin
            vs0_a = fg_a + 17'd1;
            vs1_a = fg_a + 17'h01001;
        end
        S_P0:   vs0_a = spot_a;
        S_P1: begin
            sb_wa = x;
            sb_wd = 8'd0;
            sb_we = 1'b1;
            pb_we = 1'b1;
        end
        default: ;
    endcase
end

// display: pixel line buffer (palette index), read one pixel ahead, then the PROM
// REF-APPROX-20261203 begin: lightning. The reference model replaces background colour 1 (pens 48-63) by background
// colour 0 at a third of its brightness ("simple analog circ."); LIGHT_DIV3 = 0 shows PROM 1 entries 10-1F as dumped.
localparam bit LIGHT_DIV3 = 1'b1;
wire       light = LIGHT_DIV3 && pb_q[6:4] == 3'b011;
// REF-APPROX-20261203 end
assign prom_a = light ? pb_q[6:0] - 7'd16 : pb_q[6:0];

logic       vis_d, hb_d, vb_d, hs_d, vs_d, lt_d;
wire  [7:0] r8 = (prom_d[0] ? 8'h21 : 8'h00) + (prom_d[1] ? 8'h47 : 8'h00) + (prom_d[2] ? 8'h97 : 8'h00);
wire  [7:0] g8 = (prom_d[3] ? 8'h21 : 8'h00) + (prom_d[4] ? 8'h47 : 8'h00) + (prom_d[5] ? 8'h97 : 8'h00);
wire  [7:0] b8 = (prom_d[6] ? 8'h47 : 8'h00) + (prom_d[7] ? 8'h97 : 8'h00);
wire [16:0] r3 = {9'd0, r8} * 17'd171, g3 = {9'd0, g8} * 17'd171, b3 = {9'd0, b8} * 17'd171;   // / 3

always_ff @(posedge clk) begin
    lt_d <= light;
    if (rst) begin
        video_r      <= 8'd0;
        video_g      <= 8'd0;
        video_b      <= 8'd0;
        video_hs     <= 1'b0;
        video_vs     <= 1'b0;
        video_hblank <= 1'b1;
        video_vblank <= 1'b1;
        vis_d        <= 1'b0;
        hb_d         <= 1'b1;
        vb_d         <= 1'b1;
        hs_d         <= 1'b0;
        vs_d         <= 1'b0;
        pb_ra        <= 9'd0;
    end else if (pix_ce) begin
        pb_ra        <= {vcnt[0], hcnt[7:0]};
        video_r      <= !vis_d ? 8'h00 : lt_d ? r3[16:9] : r8;
        video_g      <= !vis_d ? 8'h00 : lt_d ? g3[16:9] : g8;
        video_b      <= !vis_d ? 8'h00 : lt_d ? b3[16:9] : b8;
        video_hs     <= hs_d;
        video_vs     <= vs_d;
        video_hblank <= hb_d;
        video_vblank <= vb_d;
        vis_d        <= (hcnt < 9'd256) && (vcnt >= 9'd16) && (vcnt < 9'd240);
        hb_d         <= hcnt >= 9'd256;
        vb_d         <= (vcnt < 9'd16) || (vcnt >= 9'd240);
        hs_d         <= (hcnt >= hs_start) && (hcnt < hs_start + 9'd32);
        vs_d         <= (vcnt >= vs_start) && (vcnt < vs_start + 9'd3);
    end
end

wire unused_video = &{1'b0, ny[7:1], pb_q[7], rb_q[7:4], sb_q[7:5], gx[2:0], r3[8:0], g3[8:0], b3[8:0], scroll[15:10]};

endmodule
